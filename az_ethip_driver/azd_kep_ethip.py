#!/usr/bin/env python3
"""
Oriental Motor AZD-KEP – EtherNet/IP CIP Communication Library
================================================================
Controls the AZD-KEP driver via EtherNet/IP Class 1 I/O connection.

The AZD-KEP exposes two Assembly Objects for I/O data:
  - Input  Assembly (Instance 100): 56 bytes (driver → host)
  - Output Assembly (Instance 101): 40 bytes (host → driver)

Motor control requires a Class 1 implicit I/O connection (Forward Open)
with cyclic UDP data exchange. Uses the `ethernetip` library for connection
management and the `pycomm3` library for explicit messaging fallback.

All multi-byte values are **little-endian** per the EtherNet/IP specification.

Reference: AZD-KEP EtherNet/IP User Manual, Chapter 4 - Implicit Communication
"""

import struct
import time
import threading
from dataclasses import dataclass
from enum import IntEnum
from typing import Optional

import ethernetip
from ethernetip import EtherNetIP, EtherNetIPExpConnection, EthernetIOThread


# ──────────────────────────────────────────────────────────────────
#  CIP Constants
# ──────────────────────────────────────────────────────────────────
INPUT_ASSEMBLY_INSTANCE = 100   # Driver → Host (56 bytes)
OUTPUT_ASSEMBLY_INSTANCE = 101  # Host → Driver (40 bytes)
CONFIG_ASSEMBLY_INSTANCE = 198
INPUT_SIZE = 56
OUTPUT_SIZE = 40


class OperationType(IntEnum):
    NO_SETTING = 0
    ABSOLUTE = 1
    INCREMENTAL_CMD = 2
    INCREMENTAL_FB = 3
    CONTINUOUS_POSITION = 7
    CONTINUOUS_SPEED = 16
    CONTINUOUS_PUSH = 17
    CONTINUOUS_TORQUE = 18
    ABSOLUTE_PUSH = 20
    INCREMENTAL_PUSH_CMD = 21
    INCREMENTAL_PUSH_FB = 22


class FixedInput(IntEnum):
    """Fixed I/O (IN) bit positions – byte 4-5 of Output Assembly."""
    FW_JOG   = 0x0001
    RV_JOG   = 0x0002
    START    = 0x0008
    ZHOME    = 0x0010
    STOP     = 0x0020
    FREE     = 0x0040
    ALM_RST  = 0x0080
    TRIG     = 0x0100
    TRIG_MODE= 0x0200
    ETO_CLR  = 0x0400
    FW_JOG_P = 0x1000
    RV_JOG_P = 0x2000
    FW_POS   = 0x4000
    RV_POS   = 0x8000


class FixedOutput(IntEnum):
    """Fixed I/O (OUT) bit positions – byte 4-5 of Input Assembly."""
    SEQ_BSY   = 0x0001
    MOVE      = 0x0002
    IN_POS    = 0x0004
    START_R   = 0x0008
    HOME_END  = 0x0010
    READY     = 0x0020
    DCMD_RDY  = 0x0040
    ALM_A     = 0x0080
    TRIG_R    = 0x0100
    TRIG_MODE_R = 0x0200
    SET_ERR   = 0x0400
    EXE_ERR   = 0x0800
    DCMD_FULL = 0x1000
    STOP_R    = 0x2000
    ETO_MON   = 0x4000
    TLC       = 0x8000


# ──────────────────────────────────────────────────────────────────
#  Data Classes
# ──────────────────────────────────────────────────────────────────

@dataclass
class InputAssembly:
    """56-byte input assembly (driver → host)."""
    remote_io_out: int = 0
    op_data_num_r: int = 0
    fixed_io_out: int = 0
    present_alarm: int = 0
    feedback_position: int = 0
    feedback_speed_hz: int = 0
    command_position: int = 0
    torque_monitor: int = 0
    cst_current: int = 0
    information: int = 0
    reserved: int = 0
    read_param_id_r: int = 0
    rw_status: int = 0
    write_param_id_r: int = 0
    read_data: int = 0
    monitor_0: int = 0
    monitor_1: int = 0
    monitor_2: int = 0
    monitor_3: int = 0

    @property
    def ready(self) -> bool:
        return bool(self.fixed_io_out & FixedOutput.READY)

    @property
    def moving(self) -> bool:
        return bool(self.fixed_io_out & FixedOutput.MOVE)

    @property
    def in_position(self) -> bool:
        return bool(self.fixed_io_out & FixedOutput.IN_POS)

    @property
    def home_complete(self) -> bool:
        return bool(self.fixed_io_out & FixedOutput.HOME_END)

    @property
    def alarm_active(self) -> bool:
        return bool(self.fixed_io_out & FixedOutput.ALM_A)

    @property
    def dcmd_ready(self) -> bool:
        return bool(self.fixed_io_out & FixedOutput.DCMD_RDY)

    @property
    def torque_limit(self) -> bool:
        return bool(self.fixed_io_out & FixedOutput.TLC)

    @property
    def set_error(self) -> bool:
        return bool(self.fixed_io_out & FixedOutput.SET_ERR)

    @property
    def exe_error(self) -> bool:
        return bool(self.fixed_io_out & FixedOutput.EXE_ERR)


# ──────────────────────────────────────────────────────────────────
#  Bit-array helpers for the ethernetip library
# ──────────────────────────────────────────────────────────────────

def _read_uint16(bits, byte_offset):
    v = 0
    for i in range(16):
        if bits[byte_offset * 8 + i]:
            v |= (1 << i)
    return v


def _read_int32(bits, byte_offset):
    v = 0
    for i in range(32):
        if bits[byte_offset * 8 + i]:
            v |= (1 << i)
    return v - 0x100000000 if v >= 0x80000000 else v


def _read_int16(bits, byte_offset):
    v = _read_uint16(bits, byte_offset)
    return v - 0x10000 if v >= 0x8000 else v


def _write_uint16(bits, byte_offset, value):
    for i in range(16):
        bits[byte_offset * 8 + i] = bool((value >> i) & 1)


def _write_int32(bits, byte_offset, value):
    if value < 0:
        value += 0x100000000
    for i in range(32):
        bits[byte_offset * 8 + i] = bool((value >> i) & 1)


# ──────────────────────────────────────────────────────────────────
#  AZD-KEP EtherNet/IP Driver
# ──────────────────────────────────────────────────────────────────

class AZDKEPDriver:
    """
    EtherNet/IP driver for Oriental Motor AZD-KEP.

    Uses a Class 1 I/O connection via the ethernetip library for
    real-time motor control with cyclic UDP data exchange.
    """

    def __init__(self, ip_address: str = "192.168.1.2", rpi_ms: int = 10):
        self.ip_address = ip_address
        self._rpi_ms = rpi_ms
        self._eip: Optional[EtherNetIP] = None
        self._conn: Optional[EtherNetIPExpConnection] = None
        self._in_bits = None   # T->O from device (56 bytes)
        self._out_bits = None  # O->T to device (40 bytes)
        self._connected = False

    # ── Connection Management ──

    def connect(self) -> bool:
        """Open Class 1 I/O connection with the driver."""
        self._eip = EtherNetIP(self.ip_address)
        self._conn = self._eip.explicit_conn(self.ip_address)
        r = self._conn.registerSession()
        if r != 0:
            raise ConnectionError(f"Failed to register session with {self.ip_address}")

        self._in_bits = self._eip.registerAssembly(
            EtherNetIP.ENIP_IO_TYPE_INPUT, INPUT_SIZE,
            INPUT_ASSEMBLY_INSTANCE, self._conn)
        self._out_bits = self._eip.registerAssembly(
            EtherNetIP.ENIP_IO_TYPE_OUTPUT, OUTPUT_SIZE,
            OUTPUT_ASSEMBLY_INSTANCE, self._conn)

        result = self._conn.sendFwdOpenReq(
            inputinst=INPUT_ASSEMBLY_INSTANCE,
            outputinst=OUTPUT_ASSEMBLY_INSTANCE,
            configinst=CONFIG_ASSEMBLY_INSTANCE,
            torpi=self._rpi_ms,
            otrpi=self._rpi_ms,
            inputsz=INPUT_SIZE,
            outputsz=OUTPUT_SIZE,
            multicast=False,
        )
        if result != 0:
            raise ConnectionError(
                f"Forward Open failed: 0x{result:04X}" if isinstance(result, int)
                else f"Forward Open failed: {result}")

        # Start I/O threads
        self._eip.startIO()
        self._conn.prod_state = 1
        self._conn.prod_thread = EthernetIOThread(2, self._eip, self._conn)
        self._conn.prod_thread.start()

        self._connected = True
        # Wait for first I/O cycle
        time.sleep(0.1)
        return True

    def disconnect(self):
        """Close I/O connection."""
        if self._conn:
            self._conn.prod_state = 0
        if self._eip:
            try:
                self._eip.stopIO()
            except Exception:
                pass
        if self._conn:
            try:
                self._conn.sendFwdCloseReq(
                    INPUT_ASSEMBLY_INSTANCE,
                    OUTPUT_ASSEMBLY_INSTANCE,
                    CONFIG_ASSEMBLY_INSTANCE)
            except Exception:
                pass
        self._connected = False
        self._eip = None
        self._conn = None

    @property
    def is_connected(self) -> bool:
        return self._connected

    # ── Output Assembly Writes ──

    def _set_fixed_io(self, value):
        _write_uint16(self._out_bits, 4, value)

    def _get_fixed_io(self):
        return _read_uint16(self._out_bits, 4)

    def _set_fixed_io_bits(self, bits):
        current = self._get_fixed_io()
        _write_uint16(self._out_bits, 4, current | bits)

    def _clear_fixed_io_bits(self, bits):
        current = self._get_fixed_io()
        _write_uint16(self._out_bits, 4, current & ~bits)

    # ── Status Reading ──

    def read_status(self) -> InputAssembly:
        """Read the latest driver status from I/O data."""
        b = self._in_bits
        s = InputAssembly()
        s.remote_io_out = _read_uint16(b, 0)
        s.op_data_num_r = _read_uint16(b, 2)
        s.fixed_io_out = _read_uint16(b, 4)
        s.present_alarm = _read_uint16(b, 6)
        s.feedback_position = _read_int32(b, 8)
        s.feedback_speed_hz = _read_int32(b, 12)
        s.command_position = _read_int32(b, 16)
        s.torque_monitor = _read_int16(b, 20)
        s.cst_current = _read_uint16(b, 22)
        s.information = _read_int32(b, 24)
        s.reserved = _read_uint16(b, 28)
        s.read_param_id_r = _read_uint16(b, 30)
        s.rw_status = _read_uint16(b, 32)
        s.write_param_id_r = _read_uint16(b, 34)
        s.read_data = _read_int32(b, 36)
        s.monitor_0 = _read_int32(b, 40)
        s.monitor_1 = _read_int32(b, 44)
        s.monitor_2 = _read_int32(b, 48)
        s.monitor_3 = _read_int32(b, 52)
        return s

    def get_status_dict(self) -> dict:
        s = self.read_status()
        return {
            "ready": s.ready, "moving": s.moving, "in_position": s.in_position,
            "home_complete": s.home_complete, "alarm_active": s.alarm_active,
            "dcmd_ready": s.dcmd_ready, "torque_limit": s.torque_limit,
            "set_error": s.set_error, "exe_error": s.exe_error,
            "feedback_position": s.feedback_position,
            "feedback_speed_hz": s.feedback_speed_hz,
            "command_position": s.command_position,
            "torque_monitor": s.torque_monitor,
            "present_alarm": s.present_alarm,
        }

    # ── Motor Control: Direct Data Operation ──

    def direct_data_operation(
        self,
        operation_type: int = OperationType.ABSOLUTE,
        position: int = 0,
        speed: int = 1000,
        accel: int = 1000000,
        decel: int = 1000000,
        current: int = 1000,
    ):
        """Execute a direct data operation via TRIG."""
        b = self._out_bits
        _write_uint16(b, 6, operation_type)
        _write_int32(b, 8, position)
        _write_int32(b, 12, speed)
        _write_int32(b, 16, accel)
        _write_int32(b, 20, decel)
        _write_uint16(b, 24, current)
        _write_uint16(b, 26, 0)  # forwarding dest

        # Set TRIG
        self._set_fixed_io_bits(FixedInput.TRIG)

        # Wait for TRIG_R
        deadline = time.time() + 1.0
        while time.time() < deadline:
            time.sleep(self._rpi_ms / 1000.0)
            s = self.read_status()
            if s.fixed_io_out & FixedOutput.TRIG_R:
                break

        # Clear TRIG
        self._clear_fixed_io_bits(FixedInput.TRIG)

    def move_absolute(
        self, position: int, speed: int = 1000,
        accel: int = 1000000, decel: int = 1000000,
        blocking: bool = False, timeout: float = 30.0,
    ) -> bool:
        self.direct_data_operation(OperationType.ABSOLUTE, position, speed, accel, decel)
        if blocking:
            return self._wait_motion_complete(timeout)
        return True

    def move_incremental(
        self, distance: int, speed: int = 1000,
        accel: int = 1000000, decel: int = 1000000,
        blocking: bool = False, timeout: float = 30.0,
    ) -> bool:
        self.direct_data_operation(OperationType.INCREMENTAL_CMD, distance, speed, accel, decel)
        if blocking:
            return self._wait_motion_complete(timeout)
        return True

    def move_velocity(self, speed: int, accel: int = 1000000):
        """Continuous speed operation. Positive = forward, negative = reverse."""
        self.direct_data_operation(OperationType.CONTINUOUS_SPEED, 0, speed, accel, accel)

    # ── Motor Control: Fixed I/O Commands ──

    def stop(self):
        self._set_fixed_io_bits(FixedInput.STOP)
        time.sleep(0.05)
        self._clear_fixed_io_bits(FixedInput.STOP)

    def execute_home(self, blocking: bool = True, timeout: float = 30.0) -> bool:
        self._set_fixed_io_bits(FixedInput.ZHOME)

        if not blocking:
            return True

        start = time.time()
        while time.time() - start < timeout:
            status = self.read_status()
            if status.home_complete:
                self._clear_fixed_io_bits(FixedInput.ZHOME)
                return True
            if status.alarm_active:
                self._clear_fixed_io_bits(FixedInput.ZHOME)
                raise RuntimeError(f"Alarm during homing: 0x{status.present_alarm:04X}")
            time.sleep(0.05)

        self._clear_fixed_io_bits(FixedInput.ZHOME)
        return False

    def reset_alarm(self):
        self._set_fixed_io_bits(FixedInput.ALM_RST)
        time.sleep(0.1)
        self._clear_fixed_io_bits(FixedInput.ALM_RST)

    def set_motor_free(self):
        self._set_fixed_io_bits(FixedInput.FREE)
        time.sleep(0.1)
        self._clear_fixed_io_bits(FixedInput.FREE)

    def set_excitation_on(self):
        self._clear_fixed_io_bits(FixedInput.FREE)

    def jog_forward(self):
        self._set_fixed_io_bits(FixedInput.FW_JOG_P)

    def jog_reverse(self):
        self._set_fixed_io_bits(FixedInput.RV_JOG_P)

    def jog_stop(self):
        self._clear_fixed_io_bits(FixedInput.FW_JOG_P | FixedInput.RV_JOG_P)

    # ── Parameter Read/Write ──

    def write_parameter(self, param_id: int, value: int, timeout: float = 2.0) -> bool:
        b = self._out_bits
        _write_uint16(b, 34, param_id)
        _write_int32(b, 36, value)
        _write_uint16(b, 32, 0x0001)  # WR-REQ

        start = time.time()
        while time.time() - start < timeout:
            s = self.read_status()
            if s.rw_status & 0x0001:  # WR-END
                _write_uint16(b, 32, 0)
                _write_uint16(b, 34, 0)
                _write_int32(b, 36, 0)
                return True
            time.sleep(0.01)

        _write_uint16(b, 32, 0)
        return False

    def read_parameter(self, param_id: int, timeout: float = 2.0) -> Optional[int]:
        _write_uint16(self._out_bits, 30, param_id)

        start = time.time()
        while time.time() - start < timeout:
            s = self.read_status()
            if s.read_param_id_r == param_id:
                if not (s.rw_status & 0x0004):  # RD-ERR
                    return s.read_data
                return None
            time.sleep(0.01)
        return None

    # ── Stored Data Operation ──

    def start_stored_operation(self, data_no: int = 0):
        _write_uint16(self._out_bits, 2, data_no & 0xFF)
        self._set_fixed_io_bits(FixedInput.START)
        time.sleep(0.05)
        self._clear_fixed_io_bits(FixedInput.START)

    # ── Wait Helpers ──

    def _wait_motion_complete(self, timeout: float = 30.0) -> bool:
        time.sleep(0.05)
        start = time.time()
        while time.time() - start < timeout:
            status = self.read_status()
            if status.alarm_active:
                raise RuntimeError(f"Alarm during motion: 0x{status.present_alarm:04X}")
            if status.ready and not status.moving:
                return True
            time.sleep(0.02)
        return False
