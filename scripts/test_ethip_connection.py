#!/usr/bin/env python3
"""
Standalone test for AZD-KEP EtherNet/IP connection.
Run: python3 test_ethip_connection.py --ip 192.168.1.242
"""
import argparse, sys, os, time
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from az_ethip_driver.azd_kep_ethip import AZDKEPDriver

def main():
    p = argparse.ArgumentParser(description="Test AZD-KEP EtherNet/IP")
    p.add_argument("--ip", default="192.168.1.242", help="Driver IP address")
    args = p.parse_args()

    print("=" * 60)
    print("  AZD-KEP EtherNet/IP Connection Test")
    print(f"  Target: {args.ip}")
    print("=" * 60)

    drv = AZDKEPDriver(ip_address=args.ip)

    print("\n[1/5] Opening I/O connection...")
    try:
        drv.connect()
        print("  ✓ Class 1 I/O connection established")
    except Exception as e:
        print(f"  ✗ FAILED: {e}")
        print("  Check: IP address, Ethernet cable, driver power, network config")
        sys.exit(1)

    print("\n[2/5] Resetting alarm...")
    try:
        drv.reset_alarm()
        time.sleep(0.3)
        s = drv.read_status()
        if s.alarm_active:
            print(f"  ⚠ Alarm still active: 0x{s.present_alarm:04X}")
        else:
            print("  ✓ No active alarm")
    except Exception as e:
        print(f"  ✗ Error: {e}")

    print("\n[3/5] Reading status...")
    try:
        s = drv.read_status()
        flags = []
        if s.ready: flags.append("READY")
        if s.home_complete: flags.append("HOME-END")
        if s.moving: flags.append("MOVE")
        if s.in_position: flags.append("IN-POS")
        if s.alarm_active: flags.append("ALM-A")
        if s.dcmd_ready: flags.append("DCMD-RDY")
        if s.torque_limit: flags.append("TLC")
        print(f"  Fixed I/O: 0x{s.fixed_io_out:04X}")
        print(f"  Flags: {', '.join(flags) if flags else '(none)'}")
        print(f"  Alarm: 0x{s.present_alarm:04X}")
    except Exception as e:
        print(f"  ✗ Error: {e}")

    print("\n[4/5] Reading position data...")
    try:
        print(f"  Feedback position: {s.feedback_position} steps")
        print(f"  Command position:  {s.command_position} steps")
        print(f"  Feedback speed:    {s.feedback_speed_hz} Hz")
        print(f"  Torque:            {s.torque_monitor}%")
    except Exception as e:
        print(f"  ✗ Error: {e}")

    print("\n[5/5] Motor test (short jog)...")
    try:
        pos_before = s.feedback_position
        drv.move_velocity(speed=1000, accel=500000)
        time.sleep(0.5)
        drv.stop()
        time.sleep(0.3)
        s2 = drv.read_status()
        pos_after = s2.feedback_position
        delta = pos_after - pos_before
        if abs(delta) > 10:
            print(f"  ✓ Motor moved {delta} steps ({pos_before} → {pos_after})")
        else:
            print(f"  ⚠ Motor barely moved (delta={delta}). Check mechanical connection.")
    except Exception as e:
        print(f"  ✗ Error: {e}")

    drv.disconnect()
    print("\n" + "=" * 60)
    print("  Test complete! Ready to launch ROS2 node.")
    print("=" * 60)

if __name__ == "__main__":
    main()
