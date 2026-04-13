#!/usr/bin/env python3
"""
Keyboard control for AZD-KEP motor via EtherNet/IP.

Controls:
  W / S     — Continuous forward / reverse
  A / D     — Incremental move -1000 / +1000 steps
  Q / E     — Decrease / Increase speed
  H         — Execute home
  SPACE     — Stop
  R         — Reset alarm
  F         — Toggle motor free (release torque)
  I         — Print current status
  ESC       — Quit
"""
import sys, os, tty, termios, select, time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from az_ethip_driver.azd_kep_ethip import AZDKEPDriver

IP = "192.168.1.242"
INCREMENTAL_STEPS = 1000
SPEED_STEP = 500
MIN_SPEED = 500
MAX_SPEED = 20000
DEFAULT_SPEED = 3000


def get_key(timeout=0.05):
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            ch = sys.stdin.read(1)
            if ch == '\x1b':
                rlist2, _, _ = select.select([sys.stdin], [], [], 0.01)
                if rlist2:
                    sys.stdin.read(2)
                return 'ESC'
            return ch
        return None
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def print_status(drv, speed):
    s = drv.read_status()
    flags = []
    if s.ready: flags.append("READY")
    if s.home_complete: flags.append("HOME")
    if s.moving: flags.append("MOVING")
    if s.in_position: flags.append("IN-POS")
    if s.alarm_active: flags.append("ALARM")
    if s.dcmd_ready: flags.append("DCMD")
    if s.torque_limit: flags.append("TLC")
    if s.set_error: flags.append("SET-ERR")
    if s.exe_error: flags.append("EXE-ERR")
    print(f"\r  Pos: {s.feedback_position:>8d}  Speed: {s.feedback_speed_hz:>6d} Hz  "
          f"Set: {speed:>5d}  ALM: 0x{s.present_alarm:04X}  [{', '.join(flags)}]"
          + " " * 10, end='', flush=True)


def main():
    drv = AZDKEPDriver(ip_address=IP)
    speed = DEFAULT_SPEED
    running = False

    print(f"Connecting to AZD-KEP at {IP} ...")
    drv.connect()
    print("Connected!\n")

    # Reset any existing alarm
    drv.reset_alarm()
    time.sleep(0.2)

    print("=" * 60)
    print("  AZD-KEP Keyboard Control")
    print("=" * 60)
    print("  W/S     Continuous forward/reverse")
    print("  A/D     Incremental -/+ 1000 steps")
    print("  Q/E     Decrease/Increase speed")
    print("  H       Home")
    print("  SPACE   Stop")
    print("  R       Reset alarm")
    print("  F       Toggle motor free")
    print("  I       Print status")
    print("  ESC     Quit")
    print("=" * 60)
    print()

    try:
        while True:
            key = get_key()

            if key is None:
                continue

            k = key.lower()

            if key == 'ESC':
                print("\n\nShutting down...")
                drv.stop()
                break

            elif k == 'w':
                drv.move_velocity(speed=speed)
                running = True
                print(f"\r  >> FORWARD at {speed} Hz" + " " * 40, end='', flush=True)

            elif k == 's':
                drv.move_velocity(speed=-speed)
                running = True
                print(f"\r  >> REVERSE at {speed} Hz" + " " * 40, end='', flush=True)

            elif k == ' ':
                drv.stop()
                running = False
                print("\r  >> STOP" + " " * 50, end='', flush=True)

            elif k == 'd':
                drv.move_incremental(distance=INCREMENTAL_STEPS, speed=speed)
                print(f"\r  >> Move +{INCREMENTAL_STEPS} steps" + " " * 30, end='', flush=True)

            elif k == 'a':
                drv.move_incremental(distance=-INCREMENTAL_STEPS, speed=speed)
                print(f"\r  >> Move -{INCREMENTAL_STEPS} steps" + " " * 30, end='', flush=True)

            elif k == 'e':
                speed = min(speed + SPEED_STEP, MAX_SPEED)
                print(f"\r  >> Speed: {speed} Hz" + " " * 40, end='', flush=True)

            elif k == 'q':
                speed = max(speed - SPEED_STEP, MIN_SPEED)
                print(f"\r  >> Speed: {speed} Hz" + " " * 40, end='', flush=True)

            elif k == 'h':
                print("\r  >> Homing..." + " " * 50, end='', flush=True)
                try:
                    drv.execute_home(blocking=True, timeout=30.0)
                    print("\r  >> Home complete!" + " " * 40, end='', flush=True)
                except RuntimeError as e:
                    print(f"\r  >> Home failed: {e}" + " " * 20, end='', flush=True)

            elif k == 'r':
                drv.reset_alarm()
                print("\r  >> Alarm reset" + " " * 40, end='', flush=True)

            elif k == 'f':
                drv.set_motor_free()
                print("\r  >> Motor FREE (torque released)" + " " * 20, end='', flush=True)

            elif k == 'i':
                print()
                print_status(drv, speed)
                print()

    except KeyboardInterrupt:
        print("\n\nInterrupted.")
        drv.stop()
    finally:
        drv.disconnect()
        print("Disconnected.")


if __name__ == "__main__":
    main()
