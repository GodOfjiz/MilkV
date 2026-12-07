#!/usr/bin/env python3
"""
Joystick diagnostic test for MilkV / Raspberry Pi.

- Prints raw X/Y readings in real time
- Shows min/max/avg seen over a rolling window
- Tells you when the joystick is being moved
- Prints a final summary when you exit (Ctrl+C)

Run:  python3 test_joystick_diagnose.py
"""

import RPi.GPIO as GPIO
import time
from collections import deque

GPIO.setmode(GPIO.BCM)
PIN_X = 17
PIN_Y = 27

SAMPLES = 50  # rolling window size for stats


def read_rc(pin):
    count = 0
    GPIO.setup(pin, GPIO.OUT)
    GPIO.output(pin, GPIO.LOW)
    time.sleep(0.02)
    GPIO.setup(pin, GPIO.IN)
    while GPIO.input(pin) == GPIO.LOW:
        count += 1
        if count > 8000:
            break
    return count


def stats(buf):
    if not buf:
        return 0, 0, 0
    return min(buf), max(buf), sum(buf) / len(buf)


def main():
    xs = deque(maxlen=SAMPLES)
    ys = deque(maxlen=SAMPLES)

    print("=" * 60)
    print(" JOYSTICK DIAGNOSTIC")
    print("=" * 60)
    print(" 1. Do NOT touch the joystick for ~10 seconds.")
    print("    Watch the X / Y values. This is your CENTER value.")
    print(" 2. Then move the joystick up/down/left/right and")
    print("    watch how far the values swing.")
    print(" 3. Press Ctrl+C to stop and print a summary.")
    print("=" * 60)
    print()
    print(f"{'time':>6}  {'X':>6}  {'Y':>6}   {'dX':>6}  {'dY':>6}   direction")
    print("-" * 60)

    t0 = time.monotonic()
    last_print = 0.0

    try:
        while True:
            vx = read_rc(PIN_X)
            vy = read_rc(PIN_Y)
            xs.append(vx)
            ys.append(vy)

            now = time.monotonic()
            if now - last_print >= 0.25:  # print ~4x/sec
                last_print = now
                xmin, xmax, xavg = stats(xs)
                ymin, ymax, yavg = stats(ys)

                cx = (xmin + xmax) / 2.0
                cy = (ymin + ymax) / 2.0
                dx = vx - cx
                dy = vy - cy

                # Report direction if clearly off-center (rough heuristic)
                thr = 25
                dir_parts = []
                if dx > thr:
                    dir_parts.append("RIGHT")
                elif dx < -thr:
                    dir_parts.append("LEFT")
                if dy > thr:
                    dir_parts.append("DOWN")
                elif dy < -thr:
                    dir_parts.append("UP")
                direction = " ".join(dir_parts) if dir_parts else "..."

                print(f"{now - t0:6.2f}  {vx:6d}  {vy:6d}   "
                      f"{dx:+6.1f}  {dy:+6.1f}   {direction}")

    except KeyboardInterrupt:
        print("\n\n" + "=" * 60)
        print(" SUMMARY (last {} samples)".format(SAMPLES))
        print("=" * 60)

        if xs and ys:
            xmin, xmax, xavg = stats(xs)
            ymin, ymax, yavg = stats(ys)
            print(f"  X: min={xmin:4d}  max={xmax:4d}  avg={xavg:6.2f}  "
                  f"range={xmax - xmin:4d}")
            print(f"  Y: min={ymin:4d}  max={ymax:4d}  avg={yavg:6.2f}  "
                  f"range={ymax - ymin:4d}")
            print()
            print("  If the joystick was NOT touched, the range values")
            print("  show you the amount of jitter. A small dead zone")
            print("  slightly larger than this range will stop drift.")
            print()
            print("  Suggested dead-zone radius for your code:")
            jitter = max(xmax - xmin, ymax - ymin)
            suggested = max(15, jitter // 2 + 10)
            print(f"    DEADZONE = {suggested}")
            print()
            print(f"  Suggested center values:")
            print(f"    CENTER_X = {int(xavg)}")
            print(f"    CENTER_Y = {int(yavg)}")

    finally:
        GPIO.cleanup()
        print("\nGPIO cleaned up.")


if __name__ == "__main__":
    main()
