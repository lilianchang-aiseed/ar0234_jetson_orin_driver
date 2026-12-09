#!/usr/bin/env python3

import argparse
import signal
import sys
import time

import Jetson.GPIO as GPIO


running = True


def stop_handler(signum, frame):
    global running
    running = False


def parse_args():
    parser = argparse.ArgumentParser(
        description="Generate periodic trigger pulses from a Jetson GPIO pin."
    )

    parser.add_argument(
        "--pin",
        type=int,
        required=True,
        help="Physical pin number on the 40-pin header when using board mode.",
    )

    parser.add_argument(
        "--hz",
        type=float,
        required=True,
        help="Trigger frequency in Hz, for example 30.",
    )

    parser.add_argument(
        "--pulse-us",
        type=float,
        default=0.5,
        help="HIGH pulse width in microseconds. Default: 0.5 us.",
    )

    parser.add_argument(
        "--count",
        type=int,
        default=0,
        help="Number of pulses. 0 means continuous output.",
    )

    return parser.parse_args()


def wait_until_ns(target_ns):
    """
    Sleep most of the remaining time, then busy-wait near the target.
    This reduces, but does not eliminate, Linux userspace timing jitter.
    """
    while True:
        now_ns = time.perf_counter_ns()
        remaining_ns = target_ns - now_ns

        if remaining_ns <= 0:
            return

        if remaining_ns > 200_000:
            time.sleep((remaining_ns - 100_000) / 1_000_000_000)
        else:
            pass


def main():
    global running

    args = parse_args()

    if args.hz <= 0:
        print("Error: --hz must be greater than 0.", file=sys.stderr)
        return 1

    if args.pulse_us <= 0:
        print("Error: --pulse-us must be greater than 0.", file=sys.stderr)
        return 1

    if args.count < 0:
        print("Error: --count cannot be negative.", file=sys.stderr)
        return 1

    period_ns = round(1_000_000_000 / args.hz)
    pulse_ns = round(args.pulse_us * 1_000)

    if pulse_ns >= period_ns:
        print(
            "Error: pulse width must be shorter than one period.\n"
            f"Period = {period_ns / 1_000_000:.6f} ms, "
            f"pulse width = {args.pulse_us:.3f} us.",
            file=sys.stderr,
        )
        return 1

    signal.signal(signal.SIGINT, stop_handler)
    signal.signal(signal.SIGTERM, stop_handler)

    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BOARD)

    try:
        GPIO.setup(args.pin, GPIO.OUT, initial=GPIO.LOW)

        print(
            f"GPIO physical pin : {args.pin}\n"
            f"Frequency         : {args.hz} Hz\n"
            f"Period            : {period_ns / 1_000_000:.6f} ms\n"
            f"HIGH pulse width  : {args.pulse_us} us\n"
            f"Pulse count       : "
            f"{'continuous' if args.count == 0 else args.count}"
        )

        generated = 0
        next_start_ns = time.perf_counter_ns()

        while running and (args.count == 0 or generated < args.count):
            wait_until_ns(next_start_ns)

            GPIO.output(args.pin, GPIO.HIGH)
            high_end_ns = time.perf_counter_ns() + pulse_ns
            wait_until_ns(high_end_ns)
            GPIO.output(args.pin, GPIO.LOW)

            generated += 1
            next_start_ns += period_ns

            now_ns = time.perf_counter_ns()

            if now_ns > next_start_ns + period_ns:
                missed_periods = (now_ns - next_start_ns) // period_ns
                next_start_ns += missed_periods * period_ns

        print(f"\nStopped. Generated {generated} pulses.")

    except RuntimeError as error:
        print(f"GPIO error: {error}", file=sys.stderr)
        return 1

    finally:
        try:
            GPIO.output(args.pin, GPIO.LOW)
        except Exception:
            pass

        GPIO.cleanup()

    return 0


if __name__ == "__main__":
    sys.exit(main())
