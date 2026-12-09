#!/usr/bin/env python3
"""Pulse or hold HIGH on one AIR6N0 GPIO-expander output (AR0234 TRIG)."""
import argparse
import os
import signal
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from trigger_edge_shm import SHM_NAME, TriggerEdgeWriter  # noqa: E402

running = True

I2C_BUS = 1
I2C_ADDR = 0x20
I2C_REG = 0x00

# AIR6N0-C-MB NX V1.4 10-pin Header
PIN_BITS = {
    5: 0x01,  # GPIO1
    6: 0x02,  # GPIO2
    7: 0x04,  # GPIO3
    8: 0x08,  # GPIO4
}


def stop_handler(signum, frame):
    global running
    running = False


def parse_args():
    parser = argparse.ArgumentParser(
        description="Output periodic trigger pulses or continuously HIGH from AIR6N0 10-pin header."
    )
    parser.add_argument(
        "--pin", type=int, required=True, choices=[5, 6, 7, 8],
        help="Physical pin number: 5, 6, 7, or 8.",
    )
    parser.add_argument(
        "--always-high", action="store_true",
        help="Hold selected output HIGH until Ctrl+C/SIGTERM; --hz/--pulse-us/--count are ignored.",
    )
    parser.add_argument(
        "--hz", type=float, default=None,
        help="Pulse frequency (required unless --always-high).",
    )
    parser.add_argument(
        "--pulse-us", type=float, default=500.0,
        help="Requested HIGH pulse duration in microseconds. Default: 500 us.",
    )
    parser.add_argument(
        "--count", type=int, default=0,
        help="Pulse count (0 means continuous pulses). Ignored with --always-high.",
    )
    return parser.parse_args()


def write_expander(value):
    subprocess.run(
        ["i2cset", "-y", str(I2C_BUS), hex(I2C_ADDR), hex(I2C_REG), hex(value)],
        check=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


def wait_until_ns(target_ns):
    while True:
        now_ns = time.perf_counter_ns()
        remaining_ns = target_ns - now_ns
        if remaining_ns <= 0:
            return
        if remaining_ns > 2_000_000:
            time.sleep((remaining_ns - 1_000_000) / 1_000_000_000)


def main():
    global running
    args = parse_args()

    if not args.always_high:
        if args.hz is None or args.hz <= 0:
            print("Error: --hz must be greater than 0 in pulse mode.", file=sys.stderr)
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

    bit = PIN_BITS[args.pin]
    signal.signal(signal.SIGINT, stop_handler)
    signal.signal(signal.SIGTERM, stop_handler)

    # A single edge on transition LOW -> HIGH will be exported in --always-high mode.
    edge_writer = TriggerEdgeWriter()

    try:
        write_expander(0x00)
        print(
            f"GPIO physical pin : {args.pin}\n"
            f"I2C bus/address   : {I2C_BUS} / 0x{I2C_ADDR:02X}\n"
            f"GPIO bit mask     : 0x{bit:02X}\n"
            f"Mode              : {'ALWAYS HIGH' if args.always_high else 'PERIODIC PULSES'}\n"
            f"Edge export       : shared memory '{SHM_NAME}'",
            flush=True,
        )

        if args.always_high:
            if args.hz is not None or args.count != 0 or args.pulse_us != 500.0:
                print("Note: --hz, --pulse-us and --count have no effect in --always-high mode.")
            write_expander(bit)
            edge_writer.write_edge(0, time.perf_counter_ns())
            print("Pin HIGH; holding until Ctrl+C/SIGTERM. SHM receives only one rising edge.", flush=True)
            while running:
                time.sleep(0.2)
        else:
            print(
                f"Frequency         : {args.hz} Hz\n"
                f"Period            : {period_ns / 1_000_000:.6f} ms\n"
                f"HIGH pulse width  : {args.pulse_us} us\n"
                f"Pulse count       : {'continuous' if args.count == 0 else args.count}",
                flush=True,
            )

            generated = 0
            next_start_ns = time.perf_counter_ns()
            while running and (args.count == 0 or generated < args.count):
                wait_until_ns(next_start_ns)
                if not running:
                    break
                write_expander(bit)
                edge_ns = time.perf_counter_ns()
                edge_writer.write_edge(generated, edge_ns)
                wait_until_ns(edge_ns + pulse_ns)
                write_expander(0x00)
                generated += 1
                next_start_ns += period_ns
                now_ns = time.perf_counter_ns()
                if now_ns > next_start_ns + period_ns:
                    missed_periods = (now_ns - next_start_ns) // period_ns
                    next_start_ns += missed_periods * period_ns
            print(f"\nStopped. Generated {generated} pulses.")

    except subprocess.CalledProcessError as error:
        print(f"I2C error: {error}", file=sys.stderr)
        return 1
    finally:
        try:
            write_expander(0x00)
            print("Pin returned LOW.")
        except Exception as exc:
            print(f"WARNING: failed to return expander LOW: {exc}", file=sys.stderr)
        edge_writer.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
