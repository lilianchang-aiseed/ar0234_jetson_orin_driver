#!/usr/bin/env python3
"""gpio_i2c_trigger.py -- periodic camera trigger pulses from the AIR6N0 10-pin header (I2C GPIO expander 0x20, bus 1).

2026-11-25 (Ray, after the 11-25 flights): the expander is now written IN-PROCESS (/dev/i2c-1, one open fd, a 2-byte
write = what `i2cset -y 1 0x20 0x00 <v>` sends) instead of fork+exec of i2cset twice per pulse, and the edge is stamped
right after that write returns. Before, the stamp was taken after the whole i2cset process exited (~4 ms, up to 7 ms
at full clocks, much more under the Orin's oc3 over-current throttle at 730 MHz), so it landed ms after the real
pulse; in flight all three cameras then looked mistimed together and the sync guard stopped publishing.
  - an I2C write error no longer ends the script (that stopped every camera): the pulse is skipped, counted, reported
  - one status line per minute: pulses, late starts, write time p50/max, slow writes, errors
  - --subprocess: the old i2cset path, for comparison only
Run it at real-time priority (Ray): sudo chrt -f -p 50 $(pgrep -f gpio_i2c_trigger.py)
"""

import argparse
import fcntl
import gc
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
        description="Generate periodic trigger pulses from AIR6N0 10-pin GPIO header."
    )

    parser.add_argument(
        "--pin",
        type=int,
        required=True,
        choices=[5, 6, 7, 8],
        help="Physical pin number on AIR6N0 10-pin header: 5, 6, 7, or 8.",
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
        default=500.0,
        help="Requested HIGH pulse width in microseconds. Default: 5000 us.",
    )

    parser.add_argument(
        "--count",
        type=int,
        default=0,
        help="Number of pulses. 0 means continuous output.",
    )

    parser.add_argument(
        "--invert",
        action="store_true",
        help="Inverting output stage on the header (pin idles HIGH when the expander bit is 0): "
             "keep the bit set while idle and clear it for the pulse, so the pin outputs a HIGH pulse.",
    )

    parser.add_argument(
        "--subprocess",
        action="store_true",
        help="old behaviour (fork+exec i2cset per write, stamp after it exits), for comparison only",
    )

    return parser.parse_args()


I2C_SLAVE = 0x0703                  # linux/i2c-dev.h
SLOW_WRITE_NS = 1_500_000           # a 2-byte write at 100 kHz is ~0.3 ms; longer = preempted / throttled, stamp uncertain
_fd = None


def open_expander():
    global _fd
    _fd = os.open(f"/dev/i2c-{I2C_BUS}", os.O_RDWR)
    fcntl.ioctl(_fd, I2C_SLAVE, I2C_ADDR)


def write_expander_fd(value):
    os.write(_fd, bytes((I2C_REG, value)))


def write_expander_subprocess(value):
    subprocess.run(
        [
            "i2cset",
            "-y",
            str(I2C_BUS),
            hex(I2C_ADDR),
            hex(I2C_REG),
            hex(value),
        ],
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

    bit = PIN_BITS[args.pin]
    # expander values that put the PIN low (idle) / high (pulse)
    idle, active = (bit, 0x00) if args.invert else (0x00, bit)

    signal.signal(signal.SIGINT, stop_handler)
    signal.signal(signal.SIGTERM, stop_handler)

    if args.subprocess:
        write_expander = write_expander_subprocess
        write_mode = "subprocess i2cset per write (old; stamp after the process exits)"
    else:
        open_expander()
        write_expander = write_expander_fd
        write_mode = f"in-process /dev/i2c-{I2C_BUS} write, stamp at the write"

    edge_writer = TriggerEdgeWriter()

    try:
        # Initial LOW
        write_expander(idle)

        print(
            f"GPIO physical pin : {args.pin}\n"
            f"I2C bus/address   : {I2C_BUS} / 0x{I2C_ADDR:02X}\n"
            f"GPIO bit mask     : 0x{bit:02X}\n"
            f"Frequency         : {args.hz} Hz\n"
            f"Period            : {period_ns / 1_000_000:.6f} ms\n"
            f"HIGH pulse width  : {args.pulse_us} us\n"
            f"Pulse count       : "
            f"{'continuous' if args.count == 0 else args.count}\n"
            f"Output inverted   : {'yes (idle bit set, pulse clears it)' if args.invert else 'no'}\n"
            f"I2C write         : {write_mode}\n"
            f"Edge export       : shared memory '{SHM_NAME}'",
            flush=True,
        )

        gc.disable()                    # no collector pauses inside the pulse loop (it allocates no cycles)
        generated = 0                   # pulses whose edge was exported (edge seq stays contiguous)
        next_start_ns = time.perf_counter_ns()
        # per-minute stats
        stat_t0 = next_start_ns
        n_pulses = n_late = n_slow = n_err = n_missed = 0
        write_ns = []
        last_err = ""

        while running and (args.count == 0 or generated < args.count):
            wait_until_ns(next_start_ns)

            # HIGH: the pin changes at the end of this write; stamp right after it returns
            t0 = time.perf_counter_ns()
            try:
                write_expander(active)
                ok = True
            except (OSError, subprocess.CalledProcessError) as error:
                ok = False
                n_err += 1
                last_err = repr(error)
            edge_ns = time.perf_counter_ns()
            if ok:
                edge_writer.write_edge(generated, edge_ns)
                generated += 1
                n_pulses += 1
                dt = edge_ns - t0
                write_ns.append(dt)
                if dt > SLOW_WRITE_NS:
                    n_slow += 1
                if t0 - next_start_ns > 1_000_000:
                    n_late += 1

            wait_until_ns(edge_ns + pulse_ns)

            # LOW (retried on the next pulse's idle write if it fails)
            try:
                write_expander(idle)
            except (OSError, subprocess.CalledProcessError) as error:
                n_err += 1
                last_err = repr(error)

            next_start_ns += period_ns
            now_ns = time.perf_counter_ns()
            if now_ns > next_start_ns + period_ns:
                missed_periods = (now_ns - next_start_ns) // period_ns
                n_missed += missed_periods
                next_start_ns += missed_periods * period_ns

            if now_ns - stat_t0 >= 60_000_000_000:
                w = sorted(write_ns) or [0]
                print(
                    f"{time.strftime('%H:%M:%S')} trigger: {n_pulses} pulses/60 s, write p50 {w[len(w) // 2] / 1e6:.2f} "
                    f"max {w[-1] / 1e6:.2f} ms, slow (>{SLOW_WRITE_NS / 1e6:.1f} ms) {n_slow}, late start (>1 ms) {n_late}, "
                    f"missed periods {n_missed}, I2C errors {n_err}" + (f" (last {last_err})" if n_err else ""),
                    flush=True,
                )
                stat_t0 = now_ns
                n_pulses = n_late = n_slow = n_err = n_missed = 0
                write_ns = []

        print(f"\nStopped. Generated {generated} pulses.")

    finally:
        try:
            write_expander(idle)
        except Exception:
            pass
        edge_writer.close()
        if _fd is not None:
            os.close(_fd)

    return 0


if __name__ == "__main__":
    sys.exit(main())