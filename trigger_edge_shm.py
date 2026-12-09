#!/usr/bin/env python3
"""
trigger_edge_shm.py

Shared-memory ring buffer for exporting the real GPIO trigger edge times
from gpio_i2c_trigger.py to any number of independent reader processes
(e.g. multi_mipi_camera_raw_ar0234_trigger.py), without a ROS or network
dependency in the trigger script itself.

Both sides use time.monotonic_ns()-comparable timestamps: on Linux/CPython,
time.perf_counter_ns() and time.monotonic_ns() are backed by the same
CLOCK_MONOTONIC, so values recorded in one process are directly comparable
to values recorded in another, with no clock-offset conversion needed.

Layout: an 8-byte header holding the most recently written sequence number
(-1 if none yet), followed by RING_SLOTS fixed-size slots of (seq, edge_ns).
The writer always writes a slot's payload before advancing the header, and
readers verify the slot they read still carries the sequence number they
expect — this catches a reader getting lapped by the writer, which is the
only realistic failure mode at this rate (one write per trigger period).
A read racing a write mid-copy is not fully guarded against, but at 16
bytes and ~20 Hz the odds of observing a torn read are negligible, and the
one-time read-side effect being missed can't persist since the ring
is mapped and read fresh.
"""

import struct
from multiprocessing import resource_tracker, shared_memory

SHM_NAME = "ar0234_trigger_edges"
RING_SLOTS = 32

_HEADER_FMT = "q"
_HEADER_SIZE = struct.calcsize(_HEADER_FMT)
_SLOT_FMT = "Qq"
_SLOT_SIZE = struct.calcsize(_SLOT_FMT)
SHM_SIZE = _HEADER_SIZE + RING_SLOTS * _SLOT_SIZE


class TriggerEdgeWriter:
    """Owned by gpio_i2c_trigger.py. One writer at a time."""

    def __init__(self):
        try:
            self._shm = shared_memory.SharedMemory(
                name=SHM_NAME, create=True, size=SHM_SIZE
            )
        except FileExistsError:
            # Stale segment from a previous ungraceful exit (SIGKILL etc).
            # Safe to reuse: readers only trust slots reachable from the
            # header we're about to overwrite.
            self._shm = shared_memory.SharedMemory(name=SHM_NAME, create=False)
        struct.pack_into(_HEADER_FMT, self._shm.buf, 0, -1)

    def write_edge(self, seq: int, edge_ns: int):
        slot = seq % RING_SLOTS
        offset = _HEADER_SIZE + slot * _SLOT_SIZE
        struct.pack_into(_SLOT_FMT, self._shm.buf, offset, seq, edge_ns)
        struct.pack_into(_HEADER_FMT, self._shm.buf, 0, seq)

    def close(self):
        self._shm.close()
        try:
            self._shm.unlink()
        except FileNotFoundError:
            pass


class TriggerEdgeReader:
    """One per consumer. Opens lazily/best-effort: it's fine to construct
    this before gpio_i2c_trigger.py has started, or while it's down for a
    retry — every call just reports "no data yet" until it reappears."""

    def __init__(self):
        self._shm = None

    def _ensure_open(self) -> bool:
        if self._shm is not None:
            return True
        try:
            self._shm = shared_memory.SharedMemory(name=SHM_NAME, create=False)
        except FileNotFoundError:
            return False
        # A reader never owns this segment's lifecycle -- the writer does,
        # and calls unlink() itself on exit. Without this, CPython's
        # resource_tracker registers every SharedMemory a process opens,
        # even attach-only ones, and unlinks it out from under the writer
        # (and every other reader) the moment THIS reader process exits or
        # crashes -- for a segment it never created. See bpo-38119.
        resource_tracker.unregister(self._shm._name, "shared_memory")
        return True

    def _latest_seq(self):
        if not self._ensure_open():
            return None
        (seq,) = struct.unpack_from(_HEADER_FMT, self._shm.buf, 0)
        return None if seq < 0 else seq

    def _read_slot(self, seq: int):
        slot = seq % RING_SLOTS
        offset = _HEADER_SIZE + slot * _SLOT_SIZE
        return struct.unpack_from(_SLOT_FMT, self._shm.buf, offset)

    def edge_at_or_before(self, capture_ns: int, max_lookback: int = RING_SLOTS - 1):
        """Most recent (seq, edge_ns) with edge_ns <= capture_ns, or None if
        the writer isn't up, has no data yet, or nothing that old survives
        in the ring (shouldn't happen for a live, healthy trigger)."""
        seq = self._latest_seq()
        if seq is None:
            return None

        for _ in range(max_lookback + 1):
            if seq < 0:
                return None
            slot_seq, edge_ns = self._read_slot(seq)
            if slot_seq != seq:
                return None  # lapped by the writer mid-scan; try again next frame
            if edge_ns <= capture_ns:
                return (seq, edge_ns)
            seq -= 1
        return None

    def period_ns(self, span: int = RING_SLOTS - 1):
        """Median interval between consecutive edges over the last `span`
        edges, or None if fewer than 3 are available. The median ignores the
        occasional skipped/late pulse."""
        seq = self._latest_seq()
        if seq is None:
            return None
        times = []
        for s in range(seq, max(seq - span, -1), -1):
            slot_seq, edge_ns = self._read_slot(s)
            if slot_seq != s:
                break  # lapped by the writer
            times.append(edge_ns)
        if len(times) < 3:
            return None
        gaps = sorted(a - b for a, b in zip(times, times[1:]))
        return gaps[len(gaps) // 2]

    def close(self):
        if self._shm is not None:
            self._shm.close()
            self._shm = None
