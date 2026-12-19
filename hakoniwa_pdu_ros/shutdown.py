"""Cooperative SIGINT handling for the two bridge entry points."""

from contextlib import contextmanager
import signal
import threading


@contextmanager
def shutdown_requested():
    """Keep repeated interrupts out of endpoint and executor teardown."""
    requested = False

    def request_stop(signum, frame):
        nonlocal requested
        requested = True

    if threading.current_thread() is not threading.main_thread():
        # Embedded callers own signal handling on their main thread.
        yield lambda: False
        return

    previous = signal.signal(signal.SIGINT, request_stop)
    try:
        yield lambda: requested
    finally:
        signal.signal(signal.SIGINT, previous)
