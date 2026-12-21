"""
Ctrl-C that always gets through, also in the middle of an rclpy call.

Python runs a signal handler between two bytecodes, which can be inside rclpy
while it converts a message. A KeyboardInterrupt raised there comes out as a
RuntimeError, or disappears, so the robot would not be told to stop. Therefore
rclpy calls run inside deferred(): a signal that arrives meanwhile is kept, and
its exception is raised as soon as the block ends. Everywhere else it is raised
at once, as usual.

Call install() once, after rclpy.init(signal_handler_options=NO).
"""
from contextlib import contextmanager
import signal
import time

import rclpy

SPIN_STEP = 0.05  # s, longest wait inside one deferred rclpy call

_depth = 0
_pending = None
_exceptions = {}


def install(exceptions=None):
    """Raise exceptions[signal] on each signal (default: Ctrl-C = KeyboardInterrupt)."""
    global _pending
    _pending = None
    _exceptions.clear()
    _exceptions.update(exceptions or {signal.SIGINT: KeyboardInterrupt})
    for sig in _exceptions:
        signal.signal(sig, _on_signal)


def ignore():
    """Ignore the installed signals from now on (while shutting down)."""
    global _pending
    for sig in _exceptions:
        signal.signal(sig, signal.SIG_IGN)
    _pending = None


def _on_signal(signum, frame):
    global _pending
    exception = _exceptions[signum]
    if not _depth:
        raise exception
    if _pending is None or issubclass(exception, _pending):  # the more specific one wins
        _pending = exception


@contextmanager
def deferred():
    """Finish this block before a signal's exception is raised."""
    global _depth, _pending
    _depth += 1
    try:
        yield
    finally:
        _depth -= 1
        if not _depth and _pending is not None:
            exception, _pending = _pending, None
            raise exception


def spin_once(node, timeout_sec=SPIN_STEP):
    """Do rclpy.spin_once, without a signal breaking it."""
    with deferred():
        rclpy.spin_once(node, timeout_sec=timeout_sec)


def spin_until_done(node, future, timeout_sec):
    """Spin until `future` is done (True) or the time is up (False), in short steps."""
    end = time.monotonic() + timeout_sec
    while not future.done():
        left = end - time.monotonic()
        if left <= 0:
            return False
        spin_once(node, min(SPIN_STEP, left))
    return True
