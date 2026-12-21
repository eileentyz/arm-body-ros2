"""Ctrl-C handling: real signals, sent in the middle of (fake) rclpy calls."""
import os
import signal

from arm_motion_demos import interrupts
import pytest


class Ended(KeyboardInterrupt):
    pass


@pytest.fixture(autouse=True)
def handlers():
    before = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}
    interrupts.install({signal.SIGINT: KeyboardInterrupt, signal.SIGTERM: Ended})
    yield
    interrupts.ignore()
    for sig, handler in before.items():
        signal.signal(sig, handler)


def press(sig=signal.SIGINT):
    os.kill(os.getpid(), sig)


def test_raised_at_once_outside_rclpy_calls():
    with pytest.raises(KeyboardInterrupt):
        press()


def test_a_call_is_finished_first_then_it_is_raised():
    done = []
    with pytest.raises(KeyboardInterrupt):
        with interrupts.deferred():
            with interrupts.deferred():
                press()
                done.append('inner')
            done.append('outer')
    assert done == ['inner', 'outer']
    with interrupts.deferred():  # raised once, not again
        pass


def test_a_call_that_swallows_exceptions_does_not_lose_it(monkeypatch):
    def spin_once(node, timeout_sec):
        try:
            press()
        except BaseException:  # what rclpy's message conversion can do
            raise RuntimeError('Unable to convert call argument')
    monkeypatch.setattr(interrupts.rclpy, 'spin_once', spin_once)
    with pytest.raises(KeyboardInterrupt):
        interrupts.spin_once(None)


def test_the_more_specific_signal_wins():
    for order in ((signal.SIGINT, signal.SIGTERM), (signal.SIGTERM, signal.SIGINT)):
        with pytest.raises(Ended):
            with interrupts.deferred():
                for sig in order:
                    press(sig)


def test_ignore_while_shutting_down():
    interrupts.ignore()
    press()
    press(signal.SIGTERM)


def test_spin_until_done_stops_at_a_signal_and_at_the_timeout(monkeypatch):
    class Never:
        def done(self):
            return False
    calls = []
    monkeypatch.setattr(interrupts.rclpy, 'spin_once', lambda n, timeout_sec: calls.append(1))
    assert interrupts.spin_until_done(None, Never(), 0.02) is False and calls
    monkeypatch.setattr(interrupts.rclpy, 'spin_once', lambda n, timeout_sec: press())
    with pytest.raises(KeyboardInterrupt):
        interrupts.spin_until_done(None, Never(), 5.0)
