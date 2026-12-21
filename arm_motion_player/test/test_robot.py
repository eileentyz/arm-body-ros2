"""Cancelling MoveIt's way home, with a fake MoveIt."""
import os
import signal

from arm_motion_demos import interrupts
from arm_motion_demos import motions as m
from arm_motion_player.robot import Robot
import numpy as np
import pytest


class Done:
    def __init__(self, value=None):
        self.value = value

    def done(self):
        return True

    def result(self):
        return self.value


class Goal:
    def __init__(self, log, accepted=True):
        self.log, self.accepted = log, accepted

    def cancel_goal_async(self):
        self.log.append('cancel')

    def get_result_async(self):
        self.log.append('wait for the end')
        return Done()


def fake_robot(log):
    robot = Robot.__new__(Robot)  # no ROS: only what _cancel_moveit uses
    robot.node, robot.out = None, log.append
    robot.ex = type('Ex', (), {'hold': lambda self, reason: log.append('hold')})()
    return robot


def test_the_arms_hold_first_then_moveit_is_cancelled():
    log = []
    fake_robot(log)._cancel_moveit(Done(Goal(log)))
    assert log == ['hold', 'wait for the end', 'cancel']


def test_a_refused_goal_needs_no_cancel():
    log = []
    fake_robot(log)._cancel_moveit(Done(Goal(log, accepted=False)))
    assert log == ['hold']


def test_a_silent_moveit_is_reported(monkeypatch):
    monkeypatch.setattr(interrupts, 'spin_until_done', lambda node, future, timeout: False)
    log = []
    fake_robot(log)._cancel_moveit(Done())
    assert log[0] == 'hold' and 'may still move' in log[1]


def test_a_missed_cancel_is_repeated_with_a_hold(monkeypatch):
    answers = iter([True, False, False, True])  # the goal is accepted; two cancels are missed
    monkeypatch.setattr(interrupts, 'spin_until_done', lambda *args: next(answers))
    log = []
    fake_robot(log)._cancel_moveit(Done(Goal(log)))
    assert log == ['hold', 'wait for the end', 'cancel', 'hold', 'cancel', 'hold', 'cancel']


def test_ctrl_c_while_the_goal_is_being_sent_cancels_it():
    log = []
    robot = fake_robot(log)
    robot.home = np.zeros(len(m.JOINTS))

    class MoveGroup:
        def wait_for_server(self, timeout_sec):
            return True

        def send_goal_async(self, goal):
            os.kill(os.getpid(), signal.SIGINT)
            log.append('sent')
            return Done(Goal(log))
    robot.move_group = MoveGroup()
    before = signal.getsignal(signal.SIGINT)
    interrupts.install()
    try:
        with pytest.raises(KeyboardInterrupt):
            robot._moveit_home(0.5, None)
    finally:
        interrupts.ignore()
        signal.signal(signal.SIGINT, before)
    assert log == ['sent', 'hold', 'wait for the end', 'cancel']
    assert robot.busy is False
