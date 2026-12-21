"""Cancelling MoveIt's way home, with a fake MoveIt."""
from arm_motion_demos import interrupts
from arm_motion_player.robot import Robot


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
    assert log == ['hold', 'cancel', 'wait for the end']


def test_a_refused_goal_needs_no_cancel():
    log = []
    fake_robot(log)._cancel_moveit(Done(Goal(log, accepted=False)))
    assert log == ['hold']


def test_a_silent_moveit_is_reported(monkeypatch):
    monkeypatch.setattr(interrupts, 'spin_until_done', lambda node, future, timeout: False)
    log = []
    fake_robot(log)._cancel_moveit(Done())
    assert log[0] == 'hold' and 'may still move' in log[1]
