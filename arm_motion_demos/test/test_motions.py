"""Offline tests of the gestures: limits, home, geometry and parameter checks."""
import math

from arm_motion_demos import geometry
from arm_motion_demos import motion_library as ml
from arm_motion_demos import motions as m
import numpy as np
import pytest

share = pytest.importorskip('ament_index_python.packages').get_package_share_directory
xacro = pytest.importorskip('xacro')
yaml = pytest.importorskip('yaml')


@pytest.fixture(scope='module')
def urdf():
    path = share('arm_body_v2_description') + '/urdf/arm_body_v2.urdf.xacro'
    return xacro.process_file(path).toxml()


@pytest.fixture(scope='module')
def limits(urdf):
    with open(share('arm_body_moveit_config') + '/config/joint_limits.yaml') as f:
        return m.parse_limits(urdf, yaml.safe_load(f))


@pytest.fixture(scope='module')
def home():
    with open(share('arm_body_moveit_config') + '/config/arm_body_v2.srdf') as f:
        return m.parse_home(f.read())


@pytest.fixture(scope='module')
def library():
    lib, problems = ml.load_library([ml.builtin_folder()])
    assert problems == []
    return lib


@pytest.fixture(scope='module')
def gestures(library, home, limits):
    return {
        'wave_a': library['wave'].build(home, limits, {'arm': 'left'}),
        'wave_b': library['wave'].build(home, limits, {'arm': 'right'}),
        'dance67': library['dance67'].build(home, limits),
        'ymca': library['ymca'].build(home, limits),
        'babyshark': library['babyshark'].build(home, limits),
        'robot_freeze': library['robot_freeze'].build(home, limits),
        'chicken_dance': library['chicken_dance'].build(home, limits),
        'chicken_clap': library['chicken_dance'].build(home, limits, {'clap': True}),
    }


GESTURES = ['wave_a', 'wave_b', 'dance67', 'ymca', 'chicken_dance', 'chicken_clap',
            'babyshark', 'robot_freeze']


def dance(library, home, limits, **values):
    return library['dance67'].build(home, limits, values)


def dance_max_tempo(amplitude, limits):
    """Fastest tempo within dance67.yaml's max_acceleration (0.85), from first principles."""
    share_of = {'joint1': 0.4, 'joint3': 1.0, 'joint5': 1.2}
    omega = min(math.sqrt(0.85 * limits.acceleration[m.INDEX[f'l_{j}']] / (k * amplitude))
                for j, k in share_of.items())
    return 2 * 60 * omega / (2 * math.pi)


def joint(motion, name):
    return motion.q[:, m.INDEX[name]]


def phase_samples(motion, label):
    """Select the samples of the phase whose label starts with `label`."""
    starts = [t for t, _ in motion.phases] + [motion.duration]
    for i, (t, text) in enumerate(motion.phases):
        if text.startswith(label):
            return (motion.t >= t) & (motion.t < starts[i + 1])
    raise AssertionError(f'no phase {label!r} in {[p for _, p in motion.phases]}')


# --- home ------------------------------------------------------------------------
def test_home_is_the_srdf_home(home):
    assert home == pytest.approx(np.zeros(len(m.JOINTS)))  # the CAD's rest pose


def test_home_is_inside_the_safe_limits(home, limits):
    assert m.validate(m.Motion(np.zeros(1), home[None, :], []), limits) == []


def test_limits_come_from_urdf_and_moveit(limits):
    i, wrist, finger = (m.INDEX[j] for j in ('l_joint2', 'l_joint5', 'l_joint7'))
    assert (limits.lower[i], limits.upper[i]) == pytest.approx((-3.1416, 3.1416))
    assert limits.velocity[i] == pytest.approx(7.87)       # STS3250
    assert limits.velocity[wrist] == pytest.approx(4.72)   # STS3215
    # joint_limits.yaml keeps the fingers from swinging through the palm
    assert (limits.lower[finger], limits.upper[finger]) == pytest.approx((-1.57, 0.02))
    assert limits.acceleration == pytest.approx(np.full(len(m.JOINTS), 3.0))


# --- every gesture ---------------------------------------------------------------
@pytest.mark.parametrize('name', GESTURES)
def test_gesture_respects_limits(gestures, limits, name):
    assert m.validate(gestures[name], limits) == []


@pytest.mark.parametrize('name', GESTURES)
def test_gesture_starts_and_ends_at_rest_at_home(gestures, home, name):
    motion = gestures[name]
    assert motion.q[0] == pytest.approx(home, abs=1e-12)
    assert motion.q[-1] == pytest.approx(home, abs=1e-12)
    vel = motion.velocities()
    assert np.abs(vel[:3]).max() < 0.01 and np.abs(vel[-3:]).max() < 0.01


@pytest.mark.parametrize('name', GESTURES)
def test_gesture_waypoints_are_monotonic_and_end_at_rest(gestures, name):
    t, q, v, a = gestures[name].waypoints()
    assert t[0] == 0.0 and np.all(np.diff(t) > 0) and np.diff(t).max() <= 0.05 + 1e-9
    assert np.abs(v[-1]).max() == 0.0 and np.abs(a[-1]).max() == 0.0
    assert q[-1] == pytest.approx(gestures[name].q[-1])


@pytest.mark.parametrize('name', GESTURES)
def test_gesture_clears_floor_body_and_other_arm(gestures, urdf, name):
    """Collision-mesh FK every 0.3 s: home itself hangs ~5 cm above the floor."""
    robot = geometry.Robot(urdf, share('arm_body_v2_description'))
    motion = gestures[name]
    worst = np.full(4, np.inf)
    for i in range(0, len(motion.t), 30):
        worst = np.minimum(worst, robot.clearances(dict(zip(m.JOINTS, motion.q[i]))))
    floor, arms, a_body, b_body = worst
    assert floor >= 0.015, f'floor clearance {floor:.3f} m'
    assert arms >= 0.05, f'arm-arm distance {arms:.3f} m'
    assert min(a_body, b_body) >= 0.02, f'arm-body distance {a_body:.3f}/{b_body:.3f} m'


@pytest.mark.parametrize('name', ['ymca', 'chicken_dance', 'chicken_clap', 'babyshark',
                                  'robot_freeze'])
def test_dances_keep_the_arms_10_cm_apart(gestures, urdf, name):
    """Every 0.1 s, so also on the way between the poses; hands included."""
    robot = geometry.Robot(urdf, share('arm_body_v2_description'))
    motion = gestures[name]
    arms = min(robot.arm_distance(dict(zip(m.JOINTS, q))) for q in motion.q[::10])
    middle = dict(zip(m.JOINTS, motion.q[len(motion.q) // 2]))
    assert robot.arm_distance(middle) == pytest.approx(robot.clearances(middle)[1])
    assert arms >= 0.10, f'arm-arm distance {arms:.3f} m'


# --- wave ------------------------------------------------------------------------
def test_position_limits_only_ever_narrow(urdf, limits):
    entry = {'has_acceleration_limits': True, 'max_acceleration': 3.0,
             'has_position_limits': True, 'min_position': -9.0, 'max_position': 1.0}
    wide = m.parse_limits(urdf, {'joint_limits': dict.fromkeys(m.JOINTS, entry)})
    assert wide.lower == pytest.approx(np.full(len(m.JOINTS), -3.1416))
    assert wide.upper == pytest.approx(np.full(len(m.JOINTS), 1.0))


@pytest.mark.parametrize('arm,other', [('a', 'b'), ('b', 'a')])
def test_wave_moves_one_arm_only(gestures, home, arm, other):
    side = {'a': 'l', 'b': 'r'}
    motion = gestures[f'wave_{arm}']
    idle = [m.INDEX[f'{side[other]}_joint{i}'] for i in range(1, 7)]
    assert np.abs(motion.q[:, idle] - home[idle]).max() < 1e-12
    assert joint(motion, f'{side[arm]}_joint2').min() < -1.0  # arm swung out to the side


def test_wave_repetitions_and_speed(library, home, limits):
    wave = library['wave']
    base = wave.build(home, limits, {'repetitions': 2})
    more = wave.build(home, limits, {'repetitions': 4})
    faster = wave.build(home, limits, {'repetitions': 2}, speed=1.1)
    sway = phase_samples(more, 'left: wave')
    j4 = joint(more, 'l_joint4')[sway]
    peaks = np.sum((j4[1:-1] > j4[:-2]) & (j4[1:-1] >= j4[2:]))
    assert peaks == 4 + 1  # one extra cycle ramps the sway in and out
    assert more.duration > base.duration > faster.duration
    assert m.validate(faster, limits) == []


# --- 67 dance --------------------------------------------------------------------
def test_dance_alternates_hands_at_the_tempo(library, home, limits):
    tempo, reps = 40.0, 4
    motion = dance(library, home, limits, repetitions=reps, tempo=tempo)
    mask = phase_samples(motion, 'dance: 6-7')
    a, b = joint(motion, 'l_joint3')[mask], joint(motion, 'r_joint3')[mask]
    assert np.corrcoef(a - a.mean(), b - b.mean())[0, 1] < -0.99
    peaks = np.flatnonzero((a[1:-1] < a[:-2]) & (a[1:-1] <= a[2:]))  # left arm "up" = minima
    assert len(peaks) == reps + 1
    period = np.diff(peaks)[1:-1].mean() * m.DT  # the ramp cycles shift their peaks
    assert period == pytest.approx(2 * 60.0 / tempo, rel=0.02)
    grippers = motion.q[mask][:, [m.INDEX[g] for g in m.GRIPPERS]]
    assert grippers == pytest.approx(-0.6)  # palms open while dancing


def test_dance_amplitude_scales_hand_motion(library, home, limits):
    def swing(amplitude):
        motion = dance(library, home, limits, repetitions=2, tempo=30, amplitude=amplitude)
        j3 = joint(motion, 'l_joint3')[phase_samples(motion, 'dance: 6-7')]
        return j3.max() - j3.min()
    assert swing(0.3) == pytest.approx(2 * swing(0.15), rel=0.02)


def test_the_largest_dance_amplitude_stays_within_every_limit(library, home, limits):
    tempo = dance_max_tempo(0.3, limits) - 0.01
    assert m.validate(dance(library, home, limits, tempo=tempo, amplitude=0.3), limits) == []
    with pytest.raises(m.MotionError, match='amplitude'):
        dance(library, home, limits, tempo=20, amplitude=0.35)


def test_dance_too_fast_is_refused_with_the_limit(library, home, limits):
    max_tempo = dance_max_tempo(0.25, limits)
    assert m.validate(dance(library, home, limits, tempo=max_tempo - 0.01), limits) == []
    with pytest.raises(m.MotionError, match='too fast.*85% allowed.*lower the tempo'):
        dance(library, home, limits, tempo=max_tempo + 0.01)


# --- YMCA ------------------------------------------------------------------------
@pytest.mark.parametrize('tempo', [20.0, 54.0, 60.0])  # the ends of its range, and the default
def test_ymca_holds_each_letter_for_two_beats_in_order(library, home, limits, tempo):
    motion = library['ymca'].build(home, limits, {'tempo': tempo, 'repetitions': 2})
    assert m.validate(motion, limits) == []
    still = np.abs(motion.velocities()).max(axis=1) < 1e-9
    edges = np.flatnonzero(np.diff(np.concatenate([[0], still, [0]]).astype(int)))
    holds = [(a, b) for a, b in zip(edges[::2], edges[1::2]) if (b - a) * m.DT > 0.5]
    assert len(holds) == 8
    for a, b in holds:
        assert (b - a) * m.DT == pytest.approx(2 * 60 / tempo, abs=0.05)
    labels = [text for _, text in motion.phases if '(' in text]
    assert labels == [f'{c} ({i}/2)' for i in (1, 2) for c in 'YMCA']
    poses = [motion.q[(a + b) // 2] for a, b in holds]
    for k in range(4):
        assert poses[k] == pytest.approx(poses[k + 4])          # same letter, both rounds
        assert np.abs(poses[k] - poses[(k + 1) % 4]).max() > 0.5  # a different one follows


# --- chicken dance ---------------------------------------------------------------
PARTS = ('beak', 'wings', 'tail wiggle', 'clap')


def test_chicken_dance_parts_get_faster_every_round(library, home, limits):
    values = {'repetitions': 3, 'speedup': 1.15, 'clap': True}
    motion = library['chicken_dance'].build(home, limits, values)
    labels = [text for _, text in motion.phases if '(' in text]
    assert labels == [f'{p} ({i}/3)' for i in (1, 2, 3) for p in PARTS]
    starts = [t for t, text in motion.phases if text.startswith('round')]
    rounds = np.diff(starts + [motion.phases[-1][0]])
    assert rounds[:-1] / rounds[1:] == pytest.approx([1.15, 1.15], rel=0.01)


def test_chicken_dance_moves(gestures):
    motion = gestures['chicken_dance']

    def part(label, name):  # the 3 cycles (2 beats each) of round 1, not the move after them
        start = int(np.argmax(phase_samples(motion, f'{label} (1')))
        return joint(motion, name)[start:start + int(3 * 2 * 60 / 54.0 / m.DT)]
    for grip in m.GRIPPERS:  # the beak opens and closes fully
        q = part('beak', grip)
        assert q.max() == pytest.approx(0.0, abs=1e-6) and q.min() < -0.3
    left, right = part('wings', 'l_joint2'), part('wings', 'r_joint2')
    assert left == pytest.approx(right) and np.ptp(left) > 0.3         # mirrored flaps
    left, right = part('tail wiggle', 'l_joint2'), part('tail wiggle', 'r_joint2')
    assert np.corrcoef(left, right)[0, 1] < -0.99                     # same way in space


def test_chicken_dance_clap_is_optional_and_off_by_default(gestures):
    def parts(name):
        return [text for _, text in gestures[name].phases if '(1/' in text]
    assert parts('chicken_dance') == [f'{p} (1/2)' for p in PARTS[:3]]
    assert parts('chicken_clap') == [f'{p} (1/2)' for p in PARTS]


def test_chicken_dance_lasts_45_to_60_s(gestures):
    assert 45 <= gestures['chicken_dance'].duration <= 60


def test_chicken_dance_clap_brings_the_hands_together_and_apart(gestures, urdf):
    robot = geometry.Robot(urdf, share('arm_body_v2_description'))
    motion = gestures['chicken_clap']
    clap = motion.q[phase_samples(motion, 'clap (1')]
    gaps = [robot.arm_distance(dict(zip(m.JOINTS, q))) for q in clap[::10]]
    assert 0.10 <= min(gaps) <= 0.16 and max(gaps) > 0.25


def test_chicken_dance_too_fast_is_refused(library, home, limits):
    with pytest.raises(m.MotionError, match='too fast.*lower the tempo, the speedup'):
        library['chicken_dance'].build(home, limits, {'repetitions': 10})


# --- each arm on its own side ----------------------------------------------------
@pytest.mark.parametrize('name', ['babyshark', 'robot_freeze'])
def test_arms_never_cross_the_middle(gestures, urdf, name):
    robot = geometry.Robot(urdf, share('arm_body_v2_description'))
    motion, sides = gestures[name], {'l': [], 'r': []}
    for q in motion.q[::20]:
        cache = {}
        for link, points in robot.points.items():
            if link[:2] in ('l_', 'r_'):
                t = robot._world(link, dict(zip(m.JOINTS, q)), cache)
                sides[link[0]].append((points @ t[:3, :3].T + t[:3, 3])[:, 1])
    left, right = np.concatenate(sides['l']), np.concatenate(sides['r'])
    shoulders = [robot._world(f'{s}_link1', {}, {})[1, 3] for s in 'lr']
    middle = sum(shoulders) / 2
    assert left.max() < middle - 0.05 and right.min() > middle + 0.05


# --- baby shark ------------------------------------------------------------------
SHARK = ('baby', 'mommy and daddy', 'hunt', 'run away')


def shark_part(motion, label, tempo=115.0, cycles=5):
    """Return the samples of one part: 4 repetitions and the ramp cycle, 4 beats each."""
    start = int(np.argmax(phase_samples(motion, label)))
    return slice(start, start + int(cycles * 4 * 60 / tempo / m.DT))


def test_shark_parts_order_and_length(gestures, library, home, limits):
    motion = gestures['babyshark']
    labels = [text for _, text in motion.phases]
    assert labels == [f'{p} x4' for p in SHARK] + ['safe at last', 'Y', 'back to home']
    assert 45 <= motion.duration <= 60
    for tempo in (60.0, 120.0):  # the ends of its range
        other = library['babyshark'].build(home, limits, {'tempo': tempo})
        assert m.validate(other, limits) == []


def test_shark_moves(gestures):
    motion = gestures['babyshark']

    def pair(label, number):
        part = shark_part(motion, label)
        return tuple(joint(motion, f'{s}_{number}')[part] for s in 'lr')
    for q in pair('baby', 'joint7'):                            # small snaps, fully closed
        assert q.max() == pytest.approx(0.0, abs=1e-6) and -0.35 < q.min() < -0.25
    for label in ('mommy', 'hunt', 'run away'):                 # always in opposite directions
        for number in ('joint1', 'joint3'):
            left, right = pair(label, number)
            assert np.corrcoef(left, right)[0, 1] < -0.95, (label, number)
            assert np.ptp(left) > 0.15


def test_shark_jaws_are_stacked(gestures, urdf):
    robot = geometry.Robot(urdf, share('arm_body_v2_description'))
    motion = gestures['babyshark']
    gaps = []
    for q in motion.q[shark_part(motion, 'mommy')][::10]:
        pose = dict(zip(m.JOINTS, q))
        upper, lower = (robot._world(f'{s}_link6', pose, {})[2, 3] for s in 'lr')
        gaps.append(upper - lower)
    assert 0.03 < min(gaps) < 0.10 and max(gaps) > 0.30  # closed (still above it) and open


def test_shark_ends_in_the_ymca_y(gestures, library, home, limits):
    motion = gestures['babyshark']
    start = next(t for t, text in motion.phases if text == 'Y')
    held = motion.q[(motion.t > start + 0.02) & (motion.t < start + 2 * 60 / 115 - 0.02)]
    assert np.ptp(held, axis=0).max() < 1e-9
    ymca = library['ymca'].build(home, limits, {'repetitions': 1})
    assert held[0] == pytest.approx(ymca.q[np.argmax(phase_samples(ymca, 'Y (1')) + 10])


# --- robot freeze ----------------------------------------------------------------
@pytest.mark.parametrize('tempo,reps', [(20.0, 1), (54.0, 1), (54.0, 3), (60.0, 2)])
def test_robot_turns_one_joint_90_degrees_then_freezes(library, home, limits, tempo, reps):
    motion = library['robot_freeze'].build(home, limits, {'tempo': tempo, 'repetitions': reps})
    assert m.validate(motion, limits) == []
    beat = 60 / tempo
    starts = [t for t, _ in motion.phases]
    steps = [text for _, text in motion.phases].index('power down: left wrist')
    assert steps == 4 + 6 * reps
    assert np.diff(starts[:steps + 1]) == pytest.approx(3 * beat, abs=0.02)
    for a, b in zip(starts[:steps], starts[1:steps + 1]):
        q = motion.q[int(round(a / m.DT)):int(round(b / m.DT)) + 1]
        turned = np.flatnonzero(np.ptp(q, axis=0) > 1e-9)
        assert len(turned) == 1, [m.JOINTS[j] for j in turned]
        assert np.ptp(q[:, turned[0]]) == pytest.approx(1.57)
        frozen = np.sum(np.abs(q - q[-1]).max(axis=1) < 1e-9) * m.DT
        assert beat - 0.03 <= frozen <= 2 * beat + 0.03


def test_robot_right_arm_copies_the_left(gestures):
    motion = gestures['robot_freeze']
    order = []
    starts = [t for t, _ in motion.phases]
    for a, b in zip(starts[:6], starts[1:7]):
        q = motion.q[(motion.t >= a) & (motion.t < b)]
        order.append(m.JOINTS[int(np.argmax(np.ptp(q, axis=0)))])
    assert order == ['l_joint3', 'r_joint3', 'l_joint5', 'r_joint5', 'l_joint1', 'r_joint1']
    assert motion.q[:, [m.INDEX[g] for g in m.GRIPPERS]] == pytest.approx(0.0, abs=1e-9)


def test_robot_powers_down_one_joint_at_a_time(gestures, home):
    motion = gestures['robot_freeze']
    assert 30 <= motion.duration <= 45
    down = [t for t, text in motion.phases if text.startswith('power down')]
    order = []
    for a, b in zip(down, down[1:] + [motion.duration]):
        q = motion.q[int(round(a / m.DT)):int(round(b / m.DT)) + 1]
        turned = np.flatnonzero(np.ptp(q, axis=0) > 1e-9)
        order += [m.JOINTS[j] for j in turned]
        frozen = np.sum(np.abs(q - q[-1]).max(axis=1) < 1e-9) * m.DT
        assert b == motion.duration or frozen == pytest.approx(60 / 54, abs=0.03)
    assert order == ['l_joint5', 'r_joint5', 'l_joint3', 'r_joint3']
    assert motion.q[-1] == pytest.approx(home)


# --- sequences -------------------------------------------------------------------
def test_sequence_order_and_home_entries(library, home, limits):
    seq = ml.build_sequence(library, ['home', 'dance67', 'wave', 'home', 'ymca', 'home'],
                            home, limits, common={'repetitions': 1})
    assert [n for n, _ in seq] == ['dance67', 'wave', 'ymca']
    for _, motion in seq:  # every gesture hands over at home
        assert motion.q[0] == pytest.approx(home) and motion.q[-1] == pytest.approx(home)


def test_sequence_speed_changes_durations(library, home, limits):
    slow = ml.build_sequence(library, ['ymca'], home, limits, speed=0.5)[0][1]
    normal = ml.build_sequence(library, ['ymca'], home, limits, speed=1.0)[0][1]
    assert slow.duration > 1.8 * normal.duration


def test_sequence_refuses_motion_over_the_limits(library, home, limits):
    with pytest.raises(m.MotionError, match='acceleration limit'):
        ml.build_sequence(library, ['wave'], home, limits, speed=2.5)


# --- invalid parameters ----------------------------------------------------------
@pytest.mark.parametrize('names,values,speed,match', [
    ([], {}, 1.0, 'empty'),
    (['moonwalk'], {}, 1.0, 'unknown motion'),
    (['wave'], {'repetitions': -1}, 1.0, 'repetitions'),
    (['wave'], {'repetitions': 2.5}, 1.0, 'repetitions'),
    (['wave'], {'repetitions': 100}, 1.0, 'repetitions'),
    (['wave'], {'repetitions': 'many'}, 1.0, 'repetitions'),
    (['ymca'], {'repetitions': True}, 1.0, 'repetitions'),
    (['wave'], {}, 0.0, 'speed'),
    (['wave'], {}, math.nan, 'speed'),
    (['wave'], {}, 'fast', 'speed'),
    (['wave'], {'arm': 'middle'}, 1.0, 'wave arm'),
    (['wave'], {'tempo': 40}, 1.0, 'no parameter tempo'),
    (['dance67'], {'amplitude': 0.9}, 1.0, 'amplitude'),
    (['dance67'], {'tempo': -10}, 1.0, 'tempo'),
    (['dance67'], {'tempo': 300}, 1.0, 'tempo'),
])
def test_invalid_parameters_are_refused(library, home, limits, names, values, speed, match):
    with pytest.raises(m.MotionError, match=match):
        ml.build_sequence(library, names, home, limits, {n: values for n in names}, speed)


# --- validator -------------------------------------------------------------------
def test_validate_catches_positions_on_a_limit(home, limits):
    on_limit = home.copy()
    on_limit[m.INDEX['r_joint6']] = limits.upper[m.INDEX['r_joint6']]
    motion = m.MotionBuilder(home, limits).move_to(on_limit).build()
    problems = m.validate(motion, limits)
    assert len(problems) == 1 and 'r_joint6 above the safe upper limit' in problems[0]


def test_validate_catches_too_fast_moves(home, limits):
    target = home.copy()
    target[m.INDEX['l_joint2']] = -1.5
    motion = m.MotionBuilder(home, limits).move_to(target, duration=0.4).build()
    assert any('acceleration' in p for p in m.validate(motion, limits))


def test_homing_from_a_limit_needs_allow_start(home, limits):
    start = home.copy()  # e.g. left there by a topic command
    start[m.INDEX['l_joint6']] = limits.upper[m.INDEX['l_joint6']]
    motion = m.home_motion(start, home, limits)
    assert m.validate(motion, limits) != []
    assert m.validate(motion, limits, allow_start=True) == []


def test_homing_never_allows_beyond_the_urdf_limit(home, limits):
    beyond = home.copy()
    beyond[m.INDEX['l_joint5']] = 3.2
    motion = m.home_motion(beyond, home, limits)
    assert any('l_joint5' in p for p in m.validate(motion, limits, allow_start=True))


def test_parse_errors_are_reported(urdf):
    with pytest.raises(m.MotionError, match='acceleration'):
        m.parse_limits(urdf, {'joint_limits': {}})
    with pytest.raises(m.MotionError, match='home'):
        m.parse_home('<robot name="x"/>')
