"""Unit tests for calibrate_steering.py: arc geometry, trim fit, criteria, a simulated run."""

import math

from conftest import load_script
import numpy as np
import pytest


@pytest.fixture(scope='module')
def st():
    return load_script('calibrate_steering')


def _arc(st, command, kappa):
    sm = load_script('scan_match')
    return st.Arc(command, kappa, 0.0, 1.0, sm.MatchResult((0, 0, 0), 0.01, 0.9, 5))


class TestArcGeometry:
    @pytest.mark.parametrize('kappa,heading_deg', [(1.2, 100.0), (-2.0, -250.0), (0.05, 6.0)])
    def test_curvature_from_chord_and_heading(self, st, kappa, heading_deg):
        th = math.radians(heading_deg)
        chord = abs(2 * math.sin(th / 2) / kappa)
        assert st.arc_curvature(th, chord) == pytest.approx(kappa)

    def test_straight_line_has_no_curvature(self, st):
        assert st.arc_curvature(0.0, 2.0) == 0.0


class TestTrimFit:
    def test_center_drift_and_slope_give_the_trim(self, st):
        # kappa = 0.09 + 3.6 * command near center: straight at -0.025.
        arcs = [_arc(st, c, 0.09 + 3.6 * c) for c in (0.0, 0.25, -0.25)]
        fit = st.fit_trim(arcs + [_arc(st, 0.5, 1.85), _arc(st, -0.5, -2.05)])
        assert fit.trim_delta == pytest.approx(-0.025)
        assert fit.drift_deg_per_m == pytest.approx(math.degrees(0.09))
        assert fit.gain_left == pytest.approx(3.6) and fit.gain_right == pytest.approx(3.6)

    def test_saturated_commands_do_not_move_the_trim(self, st):
        # The reference car: asymmetric at +/-0.5, nearly straight at 0.
        arcs = [_arc(st, 0.0, -0.016), _arc(st, 0.25, 0.9), _arc(st, -0.25, -0.9)]
        arcs += [_arc(st, 0.5, 1.845), _arc(st, -0.5, -2.05)]
        assert st.fit_trim(arcs).trim_delta == pytest.approx(0.016 / 3.6, rel=0.01)

    def test_one_side_is_enough(self, st):
        fit = st.fit_trim([_arc(st, 0.0, 0.036), _arc(st, -0.25, -0.864)])
        assert fit.trim_delta == pytest.approx(-0.01)

    def test_needs_the_straight_run(self, st):
        assert st.fit_trim([_arc(st, 0.25, 0.9), _arc(st, -0.25, -0.9)]) is None


class TestRuns:
    @pytest.mark.parametrize('command', [0.0, 0.25, -1.0])
    def test_steering_never_changes_within_a_run(self, st, command):
        assert {steer for _, steer, _ in st.segments(command)} == {command}
        assert st.segments(command)[0][0] == 0.0 and st.segments(command)[-1][0] == 0.0

    def test_curved_runs_turn_under_about_100_degrees(self, st):
        # Measured curvature on upstream's reference car at 0.72 m/s.
        # 0.625 m/s at 0.25 after half the 0.62 s rise; curvature 2026-11-09.
        for command, kappa in ((0.25, 0.9), (0.5, 2.2), (1.0, 2.55)):
            drive = st.segments(command)[1][2]
            assert math.degrees(kappa * 0.625 * (drive - 0.31)) < 100

    def test_names(self, st):
        assert [st.run_name(c) for c in (0.0, 0.25, -0.5, 1.0)] == ['c0', 'l025', 'r05', 'l10']


class TestCriteria:
    @pytest.mark.parametrize(
        'drift,status', [(0.4, 'PASS'), (-2.7, 'WARN'), (-5.6, 'WARN'), (8.5, 'FAIL')]
    )
    def test_drift(self, st, drift, status):
        assert st.drift_criterion(drift).status == status

    def test_drift_names_the_runs_it_is_the_middle_of(self, st):
        # The NeoRacer test car, 2026-12-22: three straight pairs at one trim.
        c = st.drift_criterion(0.70, (1.36, -2.58, 0.70))
        assert c.measured == '+0.70 deg/m (left), the middle of +1.36, -2.58, +0.70'
        assert c.status == 'PASS'
        assert st.drift_criterion(-5.64).measured == '-5.64 deg/m (right)'

    def test_warning_advice(self, st):
        assert st.drift_criterion(-2.7).advice == (
            'Run the check again. If the drift stays, run racecar calibrate steering'
        )
        assert 'check the servo horn' in st.drift_criterion(9.0).advice

    def test_trim_not_loaded_fails(self, st):
        assert st.trim_criterion(-0.045, 0.0).status == 'FAIL'
        assert st.trim_criterion(-0.045, -0.045).status == 'INFO'


class TestMeasureArc:
    def test_simulated_run(self, st):
        from test_scan_match import _points, _scan

        sm = load_script('scan_match')
        md = load_script('calibrate_dynamics')
        laser = (0.2383, 0.0, math.pi)
        kappa, turn = 1.2, math.radians(100.0)
        world0 = (-0.5, -0.3, 0.2)
        rel = (math.sin(turn) / kappa, (1 - math.cos(turn)) / kappa, turn)
        world1 = sm.compose(world0, rel)

        def scans(world, t0):
            pts = _points(sm, _scan(sm.compose(world, laser), noise=0.004, seed=int(t0)))
            return [(t0, pts, np.zeros(len(pts)))]

        t = np.linspace(0.0, 10.0, 501)
        frac = np.clip((t - 3.0) / 3.0, 0.0, 1.0)
        # Odometry reads the turn 3% high, as a gyro scale error would.
        odom = np.column_stack(
            (
                np.sin(frac * turn) / kappa,
                (1 - np.cos(frac * turn)) / kappa,
                frac * turn * 1.03,
            )
        )
        speed = np.where((t > 3.0) & (t < 6.0), 0.7, 0.0)
        bag = md.Bag(
            odom_t=t,
            odom=odom,
            speed=speed,
            path_m=np.cumsum(speed) * 0.02,
            gyro_t=t,
            yaw_rate=np.zeros_like(t),
            motor_t=np.array([0.0, 3.0, 6.0]),
            motor=np.array([[0.0, 0.5], [0.25, 0.5], [0.0, 0.5]]),
            scans=scans(world0, 1.5) + scans(world1, 8.3),
        )
        arc = st.measure_arc(bag, laser, 0.5)
        assert arc.curvature == pytest.approx(kappa, rel=0.005)
        assert arc.heading_deg == pytest.approx(100.0, abs=0.1)
        assert arc.command == 0.5


class TestArcProblem:
    def _arc(self, st, inliers, rms, lidar_deg, odom_deg, chord=1.5, odom_chord=1.52, speed=0.62):
        sm = load_script('scan_match')
        match = sm.MatchResult((0, 0, 0), rms, inliers, 5)
        return st.Arc(0.25, 0.9, lidar_deg, chord, match, odom_deg, odom_chord, speed=speed)

    def test_wheel_slip_backing_up_is_accepted(self, st):
        # Upstream, 2026-11-09, steering +0.75 backing up: heading agreed, wheels slipped.
        arc = self._arc(st, 0.93, 0.011, -29.6, -29.8, chord=0.24, odom_chord=0.46, speed=-0.62)
        assert st.arc_problem(arc) == ''
        assert 'chord' in st.arc_problem(
            self._arc(st, 0.93, 0.011, -29.6, -29.8, chord=0.24, odom_chord=0.46)
        )

    def test_reverse_chord_past_the_slip_floor_is_refused(self, st):
        arc = self._arc(st, 0.9, 0.012, -30.0, -30.0, chord=0.15, odom_chord=0.46, speed=-0.62)
        assert 'chord' in st.arc_problem(arc)

    def test_a_long_run_with_43_percent_matched_is_trusted(self, st):
        assert st.arc_problem(self._arc(st, 0.43, 0.0274, 82.0, 80.5)) == ''

    def test_disagreement_with_the_odometry_is_refused(self, st):
        assert 'odometry' in st.arc_problem(self._arc(st, 0.6, 0.015, 82.0, 120.0))

    def test_too_few_points_is_refused(self, st):
        assert 'too poor' in st.arc_problem(self._arc(st, 0.2, 0.015, 82.0, 82.0))

    def test_wrong_chord_is_refused(self, st):
        # The 16:25 run: heading agreed, chord a third of the drive.
        arc = self._arc(st, 0.32, 0.0257, -128.2, -124.7, chord=0.477, odom_chord=1.40)
        assert 'chord' in st.arc_problem(arc)


class TestTurnGain:
    def _arc(self, st, command, kappa, enc, lidar):
        sm = load_script('scan_match')
        m = sm.MatchResult((0, 0, 0), 0.01, 0.9, 5)
        return st.Arc(command, kappa, 0.0, 1.0, m, 0.0, 1.0, enc, lidar)

    def _x(self, kappa, wheelbase=0.23):
        return 1 / math.cos(math.atan(wheelbase * abs(kappa))) - 1

    def test_recovers_half_with_a_short_straight_baseline(self, st):
        base = 0.983  # straight runs read 1.7% short this session
        arcs = [self._arc(st, 0.0, 0.0, base * 2.3, 2.3)]
        for c, k in ((0.5, 1.85), (-0.5, -2.06), (1.0, 2.37), (-1.0, -2.14)):
            arcs.append(self._arc(st, c, k, base * 4.0 * (1 + 0.5 * self._x(k)), 4.0))
        fit = st.fit_turn_gain(arcs, current_gain=0.0, wheelbase=0.23)
        assert fit.gain == pytest.approx(0.5, abs=1e-6)
        assert fit.straight_ratio == pytest.approx(base) and fit.runs == 4

    def test_a_correction_already_applied_is_put_back(self, st):
        # /odom/integrated already divides by the 0.4 factor; the fit still finds 0.5.
        arcs = [self._arc(st, 0.0, 0.0, 2.3, 2.3)]
        for c, k in ((0.5, 1.85), (1.0, 2.37)):
            x = self._x(k)
            arcs.append(self._arc(st, c, k, 4.0 * (1 + 0.5 * x) / (1 + 0.4 * x), 4.0))
        assert st.fit_turn_gain(arcs, 0.4, 0.23).gain == pytest.approx(0.5, abs=1e-6)

    def test_needs_the_straight_run_and_two_curved(self, st):
        arcs = [self._arc(st, 0.5, 1.85, 4.2, 4.0), self._arc(st, 1.0, 2.37, 4.3, 4.0)]
        assert st.fit_turn_gain(arcs, 0.0, 0.23) is None
        arcs.append(self._arc(st, 0.25, 0.9, 1.6, 1.6))  # carries too little steering
        arcs = arcs[:1] + [self._arc(st, 0.0, 0.0, 2.3, 2.3)]
        assert st.fit_turn_gain(arcs, 0.0, 0.23) is None


# Upstream's reference car's dynamics, 2026-11-07, under the keys of the run
# at the legs' speed (calibrate_dynamics.py names it 025).
DYNAMICS = {
    'steady_speed_mps_025': 0.625,
    'steady_speed_mps_rev025': -0.705,
    'rise_90_s_025': 0.62,
    'rise_90_s_rev025': 0.17,
}


class TestPairs:
    def test_every_command_pairs_forward_then_reverse_at_one_steering(self, st):
        segs = st.pair_segments(0.5, st.DRIVE_MPS, DYNAMICS)
        assert [round(sp, 2) for sp, _, _ in segs] == [0.0, 0.62, 0.0, -0.62, 0.0]
        assert {steer for _, steer, _ in segs} == {0.5}

    def test_reverse_leg_covers_the_forward_distance(self, st):
        back = st.reverse_seconds(2.0, st.DRIVE_MPS, DYNAMICS)
        forward_m = 0.625 * (2.0 - 0.62 / 2)
        assert 0.705 * (back - st.REVERSE_START_SEC) == pytest.approx(forward_m, abs=0.01)
        assert st.reverse_seconds(2.0, st.DRIVE_MPS, {}) == 2.0

    def test_grid_rises_in_amplitude_with_both_sides(self, st):
        amps = [abs(c) for c in st.COMMANDS]
        assert amps == sorted(amps) and set(st.COMMANDS) == {-a for a in st.COMMANDS}
        assert len(st.COMMANDS) == 13

    def test_names(self, st):
        assert st.pair_name(-0.125, st.FAST_MPS) == 'r0125_s05'

    def test_left_turns_first_then_right(self, st):
        order = [c for c, _ in st.plan_order(st.COMMANDS, st.DRIVE_MPS)]
        assert order == [0.0, 0.125, 0.25, 0.375, 0.5, 0.75, 1.0,
                         -0.125, -0.25, -0.375, -0.5, -0.75, -1.0]  # fmt: skip
        fast = st.plan_order(st.FAST_COMMANDS, st.FAST_MPS)
        assert [c for c, _ in fast] == [0.5, 1.0, -0.5, -1.0]
        assert {sp for _, sp in fast} == {0.75}


class TestMeasurePair:
    def test_forward_and_back_along_one_arc(self, st):
        from test_scan_match import _points, _scan

        sm = load_script('scan_match')
        md = load_script('calibrate_dynamics')
        laser = (0.2383, 0.0, math.pi)
        kappa, turn = 1.2, math.radians(80.0)
        world0 = (-0.5, -0.3, 0.2)
        world1 = sm.compose(world0, (math.sin(turn) / kappa, (1 - math.cos(turn)) / kappa, turn))
        # Backing up with the same steering retraces three quarters of the arc.
        back = turn * 0.75
        world2 = sm.compose(
            world1, sm.invert((math.sin(back) / kappa, (1 - math.cos(back)) / kappa, back))
        )

        def scans(world, t0):
            pts = _points(sm, _scan(sm.compose(world, laser), noise=0.004, seed=int(t0 * 10)))
            return [(t0, pts, np.zeros(len(pts)))]

        t = np.linspace(0.0, 16.0, 801)
        f1 = np.clip((t - 3.0) / 3.0, 0.0, 1.0)
        f2 = np.clip((t - 9.0) / 3.0, 0.0, 1.0)
        odom = []
        for a, b in zip(f1, f2, strict=True):
            th = a * turn - b * back
            odom.append((math.sin(th) / kappa, (1 - math.cos(th)) / kappa, th))
        odom = np.array(odom)
        speed = np.where((t > 3.0) & (t < 6.0), 0.7, np.where((t > 9.0) & (t < 12.0), -0.7, 0.0))
        bag = md.Bag(
            odom_t=t,
            odom=odom,
            speed=speed,
            path_m=np.cumsum(np.abs(speed)) * 0.02,
            gyro_t=t,
            yaw_rate=np.zeros_like(t),
            motor_t=np.array([0.0, 3.0, 6.0, 9.0, 12.0]),
            motor=np.array([[0.0, 0.5], [0.25, 0.5], [0.0, 0.5], [-0.25, 0.5], [0.0, 0.5]]),
            scans=scans(world0, 1.5) + scans(world1, 8.0) + scans(world2, 14.5),
        )
        fwd, rev = st.measure_pair(bag, laser, 0.5)
        assert fwd.curvature == pytest.approx(kappa, rel=0.01)
        assert rev.curvature == pytest.approx(kappa, rel=0.01)  # per meter traveled: same sign
        assert rev.heading_deg == pytest.approx(-60.0, abs=0.5)
        offset = sm.compose(fwd.motion, rev.motion)
        assert math.degrees(offset[2]) == pytest.approx(20.0, abs=0.5)


class TestTable:
    FORWARD = {-1.0: -2.15, -0.5: -2.05, 0.0: 0.0, 0.5: 1.85, 1.0: 2.39}

    def test_written_in_the_new_trims_terms(self, st):
        table = st.build_table(self.FORWARD, None, -1.37, 0.02, 0.1033, 'today')
        assert table.command[2] == pytest.approx(-0.02) and table.trim == -1.37
        assert table.curvature_for(-0.02) == pytest.approx(0.0)
        assert table.curvature_reverse is None and table.speed == 0.1033

    def test_reverse_kept_only_when_it_differs(self, st):
        close = {c: k * 1.05 for c, k in self.FORWARD.items()}
        far = {c: k * 1.2 for c, k in self.FORWARD.items()}
        assert not st.compare_lines('t', self.FORWARD, close, st.REVERSE_MATCH)[1]
        lines, off = st.compare_lines('t', self.FORWARD, far, st.REVERSE_MATCH)
        assert off and 'differs by more than 10%' in lines[-1]

    def test_near_zero_compared_absolutely(self, st):
        assert not st.differs(0.01, 0.03, 0.10)

    def test_check_against_the_stored_table(self, st):
        stored = st.build_table(self.FORWARD, None, 0.0, 0.0, 0.1033, 'today')

        def legs(k_fwd, k_rev):
            return (
                st.Arc(0.5, k_fwd, 0, 1, None),
                st.Arc(0.5, k_rev, 0, 1, None, speed=-0.62),
            )

        good = st.table_criteria(stored, {(0.5, st.DRIVE_MPS): legs(1.86, 1.80)}, 0.0, 18.75)
        assert [c.status for c in good] == ['PASS', 'PASS']
        bad = st.table_criteria(stored, {(0.5, st.DRIVE_MPS): legs(1.40, 1.80)}, 0.0, 18.75)
        assert bad[0].status == 'FAIL' and 'racecar calibrate steering' in bad[0].advice
        assert st.table_criteria(None, {}, 0.0, 18.75)[0].status == 'FAIL'


class TestReverseScale:
    def test_learns_from_a_short_reverse_leg(self, st):
        fwd = st.Arc(0.125, 0.4, 27, 1.29, None, lidar_arc_m=1.30)
        rev = st.Arc(0.125, 0.48, -23, 0.82, None, speed=-0.62, lidar_arc_m=0.83)
        assert st.next_reverse_scale(1.0, fwd, rev) == pytest.approx(1.30 / 0.83, abs=0.001)
        assert st.next_reverse_scale(1.5, fwd, rev) == st.REVERSE_SCALE_LIMITS[1]

    def test_stretches_only_the_reverse_leg(self, st):
        plain = st.pair_segments(0.125, st.DRIVE_MPS, DYNAMICS)
        longer = st.pair_segments(0.125, st.DRIVE_MPS, DYNAMICS, 1.5)
        assert longer[1] == plain[1]
        assert longer[3][2] == pytest.approx(plain[3][2] * 1.5, abs=0.01)

    def test_pair_is_the_last_motion_in_the_bag(self, st):
        md = load_script('calibrate_dynamics')
        t = np.linspace(0.0, 30.0, 1501)
        # Driven into place with the handset first, then the pair.
        motor_t = np.array([0.0, 2.0, 4.0, 10.0, 13.0, 16.0, 18.0])
        motor = np.array(
            [[0, 0], [-1.0, 0.3], [0, 0], [0.25, 0.5], [0, 0.5], [-0.25, 0.5], [0, 0.5]], float
        )
        bag = md.Bag(
            odom_t=t,
            odom=np.zeros((len(t), 3)),
            speed=np.zeros_like(t),
            path_m=np.zeros_like(t),
            gyro_t=t,
            yaw_rate=np.zeros_like(t),
            motor_t=motor_t,
            motor=motor,
            scans=[],
        )
        seen = []
        st_measure = st.measure_leg
        try:
            st.measure_leg = lambda b, laser, c, launch, sp, win: seen.append((launch, sp, win))
            st.measure_pair(bag, None, 0.5)
        finally:
            st.measure_leg = st_measure
        assert [(launch, sp) for launch, sp, _ in seen] == [(10.0, 0.25), (16.0, -0.25)]


class TestRunFlow:
    """Drive everything, analyze everything, then offer the failed runs again."""

    def _calibrator(self, st, monkeypatch, answers, fail_first):
        cal = st.SteeringCalibrator.__new__(st.SteeringCalibrator)
        logged = []
        cal.log = type('Log', (), {'info': logged.append, 'error': logged.append})()
        driven = []

        def drive_pairs(plan):
            driven.append(list(plan))
            return [(key, f'bag-{key}') for key in plan]

        analyzed = []

        def analyze(bags):
            analyzed.append([key for key, _ in bags])
            failed = [k for k, _ in bags if k in fail_first and len(analyzed) == 1]
            return [(k, ('fwd', 'rev')) for k, _ in bags if k not in failed], failed

        cal.drive_pairs = drive_pairs
        cal.analyze = analyze
        replies = iter(answers)
        monkeypatch.setattr(st, 'read_prompt', lambda prompt='': next(replies))
        return cal, driven, analyzed, logged

    def test_failed_runs_driven_again_after_analysis(self, st, monkeypatch):
        plan = [(0.0, 0.62), (0.75, 0.62), (-1.0, 0.62)]
        cal, driven, analyzed, logged = self._calibrator(
            st, monkeypatch, ['', ''], fail_first={(0.75, 0.62)}
        )
        results = cal.run_pairs(plan)
        assert driven == [plan, [(0.75, 0.62)]]
        assert set(results) == set(plan)
        assert any(
            '1 runs need to be driven again: steering +0.75 at 0.62 m/s' in line for line in logged
        )

    def test_a_stopped_run_is_driven_again_and_no_flip_ends_the_step(self, st, monkeypatch):
        from types import SimpleNamespace

        cal, _, _, logged = self._calibrator(st, monkeypatch, [], fail_first=set())
        del cal.drive_pairs
        cal.dynamics, cal.reverse_scale = {}, {}
        sd = load_script('drive_speed')
        cal.limits = sd.DriveLimits(6.0, 1.0, 1.0)
        left = [(None, False), ('bag', False)]
        cal.driver = SimpleNamespace(timed_out=False, refused=False)
        sent = []

        def drive(name, segments, prefix='dyn'):
            sent.append((name, prefix, [round(sp, 3) for sp, _, _ in segments]))
            bag, cal.driver.timed_out = left.pop(0)
            return bag

        cal.driver.drive = drive
        assert cal.drive_pairs([(0.0, 0.62)]) == [((0.0, 0.62), 'bag')]
        assert logged.count(st.status_line('The run stopped before the end. It runs again.')) == 1
        # The legs go out as /drive values for 0.62 m/s, under the pair's bag name.
        assert sent[-1] == ('c0_s025', 'steer', [0.0, 0.103, 0.0, -0.103, 0.0])
        # No flip within the wait ends the step.
        md = load_script('calibrate_dynamics')
        left[:] = [(None, True)]
        with pytest.raises(md.ArmTimeout):
            cal.drive_pairs([(0.0, 0.62)])

    def test_a_refused_run_waits_for_the_operator(self, st, monkeypatch):
        from types import SimpleNamespace

        cal, _, _, logged = self._calibrator(st, monkeypatch, [], fail_first=set())
        del cal.drive_pairs
        cal.dynamics, cal.reverse_scale = {}, {}
        sd = load_script('drive_speed')
        cal.limits = sd.DriveLimits(6.0, 1.0, 1.0)
        prompts = []
        monkeypatch.setattr(st, 'read_prompt', lambda prompt='': prompts.append(prompt) or '')
        left = [(None, True), (None, False), ('bag', False)]
        cal.driver = SimpleNamespace(refused=False, timed_out=False)

        def drive(*args, **kwargs):
            bag, cal.driver.refused = left.pop(0)
            return bag

        cal.driver.drive = drive
        assert cal.drive_pairs([(0.0, 0.62)]) == [((0.0, 0.62), 'bag')]
        assert prompts == ['Press Enter to run it again: ']
        assert logged.count(st.status_line('The run stopped before the end. It runs again.')) == 1

    def test_operator_can_finish_without_them(self, st, monkeypatch):
        plan = [(0.0, 0.62), (0.75, 0.62)]
        cal, driven, _, _ = self._calibrator(st, monkeypatch, ['', 's'], fail_first={(0.75, 0.62)})
        assert set(cal.run_pairs(plan)) == {(0.0, 0.62)}
        assert driven == [plan]

    def test_a_repeated_straight_run_ends_as_the_middle_pair(self, st, monkeypatch):
        # Today's three straight pairs at one trim, in deg/m, then one at +0.25.
        drifts = iter([1.36, -2.58, 0.70])
        cal, driven, _, logged = self._calibrator(st, monkeypatch, [''], fail_first=set())

        def analyze(bags):
            out = []
            for key, _ in bags:
                kappa = math.radians(next(drifts)) if key[0] == 0.0 else 0.265
                out.append((key, (_arc(st, key[0], kappa), _arc(st, key[0], kappa))))
            return out, []

        cal.analyze = analyze
        plan = st.with_repeats([(0.0, 0.62), (0.25, 0.62)])
        assert plan == [(0.0, 0.62)] * 3 + [(0.25, 0.62)]
        results = cal.run_pairs(plan)
        assert driven == [plan]
        assert set(results) == {(0.0, 0.62), (0.25, 0.62)}
        assert math.degrees(results[(0.0, 0.62)][0].curvature) == pytest.approx(0.70)
        assert cal._straight_drifts() == pytest.approx((1.36, -2.58, 0.70))
        assert any(
            'steering +0 (straight) at 0.62 m/s: 3 runs measured (+1.36, -2.58, +0.70); '
            'the middle one, +0.70 deg/m, stands for them.' in line
            for line in logged
        )

    def test_a_failed_straight_run_is_driven_again_and_counted(self, st, monkeypatch):
        cal, driven, _, logged = self._calibrator(st, monkeypatch, ['', ''], fail_first=set())
        rounds = []

        def analyze(bags):
            rounds.append(len(bags))
            out, failed = [], []
            for i, (key, _) in enumerate(bags):
                if len(rounds) == 1 and i == 1:
                    failed.append(key)
                    continue
                kappa = math.radians(-2.0 if len(rounds) == 1 else 0.5)
                out.append((key, (_arc(st, key[0], kappa), _arc(st, key[0], kappa))))
            return out, failed

        cal.analyze = analyze
        plan = st.with_repeats([(0.0, 0.62)])
        results = cal.run_pairs(plan)
        assert driven == [plan, [(0.0, 0.62)]]
        assert any('1 runs need to be driven again: steering +0 at 0.62 m/s' in x for x in logged)
        # Two at -2.0 deg/m and the redriven one at +0.5: the middle is -2.0.
        assert math.degrees(results[(0.0, 0.62)][0].curvature) == pytest.approx(-2.0)
        assert len(cal._straight_drifts()) == 3

    def test_recorded_bags_are_all_analyzed(self, st, monkeypatch):
        from pathlib import Path

        cal, _, _, _ = self._calibrator(st, monkeypatch, [], fail_first=set())
        seen = []
        drift = {'20261222_143131_steer_c0_s025': 0.03, '20261222_142132_steer_c0_s025': -0.01}

        def analyze(bags):
            seen.extend(key for key, _ in bags)
            out = []
            for key, path in bags:
                kappa = drift.get(path.name, 0.265)
                out.append((key, (_arc(st, key[0], kappa), _arc(st, key[0], kappa))))
            return out, []

        cal.analyze = analyze
        cal.bags = [
            Path('20261222_143131_steer_c0_s025'),
            Path('20261222_142132_steer_c0_s025'),
            Path('20261222_143212_steer_l025_s025'),
            Path('notes.txt'),
        ]
        results = cal.recorded_pairs()
        assert seen == [(0.0, 0.62), (0.0, 0.62), (0.25, 0.62)]
        assert set(results) == {(0.0, 0.62), (0.25, 0.62)}
        # Two straight runs: the one nearer straight stands for them, not the newest.
        assert results[(0.0, 0.62)][0].curvature == -0.01

    def test_the_calibration_drives_the_straight_pair_three_times(self, st, monkeypatch):
        cal, _, _, _ = self._calibrator(st, monkeypatch, [], fail_first=set())
        cal.bags = []
        cal._board_now = lambda: (-3.5, 0.0)
        plans = []
        cal.run_pairs = lambda plan: plans.append(plan) or {}
        assert cal._calibrate() == 0
        assert len(plans[0]) == 19 and plans[0][:4] == [(0.0, 0.62)] * 3 + [(0.125, 0.62)]

    def test_the_check_drives_the_straight_pair_three_times(self, st, monkeypatch):
        # The NeoRacer test car, 2026-12-22: one straight pair read -5.64 deg/m.
        drifts = iter([1.36, -5.64, 0.70])
        cal, driven, _, _ = self._calibrator(st, monkeypatch, [''], fail_first=set())

        def analyze(bags):
            out = []
            for key, _ in bags:
                kappa = math.radians(next(drifts)) if key[0] == 0.0 else 0.5 * key[0]
                out.append((key, (_arc(st, key[0], kappa), _arc(st, key[0], kappa))))
            return out, []

        graded = []
        cal.analyze = analyze
        cal.live_values = lambda: None
        cal.deg_per_command, cal.report = 18.75, None
        monkeypatch.setattr(st.steering, 'load', lambda: None)
        monkeypatch.setattr(st, 'profile_copy', lambda: None)
        monkeypatch.setattr(st, 'finish_check', lambda log, c, report: graded.extend(c) or 0)
        assert cal._check() == 0
        assert driven == [[(0.0, 0.62)] * 3 + [(0.5, 0.62), (-0.5, 0.62)]]
        drift = next(c for c in graded if c.name == 'straight drift')
        assert drift.measured == '+0.70 deg/m (left), the middle of +1.36, -5.64, +0.70'
        assert drift.status == 'PASS'

    def test_a_repeated_run_learns_its_reverse_stretch_once(self, st, monkeypatch):
        import dataclasses

        cal, _, _, _ = self._calibrator(st, monkeypatch, [], fail_first=set())
        del cal.analyze
        cal.laser, cal.reverse_scale = None, {}
        monkeypatch.setattr(st, 'read_bag', lambda path: path)

        def measure_pair(bag, laser, command):
            fwd = dataclasses.replace(_arc(st, command, 0.0), lidar_arc_m=1.0)
            return fwd, dataclasses.replace(fwd, speed=-0.62, lidar_arc_m=0.9)

        monkeypatch.setattr(st, 'measure_pair', measure_pair)
        done, failed = cal.analyze([((0.0, 0.62), 'bag')] * 3)
        assert len(done) == 3 and failed == []
        # All three backed up 10% short at one stretch: a fourth backs up 1/0.9 longer.
        assert cal.reverse_scale[(0.0, 0.62)] == pytest.approx(1 / 0.9, abs=0.001)


class TestStraightRuns:
    """The straight pair three times, the middle one standing for it (the NeoRacer's play)."""

    def test_the_run_drives_19_pairs_and_the_check_5(self, st):
        plan = st.with_repeats(
            st.plan_order(st.COMMANDS, st.DRIVE_MPS) + st.plan_order(st.FAST_COMMANDS, st.FAST_MPS)
        )
        assert len(plan) == 19 and plan[:3] == [(0.0, 0.62)] * 3
        assert plan.count((0.0, 0.75)) == 0
        check = st.with_repeats(st.plan_order(st.TABLE_CHECK_COMMANDS, st.DRIVE_MPS))
        assert check == [(0.0, 0.62)] * 3 + [(0.5, 0.62), (-0.5, 0.62)]

    def test_an_odd_count_takes_the_middle(self, st):
        pairs = [(_arc(st, 0.0, k), _arc(st, 0.0, k)) for k in (0.0237, -0.0450, 0.0122)]
        assert st.middle_pair(pairs)[0].curvature == 0.0122

    def test_an_even_count_takes_the_one_nearer_straight(self, st):
        two = [(_arc(st, 0.0, k), _arc(st, 0.0, k)) for k in (0.0237, -0.0450)]
        assert st.middle_pair(two)[0].curvature == 0.0237
        lower = [(_arc(st, 0.0, k), _arc(st, 0.0, k)) for k in (0.030, -0.010)]
        assert st.middle_pair(lower)[0].curvature == -0.010
        four = [(_arc(st, 0.0, k), _arc(st, 0.0, k)) for k in (-0.070, -0.044, 0.011, 0.037)]
        assert st.middle_pair(four)[0].curvature == 0.011

    def test_reduce_keeps_single_runs_as_they_are(self, st):
        single = (_arc(st, 0.25, 0.265), _arc(st, 0.25, 0.304))
        straight = [(_arc(st, 0.0, k), _arc(st, 0.0, k)) for k in (0.03, -0.01, 0.02)]
        measured = [((0.25, 0.62), single)] + [((0.0, 0.62), p) for p in straight]
        reduced = st.reduce_runs(measured)
        assert reduced[(0.25, 0.62)] is single
        assert reduced[(0.0, 0.62)][0].curvature == 0.02

    def test_curved_repeats_are_described_per_meter(self, st):
        pairs = [(_arc(st, 0.25, k), _arc(st, 0.25, k)) for k in (0.265, 0.280)]
        line = st.repeats_line((0.25, 0.62), pairs, pairs[0])
        assert line == (
            'steering +0.25 (left) at 0.62 m/s: 2 runs measured (+0.265, +0.280); '
            'the one nearer straight, +0.265/m, stands for them.'
        )

    def test_two_runs_in_the_check_are_named_as_the_one_nearer_straight(self, st):
        c = st.drift_criterion(0.70, (0.70, -2.58))
        assert c.measured == '+0.70 deg/m (left), the one nearer straight of +0.70, -2.58'

    def test_check_is_refused_with_bags(self, st, capsys):
        assert st.main(['--check', '--bags', 'x_steer_c0_s025']) == 2
        assert 'use one' in capsys.readouterr().err

    def test_runs_text_counts_a_repeated_run_once(self, st):
        keys = [(0.0, 0.62), (0.0, 0.62), (0.75, 0.62)]
        assert st.runs_text(keys) == '+0 at 0.62 m/s (2 runs), +0.75 at 0.62 m/s'


class TestFullLockPooling:
    # Upstream, 2026-11-09 12:13, forward right side: full lock reached by -0.75.
    CMDS = [-1.0, -0.75, -0.5, -0.375, 0.0]

    def test_small_fall_at_full_lock_is_pooled(self, st):
        pooled, notes, problem = st.pool_flat(self.CMDS, [-2.255, -2.282, -2.193, -1.685, 0.0])
        assert problem == ''
        assert pooled[0] == pooled[1] == pytest.approx((-2.255 - 2.282) / 2, abs=1e-4)
        assert pooled[2:] == [-2.193, -1.685, 0.0]
        assert len(notes) == 1 and '-1 (-2.255)' in notes[0]

    def test_reverse_scatter_pools_three(self, st):
        pooled, notes, problem = st.pool_flat(self.CMDS, [-2.070, -2.236, -2.109, -1.528, 0.0])
        assert problem == '' and pooled[0] == pooled[1] == pytest.approx(-2.153, abs=1e-3)
        assert pooled[2] == -2.109
        assert all(b >= a for a, b in zip(pooled, pooled[1:], strict=False))

    def test_large_fall_is_refused(self, st):
        _, _, problem = st.pool_flat(self.CMDS, [-1.5, -2.282, -2.193, -1.685, 0.0])
        assert 'falls across' in problem


class TestTiming:
    def test_reverse_start_time_floor(self, st):
        # Forward 1.3 s: 0.625 m/s after half the 0.62 s rise.
        back = st.reverse_seconds(1.3, st.DRIVE_MPS, DYNAMICS)
        assert back == pytest.approx(0.625 * (1.3 - 0.31) / 0.705 + 0.48, abs=0.01)

    def test_bag_names_parse_back(self, st):
        for command in st.COMMANDS:
            for speed in (st.DRIVE_MPS, st.FAST_MPS):
                name = f'20261109_121806_steer_{st.pair_name(command, speed)}'
                assert st.parse_pair_name(name) == (command, speed)
        assert st.parse_pair_name('20261109_121806_dyn_straight') is None
        # The speed tag names the straight run at that speed, not a /drive value.
        assert st.parse_pair_name('x_steer_l05_s025') == (0.5, 0.62)
        assert st.parse_pair_name('x_steer_l05_s09') is None


class TestNeoRacer:
    def test_one_drive_unit_is_18_75_degrees_on_this_car(self, st):
        limits = {
            'throttle_node': {'max_steering': 0.625},
            'controller_node': {'max_steering_angle_deg': 30.0},
        }
        assert st.degrees_per_command(limits) == pytest.approx(18.75)

    def test_the_new_board_trim_adds_the_correction_and_folds_the_driver_trim(self, st):
        # Measured with both trims in use; the driver's goes to 0 afterwards.
        assert st.new_board_trim(-1.0, 0.0, -0.75) == pytest.approx(-1.75)
        assert st.new_board_trim(-1.0, 0.5, -0.75) == pytest.approx(-1.25)

    def test_runs_are_stated_in_mps_and_go_out_as_drive_values(self, st):
        sd = load_script('drive_speed')
        limits = sd.DriveLimits(6.0, 1.0, 1.0)
        assert st.segments(0.25)[1] == (st.DRIVE_MPS, 0.25, 2.0)
        pair = st.pair_segments(0.25, st.DRIVE_MPS, {})
        assert [sp for sp, _, _ in pair] == [0.0, 0.62, 0.0, -0.62, 0.0]
        sent = sd.drive_segments(pair, limits)
        assert sent[1][0] == pytest.approx(0.62 / 6.0) and sent[3][0] == pytest.approx(-0.62 / 6.0)
        assert (st.DRIVE_MPS, st.FAST_MPS) == (0.62, 0.75)
        # The limits are checked before the node starts, each way.
        assert st.check_speeds(limits) is limits
        with pytest.raises(ValueError, match='-0.62 m/s needs /drive'):
            st.check_speeds(sd.DriveLimits(6.0, 1.0, 0.05))

    def test_curved_runs_turn_under_about_100_degrees_on_this_car(self, st):
        # Full lock 18.75 deg on the 287.64 mm wheelbase, at the 0.66 m/s the
        # ESP32 holds for a 0.62 m/s command.
        for command in (0.25, 0.5, 1.0):
            kappa = math.tan(math.radians(18.75 * command)) / 0.28764
            drive = st.segments(command)[1][2]
            assert math.degrees(kappa * 0.66 * drive) < 100

    def test_the_table_holds_the_drive_value_sent_and_the_board_trim(self, st):
        sd = load_script('drive_speed')
        speed = sd.speed_command(st.DRIVE_MPS, sd.DriveLimits(6.0, 1.0, 1.0))
        forward = {-1.0: -1.2, -0.5: -0.9, 0.0: 0.0, 0.5: 0.9, 1.0: 1.2}
        # The board goes from -1.0 to -1.75 deg: 0.04 of a /drive unit at 18.75 deg per unit.
        shift = (-1.75 - -1.0) / 18.75
        table = st.build_table(forward, None, -1.75, shift, speed, 'today')
        assert table.speed == pytest.approx(0.1033, abs=1e-4) and table.trim == -1.75
        assert table.command[2] == pytest.approx(-shift)

    def test_the_check_shifts_the_table_by_the_board_trim_change(self, st):
        forward = {-1.0: -2.0, -0.5: -1.0, 0.0: 0.0, 0.5: 1.0, 1.0: 2.0}
        stored = st.build_table(forward, None, -1.0, 0.0, 0.1033, 'today')
        legs = (st.Arc(0.5, 1.2, 0, 1, None), st.Arc(0.5, 1.2, 0, 1, None, speed=-0.62))
        runs = {(0.5, st.DRIVE_MPS): legs}
        # The board moved 1.875 deg since (0.1 of a unit), so 0.5 steers as 0.6 did.
        assert [c.status for c in st.table_criteria(stored, runs, 0.875, 18.75)] == ['PASS'] * 2
        assert st.table_criteria(stored, runs, -1.0, 18.75)[0].status == 'FAIL'
        # An unknown board trim reads as unchanged.
        assert st.table_criteria(stored, runs, None, 18.75)[0].status == 'FAIL'

    def test_the_board_trim_is_compared_with_the_profile_copy(self, st):
        assert st.trim_criterion(-1.0, -1.0).status == 'INFO'
        assert st.trim_criterion(-1.0, -1.004).status == 'INFO'
        mismatch = st.trim_criterion(-1.5, -1.0)
        assert mismatch.status == 'FAIL' and 'full flash' in mismatch.advice
        assert 'board.steering_trim_deg -1.50' in mismatch.advice
        assert st.trim_criterion(-1.0, math.nan).status == 'FAIL'
        assert st.trim_criterion(None, -1.0).status == 'INFO'
        assert st.trim_criterion(-1.0, None).status == 'INFO'

    def test_a_driver_trim_warns(self, st):
        assert st.driver_trim_criterion(0.0) is None
        assert st.driver_trim_criterion(0.5).status == 'WARN'

    def test_the_profile_copy_is_read_from_the_steering_file(self, st, car_profile_dir):
        params = car_profile_dir / 'params'
        params.mkdir(parents=True, exist_ok=True)
        assert st.profile_copy() is None
        (params / 'steering.yaml').write_text('trim_deg: -1.0\nprevious_trim_deg: -0.5\n')
        assert st.profile_copy() == -1.0

    def test_measure_arc_with_the_neoracer_lidar_mount(self, st):
        from test_scan_match import _points, _scan

        sm = load_script('scan_match')
        md = load_script('calibrate_dynamics')
        laser = (0.09962, 0.0, 0.0)
        kappa, turn = 0.58, math.radians(22.0)
        world0 = (0.4, -0.2, 0.1)
        rel = (math.sin(turn) / kappa, (1 - math.cos(turn)) / kappa, turn)
        world1 = sm.compose(world0, rel)

        def scans(world, t0):
            pts = _points(sm, _scan(sm.compose(world, laser), noise=0.004, seed=int(t0)))
            return [(t0, pts, np.zeros(len(pts)))]

        t = np.linspace(0.0, 10.0, 501)
        frac = np.clip((t - 3.0) / 1.0, 0.0, 1.0)
        odom = np.column_stack(
            (np.sin(frac * turn) / kappa, (1 - np.cos(frac * turn)) / kappa, frac * turn)
        )
        speed = np.where((t > 3.0) & (t < 4.0), 0.66, 0.0)
        bag = md.Bag(
            odom_t=t,
            odom=odom,
            speed=speed,
            path_m=np.cumsum(speed) * 0.02,
            gyro_t=t,
            yaw_rate=np.zeros_like(t),
            motor_t=np.array([0.0, 3.0, 4.0]),
            motor=np.array([[0.0, -0.3125], [0.103, -0.3125], [0.0, -0.3125]]),
            scans=scans(world0, 1.5) + scans(world1, 8.3),
        )
        arc = st.measure_arc(bag, laser, -0.5)
        assert arc.curvature == pytest.approx(kappa, rel=0.01)
        assert arc.heading_deg == pytest.approx(22.0, abs=0.2)


class Log:
    def __init__(self):
        self.lines = []

    def info(self, msg):
        self.lines.append(msg)

    error = warn = warning = info


class TestWrite:
    """The write after the runs, against a scripted controller (review fixes)."""

    @staticmethod
    def _calibrator(st, board=-1.0, driver=0.0, accept=True):
        cal = st.SteeringCalibrator.__new__(st.SteeringCalibrator)
        cal.log = Log()
        state = {'board': board, 'driver': driver, 'writes': [], 'answer': True}

        def live_values():
            if not state['answer']:
                return None
            return {st.BOARD_PARAM: state['board'], st.DRIVER_TRIM_PARAM: state['driver']}

        def write_board(value):
            # The profile copy as it stands when the board is written.
            state['writes'].append((value, st.profile_copy()))
            if not accept:
                return False, 'the board answered: ERROR: NVS save queue full'
            state['board'] = value
            if state.get('silent_after'):
                state['answer'] = False
            return True, ''

        cal.live_values = live_values
        cal.write_board = write_board
        return cal, state

    @staticmethod
    def _steering(car_profile_dir):
        import yaml

        path = car_profile_dir / 'params' / 'steering.yaml'
        return yaml.safe_load(path.read_text()) if path.exists() else None

    def test_the_board_trim_is_saved_before_the_write(self, st, car_profile_dir):
        cal, state = self._calibrator(st)
        assert cal._write(-1.0, 0.0, -1.75) == 0
        assert state['writes'] == [(-1.75, -1.0)]
        assert self._steering(car_profile_dir) == {'trim_deg': -1.75, 'previous_trim_deg': -1.0}
        assert sum('Wrote' in line and 'steering.yaml' in line for line in cal.log.lines) == 1

    def test_a_rejected_write_keeps_the_baseline_copy(self, st, car_profile_dir):
        cal, state = self._calibrator(st, accept=False)
        assert cal._write(-1.0, 0.0, -1.75) == 1
        assert self._steering(car_profile_dir) == {'trim_deg': -1.0}
        assert any('The board keeps -1.00 deg' in line for line in cal.log.lines)

    def test_a_trim_changed_during_the_runs_writes_nothing(self, st, car_profile_dir):
        cal, state = self._calibrator(st, board=-1.5)
        assert cal._write(-1.0, 0.0, -1.75) == 1
        assert state['writes'] == [] and self._steering(car_profile_dir) is None

    def test_the_driver_trim_is_folded_and_set_to_zero_in_the_profile(self, st, car_profile_dir):
        from neoracer_ros2_driver import car_profile

        cal, state = self._calibrator(st, driver=0.5)
        assert cal._write(-1.0, 0.5, -1.25) == 0
        params = car_profile.node_params('controller', st.NODE, None)
        assert params[st.DRIVER_TRIM_PARAM] == 0.0
        assert any('racecar service restart teleop' in line for line in cal.log.lines)

    def test_a_read_back_that_does_not_answer_still_records_the_confirmed_trim(
        self, st, car_profile_dir
    ):
        cal, state = self._calibrator(st)
        state['silent_after'] = True
        assert cal._write(-1.0, 0.0, -1.75) == 0
        assert self._steering(car_profile_dir)['trim_deg'] == -1.75

    def test_a_trim_outside_its_range_is_not_sent_to_the_board(
        self, st, car_profile_dir, monkeypatch
    ):
        monkeypatch.setattr(st.expected, 'ranges', lambda: {'trim_deg': {'fail': [-1.5, 1.5]}})
        cal, state = self._calibrator(st)
        assert cal._write(-1.0, 0.0, -1.75) == 1
        assert state['writes'] == [] and state['board'] == -1.0
        assert self._steering(car_profile_dir) is None
        assert any('trim_deg -1.75' in line for line in cal.log.lines)

    def test_the_table_is_written_with_the_trim(self, st, car_profile_dir):
        from neoracer_ros2_driver import steering

        cal, state = self._calibrator(st)
        forward = {-1.0: -1.2, -0.5: -0.9, 0.0: 0.0, 0.5: 0.9, 1.0: 1.2}
        table = st.build_table(forward, None, -1.75, -0.04, 0.1033, 'today')
        assert cal._write(-1.0, 0.0, -1.75, table) == 0
        stored = steering.load()
        assert stored == table and stored.trim == -1.75 and stored.speed == 0.1033
        assert any('Steering table written' in line for line in cal.log.lines)
        wrote = [
            line for line in cal.log.lines if 'Wrote' in line and 'steering_table.yaml' in line
        ]
        assert len(wrote) == 1
