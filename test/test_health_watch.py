"""
Unit tests for scripts/health_watch.py and the shake and poke steps in scripts/health.py.

Ported from upstream's test_health_watch.py at v0.9.2. The inputs are the
Jetson's: the kernel lines a tegra-xusb port logs, the SoC's over-current
counters in place of the throttle bits, the INA3221 input rail in place of
the Pi's 5 V input, the controller's link report keys, a 30 Hz /scan and no
RealSense streams.
"""

from conftest import load_script
import pytest
import yaml

watch = load_script('health_watch')
health = load_script('health')


def _steps():
    return [
        watch.Step('still', 'Hold the car still.', 5, start=0.0, end=5.0),
        watch.Step('left and right', 'Shake.', 10, start=10.0, end=20.0),
        watch.Step('up and down', 'Shake.', 10, start=30.0, end=40.0),
    ]


def _scan(start, seconds, hz=30.0):
    # A steady /scan stream from `start` for `seconds`.
    return [start + i / hz for i in range(int(seconds * hz))]


class TestKernelEvents:
    @pytest.mark.parametrize(
        'line,kind',
        [
            ('usb 1-2.1.4: USB disconnect, device number 7', 'usb'),
            ('usb 1-2.3: reset high-speed USB device number 4 using tegra-xusb', 'usb'),
            ('usb 2-1-port2: over-current condition', 'usb'),
            ('nvme nvme0: I/O tag 591 (824f) QID 3 timeout, completion polled', 'nvme'),
            ('pcieport 0005:00:00.0: AER: Corrected error received: 0005:01:00.0', 'pcie'),
            ('Buffer I/O error on dev nvme0n1p1, logical block 0', 'nvme'),
            ('nvme nvme0: Identify Controller failed (-4)', 'nvme'),
            ('tegra194-pcie 14160000.pcie: link reset', 'pcie'),
        ],
    )
    def test_faults(self, line, kind):
        assert watch.kernel_event(line + '\n') == (kind, line)

    @pytest.mark.parametrize(
        'line',
        [
            'usb 1-2.1.4: new full-speed USB device number 7 using tegra-xusb',
            'tegra194-pcie 14160000.pcie: Phy link never came up',
            'pcieport 0005:00:00.0: AER: enabled with IRQ 42',
            'nvme nvme0: 8/0/0 default/read/poll queues',
        ],
    )
    def test_ordinary_lines(self, line):
        assert watch.kernel_event(line) is None

    def test_health_uses_the_same_patterns(self):
        assert health.NVME_ERROR == watch.NVME_ERROR
        assert health.PCIE_ERROR == watch.PCIE_ERROR

    def test_no_under_voltage_pattern(self):
        # The Jetson's kernel logs no such line; the input rail thread watches the supply.
        assert [kind for kind, _ in watch.KERNEL_EVENTS] == ['usb', 'nvme', 'pcie']


class TestThrottle:
    def test_only_counts_that_grew(self):
        assert watch.oc_events({1: 0, 2: 0, 3: 4}, {1: 0, 2: 0, 3: 4}) == []
        assert watch.oc_events({}, {1: 2, 3: 1}) == ['oc1 2 events', 'oc3 1 event']
        assert watch.oc_events({1: 0, 3: 4}, {1: 2, 3: 4}) == ['oc1 2 events']


class TestSteps:
    def test_run_steps_times_each_step(self):
        t = [100.0]
        prompts, lines = [], []

        def sleep(sec):
            t[0] += sec

        steps = [watch.Step('still', 'Hold the car still.', 5), watch.Step('a', 'Shake.', 10)]
        watch.run_steps(steps, lambda: t[0], prompts.append, lines.append, sleep)
        assert [(s.start, s.end) for s in steps] == [(100.0, 105.0), (105.0, 115.0)]
        assert 'Step 1 of 2: Hold the car still.' in lines and 'Go. 10 seconds.' in lines
        assert prompts == ['Press Enter to start.'] * 2

    def test_events_charged_to_their_step(self):
        events = [
            watch.Event(12.0, 'usb', 'usb 1-2.1.4: USB disconnect, device number 7'),
            watch.Event(20.5, 'ESP32 link', '120 ms without a frame'),
            watch.Event(25.0, 'nvme', 'nvme nvme0: timeout'),
        ]
        inputs = [(1.0, 5.07, 6.7), (11.0, 5.062, 6.9), (31.0, 5.066, 6.8)]
        rows = {c.name: c for c in watch.step_checks('shake', _steps(), events, inputs)}
        assert rows['still'].status == 'OK' and rows['still'].detail == 'min 5.070 V, no events'
        left = rows['left and right']
        assert left.status == 'FAIL'
        assert left.detail == (
            'min 5.062 V; 1 usb, 1 ESP32 link; '
            'first: usb usb 1-2.1.4: USB disconnect, device number 7'
        )
        assert rows['up and down'].status == 'OK'
        assert rows['between steps'].status == 'FAIL' and '1 nvme' in rows['between steps'].detail

    def test_no_input_rail_samples_still_reads(self):
        rows = watch.step_checks('poke', _steps()[:1], [], [])
        assert rows[0].detail == 'no input rail samples, no events'

    def test_scan_drop_against_the_still_rate(self):
        scan = _scan(0.0, 5.0)  # 30 Hz over the still step
        scan += _scan(10.0, 2.0)  # steady for 2 s...
        scan += [12.5, 15.0]  # ...then one scan a second or less
        drops = watch.rate_drops(_steps()[:2], scan)
        assert drops and drops[0].kind == 'sensor rate' and drops[0].detail.startswith('/scan')
        assert all(10.0 < d.t <= 20.0 for d in drops)

    def test_stream_still_down_is_charged_to_the_step_it_dropped_in(self):
        steps = _steps()
        scan = _scan(0.0, 5.0)  # still step at 30 Hz
        scan += _scan(10.0, 2.0)  # then gone from 12 s on
        drops = watch.rate_drops(steps, scan)
        assert len(drops) == 1 and 10.0 < drops[0].t <= 20.0

    def test_stream_that_came_back_can_drop_again(self):
        steps = _steps()
        scan = _scan(0.0, 5.0)
        scan += _scan(10.0, 2.0)
        scan += _scan(26.0, 4.2)  # back from 26 s to 30.2 s, then gone
        drops = watch.rate_drops(steps, scan)
        assert [d.t <= 20.0 for d in drops] == [True, False]

    def test_no_scans_in_the_still_step_gives_no_drops(self):
        # With the lidar off there is no baseline, so no step is charged for it.
        assert watch.rate_drops(_steps(), _scan(10.0, 1.0)) == []

    def test_steady_rate_has_no_drops(self):
        assert watch.rate_drops(_steps(), _scan(0.0, 45.0)) == []

    def test_grace_after_a_step(self):
        steps = _steps()
        assert watch.step_of(20.5, steps) is steps[1]
        assert watch.step_of(21.0, steps) is None


class TestPokeList:
    def test_shipped_list(self):
        connectors = health.poke_connectors()
        assert [c['name'] for c in connectors] == [
            'board USB',
            'lidar cable',
            'camera USB',
            'display lead',
            'receiver lead',
            'battery',
        ]
        # The lead between the Jetson and the drive board, and the battery
        # plug, are pressed and never wiggled or pulled.
        assert [c.get('how') for c in connectors] == ['Press', None, None, None, None, 'Press']

    def test_car_profile_list_replaces_it(self, car_profile_dir):
        (car_profile_dir / 'params').mkdir(parents=True)
        own = {'poke': [{'name': 'servo', 'where': 'the servo plug on the drive board'}]}
        (car_profile_dir / 'params' / 'health.yaml').write_text(yaml.safe_dump(own))
        assert health.poke_connectors() == own['poke']

    def test_poke_steps_start_still(self):
        steps = health.poke_steps([{'name': 'fan', 'where': "the fan's plug on the Jetson"}])
        assert [s.name for s in steps] == ['still', 'fan']
        assert steps[1].prompt == "Press and wiggle the fan's plug on the Jetson."
        assert steps[1].seconds == health.POKE_SEC

    def test_a_connector_pressed_only(self):
        steps = health.poke_steps(health.poke_connectors())
        assert steps[1].prompt == (
            "Press the drive board's USB lead where it enters the Jetson, without loosening it."
        )
        assert steps[-1].prompt.startswith('Press the battery plug')
        assert steps[2].prompt.startswith('Press and wiggle the lidar')

    def test_shake_steps_start_still(self):
        assert [s.name for s in health.shake_steps()][:2] == ['still', 'left and right']


class TestMotionReport:
    def test_events_table_in_the_report(self, tmp_path):
        checks = [health.Check('poke', 'camera USB', 'FAIL', 'min 5.062 V; 1 usb')]
        events = [{'t': 31.2, 'step': 'camera USB', 'kind': 'usb', 'detail': 'USB disconnect'}]
        health.write_report(tmp_path, 'now', 'car1', checks, {'events': events})
        md = (tmp_path / 'report.md').read_text()
        assert '## Poke test' in md and '## Events' in md
        assert '| 31.20 | camera USB | usb | USB disconnect |' in md

    def test_teleop_stopped_ends_with_a_fail_row(self, monkeypatch, tmp_path):
        class Idle:
            link_count = 0

            def __init__(self, _dir):
                pass

            def start(self):
                pass

            def stop(self):
                pass

        monkeypatch.setattr(health.health_watch, 'Watch', Idle)
        monkeypatch.setattr(health, 'TELEOP_WAIT_SEC', 0.2)
        checks, extra = health.run_motion('shake', [], health.shake_steps(), tmp_path)
        assert [(c.name, c.status) for c in checks] == [('teleop', 'FAIL')]
        assert 'racecar service start teleop' in checks[0].detail and extra == {}

    def test_run_charges_events_and_keeps_the_input_samples(self, monkeypatch, tmp_path):
        class Busy:
            link_count = 1

            def __init__(self, _dir):
                self.t0 = 100.0
                self.clock = lambda: 100.0
                # The first event falls before the still step, while the
                # subscriptions are starting, and is dropped.
                self.events = [
                    watch.Event(99.5, 'usb', 'usb 1-2.1.4: USB disconnect, device number 7'),
                    watch.Event(122.5, 'ESP32 link', '110 ms without a frame'),
                ]
                self.inputs = [(101.0, 5.07, 6.7), (112.0, 5.062, 6.9), (135.0, 5.066, 6.8)]
                self.scan_times = []

            def start(self):
                pass

            def stop(self):
                pass

        def run_steps(steps, clock, ask, out):
            for i, step in enumerate(steps):
                step.start, step.end = 100.0 + 10.0 * i, 105.0 + 10.0 * i

        monkeypatch.setattr(health.health_watch, 'Watch', Busy)
        monkeypatch.setattr(health.health_watch, 'run_steps', run_steps)
        lines = []
        steps = health.poke_steps([{'name': 'a', 'where': 'a'}, {'name': 'b', 'where': 'b'}])
        checks, extra = health.run_motion('poke', ['Setup.'], steps, tmp_path, lines.append)
        assert lines == ['Setup.']
        assert [(c.name, c.status) for c in checks] == [
            ('still', 'OK'),
            ('a', 'OK'),
            ('b', 'FAIL'),
        ]
        assert extra['events'] == [
            {'t': 22.5, 'step': 'b', 'kind': 'ESP32 link', 'detail': '110 ms without a frame'}
        ]
        assert extra['input_samples'] == [(1.0, 5.07, 6.7), (12.0, 5.062, 6.9), (35.0, 5.066, 6.8)]


class TestInputLoop:
    def test_ends_without_a_power_monitor(self, monkeypatch, tmp_path):
        monkeypatch.setattr(watch.sysinfo, 'read_power_rails', dict)
        w = watch.Watch(tmp_path)
        w._input_loop()
        assert w.inputs == [] and w.events == []

    def test_skips_one_failed_read(self, monkeypatch, tmp_path):
        rails = [
            {'VDD_IN': {'mv': 5070, 'ma': 1320, 'mw': 6692}},
            {},
            {'VDD_IN': {'mv': 4700, 'ma': 1360, 'mw': 6392}},
        ]
        read = lambda: rails.pop(0) if rails else {}  # noqa: E731  a stand-in reader
        monkeypatch.setattr(watch.sysinfo, 'read_power_rails', read)
        times = iter([1.0, 2.0])
        w = watch.Watch(tmp_path, clock=lambda: next(times))
        waits = []

        def wait(seconds):
            waits.append(seconds)
            if not rails:
                w._stop.set()
            return w._stop.is_set()

        monkeypatch.setattr(w._stop, 'wait', wait)
        w._input_loop()
        assert w.inputs == [(1.0, 5.07, 6.692), (2.0, 4.7, 6.392)]
        assert [(e.kind, e.detail) for e in w.events] == [('input rail', '4.700 V')]
        assert waits == [watch.sysinfo.INPUT_SAMPLE_SEC] * 3


class TestLinkEvents:
    def test_new_counts_become_events(self):
        before = {'parse_failures': 1, 'reconnects': 0, 'unknown_lines': 2}
        after = {'parse_failures': 3, 'reconnects': 1, 'unknown_lines': 5}
        assert watch.link_events(before, after) == ['2 parse failures', '1 reconnect']

    def test_first_report_has_no_events(self):
        assert watch.link_events({}, {'parse_failures': 9}) == []

    def test_gap_mark_is_the_link_reports_stall_mark(self):
        from neoracer_ros2_driver import controller_link

        assert watch.LINK_GAP_SEC * 1000 == controller_link.STALL_MS
