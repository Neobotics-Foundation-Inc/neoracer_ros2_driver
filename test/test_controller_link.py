"""Unit tests for neoracer_ros2_driver/controller_link.py."""

from neoracer_ros2_driver import controller_link


def _stream(stats, start, count, step=0.005, tag='s'):
    for i in range(count):
        stats.frame(start + i * step, tag)


class TestCounts:
    def test_steady_stream(self):
        stats = controller_link.LinkStats(0.0)
        _stream(stats, 0.001, 200)
        report = stats.report(1.0)
        assert report['level'] == controller_link.OK and report['message'] == '200 Hz'
        values = report['values']
        assert values[controller_link.RATE_KEY] == '200.0' and values['gap_ms'] == '5.0'
        assert values['frames'] == '200' and values['parse_failures'] == '0'

    def test_slow_lines_are_frames_but_not_the_rate(self):
        # `b`, `r` and `m` arrive beside the state frame; the rate is the
        # rate of the 200 Hz topics, so only the state frame feeds it.
        stats = controller_link.LinkStats(0.0)
        _stream(stats, 0.001, 200)
        _stream(stats, 0.0, 20, step=0.05, tag='m')
        _stream(stats, 0.0, 10, step=0.1, tag='r')
        stats.frame(0.5, 'b')
        values = stats.report(1.0)['values']
        assert values[controller_link.RATE_KEY] == '200.0' and values['gap_ms'] == '5.0'
        assert values['frames'] == '231'

    def test_legacy_odometry_line_is_the_state_frame(self):
        # Pre-V1.1 firmware sends `o` and `i` apart; /odom comes from `o`.
        stats = controller_link.LinkStats(0.0)
        _stream(stats, 0.0, 200, tag='o')
        _stream(stats, 0.0, 200, tag='i')
        values = stats.report(1.0)['values']
        assert values[controller_link.RATE_KEY] == '200.0' and values['frames'] == '400'

    def test_gap_is_measured_by_the_host_clock(self):
        stats = controller_link.LinkStats(0.0)
        stats.frame(0.0, 's')
        stats.frame(0.030, 's')  # read 25 ms late
        report = stats.report(1.0)
        assert report['level'] == controller_link.OK
        assert report['values']['gap_ms'] == '30.0'
        assert report['values']['longest_gap_ms'] == '30.0'

    def test_gap_over_stall_ms_warns(self):
        stats = controller_link.LinkStats(0.0)
        stats.frame(0.0, 's')
        stats.frame(controller_link.STALL_MS / 1000.0 + 0.01, 's')
        report = stats.report(1.0)
        assert report['level'] == controller_link.WARN
        assert report['message'] == '2 Hz, frames lost'

    def test_longest_gap_outlives_the_window(self):
        stats = controller_link.LinkStats(0.0)
        stats.frame(0.0, 's')
        stats.frame(0.040, 's')
        _stream(stats, 0.045, 192)
        stats.report(1.0)
        _stream(stats, 1.005, 200)
        values = stats.report(2.0)['values']
        assert values['gap_ms'] == '5.0' and values['longest_gap_ms'] == '40.0'

    def test_parse_failure_counts_and_warns(self):
        stats = controller_link.LinkStats(0.0)
        _stream(stats, 0.0, 3)
        stats.parse_failure()
        assert stats.counts['parse_failures'] == 1
        assert stats.report(1.0)['level'] == controller_link.WARN

    def test_unknown_line_is_counted_but_does_not_warn(self):
        # As upstream's skipped bytes: noted in the totals, not a lost frame.
        stats = controller_link.LinkStats(0.0)
        _stream(stats, 0.0, 200)
        stats.unknown_line()
        report = stats.report(1.0)
        assert stats.counts['unknown_lines'] == 1
        assert report['level'] == controller_link.OK and report['values']['unknown_lines'] == '1'

    def test_reconnect_does_not_read_as_a_gap(self):
        stats = controller_link.LinkStats(0.0)
        stats.frame(0.0, 's')
        stats.reconnect()
        stats.frame(5.0, 's')
        assert stats.counts['reconnects'] == 1 and stats.longest_gap_ms == 0.0
        assert stats.report(5.0)['level'] == controller_link.WARN

    def test_no_frames_is_an_error(self):
        report = controller_link.LinkStats(0.0).report(1.0)
        assert report['level'] == controller_link.ERROR and report['message'] == 'no frames'

    def test_window_starts_over_after_a_report(self):
        stats = controller_link.LinkStats(0.0)
        stats.parse_failure()
        assert not stats.due(0.5) and stats.due(1.0)
        stats.report(1.0)
        _stream(stats, 1.005, 200)
        report = stats.report(2.0)
        assert report['level'] == controller_link.OK
        assert report['values']['parse_failures'] == '1'

    def test_report_values_are_strings_for_the_diagnostic_status(self):
        stats = controller_link.LinkStats(0.0)
        _stream(stats, 0.0, 2)
        values = stats.report(1.0)['values']
        assert set(values) == {controller_link.RATE_KEY, 'gap_ms', 'longest_gap_ms'} | set(
            controller_link.COUNTERS
        )
        assert all(isinstance(v, str) for v in values.values())


def test_stall_mark_is_ten_frames_of_the_200_hz_stream():
    assert controller_link.STALL_MS == 50.0
    assert controller_link.STATE_TAGS == {'s', 'o'}
