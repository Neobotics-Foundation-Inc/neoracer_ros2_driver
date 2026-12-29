"""Tests for neoracer_ros2_driver/check_words.py, check rows worded for the pages."""

from neoracer_ros2_driver import check_words as cw
import pytest


@pytest.mark.parametrize(
    'repair, shown',
    [
        ('Calibrate lidar', 'Calibrate the lidar'),
        ('Calibrate odom again', 'Recalibrate the odometry'),
        ('Calibrate dynamics', 'Calibrate the vehicle dynamics'),
        ('Start teleop: racecar service start teleop', 'Start teleop'),
        ('Restart teleop', 'Restart teleop'),
        ('', ''),
    ],
)
def test_repairs(repair, shown):
    assert cw.check_repair(repair) == shown


@pytest.mark.parametrize(
    'detail, shown',
    [
        ('no data', 'No reading'),
        ('no reading', 'No reading'),
        ('not calibrated: lidar, odom', 'Not calibrated: lidar, odometry'),
        ('last check failed: steering', 'Last check failed: steering'),
        ('every step calibrated', 'Every step calibrated'),
        ('9.810 m/s^2 (+0.0%)', '9.810 m/s² (+0.0%)'),
        ('3 reconnect(s), 1 parse failure(s)', '3 reconnects, 1 parse failure'),
        (
            'kernel log 0 NVMe, 2 PCIe, 0 USB error line(s) this boot; first: x',
            '2 PCIe errors this boot',
        ),
        ('kernel log 0 NVMe, 0 PCIe, 0 USB error line(s) this boot', 'No errors this boot'),
    ],
)
def test_details(detail, shown):
    assert cw.check_detail(detail) == shown


def test_row_names_and_links():
    row = cw.check_row({'name': 'health link', 'detail': '8 checks', 'link': '/handbook/health'})
    assert (row['name'], row['link']) == ('ESP32 link', 'handbook/health')
    assert cw.check_row({'name': 'camera color rate'})['name'] == 'Camera color rate'
    assert cw.checks_last(None) is None
    last = {'rows': [{'name': 'health power', 'detail': 'no data', 'repair': 'Calibrate odom'}]}
    assert cw.checks_last(last)['rows'] == [
        {'name': 'Power', 'detail': 'No reading', 'repair': 'Calibrate the odometry', 'link': ''}
    ]
