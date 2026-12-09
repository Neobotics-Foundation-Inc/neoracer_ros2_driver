"""
Tests for spin.py: the EventsExecutor where rclpy has one, rclpy.spin where it does not.

Humble has no rclpy.experimental, so the fallback is the path the car runs.
Both paths are driven here with the module's rclpy and the executor replaced,
so the tests run with the stand-in rclpy and on the car alike.
"""

import sys
from types import ModuleType, SimpleNamespace

from neoracer_ros2_driver import spin as spin_module
import pytest


class _Executor:
    """An EventsExecutor that records its calls; `fail` makes spin() raise."""

    made: list['_Executor'] = []
    fail: BaseException | None = None

    def __init__(self):
        self.calls = []
        _Executor.made.append(self)

    def add_node(self, node):
        self.calls.append(('add_node', node))

    def spin(self):
        self.calls.append(('spin', None))
        if _Executor.fail is not None:
            raise _Executor.fail

    def shutdown(self):
        self.calls.append(('shutdown', None))


@pytest.fixture
def executor(monkeypatch):
    """Give rclpy an experimental module whose EventsExecutor is _Executor."""
    module = ModuleType('rclpy.experimental')
    module.EventsExecutor = _Executor  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, 'rclpy.experimental', module)
    monkeypatch.setattr(_Executor, 'made', [])
    monkeypatch.setattr(_Executor, 'fail', None)
    return _Executor


@pytest.fixture
def rclpy_spin(monkeypatch):
    """Replace the module's rclpy with one that records what spin() is given."""
    spun = []
    monkeypatch.setattr(spin_module, 'rclpy', SimpleNamespace(spin=spun.append))
    return spun


def test_falls_back_to_rclpy_spin_without_the_experimental_executor(monkeypatch, rclpy_spin):
    # None in sys.modules makes the import raise ModuleNotFoundError, as Humble does.
    monkeypatch.setitem(sys.modules, 'rclpy.experimental', None)
    node = object()
    spin_module.spin(node)
    assert rclpy_spin == [node]


def test_spins_on_the_events_executor_when_rclpy_has_one(executor, rclpy_spin):
    node = object()
    spin_module.spin(node)
    (made,) = executor.made
    assert made.calls == [('add_node', node), ('spin', None), ('shutdown', None)]
    assert rclpy_spin == []


def test_the_executor_is_shut_down_when_spin_is_interrupted(executor, rclpy_spin):
    executor.fail = KeyboardInterrupt()
    with pytest.raises(KeyboardInterrupt):
        spin_module.spin(object())
    (made,) = executor.made
    assert made.calls[-1] == ('shutdown', None)
