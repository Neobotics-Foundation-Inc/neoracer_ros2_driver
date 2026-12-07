"""Shared test helpers: load scripts/*.py by path (scripts/ is not a package)."""

from http.server import ThreadingHTTPServer
import importlib.util
import json
from pathlib import Path
import sys
import threading
from types import ModuleType
import urllib.request

import pytest

SCRIPTS = Path(__file__).resolve().parent.parent / 'scripts'
# The lab dashboards, one folder each under scripts/dashboards/.
DASHBOARDS = ('wallfollow', 'camlabel', 'pursuit', 'eps', 'smartfollow', 'linefollow', 'webteleop')
# Script folders searched by load_script, in order.
SCRIPT_DIRS = (
    SCRIPTS,
    SCRIPTS / 'calibration',
    SCRIPTS / 'validation',
    SCRIPTS / 'dashboards',
    *(SCRIPTS / 'dashboards' / name for name in DASHBOARDS),
)


def load_script(name: str) -> ModuleType:
    """
    Import scripts/<name>.py and register it in sys.modules under `name`.

    Registration is required: dataclasses resolve annotations through
    sys.modules, and dashboard.py and watchdog.py import sysinfo by that name.
    A module already loaded from the same file is returned as is, so every
    test file sees one module object to monkeypatch.
    """
    path = next((d / f'{name}.py' for d in SCRIPT_DIRS if (d / f'{name}.py').is_file()), None)
    assert path is not None, f'{name}.py not found in {SCRIPT_DIRS}'
    existing = sys.modules.get(name)
    if existing is not None and Path(getattr(existing, '__file__', '') or '').resolve() == path:
        return existing
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def load_controller() -> ModuleType:
    """
    Import controller.py; off the car, with a stand-in serial module for the caller only.

    The stand-in and the module loaded with it leave sys.modules again, so the
    other test files still skip what needs pyserial.
    """
    try:
        import serial  # noqa: F401
    except ImportError:
        pass
    else:
        return pytest.importorskip('neoracer_ros2_driver.controller')
    fake = ModuleType('serial')
    fake.SerialException = OSError  # type: ignore[attr-defined]
    sys.modules['serial'] = fake
    try:
        return pytest.importorskip('neoracer_ros2_driver.controller')
    finally:
        sys.modules.pop('serial', None)
        sys.modules.pop('neoracer_ros2_driver.controller', None)


def post_json(handler: type, path: str, body: dict) -> bytes:
    """
    Serve a dashboard's Handler on a free local port, POST `body` as JSON and return the reply.

    json.dumps writes a float NaN as NaN and infinity as Infinity, and
    json.loads reads them back, so a test posts what a request made by hand
    can carry.
    """
    server = ThreadingHTTPServer(('127.0.0.1', 0), handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        url = f'http://127.0.0.1:{server.server_address[1]}{path}'
        request = urllib.request.Request(url, data=json.dumps(body).encode(), method='POST')
        with urllib.request.urlopen(request, timeout=5) as reply:
            return reply.read()
    finally:
        server.shutdown()
        server.server_close()


@pytest.fixture(scope='session', autouse=True)
def _car_profile_session(tmp_path_factory):
    """Point the car profile away from the car's own before module fixtures run."""
    with pytest.MonkeyPatch.context() as mp:
        mp.setenv('RACECAR_CONFIG_DIR', str(tmp_path_factory.mktemp('car_profile_session')))
        yield


@pytest.fixture(autouse=True)
def car_profile_dir(_car_profile_session, tmp_path, monkeypatch):
    """Point the car profile at a temporary folder, so no test touches the car's own."""
    path = tmp_path / 'car_profile'
    monkeypatch.setenv('RACECAR_CONFIG_DIR', str(path))
    return path


@pytest.fixture(scope='session', autouse=True)
def _data_root_session(tmp_path_factory):
    """
    Point the data root at a temporary folder for the whole session.

    Session scope runs before module fixtures that import scripts, which read
    the data root into module constants (LOG_DIR, DATASET).
    """
    from neoracer_ros2_driver import data_root

    path = tmp_path_factory.mktemp('data_root')
    with pytest.MonkeyPatch.context() as mp:
        mp.setenv('RACECAR_DATA_DIR', str(path))
        data_root.reset()
        yield path
    data_root.reset()


@pytest.fixture
def data_root_dir(_data_root_session):
    return _data_root_session
