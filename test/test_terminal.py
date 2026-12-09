"""Unit tests for scripts/terminal.py: sessions, login, network, proxy rules, ttyd command."""

import http.client
from http.server import BaseHTTPRequestHandler
import json
import logging
import os
from pathlib import Path
import shutil
import socket
import tempfile
import threading
from types import SimpleNamespace

from conftest import load_script
import pytest

term = load_script('terminal')


class TestSessions:
    def test_create_and_touch(self):
        s = term.Sessions(idle_sec=60)
        token = s.create(0.0)
        assert len(token) == 64
        assert s.touch(token, 30.0) and s.touch(token, 80.0)

    def test_idle_end(self):
        s = term.Sessions(idle_sec=60)
        token = s.create(0.0)
        assert not s.touch(token, 61.0)
        assert not s.touch(token, 62.0)

    def test_alive_does_not_renew(self):
        s = term.Sessions(idle_sec=60)
        token = s.create(0.0)
        assert s.alive(token, 50.0)
        assert not s.alive(token, 61.0)

    def test_unknown_and_dropped(self):
        s = term.Sessions()
        assert not s.touch(None, 0.0) and not s.touch('x', 0.0)
        token = s.create(0.0)
        s.drop(token)
        assert not s.touch(token, 1.0)


IP, OTHER = '10.42.0.5', '10.42.0.6'


def _fail(guard, ip, now, times=1):
    for _ in range(times):
        assert guard.begin(ip, now)
        guard.settle(ip, False, now)


class TestLoginGuard:
    def test_locks_an_address_after_five_failures(self):
        g = term.LoginGuard()
        _fail(g, IP, 0.0, 4)
        assert not g.locked(IP, 0.0)
        _fail(g, IP, 0.0)
        assert g.locked(IP, 1.0) and not g.begin(IP, 1.0)
        assert not g.locked(IP, 61.0) and g.begin(IP, 61.0)

    def test_another_address_still_logs_in(self):
        g = term.LoginGuard()
        _fail(g, IP, 0.0, 5)
        assert not g.begin(IP, 1.0)
        assert not g.locked(OTHER, 1.0) and g.begin(OTHER, 1.0)
        g.settle(OTHER, True, 1.0)

    def test_success_clears_the_count(self):
        g = term.LoginGuard()
        _fail(g, IP, 0.0, 4)
        assert g.begin(IP, 0.0)
        g.settle(IP, True, 0.0)
        _fail(g, IP, 0.0)
        assert not g.locked(IP, 0.0)

    @pytest.mark.parametrize('later', [60.0, 3600.0])
    def test_a_wrong_password_a_minute_old_no_longer_counts(self, later):
        # Four mistyped passwords from an hour ago leave the address a fresh
        # five tries, not one.
        g = term.LoginGuard()
        _fail(g, IP, 0.0, 4)
        assert g.begin(IP, later)
        g.settle(IP, False, later)
        assert g._clients[IP].failures == 1 and not g.locked(IP, later)

    @pytest.mark.parametrize('later', [30.0, 59.9])
    def test_five_wrong_passwords_within_a_minute_lock(self, later):
        g = term.LoginGuard()
        _fail(g, IP, 0.0, 4)
        _fail(g, IP, later)
        assert g.locked(IP, later) and not g.begin(IP, later)

    def test_the_prune_drops_an_entry_whose_last_failure_is_a_minute_old(self):
        g = term.LoginGuard()
        _fail(g, IP, 0.0, 4)
        assert len(g) == 1
        assert g.begin(OTHER, 59.0)
        assert IP in g._clients  # its failures still count
        assert g.begin('10.42.0.7', 60.0)
        assert IP not in g._clients

    def test_an_attempt_counts_before_it_settles(self):
        # Ten wrong passwords at once from one address: five reach PAM.
        g = term.LoginGuard()
        assert [g.begin(IP, 0.0) for _ in range(10)] == [True] * 5 + [False] * 5
        assert not g.locked(IP, 0.0) and g.begin(OTHER, 0.0)
        for _ in range(5):
            g.settle(IP, False, 0.1)
        assert g.locked(IP, 1.0) and not g.locked(OTHER, 1.0)

    def test_twenty_failures_from_any_addresses_lock_everyone(self):
        g = term.LoginGuard()
        for i in range(19):
            _fail(g, f'10.42.0.{i + 10}', float(i))
        assert g.begin('10.42.0.100', 19.0)
        g.settle('10.42.0.100', False, 19.0)
        assert g.locked('10.42.0.200', 19.5) and not g.begin('10.42.0.200', 19.5)
        assert not g.locked('10.42.0.200', 80.0) and g.begin('10.42.0.200', 80.0)

    def test_old_failures_leave_the_global_window(self):
        g = term.LoginGuard()
        for i in range(19):
            _fail(g, f'10.42.0.{i + 10}', float(i))
        _fail(g, '10.42.0.100', 70.0)
        assert g.begin('10.42.0.200', 70.0)

    def test_a_success_leaves_the_global_window(self):
        # Correct logins never count toward the backstop, so a class logging
        # in within a minute locks nobody out.
        g = term.LoginGuard()
        for i in range(19):
            _fail(g, f'10.42.0.{i + 10}', 0.0)
        for _ in range(5):
            assert g.begin(OTHER, 1.0)
            g.settle(OTHER, True, 1.0)
        assert g.begin('10.42.0.200', 2.0)

    def test_an_entry_goes_once_its_lock_has_ended(self):
        g = term.LoginGuard()
        _fail(g, IP, 0.0, 5)
        assert g.begin(OTHER, 1.0)
        g.settle(OTHER, True, 1.0)
        assert len(g) == 2  # the locked address and the success, until the next attempt
        assert g.begin('10.42.0.7', 59.0)
        assert OTHER not in g._clients and IP in g._clients  # the lock still holds
        assert g.begin('10.42.0.8', 61.0)
        assert IP not in g._clients  # its lock has ended with no failure counted

    def test_the_oldest_address_goes_when_the_table_is_full(self):
        g = term.LoginGuard(addresses=2)
        for ip in ('10.42.0.10', '10.42.0.11', '10.42.0.12'):
            assert g.begin(ip, 0.0)  # three attempts in flight
        assert len(g) == 2 and '10.42.0.10' not in g._clients

    def test_constants(self):
        assert term.LOCK_FAILURES == 5 and term.LOCK_SEC == 60.0
        assert term.GLOBAL_LOCK_FAILURES == 20 and term.FAIL_DELAY_SEC == 3.0


class TestRules:
    @pytest.mark.parametrize(
        'ip, allow_lan, allowed',
        [
            ('10.42.0.15', False, True),
            ('192.168.10.153', False, True),
            ('127.0.0.1', False, True),
            ('10.0.0.5', False, False),
            ('192.168.11.5', False, False),
            ('10.0.0.5', True, True),
            ('not an ip', False, False),
        ],
    )
    def test_client_allowed(self, ip, allow_lan, allowed):
        assert term.client_allowed(ip, allow_lan) is allowed

    def test_car_networks_are_the_access_point_and_the_router_link(self):
        assert [str(n) for n in term.CAR_NETWORKS] == ['10.42.0.0/24', '192.168.10.0/24']

    @pytest.mark.parametrize(
        'origin, host, ok',
        [
            ('http://10.42.0.1:8091', '10.42.0.1:8091', True),
            ('http://evil.example', '10.42.0.1:8091', False),
            ('http://10.42.0.1:8080', '10.42.0.1:8091', False),
            (None, '10.42.0.1:8091', False),
        ],
    )
    def test_origin_ok(self, origin, host, ok):
        assert term.origin_ok(origin, host) is ok

    @pytest.mark.parametrize(
        'path, target',
        [
            ('/pane/main/', ('main', '/pane/')),
            ('/pane/t1/ws?arg=evil', ('t1', '/pane/ws')),
            ('/pane/t1/token', ('t1', '/pane/token')),
            ('/pane/BAD/', None),
            ('/pane/a-b/', None),
            ('/pane/' + 'a' * 17 + '/', None),
            ('/other/x/', None),
            ('/pane', None),
        ],
    )
    def test_pane_target(self, path, target):
        assert term.pane_target(path) == target

    def test_upstream_request_fixes_the_tmux_argument(self):
        headers = [('Host', 'car:8091'), ('Cookie', 'rcn_terminal=x'), ('Accept', '*/*')]
        raw = term.upstream_request('GET', '/pane/ws', 't1', headers, upgrade=False).decode()
        lines = raw.split('\r\n')
        assert lines[0] == 'GET /pane/ws?arg=rcn-t1 HTTP/1.1'
        assert 'Accept: */*' in lines and 'Host: localhost' in lines
        assert 'Connection: close' in lines
        assert not any(line.startswith('Cookie') for line in lines)
        assert raw.endswith('\r\n\r\n')

    def test_upstream_request_keeps_the_upgrade(self):
        headers = [('Connection', 'Upgrade'), ('Upgrade', 'websocket')]
        raw = term.upstream_request('GET', '/pane/ws', 't1', headers, upgrade=True).decode()
        assert 'Connection: Upgrade' in raw and 'Connection: close' not in raw

    def test_writable_flag_follows_the_installed_ttyd(self):
        # The car's ttyd 1.6 (jammy) has -R and no -W; ttyd 1.7 has -W.
        def help_text(text):
            return lambda *a, **k: SimpleNamespace(stdout='', stderr=text, returncode=0)

        old = '  -R, --readonly          Do not allow clients to write to the TTY\n'
        new = '  -W, --writable          Allow clients to write to the TTY (readonly by default)\n'
        assert term.ttyd_writable_flag(help_text(old)) == []
        assert term.ttyd_writable_flag(help_text(new)) == ['-W']

        def missing(*a, **k):
            raise OSError

        assert term.ttyd_writable_flag(missing) == ['-W']
        argv = term.ttyd_argv(Path('/s'), Path('/c'), Path('/w'), writable=[])
        assert '-W' not in argv and argv[5] == '-a'

    def test_ttyd_command(self):
        argv = term.ttyd_argv(Path('/run/x/ttyd.sock'), Path('/c/terminal.tmux.conf'), Path('/w'))
        assert argv[:5] == ['ttyd', '-i', '/run/x/ttyd.sock', '-b', '/pane']
        assert '-W' in argv and '-a' in argv and '-p' not in argv
        start = argv.index('tmux')
        tmux = argv[start:]
        assert tmux == [
            'tmux',
            '-L',
            'neoracer-terminal',
            '-f',
            '/c/terminal.tmux.conf',
            'new-session',
            '-A',
            '-c',
            '/w',
            '-s',
        ]

    def test_tmux_conf_keeps_the_status_line_and_skips_fill_character(self):
        # Upstream fills the unused area of a shared terminal with blanks
        # through fill-character, an option tmux 3.3 added; the car's tmux is
        # 3.2a, which has no such option, so the line is left out.
        conf = (Path(term.CONFIG_DIR) / 'terminal.tmux.conf').read_text()
        settings = [line for line in conf.splitlines() if not line.startswith('#')]
        assert not any('fill-character' in line for line in settings), settings
        assert 'set -g status on' in settings and 'set -g history-limit 50000' in settings
        assert '`neoracer-terminal`' in conf

    def test_start_dir(self, tmp_path):
        assert term.start_dir(tmp_path) == tmp_path
        assert term.start_dir(tmp_path / 'missing') == Path.home()

    def test_runtime_dir_is_private(self, tmp_path, monkeypatch):
        monkeypatch.setenv('RUNTIME_DIRECTORY', str(tmp_path / 'rt'))
        path = term.runtime_dir()
        assert os.stat(path).st_mode & 0o777 == 0o700


class TestNeoRacerNames:
    """The NeoRacer's port and names: 8091, `neoracer-terminal` for the socket and PAM."""

    def test_port_is_clear_of_the_lab_dashboards_and_the_map_viewer(self):
        # 8081 to 8087 are the seven lab dashboards and 8088 the map viewer.
        assert term.PORT == 8091

    def test_socket_pam_service_and_runtime_folder_share_one_name(self, tmp_path, monkeypatch):
        assert term.TMUX_SOCKET == term.PAM_SERVICE == 'neoracer-terminal'
        monkeypatch.delenv('RUNTIME_DIRECTORY', raising=False)
        monkeypatch.setattr(term.os, 'getuid', lambda: 1000)
        monkeypatch.setattr(term.Path, 'mkdir', lambda self, **kw: None)
        monkeypatch.setattr(term.Path, 'chmod', lambda self, mode: None)
        assert term.runtime_dir() == Path('/run/user/1000/neoracer-terminal')

    def test_tmux_sessions_are_named_for_the_neoracer_socket(self):
        assert 'neoracer-terminal' in term.ttyd_argv(Path('/s'), Path('/c'), Path('/w'))
        assert 'racecar-terminal' not in Path(term.__file__).read_text()

    def test_the_driver_package_is_the_neoracer_one(self):
        source = Path(term.__file__).read_text()
        assert 'from neoracer_ros2_driver import' in source
        assert 'racecar_neo_ros2_driver' not in source

    @pytest.mark.parametrize('page', ['terminal.html', 'terminal_login.html'])
    def test_pages_use_the_neoracer_assets(self, page):
        text = (Path(term.SCRIPT_DIR) / page).read_text()
        assert '/ui/neoracer.css?v=' in text and '/ui/theme.js?v=' in text
        assert 'class="for-dark" src="/ui/brand/neoracer-logo-reversed.svg"' in text
        assert '<title>Terminal · NeoRacer</title>' in text
        lower = text.lower()
        for banned in ('--rcn-', 'rcn.css', 'racecar neo', 'barlow', 'kernel'):
            assert banned not in lower, (page, banned)


class _FakeTtyd:
    """A Unix-socket server that answers every request with the request line it got."""

    def __init__(self, path):
        self.path = path
        self.srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.srv.bind(str(path))
        self.srv.listen(4)
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        while True:
            try:
                conn, _ = self.srv.accept()
            except OSError:
                return
            data = conn.recv(65536)
            line = data.split(b'\r\n')[0]
            conn.sendall(
                b'HTTP/1.1 200 OK\r\nContent-Length: %d\r\nConnection: close\r\n\r\n%s'
                % (len(line), line)
            )
            conn.close()


@pytest.fixture
def client(tmp_path):
    # The socket gets its own short folder: a Unix socket path is limited to
    # about 100 bytes, and off the car pytest's tmp_path alone is longer.
    sock_dir = Path(tempfile.mkdtemp(prefix='rcn-'))
    sock = sock_dir / 'ttyd.sock'
    fake = _FakeTtyd(sock)
    closed = []
    started = []
    ctx = term.Context(
        sock,
        authenticate=lambda u, p: p == 'right',
        allow_lan=lambda: False,
        layout=term.LayoutStore(tmp_path / 'profile' / 'terminal' / 'layout.json'),
        close=lambda pane: closed.append(pane) or pane != 'gone',
        presets=term.PresetStore(
            Path(term.CONFIG_DIR) / 'terminal_presets.json',
            tmp_path / 'profile' / 'terminal' / 'presets.json',
        ),
        start=lambda tree: started.append(tree),
        capture=lambda pane: None if pane == 'gone' else f'scrollback of {pane}\n',
        exports=lambda: tmp_path,
        fail_delay=0,
    )
    srv = term.Server(('127.0.0.1', 0), term.make_handler(ctx))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    def request(method, path, body=None, headers=None):
        conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
        conn.request(method, path, body=body, headers=headers or {})
        resp = conn.getresponse()
        return resp, resp.read()

    def login(password='right'):
        resp, _ = request(
            'POST',
            '/login',
            f'password={password}',
            {'Content-Type': 'application/x-www-form-urlencoded'},
        )
        return resp

    request.login = login
    request.ctx = ctx
    request.port = srv.server_address[1]
    request.closed = closed
    request.started = started
    request.tmp = tmp_path
    yield request
    srv.shutdown()
    srv.server_close()
    fake.srv.close()
    shutil.rmtree(sock_dir, ignore_errors=True)


class TestServer:
    def test_login_page_without_a_session(self, client):
        resp, body = client('GET', '/')
        assert resp.status == 200 and b'action="/login"' in body

    def test_login_sets_a_strict_cookie(self, client):
        resp = client.login()
        cookie = resp.getheader('Set-Cookie')
        assert resp.status == 303 and resp.getheader('Location') == '/'
        assert cookie.startswith('rcn_terminal=') and 'HttpOnly' in cookie
        assert 'SameSite=Strict' in cookie

    def test_wrong_password(self, client):
        resp = client.login('wrong')
        assert resp.getheader('Location') == '/?e=password'
        assert resp.getheader('Set-Cookie') is None

    def test_lockout(self, client):
        for _ in range(4):
            client.login('wrong')
        assert client.login('wrong').getheader('Location') == '/?e=locked'
        assert client.login('right').getheader('Location') == '/?e=locked'

    def test_a_refused_login_leaves_the_connection_clean(self, client):
        # A browser follows the redirect on the same kept-alive connection; an
        # unread form body there would be read as the next request line.
        for _ in range(5):
            client.login('wrong')
        conn = http.client.HTTPConnection('127.0.0.1', client.port, timeout=5)
        form = {'Content-Type': 'application/x-www-form-urlencoded'}
        conn.request('POST', '/login', 'password=wrong', form)
        resp = conn.getresponse()
        resp.read()
        assert resp.getheader('Location') == '/?e=locked'
        conn.request('GET', '/?e=locked')
        resp = conn.getresponse()
        resp.read()
        conn.close()
        assert resp.status == 200

    def test_a_wrong_password_is_answered_after_the_delay(self, client, monkeypatch):
        slept = []
        monkeypatch.setattr(term.time, 'sleep', slept.append)
        client.ctx.fail_delay = 2.5
        assert client.login('wrong').getheader('Location') == '/?e=password'
        assert slept == [2.5]
        client.login('right')
        assert slept == [2.5]

    def test_app_page_with_a_session(self, client):
        cookie = client.login().getheader('Set-Cookie').split(';')[0]
        resp, body = client('GET', '/', headers={'Cookie': cookie})
        assert b'id="area"' in body

    def test_pane_goes_to_ttyd_with_the_session_name(self, client):
        cookie = client.login().getheader('Set-Cookie').split(';')[0]
        resp, body = client('GET', '/pane/t1/?arg=-L&arg=x', headers={'Cookie': cookie})
        assert resp.status == 200
        assert body == b'GET /pane/?arg=rcn-t1 HTTP/1.1'

    def test_pane_needs_a_session(self, client):
        assert client('GET', '/pane/t1/')[0].status == 401

    def test_bad_pane_id(self, client):
        cookie = client.login().getheader('Set-Cookie').split(';')[0]
        assert client('GET', '/pane/T1/', headers={'Cookie': cookie})[0].status == 404

    def test_websocket_from_another_site(self, client):
        cookie = client.login().getheader('Set-Cookie').split(';')[0]
        headers = {
            'Cookie': cookie,
            'Upgrade': 'websocket',
            'Connection': 'Upgrade',
            'Origin': 'http://evil.example',
        }
        assert client('GET', '/pane/t1/ws', headers=headers)[0].status == 403

    def test_logout(self, client):
        cookie = client.login().getheader('Set-Cookie').split(';')[0]
        resp, _ = client('POST', '/logout', headers={'Cookie': cookie})
        assert 'Max-Age=0' in resp.getheader('Set-Cookie')
        assert client('GET', '/pane/t1/', headers={'Cookie': cookie})[0].status == 401

    def test_shared_assets(self, client):
        resp, _ = client('GET', '/ui/neoracer.css')
        assert resp.status == 200


def _split(a, b, d='row', ratio=0.5):
    return {'type': 'split', 'dir': d, 'ratio': ratio, 'a': a, 'b': b}


def _pane(i, title=''):
    return {'type': 'pane', 'id': i, 'title': title}


class TestDroppedConnections:
    """A connection the client dropped leaves one log line; another error keeps its traceback."""

    @staticmethod
    def _serve(exc):
        """Serve one request with a handler that raises `exc`, and wait for its thread."""

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):  # noqa: N802
                raise exc

            def log_message(self, fmt, *args):
                pass

        srv = term.Server(('127.0.0.1', 0), Handler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
        try:
            conn.request('GET', '/')
            conn.getresponse()
        except (http.client.HTTPException, OSError):
            pass
        finally:
            conn.close()
        srv.shutdown()
        srv.server_close()  # joins the request thread, so its log line is in by now

    @pytest.mark.parametrize('exc', [ConnectionResetError(), BrokenPipeError()])
    def test_a_dropped_connection_is_one_log_line(self, caplog, capsys, monkeypatch, exc):
        # On the car, ROS's launch logging replaces Python's logger class and
        # new loggers do not propagate, so pytest's capture misses the line
        # without this.
        monkeypatch.setattr(term.log, 'propagate', True)
        with caplog.at_level(logging.INFO, logger='terminal'):
            self._serve(exc)
        assert [r.getMessage() for r in caplog.records] == ['Connection dropped by 127.0.0.1']
        assert capsys.readouterr().err == ''

    def test_another_error_keeps_its_traceback(self, caplog, capsys, monkeypatch):
        monkeypatch.setattr(term.log, 'propagate', True)
        with caplog.at_level(logging.INFO, logger='terminal'):
            self._serve(RuntimeError('boom'))
        assert caplog.records == []
        err = capsys.readouterr().err
        assert 'Traceback' in err and 'RuntimeError: boom' in err

    def test_main_serves_through_this_server(self):
        source = Path(term.__file__).read_text()
        assert "server = Server(('', PORT), make_handler(Context(sock)))" in source


class TestLayout:
    def test_valid_tree(self):
        tree = _split(_pane('main'), _split(_pane('b'), _pane('c'), 'col', 0.3))
        assert term.validate_layout(tree) == tree
        assert term.pane_ids(tree) == ['main', 'b', 'c']

    def test_ratio_clamped_and_title_cut(self):
        tree = term.validate_layout(_split(_pane('a', 'x' * 60), _pane('b'), ratio=0.99))
        assert tree['ratio'] == 0.9 and len(tree['a']['title']) == 40

    @pytest.mark.parametrize(
        'tree',
        [
            None,
            {'type': 'pane', 'id': 'BAD'},
            {'type': 'pane', 'id': 'a', 'title': 3},
            {'type': 'split', 'dir': 'diag', 'a': _pane('a'), 'b': _pane('b')},
            _split(_pane('a'), _pane('a')),
            _split(_pane('a'), _pane('b'), ratio='wide'),
        ],
    )
    def test_rejects(self, tree):
        with pytest.raises(ValueError):
            term.validate_layout(tree)

    def test_pane_limit(self):
        tree = _pane('p0')
        for i in range(1, 9):
            tree = _split(tree, _pane(f'p{i}'))
        with pytest.raises(ValueError):
            term.validate_layout(tree)

    def test_store_default_save_and_conflict(self, tmp_path):
        store = term.LayoutStore(tmp_path / 't' / 'layout.json')
        assert store.load() == {'version': 0, 'layout': term.DEFAULT_LAYOUT}
        tree = _split(_pane('main'), _pane('b'))
        saved, state = store.save(0, tree)
        assert saved and state == {'version': 1, 'layout': tree}
        assert store.load() == state
        saved, state = store.save(0, _pane('main'))
        assert not saved and state['layout'] == tree

    def test_store_survives_a_bad_file(self, tmp_path):
        path = tmp_path / 'layout.json'
        path.write_text('{not json')
        assert term.LayoutStore(path).load()['version'] == 0

    def test_close_pane(self):
        calls = []

        def run(argv, **kwargs):
            calls.append(argv)
            return SimpleNamespace(returncode=0)

        assert term.close_pane('b', run)
        assert calls == [['tmux', '-L', 'neoracer-terminal', 'kill-session', '-t', 'rcn-b']]
        assert not term.close_pane('-t evil', run) and len(calls) == 1


class TestLayoutApi:
    def _cookie(self, client):
        return client.login().getheader('Set-Cookie').split(';')[0]

    def _post(self, client, path, body, cookie, origin=None):
        headers = {'Cookie': cookie, 'Content-Type': 'application/json'}
        if origin:
            headers['Origin'] = origin
        return client('POST', path, json.dumps(body), headers)

    def test_needs_a_session(self, client):
        assert client('GET', '/api/layout')[0].status == 401
        assert client('POST', '/api/layout', '{}')[0].status == 401

    def test_load_and_save(self, client):
        cookie = self._cookie(client)
        resp, body = client('GET', '/api/layout', headers={'Cookie': cookie})
        assert json.loads(body) == {'version': 0, 'layout': term.DEFAULT_LAYOUT}
        tree = _split(_pane('main'), _pane('b'))
        resp, body = self._post(client, '/api/layout', {'version': 0, 'layout': tree}, cookie)
        assert resp.status == 200 and json.loads(body)['version'] == 1
        resp, body = self._post(client, '/api/layout', {'version': 0, 'layout': tree}, cookie)
        assert resp.status == 409 and json.loads(body)['version'] == 1

    def test_bad_layout(self, client):
        cookie = self._cookie(client)
        resp, _ = self._post(client, '/api/layout', {'version': 0, 'layout': {'x': 1}}, cookie)
        assert resp.status == 400

    def test_other_site(self, client):
        cookie = self._cookie(client)
        resp, _ = self._post(
            client, '/api/layout', {'version': 0, 'layout': _pane('a')}, cookie, 'http://evil'
        )
        assert resp.status == 403

    def test_close(self, client):
        cookie = self._cookie(client)
        assert self._post(client, '/api/pane/close', {'id': 'b'}, cookie)[0].status == 200
        assert self._post(client, '/api/pane/close', {'id': 'gone'}, cookie)[0].status == 404
        assert client.closed == ['b', 'gone']

    def test_closed_terminal_does_not_reconnect(self, client):
        cookie = self._cookie(client)
        assert client('GET', '/pane/b/', headers={'Cookie': cookie})[0].status == 200
        self._post(client, '/api/pane/close', {'id': 'b'}, cookie)
        assert client('GET', '/pane/b/', headers={'Cookie': cookie})[0].status == 404
        assert client('GET', '/pane/c/', headers={'Cookie': cookie})[0].status == 200

    def test_page_places_panes_without_moving_iframes(self):
        html = (Path(__file__).resolve().parent.parent / 'scripts' / 'terminal.html').read_text()
        assert 'frame.src = `/pane/${id}/`' in html
        assert 'Ctrl+Shift+E' in html and 'Ctrl+Shift+O' in html
        assert 'attachCustomKeyEventHandler' in html
        assert 'data-tip' not in html
        # The first load must draw even the unsaved default layout (version 0).
        assert 'let version = -1;' in html
        assert '`Terminal ${i + 1}`' in html and 'Pane ${' not in html
        assert '.xterm-viewport::-webkit-scrollbar-thumb' in html
        assert 'id="reset"' in html and 'Close every terminal except Terminal 1?' in html
        assert 'shell' not in html.lower().split('<script>')[1].split('confirm(')[1][:80]


class TestPresets:
    def test_builtin_presets_are_valid(self):
        presets = json.loads((Path(term.CONFIG_DIR) / 'terminal_presets.json').read_text())
        clean = [term.validate_preset(p) for p in presets]
        assert [p['name'] for p in clean] == [
            'One terminal',
            'Teleop logs',
            'Car status',
            'Four terminals',
        ]
        cmds = [n.get('cmd') for p in clean for n in _leaves(p['layout'])]
        assert 'racecar service logs teleop' in cmds and 'htop' in cmds

    @pytest.mark.parametrize('cmd', ['a\nb', 'x' * 301, 3])
    def test_bad_commands(self, cmd):
        with pytest.raises(ValueError):
            term.validate_layout({'type': 'pane', 'id': 'a', 'cmd': cmd})

    def test_store(self, tmp_path):
        store = term.PresetStore(tmp_path / 'none.json', tmp_path / 'mine.json')
        assert store.listing() == {'builtin': [], 'user': []}
        store.save([{'name': ' Mine ', 'layout': _pane('a')}])
        store.save([{'name': 'Mine', 'layout': _split(_pane('a'), _pane('b'))}])
        assert [p['name'] for p in store.listing()['user']] == ['Mine']
        assert store.find('Mine', 'user')['layout']['type'] == 'split'
        assert store.delete('Mine') and not store.delete('Mine')

    def test_store_limit(self, tmp_path):
        store = term.PresetStore(tmp_path / 'none.json', tmp_path / 'mine.json')
        store.save([{'name': f'p{i}', 'layout': _pane('a')} for i in range(20)])
        with pytest.raises(ValueError):
            store.save([{'name': 'one more', 'layout': _pane('a')}])

    def test_fresh_ids(self):
        tree = _split(_pane('a'), _pane('b'))
        fresh = term.fresh_ids(tree)
        ids = term.pane_ids(fresh)
        assert len(set(ids)) == 2 and not set(ids) & {'a', 'b'}
        assert all(term.PANE_ID.match(i) for i in ids)

    def test_start_terminals(self):
        calls = []
        tree = _split(_pane('x'), {'type': 'pane', 'id': 'y', 'title': '', 'cmd': 'htop'})
        term.start_terminals(
            tree, Path('/c.conf'), Path('/w'), lambda argv, **kw: calls.append(argv)
        )
        base = ['tmux', '-L', 'neoracer-terminal', '-f', '/c.conf']
        assert calls == [
            [*base, 'new-session', '-d', '-c', '/w', '-s', 'rcn-x'],
            [*base, 'new-session', '-d', '-c', '/w', '-s', 'rcn-y'],
            [*base, 'send-keys', '-t', 'rcn-y', '-l', 'htop'],
            [*base, 'send-keys', '-t', 'rcn-y', 'Enter'],
        ]

    def test_scrollback(self):
        calls = []

        def run(argv, **kwargs):
            calls.append(argv)
            return SimpleNamespace(returncode=0, stdout='line 1\nline 2\n\n\n')

        assert term.scrollback('a', run) == 'line 1\nline 2\n'
        assert calls[0][-2:] == ['-t', 'rcn-a'] and '-S' in calls[0]
        assert term.scrollback('BAD', run) is None

    def test_export_name(self):
        name = term.export_name('Teleop logs / 2', 0.0)
        assert name.endswith('-Teleop-logs-2.txt') and name[:8].isdigit()
        assert term.export_name('', 0.0).endswith('-terminal.txt')


def _leaves(node):
    return [node] if node['type'] == 'pane' else _leaves(node['a']) + _leaves(node['b'])


class TestPresetApi:
    def _cookie(self, client):
        return client.login().getheader('Set-Cookie').split(';')[0]

    def _post(self, client, path, body, cookie):
        headers = {'Cookie': cookie, 'Content-Type': 'application/json'}
        return client('POST', path, json.dumps(body), headers)

    def test_list(self, client):
        cookie = self._cookie(client)
        resp, body = client('GET', '/api/presets', headers={'Cookie': cookie})
        data = json.loads(body)
        assert resp.status == 200 and len(data['builtin']) == 4 and data['user'] == []

    def test_apply_starts_new_terminals_and_closes_the_old(self, client):
        cookie = self._cookie(client)
        resp, body = self._post(
            client, '/api/presets/apply', {'name': 'Car status', 'kind': 'builtin'}, cookie
        )
        state = json.loads(body)
        assert resp.status == 200 and state['version'] == 1
        assert len(client.started) == 1 and client.started[0] == state['layout']
        assert client.closed == ['main']
        assert [n.get('cmd') for n in _leaves(state['layout'])] == ['racecar status', 'htop']

    def test_apply_unknown(self, client):
        cookie = self._cookie(client)
        resp, _ = self._post(client, '/api/presets/apply', {'name': 'x', 'kind': 'user'}, cookie)
        assert resp.status == 404

    def test_save_import_delete(self, client):
        cookie = self._cookie(client)
        layout = _split(_pane('a', 'Left'), _pane('b'))
        resp, body = self._post(
            client, '/api/presets/save', {'name': 'Mine', 'layout': layout}, cookie
        )
        assert resp.status == 200 and json.loads(body)['user'][0]['name'] == 'Mine'
        resp, body = self._post(
            client,
            '/api/presets/import',
            {'presets': [{'name': 'Other', 'layout': _pane('a')}]},
            cookie,
        )
        assert json.loads(body)['imported'] == 1
        resp, body = self._post(client, '/api/presets/delete', {'name': 'Mine'}, cookie)
        assert [p['name'] for p in json.loads(body)['user']] == ['Other']

    def test_bad_import(self, client):
        cookie = self._cookie(client)
        resp, _ = self._post(client, '/api/presets/import', {'presets': [{'name': 3}]}, cookie)
        assert resp.status == 400

    def test_scrollback_export_keeps_a_copy(self, client):
        cookie = self._cookie(client)
        resp, body = self._post(client, '/api/scrollback', {'id': 'b', 'title': 'Logs'}, cookie)
        data = json.loads(body)
        assert resp.status == 200 and data['text'] == 'scrollback of b\n'
        assert data['name'].endswith('-Logs.txt')
        assert (client.tmp / data['name']).read_text() == 'scrollback of b\n'
        assert self._post(client, '/api/scrollback', {'id': 'gone'}, cookie)[0].status == 404

    def test_page_has_presets_and_export(self):
        html = (Path(__file__).resolve().parent.parent / 'scripts' / 'terminal.html').read_text()
        assert 'id="presets"' in html and 'data-act="export"' in html
        assert 'Replace the open terminals with ${name}?' in html
