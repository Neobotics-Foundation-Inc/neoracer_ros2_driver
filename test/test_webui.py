"""Shared server code and assets: scripts/webui.py and scripts/web/."""

from pathlib import Path
import re
from xml.etree import ElementTree

from conftest import load_script
import pytest

SCRIPTS = Path(__file__).resolve().parent.parent / 'scripts'
# The seven lab dashboards' pages, by folder.
LAB_PAGES = (
    ('camlabel', 'camlabel.html'),
    ('eps', 'eps.html'),
    ('linefollow', 'linefollow.html'),
    ('pursuit', 'pursuit.html'),
    ('smartfollow', 'smartfollow.html'),
    ('wallfollow', 'wallfollow.html'),
    ('webteleop', 'teleop.html'),
)


@pytest.fixture(scope='module')
def webui():
    return load_script('webui')


def test_serves_the_stylesheet(webui):
    body, kind = webui.static_file('/ui/neoracer.css')
    assert kind.startswith('text/css') and b'--nr-red' in body


def test_serves_fonts_logos_scripts_and_icons(webui):
    assert webui.static_file('/ui/fonts/space-grotesk-var.woff2')[1] == 'font/woff2'
    assert webui.static_file('/ui/brand/neoracer-logo.svg')[1] == 'image/svg+xml'
    assert webui.static_file('/ui/brand/garage.webp')[1] == 'image/webp'
    assert webui.static_file('/ui/theme.js?v=1')[1].startswith('text/javascript')
    assert webui.static_file('/ui/icons.svg?v=2')[1] == 'image/svg+xml'


@pytest.mark.parametrize(
    'path',
    [
        '/index.html',
        '/ui/',
        '/ui/missing.css',
        '/ui/../webui.py',
        '/ui/%2e%2e/webui.py',
        '/ui/fonts/../../dashboard.py',
        '/ui/../health.html',
    ],
)
def test_refuses_anything_else(webui, path):
    assert webui.static_file(path) is None


def test_refuses_unknown_types(webui, tmp_path):
    (tmp_path / 'notes.md').write_text('x')
    assert webui.static_file('/ui/notes.md', root=tmp_path) is None


def test_every_font_face_file_ships_with_its_licence(webui):
    css = (webui.WEB_DIR / 'neoracer.css').read_text()
    faces = re.findall(r'url\("(fonts/[^"]+)"\)', css)
    assert faces == ['fonts/space-grotesk-var.woff2', 'fonts/jetbrains-mono-var.woff2']
    for name in faces:
        assert (webui.WEB_DIR / name).is_file(), name
    for license_file in ('OFL-spacegrotesk.txt', 'OFL-jetbrainsmono.txt'):
        text = (webui.WEB_DIR / 'fonts' / license_file).read_text()
        assert 'SIL OPEN FONT LICENSE Version 1.1' in text, license_file


def test_stylesheet_uses_the_neobotics_values(webui):
    css = (webui.WEB_DIR / 'neoracer.css').read_text().upper()
    # red, the dash-dark and dash-light page, panel and edge, Success, Warning
    for value in (
        '#FF0033',
        '#09090B',
        '#131317',
        '#26262D',
        '#EDEDF0',
        '#D9D9DE',
        '#22C55E',
        '#FFC847',
    ):
        assert value in css, value


def test_no_upstream_brand_and_no_licensed_face_under_web(webui):
    # Upstream's colour tokens, its fonts and its name, and the design system's
    # licensed title face, never ship in this public repository.
    for path in webui.WEB_DIR.rglob('*'):
        if path.suffix in ('.css', '.js', '.svg', '.txt'):
            text = path.read_text().lower()
            for banned in ('--rcn-', 'barlow', 'kernel', 'racecar neo'):
                assert banned not in text, (path.name, banned)
    assert not list(webui.WEB_DIR.rglob('*barlow*'))
    assert not list(webui.WEB_DIR.rglob('*kernel*'))


def test_logos_are_files_with_no_script(webui):
    brand = webui.WEB_DIR / 'brand'
    for name in (
        'neoracer-logo.svg',
        'neoracer-logo-reversed.svg',
        'neoracer-logo-white.svg',
        'n-mark.svg',
        'n-mark-white.svg',
    ):
        text = (brand / name).read_text().lower()
        assert ElementTree.fromstring(text).tag.endswith('svg'), name
        assert '<script' not in text and 'href="http' not in text, name


def test_icons_parse_and_have_ids(webui):
    root = ElementTree.parse(webui.WEB_DIR / 'icons.svg').getroot()
    ids = {el.get('id') for el in root if el.tag.endswith('symbol')}
    assert {'map', 'gamepad', 'pulse', 'check', 'alert', 'gauge', 'bolt', 'battery'} <= ids
    # Upstream's 0.9.1 icons: power with the battery banner, wifi for the network pill.
    assert {'power', 'wifi'} <= ids
    # Upstream's 0.9.3 icons: the placeholder tiles, the Car Profile and the Mapper.
    assert {'folder', 'globe', 'navigate', 'code', 'car', 'book', 'menu'} <= ids
    assert {'rotate-left', 'rotate-right'} <= ids


SHARED = (
    'neoracer.css',
    'charts.js',
    'theme.js',
    'lost.js',
    'battery.js',
    'lidar.js',
    'ui.js',
    'api.js',
    'tune.js',
    'logs.js',
    'joystick.js',
    'driving.js',
    'mapview_core.js',
    'camera_panel.js',
)


def test_pages_link_shared_files_with_the_asset_version(webui):
    # A browser keeps /ui/ files for CACHE_CONTROL; the version query, filled
    # in when the page is sent, makes it fetch a changed neoracer.css or
    # charts.js at once.
    pages = [
        'health.html',
        'dashboard.html',
        'dashboard_launch.html',
        'mapview.html',
        'terminal.html',
        'terminal_login.html',
        'files.html',
        'profile.html',
        'profile_handbook.html',
        *(f'dashboards/{name}/{html}' for name, html in LAB_PAGES),
    ]
    assert len(pages) == 16
    for page in (SCRIPTS / n for n in pages):
        text = page.read_text()
        for name in SHARED:
            for link in re.findall(rf'"ui/{re.escape(name)}[^"]*"', text):
                assert link == f'"ui/{name}?v={{{{asset}}}}"', (page.name, link)
        # Relative, so the page works under its name path and on its port.
        assert '"/ui/' not in text and "'/api/" not in text, page.name


@pytest.mark.parametrize(
    'name, global_name',
    [
        ('ui.js', 'NrUi'),
        ('api.js', 'NrApi'),
        ('tune.js', 'NrTune'),
        ('logs.js', 'NrLogs'),
        ('joystick.js', 'NrJoystick'),
        ('route.js', 'NrRoute'),
        ('driving.js', 'NrDriving'),
        ('mapview_core.js', 'NrMapView'),
        ('camera_panel.js', 'NrCamera'),
        ('profile_nav.js', 'NrProfileNav'),
    ],
)
def test_kit_scripts_carry_the_tree_names(webui, name, global_name):
    # Upstream's RcnUi, RcnApi, RcnTune and RcnLogs, under the names the
    # tree's charts.js and lidar.js set (NrCharts, NrLidar).
    body, kind = webui.static_file(f'/ui/{name}')
    text = body.decode()
    assert kind.startswith('text/javascript')
    assert f'window.{global_name} = ' in text and 'Rcn' not in text and 'rcn-' not in text
    # The kit's markup and tokens are the NeoRacer's.
    assert 'Barlow' not in text and '--rcn-' not in text


def test_charts_count_seconds_from_a_saved_log_start(webui):
    body, _ = webui.static_file('/ui/charts.js')
    assert b'elapsedTicks' in body and b'recentTicks, elapsedTicks, COLOR' in body


def test_app_pages_show_the_low_battery_banner(webui):
    # Every page the car serves loads /ui/battery.js, which asks 8080 for the
    # guard's estimate; the 8080 page feeds it from its own status poll
    # instead (<body data-home>), so the script runs before the page's own.
    pages = [
        'dashboard_launch.html',
        'mapview.html',
        'health.html',
        'terminal.html',
        'files.html',
        'profile.html',
        'profile_handbook.html',
        *(f'dashboards/{name}/{html}' for name, html in LAB_PAGES),
    ]
    assert len(pages) == 14
    tag = '<script src="ui/battery.js?v={{asset}}" defer></script>'
    for page in pages:
        assert tag in (SCRIPTS / page).read_text(), page
    home = (SCRIPTS / 'dashboard.html').read_text()
    assert (
        '<script src="ui/battery.js?v={{asset}}"></script>' in home and '<body data-home>' in home
    )
    body, kind = webui.static_file('/ui/battery.js')
    assert kind.startswith('text/javascript')
    assert b"NrRoute.app('home', 'api/battery')" in body and b'nr-banner' in body
    assert b'window.NrBattery = api;' in body and b"hasAttribute('data-home')" in body
    for level, word in ((b"'warn'", b'Low battery'), (b"'floor'", b'Charge now')):
        assert level in body and word in body
    # Nothing counts down and nothing powers off on the NeoRacer.
    for gone in (b'countdown', b'shutdown', b'Turning the car off'):
        assert gone not in body


def test_driving_pages_show_who_drives(webui):
    # The pages that drive the car load /ui/driving.js, which asks 8080 who
    # holds the drive lease and says "X is driving." while another source
    # does; the 8080 page shows the holder in its header pill instead.
    driving = {
        'dashboard.html': '',
        'dashboards/webteleop/teleop.html': 'Web Teleop',
        'dashboards/linefollow/linefollow.html': 'Line Follow',
        'dashboards/wallfollow/wallfollow.html': 'Wall Follow',
        'dashboards/pursuit/pursuit.html': 'Pure Pursuit',
        'dashboards/smartfollow/smartfollow.html': 'Smart Follow',
        'dashboards/eps/eps.html': 'Policy Search',
        'mapview.html': 'Mapper',
        'planner.html': 'Planner',
    }
    pages = sorted(str(p.relative_to(SCRIPTS)) for p in SCRIPTS.rglob('*.html'))
    assert set(driving) <= set(pages)
    for page in pages:
        text = (SCRIPTS / page).read_text()
        assert ('ui/driving.js?v=' in text) == (page in driving), page
        if driving.get(page):
            assert f'data-app="{driving[page]}"' in text, page
    body, _ = webui.static_file('/ui/driving.js')
    text = body.decode()
    assert "NrRoute.app('home', 'api/driver')" in text and 'nr-banner' in text
    assert 'is driving.' in text and 'Driving: ' in text and 'data-home' not in text


def test_the_health_page_shows_the_logo_for_each_theme():
    text = (SCRIPTS / 'health.html').read_text()
    assert 'class="for-dark" src="ui/brand/neoracer-logo-reversed.svg"' in text
    assert 'class="for-light" src="ui/brand/neoracer-logo.svg"' in text
    assert 'data-theme-pick="dark"' in text and 'data-theme-pick="light"' in text


def test_the_dashboard_serves_ui_health_and_host():
    text = (SCRIPTS / 'dashboard.py').read_text()
    assert 'self.serve_asset()' in text
    # Routes compare the path without its query, so /health?theme=light works.
    assert 'route = urlparse(self.path).path' in text
    assert "route == '/health'" in text and "route == '/api/host'" in text
    assert "data['battery'] = _battery_host()" in text


def test_the_health_page_is_titled_and_shows_the_battery():
    text = (SCRIPTS / 'health.html').read_text()
    assert '<title>System Health · NeoRacer</title>' in text
    assert '<h1 class="nr-title">System Health</h1>' in text
    assert 'id="s-batt"' in text and 'batteryBox(batt)' in text
    # The page shows the car, not a sample of every shared piece.
    assert 'Pieces' not in text and 'nr-toast' not in text


class TestFill:
    def test_page_gets_the_version_and_home_port(self, webui, tmp_path):
        page = tmp_path / 'p.html'
        page.write_text('<link href="/ui/neoracer.css?v={{asset}}"> :{{home}}/ {{driver}}')
        text = webui.read_page(page)
        assert f'?v={webui.ASSET_VERSION}"' in text and ':8080/' in text
        assert f' {webui.driver_version()}' in text and '{{' not in text

    def test_unreadable_page_is_an_error_page(self, webui, tmp_path):
        assert 'unreadable' in webui.read_page(tmp_path / 'absent.html')

    def test_every_page_gets_the_footer_and_home_shortcut(self, webui, tmp_path):
        page = tmp_path / 'p.html'
        page.write_text('<body><main></main></body>')
        text = webui.read_page(page)
        for name in ('footer.js', 'home.js'):
            assert text.index(f'ui/{name}?v={webui.ASSET_VERSION}') < text.index('</body>')
        bare = tmp_path / 'bare.html'
        bare.write_text('<main></main>')
        assert webui.read_page(bare).endswith(
            webui.PAGE_TAGS.replace('{{asset}}', webui.ASSET_VERSION)
        )

    def test_driver_version_is_the_package_version(self, webui):
        xml = webui.PACKAGE_XML.read_text()
        assert webui.driver_version() == re.search(r'<version>([^<]+)<', xml).group(1)

    def test_home_shortcut_closes_the_tab_or_loads_the_home_page(self, webui):
        body, _ = webui.static_file('/ui/home.js')
        text = body.decode()
        assert '{{' not in text and "NrRoute.app('home')" in text
        assert "hasAttribute('data-home')" in text
        dashboard = (webui.WEB_DIR.parent / 'dashboard.html').read_text()
        assert '<body data-home>' in dashboard
        assert 'window.close()' in text and 'location.href = home' in text
        # The NeoRacer's logo is already a link, so the script points it home
        # instead of wrapping upstream's mark in a new one.
        assert "querySelector('.nr-header .nr-logo')" in text and 'link.href = home' in text
        assert 'createElement' not in text and 'replaceWith' not in text

    def test_moved_pages_leave_the_shortcut_to_home_js(self):
        # The pages on the kit carry no script line of their own for the
        # logo; home.js points every page's logo home. The three NeoRacer
        # dashboards moved onto the kit as well.
        for page in (
            'dashboards/webteleop/teleop.html',
            'dashboards/wallfollow/wallfollow.html',
            'dashboards/linefollow/linefollow.html',
            'dashboards/camlabel/camlabel.html',
            'dashboards/pursuit/pursuit.html',
            'dashboards/smartfollow/smartfollow.html',
            'dashboards/eps/eps.html',
            'mapview.html',
        ):
            text = (SCRIPTS / page).read_text()
            assert '<a class="nr-logo" href="/"' in text, page
            assert (
                "$('home')" not in text and 'id="home"' not in text and ':8080/' not in text
            ), page

    def test_footer_script_gets_the_versions_and_home_port(self, webui):
        body, _ = webui.static_file('/ui/footer.js')
        text = body.decode()
        assert '{{' not in text and "NrRoute.app('home', 'api/about')" in text
        assert f'Driver {webui.driver_version()}' in text
        assert 'NeoRacer OS' in text and 'Copyright' not in text
        assert 'racecar OS' not in text and 'Teensy' not in text

    def test_footer_names_the_car_first(self, webui):
        # The car span leads, then the NeoRacer words; 8080's /api/about fills it.
        text = (webui.WEB_DIR / 'footer.js').read_text()
        car, words, driver = (
            text.index(s) for s in ('class="nr-car"', 'NeoRacer OS', 'Driver {{driver}}')
        )
        assert car < words < driver
        assert 'if (about.car) car.textContent = about.car;' in text

    def test_footer_draws_the_firmware_only_once_the_board_answered(self, webui):
        # No "unknown": the span is added when /api/about carries a value,
        # reads the version out of the build name, and swaps to the whole
        # answer on a click (the title shows it on hover).
        text = (webui.WEB_DIR / 'footer.js').read_text()
        assert 'unknown' not in text.split('*/', 1)[1] and 'if (about.firmware) show(' in text
        assert "insertAdjacentHTML('beforeend', '<span>Firmware <b></b></span>')" in text
        assert '/ProjectVer=([^,\\s]+)/' in text and '/_V(\\d+(?:\\.\\d+)*)/' in text
        assert 'firmware.title = full' in text and "addEventListener('click'" in text
        assert 'NEORACER_V1.2-20260714-gab06ac4' in text and 'reads "V1.2"' in text

    @pytest.mark.parametrize('name', ['battery.js', 'lost.js', 'driving.js'])
    def test_shared_scripts_reach_the_home_page(self, webui, name):
        raw = (webui.WEB_DIR / name).read_text()
        assert "NrRoute.app('home'" in raw and ':8080/' not in raw
        body, _ = webui.static_file(f'/ui/{name}')
        assert b'{{' not in body


class TestOwnHost:
    @pytest.fixture(autouse=True)
    def names(self, webui, monkeypatch):
        names = frozenset({'localhost', 'car', 'car.local'})
        monkeypatch.setattr(webui, 'car_names', lambda: names)

    @pytest.mark.parametrize(
        'host, ok',
        [
            ('10.42.0.1:8080', True),
            ('192.168.10.100', True),
            ('[fe80::1]:8090', True),
            ('localhost:8084', True),
            ('car.local:8090', True),
            ('CAR.LOCAL.:8090', True),
            ('car', True),
            (None, True),
            ('evil.example:8080', False),
            ('car.local.evil.example', False),
            ('10.42.0.1.nip.io:8080', False),
        ],
    )
    def test_own_host(self, webui, host, ok):
        assert webui.own_host(host) is ok

    def test_a_foreign_host_is_refused_before_any_route(self, webui):
        import http.client
        from http.server import ThreadingHTTPServer
        import threading

        hits = []

        class Handler(webui.AppHandler):
            def do_GET(self):
                hits.append(self.path)
                self.send(200, b'ok', 'text/plain')

            do_POST = do_GET

            def log_message(self, *args):
                pass

        srv = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            port = srv.server_address[1]
            evil, car = 'evil.example:8080', 'car.local:8080'
            cases = [('GET', evil, 421), ('POST', evil, 421), ('GET', car, 200),
                     ('GET', f'127.0.0.1:{port}', 200)]  # fmt: skip
            for method, host, code in cases:
                conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
                conn.request(method, '/x', body=b'{}', headers={'Host': host})
                res = conn.getresponse()
                assert res.status == code, (method, host)
                res.read()
                conn.close()
        finally:
            srv.shutdown()
            srv.server_close()
        assert len(hits) == 2

    def test_names_from_the_car_profile(self, webui, monkeypatch):
        from neoracer_ros2_driver import car_profile

        monkeypatch.undo()
        webui.car_names.cache_clear()
        monkeypatch.setattr(webui.socket, 'gethostname', lambda: 'NeoRacer-7')
        extra = {'web_hosts': ['lab-car-7.school.edu.', 3]}
        monkeypatch.setattr(car_profile, 'car_info', lambda: extra)
        try:
            names = webui.car_names()
        finally:
            webui.car_names.cache_clear()
        want = {'localhost', 'neoracer-7', 'neoracer-7.local', 'lab-car-7.school.edu'}
        assert names == want

    @pytest.mark.parametrize('kind', ['unparsed', 'string'])
    def test_a_broken_car_yaml_leaves_the_default_names(self, webui, monkeypatch, kind):
        # A typo in car.yaml must not take every page down by name.
        from neoracer_ros2_driver import car_profile
        import yaml

        def unparsed():
            raise yaml.YAMLError('expected a closing bracket')

        monkeypatch.undo()
        webui.car_names.cache_clear()
        monkeypatch.setattr(webui.socket, 'gethostname', lambda: 'neoracer-7')
        info = unparsed if kind == 'unparsed' else (lambda: {'web_hosts': 'lab.example'})
        monkeypatch.setattr(car_profile, 'car_info', info)
        try:
            names = webui.car_names()
            ok = webui.own_host('neoracer-7.local:8080')
        finally:
            webui.car_names.cache_clear()
        assert names == {'localhost', 'neoracer-7', 'neoracer-7.local'} and ok


class TestOrigins:
    @pytest.mark.parametrize(
        'origin, host, allow_missing, ok',
        [
            ('http://10.42.0.1:8091', '10.42.0.1:8091', False, True),
            ('http://evil.example', '10.42.0.1:8091', False, False),
            ('http://10.42.0.1:8080', '10.42.0.1:8091', False, False),
            (None, '10.42.0.1:8091', False, False),
            (None, '10.42.0.1:8091', True, True),
            ('http://10.42.0.1:8091', None, True, False),
        ],
    )
    def test_same_origin(self, webui, origin, host, allow_missing, ok):
        assert webui.same_origin(origin, host, allow_missing) is ok

    @pytest.mark.parametrize(
        'origin, ok',
        [
            ('http://car.local:8081', True),
            ('http://car.local:8089', False),
            ('https://car.local:8081', False),
            ('http://other:8081', False),
            (None, False),
        ],
    )
    def test_sibling_origin(self, webui, origin, ok):
        assert (webui.sibling_origin(origin, 'car.local:8080', [8081, 8082]) is not None) is ok


class TestSpinUntilStopped:
    def test_error_does_not_end_the_spinner(self, webui):
        calls = []

        def spin_once():
            calls.append(1)
            if len(calls) == 2:
                raise RuntimeError('cannot use Destroyable because destruction was requested')

        errors = webui.spin_until_stopped(spin_once, lambda: len(calls) < 5)
        assert errors == 1 and len(calls) == 5

    def test_stops_when_ros_shuts_down(self, webui):
        assert webui.spin_until_stopped(lambda: None, lambda: False) == 0

    def test_error_from_the_shutdown_is_not_counted(self, webui):
        state = {'ok': True}

        def spin_once():
            state['ok'] = False
            raise RuntimeError('context is not valid')

        assert webui.spin_until_stopped(spin_once, lambda: state['ok']) == 0

    def test_keyboard_interrupt_ends_it(self, webui):
        def spin_once():
            raise KeyboardInterrupt

        assert webui.spin_until_stopped(spin_once, lambda: True) == 0


@pytest.fixture
def served(webui):
    """Run an AppHandler on a free port; yield its port."""
    import threading
    import time

    release = threading.Event()

    class Handler(webui.AppHandler):
        def do_GET(self):
            if self.serve_asset():
                return
            if self.path == '/slow':
                release.wait(5)
            self.send(200, b'ok', 'text/plain')

        def do_POST(self):
            try:
                self.send_json({'got': self.read_json()})
            except ValueError:
                self.send(400, b'bad', 'text/plain')

    from http.server import ThreadingHTTPServer

    srv = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    time.sleep(0.05)
    yield srv.server_address[1], release
    release.set()
    srv.shutdown()
    srv.server_close()


class TestAppHandler:
    def test_ignored_body_leaves_the_connection_clean(self, served):
        # Keep-alive: a body the handler never reads must not become the
        # start of the next request on the same connection.
        import http.client

        port, _ = served
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request(
            'GET', '/', body=b'{"stray": 1}', headers={'Content-Type': 'application/json'}
        )
        first = conn.getresponse()
        assert first.status == 200 and first.read() == b'ok'
        conn.request('GET', '/')
        second = conn.getresponse()
        assert second.status == 200 and second.read() == b'ok'
        conn.close()

    def test_read_json(self, served):
        import http.client
        import json

        port, _ = served
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('POST', '/', body=b'{"a": 1}')
        assert json.loads(conn.getresponse().read()) == {'got': {'a': 1}}
        conn.request('POST', '/', body=b'')
        assert json.loads(conn.getresponse().read()) == {'got': {}}
        conn.request('POST', '/', body=b'[1, 2]')
        res = conn.getresponse()
        assert res.status == 400
        res.read()
        conn.close()

    def test_refuses_a_large_body(self, served, webui):
        import http.client

        port, _ = served
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('POST', '/', body=b'x' * (webui.MAX_BODY + 1))
        assert conn.getresponse().status == 413
        conn.close()

    def test_assets_are_cached_for_a_while(self, served, webui):
        import http.client

        port, _ = served
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('GET', '/ui/neoracer.css')
        res = conn.getresponse()
        assert res.status == 200 and res.getheader('Cache-Control') == webui.CACHE_CONTROL
        res.read()
        conn.close()


class TestServe:
    def test_answers_while_another_request_waits(self, webui):
        # A client that holds its request open must not hold up the others.
        import http.client
        import signal
        import threading
        import time

        release = threading.Event()
        bound = {}

        class Handler(webui.AppHandler):
            def do_GET(self):
                if self.path == '/slow':
                    release.wait(5)
                self.send(200, b'ok', 'text/plain')

        stops, cleanups = [], []
        runner = threading.Thread(
            target=webui.serve,
            args=(0, Handler),
            kwargs={
                'bind': '127.0.0.1',
                'on_stop': lambda: stops.append(1),
                'cleanup': lambda: cleanups.append(1),
                'ready': lambda srv: bound.update(port=srv.server_address[1]),
            },
        )
        old = signal.getsignal(signal.SIGTERM), signal.getsignal(signal.SIGINT)
        # signal.signal only works on the main thread; serve() runs here on
        # another, so give it a stand-in that records the handler.
        installed = {}
        real_signal = signal.signal
        signal.signal = lambda sig, fn: installed.__setitem__(sig, fn)
        try:
            runner.start()
            for _ in range(100):
                if 'port' in bound and signal.SIGTERM in installed:
                    break
                time.sleep(0.02)
            slow = http.client.HTTPConnection('127.0.0.1', bound['port'], timeout=5)
            slow.request('GET', '/slow')
            fast = http.client.HTTPConnection('127.0.0.1', bound['port'], timeout=2)
            fast.request('GET', '/')
            assert fast.getresponse().read() == b'ok'
            release.set()
            assert slow.getresponse().read() == b'ok'
            installed[signal.SIGTERM](signal.SIGTERM, None)
            runner.join(timeout=5)
            assert not runner.is_alive()
            assert stops == [1] and cleanups == [1]
        finally:
            signal.signal = real_signal
            real_signal(signal.SIGTERM, old[0])
            real_signal(signal.SIGINT, old[1])


class TestDroppedConnections:
    """A connection the client dropped leaves one log line; another error keeps its traceback."""

    @staticmethod
    def _serve(webui, exc):
        """Serve one request with a handler that raises `exc`, and wait for its thread."""
        import http.client
        import threading

        class Handler(webui.AppHandler):
            def do_GET(self):  # noqa: N802
                raise exc

        srv = webui.Server(('127.0.0.1', 0), Handler)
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
    def test_a_dropped_connection_is_one_log_line(self, webui, caplog, capsys, monkeypatch, exc):
        import logging

        # On the car, ROS's launch logging replaces Python's logger class and
        # new loggers do not propagate, so pytest's capture misses the line
        # without this.
        monkeypatch.setattr(webui.log, 'propagate', True)
        with caplog.at_level(logging.INFO, logger='webui'):
            self._serve(webui, exc)
        assert [r.getMessage() for r in caplog.records] == ['Connection dropped by 127.0.0.1']
        assert capsys.readouterr().err == ''

    def test_another_error_keeps_its_traceback(self, webui, caplog, capsys, monkeypatch):
        import logging

        monkeypatch.setattr(webui.log, 'propagate', True)
        with caplog.at_level(logging.INFO, logger='webui'):
            self._serve(webui, RuntimeError('boom'))
        assert caplog.records == []
        err = capsys.readouterr().err
        assert 'Traceback' in err and 'RuntimeError: boom' in err

    def test_serve_runs_this_server(self, webui):
        import threading

        bound = {}
        runner = threading.Thread(
            target=webui.serve,
            args=(0, webui.AppHandler),
            kwargs={'bind': '127.0.0.1', 'ready': lambda srv: bound.update(server=srv)},
        )
        real_signal = webui.signal.signal
        webui.signal.signal = lambda sig, fn: None
        try:
            runner.start()
            for _ in range(100):
                if 'server' in bound:
                    break
                threading.Event().wait(0.02)
            assert isinstance(bound['server'], webui.Server) and bound['server'].daemon_threads
        finally:
            webui.signal.signal = real_signal
            if 'server' in bound:
                threading.Thread(target=bound['server'].shutdown, daemon=True).start()
            runner.join(timeout=5)


class TestIdleGate:
    def test_opens_once_and_closes_when_idle(self, webui):
        t, calls = [0.0], []
        gate = webui.IdleGate(
            10.0, lambda: calls.append('open'), lambda: calls.append('close'), lambda: t[0]
        )
        assert gate.touch() is True and gate.touch() is False
        t[0] = 9.0
        assert gate.check() and calls == ['open']
        gate.touch()
        t[0] = 18.0
        assert gate.check()
        t[0] = 19.5
        assert not gate.check() and calls == ['open', 'close']
        assert gate.touch() is True and calls[-1] == 'open'

    def test_without_callbacks_it_only_tracks_viewing(self, webui):
        t = [100.0]
        gate = webui.IdleGate(15.0, clock=lambda: t[0])
        assert not gate.check()
        gate.touch()
        t[0] += 16.0
        assert not gate.check()


# The lab dashboards upstream moved onto the kit, by folder and page.
LABS = {
    'teleop': 'webteleop/teleop',
    'linefollow': 'linefollow/linefollow',
    'wallfollow': 'wallfollow/wallfollow',
    'smartfollow': 'smartfollow/smartfollow',
}


def _lab_page(name):
    return (SCRIPTS / 'dashboards' / f'{LABS[name]}.html').read_text()


class TestPageKit:
    @pytest.mark.parametrize('name', list(LABS))
    def test_labs_use_the_shared_kit(self, name):
        text = _lab_page(name)
        for script in ('ui.js', 'api.js', 'tune.js', 'logs.js'):
            assert f'ui/{script}?v=' in text, script
        for gone in (
            'function post(',
            'const $ = (id)',
            'let busy = false',
            'function loadLog(',
            'function toast(',
            'getComputedStyle(',
            'label.slider',
            "'#FF0033'",
            'Space Grotesk',
        ):
            assert gone not in text, gone
        assert 'NrApi.poll(' in text and 'NrLogs.mount(' in text and 'NrTune.sliders(' in text

    def test_wallfollow_tunes_with_sliders(self):
        text = _lab_page('wallfollow')
        assert 'type="number"' not in text and 'Apply' not in text

    @pytest.mark.parametrize('name', list(LABS))
    def test_every_slider_is_a_setting_the_app_takes(self, name):
        from conftest import load_dashboard

        folder = LABS[name].split('/')[0]
        module = load_dashboard(folder, f'{name}.py')
        keys = set(re.findall(r"\{ key: '(\w+)'", _lab_page(name)))
        keys |= set(re.findall(r"(?:lo|hi): '(\w+)'", _lab_page(name)))
        assert keys and keys <= set(module.TUNE_KEYS), keys - set(module.TUNE_KEYS)

    def test_camera_label_and_the_other_pages_share_the_helpers(self):
        # Camera label has no tuning and no logs; it takes ui.js and api.js,
        # as do the 8080 page, the launch page, the map viewer and the terminal.
        for page in (
            'dashboards/camlabel/camlabel.html',
            'dashboard.html',
            'dashboard_launch.html',
            'mapview.html',
            'terminal.html',
        ):
            text = (SCRIPTS / page).read_text()
            assert 'ui/ui.js?v={{asset}}' in text and 'ui/api.js?v={{asset}}' in text, page
            for gone in ('const $ = (id)', "'Lost contact with the car.'", 'localStorage'):
                assert gone not in text, (page, gone)
        # lidar.js reads the theme's colors through the kit, so its pages load ui.js first.
        lidar = (SCRIPTS / 'web' / 'lidar.js').read_text()
        assert 'NrUi.token' in lidar and 'getComputedStyle' not in lidar
        for name in ('teleop', 'wallfollow'):
            text = _lab_page(name)
            assert text.index('ui/ui.js') < text.index('ui/lidar.js'), name


def test_every_app_refuses_cross_site_posts():
    """Every app with a POST handler calls refuse_cross_site: 8080, the map viewer, the labs."""
    import yaml

    registry = yaml.safe_load((SCRIPTS.parent / 'config' / 'apps.yaml').read_text())
    labs = [
        SCRIPTS / 'dashboards' / a['dir'] / a['script'] for a in registry['apps'] if 'dir' in a
    ]
    assert labs
    for path in [SCRIPTS / 'dashboard.py', SCRIPTS / 'mapview.py', *labs]:
        text = path.read_text()
        if 'def do_POST' in text:
            assert 'self.refuse_cross_site()' in text, path.name


def test_icon_links_carry_the_asset_version():
    """A new icon shows right after an update: no page or script links icons.svg unversioned."""
    files = [
        *SCRIPTS.glob('*.html'),
        *SCRIPTS.glob('dashboards/*/*.html'),
        *SCRIPTS.glob('web/*.js'),
    ]
    assert len(files) > 10
    for path in files:
        if path.parent.name in ('eps', 'pursuit', 'smartfollow'):
            continue
        assert 'ui/icons.svg#' not in path.read_text(), path.name


TOP_PAGES = sorted(SCRIPTS.glob('*.html'))


@pytest.mark.parametrize('page', TOP_PAGES, ids=lambda p: p.name)
def test_import_map_addresses_resolve(page):
    # An import map ignores an address that is not ./, ../, / or a full URL.
    text = page.read_text()
    for block in re.findall(r'<script type="importmap">(.*?)</script>', text, re.S):
        for target in re.findall(r':\s*"([^"]+)"', block):
            assert target.startswith(('./', '../', '/', 'http')), (page.name, target)


def _handler(webui, peer='127.0.0.1', **headers):
    h = object.__new__(webui.AppHandler)
    h.client_address = (peer, 50000)
    h.headers = headers
    h.sent = []
    h.send = lambda code, body, kind, headers=None: h.sent.append((code, kind, headers or {}))
    return h


class TestNamePaths:
    def test_base_goes_right_after_head(self, webui):
        out = webui.with_base('<html><head lang="en"><title>x</title></head></html>', '/mapper/')
        head = '<html><head lang="en"><base href="/mapper/"><script src="ui/route.js?v='
        assert out.startswith(head)
        assert out.index('<base') < out.index('<title>')

    def test_base_without_head(self, webui):
        assert webui.with_base('<p>x</p>', '/').startswith('<base href="/">')

    @pytest.mark.parametrize(
        'value, expected',
        [
            (None, '/'),
            ('/mapper/', '/mapper/'),
            ('/mapper', '/'),
            ('/a/b/', '/'),
            ('/"><script>/', '/'),
            ('//evil.example/', '/'),
            ('/mapper/\n', '/'),
        ],
    )
    def test_prefix_is_validated(self, webui, value, expected):
        headers = {} if value is None else {'X-Forwarded-Prefix': value}
        assert _handler(webui, **headers).prefix() == expected

    @pytest.mark.parametrize(
        'peer, forwarded, expected',
        [
            ('127.0.0.1', '10.42.0.5', '10.42.0.5'),
            ('::1', '10.42.0.5', '10.42.0.5'),
            ('10.42.0.5', '127.0.0.1', '10.42.0.5'),
            ('127.0.0.1', 'not an address', '127.0.0.1'),
            ('127.0.0.1', '', '127.0.0.1'),
        ],
    )
    def test_client_ip_trusts_only_the_local_proxy(self, webui, peer, forwarded, expected):
        assert _handler(webui, peer, **{'X-Real-IP': forwarded}).client_ip() == expected

    def test_redirect_stays_under_the_prefix(self, webui):
        h = _handler(webui, **{'X-Forwarded-Prefix': '/terminal/'})
        h.redirect('/?e=locked', 303, {'Set-Cookie': 'a=b'})
        code, _, headers = h.sent[0]
        assert code == 303
        assert headers == {'Location': '/terminal/?e=locked', 'Set-Cookie': 'a=b'}
        h = _handler(webui)
        h.redirect('login')
        assert h.sent[0][2]['Location'] == '/login'

    def test_route_script_gets_the_routes(self, webui):
        body, kind = webui.static_file('/ui/route.js')
        assert kind.startswith(('text/javascript', 'application/javascript'))
        assert b'{{routes}}' not in body and b'"mapview": ["mapper"' in body
        assert b'window.NrRoute = ' in body and b'Rcn' not in body

    def test_page_carries_its_base_and_the_routes(self, webui, tmp_path):
        # The page handler puts the base and route.js first; the footer and
        # home scripts come last, as before, all relative.
        page = tmp_path / 'p.html'
        page.write_text('<html><head><title>x</title></head><body><main></main></body></html>')
        h = _handler(webui, **{'X-Forwarded-Prefix': '/files/'})
        sent = []
        h.send = lambda code, body, kind, headers=None: sent.append((code, body, kind))
        h.page(page)
        code, body, kind = sent[0]
        text = body.decode()
        assert code == 200 and kind.startswith('text/html')
        assert text.index('<base href="/files/">') < text.index('<title>')
        assert f'<script src="ui/route.js?v={webui.ASSET_VERSION}">' in text
        assert f'<script src="ui/footer.js?v={webui.ASSET_VERSION}" defer>' in text
        assert '"/ui/' not in text


@pytest.mark.parametrize('host', ['10.42.0.1', '192.168.10.100', 'neoracer.local'])
def test_port_80_pages_are_same_origin(webui, host):
    # nginx passes Host without a port; the browser's Origin on port 80 has none either.
    assert webui.same_origin(f'http://{host}', host)
    assert not webui.same_origin('http://other.local', host)


def test_refuse_cross_site(webui):
    import http.client
    from http.server import ThreadingHTTPServer
    import threading

    class Handler(webui.AppHandler):
        def do_POST(self):
            if self.refuse_cross_site():
                return
            self.send(200, b'ok', 'text/plain')

    srv = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    port = srv.server_address[1]

    def post(headers):
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('POST', '/x', body=b'{}', headers=headers)
        res = conn.getresponse()
        body = res.read()
        conn.close()
        return res.status, body

    try:
        assert post({'Origin': 'http://evil.example'}) == (403, b'Not allowed from this page.')
        assert post({'Origin': f'http://127.0.0.1:{port}'}) == (200, b'ok')
        assert post({}) == (200, b'ok')
    finally:
        srv.shutdown()
        srv.server_close()
