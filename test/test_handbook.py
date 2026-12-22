"""scripts/handbook.py, the Markdown renderer the Files app and the handbook pages share."""

from pathlib import Path

from conftest import load_script
import pytest

ROOT = Path(__file__).resolve().parent.parent


@pytest.fixture
def hb():
    return load_script('handbook')


class TestRenderer:
    def test_heading_anchor_slug_and_fixed(self, hb):
        page = hb.render('# Car setup\n\n## NVMe data drive {#nvme}\n\n## Gamepad /joy rate\n')
        assert page.title == 'Car setup'
        assert page.anchors == ['car-setup', 'nvme', 'gamepad-joy-rate']
        assert '<h2 id="nvme">NVMe data drive</h2>' in page.html

    def test_duplicate_anchor_is_a_problem(self, hb):
        assert 'used twice' in hb.render('## A\n\n## A\n').problems[0]

    def test_lists_nested_and_continued(self, hb):
        text = '1. First\n   still first.\n2. Second\n   - inner\n3. Third\n'
        html = hb.render(text).html
        assert html.startswith('<ol><li>First still first.</li>')
        assert '<li>Second<ul><li>inner</li></ul></li>' in html
        assert html.endswith('<li>Third</li></ol>')

    def test_table_code_and_inline(self, hb):
        text = (
            '| A | B |\n| - | - |\n| `x` | **y** |\n\n'
            '```sh\na < b\n```\n\nSee [it](health.md#reports).\n'
        )
        page = hb.render(text)
        assert '<td><code>x</code></td><td><strong>y</strong></td>' in page.html
        assert '<pre><code>a &lt; b</code></pre>' in page.html
        assert '<a href="health#reports">it</a>' in page.html
        assert page.links == ['health.md#reports']

    def test_text_is_escaped(self, hb):
        assert '&lt;b&gt;' in hb.render('Use a<b> here.\n').html

    def test_raw_html_and_deep_heading_rejected(self, hb):
        problems = hb.render('<div>x</div>\n\n##### Deep\n\n> quote\n').problems
        assert len(problems) == 3

    def test_static_links_get_html(self, hb):
        assert hb.page_link('upgrade.md#upgrade-back', '.html') == 'upgrade.html#upgrade-back'
        assert hb.page_link('../troubleshooting.md#x') == '../troubleshooting.md#x'
        assert hb.page_link('https://github.com/x') == 'https://github.com/x'


class TestNeoRacerNames:
    def test_static_pages_take_the_neoracer_style(self, hb):
        # The static build copies neoracer.css and reads its --nr-* variables.
        assert hb.CSS == ROOT / 'scripts' / 'web' / 'neoracer.css' and hb.CSS.is_file()
        assert 'NeoRacer handbook' in hb.STATIC_PAGE and 'href="neoracer.css"' in hb.STATIC_PAGE
        for token in ('--nr-page', '--nr-ink', '--nr-edge', '--nr-surface'):
            assert token in hb.STATIC_PAGE, token
        source = Path(hb.__file__).read_text()
        for gone in ('--rcn-', 'rcn.css', 'RACECAR', 'racecar_neo_ros2_driver'):
            assert gone not in source, gone
        assert 'from neoracer_ros2_driver import data_root' in source

    def test_build_writes_the_stylesheet_with_no_pages_yet(self, hb, tmp_path):
        # docs/handbook/ arrives with the handbook pages; until then the build
        # writes only the stylesheet.
        written = hb.build(tmp_path, src=tmp_path / 'no-handbook')
        assert written == [] and (tmp_path / 'neoracer.css').is_file()
