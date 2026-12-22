"""
scripts/student_library.py: pinned library in /opt, labs at their tag, backups, selection.

Ported from upstream's test_student_library.py at v0.9.3 with the NeoRacer's
repositories, tags and folder names. The labs repo's whole tree is the labs,
so the archive takes no path and the installed folder is the tree itself;
upstream unpacks its repo's labs/ folder. A car set up by 0.9.2 holds the
library as a real folder, which the first install moves to ~/backups.
"""

import argparse
import importlib.util
from pathlib import Path
import subprocess
import time

import pytest

ROOT = Path(__file__).resolve().parent.parent
SCRIPTS = ROOT / 'scripts'


@pytest.fixture
def sl():
    spec = importlib.util.spec_from_file_location(
        'student_library', SCRIPTS / 'student_library.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeRun:
    """Stands in for git and sudo: clones make the folders a real clone would."""

    def __init__(self, reachable=True, describe='v0.9.0-neobotics'):
        self.calls = []
        self.reachable = reachable
        self.describe = describe

    def __call__(self, argv, **kwargs):
        self.calls.append(list(argv))
        args = argv[1:] if argv[0] == 'sudo' else argv
        rc, out = 0, ''
        if args[:2] == ['git', 'ls-remote']:
            rc = 0 if self.reachable else 2
        elif args[:2] == ['git', 'clone']:
            dest = Path(args[-1])
            if '--bare' in args:
                dest.mkdir(parents=True)
                (dest / 'HEAD').write_text('ref: refs/heads/main\n')
            else:
                (dest / '.git').mkdir(parents=True)
                (dest / 'library').mkdir()
                (dest / 'library' / 'racecar_core.py').write_text('')
        elif args[:2] == ['git', '--git-dir']:
            verb = args[3]
            if verb == 'describe':
                out = self.describe + '\n'
            elif verb == 'rev-parse':
                out = 'abc1234\n'
            elif verb == 'archive':
                self.archive = Path(args[args.index('-o') + 1])
                self.archive.write_text('tar')
        elif args[0] == 'tar':
            # The labs repo's tree: the labs at the top, as neoracer-labs has them.
            (Path(args[-1]) / 'lab_a').mkdir(parents=True)
            (Path(args[-1]) / 'template.py').write_text('')
        elif args[:2] == ['git', '-C']:
            out = self.describe + '\n'
        elif args[0] == 'mkdir':
            Path(args[-1]).mkdir(parents=True, exist_ok=True)
        elif args[0] == 'mv':
            Path(args[-2]).rename(args[-1])
        return subprocess.CompletedProcess(argv, rc, out, '')


PIN = {
    'library_repo': 'https://github.com/Neobotics-Foundation-Inc/racecar-neo-library',
    'tag': 'v0.9.2-neobotics',
    'labs_repo': 'https://github.com/Neobotics-Foundation-Inc/neoracer-labs',
    'labs_tag': 'v0.9.2-neobotics',
}


def quiet(_line):
    pass


class TestPin:
    def test_shipped_pin(self, sl):
        pin = sl.load_pin()
        assert pin['tag'].endswith('-neobotics') and pin['labs_tag'].endswith('-neobotics')
        assert pin['library_repo'].endswith('Neobotics-Foundation-Inc/racecar-neo-library')
        assert pin['labs_repo'].endswith('Neobotics-Foundation-Inc/neoracer-labs')

    def test_installed_with_the_config(self):
        assert "glob('config/*.yaml')" in (ROOT / 'setup.py').read_text()


class TestBackupName:
    def test_format(self, sl):
        now = time.mktime((2026, 11, 8, 19, 30, 5, 0, 0, -1))
        assert sl.backup_name('labs', 'v0.9.0-neobotics', now) == (
            '20261108_193005_neoracer-os-labs-v0.9.0-neobotics'
        )

    def test_odd_tag_is_made_safe(self, sl):
        assert sl.backup_name('library', 'a/b c', 0).endswith('neoracer-os-library-a-b-c')

    def test_plain_copy_is_untracked(self, sl, tmp_path):
        assert sl.describe(tmp_path, FakeRun()) == 'untracked'


class TestInstall:
    def test_library_cloned_read_only_and_linked(self, sl, tmp_path):
        run, root, jws = FakeRun(), tmp_path / 'opt', tmp_path / 'jws'
        lib = sl.install_library(PIN, root, run, quiet)
        assert lib == root / 'library-v0.9.2-neobotics' / 'library'
        clone = [c for c in run.calls if 'clone' in c][0]
        assert clone[0] == 'sudo' and '--branch' in clone and 'v0.9.2-neobotics' in clone
        assert any('compileall' in c for c in run.calls)
        sl.link_library(lib, jws, tmp_path / 'backups', 0, run, quiet)
        assert (jws / 'library').is_symlink() and (jws / 'library').resolve() == lib

    def test_installed_tag_is_not_cloned_again(self, sl, tmp_path):
        run, root = FakeRun(), tmp_path / 'opt'
        sl.install_library(PIN, root, run, quiet)
        run.calls.clear()
        sl.install_library(PIN, root, run, quiet)
        assert run.calls == []

    def test_leftover_temp_is_refused_not_deleted(self, sl, tmp_path):
        root = tmp_path / 'opt'
        (root / '.library-v0.9.2-neobotics.new').mkdir(parents=True)
        with pytest.raises(RuntimeError, match='left from an earlier run'):
            sl.install_library(PIN, root, FakeRun(), quiet)

    def test_real_library_folder_moves_to_backups(self, sl, tmp_path):
        jws, backups = tmp_path / 'jws', tmp_path / 'backups'
        (jws / 'library').mkdir(parents=True)
        (jws / 'library' / 'mine.py').write_text('x')
        target = tmp_path / 'opt' / 'library'
        target.mkdir(parents=True)
        sl.link_library(target, jws, backups, 0, FakeRun(), quiet)
        moved = list(backups.iterdir())
        assert len(moved) == 1 and moved[0].name.endswith('neoracer-os-library-untracked')
        assert (moved[0] / 'mine.py').read_text() == 'x'

    def test_existing_labs_move_to_backups_then_the_tag_is_installed(self, sl, tmp_path):
        jws, backups = tmp_path / 'jws', tmp_path / 'backups'
        (jws / 'labs' / '.git').mkdir(parents=True)
        (jws / 'labs' / 'grand_prix.py').write_text('student work')
        run = FakeRun(describe='v0.9.0-neobotics-3-gabc123')
        sl.install_labs(PIN, jws, backups, 0, run, quiet, tmp_path / 'cache')
        moved = list(backups.iterdir())
        assert moved[0].name.endswith('neoracer-os-labs-v0.9.0-neobotics-3-gabc123')
        assert (moved[0] / 'grand_prix.py').read_text() == 'student work'
        assert (jws / 'labs' / 'lab_a').is_dir() and not (jws / 'labs' / 'labs').exists()
        assert sl.describe(jws / 'labs', run) == 'v0.9.0-neobotics-3-gabc123'
        assert not (jws / '.labs.new').exists() and not run.archive.exists()
        archive = [c for c in run.calls if 'archive' in c][0]
        assert archive[-1] == 'v0.9.2-neobotics'

    def test_the_whole_tree_is_the_labs(self, sl, tmp_path):
        # neoracer-labs has no labs/ folder: lab_a, template.py and the rest
        # sit at the top, so the archive takes no path and the tree is
        # installed as it is, with the version stamp beside the labs.
        jws, run = tmp_path / 'jws', FakeRun()
        sl.install_labs(PIN, jws, tmp_path / 'backups', 0, run, quiet, tmp_path / 'cache')
        archive = [c for c in run.calls if 'archive' in c][0]
        assert archive[-3:-1] == ['-o', str(run.archive)]
        assert (jws / 'labs' / 'template.py').is_file()
        stamp = (jws / 'labs' / sl.VERSION_FILE).read_text().splitlines()
        assert stamp == ['v0.9.0-neobotics', 'abc1234', f'{PIN["labs_repo"]} v0.9.2-neobotics']
        rev_parse = [c for c in run.calls if 'rev-parse' in c][0]
        assert rev_parse[-1] == 'v0.9.2-neobotics^{commit}'

    def test_second_install_fetches_the_cache(self, sl, tmp_path):
        jws, cache, run = tmp_path / 'jws', tmp_path / 'cache', FakeRun()
        sl.install_labs(PIN, jws, tmp_path / 'backups', 0, run, quiet, cache)
        run.calls.clear()
        sl.install_labs(PIN, jws, tmp_path / 'backups', 1, run, quiet, cache)
        assert not any('clone' in c for c in run.calls)
        fetch = [c for c in run.calls if 'fetch' in c]
        assert len(fetch) == 1 and '+refs/tags/*:refs/tags/*' in fetch[0]

    def test_failed_labs_clone_keeps_the_old_folder(self, sl, tmp_path):
        jws = tmp_path / 'jws'
        (jws / 'labs').mkdir(parents=True)

        def failing(argv, **kwargs):
            return subprocess.CompletedProcess(argv, 128, '', '')

        with pytest.raises(RuntimeError):
            sl.install_labs(PIN, jws, tmp_path / 'backups', 0, failing, quiet, tmp_path / 'c')
        assert (jws / 'labs').is_dir() and not (tmp_path / 'backups').exists()

    def test_selects_neoracer_os_only_when_nothing_is_selected(self, sl, tmp_path):
        pth = tmp_path / 'site' / 'racecar_student.pth'
        sl.select_if_unset(tmp_path / 'jws' / 'library', pth, quiet)
        assert pth.read_text().strip() == str(tmp_path / 'jws' / 'library')
        pth.write_text('/home/racecar/jupyter_ws/other/library\n')
        sl.select_if_unset(tmp_path / 'jws' / 'library', pth, quiet)
        assert 'other' in pth.read_text()


class TestCommand:
    def _args(self, **kw):
        return argparse.Namespace(
            **{'tag': None, 'no_labs': False, 'labs_if_missing': False, **kw}
        )

    def _home(self, sl, tmp_path, monkeypatch):
        monkeypatch.setattr(sl.Path, 'home', classmethod(lambda cls: tmp_path))
        monkeypatch.setattr(sl, 'OPT_ROOT', tmp_path / 'opt')
        monkeypatch.setattr(sl.site, 'getusersitepackages', lambda: str(tmp_path / 'site'))

    def test_offline_names_the_command_and_changes_nothing(self, sl, tmp_path, monkeypatch):
        self._home(sl, tmp_path, monkeypatch)
        run = FakeRun(reachable=False)
        assert sl.cmd_install(self._args(), run) == 3
        assert not (tmp_path / 'opt').exists() and not (tmp_path / 'jupyter_ws').exists()

    def test_first_setup_keeps_existing_labs(self, sl, tmp_path, monkeypatch):
        self._home(sl, tmp_path, monkeypatch)
        labs = tmp_path / 'jupyter_ws' / 'neoracer-os' / 'labs'
        labs.mkdir(parents=True)
        run = FakeRun()
        assert sl.cmd_install(self._args(labs_if_missing=True), run) == 0
        assert not (tmp_path / 'backups').exists()
        assert not any('neoracer-labs' in ' '.join(c) for c in run.calls)

    def test_install_then_status(self, sl, tmp_path, monkeypatch):
        self._home(sl, tmp_path, monkeypatch)
        assert sl.cmd_install(self._args(), FakeRun()) == 0
        jws = tmp_path / 'jupyter_ws' / 'neoracer-os'
        lines = sl.status_lines(sl.load_pin(), tmp_path / 'opt', jws, FakeRun())
        assert lines[0] == 'pinned    library v0.9.2-neobotics, labs v0.9.2-neobotics'
        assert 'installed v0.9.2-neobotics' in lines[1]
        assert lines[2].endswith('library-v0.9.2-neobotics/library')
        assert (tmp_path / 'site' / 'racecar_student.pth').is_file()

    def test_a_car_set_up_by_0_9_2_keeps_its_labs_and_its_selection(
        self, sl, tmp_path, monkeypatch
    ):
        # 0.9.2's setup copied the library into a real folder at
        # ~/jupyter_ws/neoracer-os/library, named it in the .pth and copied the
        # labs beside it. The first install moves that folder to ~/backups and
        # puts the link in its place; the .pth still names the same path, so
        # `import racecar_core` keeps working, and the labs are not touched.
        self._home(sl, tmp_path, monkeypatch)
        neo = tmp_path / 'jupyter_ws' / 'neoracer-os'
        (neo / 'library').mkdir(parents=True)
        (neo / 'library' / 'racecar_core.py').write_text('# the 0.9.2 copy\n')
        (neo / 'labs' / 'lab_a').mkdir(parents=True)
        (neo / 'labs' / 'lab_a' / 'lab_a.py').write_text('# student edit\n')
        pth = tmp_path / 'site' / 'racecar_student.pth'
        pth.parent.mkdir(parents=True)
        pth.write_text(f'{neo / "library"}\n')
        assert sl.cmd_install(self._args(labs_if_missing=True), FakeRun()) == 0
        moved = list((tmp_path / 'backups').iterdir())
        assert len(moved) == 1 and moved[0].name.endswith('_neoracer-os-library-untracked')
        assert (moved[0] / 'racecar_core.py').read_text() == '# the 0.9.2 copy\n'
        assert (neo / 'library').is_symlink()
        assert (neo / 'library' / 'racecar_core.py').read_text() == ''
        assert (neo / 'labs' / 'lab_a' / 'lab_a.py').read_text() == '# student edit\n'
        assert pth.read_text() == f'{neo / "library"}\n'


class TestDriverLookup:
    def test_pinned_library_found(self, tmp_path, monkeypatch):
        from neoracer_ros2_driver import paths

        monkeypatch.setattr(paths, 'config_dir', lambda: ROOT / 'config')

        folder = tmp_path / 'library-v0.9.2-neobotics' / 'library'
        folder.mkdir(parents=True)
        assert paths.student_library(tmp_path) is None
        (folder / 'racecar_core.py').write_text('')
        assert paths.student_library(tmp_path) == folder

    def test_root_is_the_install_folder(self):
        from neoracer_ros2_driver import paths

        assert paths.STUDENT_LIBRARY_ROOT == Path('/opt/neoracer-os')


def test_setup_runs_it_without_replacing_labs():
    text = (SCRIPTS / 'setup_jupyter.sh').read_text()
    assert 'student_library.py" install --labs-if-missing' in text
    assert 'racecar library install' in text


def test_racecar_library_install_dispatches():
    text = (SCRIPTS / 'racecar-tool.sh').read_text()
    assert 'python3 "$pkg_dir/scripts/student_library.py" install "$@"' in text
