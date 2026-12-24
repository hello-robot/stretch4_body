import json
import os
import sys
import zipfile
from datetime import datetime
from unittest import mock

import pytest

from stretch4_body.tools import stretch_status


@pytest.mark.parametrize('source,legacy', [
    ('legacy', True), ('empty', True), ('home', False), ('fleet', False),
    ('home', True), ('fleet', True), ('home', 'duplicate'), ('fleet', 'duplicate'),
    ('home', 'partial'), ('fleet', 'partial'), ('both', False),
    ('missing', True), ('failed', True),
])
def test_stretch_status_export_logger_round_trip(tmp_path, monkeypatch, capsys, source, legacy):
    home_dir = tmp_path / 'stretch_logger' / 'data'
    fleet_dir = tmp_path / 'log' / 'stretch_logger'
    home_dir.mkdir(parents=True)
    fleet_dir.mkdir(parents=True)
    logger_dir = fleet_dir if source == 'fleet' else home_dir
    if source not in ('legacy', 'empty'):
        (logger_dir / 'records-0.sr').touch()
    if source == 'both':
        (fleet_dir / 'records-0.sr').touch()
    start_time = datetime(2026, 12, 23, 10, 15).timestamp()
    files = {'status_20261223_101600.json': [
                 {'timestamp': start_time, 'lift': {'pos': 0.5}},
                 {'timestamp': start_time + 60, 'lift': {'pos': 0.501}}],
             'status_20261223_101800.json': [
                 {'timestamp': start_time + 150, 'lift': {'pos': 0.502}},
                 {'timestamp': start_time + 180, 'lift': {'pos': 0.503}}]}
    executable = tmp_path / 'stretch-logger'
    if source in ('home', 'both'):
        executable = tmp_path / 'stretch_logger' / 'bin' / 'stretch-logger'
        executable.parent.mkdir()
    executable.write_text(f'''#!{sys.executable}
import json
import sys
from pathlib import Path

assert sys.argv[1] == 'export'
args = dict(zip(sys.argv[2::2], sys.argv[3::2]))
assert args['--dir'] == {str(logger_dir)!r}
assert float(args['--from']) == {start_time}
assert float(args['--to']) == {start_time + 5400}
assert Path(args['--out']).parent == Path({str(tmp_path)!r})
for name, samples in {files!r}.items():
    (Path(args['--out']) / name).write_text(json.dumps(samples))
if {source == 'failed'}:
    print('export failed', file=sys.stderr)
    print('partial export')
    sys.exit(1)
''')
    executable.chmod(0o755)
    if source == 'missing':
        executable.unlink()
    if source in ('legacy', 'empty', 'missing', 'failed'):
        files.clear()
    if source == 'legacy':
        home_dir.rmdir()
        fleet_dir.rmdir()
    if legacy:
        log_dir = tmp_path / 'log' / 'stretch_status'
        log_dir.mkdir()
        name = 'status_20261223_101713.json'
        files[name] = [{'timestamp': start_time + 90, 'lift': {'pos': 0.504}}]
        (log_dir / name).write_text(json.dumps(files[name]))
        if legacy in ('duplicate', 'partial'):
            name = 'status_20261223_101613.json'
            samples = [{'timestamp': start_time + 30, 'lift': {'pos': 9.0}}]
            if legacy == 'partial':
                files[name] = [{'timestamp': start_time - 1, 'lift': {'pos': 0.499}},
                               {'timestamp': start_time + 61, 'lift': {'pos': 0.501}}]
                samples = [files[name][0], *samples, files[name][1]]
            (log_dir / name).write_text(json.dumps(samples))
        original = {f: f.read_text() for f in log_dir.glob('*.json')}
    expanduser = os.path.expanduser
    monkeypatch.setattr(stretch_status.os.path, 'expanduser',
                        lambda path: str(tmp_path / path[2:]) if path.startswith('~/') else expanduser(path))
    monkeypatch.setenv('HELLO_FLEET_PATH', str(tmp_path))
    monkeypatch.setenv('PATH', str(tmp_path))
    monkeypatch.setattr(stretch_status.time, 'time', lambda: start_time + 5400)
    monkeypatch.setattr(sys, 'argv', ['stretch_status', '--export', str(tmp_path)])
    stretch_status.main()
    zpath, = tmp_path.glob('stretch_status_*.zip')
    with zipfile.ZipFile(zpath) as zf:
        assert zf.namelist() == sorted(files)
        for name, samples in files.items():
            assert json.loads(zf.read(name)) == samples
    if legacy:
        assert {f: f.read_text() for f in log_dir.glob('*.json')} == original
    monkeypatch.setattr(sys, 'argv', [
        'stretch_status', '--import', str(zpath), '--fields', 'robot.lift.pos'])
    stretch_status.main()
    captured = capsys.readouterr()
    out = captured.out
    assert out.count('=== Status ===') == sum(len(samples) for samples in files.values())
    for samples in files.values():
        assert f"pos: {samples[0]['lift']['pos']:.4f}" in out
    assert 'Error reading' not in out
    assert out.count('Warning:') == (1 if source in ('missing', 'failed') else 0)
    assert 'partial export' not in out
    assert 'export failed' not in captured.err


@pytest.mark.parametrize('duration', [60, 7200])
def test_status_log_export_window(tmp_path, monkeypatch, duration):
    log_dir = tmp_path / 'log' / 'stretch_status'
    logger_dir = log_dir.parent / 'stretch_logger'
    logger_dir.mkdir(parents=True)
    (logger_dir / 'records-0.sr').touch()
    monkeypatch.setattr(stretch_status.os.path, 'expanduser', lambda path: str(tmp_path / path[2:]))
    monkeypatch.setattr(stretch_status.time, 'time', lambda: 10000)
    run = mock.Mock()
    monkeypatch.setattr(stretch_status.subprocess, 'run', run)
    assert stretch_status.get_status_log_files(str(log_dir), str(tmp_path), duration=duration) == []
    run.assert_called_once_with([
        'stretch-logger', 'export', '--dir', str(logger_dir),
        '--from', str(10000 - duration), '--to', '10000', '--out', str(tmp_path),
    ], check=True, capture_output=True)


@pytest.mark.parametrize('duration_hrs', [0.5, 2])
def test_status_log_plot_window(tmp_path, monkeypatch, duration_hrs):
    from stretch4_body.tools.factory import REx_status_log_plot

    log_dir = tmp_path / 'stretch_status'
    monkeypatch.setattr(REx_status_log_plot, 'get_status_log_dir', lambda: str(log_dir))
    monkeypatch.setattr(REx_status_log_plot.hu, 'print_stretch_re_use', lambda: None)
    get_files = mock.Mock(return_value=[])
    monkeypatch.setattr(REx_status_log_plot, 'get_status_log_files', get_files)
    monkeypatch.setattr(sys, 'argv', ['REx_status_log_plot', '--duration_hrs', str(duration_hrs)])
    REx_status_log_plot.main()
    get_files.assert_called_once_with(str(log_dir), mock.ANY, duration=duration_hrs * 3600)
    assert os.path.dirname(get_files.call_args.args[1]) == str(tmp_path)
