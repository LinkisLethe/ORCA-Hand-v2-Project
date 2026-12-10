"""Publishing checks must not be fooled by a developer's local files."""
import shutil
import subprocess
from pathlib import Path

import pytest

from scripts import check_checkout as checkout


@pytest.fixture
def repository(tmp_path, monkeypatch):
    if not shutil.which('git'):
        pytest.skip('Git is needed for the publication check')
    root = tmp_path / 'repo' / 'software' / 'orca_core'
    root.mkdir(parents=True)
    repo = root.parents[1]

    def git(*args):
        subprocess.run(['git', '-C', str(repo), *args], check=True,
                       capture_output=True, encoding='utf-8')

    git('init')
    (root / 'shared.json').write_text('{}', encoding='utf-8')
    (root / '.gitignore').write_text('*.local.json\nmissing.json\n.cache/\n', encoding='utf-8')
    git('add', '.')
    git('-c', 'user.name=Checkout Test', '-c', 'user.email=checkout@example.invalid',
        '-c', 'commit.gpgsign=false', 'commit', '-m', 'Test fixture')
    monkeypatch.setattr(checkout, 'REQUIRED', ('shared.json',))
    return root


def test_nested_checkout_ignores_machine_specific_overrides(repository):
    (repository / 'orca_environment.local.json').write_text('{}', encoding='utf-8')
    (repository / 'motion_speed.local.json').write_text('{}', encoding='utf-8')
    cache = repository / '.cache'
    cache.mkdir()
    (cache / 'runtime.json').write_text('{}', encoding='utf-8')
    checkout.check_git(repository)


@pytest.mark.parametrize('name', checkout.MACHINE_LOCAL)
def test_tracked_machine_override_fails_even_when_ignored(repository, name):
    path = repository / name
    path.write_text('{}', encoding='utf-8')
    subprocess.run(['git', '-C', str(repository), 'add', '-f', '--', name],
                   check=True, capture_output=True, encoding='utf-8')
    with pytest.raises(ValueError, match='Machine-specific files must not be tracked') as error:
        checkout.check_git(repository)
    assert name in str(error.value)
    assert path.exists()


@pytest.mark.parametrize('name', ['new_settings.json', 'missing.json', 'orca_core/new_module.py'])
def test_untracked_or_ignored_runtime_file_fails(repository, name):
    path = repository / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('{}', encoding='utf-8')
    with pytest.raises(ValueError, match='Files not tracked by Git') as error:
        checkout.check_git(repository)
    assert name in str(error.value)


def test_uncommitted_configuration_fails(repository, capsys):
    (repository / 'shared.json').write_text('{"changed": true}', encoding='utf-8')
    with pytest.raises(ValueError, match='Commit the reviewed changes'):
        checkout.check_git(repository)
    assert 'shared.json' in capsys.readouterr().out


def test_missing_configuration_fails_even_if_runtime_has_defaults(repository):
    (repository / 'shared.json').unlink()
    with pytest.raises(ValueError, match='Missing shared files'):
        checkout.check_files(repository)


def test_shipped_configuration_without_machine_files(tmp_path, monkeypatch, capsys):
    # Copy only the declared shared inputs: no .local.json, models or caches.
    source = Path(checkout.ROOT)
    for name in checkout.REQUIRED:
        dest = tmp_path / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source / name, dest)
    monkeypatch.setattr(checkout, 'ROOT', tmp_path)
    checkout.main([])
    output = capsys.readouterr().out
    assert 'visual mappings: 16; RPS poses: 3' in output
    assert 'Shared speed: 350 counts/s' in output
