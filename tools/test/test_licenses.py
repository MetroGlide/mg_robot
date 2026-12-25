"""ライセンスの宣言が、自作の全パッケージでそろっていることを検査する。

第三者のファイルの扱いは THIRD_PARTY_NOTICES.md。
"""
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
VENDORED = {'nav2_pkg', 'geometry2_pkg'}
SKIPPED = {'.git', '.claude', 'node_modules', 'build', 'install', 'log', 'docker'}
LICENSE_ID = 'Apache-2.0'
# 単体で取り出して使えるディレクトリは、自分の LICENSE を持つ
STANDALONE = ['slam_gnss_2d', 'localization_supervisor', 'sim_scenario_test']


def _own_package_xmls():
    found = []
    for path in ROOT.rglob('package.xml'):
        parts = path.relative_to(ROOT).parts
        if parts[0] not in VENDORED and not SKIPPED.intersection(parts):
            found.append(path)
    return found


def test_every_own_package_declares_the_project_license():
    packages = _own_package_xmls()
    assert packages
    wrong = [
        path.relative_to(ROOT).as_posix() for path in packages
        if re.findall(r'<license[^>]*>(.*?)</license>', path.read_text(encoding='utf-8')) != [LICENSE_ID]]
    assert not wrong, '\n'.join(wrong)


def test_frontend_declares_the_project_license():
    package = json.loads((ROOT / 'mg_ui/mg_web_ui/frontend/package.json').read_text(encoding='utf-8'))
    assert package.get('license') == LICENSE_ID


def test_license_text_is_bundled():
    text = (ROOT / 'LICENSE').read_text(encoding='utf-8')
    assert 'Apache License' in text and 'Version 2.0' in text
    for name in STANDALONE:
        assert (ROOT / name / 'LICENSE').read_text(encoding='utf-8') == text, name


def test_every_bundled_third_party_license_is_listed():
    notices = (ROOT / 'THIRD_PARTY_NOTICES.md').read_text(encoding='utf-8')
    missing = [p.name for p in (ROOT / 'LICENSES').iterdir() if f'./LICENSES/{p.name}' not in notices]
    assert not missing, '\n'.join(missing)
