"""実装の一覧 (launch の引数、メッセージ、イベント、文書) が、文書に漏れなく載っていることを検査する。

書き方の規約は doc/documentation_guide.md。ここで見るのは名前があるかだけで、説明の中身は見ない。
"""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
# 上流の取り込みと、文書の対象ではないもの
SKIPPED = {'.git', '.claude', 'node_modules', 'build', 'install', 'log', 'nav2_pkg', 'geometry2_pkg', 'test'}
LAUNCH_ARGUMENT = re.compile(r'''(?:\.create|DeclareLaunchArgument)\(\s*(?:#[^\n]*\n\s*)*['"](\w+)['"]''')
EVENT_CALLS = [
    # イベントログの関数の呼び出し (Python と C++)
    re.compile(r'''(?:info|warn|error|Info|Warn|Error)\(\s*['"]([a-z]+\.[a-z_]+)['"]'''),
    # 書式をそのまま書くもの
    re.compile(r'''["']evt=([a-z]+\.[a-z_]+)'''),
]
# 自己位置監視のフレームワークは、接頭辞 (設定の events.prefix) を後から付ける
PREFIXED_EVENT_CALL = re.compile(
    r'''(?:GateEvent|_emit)\(\s*'([a-z_]+)'|event_prefix\}\.([a-z_]+)'(?!\w)''')
FRAMEWORK = 'localization_supervisor/localization_supervisor/localization_supervisor'


def _files(*patterns):
    for pattern in patterns:
        for path in sorted(ROOT.rglob(pattern)):
            if path.is_file() and not SKIPPED.intersection(path.relative_to(ROOT).parts):
                yield path


def _package_docs(path):
    """path を含む、最上位のディレクトリの文書をつなげて返す。"""
    top = ROOT / path.relative_to(ROOT).parts[0]
    return '\n'.join(p.read_text(encoding='utf-8') for p in _files('*.md') if top in p.parents)


def _name(path):
    return path.relative_to(ROOT).as_posix()


def _is_written(name, text):
    return re.search(rf'(?<![\w]){re.escape(name)}(?![\w])', text) is not None


def test_every_launch_argument_is_documented():
    missing = []
    found = 0
    for path in _files('*launch.py'):
        docs = _package_docs(path)
        for argument in LAUNCH_ARGUMENT.findall(path.read_text(encoding='utf-8')):
            found += 1
            if not _is_written(argument, docs):
                missing.append(f'{_name(path)}: {argument}')
    assert found
    assert not missing, '\n'.join(missing)


def test_every_message_is_listed_in_the_package_readme():
    missing = []
    found = 0
    for path in _files('*.msg', '*.srv', '*.action'):
        found += 1
        readme = path.parents[1] / 'README.md'
        if not readme.is_file():
            readme = path.parents[2] / 'README.md'
        if not _is_written(path.stem, readme.read_text(encoding='utf-8')):
            missing.append(_name(path))
    assert found
    assert not missing, '\n'.join(missing)


def _emitted_events():
    events = {}
    for path in _files('*.py', '*.cpp', '*.hpp'):
        if path.relative_to(ROOT).parts[0] == 'tools':
            continue
        text = path.read_text(encoding='utf-8')
        for pattern in EVENT_CALLS:
            for event in pattern.findall(text):
                events.setdefault(event, _name(path))
        if _name(path).startswith(FRAMEWORK):
            for names in PREFIXED_EVENT_CALL.findall(text):
                events.setdefault('localization.' + ''.join(names), _name(path))
    return events


def _listed_events():
    """doc/monitoring.md の表と、そこからリンクしている AMCL 検証ゲートの一覧。"""
    text = (ROOT / 'doc/monitoring.md').read_text(encoding='utf-8')
    table = text.split('### ドメインとイベント名')[1].split('\n### ')[0]
    listed = set()
    for domain, names in re.findall(r'^\| `(\w+)` \| (.*) \|$', table, re.M):
        listed.update(f'{domain}.{name}' for name in re.findall(r'`([a-z_]+)`', names))
    gate = (ROOT / 'localization_supervisor/doc/motion_gate.md').read_text(encoding='utf-8')
    listed.update(re.findall(r'`(localization\.[a-z_]+)`', gate.split('## 診断とイベント')[1].split('\n## ')[0]))
    return listed


def test_every_event_is_listed():
    events = _emitted_events()
    assert events
    listed = _listed_events()
    missing = [f'{event} ({path})' for event, path in sorted(events.items()) if event not in listed]
    assert not missing, '\n'.join(missing)


def test_every_document_is_linked_from_the_readme():
    missing = []
    found = 0
    for path in _files('doc/*.md'):
        found += 1
        # doc/ の親から上の階層の README の、どれかからリンクしていればよい
        for parent in path.parents[1:]:
            readme = parent / 'README.md'
            link = re.escape(path.relative_to(parent).as_posix())
            if readme.is_file() and re.search(rf'\((?:\./)?{link}[)#]', readme.read_text(encoding='utf-8')):
                break
            if parent == ROOT:
                missing.append(_name(path))
                break
    assert found
    assert not missing, '\n'.join(missing)
