"""Check local Markdown destinations and the documented release inventories."""
import ast
from pathlib import Path
import re
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
LINK = re.compile(r'!?\[[^\]\n]*\]\(\s*(<[^>]+>|[^\s)]+)(?:\s+"[^"]*")?\s*\)')
REFERENCE = re.compile(r'^\s*\[[^\]]+\]:\s*(<[^>]+>|\S+)', re.MULTILINE)


def relative_link_errors(root):
    errors = []
    for file in sorted(root.rglob('*.md')):
        if any(p.startswith('.') or p in ('build', 'dist', 'node_modules', '__pycache__') for p in file.relative_to(root).parts):
            continue
        text = re.sub(r'^```.*?^```\s*$', '', file.read_text(encoding='utf-8'), flags=re.MULTILINE | re.DOTALL)
        destinations = [match.group(1) for match in LINK.finditer(text)]
        destinations.extend(match.group(1) for match in REFERENCE.finditer(text))
        for target in destinations:
            target = target.strip('<>')
            url = urlsplit(target)
            if url.scheme or url.netloc or not url.path:
                continue
            destination = (file.parent / unquote(url.path)).resolve()
            if not destination.exists():
                errors.append(f'{file.relative_to(root)}: {target}')
    return errors


def test_all_relative_markdown_links_resolve():
    assert relative_link_errors(ROOT) == []


def test_link_check_rejects_missing_inline_image_and_reference(tmp_path):
    (tmp_path / 'page.md').write_text('[missing](absent.md)\n![image](missing.png)\n[ref]: absent.txt\n')
    assert len(relative_link_errors(tmp_path)) == 3


def test_python_docs_match_exact_all():
    source = ast.parse((ROOT / 'src/dexstation/api.py').read_text())
    exported = next(ast.literal_eval(node.value) for node in source.body if isinstance(node, ast.Assign)
                    and any(isinstance(t, ast.Name) and t.id == '__all__' for t in node.targets))
    documented = re.findall(r'^\| `([^`]+)` \|', (ROOT / 'docs/api/python.md').read_text(), re.MULTILINE)
    assert sorted(documented) == sorted(exported)


def test_format_docs_cover_every_constant():
    source = ast.parse((ROOT / 'src/dexstation/contracts/versions.py').read_text())
    names = {node.targets[0].id for node in source.body if isinstance(node, ast.Assign)
             and isinstance(node.value, ast.Constant)}
    documented = set(re.findall(r'^\| `([^`]+)` \|', (ROOT / 'docs/api/formats.md').read_text(), re.MULTILINE))
    assert documented == names
