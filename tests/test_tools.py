"""Python tools are offline and shared across task plugins."""
import ast
import importlib.util
import json
import re
import sys
from pathlib import Path

from helpers import ROOT

TOOLS = ROOT / "src/dexstation/tools"
ALLOWED = ("dexstation.tools", "dexstation.model", "dexstation.control", "numpy", "scipy", "cv2")


def task_words():
    words = set()
    for profile in (ROOT / "src/dexstation/task_plugins").glob("*/data/task.json"):
        task = json.loads(profile.read_text(encoding="utf-8"))
        words.add(task.get("id") or profile.parents[1].name)
        words.update(task.get("task_sets") or {})
    return sorted(words - {"empty"})


def allowed(target):
    return target.split(".")[0] in sys.stdlib_module_names or any(
        target == name or target.startswith(name + ".") for name in ALLOWED)


def imports(tree, package):
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            yield from (alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            target = "." * node.level + (node.module or "")
            try:
                yield importlib.util.resolve_name(target, package)
            except ImportError:
                yield target
        elif isinstance(node, ast.Call):
            function = node.func
            name = function.attr if isinstance(function, ast.Attribute) else getattr(function, "id", None)
            if name in ("__import__", "import_module"):
                if not node.args or not isinstance(node.args[0], ast.Constant):
                    yield "<dynamic module name>"
                else:
                    target = node.args[0].value
                    if isinstance(target, str):
                        try:
                            yield importlib.util.resolve_name(target, package)
                        except ImportError:
                            yield target


def violations(root, words):
    found = []
    for path in sorted(root.rglob("*")):
        if path.suffix not in (".py", ".json", ".toml", ".md") or path == root / "README.md":
            continue
        relative = path.relative_to(root)
        source = path.read_text(encoding="utf-8")
        for word in words:
            if re.search(rf"(?<![A-Za-z0-9]){re.escape(word)}(?![A-Za-z0-9])", source, re.I):
                found.append(f"{relative}: names task word {word!r}")
        for route in ("/api/", "/tasks/"):
            if route in source:
                found.append(f"{relative}: uses platform route {route}")
        if path.suffix == ".py":
            tree = ast.parse(source, filename=str(path))
            package = ".".join(("dexstation", "tools", *relative.parts[:-1]))
            for target in imports(tree, package):
                if not allowed(target):
                    found.append(f"{relative}: imports {target} outside Python tools")
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom):
                    try:
                        module = importlib.util.resolve_name("." * node.level + (node.module or ""), package)
                    except ImportError:
                        module = node.module or ""
                    if module == "dexstation.tools" or module.startswith("dexstation.tools."):
                        continue
                    for alias in node.names:
                        if alias.name.startswith("_"):
                            found.append(f"{relative}: imports private name {alias.name} from {module}")
            for node in ast.walk(tree):
                if (isinstance(node, ast.Attribute)
                        and node.attr in ("urlopen", "urlretrieve", "HTTPConnection", "HTTPSConnection")):
                    found.append(f"{relative}: calls a service client via {node.attr}")
    return found


def test_tools_are_offline_and_shared():
    assert violations(TOOLS, task_words()) == []


def test_checker_flags_routes_task_words_and_outside_imports(tmp_path):
    tool = tmp_path / "synthetic"
    tool.mkdir()
    (tool / "bad.py").write_text(
        "import dexstation_linkerhand\nfrom .. import eye_to_hand\n"
        "from ...runtime import rollouts\n"
        "from importlib import import_module\nimport_module('dexstation.server.app')\n"
        "from urllib import request\nrequest.urlopen('/api/v1/status')\n"
        "TASK = 'xbox_gamepad_v3_4'\nimport numpy as np\n"
        "from dexstation.control.workspace_limits import _mesh_contains\n", encoding="utf-8")
    findings = violations(tmp_path, task_words())
    assert any("imports dexstation_linkerhand " in item for item in findings)
    assert any("imports dexstation.runtime " in item for item in findings)
    assert any("imports dexstation.server.app " in item for item in findings)
    assert any("names task word 'xbox_gamepad_v3_4'" in item for item in findings)
    assert any("uses platform route /api/" in item for item in findings)
    assert any("service client via urlopen" in item for item in findings)
    assert any("private name _mesh_contains from dexstation.control.workspace_limits" in item
               for item in findings)
    assert len(findings) == 7
