#!/usr/bin/env python3
"""Offline checks for ROCOS-App Markdown, project skills and documentation index."""

import posixpath
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parents[1]
EXCLUDED = ("3rdparty/", "web/", "build/", "scripts/output/")
INDEX = "docs/README.md"
# Inline destinations (including escaped spaces or one pair of parentheses),
# reference definitions and HTML links/images. Ignore prose and examples.
LINK = re.compile(
    r'''!?\[[^\]\n]*\]\(\s*(?P<inline><[^>]+>|(?:\\.|[^\s()\\]|\([^()]*\))+)(?:\s+["'][^"']*["'])?\s*\)'''
    r'''|^ {0,3}\[[^\]]+\]:\s*(?P<ref><[^>]+>|\S+)'''
    r'''|<(?:a|img)\b[^>]*?\b(?:href|src)=["'](?P<html>[^"']+)["']''',
    re.I,
)


def markdown_lines(text):
    """Skip fenced code and comments, retaining source line numbers."""
    fence = None
    text = re.sub(r"<!--.*?-->", lambda m: "\n" * m[0].count("\n"), text, flags=re.S)
    for number, line in enumerate(text.splitlines(), 1):
        if fence:
            if re.fullmatch(r"\s*" + fence + r"\s*", line):
                fence = None
            continue
        match = re.match(r"^\s*(`{3,}|~{3,})", line)
        if match:
            fence = match[1][0] + "{%d,}" % len(match[1])
            continue
        # Keep link captions such as [`name`](path) parseable.
        def literal(match):
            code = match[2]
            return "" if "](" in code or "<" in code else code

        yield number, re.sub(r"(`+)(.+?)\1", literal, line)


def anchors(lines):
    result = set()
    for _, line in lines:
        result.update(re.findall(r"""<a\b[^>]*\b(?:name|id)=["']([^"']+)["']""", line, re.I))
        title = re.match(r"^ {0,3}#{1,6}\s+(.+)", line)
        if title:
            text = re.sub(r"\[([^]]+)\]\([^)]+\)", r"\1", title[1]).strip().lower()
            base = re.sub(r"[^\w -]", "", text).replace(" ", "-")
            slug = base
            suffix = 0
            while slug in result:
                suffix += 1
                slug = f"{base}-{suffix}"
            result.add(slug)
    return result


def version_errors(cmake, readme):
    core = re.search(r"(?mi)^\s*project\(\s*rocos_app\s+VERSION\s+([\d.]+)", cmake)
    suffix = re.search(r'(?m)^\s*set\(ROCOS_APP_VERSION_PRERELEASE\s+"([^"]*)"', cmake)
    if not core or not suffix:
        yield "CMakeLists.txt: 无法解析 App 版本来源"
        return
    version = core[1] + ("-" + suffix[1] if suffix[1] else "")
    for n, line in markdown_lines(readme):
        for m in re.finditer(r"(?:本次版本统一为|当前(?:应用|App)?版本(?:号)?|Current version)\s*[:：为]?\s*v?(\d+\.\d+\.\d+(?:-[\w.-]+)?)", line, re.I):
            if m[1] != version:
                yield f"README.md:{n}: 版本 {m[1]} 与 CMake {version} 不一致"


def audit(root, files):
    """Check a git file inventory against the working tree, including new files."""
    files = {name for name in files if (root / name).exists()}
    directories = {p.as_posix() for name in files for p in Path(name).parents}
    docs = {name: (root / name).read_text(encoding="utf-8-sig")
            for name in sorted(files) if name.lower().endswith(".md") and not name.startswith(EXCLUDED)}
    lines = {p: list(markdown_lines(text)) for p, text in docs.items()}
    ids = {p: anchors(content) for p, content in lines.items()}
    errors = []
    targets = set()
    tools = {"CLAUDE.md", ".github/copilot-instructions.md"}
    linked_tools = set()
    counts = Counter()
    line_counts = {}
    for source, content in lines.items():
        for n, line in content:
            if source == "CLAUDE.md" and line.strip() == "@AGENTS.md":
                linked_tools.add(source)
            for match in LINK.finditer(line):
                raw = next(part for part in match.groups() if part).strip("<>")
                if re.match(r"^(?:https?://|mailto:|tel:)", raw, re.I):
                    continue
                path, _, fragment = raw.partition("#")
                path = unquote(path.split("?")[0].replace(r"\ ", " "))
                fragment = unquote(fragment)
                target = posixpath.normpath(posixpath.join(posixpath.dirname(source), path)) if path else source
                prefix = f"{source}:{n}: {raw}"
                counts["links"] += 1
                if target == "AGENTS.md" and source in tools:
                    linked_tools.add(source)
                if source == INDEX:
                    targets.add(target)
                if path.startswith(("/", "\\")) or re.match(r"^[A-Za-z]:", path) or target == ".." or target.startswith("../"):
                    errors.append(prefix + " 路径不在仓库内")
                    continue
                if target not in files and target not in directories:
                    # Git stores only the top-level gitlink for submodules.
                    if not any(p.as_posix() in files and (root / p).is_dir() for p in Path(target).parents):
                        errors.append(prefix + " 目标不存在或未纳入版本管理")
                        continue
                    if not (root / target).is_file():
                        errors.append(prefix + " 子模块内文件不可用，请检查初始化状态")
                        continue
                if not fragment:
                    continue
                counts["anchors"] += 1
                bounds = re.fullmatch(r"L(\d+)(?:-L?(\d+))?", fragment)
                if bounds and (root / target).is_file():
                    if target not in line_counts:
                        with (root / target).open("rb") as handle:
                            line_counts[target] = sum(1 for _ in handle)
                    if not 1 <= int(bounds[1]) <= int(bounds[2] or bounds[1]) <= line_counts[target]:
                        errors.append(prefix + " 行号超出范围")
                elif target in ids and fragment not in ids[target]:
                    errors.append(prefix + " 锚点不存在")

    for name in sorted(files):
        if name.startswith("docs/") and name != INDEX and name not in targets:
            errors.append(f"{INDEX}: 未收录 {name}")
        if name.startswith(".agents/") and name.endswith("/SKILL.md"):
            header = re.match(r"^---[ \t]*\n(.*?)\n---[ \t]*(?:\n|$)", docs[name], re.S)
            skill = header and re.search(r"""^name:[ \t]*['"]?([a-z0-9-]+)['"]?[ \t]*$""", header[1], re.M)
            if not skill or name != f".agents/skills/{skill[1]}/SKILL.md":
                errors.append(f"{name}: 技能名与 .agents/skills/<name>/SKILL.md 不匹配")
    for name in sorted((tools & docs.keys()) - linked_tools):
        errors.append(f"{name}: 缺少指向根 AGENTS.md 的引用")
    for required in (INDEX, "README.md", "AGENTS.md", *sorted(tools)):
        if required not in docs:
            errors.append(f"缺少入口 {required}")
    errors.extend(version_errors((root / "CMakeLists.txt").read_text(encoding="utf-8"), docs.get("README.md", "")))
    return errors, len(docs), counts


def main():
    names = subprocess.check_output(
        ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"], cwd=ROOT
    ).decode("utf-8").split("\0")
    errors, total, counts = audit(ROOT, set(names) - {""})
    for error in errors:
        print(error, file=sys.stderr)
    print(f"{total} Markdown files, {counts['links']} local links, "
          f"{counts['anchors']} fragments, {len(errors)} errors")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
