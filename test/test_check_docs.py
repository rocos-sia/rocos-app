"""Offline fixtures for scripts/check_docs.py. No live repository edits."""

import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from check_docs import audit


class DocumentationTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.files = set()
        self.write("CMakeLists.txt", 'project(rocos_app VERSION 3.2.0)\nset(ROCOS_APP_VERSION_PRERELEASE "rc.8")\n')
        self.write("AGENTS.md", "# 版本维护\n")
        self.write("CLAUDE.md", "@AGENTS.md\n")
        self.write(".github/copilot-instructions.md", "[规则](../AGENTS.md#版本维护)\n")
        self.write("README.md", "当前版本为 `3.2.0-rc.8`\n历史测试 `3.0.0`\n")
        self.write("docs/README.md", "[报告](试验.md#结论) [附图](plot%20%281%29.png)")
        self.write("docs/试验.md", "## 结论\n[`实现`](../src/file.cc#L1-L2)\n")
        self.write("docs/plot (1).png", "")
        self.write("src/file.cc", "a\nb\n")
        self.write(".agents/skills/abc/SKILL.md", "---\nname: abc\ndescription: Test\n---\n")

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
        self.files.add(name)

    def errors(self):
        return audit(self.root, self.files)[0]

    def test_valid_and_examples(self):
        self.write("docs/试验.md", """## 结论
<a id="sample"></a>
[explicit](#sample) [external](https://example.com/)
`[inline](absent)`
<!-- [old](absent) -->
```cpp
auto f = [](int a) { return a; };
[example](absent)
```
""")
        self.assertEqual(self.errors(), [])

    def test_broken_links_and_lines(self):
        self.write("docs/试验.md", "## 结论\n[bad](#wrong) [code](../src/file.cc#L3)\n"
                   "[missing]: bad.md\n![bad](../src/File.cc)\n[out](../../file)\n")
        errors = self.errors()
        self.assertEqual(len(errors), 5, errors)
        for value in ("#wrong", "file.cc#L3", "bad.md", "File.cc", "../../file"):
            self.assertTrue(any(value in e for e in errors), errors)

    def test_missing_index_entry_and_skill_name(self):
        self.write("docs/new.md", "# New")
        self.write(".agents/skills/abc/SKILL.md", "---\nname: renamed\n---\n")
        self.assertEqual(len(self.errors()), 2)

    def test_skill_metadata_order_and_tool_entry(self):
        self.write(".agents/skills/abc/SKILL.md", "---\ndescription: Example\nname: abc\n---\n")
        self.assertEqual(self.errors(), [])
        self.write("CLAUDE.md", "# Rules\nNo reference to the shared file.\n")
        self.assertTrue(any("CLAUDE.md" in e for e in self.errors()))

    def test_inline_html_example_and_invalid_anchor(self):
        self.write("docs/试验.md", "## 结论\n`<img src=\"absent.png\">`\n")
        self.assertEqual(self.errors(), [])
        self.write("docs/试验.md", "## 结论\n[wrong](../src/file.cc#L2-L1)\n")
        self.assertEqual(len(self.errors()), 1)

    def test_file_on_disk_but_ignored_is_not_publishable(self):
        self.write("docs/试验.md", "## 结论\n[log](../build/debug.log)\n")
        self.write("build/debug.log", "example")
        self.files.remove("build/debug.log")
        self.assertIn("build/debug.log", self.errors()[0])

    def test_stale_version_outside_examples(self):
        self.write("README.md", "本次版本统一为 `3.1.0`，以 CMake 为准。\n")
        self.assertIn("3.2.0-rc.8", self.errors()[0])
        self.write("CMakeLists.txt", 'project(rocos_app VERSION 3.1.0)\nset(ROCOS_APP_VERSION_PRERELEASE "")')
        self.assertEqual(self.errors(), [])


if __name__ == "__main__":
    unittest.main()
