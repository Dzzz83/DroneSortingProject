"""Boundary and hook-protocol checks for the handoff limit."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import check_handoff


class HandoffLimitTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "HANDOFF.md"

    def write_words(self, count):
        self.path.write_text("word " * count, encoding="utf-8")

    def test_exact_limit_passes(self):
        self.write_words(600)
        self.assertIsNone(check_handoff.violation(self.path))

    def test_one_word_over_limit_fails(self):
        self.write_words(601)
        self.assertIn("601 words", check_handoff.violation(self.path))

    def test_headings_tables_and_code_count(self):
        self.path.write_text("# title\n| value |\n```\ncode\n```\n" + "word " * 593)
        self.assertIn("601 words", check_handoff.violation(self.path))

    def test_unicode_whitespace_separates_words(self):
        self.path.write_text("\u2003".join(["word"] * 600), encoding="utf-8")
        self.assertIsNone(check_handoff.violation(self.path))

    def test_missing_handoff_fails(self):
        self.assertIn("Cannot check", check_handoff.violation(self.path))

    def test_hook_requests_correction_once_then_stops(self):
        self.write_words(601)
        result = check_handoff.hook_result({}, self.path)
        self.assertEqual(result["decision"], "block")
        result = check_handoff.hook_result({"stop_hook_active": True}, self.path)
        self.assertFalse(result["continue"])
        self.assertIn("still fails", result["systemMessage"])
        self.write_words(600)
        self.assertEqual(check_handoff.hook_result({}, self.path), {})

    def test_cli_and_hook_protocol(self):
        self.write_words(601)
        command = [sys.executable, str(Path(check_handoff.__file__)), str(self.path)]
        result = subprocess.run(command, capture_output=True, text=True)
        self.assertEqual(result.returncode, 1)
        result = subprocess.run(command + ["--hook"], input="{}", capture_output=True, text=True)
        self.assertEqual(result.returncode, 0)
        self.assertEqual(json.loads(result.stdout)["decision"], "block")


if __name__ == "__main__":
    unittest.main()
