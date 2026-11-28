#!/usr/bin/env python3
"""Run every firmware host C unit test in the strict gate (stage-328).

WHY THIS EXISTS
---------------
firmware/Makefile has one `test-*` target per host C test, but until
2026-11-28 only the few that a Python suite compiled itself ran in
`run_tests.py --strict`. A regression in acq_cfg.c, scope_timebase.c or the
redraw gate could pass the gate. This suite runs them all.

What it runs: one unittest per target in `make print-host-tests` (the
Makefile's HOST_TESTS list), each built and run in firmware/ as

    make BUILD_DIR=build-gate-hosttests HOST_CC="gcc -Werror" <target>

from a build directory removed first (never build/, which holds the flash
image). A non-zero exit fails that test and names the target.

Two coverage tests keep the list honest:
  * every `test-...:` target in firmware/Makefile is in HOST_TESTS or in
    NOT_HOST_TESTS below, with a reason;
  * every firmware/tests/*.c is built by a Makefile rule, compiled by a named
    Python suite (PYTHON_BUILT), or named in the Makefile comment block
    "Upstream tests, not built:" with a reason.
"""

from __future__ import annotations

import re
import shutil
import subprocess
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
FW = REPO / "firmware"
MAKEFILE = FW / "Makefile"
SCRIPTS = REPO / "scripts"
BUILD_DIR = "build-gate-hosttests"
HOST_CC = "gcc -Werror"

# `test-*` targets that are deliberately not in HOST_TESTS.
NOT_HOST_TESTS = {
    "test-host": "the HOST_TESTS aggregate itself",
    "test-meter": "aggregate; its C targets are in HOST_TESTS one by one",
    "test-stock-meter-literals": "a Python script, not C; run_tests.py runs test_stock_meter_literals.py",
}

# firmware/tests/*.c that a Python suite compiles itself (no Makefile target).
PYTHON_BUILT = {
    "test_flash_regions.c": "test_flash_regions.py",
    "test_cal_backup.c": "test_cal_backup.py",
}

TARGET_RE = re.compile(r"^(test-[a-z0-9-]+):", re.MULTILINE)
NOT_BUILT_HEAD = "# Upstream tests, not built:"


def make(*args: str, timeout: float = 600) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["make", "--no-print-directory", f"BUILD_DIR={BUILD_DIR}", f"HOST_CC={HOST_CC}", *args],
        cwd=FW, capture_output=True, text=True, timeout=timeout,
    )


def host_tests() -> list[str]:
    proc = make("print-host-tests", timeout=60)
    if proc.returncode:
        raise SystemExit(f"make print-host-tests failed ({proc.returncode}):\n{proc.stdout}{proc.stderr}")
    return proc.stdout.split()


def not_built_block(text: str) -> dict[str, str]:
    """tests/<name>.c -> reason, from the Makefile's "Upstream tests, not built:" block."""
    lines = text.splitlines()
    start = lines.index(NOT_BUILT_HEAD)
    out = {}
    for line in lines[start + 1:]:
        if not line.startswith("#"):
            break
        m = re.match(r"#\s+tests/(\w+\.c)\s+(.+)", line)
        if m:
            out[m.group(1)] = m.group(2).strip()
    return out


HOST_TESTS = host_tests()


class HostCTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        shutil.rmtree(FW / BUILD_DIR, ignore_errors=True)


def _make_case(target: str):
    def case(self: HostCTests) -> None:
        proc = make(target)
        if proc.returncode:
            tail = "\n".join((proc.stdout + proc.stderr).splitlines()[-25:])
            self.fail(f"make {target} exited {proc.returncode}\n{tail}")
    return case


for _t in HOST_TESTS:
    setattr(HostCTests, "test_" + _t[len("test-"):].replace("-", "_"), _make_case(_t))


class Coverage(unittest.TestCase):
    def setUp(self) -> None:
        self.text = MAKEFILE.read_text(encoding="utf-8")

    def test_every_test_target_is_listed_or_excluded(self) -> None:
        targets = TARGET_RE.findall(self.text)
        self.assertEqual(len(targets), len(set(targets)), "duplicate test-* rule")
        self.assertEqual(len(HOST_TESTS), len(set(HOST_TESTS)), "duplicate name in HOST_TESTS")
        missing = sorted(set(targets) - set(HOST_TESTS) - set(NOT_HOST_TESTS))
        self.assertFalse(missing, f"test-* targets in neither HOST_TESTS nor NOT_HOST_TESTS: {missing}")
        unknown = sorted(set(HOST_TESTS) - set(targets))
        self.assertFalse(unknown, f"HOST_TESTS names with no rule: {unknown}")
        both = sorted(set(HOST_TESTS) & set(NOT_HOST_TESTS))
        self.assertFalse(both, f"in HOST_TESTS and excluded: {both}")
        self.assertEqual(len(HOST_TESTS), len(targets) - len(NOT_HOST_TESTS))
        print(f"\n  {len(targets)} test-* rules, {len(NOT_HOST_TESTS)} excluded, {len(HOST_TESTS)} in HOST_TESTS")

    def test_every_tests_c_file_is_accounted_for(self) -> None:
        rule_lines = "\n".join(l for l in self.text.splitlines() if not l.lstrip().startswith("#"))
        built = {f for f in re.findall(r"tests/(\w+\.c)\b", rule_lines)}
        not_built = not_built_block(self.text)
        for name, suite in PYTHON_BUILT.items():
            self.assertIn(name, (SCRIPTS / suite).read_text(encoding="utf-8"), f"{suite} does not compile {name}")
        files = sorted(p.name for p in (FW / "tests").glob("*.c"))
        orphans = [f for f in files if f not in built and f not in PYTHON_BUILT and f not in not_built]
        self.assertFalse(orphans, f"firmware/tests/*.c built by nothing and not in the not-built block: {orphans}")
        double = sorted(set(not_built) & (built | set(PYTHON_BUILT)))
        self.assertFalse(double, f"in the not-built block but built: {double}")
        print(f"\n  {len(files)} tests/*.c: {len(built & set(files))} by make, "
              f"{len(PYTHON_BUILT)} by Python suites, {len(not_built)} not built")


if __name__ == "__main__":
    unittest.main()
