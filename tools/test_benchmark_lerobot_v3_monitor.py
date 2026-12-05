"""Regression test for benchmark subprocess output larger than a pipe buffer."""

from __future__ import annotations

import subprocess
import sys
import unittest
from pathlib import Path


class MonitoredSubprocessTests(unittest.TestCase):
    def test_target_checks_match_each_injected_defect(self) -> None:
        module_path = Path(__file__).with_name("benchmark_lerobot_v3_public.py")
        runner = "\n".join(
            [
                "import sys",
                f"sys.path.insert(0, {str(module_path.parent)!r})",
                "from benchmark_lerobot_v3_public import target_defect_detected",
                "assert not target_defect_detected('none', 'rust', [])",
                "assert target_defect_detected('duplicate_timestamp', 'rust', ['timestamp_order'])",
                "assert target_defect_detected('nonfinite_action', 'python', ['numeric_validity:action:0'])",
                "assert not target_defect_detected('missing_action', 'rust', ['numeric_validity:action'])",
                "assert target_defect_detected('missing_action', 'rust', ['required_feature:action'])",
                "assert target_defect_detected('missing_action', 'python', ['missing_required_feature:action'])",
            ]
        )
        completed = subprocess.run(
            [sys.executable, "-c", runner],
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)

    def test_run_monitored_finishes_when_child_stdout_exceeds_pipe_buffer(self) -> None:
        module_path = Path(__file__).with_name("benchmark_lerobot_v3_public.py")
        runner = "\n".join(
            [
                "import sys",
                f"sys.path.insert(0, {str(module_path.parent)!r})",
                "from benchmark_lerobot_v3_public import run_monitored",
                "result, _, peak = run_monitored([sys.executable, '-c', \"print('x' * 131072)\"])",
                "assert result.returncode == 0",
                "assert result.stdout == 'x' * 131072 + '\\n'",
                "assert peak is not None",
            ]
        )
        completed = subprocess.run(
            [sys.executable, "-c", runner],
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)


if __name__ == "__main__":
    unittest.main()
