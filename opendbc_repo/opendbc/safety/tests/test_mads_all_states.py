import os
import re
import subprocess
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

TESTS_DIR = Path(__file__).resolve().parent
ROOT = TESTS_DIR.parents[2]

INPUTS = ("PSA Expert messages", "ACC engaged with main off", "any signals at once")
MODES = ("remain active", "disengage on brake", "pause on brake", "MADS off")
TIMEOUT = 120  # s for each walk, an unfinished walk is a failure


class TestMadsAllStates(unittest.TestCase):
  """Walks through every reachable state of the MADS safety code, see mads_all_states.c"""

  def test_all_states(self):
    with tempfile.TemporaryDirectory() as tmp:
      walk = os.path.join(tmp, "mads_all_states")
      subprocess.check_call(["cc", "-O2", "-std=gnu11", "-fno-builtin", "-Wall", "-Wextra", "-Wno-pointer-to-int-cast", "-DALLOW_DEBUG", "-I", str(ROOT),
                             str(TESTS_DIR / "mads_all_states.c"), str(TESTS_DIR / "libsafety" / "safety.c"), "-o", walk])

      def run(case):
        try:
          return subprocess.run([walk, *map(str, case)], capture_output=True, text=True, timeout=TIMEOUT)
        except subprocess.TimeoutExpired:
          return None

      # the largest walks first
      cases = [(inputs, mode) for inputs in reversed(range(len(INPUTS))) for mode in reversed(range(len(MODES)))]
      with ThreadPoolExecutor(4) as pool:
        results = list(pool.map(run, cases))

    for (inputs, mode), result in zip(cases, results, strict=True):
      with self.subTest(inputs=INPUTS[inputs], mode=MODES[mode]):
        self.assertIsNotNone(result, "not finished in time")
        self.assertEqual(0, result.returncode, result.stdout + result.stderr)
        match = re.search(r"^states (\d+) allowed (\d+) forbidden 0 requested_but_blocked (\d+)$", result.stdout, re.MULTILINE)
        self.assertIsNotNone(match, result.stdout)
        states, allowed, blocked = map(int, match.groups())
        self.assertGreater(states, 100)
        # MADS off never allows steering, the other modes do
        self.assertEqual(MODES[mode] != "MADS off", allowed > 0)
        if inputs < 2:
          # a valid request is never lost. With several signals at once, one that comes together with an ending event is
          self.assertEqual(0, blocked)


if __name__ == "__main__":
  unittest.main()
