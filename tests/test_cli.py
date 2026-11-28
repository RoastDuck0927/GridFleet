import subprocess
import sys
import unittest


class CliTests(unittest.TestCase):
    def test_version(self):
        result = subprocess.run(
            [sys.executable, "-m", "gridfleet", "--version"],
            check=True, capture_output=True, text=True,
        )
        self.assertEqual(result.stdout.strip(), "gridfleet 0.1.0")

    def test_unknown_command_is_rejected(self):
        result = subprocess.run(
            [sys.executable, "-m", "gridfleet", "run"],
            capture_output=True, text=True,
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("unrecognized arguments", result.stderr)


if __name__ == "__main__":
    unittest.main()
