"""Exercise the launcher bootstrap without starting any runtime components."""

from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest


LAUNCHER = Path(__file__).resolve().parents[1] / "run_vio_source_probe.sh"
ROS_SETUP = "/opt/ros/jazzy/setup.bash"


class RosSourceBootstrapTests(unittest.TestCase):
    def run_bootstrap(self, setup_text, after="printf 'continued\\n'"):
        launcher = LAUNCHER.read_text()
        strict = launcher.splitlines()[3]
        self.assertEqual(strict, "set -euo pipefail")
        bootstrap = launcher.split('mkdir "$run"\n', 1)[1].split("command -v setsid", 1)[0]
        self.assertEqual(bootstrap.count(ROS_SETUP), 1)

        with tempfile.TemporaryDirectory() as directory:
            setup = Path(directory) / "setup.bash"
            if setup_text is not None:
                setup.write_text(setup_text)
            bootstrap = bootstrap.replace(ROS_SETUP, shlex.quote(str(setup)))
            return subprocess.run(
                ["bash", "--noprofile", "--norc", "-c", f"{strict}\n{bootstrap}\n{after}"],
                capture_output=True,
                text=True,
                timeout=5,
                env={"PATH": "/usr/bin:/bin"},
            )

    def test_unset_optional_hook_variable_and_environment_export(self):
        result = self.run_bootstrap(
            'printf "<%s>\\n" "$AMENT_TRACE_SETUP_FILES"\nexport ROS_DISTRO=jazzy\n',
            'test "$ROS_DISTRO" = jazzy && printf "continued\\n"',
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, "<>\ncontinued\n")

    def test_nounset_is_restored(self):
        result = self.run_bootstrap("", 'printf "%s\\n" "$UNSET_AFTER_SETUP"')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("UNSET_AFTER_SETUP: unbound variable", result.stderr)

    def test_errexit_and_pipefail_remain_active_during_setup(self):
        result = self.run_bootstrap('false | true\nprintf "setup unexpectedly continued\\n"\n')
        self.assertEqual(result.returncode, 1)
        self.assertEqual(result.stdout, "")

    def test_setup_return_status_is_propagated(self):
        result = self.run_bootstrap('printf "setup failed\\n" >&2\nreturn 37\n')
        self.assertEqual(result.returncode, 37)
        self.assertEqual(result.stderr, "setup failed\n")
        self.assertEqual(result.stdout, "")

    def test_missing_setup_is_fatal(self):
        result = self.run_bootstrap(None)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("No such file or directory", result.stderr)
        self.assertEqual(result.stdout, "")


if __name__ == "__main__":
    unittest.main()
