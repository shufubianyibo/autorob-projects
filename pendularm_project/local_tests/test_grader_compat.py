"""Reproduce the grader: one runtime is already listening before test execution."""
from pathlib import Path
import subprocess
import sys
import unittest

import test_gateway as gateway


class GraderCompatibilityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        gateway.GatewayTests.setUpClass()

    @classmethod
    def tearDownClass(cls):
        gateway.GatewayTests.tearDownClass()

    def test_external_scripts_use_existing_runtime_for_both_link_counts(self):
        """Grader-facing tests attach to an existing runtime and leave its process alive"""
        root = Path(__file__).resolve().parent.parent
        scripts = sorted((root/"tests").glob("test_*.py"))
        self.assertEqual([path.name for path in scripts],["test_project.py"])
        for links in ("2","3"):
            with self.subTest(links=links):
                gateway.GatewayTests.stop()
                gateway.GatewayTests.launch(links)
                process = gateway.GatewayTests.process
                for command in (["make", "--no-print-directory", "test"],
                                [sys.executable,str(scripts[0])]):
                    result = subprocess.run(command,cwd=root,
                                            capture_output=True,text=True,timeout=30)
                    self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                    self.assertTrue(result.stdout.splitlines())
                    self.assertTrue(all(line.startswith("PASS ") for line in result.stdout.splitlines()),result.stdout)
                    self.assertEqual(result.stderr,"")
                    self.assertIsNone(process.poll(),"external test stopped the grader-owned process")
                client = gateway.Client()
                try:
                    client.barrier()
                finally:
                    client.close()

    def test_make_test_invokes_required_runner_without_starting_a_server(self):
        """make test invokes tests/run_tests.py and fails honestly when no runtime exists"""
        root = Path(__file__).resolve().parent.parent
        dry_run = subprocess.run(["make", "--no-print-directory", "-n", "test"],cwd=root,
                                 capture_output=True,text=True,check=True)
        self.assertIn("tests/run_tests.py",dry_run.stdout)
        self.assertNotIn("local_tests/run_tests.py",dry_run.stdout)
        gateway.GatewayTests.stop()
        try:
            result = subprocess.run(["make", "--no-print-directory", "test"],cwd=root,
                                    capture_output=True,text=True,timeout=30)
            self.assertNotEqual(result.returncode,0)
            self.assertIn("FAIL ",result.stdout)
            self.assertIsNone(gateway.GatewayTests.process)
        finally:
            gateway.GatewayTests.launch("2")
