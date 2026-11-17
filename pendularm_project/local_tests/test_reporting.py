"""The test reporter must never turn an assertion, fixture or process failure green."""
import contextlib
import io
import sys
import unittest

from run_tests import Results, command


class ReportingTests(unittest.TestCase):
    def execute(self, case):
        output = io.StringIO()
        result = Results(output)
        unittest.defaultTestLoader.loadTestsFromTestCase(case).run(result)
        return result, output.getvalue().splitlines()

    def test_assertion_failure_is_named_and_later_checks_still_run(self):
        """Reporter preserves assertion failures and continues later checks."""
        class Cases(unittest.TestCase):
            def test_a_failure(self):
                """Intentional assertion failure"""
                self.assertEqual(1, 2)

            def test_b_success(self):
                """Independent later check"""

        result, lines = self.execute(Cases)
        self.assertFalse(result.wasSuccessful())
        self.assertEqual(result.testsRun, 2)
        self.assertEqual(lines, ["FAIL Intentional assertion failure", "PASS Independent later check"])
        self.assertIn("1 != 2", result.failures[0][1])

    def test_class_fixture_error_is_a_failure_even_without_test_body(self):
        """Reporter exposes setup failures even when no test body runs."""
        class Cases(unittest.TestCase):
            @classmethod
            def setUpClass(cls):
                raise RuntimeError("runtime failed to start")

            def test_body(self):
                pass

        result, lines = self.execute(Cases)
        self.assertFalse(result.wasSuccessful())
        self.assertEqual(len(lines), 1)
        self.assertTrue(lines[0].startswith("FAIL "))
        self.assertIn("runtime failed to start", result.errors[0][1])

    def test_parameterized_failure_is_not_overwritten_by_later_success(self):
        """Reporter keeps failed subtests red when later parameters pass."""
        class Cases(unittest.TestCase):
            def test_parameters(self):
                """Parameterized contract"""
                for value in (0, 1):
                    with self.subTest(value=value):
                        self.assertEqual(value, 1)

        result, lines = self.execute(Cases)
        self.assertFalse(result.wasSuccessful())
        self.assertEqual(lines, ["FAIL Parameterized contract (value=0)",
                                 "PASS Parameterized contract (value=1)"])

    def test_nonzero_process_exit_cannot_be_hidden_by_pass_text(self):
        """Reporter fails a nonzero exit even if the process prints PASS."""
        output, diagnostics = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(output), contextlib.redirect_stderr(diagnostics):
            ok = command([sys.executable, "-c", "print('PASS misleading output'); raise SystemExit(1)"],
                         "intentional process failure", structured=True)
        self.assertFalse(ok)
        self.assertIn("FAIL intentional process failure: process exited 1", output.getvalue())
        self.assertIn("exit=1", diagnostics.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
