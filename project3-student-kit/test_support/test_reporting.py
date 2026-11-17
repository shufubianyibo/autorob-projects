import io
import unittest
from run_tests import Results


class ReportingTests(unittest.TestCase):
    def test_assertions_subtests_errors_and_skips_never_report_pass(self):
        class Cases(unittest.TestCase):
            def test_good(self): pass
            def test_bad(self): self.fail('intentional')
            def test_error(self): raise RuntimeError('intentional')
            def test_subtest(self):
                with self.subTest(case='intentional'): self.fail('subtest')
            @unittest.skip('not executed')
            def test_skip(self): pass
        output, log = io.StringIO(), io.StringIO()
        result = Results(output, log)
        unittest.defaultTestLoader.loadTestsFromTestCase(Cases).run(result)
        lines = output.getvalue().splitlines()
        self.assertEqual(len(lines), 5)
        self.assertEqual(sum(line.startswith('PASS ') for line in lines), 1)
        self.assertEqual(sum(line.startswith('FAIL ') for line in lines), 4)
        self.assertFalse(result.wasSuccessful())
        self.assertIn('intentional', log.getvalue())

    def test_fixture_setup_failure_is_visible_and_fails_run(self):
        class Broken(unittest.TestCase):
            @classmethod
            def setUpClass(cls): raise RuntimeError('setup failed')
            def test_not_run(self): pass
        output, log = io.StringIO(), io.StringIO()
        result = Results(output, log)
        unittest.defaultTestLoader.loadTestsFromTestCase(Broken).run(result)
        self.assertTrue(output.getvalue().startswith('FAIL '))
        self.assertNotIn('PASS ', output.getvalue())
        self.assertFalse(result.wasSuccessful())
