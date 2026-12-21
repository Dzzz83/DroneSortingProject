"""Controls for benchmark timing and owned-process cleanup without Unity."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

spec = importlib.util.spec_from_file_location('run_cpu', Path(__file__).with_name('run_cpu.py'))
benchmark = importlib.util.module_from_spec(spec)
spec.loader.exec_module(benchmark)


class BenchmarkTests(unittest.TestCase):
    def test_refuses_output_outside_build_before_starting_processes(self):
        with patch.object(benchmark.sys, 'argv', ['run_cpu.py', '--output', '/tmp/cpu-benchmark']):
            with patch.object(benchmark.subprocess, 'Popen') as launch:
                with self.assertRaises(SystemExit) as failure:
                    benchmark.main()
                self.assertEqual(failure.exception.code, 2)
                launch.assert_not_called()

    def test_timing_excludes_startup_and_handles_incomplete_logs(self):
        self.assertIsNone(benchmark.training_timing('failed before first step'))
        self.assertIsNone(benchmark.training_timing('Step: 1000. Time Elapsed: 99.0 s.'))
        self.assertEqual(benchmark.training_timing(
            'Step: 1000. Time Elapsed: 99.0 s.\nStep: 5000. Time Elapsed: 119.0 s.'), 200)

    def test_early_editor_exit_stops_only_owned_trainer_and_saves_failure(self):
        trainer = Mock()
        trainer.poll.return_value = None
        editor = Mock()
        editor.poll.return_value = 1
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary) / 'phase'
            with patch.object(benchmark.subprocess, 'Popen', side_effect=[trainer, editor]):
                with self.assertRaisesRegex(RuntimeError, 'Unity exited'):
                    benchmark.run_pair(['trainer'], ['editor'], directory,
                        {'PPO_STOP_FILE': str(directory / 'stop.request')}, 30)
            trainer.send_signal.assert_called_once_with(benchmark.signal.SIGINT)
            self.assertTrue((directory / 'stop.request').exists())
            self.assertIn('Unity exited', (directory / 'run.json').read_text())


if __name__ == '__main__':
    unittest.main()
