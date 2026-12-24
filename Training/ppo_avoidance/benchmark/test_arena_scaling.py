"""Benchmark refuses unsafe output reuse before launching children."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import run_arena_scaling as benchmark


class ScalingTests(unittest.TestCase):
    def test_output_reuse_and_missing_inputs_never_launch_or_modify(self):
        with tempfile.TemporaryDirectory(dir=benchmark.ROOT / 'ROS1/build') as temporary:
            root = Path(temporary)
            marker = root / 'preserve.txt'
            marker.write_text('user evidence')
            for output in (root, root / 'new'):
                arguments = ['benchmark', '--output', str(output), '--candidate', str(root / 'missing'),
                             '--fixtures', str(root / 'missing.npz')]
                with patch('sys.argv', arguments), patch.object(benchmark.subprocess, 'Popen') as child:
                    with self.assertRaises(SystemExit) as error:
                        benchmark.main()
                    self.assertEqual(error.exception.code, 2)
                    child.assert_not_called()
                self.assertEqual(marker.read_text(), 'user evidence')
                self.assertFalse((root / 'new').exists())


if __name__ == '__main__':
    unittest.main()
