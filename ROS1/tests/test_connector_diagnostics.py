"""Local diagnostic installation must preserve the pinned production dependency."""
import json
from pathlib import Path
import tempfile
import unittest

import connector_diagnostics as diagnostics


class ConnectorDiagnosticsTests(unittest.TestCase):
    def test_install_remove_preserves_other_dependencies_and_unowned_embedding(self):
        with tempfile.TemporaryDirectory() as temporary:
            project = Path(temporary)
            packages = project/'Packages'
            packages.mkdir()
            (packages/'manifest.json').write_text(diagnostics.PIN)
            original = dict(version='git-url', hash=diagnostics.PIN, source='git')
            lock_path = packages/'packages-lock.json'
            lock_path.write_text(json.dumps(dict(dependencies={diagnostics.PACKAGE: original})))
            source = project/'Library/PackageCache'/(diagnostics.PACKAGE+'@resolved')
            sender = source/'Runtime/TcpConnector/TopicMessageSender.cs'
            sender.parent.mkdir(parents=True)
            sender.write_text('        int m_QueueOverflowUnsentCounter = 0;\n'
                              '            lock (m_OutgoingMessages)\n            {\n'
                              '                    m_QueueOverflowUnsentCounter++;\n')
            diagnostics.install(project)
            embedded = packages/diagnostics.PACKAGE
            self.assertIn('CONNECTOR_DROP', (embedded/sender.relative_to(source)).read_text())
            self.assertNotIn('CONNECTOR_DROP', sender.read_text(), 'Never modify PackageCache')
            with self.assertRaises(ValueError):
                diagnostics.install(project)
            lock_path.write_text(json.dumps(dict(dependencies={
                diagnostics.PACKAGE: dict(source='git', hash='user-pin')})))
            with self.assertRaises(ValueError):
                diagnostics.remove(project)
            self.assertTrue(embedded.exists(), 'Do not erase an independently edited dependency')
            lock_path.write_text(json.dumps(dict(dependencies={
                diagnostics.PACKAGE: dict(source='embedded', version='file:'+diagnostics.PACKAGE),
                'another': dict(version='user-edit')})))
            diagnostics.remove(project)
            lock = json.loads(lock_path.read_text())
            self.assertEqual(lock['dependencies'][diagnostics.PACKAGE], original)
            self.assertEqual(lock['dependencies']['another']['version'], 'user-edit')
            self.assertFalse(embedded.exists())
            embedded.mkdir()
            with self.assertRaises(ValueError):
                diagnostics.remove(project)
            self.assertTrue(embedded.exists(), 'Unowned packages must be preserved')


if __name__ == '__main__':
    unittest.main()
