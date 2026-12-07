#!/usr/bin/env python3
"""Install/remove an ignored, reproducible diagnostic embedding of the pinned connector.

Stop Unity first. Production stays on the manifest's Git dependency. This local
embedding only adds rate-limited drop diagnostics; no queue or transport changes.
"""
import argparse
import json
from pathlib import Path
import shutil


PACKAGE = 'com.unity.robotics.ros-tcp-connector'
MARKER = '.drone-connector-diagnostics'
PIN = 'c27f00c6cf750d2d0564349b3039d19aa3925e7c'


def install(project):
    destination = project/'Packages'/PACKAGE
    if destination.exists():
        raise ValueError('Embedded connector already exists; preserve it or remove our embedding first')
    manifest = (project/'Packages/manifest.json').read_text()
    if PIN not in manifest:
        raise ValueError('Connector revision changed; review the diagnostic patch before using it')
    lock = json.loads((project/'Packages/packages-lock.json').read_text())
    original_entry = lock['dependencies'][PACKAGE]
    if original_entry.get('hash') != PIN or original_entry.get('source') != 'git':
        raise ValueError('Expected the pinned Git connector to be resolved before instrumentation')
    candidates = list((project/'Library/PackageCache').glob(PACKAGE+'@*'))
    if len(candidates) != 1:
        raise ValueError('Expected exactly one resolved connector in PackageCache')
    source = candidates[0]
    sender_path = Path('Runtime/TcpConnector/TopicMessageSender.cs')
    text = (source/sender_path).read_text()
    declaration = '        int m_QueueOverflowUnsentCounter = 0;'
    overflow = '                    m_QueueOverflowUnsentCounter++;'
    if text.count(declaration) != 1 or text.count(overflow) != 1:
        raise ValueError('Connector source changed; diagnostic patch no longer matches')
    text = text.replace(declaration, declaration+'''
        long diagnosticDrops, diagnosticBytes, diagnosticPublished;
        readonly System.Diagnostics.Stopwatch diagnosticClock = System.Diagnostics.Stopwatch.StartNew();
        double diagnosticLastReport;
''')
    text = text.replace('            lock (m_OutgoingMessages)\n            {',
                        '            lock (m_OutgoingMessages)\n            {\n                diagnosticPublished++;', 1)
    text = text.replace(overflow, overflow+'''
                    // Only serialize on overflow, to count exact dropped ROS payload bytes.
                    var diagnosticSerializer = new MessageSerializer();
                    diagnosticSerializer.SerializeMessageWithLength(m_OutgoingMessages.First.Value);
                    diagnosticBytes += diagnosticSerializer.Length;
                    diagnosticDrops++;
                    double elapsed = diagnosticClock.Elapsed.TotalSeconds;
                    if (elapsed - diagnosticLastReport >= 1)
                    {
                        diagnosticLastReport = elapsed;
                        UnityEngine.Debug.LogWarning($"CONNECTOR_DROP topic={TopicName} dropped={diagnosticDrops} " +
                            $"bytes={diagnosticBytes} published={diagnosticPublished} elapsed_s={elapsed:F3}");
                    }
''')
    shutil.copytree(source, destination)
    (destination/sender_path).write_text(text)
    (destination/MARKER).write_text(json.dumps(dict(pin=PIN, lock_entry=original_entry))+'\n')
    print('Installed local diagnostic connector:', destination)


def remove(project):
    destination = project/'Packages'/PACKAGE
    if not (destination/MARKER).is_file():
        raise ValueError('Refusing to remove a connector not created by this tool')
    record = json.loads((destination/MARKER).read_text())
    if record['pin'] != PIN:
        raise ValueError('Diagnostic marker does not match this tool')
    lock_path = project/'Packages/packages-lock.json'
    lock = json.loads(lock_path.read_text())
    current = lock['dependencies'][PACKAGE]
    if current != record['lock_entry'] and not (
            current.get('source') == 'embedded' and current.get('version') == 'file:'+PACKAGE):
        raise ValueError('Connector lock entry changed independently; preserve it for manual reconciliation')
    lock['dependencies'][PACKAGE] = record['lock_entry']
    shutil.rmtree(destination)
    lock_path.write_text(json.dumps(lock, indent=2)+'\n')
    print('Removed local diagnostic connector; manifest Git dependency is unchanged')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('install', 'remove'))
    parser.add_argument('--project', type=Path, default=Path(__file__).resolve().parents[2]/'Unity')
    args = parser.parse_args()
    (install if args.action == 'install' else remove)(args.project)


if __name__ == '__main__':
    main()
