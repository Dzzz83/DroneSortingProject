"""Local handoff from a closed trial to the independent PostgreSQL writer."""
import fcntl
import json
import os
from pathlib import Path
import tempfile
from uuid import UUID

PENDING = Path(__file__).resolve().parents[1] / 'build/history-pending'


def enqueue(folder, pending=PENDING, limit=256 * 1024**2):
    config = json.loads((folder / 'configuration.json').read_text())
    record = json.loads((folder / 'run-record.json').read_text())
    if (config['run_id'], config['algorithm'], config['speed']) != (
            record['run_id'], record['algorithm'], record['requested_speed_m_s']):
        raise ValueError('Trial configuration mismatch')
    document = dict(exchange_version=1, configuration=config, record=record)
    data = json.dumps(document, allow_nan=False).encode()
    pending.mkdir(parents=True, exist_ok=True)
    target = pending / (str(UUID(record['run_id'])) + '.json')
    with (pending / '.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if target.exists() and target.read_bytes() == data:
            return target
        if sum(p.stat().st_size for p in pending.glob('*.json')) + len(data) > limit:
            raise OSError('History retry disk limit reached')
        with tempfile.NamedTemporaryFile(dir=pending, delete=False) as stream:
            try:
                stream.write(data)
                stream.flush()
                os.fsync(stream.fileno())
                os.link(stream.name, target)
            finally:
                os.unlink(stream.name)
    return target
