"""Export or verify read-only recovery evidence for another machine. Never train."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import tarfile

ROOT = Path(__file__).resolve().parents[3]
PARENT_SHA = 'c768c1585886e01c268673f3a89a020d73180fe1f2b79a08cf8e8f02e10d3292'
PARENT_MODEL_SHA = '9413404a4b90e10d73ec013a9384a1b4f43f8c33c984ff3542ead072bf963e53'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(bundle):
    manifest = json.loads((bundle / 'transfer.json').read_text())
    actual = {str(p.relative_to(bundle)): digest(p) for p in bundle.rglob('*')
              if p.is_file() and p.relative_to(bundle) != Path('transfer.json')}
    if actual != manifest['files']:
        raise ValueError('Transfer files are missing, changed or unexpected')
    parent = bundle / 'experiment/attempt-001-stage-1'
    if digest(parent / 'checkpoint.pt') != PARENT_SHA or digest(parent / 'model.onnx') != PARENT_MODEL_SHA:
        raise ValueError('Wrong Stage 1 parent')
    return manifest


def export(output):
    run = ROOT / 'ROS1/build/curriculum-results/cp5-loop-v2-20261222-02'
    state = json.loads((run / 'state.json').read_text())
    if state['status'] != 'review_required' or state['pending'] is not None:
        raise ValueError('Only a closed review-boundary run can be exported')
    if output.exists() or output.with_suffix('.tar.gz').exists():
        raise ValueError('Choose a new bundle/output path')
    output.mkdir(parents=True)
    shutil.copytree(run, output / 'experiment')
    shutil.copytree(ROOT / 'ROS1/build/cp5-v2-diagnosis-400069', output / 'diagnosis')
    shutil.copy2(ROOT / 'ROS1/build/critic-loss-preflight.json', output / 'critic-loss-preflight.json')
    files = {str(p.relative_to(output)): digest(p) for p in output.rglob('*') if p.is_file()}
    manifest = dict(version=1, original_run=str(run), parent_step=200019,
        purpose='read-only evidence; never resume the preserved experiment',
        files=files, parent_checkpoint_sha256=PARENT_SHA, parent_model_sha256=PARENT_MODEL_SHA)
    (output / 'transfer.json').write_text(json.dumps(manifest, indent=2) + '\n')
    verify(output)
    archive = output.with_suffix('.tar.gz')
    with tarfile.open(archive, 'w:gz') as stream:
        stream.add(output, arcname=output.name)
    archive.with_suffix(archive.suffix + '.sha256').write_text(digest(archive) + '  ' + archive.name + '\n')
    print(archive)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('export', 'verify'))
    parser.add_argument('path', type=Path)
    args = parser.parse_args()
    if args.mode == 'export':
        export(args.path.resolve())
    else:
        verify(args.path.resolve())
        print('Transfer hashes verified')
