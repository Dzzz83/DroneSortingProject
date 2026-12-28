"""Hides what the drone cannot see, exactly as the scene does: runs its VoxelVisibility.cs in a helper process.

The helper is compiled on first use into Training/results/visibility, with the .NET SDK that ships with Unity (set
UNITY to the editor executable, as for headless.sh) or any other named by DOTNET.
"""
import hashlib
import os
import struct
import subprocess
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SOURCES = [HERE / "Program.cs", ROOT / "Unity/Assets/Scripts/Sensors/VoxelVisibility.cs"]


def dotnet():
    if os.environ.get("DOTNET"):
        return Path(os.environ["DOTNET"])
    if not os.environ.get("UNITY"):
        raise RuntimeError("Set UNITY to the Unity editor executable, or DOTNET to dotnet.exe")
    unity = os.environ["UNITY"]
    if os.name == "nt" and unity[0] == "/" and unity[2] == "/":  # a Git Bash path
        unity = unity[1] + ":" + unity[2:]
    return Path(unity).parent / "Data/DotNetSdk/dotnet.exe"


def build():
    """The helper for the current sources, compiled if they changed."""
    digest = hashlib.sha256(b"".join(p.read_bytes() for p in SOURCES)).hexdigest()[:12]
    folder = ROOT / "Training/results/visibility" / digest
    target = folder / "visibility.dll"
    if target.exists():
        return target
    folder.mkdir(parents=True, exist_ok=True)
    home = dotnet().parent
    compiler = sorted(home.glob("sdk/*/Roslyn/bincore/csc.dll"))[-1]
    runtime = sorted(home.glob("shared/Microsoft.NETCore.App/*"))[-1]
    (folder / "visibility.runtimeconfig.json").write_text(
        '{"runtimeOptions":{"tfm":"net8.0","framework":{"name":"Microsoft.NETCore.App","version":"%s"},'
        '"configProperties":{"System.GC.Concurrent":false,"System.Runtime.TieredPGO":false}}}' % runtime.name)
    partial = folder / ("visibility.%d.dll" % os.getpid())
    references = ["-r:" + str(p) for p in runtime.glob("System*.dll") if "Native" not in p.name]
    subprocess.run([str(dotnet()), str(compiler), "-nologo", "-optimize+", "-langversion:latest", "-out:" + str(partial),
                    *references, *map(str, SOURCES)], check=True)
    partial.replace(target)
    return target


class Filter:
    def __init__(self):
        self.process = subprocess.Popen([str(dotnet()), str(build())], stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def __call__(self, position, low, states, indices, velocities):
        """Unseen cells become 0 (unknown); velocities keeps only the samples still seen."""
        pipe, count = self.process.stdin, states.size
        pipe.write(struct.pack("<3f7i", *position, *(int(v) for v in low), *states.shape, len(velocities)))
        pipe.write(states.tobytes())
        pipe.write(indices.astype("<u2").tobytes())
        pipe.flush()
        kept, = struct.unpack("<i", self.read(4))
        kept = struct.unpack("<%di" % kept, self.read(4 * kept))
        seen = np.frombuffer(self.read(count), np.uint8).reshape(states.shape)
        return seen, np.frombuffer(self.read(2 * count), "<u2").reshape(states.shape), [velocities[i] for i in kept]

    def read(self, size):
        data = self.process.stdout.read(size)
        if len(data) != size:
            raise RuntimeError("the visibility helper stopped")
        return data
