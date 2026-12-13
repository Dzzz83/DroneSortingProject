#!/usr/bin/env python3
"""Convert the published iPlanner checkpoint to ONNX for the ROS depth-mapping node.

Run with the detector virtual environment (it has PyTorch); the ROS node itself
only needs onnxruntime. The network definition below is copied from iPlanner
(https://github.com/leggedrobotics/iPlanner, MIT licence, (c) 2023 Fan Yang,
Robotic Systems Lab, ETH Zurich) so the checkpoint can be loaded without the
upstream repository.

The upstream file is a pickled PyTorch module. Unpickling can execute code, so
the script refuses any file whose SHA-256 differs from the published checkpoint
recorded in ROS1/models/iplanner/plannernet.sha256.
"""
import argparse
import hashlib
import inspect
import io
import pickle
import sys
import types
from pathlib import Path

import torch
import torch.nn as nn

EXPECTED_SHA256 = "685f16cde28d05249d50d24ed79ab4bdc94b3fbbcb99c8dbaed31039d11633b9"


def conv3x3(inp, out, stride=1):
    return nn.Conv2d(inp, out, kernel_size=3, stride=stride, padding=1, bias=False)


class BasicBlock(nn.Module):
    expansion = 1

    def __init__(self, inplanes, planes, stride=1, downsample=None, groups=1,
                 base_width=64, dilation=1, norm_layer=None):
        super().__init__()
        self.conv1 = conv3x3(inplanes, planes, stride)
        self.relu = nn.ReLU(inplace=True)
        self.conv2 = conv3x3(planes, planes)
        self.downsample = downsample
        self.stride = stride

    def forward(self, x):
        identity = x if self.downsample is None else self.downsample(x)
        out = self.conv2(self.relu(self.conv1(x)))
        return self.relu(out + identity)


class PerceptNet(nn.Module):
    def __init__(self, layers, block=BasicBlock, groups=1, width_per_group=64,
                 replace_stride_with_dilation=None, norm_layer=None):
        super().__init__()
        self._norm_layer = nn.BatchNorm2d
        self.inplanes, self.dilation, self.groups, self.base_width = 64, 1, groups, width_per_group
        self.conv1 = nn.Conv2d(3, 64, kernel_size=7, stride=2, padding=3, bias=False)
        self.relu = nn.ReLU(inplace=True)
        self.maxpool = nn.MaxPool2d(kernel_size=3, stride=2, padding=1)
        self.layer1 = self._make_layer(block, 64, layers[0])
        self.layer2 = self._make_layer(block, 128, layers[1], stride=2)
        self.layer3 = self._make_layer(block, 256, layers[2], stride=2)
        self.layer4 = self._make_layer(block, 512, layers[3], stride=2)

    def _make_layer(self, block, planes, blocks, stride=1):
        downsample = None
        if stride != 1 or self.inplanes != planes:
            downsample = nn.Sequential(nn.Conv2d(self.inplanes, planes, 1, stride, bias=False),
                                       nn.BatchNorm2d(planes))
        layers = [block(self.inplanes, planes, stride, downsample)]
        self.inplanes = planes
        layers += [block(planes, planes) for _ in range(1, blocks)]
        return nn.Sequential(*layers)

    def forward(self, x):
        x = self.maxpool(self.relu(self.conv1(x)))
        return self.layer4(self.layer3(self.layer2(self.layer1(x))))


class Decoder(nn.Module):
    def __init__(self, in_channels, goal_channels, k=5):
        super().__init__()
        self.k = k
        self.relu = nn.ReLU(inplace=True)
        self.fg = nn.Linear(3, goal_channels)
        self.sigmoid = nn.Sigmoid()
        self.conv1 = nn.Conv2d(in_channels + goal_channels, 512, kernel_size=5, stride=1, padding=1)
        self.conv2 = nn.Conv2d(512, 256, kernel_size=3, stride=1, padding=0)
        self.fc1 = nn.Linear(256 * 128, 1024)
        self.fc2 = nn.Linear(1024, 512)
        self.fc3 = nn.Linear(512, k * 3)
        self.frc1 = nn.Linear(1024, 128)
        self.frc2 = nn.Linear(128, 1)

    def forward(self, x, goal):
        goal = self.fg(goal[:, 0:3])
        goal = goal[:, :, None, None].expand(-1, -1, x.shape[2], x.shape[3])
        x = torch.cat((x, goal), dim=1)
        x = self.relu(self.conv2(self.relu(self.conv1(x))))
        f = self.relu(self.fc1(torch.flatten(x, 1)))
        keypoints = self.fc3(self.relu(self.fc2(f))).reshape(-1, self.k, 3)
        fear = self.sigmoid(self.frc2(self.relu(self.frc1(f))))
        return keypoints, fear


class PlannerNet(nn.Module):
    def __init__(self, encoder_channel=16, k=5):
        super().__init__()
        self.encoder = PerceptNet(layers=[2, 2, 2, 2])
        self.decoder = Decoder(512, encoder_channel, k)

    def forward(self, x, goal):
        return self.decoder(self.encoder(x), goal)


def load_checkpoint(path):
    data = Path(path).read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    if digest != EXPECTED_SHA256:
        sys.exit(f"Refusing {path}: SHA-256 {digest} is not the published iPlanner checkpoint.")
    # Map the upstream module names onto the classes above.
    for name in ("planner_net", "percept_net"):
        module = types.ModuleType(name)
        module.PlannerNet, module.PerceptNet, module.BasicBlock = PlannerNet, PerceptNet, BasicBlock
        module.Decoder = Decoder
        sys.modules[name] = module
    loaded = torch.load(io.BytesIO(data), map_location="cpu", weights_only=False)
    upstream = loaded[0] if isinstance(loaded, (tuple, list)) else loaded
    net = PlannerNet(encoder_channel=16, k=5)
    net.load_state_dict(upstream.state_dict())
    return net.eval()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("checkpoint", help="downloaded plannernet.pt")
    parser.add_argument("output", help="destination .onnx file")
    args = parser.parse_args()
    net = load_checkpoint(args.checkpoint)
    depth = torch.zeros(1, 3, 360, 640)
    goal = torch.tensor([[5.0, 0.0, 0.0]])
    options = {}
    if "dynamo" in inspect.signature(torch.onnx.export).parameters:
        options["dynamo"] = False  # TorchScript exporter; the default changed in newer PyTorch.
    torch.onnx.export(net, (depth, goal), args.output, input_names=["depth", "goal"],
                      output_names=["keypoints", "fear"], opset_version=17, **options)
    print(f"Wrote {args.output}")


if __name__ == "__main__":
    main()
