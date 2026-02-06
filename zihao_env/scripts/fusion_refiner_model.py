#!/usr/bin/env python3
try:
    import torch
    import torch.nn as nn
    import torch.nn.functional as F
except Exception:
    torch = None
    nn = None
    F = None


if nn is None:
    class FusionRefinerNet(object):
        def __init__(self, *args, **kwargs):
            raise RuntimeError("PyTorch not installed")
else:
    class FusionRefinerNet(nn.Module):
        def __init__(self, in_channels=6):
            super().__init__()
            self.conv1 = nn.Conv2d(in_channels, 32, 3, padding=1)
            self.conv2 = nn.Conv2d(32, 32, 3, padding=1)
            self.conv3 = nn.Conv2d(32, 16, 3, padding=1)
            self.conv4 = nn.Conv2d(16, 1, 1)

        def forward(self, x):
            x = F.relu(self.conv1(x))
            x = F.relu(self.conv2(x))
            x = F.relu(self.conv3(x))
            x = torch.sigmoid(self.conv4(x))
            return x
