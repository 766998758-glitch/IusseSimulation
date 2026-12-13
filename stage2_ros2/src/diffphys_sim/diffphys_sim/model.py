"""Parameter-compatible copy of the author's Model (no CUDA simulator import)."""
import torch
from torch import nn


class Model(nn.Module):
    def __init__(self, dim_obs=10, dim_action=6):
        super().__init__()
        self.stem = nn.Sequential(
            nn.Conv2d(1, 32, 2, 2, bias=False), nn.LeakyReLU(0.05),
            nn.Conv2d(32, 64, 3, bias=False), nn.LeakyReLU(0.05),
            nn.Conv2d(64, 128, 3, bias=False), nn.LeakyReLU(0.05),
            nn.Flatten(), nn.Linear(128 * 2 * 4, 192, bias=False))
        self.v_proj = nn.Linear(dim_obs, 192)
        self.v_proj.weight.data.mul_(0.5)
        self.gru = nn.GRUCell(192, 192)
        self.fc = nn.Linear(192, dim_action, bias=False)
        self.fc.weight.data.mul_(0.01)
        self.act = nn.LeakyReLU(0.05)

    def forward(self, x, v, hx=None):
        x = self.act(self.stem(x) + self.v_proj(v))
        hx = self.gru(x, hx)
        return self.fc(self.act(hx)), None, hx
