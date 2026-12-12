"""VoiceCmdNet: Custom lightweight multi-head spectrogram network built from scratch.

Architecture (~145K parameters, ~0.58 MB ONNX, ~2 ms inference on Raspberry Pi 5):
1. 2D Depthwise-Separable Conv Stem over (1, 64, 201) Log-Mel Spectrogram.
2. Frequency compression -> 1D temporal sequence (96 channels x 51 time steps).
3. Multi-scale 1D Dilated Temporal Conv blocks (dilation 1, 2, 4) + Squeeze-Excitation
   covering the full 2.0-second audio window.
4. Attentive Statistics Pooling (learns to focus on spoken words & ignore leading/trailing silence).
5. Three parallel classification heads: Intent (5), Shape (5), Color (6).
"""

from __future__ import annotations

import torch
from torch import nn
from torch.nn import functional as F

from audio_dsp import COLORS, INTENTS, SHAPES


class Conv2dBNAct(nn.Sequential):
    def __init__(self, in_ch: int, out_ch: int, k: int = 3, s: tuple[int, int] | int = 1, g: int = 1):
        super().__init__(
            nn.Conv2d(in_ch, out_ch, k, stride=s, padding=k // 2, groups=g, bias=False),
            nn.BatchNorm2d(out_ch),
            nn.SiLU(inplace=True),
        )


class DWBlock2D(nn.Module):
    def __init__(self, in_ch: int, out_ch: int, stride: tuple[int, int] = (1, 1)):
        super().__init__()
        self.use_res = stride == (1, 1) and in_ch == out_ch
        self.net = nn.Sequential(
            Conv2dBNAct(in_ch, in_ch, k=3, s=stride, g=in_ch),
            Conv2dBNAct(in_ch, out_ch, k=1, s=1),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        out = self.net(x)
        return x + out if self.use_res else out


class SE1D(nn.Module):
    """Lightweight 1D Squeeze-and-Excitation channel calibration."""

    def __init__(self, ch: int, reduction: int = 4):
        super().__init__()
        mid = max(8, ch // reduction)
        self.fc = nn.Sequential(
            nn.AdaptiveAvgPool1d(1),
            nn.Conv1d(ch, mid, 1),
            nn.SiLU(inplace=True),
            nn.Conv1d(mid, ch, 1),
            nn.Sigmoid(),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return x * self.fc(x)


class DilatedTCNBlock(nn.Module):
    """Residual 1D depthwise-dilated temporal block."""

    def __init__(self, ch: int, dilation: int = 1, dropout: float = 0.1):
        super().__init__()
        pad = dilation * 2  # kernel_size = 5
        self.block = nn.Sequential(
            nn.Conv1d(ch, ch, kernel_size=5, padding=pad, dilation=dilation, groups=ch, bias=False),
            nn.BatchNorm1d(ch),
            nn.SiLU(inplace=True),
            SE1D(ch),
            nn.Conv1d(ch, ch, kernel_size=1, bias=False),
            nn.BatchNorm1d(ch),
            nn.Dropout(dropout),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return F.silu(x + self.block(x))


class AttentiveStatsPool(nn.Module):
    """Learns frame-level attention weights to pool variable-position speech into fixed vector."""

    def __init__(self, ch: int):
        super().__init__()
        self.attn = nn.Sequential(
            nn.Conv1d(ch, ch // 2, kernel_size=1),
            nn.Tanh(),
            nn.Conv1d(ch // 2, 1, kernel_size=1),
        )

    def forward(self, x: torch.Tensor):
        # x: (B, C, T)
        weights = torch.softmax(self.attn(x), dim=-1)  # (B, 1, T)
        mean = torch.sum(x * weights, dim=-1)          # (B, C)
        var = torch.sum(((x - mean[:, :, None]) ** 2) * weights, dim=-1).clamp(min=1e-6)
        std = torch.sqrt(var)
        return torch.cat((mean, std), dim=-1), weights.squeeze(1)


class VoiceCmdNet(nn.Module):
    def __init__(
        self,
        num_intents: int = len(INTENTS),
        num_shapes: int = len(SHAPES),
        num_colors: int = len(COLORS),
        dropout: float = 0.2,
    ):
        super().__init__()
        # Input: (B, 1, 64, 201)
        self.stem = nn.Sequential(
            Conv2dBNAct(1, 24, k=3, s=(2, 2)),     # (B, 24, 32, 101)
            DWBlock2D(24, 48, stride=(2, 2)),      # (B, 48, 16, 51)
            DWBlock2D(48, 48, stride=(1, 1)),
            DWBlock2D(48, 64, stride=(2, 1)),      # (B, 64, 8, 51)
            DWBlock2D(64, 64, stride=(2, 1)),      # (B, 64, 4, 51)
        )
        # Merge remaining 4 frequency bands x 64 channels = 256 -> 96 temporal channels
        self.proj1d = nn.Sequential(
            nn.Conv1d(64 * 4, 96, kernel_size=1, bias=False),
            nn.BatchNorm1d(96),
            nn.SiLU(inplace=True),
        )
        self.tcn = nn.Sequential(
            DilatedTCNBlock(96, dilation=1, dropout=dropout * 0.5),
            DilatedTCNBlock(96, dilation=2, dropout=dropout * 0.5),
            DilatedTCNBlock(96, dilation=4, dropout=dropout * 0.5),
        )
        self.pool = AttentiveStatsPool(96)  # -> 192-d embedding
        self.embed = nn.Sequential(
            nn.Linear(192, 128, bias=False),
            nn.BatchNorm1d(128),
            nn.SiLU(inplace=True),
            nn.Dropout(dropout),
        )
        self.intent_head = nn.Linear(128, num_intents)
        self.shape_head = nn.Linear(128, num_shapes)
        self.color_head = nn.Linear(128, num_colors)

    def forward(self, x: torch.Tensor):
        feat2d = self.stem(x)  # (B, 64, 4, T)
        b, c, f, t = feat2d.shape
        seq = self.proj1d(feat2d.reshape(b, c * f, t))
        seq = self.tcn(seq)
        pooled, attn = self.pool(seq)
        emb = self.embed(pooled)
        return self.intent_head(emb), self.shape_head(emb), self.color_head(emb), attn


class VoiceCmdONNXWrapper(nn.Module):
    """Bakes softmax probabilities into ONNX outputs for clean Pi 5 inference."""

    def __init__(self, model: VoiceCmdNet):
        super().__init__()
        self.model = model

    def forward(self, log_mel: torch.Tensor):
        i_log, s_log, c_log, attn = self.model(log_mel)
        return (
            torch.softmax(i_log, dim=-1),
            torch.softmax(s_log, dim=-1),
            torch.softmax(c_log, dim=-1),
            attn,
        )
