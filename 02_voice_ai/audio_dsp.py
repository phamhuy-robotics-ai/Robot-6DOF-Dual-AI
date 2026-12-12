"""Pure-NumPy 16 kHz audio DSP & command schema shared between Windows training and Pi 5.

Zero dependency on torchaudio/librosa so Raspberry Pi 5 only needs numpy + onnxruntime.
"""

from __future__ import annotations

import wave
from pathlib import Path
import numpy as np


SAMPLE_RATE = 16000
DURATION_SEC = 2.5
NUM_SAMPLES = int(round(SAMPLE_RATE * DURATION_SEC))  # 40,000 samples
N_FFT = 512
WIN_LENGTH = 400   # 25 ms
HOP_LENGTH = 160   # 10 ms -> 251 frames for 2.5s audio
NUM_FRAMES = 1 + NUM_SAMPLES // HOP_LENGTH
N_MELS = 64
FMIN = 80.0
FMAX = 7600.0

INTENTS = (
    "nhieu_nen",
    "gap_vat",
    "phan_loai",
    "dung_lai",
    "ve_goc",
    "sang_trai",
    "sang_phai",
    "nang_len",
    "ha_xuong",
    "vuon_ra",
    "thu_lai",
    "mo_kep",
    "dong_kep",
)
SHAPES = ("none", "chu_nhat", "tam_giac", "tru_tron", "vuong")
COLORS = ("none", "do", "vang", "xanh_la", "xanh_duong", "trang")

# Physical block inventory in the robot project
VALID_BLOCK_PAIRS = {
    "vuong": ("do", "trang"),
    "tam_giac": ("do", "trang"),
    "tru_tron": ("xanh_la", "trang"),
    "chu_nhat": ("do", "vang", "xanh_la", "xanh_duong"),
}

# Core recording prompts for microphone collection (27 prompts/round: 3 system + 8 direct motion + 14 pick + 2 negative)
RECORDING_PROMPTS = [
    # System intents (3)
    ("phan_loai", "none", "none", "Robot phân loại tất cả"),
    ("dung_lai", "none", "none", "Robot dừng lại"),
    ("ve_goc", "none", "none", "Robot về vị trí gốc"),
    # Direct 6-DOF robot motion intents (8)
    ("sang_trai", "none", "none", "Quay sang trái"),
    ("sang_phai", "none", "none", "Quay sang phải"),
    ("nang_len", "none", "none", "Nâng tay lên"),
    ("ha_xuong", "none", "none", "Hạ tay xuống"),
    ("vuon_ra", "none", "none", "Vươn ra trước"),
    ("thu_lai", "none", "none", "Thu tay lại"),
    ("mo_kep", "none", "none", "Mở kẹp ra"),
    ("dong_kep", "none", "none", "Đóng kẹp lại"),
    # Pick specific shape + color (10 exact physical inventory)
    ("gap_vat", "vuong", "do", "Gắp khối vuông màu đỏ"),
    ("gap_vat", "vuong", "trang", "Gắp khối vuông màu trắng"),
    ("gap_vat", "tam_giac", "do", "Gắp khối tam giác màu đỏ"),
    ("gap_vat", "tam_giac", "trang", "Gắp khối tam giác màu trắng"),
    ("gap_vat", "tru_tron", "xanh_la", "Gắp trụ tròn xanh lá"),
    ("gap_vat", "tru_tron", "trang", "Gắp trụ tròn màu trắng"),
    ("gap_vat", "chu_nhat", "do", "Gắp chữ nhật màu đỏ"),
    ("gap_vat", "chu_nhat", "vang", "Gắp chữ nhật màu vàng"),
    ("gap_vat", "chu_nhat", "xanh_la", "Gắp chữ nhật xanh lá"),
    ("gap_vat", "chu_nhat", "xanh_duong", "Gắp chữ nhật xanh dương"),
    # Short natural phrasings (4)
    ("gap_vat", "vuong", "do", "Lấy hình vuông đỏ"),
    ("gap_vat", "tru_tron", "xanh_la", "Lấy hình trụ xanh lá"),
    ("gap_vat", "chu_nhat", "xanh_duong", "Lấy khối chữ nhật xanh dương"),
    ("gap_vat", "tam_giac", "trang", "Lấy tam giác trắng"),
    # Out-of-domain speech (2 negative speech so casual talk doesn't trigger robot)
    ("nhieu_nen", "none", "none", "Một hai ba bốn năm sáu"),
    ("nhieu_nen", "none", "none", "Hôm nay thử nghiệm cánh tay máy"),
]


def _hz_to_mel(hz: np.ndarray | float) -> np.ndarray | float:
    return 2595.0 * np.log10(1.0 + np.asarray(hz) / 700.0)


def _mel_to_hz(mel: np.ndarray | float) -> np.ndarray | float:
    return 700.0 * (10.0 ** (np.asarray(mel) / 2595.0) - 1.0)


def build_mel_filterbank(
    sr: int = SAMPLE_RATE,
    n_fft: int = N_FFT,
    n_mels: int = N_MELS,
    fmin: float = FMIN,
    fmax: float = FMAX,
) -> np.ndarray:
    """Create (n_mels, n_fft // 2 + 1) triangular Mel filterbank in pure NumPy."""
    mels = np.linspace(_hz_to_mel(fmin), _hz_to_mel(fmax), n_mels + 2)
    hz = _mel_to_hz(mels)
    bins = np.floor((n_fft + 1) * hz / sr).astype(int)
    fb = np.zeros((n_mels, n_fft // 2 + 1), dtype=np.float32)
    for m in range(1, n_mels + 1):
        left, center, right = bins[m - 1], bins[m], bins[m + 1]
        if center == left:
            center = left + 1
        if right == center:
            right = center + 1
        for k in range(left, center):
            if 0 <= k < fb.shape[1]:
                fb[m - 1, k] = (k - left) / float(center - left)
        for k in range(center, right):
            if 0 <= k < fb.shape[1]:
                fb[m - 1, k] = (right - k) / float(right - center)
    return fb


_MEL_FB = build_mel_filterbank()
_WINDOW = np.hanning(WIN_LENGTH).astype(np.float32)


def pad_or_trim(waveform: np.ndarray, length: int = NUM_SAMPLES) -> np.ndarray:
    """Ensure 1D float32 waveform in [-1, 1] has exact length (32,000 samples)."""
    wav = np.asarray(waveform, dtype=np.float32).reshape(-1)
    if len(wav) == length:
        return wav
    if len(wav) > length:
        # Center-crop around highest-energy region if longer than 2s
        start = (len(wav) - length) // 2
        return wav[start:start + length]
    out = np.zeros(length, dtype=np.float32)
    out[:len(wav)] = wav
    return out


def waveform_to_logmel(waveform: np.ndarray) -> np.ndarray:
    """Convert 2.5s float32 waveform [-1, 1] -> (1, 64, 251) normalized Log-Mel spectrogram."""
    wav = pad_or_trim(waveform, NUM_SAMPLES)
    # Pre-emphasis filter boosts high-frequency Vietnamese consonants (s, x, tr, ch, th)
    wav = np.append(wav[0], wav[1:] - 0.97 * wav[:-1]).astype(np.float32)

    pad = N_FFT // 2
    padded = np.pad(wav, (pad, pad), mode="reflect")
    num_frames = 1 + (len(padded) - N_FFT) // HOP_LENGTH

    strides = (padded.strides[0] * HOP_LENGTH, padded.strides[0])
    frames = np.lib.stride_tricks.as_strided(
        padded, shape=(num_frames, WIN_LENGTH), strides=strides
    ).copy()
    frames *= _WINDOW[None, :]

    spec = np.fft.rfft(frames, n=N_FFT, axis=1)
    power = (spec.real ** 2 + spec.imag ** 2).astype(np.float32)
    mel = power @ _MEL_FB.T  # (T, 64)
    log_mel = np.log(np.maximum(mel, 1e-7)).T  # (64, 201)

    # Gain-invariant normalization with noise-floor clamp so quiet hiss stays flat
    mean = float(log_mel.mean())
    std = max(float(log_mel.std()), 0.6)
    norm = (log_mel - mean) / std
    return np.ascontiguousarray(norm[None, :, :], dtype=np.float32)


def save_wav_16k(path: Path, waveform: np.ndarray) -> None:
    """Save float32 [-1, 1] or int16 array as 16 kHz 16-bit mono WAV."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    arr = np.asarray(waveform)
    if arr.dtype != np.int16:
        arr = np.clip(arr * 32767.0, -32768, 32767).astype(np.int16)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(arr.tobytes())


def load_wav_16k(path: Path) -> np.ndarray:
    """Load 16-bit WAV file as float32 [-1, 1] mono 16 kHz."""
    with wave.open(str(path), "rb") as wf:
        ch = wf.getnchannels()
        sr = wf.getframerate()
        raw = wf.readframes(wf.getnframes())
    pcm = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
    if ch > 1:
        pcm = pcm.reshape(-1, ch).mean(axis=1)
    if sr != SAMPLE_RATE and len(pcm) > 1:
        new_len = int(round(len(pcm) * SAMPLE_RATE / float(sr)))
        pcm = np.interp(
            np.linspace(0.0, 1.0, new_len, endpoint=False),
            np.linspace(0.0, 1.0, len(pcm), endpoint=False),
            pcm,
        ).astype(np.float32)
    return pcm
