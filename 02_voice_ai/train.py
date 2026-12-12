"""Train VoiceCmdNet from scratch on real Pi mic + multi-speaker TTS data (RTX 4060)."""

from __future__ import annotations

import argparse
import copy
import json
import math
import random
from pathlib import Path
from time import perf_counter

import numpy as np
import torch
from torch import nn
from torch.utils.data import DataLoader, Dataset

from audio_dsp import (
    COLORS,
    INTENTS,
    NUM_SAMPLES,
    SHAPES,
    load_wav_16k,
    pad_or_trim,
    waveform_to_logmel,
)
from model import VoiceCmdNet


class VoiceDataset(Dataset):
    def __init__(self, records: list[dict], noise_bank: list[np.ndarray], augment: bool = False):
        self.records = records
        self.noise_bank = noise_bank
        self.augment = augment

    def __len__(self) -> int:
        return len(self.records)

    def _augment_waveform(self, wav: np.ndarray, is_noise_cls: bool) -> np.ndarray:
        # 1. Random speed / pitch-coupled stretch (0.90x - 1.10x)
        if not is_noise_cls and random.random() < 0.6:
            rate = random.uniform(0.90, 1.10)
            new_len = max(1600, int(round(len(wav) / rate)))
            wav = np.interp(
                np.linspace(0.0, 1.0, new_len, endpoint=False),
                np.linspace(0.0, 1.0, len(wav), endpoint=False),
                wav,
            ).astype(np.float32)

        wav = pad_or_trim(wav, NUM_SAMPLES)

        # 2. Random time shift (+/- 0.45s) so model accepts speech anywhere in the 2.5s window
        if random.random() < 0.85:
            shift = random.randint(-7200, 7200)
            if shift > 0:
                wav = np.concatenate((np.zeros(shift, dtype=np.float32), wav[:-shift]))
            elif shift < 0:
                wav = np.concatenate((wav[-shift:], np.zeros(-shift, dtype=np.float32)))

        # 3. Random gain (simulates speaking near/far from Pi mic)
        if random.random() < 0.8:
            wav = wav * random.uniform(0.35, 1.6)

        # 4. Mix real Pi background/servo noise or synthetic motor hum
        if self.noise_bank and random.random() < 0.75:
            bg = random.choice(self.noise_bank)
            snr_scale = random.uniform(0.05, 0.35) if not is_noise_cls else random.uniform(0.6, 1.4)
            wav = wav + bg * snr_scale
        elif random.random() < 0.5:
            white = np.random.randn(NUM_SAMPLES).astype(np.float32) * random.uniform(0.002, 0.018)
            wav = wav + white

        return np.clip(wav, -1.0, 1.0)

    def _spec_augment(self, log_mel: np.ndarray) -> np.ndarray:
        # log_mel: (1, 64, 201)
        out = log_mel.copy()
        _, f_bins, t_steps = out.shape
        if random.random() < 0.65:
            fw = random.randint(2, 8)
            f0 = random.randint(0, f_bins - fw)
            out[:, f0:f0 + fw, :] = 0.0
        if random.random() < 0.65:
            tw = random.randint(6, 24)
            t0 = random.randint(0, t_steps - tw)
            out[:, :, t0:t0 + tw] = 0.0
        return out

    def __getitem__(self, idx: int):
        rec = self.records[idx]
        wav = rec["waveform"].copy()
        i_id = INTENTS.index(rec["intent"])
        s_id = SHAPES.index(rec["shape"])
        c_id = COLORS.index(rec["color"])

        if self.augment:
            wav = self._augment_waveform(wav, is_noise_cls=(rec["intent"] == "nhieu_nen"))
        log_mel = waveform_to_logmel(wav)
        if self.augment and rec["intent"] != "nhieu_nen":
            log_mel = self._spec_augment(log_mel)

        return (
            torch.from_numpy(log_mel),
            torch.tensor(i_id, dtype=torch.long),
            torch.tensor(s_id, dtype=torch.long),
            torch.tensor(c_id, dtype=torch.long),
        )


def expand_data_folders(data_dirs: list[Path]) -> list[Path]:
    """Accept either individual dataset folders (containing manifest.jsonl) or parent folders like `data/`."""
    resolved: list[Path] = []
    seen: set[Path] = set()
    for p in data_dirs:
        p = p.resolve()
        if (p / "manifest.jsonl").is_file():
            if p not in seen:
                seen.add(p)
                resolved.append(p)
        elif p.is_dir():
            for child in sorted(p.iterdir()):
                if child.is_dir() and (child / "manifest.jsonl").is_file() and child not in seen:
                    seen.add(child)
                    resolved.append(child)
    return resolved


def load_data_folders(folders: list[Path], real_oversample: int = 4, seed: int = 42):
    rng = random.Random(seed)
    all_records = []
    noise_bank = []

    folders = expand_data_folders(folders)
    print(f"Đang nạp {len(folders)} thư mục dữ liệu: {[f.name for f in folders]}", flush=True)

    for folder in folders:
        manifest = folder / "manifest.jsonl"
        clips_dir = folder / "clips"
        if not manifest.is_file():
            continue
        for line in manifest.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            row = json.loads(line)
            wav_path = clips_dir / row["file"]
            if not wav_path.is_file():
                continue
            wav = pad_or_trim(load_wav_16k(wav_path), NUM_SAMPLES)
            rec = {**row, "folder": row.get("folder", folder.name), "waveform": wav}
            all_records.append(rec)
            if row["text"] == "[background_noise]":
                noise_bank.append(wav)

    if not all_records:
        raise ValueError("Chưa có dữ liệu âm thanh nào! Hãy thu qua voice_recorder_app.py trước.")

    # Stratified train/valid split grouped by (folder, intent, shape, color) so every speaker is in both splits
    buckets: dict[tuple, list] = {}
    for rec in all_records:
        key = (rec.get("folder", rec.get("source", "real")), rec["intent"], rec["shape"], rec["color"])
        buckets.setdefault(key, []).append(rec)

    train_recs, valid_recs = [], []
    for items in buckets.values():
        rng.shuffle(items)
        n_val = max(1, int(round(len(items) * 0.15))) if len(items) >= 4 else (1 if len(items) >= 2 else 0)
        valid_recs.extend(items[:n_val])
        base_train = items[n_val:]
        for r in base_train:
            repeats = real_oversample if str(r.get("source", "")).startswith("real") else 1
            for _ in range(repeats):
                train_recs.append(r)

    # Also synthesize quiet room-hiss negative clips into train set so empty-room VAD stays rock solid
    for k in range(48):
        amp = 0.001 + 0.015 * (k / 48.0)
        hum = (np.random.randn(NUM_SAMPLES).astype(np.float32) * amp).clip(-1.0, 1.0)
        train_recs.append({
            "file": f"synth_silence_{k:02d}.wav",
            "source": "synth",
            "folder": "synth",
            "intent": "nhieu_nen",
            "shape": "none",
            "color": "none",
            "text": "[silence]",
            "waveform": hum,
        })

    return train_recs, valid_recs, noise_bank


@torch.inference_mode()
def evaluate(model: VoiceCmdNet, loader: DataLoader, device: torch.device):
    model.eval()
    total = 0
    correct_i = correct_s = correct_c = correct_full = 0
    noise_total = noise_false_trigger = 0
    per_intent_ok = {name: 0 for name in INTENTS}
    per_intent_tot = {name: 0 for name in INTENTS}

    for x, yi, ys, yc in loader:
        x = x.to(device)
        yi, ys, yc = yi.to(device), ys.to(device), yc.to(device)
        li, ls, lc, _ = model(x)
        pi = li.argmax(dim=-1)
        ps = ls.argmax(dim=-1)
        pc = lc.argmax(dim=-1)

        total += len(yi)
        correct_i += int((pi == yi).sum().item())
        correct_s += int((ps == ys).sum().item())
        correct_c += int((pc == yc).sum().item())
        exact = (pi == yi) & (ps == ys) & (pc == yc)
        correct_full += int(exact.sum().item())

        for gt_i, is_ok in zip(yi.tolist(), exact.tolist()):
            name = INTENTS[gt_i]
            per_intent_tot[name] += 1
            if is_ok:
                per_intent_ok[name] += 1

        is_noise = yi == 0  # 0 == "nhieu_nen"
        noise_total += int(is_noise.sum().item())
        noise_false_trigger += int((is_noise & (pi != 0)).sum().item())

    denom = max(1, total)
    by_intent = {
        name: round(per_intent_ok[name] / max(1, per_intent_tot[name]), 4)
        for name in INTENTS
        if per_intent_tot[name] > 0
    }
    return {
        "samples": total,
        "exact_match_acc": round(correct_full / denom, 4),
        "intent_acc": round(correct_i / denom, 4),
        "shape_acc": round(correct_s / denom, 4),
        "color_acc": round(correct_c / denom, 4),
        "noise_samples": noise_total,
        "noise_false_triggers": noise_false_trigger,
        "by_intent_exact_acc": by_intent,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dirs", type=Path, nargs="+", default=[Path("data")])
    parser.add_argument("--work-dir", type=Path, default=Path("runs/v1"))
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--oversample", type=int, default=4)
    parser.add_argument("--lr", type=float, default=2e-3)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()

    random.seed(args.seed)
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    args.work_dir.mkdir(parents=True, exist_ok=True)

    train_recs, valid_recs, noise_bank = load_data_folders(
        args.data_dirs, real_oversample=args.oversample, seed=args.seed
    )
    train_ds = VoiceDataset(train_recs, noise_bank, augment=True)
    valid_ds = VoiceDataset(valid_recs, [], augment=False)

    train_loader = DataLoader(train_ds, batch_size=args.batch_size, shuffle=True, drop_last=False)
    valid_loader = DataLoader(valid_ds, batch_size=args.batch_size, shuffle=False)

    model = VoiceCmdNet().to(device)
    ema = copy.deepcopy(model).eval()
    params = sum(p.numel() for p in model.parameters())
    print(
        f"Device: {device} | VoiceCmdNet params: {params:,} | train: {len(train_ds)} | valid: {len(valid_ds)} | noise_bank: {len(noise_bank)}",
        flush=True,
    )

    ce = nn.CrossEntropyLoss(label_smoothing=0.05)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-2)
    total_steps = max(1, len(train_loader) * args.epochs)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=total_steps, eta_min=args.lr * 0.02)

    best_acc = -1.0
    for epoch in range(1, args.epochs + 1):
        t0 = perf_counter()
        model.train()
        loss_sum = 0.0

        for x, yi, ys, yc in train_loader:
            x = x.to(device)
            yi, ys, yc = yi.to(device), ys.to(device), yc.to(device)
            optimizer.zero_grad(set_to_none=True)
            li, ls, lc, _ = model(x)
            loss = 1.5 * ce(li, yi) + 1.0 * ce(ls, ys) + 1.0 * ce(lc, yc)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 5.0)
            optimizer.step()
            scheduler.step()

            with torch.no_grad():
                msd = model.state_dict()
                for k, v in ema.state_dict().items():
                    if v.dtype.is_floating_point:
                        v.mul_(0.98).add_(msd[k].detach(), alpha=0.02)
                    else:
                        v.copy_(msd[k])
            loss_sum += float(loss.item())

        avg_loss = loss_sum / max(1, len(train_loader))
        dt = perf_counter() - t0
        if epoch % 5 == 0 or epoch == args.epochs:
            val = evaluate(ema, valid_loader, device)
            score = val["exact_match_acc"] - 0.05 * val["noise_false_triggers"]
            state = {
                "epoch": epoch,
                "val": val,
                "model": model.state_dict(),
                "ema": ema.state_dict(),
            }
            torch.save(state, str(args.work_dir / "last.pt"))
            if score >= best_acc:
                best_acc = score
                torch.save(state, str(args.work_dir / "best.pt"))
            print(
                f"Epoch {epoch:3d}/{args.epochs} ({dt:.1f}s) | loss={avg_loss:.4f} | exact_acc={val['exact_match_acc']:.4f} "
                f"(intent={val['intent_acc']:.3f} shape={val['shape_acc']:.3f} color={val['color_acc']:.3f}) | noise_fp={val['noise_false_triggers']}/{val['noise_samples']}",
                flush=True,
            )

    best = torch.load(str(args.work_dir / "best.pt"), map_location="cpu")
    (args.work_dir / "metrics.json").write_text(json.dumps(best["val"], indent=2), encoding="utf-8")
    print(f"Done! Best validation metrics: {json.dumps(best['val'])}", flush=True)


if __name__ == "__main__":
    main()
