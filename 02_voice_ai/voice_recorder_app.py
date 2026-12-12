"""GUI App thu thập 1.000 mẫu dữ liệu giọng nói cho VoiceCmdNet (Chạy được trên cả Raspberry Pi 5 & Windows).

Tính năng:
- Chọn nhanh 1 trong 9 folder chuẩn (tự nhớ tiến độ đã thu / tổng số file).
- Chữ câu cần đọc siêu to, dễ nhìn cho người đọc hộ.
- Vẽ dạng sóng âm (Waveform) + thanh đo độ lớn `peak` (OK / Quá nhỏ / Vỡ tiếng).
- Nút NGHE LẠI (Preview) ngay sau khi thu (`aplay` trên Pi 5, `winsound` trên Windows).
- Nút Thu tự động liên tiếp phần tiếng ồn nền / tiếng servo.
- Phím tắt tiện lợi: [Space] Thu âm | [P] Nghe lại | [Enter] Lưu & Tiếp | [R] Thu lại.

Chạy trên Raspberry Pi 5 (qua TigerVNC):
    python3 voice_recorder_app.py

Chạy trên Windows (test trước hoặc thu bằng Mic Laptop):
    python voice_recorder_app.py
"""

from __future__ import annotations

import json
import platform
import subprocess
import tempfile
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from pathlib import Path

import numpy as np

from audio_dsp import DURATION_SEC, NUM_SAMPLES, RECORDING_PROMPTS, SAMPLE_RATE, load_wav_16k, save_wav_16k


IS_WINDOWS = platform.system() == "Windows"

# 9 folder chuẩn theo kế hoạch 1.000 mẫu
FOLDER_PRESETS = [
    ("luot_1_ban_gan",   "Bạn — Gần 30cm, phòng yên",           5, 25, "Để im phòng (quạt / rè mic)"),
    ("luot_2_ban_xa_on", "Bạn — Xa 50-60cm, bật quạt/servo",    5, 35, "Cho 6 servo cánh tay quay (không nói)"),
    ("luot_3_ban_nhanh", "Bạn — Nói nhanh, tự nhiên",           5, 25, "Gõ bàn, đặt khối gỗ lạch cạch"),
    ("luot_4_nu_1",      "Bạn Nữ 1 — Đọc tự nhiên",             5, 20, "Bạn Nữ nói chuyện tự do ngoài lề"),
    ("luot_5_nu_2",      "Bạn Nữ 2 — Đọc tự nhiên",             5,  0, ""),
    ("luot_6_thay",      "Thầy — Đọc tự nhiên",                 5,  0, ""),
    ("luot_7_nam_1",     "Bạn Nam 1 — Đọc tự nhiên",            5, 20, "Bạn Nam nói chuyện tự do ngoài lề"),
    ("luot_8_nam_2",     "Bạn Nam 2 — Đọc tự nhiên",            5,  0, ""),
    ("luot_9_nam_3",     "Bạn Nam 3 — Đọc tự nhiên",            5, 20, "Tiếng ồn phòng đông / nói rì rầm"),
]


def list_microphones() -> list[tuple[str, str]]:
    """Return list of (device_id, label)."""
    if not IS_WINDOWS:
        try:
            res = subprocess.run(["arecord", "-l"], capture_output=True, text=True, check=True)
            import re
            found = []
            for line in res.stdout.splitlines():
                m = re.match(r"card\s+(\d+):\s*([^\[]+)\[([^\]]+)\],\s*device\s+(\d+):", line)
                if m:
                    cid, short_n, full_n, did = m.groups()
                    is_usb = "usb" in short_n.lower() or "usb" in full_n.lower()
                    found.append((is_usb, f"plughw:{cid},{did}", f"plughw:{cid},{did} — {full_n.strip()}"))
            found.sort(key=lambda x: x[0], reverse=True)
            if found:
                return [(d, lbl) for _, d, lbl in found]
        except Exception:
            pass
        return [("default", "default — ALSA Default Mic")]
    else:
        try:
            import sounddevice as sd
            # Re-initialize PortAudio so hot-plugged USB mics show up on "Làm mới Mic"
            try:
                sd._terminate()
                sd._initialize()
            except Exception:
                pass
            hostapis = sd.query_hostapis()
            ds_idx = next((i for i, h in enumerate(hostapis) if "DirectSound" in h["name"]), None)
            all_in = [
                (idx, d)
                for idx, d in enumerate(sd.query_devices())
                if d["max_input_channels"] > 0
            ]
            # Prefer DirectSound: full untruncated names, clean device list, native 16 kHz support
            filtered = [(idx, d) for idx, d in all_in if ds_idx is not None and d["hostapi"] == ds_idx]
            if not filtered:
                filtered = all_in

            ranked = []
            for idx, d in filtered:
                name = d["name"]
                low = name.lower()
                is_usb = any(k in low for k in ("usb", "headset", "external", "condenser", "boya", "fifine", "maono", "rode", "shure"))
                is_generic = any(k in low for k in ("primary sound", "sound mapper"))
                # Priority: 2 = USB/external mic, 1 = built-in mic, 0 = Windows generic mapper
                prio = 2 if is_usb else (0 if is_generic else 1)
                tag = "★ [USB] " if is_usb else ""
                ranked.append((prio, str(idx), f"{tag}[{idx}] {name}"))

            ranked.sort(key=lambda x: x[0], reverse=True)
            if ranked:
                return [(dev_id, lbl) for _, dev_id, lbl in ranked]
        except Exception:
            pass
        return [("default", "Windows Default Mic (cần: pip install sounddevice)")]


def record_audio(device_id: str, seconds: float = DURATION_SEC) -> np.ndarray:
    """Record 16 kHz mono float32 waveform in [-1, 1]."""
    n_samples = int(round(SAMPLE_RATE * seconds))
    if not IS_WINDOWS:
        n_bytes = n_samples * 2
        cmd = [
            "arecord", "-q", "-D", device_id,
            "-f", "S16_LE", "-r", str(SAMPLE_RATE), "-c", "1", "-t", "raw",
        ]
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            raw = b""
            while len(raw) < n_bytes:
                chunk = proc.stdout.read(n_bytes - len(raw))
                if not chunk:
                    break
                raw += chunk
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                proc.kill()
        if len(raw) < n_bytes:
            err = proc.stderr.read().decode("utf-8", errors="ignore")
            raise RuntimeError(f"Lỗi ghi âm ALSA ({device_id}): {err}")
        return np.frombuffer(raw[:n_bytes], dtype=np.int16).astype(np.float32) / 32768.0
    else:
        import sounddevice as sd

        def _try_rec(dev_idx):
            try:
                data = sd.rec(n_samples, samplerate=SAMPLE_RATE, channels=1, dtype="float32", device=dev_idx)
                sd.wait()
                return data.reshape(-1)
            except Exception:
                info = sd.query_devices(dev_idx, "input")
                native_sr = int(round(info["default_samplerate"]))
                native_n = int(round(native_sr * seconds))
                data = sd.rec(native_n, samplerate=native_sr, channels=1, dtype="float32", device=dev_idx)
                sd.wait()
                raw = data.reshape(-1)
                return np.interp(
                    np.linspace(0.0, 1.0, n_samples, endpoint=False),
                    np.linspace(0.0, 1.0, len(raw), endpoint=False),
                    raw,
                ).astype(np.float32)

        dev = None if device_id == "default" else int(device_id)
        target_name = ""
        try:
            if dev is not None:
                target_name = sd.query_devices(dev)["name"].lower()
        except Exception:
            pass

        try:
            return _try_rec(dev)
        except Exception as first_err:
            # Recover automatically from Windows DirectSound stale handle (-2005401480) after USB glitch/sleep
            try:
                sd._terminate()
                sd._initialize()
            except Exception:
                pass
            candidates = []
            for idx, d in enumerate(sd.query_devices()):
                if d["max_input_channels"] <= 0:
                    continue
                low = d["name"].lower()
                if target_name and (target_name[:18] in low or low[:18] in target_name):
                    candidates.append(idx)
            if dev is not None and dev not in candidates:
                candidates.append(dev)
            candidates.append(None)
            last_err = first_err
            for cand in candidates:
                try:
                    return _try_rec(cand)
                except Exception as exc:
                    last_err = exc
            raise last_err


def play_audio(waveform: np.ndarray) -> None:
    """Play waveform back for instant preview."""
    tmp_path = Path(tempfile.gettempdir()) / "voice_cmd_preview.wav"
    save_wav_16k(tmp_path, waveform)
    if not IS_WINDOWS:
        subprocess.run(["aplay", "-q", str(tmp_path)], check=False)
    else:
        import winsound
        winsound.PlaySound(str(tmp_path), winsound.SND_FILENAME)


TOTAL_TARGET_FILES = sum(p[2] * len(RECORDING_PROMPTS) + p[3] for p in FOLDER_PRESETS)


class VoiceRecorderApp:
    def __init__(self, root: tk.Tk, base_data_dir: Path):
        self.root = root
        self.base_data_dir = base_data_dir
        self.base_data_dir.mkdir(parents=True, exist_ok=True)

        self.root.title(f"VoiceCmdNet — App Thu Thập {TOTAL_TARGET_FILES:,} Mẫu Giọng Nói")
        self.root.geometry("920x680")
        self.root.minsize(820, 620)
        self.root.configure(bg="#0F172A")

        self.mics: list[tuple[str, str]] = []
        self.tasks: list[dict] = []
        self.existing_files: set[str] = set()
        self.current_idx: int = 0
        self.current_wav: np.ndarray | None = None
        self.busy = False
        self.auto_noise_stop = False

        self._build_ui()
        self._refresh_mics()
        self._load_folder(0)
        self._bind_keys()

    def _build_ui(self):
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure("TCombobox", fieldbackground="#1E293B", background="#334155", foreground="#F8FAFC")
        style.configure("Green.Horizontal.TProgressbar", troughcolor="#1E293B", background="#22C55E", thickness=14)
        style.configure("Red.Horizontal.TProgressbar", troughcolor="#1E293B", background="#EF4444", thickness=10)

        # Top header bar
        top = tk.Frame(self.root, bg="#1E293B", padx=16, pady=12)
        top.pack(fill=tk.X)

        tk.Label(
            top, text=f"VOICE DATA COLLECTOR — {TOTAL_TARGET_FILES:,} MẪU ({len(RECORDING_PROMPTS)} CÂU)",
            font=("Segoe UI", 14, "bold"), bg="#1E293B", fg="#38BDF8",
        ).pack(side=tk.LEFT)

        self.total_lbl = tk.Label(
            top, text=f"Tổng toàn bộ data/: 0 / {TOTAL_TARGET_FILES} file",
            font=("Segoe UI", 11, "bold"), bg="#1E293B", fg="#4ADE80",
        )
        self.total_lbl.pack(side=tk.RIGHT)

        # Config row: Folder preset + Mic selector
        cfg = tk.Frame(self.root, bg="#0F172A", padx=16, pady=10)
        cfg.pack(fill=tk.X)

        # Folder selector
        tk.Label(cfg, text="Folder lượt thu:", font=("Segoe UI", 10, "bold"), bg="#0F172A", fg="#CBD5E1").grid(row=0, column=0, sticky="w")
        preset_labels = [f"{p[0]}  ({p[1]} — {p[2]*len(RECORDING_PROMPTS) + p[3]} file)" for p in FOLDER_PRESETS]
        self.folder_var = tk.StringVar(value=preset_labels[0])
        self.folder_cb = ttk.Combobox(cfg, textvariable=self.folder_var, values=preset_labels, state="readonly", width=56, font=("Segoe UI", 10))
        self.folder_cb.grid(row=0, column=1, padx=8, sticky="w")
        self.folder_cb.bind("<<ComboboxSelected>>", lambda _e: self._load_folder(self.folder_cb.current()))

        # Mic selector
        tk.Label(cfg, text="Micro thu âm:", font=("Segoe UI", 10, "bold"), bg="#0F172A", fg="#CBD5E1").grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.mic_var = tk.StringVar()
        self.mic_cb = ttk.Combobox(cfg, textvariable=self.mic_var, state="readonly", width=56, font=("Segoe UI", 10))
        self.mic_cb.grid(row=1, column=1, padx=8, pady=(8, 0), sticky="w")

        tk.Button(
            cfg, text="Làm mới Mic", command=self._refresh_mics,
            bg="#334155", fg="#F8FAFC", activebackground="#475569", relief=tk.FLAT, padx=10, pady=4, font=("Segoe UI", 9, "bold"),
        ).grid(row=1, column=2, padx=4, pady=(8, 0))

        tk.Button(
            cfg, text="Test Mic (1.5s)", command=self._test_mic,
            bg="#0284C7", fg="#FFFFFF", activebackground="#0369A1", relief=tk.FLAT, padx=10, pady=4, font=("Segoe UI", 9, "bold"),
        ).grid(row=1, column=3, padx=4, pady=(8, 0))

        # Folder progress bar
        prog_fr = tk.Frame(self.root, bg="#0F172A", padx=16, pady=4)
        prog_fr.pack(fill=tk.X)
        self.folder_prog_lbl = tk.Label(prog_fr, text="", font=("Segoe UI", 10, "bold"), bg="#0F172A", fg="#E2E8F0")
        self.folder_prog_lbl.pack(anchor="w")
        self.folder_prog = ttk.Progressbar(prog_fr, style="Green.Horizontal.TProgressbar", maximum=100, value=0)
        self.folder_prog.pack(fill=tk.X, pady=(4, 0))

        # Main Prompt Card
        card = tk.Frame(self.root, bg="#1E293B", padx=24, pady=20, highlightbackground="#334155", highlightthickness=1)
        card.pack(fill=tk.BOTH, expand=True, padx=16, pady=12)

        self.badge_lbl = tk.Label(
            card, text="LƯỢT 1/5 • CÂU 1/19",
            font=("Segoe UI", 11, "bold"), bg="#0EA5E9", fg="#FFFFFF", padx=12, pady=4,
        )
        self.badge_lbl.pack(anchor="w")

        self.prompt_lbl = tk.Label(
            card, text="Robot phân loại tất cả",
            font=("Segoe UI", 26, "bold"), bg="#1E293B", fg="#FFFFFF", wraplength=820, justify=tk.CENTER,
        )
        self.prompt_lbl.pack(pady=(22, 8))

        self.hint_lbl = tk.Label(
            card, text=f"Nhấn [Space] hoặc nút Thu âm rồi đọc rõ trong {DURATION_SEC:.1f} giây",
            font=("Segoe UI", 11), bg="#1E293B", fg="#94A3B8",
        )
        self.hint_lbl.pack(pady=(0, 14))

        # Recording countdown progress bar
        self.rec_prog = ttk.Progressbar(card, style="Red.Horizontal.TProgressbar", maximum=100, value=0)
        self.rec_prog.pack(fill=tk.X, padx=40, pady=(0, 10))

        # Waveform Canvas
        self.canvas = tk.Canvas(card, height=110, bg="#0F172A", highlightthickness=1, highlightbackground="#334155")
        self.canvas.pack(fill=tk.X, padx=10, pady=(4, 6))

        self.level_lbl = tk.Label(
            card, text=f"Chưa có bản thu nháp — Hãy nhấn [Space] để thu {DURATION_SEC:.1f} giây",
            font=("Consolas", 10, "bold"), bg="#1E293B", fg="#CBD5E1",
        )
        self.level_lbl.pack(pady=(2, 0))

        # Action Buttons Row
        btns = tk.Frame(self.root, bg="#0F172A", padx=16, pady=8)
        btns.pack(fill=tk.X)

        self.btn_rec = tk.Button(
            btns, text=f"● THU ÂM {DURATION_SEC:.1f}s  [Space]", command=self._on_record,
            bg="#DC2626", fg="#FFFFFF", activebackground="#B91C1C",
            font=("Segoe UI", 11, "bold"), relief=tk.FLAT, padx=16, pady=10,
        )
        self.btn_rec.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_play = tk.Button(
            btns, text="▶ NGHE LẠI  [P]", command=self._on_play,
            bg="#2563EB", fg="#FFFFFF", activebackground="#1D4ED8",
            font=("Segoe UI", 11, "bold"), relief=tk.FLAT, padx=16, pady=10, state=tk.DISABLED,
        )
        self.btn_play.pack(side=tk.LEFT, padx=6)

        self.btn_save = tk.Button(
            btns, text="✔ LƯU & CÂU TIẾP  [Enter]", command=self._on_save_next,
            bg="#16A34A", fg="#FFFFFF", activebackground="#15803D",
            font=("Segoe UI", 11, "bold"), relief=tk.FLAT, padx=16, pady=10, state=tk.DISABLED,
        )
        self.btn_save.pack(side=tk.LEFT, padx=6)

        self.btn_retry = tk.Button(
            btns, text="↺ THU LẠI  [R]", command=self._on_retry,
            bg="#475569", fg="#FFFFFF", activebackground="#334155",
            font=("Segoe UI", 10, "bold"), relief=tk.FLAT, padx=12, pady=10, state=tk.DISABLED,
        )
        self.btn_retry.pack(side=tk.LEFT, padx=6)

        # Secondary navigation & batch noise row
        sub_btns = tk.Frame(self.root, bg="#0F172A", padx=16)
        sub_btns.pack(fill=tk.X, pady=(0, 12))

        tk.Button(
            sub_btns, text="◀ Câu trước", command=self._on_prev,
            bg="#1E293B", fg="#CBD5E1", activebackground="#334155",
            font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=10, pady=6,
        ).pack(side=tk.LEFT, padx=(0, 6))

        tk.Button(
            sub_btns, text="Bỏ qua câu này ▶", command=self._on_skip,
            bg="#1E293B", fg="#CBD5E1", activebackground="#334155",
            font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=10, pady=6,
        ).pack(side=tk.LEFT, padx=6)

        tk.Button(
            sub_btns, text="🗑 Thu lại folder này", command=self._on_reset_folder,
            bg="#7F1D1D", fg="#FEE2E2", activebackground="#991B1B",
            font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=10, pady=6,
        ).pack(side=tk.LEFT, padx=6)

        self.btn_auto_noise = tk.Button(
            sub_btns, text="⚡ Tự động thu hết phần tiếng ồn nền", command=self._on_auto_noise,
            bg="#D97706", fg="#FFFFFF", activebackground="#B45309",
            font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=12, pady=6,
        )
        self.btn_auto_noise.pack(side=tk.RIGHT)

    def _bind_keys(self):
        self.root.bind("<space>", lambda _e: self._on_record())
        self.root.bind("<Return>", lambda _e: self._on_save_next())
        self.root.bind("p", lambda _e: self._on_play())
        self.root.bind("P", lambda _e: self._on_play())
        self.root.bind("r", lambda _e: self._on_retry())
        self.root.bind("R", lambda _e: self._on_retry())

    def _selected_device(self) -> str:
        idx = self.mic_cb.current()
        if 0 <= idx < len(self.mics):
            return self.mics[idx][0]
        return "default"

    def _refresh_mics(self):
        self.mics = list_microphones()
        labels = [lbl for _, lbl in self.mics]
        self.mic_cb["values"] = labels
        if labels:
            self.mic_cb.current(0)

    def _count_total_files(self) -> int:
        total = 0
        for name, _, _, _, _ in FOLDER_PRESETS:
            folder_dir = self.base_data_dir / name
            m = folder_dir / "manifest.jsonl"
            clips_dir = folder_dir / "clips"
            if m.is_file():
                seen = set()
                for line in m.read_text(encoding="utf-8").splitlines():
                    if line.strip():
                        fname = json.loads(line)["file"]
                        if (clips_dir / fname).is_file():
                            seen.add(fname)
                total += len(seen)
        return total

    def _load_folder(self, preset_idx: int):
        if self.busy:
            return
        name, desc, repeats, noise_n, noise_hint = FOLDER_PRESETS[preset_idx]
        self.current_preset = FOLDER_PRESETS[preset_idx]
        self.out_dir = self.base_data_dir / name
        self.clips_dir = self.out_dir / "clips"
        self.clips_dir.mkdir(parents=True, exist_ok=True)
        self.manifest_path = self.out_dir / "manifest.jsonl"

        self.existing_files = set()
        if self.manifest_path.is_file():
            valid_rows = []
            dirty = False
            for line in self.manifest_path.read_text(encoding="utf-8").splitlines():
                if line.strip():
                    item = json.loads(line)
                    if (self.clips_dir / item["file"]).is_file():
                        self.existing_files.add(item["file"])
                        valid_rows.append(item)
                    else:
                        dirty = True
            if dirty:
                if valid_rows:
                    self.manifest_path.write_text(
                        "\n".join(json.dumps(r, ensure_ascii=False) for r in valid_rows) + "\n",
                        encoding="utf-8",
                    )
                else:
                    self.manifest_path.unlink(missing_ok=True)

        # Build ordered task list: noise clips first, then 5 repeats x 19 prompts
        self.tasks = []
        for i in range(noise_n):
            self.tasks.append({
                "kind": "noise",
                "file": f"noise_{i:03d}.wav",
                "intent": "nhieu_nen",
                "shape": "none",
                "color": "none",
                "text": "[background_noise]",
                "display": f"[TIẾNG ỒN NỀN {i + 1}/{noise_n}]\n{noise_hint}",
                "badge": f"NHIỄU NỀN {i + 1}/{noise_n}",
            })
        for take in range(1, repeats + 1):
            for p_idx, (intent, shape, color, text) in enumerate(RECORDING_PROMPTS):
                self.tasks.append({
                    "kind": "cmd",
                    "file": f"cmd_t{take:02d}_p{p_idx:02d}_{intent}_{shape}_{color}.wav",
                    "intent": intent,
                    "shape": shape,
                    "color": color,
                    "text": text,
                    "display": f"\"{text}\"",
                    "badge": f"LƯỢT {take}/{repeats}  •  CÂU {p_idx + 1}/{len(RECORDING_PROMPTS)}",
                })

        # Jump to first unfinished task
        self.current_idx = 0
        for idx, t in enumerate(self.tasks):
            if t["file"] not in self.existing_files:
                self.current_idx = idx
                break
        self.current_wav = None
        self._update_view()

    def _update_view(self):
        total_all = self._count_total_files()
        self.total_lbl.config(text=f"Tổng toàn bộ data/: {total_all} / {TOTAL_TARGET_FILES} file")

        done_in_folder = sum(1 for t in self.tasks if t["file"] in self.existing_files)
        n_tasks = max(1, len(self.tasks))
        self.folder_prog["value"] = 100.0 * done_in_folder / n_tasks
        self.folder_prog_lbl.config(
            text=f"Folder `{self.current_preset[0]}` ({self.current_preset[1]}): Đã lưu {done_in_folder} / {len(self.tasks)} file"
        )

        # Show/hide auto-noise button
        pending_noise = sum(1 for t in self.tasks if t["kind"] == "noise" and t["file"] not in self.existing_files)
        if pending_noise > 0:
            self.btn_auto_noise.config(state=tk.NORMAL, text=f"⚡ Thu tự động {pending_noise} đoạn tiếng ồn nền")
        else:
            self.btn_auto_noise.config(state=tk.DISABLED, text="✔ Đã thu xong phần tiếng ồn nền")

        if done_in_folder >= len(self.tasks) and self.current_wav is None:
            self.badge_lbl.config(text="HOÀN THÀNH FOLDER NÀY!", bg="#16A34A")
            self.prompt_lbl.config(text=f"🎉 Đã thu đủ {len(self.tasks)}/{len(self.tasks)} file!\nHãy chọn folder tiếp theo ở phía trên.")
            self.hint_lbl.config(text="Bạn vẫn có thể nhấn '◀ Câu trước' để nghe lại hoặc thu đè bất kỳ câu nào.")
            self._draw_waveform(None)
            self._set_buttons(has_draft=False)
            return

        task = self.tasks[self.current_idx]
        already = task["file"] in self.existing_files
        badge_bg = "#D97706" if task["kind"] == "noise" else ("#16A34A" if already else "#0EA5E9")
        status_tag = "  (ĐÃ LƯU)" if already else ""
        self.badge_lbl.config(text=task["badge"] + status_tag, bg=badge_bg)
        self.prompt_lbl.config(text=task["display"])

        if task["kind"] == "noise":
            self.hint_lbl.config(text="Giữ im lặng / tạo đúng tiếng ồn mục tiêu, hoặc bấm nút '⚡ Thu tự động' bên dưới")
        else:
            self.hint_lbl.config(text=f"Nhấn [Space] để thu {DURATION_SEC:.1f}s  →  [P] Nghe lại  →  [Enter] Lưu & sang câu tiếp")

        # If already saved and no draft, load saved file for preview
        if self.current_wav is None and already and (self.clips_dir / task["file"]).is_file():
            saved = load_wav_16k(self.clips_dir / task["file"])
            self._draw_waveform(saved, is_saved=True)
            self.btn_play.config(state=tk.NORMAL)
            self.btn_save.config(state=tk.DISABLED)
            self.btn_retry.config(state=tk.DISABLED)
        else:
            self._draw_waveform(self.current_wav, is_saved=False)
            self._set_buttons(has_draft=(self.current_wav is not None))

    def _set_buttons(self, has_draft: bool):
        st_rec = tk.DISABLED if self.busy else tk.NORMAL
        self.btn_rec.config(state=st_rec)
        self.btn_play.config(state=tk.NORMAL if (has_draft and not self.busy) else tk.DISABLED)
        self.btn_save.config(state=tk.NORMAL if (has_draft and not self.busy) else tk.DISABLED)
        self.btn_retry.config(state=tk.NORMAL if (has_draft and not self.busy) else tk.DISABLED)

    def _draw_waveform(self, wav: np.ndarray | None, is_saved: bool = False):
        self.canvas.delete("all")
        self.canvas.update_idletasks()
        w = max(400, self.canvas.winfo_width())
        h = max(80, self.canvas.winfo_height())
        mid = h // 2
        self.canvas.create_line(0, mid, w, mid, fill="#334155", dash=(3, 3))

        if wav is None or len(wav) == 0:
            self.level_lbl.config(text=f"Chưa có bản thu nháp — Nhấn [Space] để bắt đầu thu {DURATION_SEC:.1f} giây", fg="#94A3B8")
            return

        peak = float(np.max(np.abs(wav)))
        rms = float(np.sqrt(np.mean(wav ** 2)))

        # Downsample waveform to canvas width for crisp bar plot
        bins = max(100, min(w // 2, 400))
        step = max(1, len(wav) // bins)
        color = "#4ADE80" if peak < 0.95 else "#F87171"
        if peak < 0.04:
            color = "#FACC15"

        dx = w / float(bins)
        for i in range(bins):
            seg = wav[i * step:(i + 1) * step]
            if len(seg) == 0:
                continue
            amp = float(np.max(np.abs(seg)))
            bh = max(1, int(amp * (mid - 6)))
            x = int(i * dx)
            self.canvas.create_line(x, mid - bh, x, mid + bh, fill=color, width=1)

        if peak >= 0.96:
            verdict, fg = "BỊ VỠ TIẾNG (đứng xa mic hơn chút!)", "#F87171"
        elif peak < 0.04:
            verdict, fg = "ÂM LƯỢNG NHỎ (nói to hơn hoặc mở alsamixer)", "#FACC15"
        else:
            verdict, fg = "ÂM LƯỢNG TỐT ✔", "#4ADE80"

        prefix = "[File đã lưu] " if is_saved else "[Bản nháp vừa thu] "
        self.level_lbl.config(text=f"{prefix}peak={peak:.2f} | rms={rms:.3f}  →  {verdict}", fg=fg)

    def _animate_rec_bar(self, seconds: float):
        steps = 25
        for i in range(1, steps + 1):
            if not self.busy:
                break
            self.root.after(0, lambda v=100.0 * i / steps: self.rec_prog.configure(value=v))
            time.sleep(seconds / steps)
        self.root.after(0, lambda: self.rec_prog.configure(value=0))

    def _test_mic(self):
        if self.busy:
            return
        self.busy = True
        self._set_buttons(False)
        dev = self._selected_device()
        self.level_lbl.config(text=">>> ĐANG TEST MIC 1.5 GIÂY — HÃY NÓI 'ALO MỘT HAI BA' <<<", fg="#38BDF8")

        def worker():
            try:
                threading.Thread(target=self._animate_rec_bar, args=(1.5,), daemon=True).start()
                wav = record_audio(dev, 1.5)
                self.root.after(0, lambda: self._draw_waveform(wav, is_saved=False))
                play_audio(wav)
            except Exception as exc:
                self.root.after(0, lambda e=exc: messagebox.showerror("Lỗi Micro", str(e)))
            finally:
                self.busy = False
                self.root.after(0, self._update_view)

        threading.Thread(target=worker, daemon=True).start()

    def _on_record(self):
        if self.busy or not self.tasks:
            return
        self.busy = True
        self._set_buttons(False)
        dev = self._selected_device()
        self.level_lbl.config(text=f">>> ĐANG THU ÂM ({DURATION_SEC:.1f} GIÂY)... HÃY NÓI NGAY! <<<", fg="#F87171")

        def worker():
            try:
                threading.Thread(target=self._animate_rec_bar, args=(DURATION_SEC,), daemon=True).start()
                wav = record_audio(dev, DURATION_SEC)
                self.current_wav = wav
            except Exception as exc:
                self.root.after(0, lambda e=exc: messagebox.showerror("Lỗi Thu Âm", str(e)))
            finally:
                self.busy = False
                self.root.after(0, self._update_view)

        threading.Thread(target=worker, daemon=True).start()

    def _on_play(self):
        if self.busy:
            return
        wav = self.current_wav
        if wav is None and self.tasks:
            p = self.clips_dir / self.tasks[self.current_idx]["file"]
            if p.is_file():
                wav = load_wav_16k(p)
        if wav is None:
            return
        self.busy = True
        self._set_buttons(self.current_wav is not None)
        self.level_lbl.config(text="🔊 Đang phát lại bản thu (Preview)...", fg="#60A5FA")

        def worker():
            try:
                play_audio(wav)
            except Exception as exc:
                self.root.after(0, lambda e=exc: messagebox.showerror("Lỗi phát âm thanh", str(e)))
            finally:
                self.busy = False
                self.root.after(0, self._update_view)

        threading.Thread(target=worker, daemon=True).start()

    def _save_task_wav(self, task: dict, wav: np.ndarray):
        save_wav_16k(self.clips_dir / task["file"], wav)
        row = {
            "file": task["file"],
            "source": "real_pi" if not IS_WINDOWS else "real_laptop",
            "folder": self.current_preset[0],
            "intent": task["intent"],
            "shape": task["shape"],
            "color": task["color"],
            "text": task["text"],
        }
        # Rewrite manifest without duplicate entries if overwriting an old clip
        rows = {}
        if self.manifest_path.is_file():
            for line in self.manifest_path.read_text(encoding="utf-8").splitlines():
                if line.strip():
                    item = json.loads(line)
                    rows[item["file"]] = item
        rows[row["file"]] = row
        self.manifest_path.write_text(
            "\n".join(json.dumps(r, ensure_ascii=False) for r in rows.values()) + "\n",
            encoding="utf-8",
        )
        self.existing_files.add(task["file"])

    def _on_save_next(self):
        if self.busy or self.current_wav is None or not self.tasks:
            return
        task = self.tasks[self.current_idx]
        self._save_task_wav(task, self.current_wav)
        self.current_wav = None

        # Advance to next unfinished task
        next_idx = self.current_idx
        for idx in range(self.current_idx + 1, len(self.tasks)):
            if self.tasks[idx]["file"] not in self.existing_files:
                next_idx = idx
                break
        else:
            for idx in range(len(self.tasks)):
                if self.tasks[idx]["file"] not in self.existing_files:
                    next_idx = idx
                    break
        self.current_idx = next_idx
        self._update_view()

    def _on_retry(self):
        if self.busy:
            return
        self.current_wav = None
        self._on_record()

    def _on_prev(self):
        if self.busy or not self.tasks:
            return
        self.current_wav = None
        self.current_idx = max(0, self.current_idx - 1)
        self._update_view()

    def _on_skip(self):
        if self.busy or not self.tasks:
            return
        self.current_wav = None
        self.current_idx = min(len(self.tasks) - 1, self.current_idx + 1)
        self._update_view()

    def _on_reset_folder(self):
        if self.busy:
            return
        fname = self.current_preset[0]
        if not messagebox.askyesno(
            "Thu lại folder từ đầu",
            f"Bạn có chắc muốn XÓA hết file đã thu trong folder `{fname}` để thu lại từ đầu không?",
        ):
            return
        if self.clips_dir.is_dir():
            for wav_file in self.clips_dir.glob("*.wav"):
                wav_file.unlink(missing_ok=True)
        if self.manifest_path.is_file():
            self.manifest_path.unlink(missing_ok=True)
        self.existing_files = set()
        self.current_wav = None
        self.current_idx = 0
        self._update_view()

    def _on_auto_noise(self):
        if self.busy:
            return
        pending = [i for i, t in enumerate(self.tasks) if t["kind"] == "noise" and t["file"] not in self.existing_files]
        if not pending:
            return
        if not messagebox.askyesno(
            "Thu tự động tiếng ồn nền",
            f"App sẽ tự động thu liên tiếp {len(pending)} đoạn (mỗi đoạn {DURATION_SEC:.1f} giây = {int(round(len(pending)*DURATION_SEC))} giây).\n"
            f"Mục tiêu: {self.current_preset[4]}\n\nBắt đầu ngay bây giờ?",
        ):
            return

        self.busy = True
        self._set_buttons(False)
        dev = self._selected_device()

        def worker():
            try:
                for count, idx in enumerate(pending, 1):
                    task = self.tasks[idx]
                    self.current_idx = idx
                    self.root.after(0, lambda c=count, tot=len(pending), t=task: (
                        self.badge_lbl.config(text=f"TỰ ĐỘNG THU NHIỄU {c}/{tot}", bg="#D97706"),
                        self.prompt_lbl.config(text=t["display"]),
                        self.level_lbl.config(text=f"Đang thu đoạn {c}/{tot} ({DURATION_SEC:.1f}s)...", fg="#FACC15"),
                    ))
                    threading.Thread(target=self._animate_rec_bar, args=(DURATION_SEC,), daemon=True).start()
                    wav = record_audio(dev, DURATION_SEC)
                    self._save_task_wav(task, wav)
                    self.root.after(0, lambda w=wav: self._draw_waveform(w, is_saved=True))
                # Jump to first command prompt after finishing noise
                for i, t in enumerate(self.tasks):
                    if t["file"] not in self.existing_files:
                        self.current_idx = i
                        break
            except Exception as exc:
                self.root.after(0, lambda e=exc: messagebox.showerror("Lỗi thu nhiễu", str(e)))
            finally:
                self.busy = False
                self.current_wav = None
                self.root.after(0, self._update_view)

        threading.Thread(target=worker, daemon=True).start()


def main():
    base_dir = Path(__file__).resolve().parent / "data"
    root = tk.Tk()
    VoiceRecorderApp(root, base_dir)
    root.mainloop()


if __name__ == "__main__":
    main()
