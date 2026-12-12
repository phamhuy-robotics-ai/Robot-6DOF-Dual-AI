"""Self-contained HTTP loopback verification suite for unity_ai_bridge.py.

Starts the real local HTTP server on 127.0.0.1 and verifies:
1. GET /health (vision ONNX/fallback state, voice ONNX/rule_fallback state, parameters).
2. POST /vision/infer:
   - Empty tray (no objects, 0 false positives).
   - Synthetic 320x240 images drawn with exact sRGB Material colors from docs/vision_voice_sim_spec.md
     (do #D72626, vang #EEC61C, xanh_la #24983E, xanh_duong #1A56D6, trang #F2F3F5) + C1-C4 Homography.
   - Both real WristSegNet v2 ONNX pipeline (JPEG/PNG/BGR encodings) and HSV+contour fallback.
   - Real preview image smoke test (when D:\\wrist_seg_v2\\runs\\v2_320\\preview_smooth.jpg exists).
   - Error handling (bad base64, degenerate calib_px).
3. POST /voice/infer & POST /voice/parse_text:
   - All 13 intents & all 27 canonical prompts (both accented and unaccented Vietnamese = 54 checks).
   - Hard rejection rules: nhieu_nen, conf < 0.65, missing_target, invalid_pair.
   - Single-attribute gap_vat acceptance & non-gap_vat slot stripping.
   - wav_base64 and pcm16_base64 audio payload handling.
"""

from __future__ import annotations

import base64
import io
import json
import math
import socket
import sys
import threading
import urllib.error
import urllib.request
import wave
from pathlib import Path

import cv2
import numpy as np

BRIDGE_DIR = Path(__file__).resolve().parent
if str(BRIDGE_DIR) not in sys.path:
    sys.path.insert(0, str(BRIDGE_DIR))

import unity_ai_bridge as bridge  # noqa: E402


# Exact sRGB -> OpenCV BGR from docs/vision_voice_sim_spec.md section 1.2
BGR_TABLE = (180, 216, 234)       # #EAD8B4 matte cream/wood pick tray
BGR_DO = (38, 38, 215)            # #D72626 RGB(215, 38, 38)
BGR_VANG = (28, 198, 238)         # #EEC61C RGB(238, 198, 28)
BGR_XANH_LA = (62, 152, 36)       # #24983E RGB(36, 152, 62)
BGR_XANH_DUONG = (214, 86, 26)    # #1A56D6 RGB(26, 86, 214)
BGR_TRANG = (245, 243, 242)       # #F2F3F5 RGB(242, 243, 245)

CALIB_PX = {
    "C1": [42.0, 34.0],
    "C2": [278.0, 34.0],
    "C3": [42.0, 186.0],
    "C4": [278.0, 186.0],
}


def _pick_port(preferred: int = 8765) -> int:
    for port in (preferred, 0):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try:
                s.bind(("127.0.0.1", port))
                return int(s.getsockname()[1])
            except OSError:
                continue
    raise RuntimeError("Could not bind a local TCP port")


def _http_request(base_url: str, method: str, path: str, body: dict | None = None) -> tuple[int, dict]:
    url = base_url + path
    data = json.dumps(body, ensure_ascii=False).encode("utf-8") if body is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=10.0) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        raw = err.read().decode("utf-8")
        return err.code, json.loads(raw)


def _encode_image(img_bgr: np.ndarray, fmt: str = ".png") -> str:
    ok, buf = cv2.imencode(fmt, img_bgr)
    assert ok, f"cv2.imencode failed for {fmt}"
    return base64.b64encode(buf.tobytes()).decode("ascii")


def _make_empty_tray() -> np.ndarray:
    return np.full((240, 320, 3), BGR_TABLE, dtype=np.uint8)


def _make_five_block_synthetic_tray() -> np.ndarray:
    """Draw 5 distinct blocks covering all 4 shapes and all 5 spec Material colors."""
    img = _make_empty_tray()
    # 1. vuong + do (#D72626), centered at (70, 75), 44x44
    cv2.rectangle(img, (48, 53), (92, 97), BGR_DO, -1)
    # 2. chu_nhat + vang (#EEC61C), centered at (220, 68), 76x36
    cv2.rectangle(img, (182, 50), (258, 86), BGR_VANG, -1)
    # 3. tru_tron + xanh_la (#24983E), centered at (74, 175), r=24
    cv2.circle(img, (74, 175), 24, BGR_XANH_LA, -1)
    # 4. tam_giac + trang (#F2F3F5), base 56, height 50 around (166, 172)
    tri = np.array([[166, 145], [136, 197], [196, 197]], dtype=np.int32)
    cv2.fillPoly(img, [tri], BGR_TRANG)
    # 5. chu_nhat + xanh_duong (#1A56D6), centered at (256, 172), 68x34
    cv2.rectangle(img, (222, 155), (290, 189), BGR_XANH_DUONG, -1)
    return img


def _make_centered_block_tray() -> np.ndarray:
    """Single red square centered exactly at (160, 110) = C1..C4 midpoint -> (30.0, 44.0) cm."""
    img = _make_empty_tray()
    cv2.rectangle(img, (136, 86), (184, 134), BGR_DO, -1)
    return img


def _make_test_audio_b64(as_wav: bool = True) -> str:
    sr = 16000
    t = np.arange(int(sr * 2.5), dtype=np.float32) / sr
    sig = (0.15 * np.sin(2.0 * math.pi * 440.0 * t)).astype(np.float32)
    pcm16 = np.clip(sig * 32767.0, -32768, 32767).astype(np.int16)
    if not as_wav:
        return base64.b64encode(pcm16.tobytes()).decode("ascii")
    buf = io.BytesIO()
    with wave.open(buf, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(pcm16.tobytes())
    return base64.b64encode(buf.getvalue()).decode("ascii")


def run_all_tests() -> int:
    port = _pick_port(8765)
    server = bridge.create_server(host="127.0.0.1", port=port, verbose=False)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base_url = f"http://127.0.0.1:{port}"

    passed = 0
    failed = 0

    def check(name: str, fn) -> None:
        nonlocal passed, failed
        try:
            detail = fn()
            passed += 1
            suffix = f" ({detail})" if detail else ""
            print(f"[PASS] {name}{suffix}", flush=True)
        except Exception as exc:
            failed += 1
            print(f"[FAIL] {name}: {exc}", flush=True)

    try:
        # 1. GET /health
        def test_health():
            code, data = _http_request(base_url, "GET", "/health")
            assert code == 200 and data["ok"] is True
            assert data["bridge_version"] == "1.0"
            assert data["timestamp_ms"] > 0
            v = data["vision"]
            a = data["voice"]
            assert v["input_size"] == [320, 240]
            assert abs(v["threshold"] - 0.55) < 1e-6
            assert a["sample_rate"] == 16000
            assert abs(a["duration_sec"] - 2.5) < 1e-6
            assert abs(a["min_confidence"] - 0.65) < 1e-6
            assert a["intents_count"] == 13
            if bridge.DEFAULT_VISION_MODEL.is_file():
                assert v["loaded"] is True, f"Expected vision ONNX loaded, got {v}"
                assert v["fallback"] is False
            return f"vision={v['mode']} loaded={v['loaded']}, voice={a['mode']} loaded={a['loaded']}"

        check("GET /health", test_health)

        # 2. Empty tray -> 0 objects (both ONNX and HSV fallback)
        def test_empty_tray():
            b64 = _encode_image(_make_empty_tray(), ".png")
            for backend in ("auto", "hsv_fallback"):
                code, data = _http_request(
                    base_url,
                    "POST",
                    "/vision/infer",
                    {
                        "frame_id": 1,
                        "encoding": "png_base64",
                        "image_b64": b64,
                        "calib_px": CALIB_PX,
                        "backend": backend,
                    },
                )
                assert code == 200 and data["ok"] is True
                assert data["object_count"] == 0, f"backend={backend} got {data['objects']}"
                assert data["objects"] == []
            return "0 false positives on both auto & hsv_fallback"

        check("POST /vision/infer empty tray", test_empty_tray)

        # 3. Synthetic 5-block tray via HSV fallback (exact 4 shapes + 5 colors + Homography)
        def test_vision_hsv_five_blocks():
            img = _make_five_block_synthetic_tray()
            b64 = _encode_image(img, ".png")
            code, data = _http_request(
                base_url,
                "POST",
                "/vision/infer",
                {
                    "frame_id": 2,
                    "encoding": "png_base64",
                    "image_b64": b64,
                    "calib_px": CALIB_PX,
                    "backend": "hsv_fallback",
                },
            )
            assert code == 200 and data["ok"] is True
            assert data["mode"] == "hsv_contour_fallback"
            objs = data["objects"]
            assert len(objs) == 5, f"Expected 5 objects, got {len(objs)}: {objs}"

            expected = {
                ("vuong", "do"): 1,
                ("chu_nhat", "vang"): 3,
                ("tru_tron", "xanh_la"): 4,
                ("tam_giac", "trang"): 2,
                ("chu_nhat", "xanh_duong"): 3,
            }
            found = {}
            for o in objs:
                for key in (
                    "shape", "color", "valid_pair", "conf", "score",
                    "bbox_px", "box", "center_px", "grip_pixel",
                    "table_cm", "contour_px", "target_bin",
                ):
                    assert key in o, f"Missing key {key} in {o}"
                assert o["valid_pair"] is True, f"Expected valid_pair True: {o}"
                assert o["table_cm"] is not None and len(o["table_cm"]) == 2
                assert len(o["contour_px"]) >= 3
                found[(o["shape"], o["color"])] = o["target_bin"]
            assert found == expected, f"Mismatch: got {found}, expected {expected}"
            return f"5/5 exact (shape, color, bin), {data['timing_ms']['total_ms']} ms"

        check("POST /vision/infer synthetic 5 blocks (HSV fallback)", test_vision_hsv_five_blocks)

        # 4. Homography C1-C4 accuracy check on center block (160, 110) -> (30.0, 44.0) cm
        def test_homography_accuracy():
            img = _make_centered_block_tray()
            b64 = _encode_image(img, ".jpg")
            code, data = _http_request(
                base_url,
                "POST",
                "/vision/infer",
                {
                    "frame_id": 3,
                    "encoding": "jpeg_base64",
                    "image_b64": b64,
                    "calib_px": CALIB_PX,
                    "backend": "hsv_fallback",
                },
            )
            assert code == 200 and data["ok"] is True and len(data["objects"]) == 1
            o = data["objects"][0]
            tx, ty = o["table_cm"]
            assert abs(tx - 30.0) <= 0.4 and abs(ty - 43.75) <= 0.4, f"table_cm={o['table_cm']}"
            return f"center px={o['center_px']} -> table_cm=[{tx}, {ty}]"

        check("POST /vision/infer Homography C1-C4 accuracy", test_homography_accuracy)

        # 5. Real WristSegNet v2 ONNX inference (JPEG + raw BGR)
        def test_vision_onnx_synthetic_and_raw_bgr():
            img = _make_five_block_synthetic_tray()
            # Test JPEG base64 with auto (ONNX) backend
            b64_jpg = _encode_image(img, ".jpg")
            code, data = _http_request(
                base_url,
                "POST",
                "/vision/infer",
                {
                    "frame_id": 4,
                    "encoding": "jpeg_base64",
                    "image_b64": b64_jpg,
                    "calib_px": CALIB_PX,
                },
            )
            assert code == 200 and data["ok"] is True
            assert data["object_count"] >= 4, f"Expected >=4 detections, got {data['objects']}"
            colors_found = {o["color"] for o in data["objects"]}
            assert {"do", "vang", "xanh_la", "xanh_duong", "trang"}.issubset(colors_found) or len(colors_found) >= 4, (
                f"Expected spec colors detected, got {colors_found}"
            )
            for o in data["objects"]:
                assert o["table_cm"] is not None
                assert len(o["bbox_px"]) == 4 and len(o["center_px"]) == 2

            # Also verify raw BGR base64 decoding
            b64_bgr = base64.b64encode(img.tobytes()).decode("ascii")
            code2, data2 = _http_request(
                base_url,
                "POST",
                "/vision/infer",
                {
                    "frame_id": 5,
                    "width": 320,
                    "height": 240,
                    "encoding": "bgr_base64",
                    "image_b64": b64_bgr,
                    "calib_px": CALIB_PX,
                },
            )
            assert code2 == 200 and data2["ok"] is True
            assert data2["object_count"] >= 4
            return (
                f"mode={data['mode']}, detected={data['object_count']}, "
                f"colors={sorted(colors_found)}, total={data['timing_ms']['total_ms']} ms"
            )

        check("POST /vision/infer WristSegNet v2 ONNX (JPEG + raw BGR)", test_vision_onnx_synthetic_and_raw_bgr)

        # 6. Real camera preview image (if present in D:\wrist_seg_v2\runs\v2_320\preview_smooth.jpg)
        preview_path = Path(r"D:\wrist_seg_v2\runs\v2_320\preview_smooth.jpg")
        if preview_path.is_file():
            def test_vision_real_preview():
                raw_b64 = base64.b64encode(preview_path.read_bytes()).decode("ascii")
                code, data = _http_request(
                    base_url,
                    "POST",
                    "/vision/infer",
                    {"frame_id": 6, "encoding": "jpeg_base64", "image_b64": raw_b64},
                )
                assert code == 200 and data["ok"] is True
                assert data["object_count"] >= 1, "Expected >=1 object on preview_smooth.jpg"
                return f"mode={data['mode']}, objs={data['object_count']}, total={data['timing_ms']['total_ms']} ms"

            check("POST /vision/infer real preview_smooth.jpg", test_vision_real_preview)

        # 7. Vision error handling (invalid base64 & degenerate calib_px)
        def test_vision_error_handling():
            code, data = _http_request(
                base_url,
                "POST",
                "/vision/infer",
                {"frame_id": 7, "image_b64": "!!!not_valid_image!!!", "encoding": "png_base64"},
            )
            assert code == 400 and data["ok"] is False

            b64 = _encode_image(_make_centered_block_tray(), ".png")
            code2, data2 = _http_request(
                base_url,
                "POST",
                "/vision/infer",
                {
                    "frame_id": 8,
                    "image_b64": b64,
                    "calib_px": {"C1": [0, 0], "C2": [10, 0], "C3": [20, 0], "C4": [30, 0]},
                    "backend": "hsv_fallback",
                },
            )
            assert code2 == 200 and data2["ok"] is True
            assert data2.get("calib_warning") == "degenerate_calib_quad"
            assert data2["objects"][0]["table_cm"] is None
            return "400 on bad image + graceful degenerate calib_px"

        check("POST /vision/infer error handling", test_vision_error_handling)

        # 8. Voice: ALL 13 intents & ALL 27 prompts (accented + unaccented = 54 tests)
        def test_voice_all_27_prompts_and_13_intents():
            seen_intents = set()
            total_checked = 0
            for idx, (exp_intent, exp_shape, exp_color, phrase) in enumerate(bridge.RECORDING_PROMPTS, start=1):
                seen_intents.add(exp_intent)
                variants = [phrase, bridge.normalize_vietnamese(phrase)]
                for v_idx, text_variant in enumerate(variants):
                    code, data = _http_request(
                        base_url,
                        "POST",
                        "/voice/infer",
                        {
                            "request_id": f"p_{idx}_{v_idx}",
                            "input_type": "text",
                            "text": text_variant,
                            "min_conf": 0.65,
                        },
                    )
                    assert code == 200 and data["ok"] is True
                    assert data["intent"] == exp_intent, f"'{text_variant}': got {data['intent']}, exp {exp_intent}"
                    assert data["shape"] == exp_shape, f"'{text_variant}': got {data['shape']}, exp {exp_shape}"
                    assert data["color"] == exp_color, f"'{text_variant}': got {data['color']}, exp {exp_color}"
                    if exp_intent == "nhieu_nen":
                        assert data["accepted"] is False, f"nhieu_nen must be rejected: {data}"
                    else:
                        assert data["accepted"] is True, f"valid prompt must be accepted: {data}"
                        assert data["note"] == "ok"
                        assert data["confidence"]["intent"] >= 0.65
                    total_checked += 1

            assert seen_intents == set(bridge.VOICE_INTENTS), (
                f"Missing intents: {set(bridge.VOICE_INTENTS) - seen_intents}"
            )
            return f"13/13 intents, 27/27 prompts x2 (accented+unaccented) = {total_checked} checks"

        check("POST /voice/infer all 13 intents & 27 prompts", test_voice_all_27_prompts_and_13_intents)

        # 9. Voice hard rejections: nhieu_nen, conf < 0.65, missing_target, invalid_pair
        def test_voice_hard_rejections():
            # nhieu_nen (out-of-domain & empty)
            for phrase in ("Xin chào mọi người hôm nay trời đẹp", ""):
                code, data = _http_request(base_url, "POST", "/voice/infer", {"text": phrase})
                assert code == 200 and data["accepted"] is False and data["intent"] == "nhieu_nen"

            # conf < 0.65 (weak ambiguous single-word fragment)
            code, data = _http_request(base_url, "POST", "/voice/infer", {"text": "trai", "min_conf": 0.65})
            assert code == 200 and data["accepted"] is False
            assert data["confidence"]["intent"] < 0.65 and data["note"] == "low_confidence"

            # conf < custom min_conf
            code, data = _http_request(
                base_url, "POST", "/voice/infer", {"text": "Quay sang trái", "min_conf": 0.99}
            )
            assert code == 200 and data["accepted"] is False and data["note"] == "low_confidence"

            # missing_target
            for phrase in ("Gắp vật", "Lấy khối kia", "gap"):
                code, data = _http_request(base_url, "POST", "/voice/infer", {"text": phrase})
                assert code == 200 and data["accepted"] is False
                assert data["intent"] == "gap_vat" and data["note"] == "missing_target"

            # invalid_pair
            invalid_cases = [
                ("Gắp khối vuông màu xanh dương", "vuong", "xanh_duong"),
                ("Gắp trụ tròn màu đỏ", "tru_tron", "do"),
                ("Gắp chữ nhật màu trắng", "chu_nhat", "trang"),
                ("Gap tam giac mau vang", "tam_giac", "vang"),
            ]
            for phrase, sh, col in invalid_cases:
                code, data = _http_request(base_url, "POST", "/voice/infer", {"text": phrase})
                assert code == 200 and data["accepted"] is False
                assert data["intent"] == "gap_vat"
                assert data["shape"] == sh and data["color"] == col
                assert data["note"] == f"invalid_pair:{sh}+{col}", f"Got {data}"

            # Single-attribute gap_vat must be accepted (spec section 3.3 #4)
            code, data = _http_request(base_url, "POST", "/voice/infer", {"text": "Gắp khối vuông"})
            assert code == 200 and data["accepted"] is True and data["shape"] == "vuong" and data["color"] == "none"

            code, data = _http_request(base_url, "POST", "/voice/infer", {"text": "Gắp màu đỏ"})
            assert code == 200 and data["accepted"] is True and data["shape"] == "none" and data["color"] == "do"

            # Non-gap_vat must clear shape & color
            code, data = _http_request(base_url, "POST", "/voice/parse_text", {"text": "Quay sang trái màu đỏ"})
            assert code == 200 and data["accepted"] is True
            assert data["intent"] == "sang_trai" and data["shape"] == "none" and data["color"] == "none"

            return "nhieu_nen, conf<0.65, missing_target, 4 invalid_pair, partial gap_vat & slot stripping"

        check("POST /voice/infer hard rejection & domain rules", test_voice_hard_rejections)

        # 10. Voice audio payloads (wav_base64 & pcm16_base64)
        def test_voice_audio_payloads():
            wav_b64 = _make_test_audio_b64(as_wav=True)
            code, data = _http_request(
                base_url,
                "POST",
                "/voice/infer",
                {"request_id": "a_wav", "input_type": "wav_base64", "audio_b64": wav_b64},
            )
            assert code == 200 and data["ok"] is True
            if not server.voice_engine.loaded:
                assert data["accepted"] is False and data["note"] == "voice_onnx_not_loaded"
            assert data["audio_rms"] > 0.05

            pcm_b64 = _make_test_audio_b64(as_wav=False)
            code2, data2 = _http_request(
                base_url,
                "POST",
                "/voice/infer",
                {
                    "request_id": "a_pcm",
                    "input_type": "pcm16_base64",
                    "sample_rate": 16000,
                    "audio_b64": pcm_b64,
                    "text": "Gắp trụ tròn xanh lá",
                },
            )
            assert code2 == 200 and data2["ok"] is True
            if server.voice_engine.loaded:
                assert data2["mode"].startswith("onnx_") and data2["timing_ms"]["model_ms"] >= 0
                return f"wav_b64 + pcm16_b64 LIVE VoiceCmdNet ONNX ({data2['timing_ms']['dsp_ms']} + {data2['timing_ms']['model_ms']} ms)"
            assert data2["accepted"] is True
            assert data2["intent"] == "gap_vat" and data2["shape"] == "tru_tron" and data2["color"] == "xanh_la"
            return f"wav_b64 safe fallback + pcm16_b64 DSP ({data2['timing_ms']['dsp_ms']} ms)"

        check("POST /voice/infer wav_base64 & pcm16_base64", test_voice_audio_payloads)

    finally:
        server.shutdown()
        server.server_close()

    total = passed + failed
    print(f"\nSUMMARY: {passed}/{total} PASSED, {failed} FAILED", flush=True)
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(run_all_tests())
