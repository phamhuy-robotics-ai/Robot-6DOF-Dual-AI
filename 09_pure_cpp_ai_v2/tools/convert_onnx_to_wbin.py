from __future__ import annotations
import argparse
from pathlib import Path
import struct
import ctypes
import numpy as np


# ============================================================================
# Minimal Zero-Dependency ONNX Protobuf Parser (fallback if `onnx` not installed)
# ============================================================================

def _read_varint(buf: bytes, pos: int) -> tuple[int, int]:
    val = 0
    shift = 0
    while True:
        b = buf[pos]
        pos += 1
        val |= (b & 0x7F) << shift
        if not (b & 0x80):
            return val, pos
        shift += 7


def _iter_fields(buf: bytes):
    pos = 0
    n = len(buf)
    while pos < n:
        tag, pos = _read_varint(buf, pos)
        field_num = tag >> 3
        wire_type = tag & 7
        if wire_type == 0:  # varint
            val, pos = _read_varint(buf, pos)
            yield field_num, wire_type, val
        elif wire_type == 1:  # 64-bit
            yield field_num, wire_type, buf[pos:pos + 8]
            pos += 8
        elif wire_type == 2:  # length-delimited
            ln, pos = _read_varint(buf, pos)
            yield field_num, wire_type, buf[pos:pos + ln]
            pos += ln
        elif wire_type == 5:  # 32-bit
            yield field_num, wire_type, buf[pos:pos + 4]
            pos += 4
        else:
            raise ValueError(f"Unsupported protobuf wire_type={wire_type}")


def _parse_tensor_proto(buf: bytes) -> tuple[str, np.ndarray]:
    dims = []
    data_type = 1
    float_vals = []
    int64_vals = []
    raw_data = None
    name = ""
    for fnum, wtype, val in _iter_fields(buf):
        if fnum == 1:  # dims (repeated int64, packed or unpacked)
            if wtype == 0:
                dims.append(val)
            elif wtype == 2:
                p = 0
                while p < len(val):
                    d, p = _read_varint(val, p)
                    dims.append(d)
        elif fnum == 2 and wtype == 0:
            data_type = val
        elif fnum == 4:  # float_data
            if wtype == 5:
                float_vals.append(struct.unpack("<f", val)[0])
            elif wtype == 2:
                cnt = len(val) // 4
                float_vals.extend(struct.unpack(f"<{cnt}f", val))
        elif fnum == 7:  # int64_data
            if wtype == 0:
                int64_vals.append(val)
        elif fnum == 8 and wtype == 2:
            name = val.decode("utf-8", errors="replace")
        elif fnum == 9 and wtype == 2:
            raw_data = val

    shape = tuple(dims) if dims else ()
    if raw_data is not None:
        dt_map = {1: np.float32, 6: np.int32, 7: np.int64, 10: np.float16, 11: np.float64}
        dt = dt_map.get(data_type, np.float32)
        arr = np.frombuffer(raw_data, dtype=dt).copy()
        if shape:
            arr = arr.reshape(shape)
        return name, arr
    if float_vals:
        arr = np.array(float_vals, dtype=np.float32)
        return name, (arr.reshape(shape) if shape else arr)
    if int64_vals:
        arr = np.array(int64_vals, dtype=np.int64)
        return name, (arr.reshape(shape) if shape else arr)
    return name, np.zeros(shape, dtype=np.float32)


def _parse_attr_proto(buf: bytes) -> tuple[str, object]:
    name = ""
    f_val = None
    i_val = None
    t_val = None
    for fnum, wtype, val in _iter_fields(buf):
        if fnum == 1 and wtype == 2:
            name = val.decode("utf-8", errors="replace")
        elif fnum == 2 and wtype == 5:
            f_val = struct.unpack("<f", val)[0]
        elif fnum == 3 and wtype == 0:
            i_val = val
        elif fnum == 5 and wtype == 2:
            _, t_val = _parse_tensor_proto(val)
    if t_val is not None:
        return name, t_val
    if f_val is not None:
        return name, f_val
    return name, i_val


def _parse_node_proto(buf: bytes) -> dict:
    node = {"inputs": [], "outputs": [], "name": "", "op_type": "", "attrs": {}}
    for fnum, wtype, val in _iter_fields(buf):
        if fnum == 1 and wtype == 2:
            node["inputs"].append(val.decode("utf-8", errors="replace"))
        elif fnum == 2 and wtype == 2:
            node["outputs"].append(val.decode("utf-8", errors="replace"))
        elif fnum == 3 and wtype == 2:
            node["name"] = val.decode("utf-8", errors="replace")
        elif fnum == 4 and wtype == 2:
            node["op_type"] = val.decode("utf-8", errors="replace")
        elif fnum == 5 and wtype == 2:
            k, v = _parse_attr_proto(val)
            node["attrs"][k] = v
    return node


def load_onnx_graph(onnx_path: Path) -> tuple[list[dict], dict[str, np.ndarray]]:
    """Parse ONNX file into (nodes, initializers) using pure Python (zero torch, zero onnx dep)."""
    raw = onnx_path.read_bytes()
    graph_bytes = None
    for fnum, wtype, val in _iter_fields(raw):
        if fnum == 7 and wtype == 2:  # ModelProto.graph
            graph_bytes = val
            break
    if graph_bytes is None:
        raise ValueError(f"Could not locate GraphProto inside {onnx_path}")

    nodes: list[dict] = []
    inits: dict[str, np.ndarray] = {}
    for fnum, wtype, val in _iter_fields(graph_bytes):
        if fnum == 1 and wtype == 2:  # node
            nd = _parse_node_proto(val)
            nodes.append(nd)
            # Also extract Constant node tensors into initializers
            if nd["op_type"] == "Constant" and "value" in nd["attrs"] and nd["outputs"]:
                v = nd["attrs"]["value"]
                if isinstance(v, np.ndarray):
                    inits[nd["outputs"][0]] = v
        elif fnum == 5 and wtype == 2:  # initializer
            nm, arr = _parse_tensor_proto(val)
            inits[nm] = arr
    return nodes, inits


# ============================================================================
# .wbin Writer (matches micro_dl.hpp WeightReader 1-to-1)
# ============================================================================

def write_wbin(path: Path, tensors: list[tuple[str, np.ndarray]], folded: bool = True):
    path.parent.mkdir(parents=True, exist_ok=True)
    flags = 1 if folded else 0
    with path.open("wb") as f:
        f.write(b"WBIN")
        f.write(struct.pack("<II", 1, flags))
        for name, arr in tensors:
            flat = np.ascontiguousarray(arr, dtype=np.float32).reshape(-1)
            nb = name.encode("utf-8")
            f.write(struct.pack("<I", len(nb)))
            f.write(nb)
            f.write(struct.pack("<I", flat.size))
            f.write(flat.tobytes())
    print(f"[WBIN] Saved {len(tensors)} tensors -> {path} ({path.stat().st_size / 1024:.1f} KB)")


# ============================================================================
# Graph-Aware Layer Extractor (Auto-Folds any trailing BatchNorm!)
# ============================================================================

def extract_linear_ops(nodes: list[dict], inits: dict[str, np.ndarray]) -> list[dict]:
    """Return ordered list of Conv / Gemm / MatMul layers with any immediate BatchNorm folded in."""
    consumers: dict[str, list[dict]] = {}
    for nd in nodes:
        for inp in nd["inputs"]:
            consumers.setdefault(inp, []).append(nd)

    ops = []
    for nd in nodes:
        op = nd["op_type"]
        if op not in ("Conv", "Gemm", "MatMul"):
            continue
        if len(nd["inputs"]) < 2:
            continue
        w_name = nd["inputs"][1]
        if w_name not in inits:
            # Handle Transpose(weight) -> MatMul pattern
            prod = next((p for p in nodes if p["outputs"] and p["outputs"][0] == w_name and p["op_type"] == "Transpose"), None)
            if prod and prod["inputs"][0] in inits:
                w = inits[prod["inputs"][0]].astype(np.float32).T
                w_name = prod["inputs"][0]
            else:
                continue
        else:
            w = inits[w_name].astype(np.float32)

        b = None
        if len(nd["inputs"]) >= 3 and nd["inputs"][2] in inits:
            b = inits[nd["inputs"][2]].astype(np.float32).reshape(-1)

        if op == "Gemm":
            trans_b = int(nd["attrs"].get("transB", 0) or 0)
            if not trans_b:
                w = w.T.copy()
        elif op == "MatMul":
            # ONNX MatMul is X @ W where W is (in_f, out_f); C++ Linear stores (out_f, in_f)
            w = w.T.copy()
            # Check if followed immediately by Add(bias)
            out_t = nd["outputs"][0]
            c_list = consumers.get(out_t, [])
            if len(c_list) == 1 and c_list[0]["op_type"] == "Add":
                add_nd = c_list[0]
                other = next((x for x in add_nd["inputs"] if x != out_t and x in inits), None)
                if other is not None:
                    b = inits[other].astype(np.float32).reshape(-1)
                    out_t = add_nd["outputs"][0]
            else:
                out_t = nd["outputs"][0]
        else:
            out_t = nd["outputs"][0]

        if op in ("Conv", "Gemm"):
            out_t = nd["outputs"][0]

        # Check if output feeds directly into BatchNormalization (fold BN into W, b!)
        c_list = consumers.get(out_t, [])
        if len(c_list) == 1 and c_list[0]["op_type"] == "BatchNormalization":
            bn = c_list[0]
            gamma = inits[bn["inputs"][1]].astype(np.float32)
            beta = inits[bn["inputs"][2]].astype(np.float32)
            mean = inits[bn["inputs"][3]].astype(np.float32)
            var = inits[bn["inputs"][4]].astype(np.float32)
            eps = float(bn["attrs"].get("epsilon", 1e-5) or 1e-5)
            scale = gamma / np.sqrt(var + eps)
            if b is None:
                b = np.zeros(w.shape[0], dtype=np.float32)
            b = beta + (b - mean) * scale
            bcast = (w.shape[0],) + (1,) * (w.ndim - 1)
            w = w * scale.reshape(bcast)
            out_t = bn["outputs"][0]

        if b is None:
            b = np.zeros(w.shape[0], dtype=np.float32)

        ops.append({
            "op": op,
            "node_name": nd["name"],
            "w_name": w_name,
            "input": nd["inputs"][0],
            "output": out_t,
            "w": w,
            "b": b,
        })
    return ops


# ============================================================================
# Exact 1-to-1 Architectural Mapping for WristSegNet v2 & VoiceCmdNet v1
# ============================================================================

WRIST_EXPECTED_LAYERS = [
    ("stem.0", (16, 3, 3, 3)),
    ("stage2.0.block.0.0", (32, 16, 1, 1)),
    ("stage2.0.block.1.0", (32, 1, 3, 3)),
    ("stage2.0.block.2.0", (32, 32, 1, 1)),
    ("stage2.1.block.0.0", (64, 32, 1, 1)),
    ("stage2.1.block.1.0", (64, 1, 3, 3)),
    ("stage2.1.block.2.0", (32, 64, 1, 1)),
    ("stage3.0.block.0.0", (64, 32, 1, 1)),
    ("stage3.0.block.1.0", (64, 1, 3, 3)),
    ("stage3.0.block.2.0", (64, 64, 1, 1)),
    ("stage3.1.block.0.0", (128, 64, 1, 1)),
    ("stage3.1.block.1.0", (128, 1, 3, 3)),
    ("stage3.1.block.2.0", (64, 128, 1, 1)),
    ("stage3.2.block.0.0", (128, 64, 1, 1)),
    ("stage3.2.block.1.0", (128, 1, 3, 3)),
    ("stage3.2.block.2.0", (64, 128, 1, 1)),
    ("stage4.0.block.0.0", (128, 64, 1, 1)),
    ("stage4.0.block.1.0", (128, 1, 3, 3)),
    ("stage4.0.block.2.0", (96, 128, 1, 1)),
    ("stage4.1.block.0.0", (192, 96, 1, 1)),
    ("stage4.1.block.1.0", (192, 1, 3, 3)),
    ("stage4.1.block.2.0", (96, 192, 1, 1)),
    ("stage4.2.block.0.0", (192, 96, 1, 1)),
    ("stage4.2.block.1.0", (192, 1, 3, 3)),
    ("stage4.2.block.2.0", (96, 192, 1, 1)),
    ("stage4.3.cv1.0", (48, 96, 1, 1)),
    ("stage4.3.cv2.0", (96, 192, 1, 1)),
    ("lat4.0", (48, 96, 1, 1)),
    ("lat3.0", (48, 64, 1, 1)),
    ("smooth3.0.0", (48, 1, 3, 3)),
    ("smooth3.1.0", (48, 48, 1, 1)),
    ("lat2.0", (48, 32, 1, 1)),
    ("smooth2.0.0", (48, 1, 3, 3)),
    ("smooth2.1.0", (48, 48, 1, 1)),
    ("proto_head.0.0.0", (48, 1, 3, 3)),
    ("proto_head.0.1.0", (48, 48, 1, 1)),
    ("proto_head.1.0.0", (48, 1, 3, 3)),
    ("proto_head.1.1.0", (48, 48, 1, 1)),
    ("proto_head.2", (16, 48, 1, 1)),
]

VOICE_EXPECTED_LAYERS = [
    ("stem.0.0", (24, 1, 3, 3)),
    ("stem.1.net.0.0", (24, 1, 3, 3)),
    ("stem.1.net.1.0", (48, 24, 1, 1)),
    ("stem.2.net.0.0", (48, 1, 3, 3)),
    ("stem.2.net.1.0", (48, 48, 1, 1)),
    ("stem.3.net.0.0", (48, 1, 3, 3)),
    ("stem.3.net.1.0", (64, 48, 1, 1)),
    ("stem.4.net.0.0", (64, 1, 3, 3)),
    ("stem.4.net.1.0", (64, 64, 1, 1)),
    ("proj1d.0", (96, 256, 1)),
    ("tcn.0.block.0", (96, 1, 5)),
    ("tcn.0.block.3.fc.1", (24, 96, 1)),
    ("tcn.0.block.3.fc.3", (96, 24, 1)),
    ("tcn.0.block.4", (96, 96, 1)),
    ("tcn.1.block.0", (96, 1, 5)),
    ("tcn.1.block.3.fc.1", (24, 96, 1)),
    ("tcn.1.block.3.fc.3", (96, 24, 1)),
    ("tcn.1.block.4", (96, 96, 1)),
    ("tcn.2.block.0", (96, 1, 5)),
    ("tcn.2.block.3.fc.1", (24, 96, 1)),
    ("tcn.2.block.3.fc.3", (96, 24, 1)),
    ("tcn.2.block.4", (96, 96, 1)),
    ("pool.attn.0", (48, 96, 1)),
    ("pool.attn.2", (1, 48, 1)),
    ("embed.0", (128, 192)),
    ("intent_head", (13, 128)),
    ("shape_head", (5, 128)),
    ("color_head", (6, 128)),
]


def _trace_chain_back(nodes: list[dict], op_by_out: dict[str, dict], start_input: str, count: int) -> list[dict]:
    """Walk backwards through activations (Sigmoid/Mul/SiLU) to collect `count` preceding Conv ops."""
    prod_node = {o: nd for nd in nodes for o in nd["outputs"]}
    found = []
    cur = start_input
    guard = 0
    while len(found) < count and guard < 64:
        guard += 1
        if cur in op_by_out:
            found.append(op_by_out[cur])
            cur = op_by_out[cur]["input"]
            continue
        nd = prod_node.get(cur)
        if nd is None or not nd["inputs"]:
            break
        # For Mul(x, Sigmoid(x)) (SiLU), pick the non-Sigmoid branch
        if nd["op_type"] == "Mul" and len(nd["inputs"]) == 2:
            a, b = nd["inputs"]
            pa = prod_node.get(a)
            cur = b if (pa and pa["op_type"] == "Sigmoid") else a
        else:
            cur = nd["inputs"][0]
    found.reverse()
    return found


def convert_wrist_onnx(onnx_path: Path, out_wbin: Path):
    nodes, inits = load_onnx_graph(onnx_path)
    ops = extract_linear_ops(nodes, inits)
    assert len(ops) == 61, f"Expected 61 Conv layers in WristSegNet v2, found {len(ops)}"

    tensors: list[tuple[str, np.ndarray]] = []
    # First 39 layers (backbone + FPN + proto_head) are strictly linear in forward() order
    for idx, (cpp_name, exp_shape) in enumerate(WRIST_EXPECTED_LAYERS):
        w, b = ops[idx]["w"], ops[idx]["b"]
        assert tuple(w.shape) == exp_shape, (
            f"Wrist layer #{idx} ({cpp_name}) shape mismatch: got {tuple(w.shape)}, expected {exp_shape}"
        )
        tensors.append((f"{cpp_name}.weight", w))
        tensors.append((f"{cpp_name}.bias", b))

    # Remaining 22 layers belong to head3 (11) and head4 (11):
    # Use graph ancestry from cls_out / reg_out / coeff_out so node ordering cannot break mapping!
    head_ops = ops[39:]
    op_by_out = {o["output"]: o for o in ops}

    # Split into head3 (first 11) and head4 (next 11)
    for h_idx, h_name in enumerate(("head3", "head4")):
        sub = head_ops[h_idx * 11:(h_idx + 1) * 11]
        # Identify the 3 output 1x1 convs by output channels: (4,48,1,1) x 2 and (16,48,1,1) x 1
        out_convs = [o for o in sub if o["w"].shape[0] in (4, 16)]
        assert len(out_convs) == 3, f"{h_name}: expected 3 output convs, got {len(out_convs)}"
        coeff_op = next(o for o in out_convs if o["w"].shape[0] == 16)
        four_ops = [o for o in out_convs if o["w"].shape[0] == 4]
        # reg_out shares the EXACT same input tensor as coeff_out!
        reg_op = next(o for o in four_ops if o["input"] == coeff_op["input"])
        cls_op = next(o for o in four_ops if o is not reg_op)

        cls_chain = _trace_chain_back(nodes, op_by_out, cls_op["input"], 4)
        reg_chain = _trace_chain_back(nodes, op_by_out, reg_op["input"], 4)
        assert len(cls_chain) == 4 and len(reg_chain) == 4, f"{h_name}: tower trace failed"

        tower_names = [
            "cls_tower.0.0.0", "cls_tower.0.1.0", "cls_tower.1.0.0", "cls_tower.1.1.0",
            "reg_tower.0.0.0", "reg_tower.0.1.0", "reg_tower.1.0.0", "reg_tower.1.1.0",
        ]
        for nm, o in zip(tower_names, cls_chain + reg_chain):
            tensors.append((f"{h_name}.{nm}.weight", o["w"]))
            tensors.append((f"{h_name}.{nm}.bias", o["b"]))
        for nm, o in (("cls_out", cls_op), ("reg_out", reg_op), ("coeff_out", coeff_op)):
            tensors.append((f"{h_name}.{nm}.weight", o["w"]))
            tensors.append((f"{h_name}.{nm}.bias", o["b"]))

    write_wbin(out_wbin, tensors, folded=True)


def convert_voice_onnx(onnx_path: Path, out_wbin: Path):
    nodes, inits = load_onnx_graph(onnx_path)
    ops = extract_linear_ops(nodes, inits)
    assert len(ops) == len(VOICE_EXPECTED_LAYERS), (
        f"Expected {len(VOICE_EXPECTED_LAYERS)} layers in VoiceCmdNet v1, found {len(ops)}"
    )

    tensors: list[tuple[str, np.ndarray]] = []
    for idx, (cpp_name, exp_shape) in enumerate(VOICE_EXPECTED_LAYERS):
        w, b = ops[idx]["w"], ops[idx]["b"]
        assert tuple(w.shape) == exp_shape, (
            f"Voice layer #{idx} ({cpp_name}) shape mismatch: got {tuple(w.shape)}, expected {exp_shape}"
        )
        tensors.append((f"{cpp_name}.weight", w))
        tensors.append((f"{cpp_name}.bias", b))

    write_wbin(out_wbin, tensors, folded=True)


def verify_parity(wrist_onnx: Path | None, wrist_wbin: Path | None, wrist_lib: Path | None,
                  voice_onnx: Path | None, voice_wbin: Path | None, voice_lib: Path | None):
    try:
        import onnxruntime as ort
    except ImportError:
        print("[VERIFY] onnxruntime not installed; skipping numerical comparison.")
        return

    rng = np.random.default_rng(2026)

    if wrist_onnx and wrist_wbin and wrist_lib and wrist_lib.is_file():
        x = rng.random((1, 3, 240, 320), dtype=np.float32)
        sess = ort.InferenceSession(str(wrist_onnx), providers=["CPUExecutionProvider"])
        o_sc, o_bx, o_cf, o_pr = sess.run(None, {sess.get_inputs()[0].name: x})

        lib = ctypes.CDLL(str(wrist_lib))
        lib.wrist_create.argtypes = [ctypes.c_char_p]
        lib.wrist_create.restype = ctypes.c_void_p
        lib.wrist_infer.argtypes = [ctypes.c_void_p] + [ctypes.POINTER(ctypes.c_float)] * 5
        lib.wrist_infer.restype = ctypes.c_int
        lib.wrist_destroy.argtypes = [ctypes.c_void_p]

        h = lib.wrist_create(str(wrist_wbin).encode("utf-8"))
        c_sc = np.zeros((1, 1500, 4), dtype=np.float32)
        c_bx = np.zeros((1, 1500, 4), dtype=np.float32)
        c_cf = np.zeros((1, 1500, 16), dtype=np.float32)
        c_pr = np.zeros((1, 16, 60, 80), dtype=np.float32)
        rc = lib.wrist_infer(
            h,
            x.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            c_sc.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            c_bx.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            c_cf.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            c_pr.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        )
        lib.wrist_destroy(h)
        assert rc == 0
        print(
            f"[VERIFY WristSegNet v2] max|Δscores|={np.max(np.abs(o_sc - c_sc)):.2e} | "
            f"max|Δboxes|={np.max(np.abs(o_bx - c_bx)):.2e} | "
            f"max|Δcoeffs|={np.max(np.abs(o_cf - c_cf)):.2e} | "
            f"max|Δprotos|={np.max(np.abs(o_pr - c_pr)):.2e}"
        )

    if voice_onnx and voice_wbin and voice_lib and voice_lib.is_file():
        x = rng.standard_normal((1, 1, 64, 251)).astype(np.float32)
        sess = ort.InferenceSession(str(voice_onnx), providers=["CPUExecutionProvider"])
        o_i, o_s, o_c, _ = sess.run(None, {"log_mel": x})

        lib = ctypes.CDLL(str(voice_lib))
        lib.voice_create.argtypes = [ctypes.c_char_p]
        lib.voice_create.restype = ctypes.c_void_p
        lib.voice_infer.argtypes = [
            ctypes.c_void_p, ctypes.POINTER(ctypes.c_float), ctypes.c_int,
            ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
        ]
        lib.voice_infer.restype = ctypes.c_int
        lib.voice_destroy.argtypes = [ctypes.c_void_p]

        h = lib.voice_create(str(voice_wbin).encode("utf-8"))
        c_i = np.zeros(13, dtype=np.float32)
        c_s = np.zeros(5, dtype=np.float32)
        c_c = np.zeros(6, dtype=np.float32)
        rc = lib.voice_infer(
            h, x.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), 251,
            c_i.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            c_s.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            c_c.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        )
        lib.voice_destroy(h)
        assert rc == 0
        print(
            f"[VERIFY VoiceCmdNet v1] max|Δintent|={np.max(np.abs(o_i[0] - c_i)):.2e} | "
            f"max|Δshape|={np.max(np.abs(o_s[0] - c_s)):.2e} | "
            f"max|Δcolor|={np.max(np.abs(o_c[0] - c_c)):.2e}"
        )


def main():
    here = Path(__file__).resolve().parent.parent
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--wrist-onnx", type=Path, default=None)
    ap.add_argument("--wrist-out", type=Path, default=None)
    ap.add_argument("--voice-onnx", type=Path, default=None)
    ap.add_argument("--voice-out", type=Path, default=None)
    ap.add_argument("--wrist-lib", type=Path, default=here / "build" / "libwrist_seg_cpp.so")
    ap.add_argument("--voice-lib", type=Path, default=here / "build" / "libvoice_cmd_cpp.so")
    ap.add_argument("--verify", action="store_true")
    args = ap.parse_args()

    if args.wrist_onnx and args.wrist_out:
        convert_wrist_onnx(args.wrist_onnx, args.wrist_out)
    if args.voice_onnx and args.voice_out:
        convert_voice_onnx(args.voice_onnx, args.voice_out)
    if args.verify:
        verify_parity(args.wrist_onnx, args.wrist_out, args.wrist_lib,
                      args.voice_onnx, args.voice_out, args.voice_lib)


if __name__ == "__main__":
    main()
