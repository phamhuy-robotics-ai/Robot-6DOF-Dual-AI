"""Independent read-only Rev P2.1 audit of the saved board, BOM and exported schematic netlist."""
import csv
import hashlib
import json
import math
from collections import Counter
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

import pcbnew

root = Path(sys.argv[1]).resolve()
out = root / "04_verification/hoa_qa_p21"
source_board = root / "02_eda/Robot_6DOF_RPi5_V2.kicad_pcb"
board_path = Path(sys.argv[2]) if len(sys.argv) > 2 else source_board
board = pcbnew.LoadBoard(str(board_path))
footprints = {f.GetReference(): f for f in board.GetFootprints()}
schematic = ET.parse(out / "netlist.xml")
mm = lambda n: round(pcbnew.ToMM(n), 5)

def xy(v):
    return [mm(v.x), mm(v.y)]

def bounds(box):
    return [mm(box.GetLeft()), mm(box.GetTop()), mm(box.GetRight()), mm(box.GetBottom())]

def box_gap(first, second):
    a, b, c, d = first
    e, f, g, h = second
    return round(math.hypot(max(0, e-c, a-g), max(0, f-d, b-h)), 4)

def courtyard(fp):
    points = [xy(v) for g in fp.GraphicalItems() if g.GetLayer() == pcbnew.F_CrtYd
              for v in [g.GetStart(), g.GetEnd()]]
    if points:
        x, y = zip(*points)
        return [min(x), min(y), max(x), max(y)]

def net(name):
    return name.removeprefix("/")

pad_rows = {}
placed = {}
model_rows = []
for ref, fp in sorted(footprints.items()):
    pads = []
    for pad in sorted(fp.Pads(), key=lambda p: (int(p.GetNumber() or 0), *xy(p.GetPosition()))):
        pads.append({"pin": pad.GetNumber(), "net": net(pad.GetNetname()),
                     "xy": xy(pad.GetPosition()), "drill": xy(pad.GetDrillSize()),
                     "type": "NPTH" if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH else
                             "PTH" if pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH else "SMD"})
    pad_rows[ref] = pads
    placed[ref] = {"layer": board.GetLayerName(fp.GetLayer()), "value": fp.GetValue(),
                   "origin": xy(fp.GetPosition()), "angle": fp.GetOrientationDegrees(),
                   "courtyard": courtyard(fp)}
    for model in fp.Models():
        path = root / "02_eda" / model.m_Filename.removeprefix("${KIPRJMOD}/")
        vec = lambda v: [round(v.x, 5), round(v.y, 5), round(v.z, 5)]
        model_rows.append({"ref": ref, "file": model.m_Filename, "bytes": path.stat().st_size if path.is_file() else 0,
                           "rotate": vec(model.m_Rotation), "offset": vec(model.m_Offset), "scale": vec(model.m_Scale)})

def pnet(ref, pin):
    nets = {p["net"] for p in pad_rows[ref] if p["pin"] == str(pin)}
    assert len(nets) == 1, (ref, pin, nets)
    return next(iter(nets))

pcb_pads = {(ref, p["pin"], p["net"]) for ref, pads in pad_rows.items() for p in pads if p["net"]}
sch_pads = {(n.attrib["ref"], n.attrib["pin"], net(group.attrib["name"]))
            for group in schematic.findall("./nets/net") for n in group.findall("node")}
sch_components = {c.attrib["ref"]: (c.findtext("value"), c.findtext("footprint"))
                  for c in schematic.findall("./components/comp") if c.findtext("footprint")}
pcb_components = {ref: (fp.GetValue(), str(fp.GetFPID().GetLibNickname()) + ":" + str(fp.GetFPID().GetLibItemName()))
                  for ref, fp in footprints.items()}
with (root / "03_manufacturing/BOM.csv").open(encoding="utf-8-sig", newline="") as stream:
    bom = list(csv.DictReader(stream))
base_categories = {"Soldered", "PCB feature", "Test pad", "Plug-in module"}
base_bom = {row["PCB_reference"]: row for row in bom if row["Category"] in base_categories}
component_refs = {ref for ref, row in base_bom.items() if row["Category"] in {"Soldered", "Plug-in module"}}
bom_strings = {ref: (base_bom[ref]["Description"], fp.GetValue())
               for ref, fp in footprints.items() if ref in base_bom and base_bom[ref]["Description"] != fp.GetValue()}

edges = bounds(board.GetBoardEdgesBoundingBox())
ports = ["J_PWR1", "J_AUX_IN1", "JP_PWR_SEL1", "J1", "J2", "J3", "J4", "J5", "J6",
         "J_I2S_PI1", "J_UART_PI1", "J_LED1", "JP_LED1", "J_PS2", "MOD_AMP1", "MOD_PCA1", "MOD_STM1"]
close = {}
for ref in ports:
    a, b, c, d = placed[ref]["courtyard"]
    gaps = dict(left=a-edges[0], top=b-edges[1], right=edges[2]-c, bottom=edges[3]-d)
    neighbours = sorted([box_gap([a,b,c,d], fp["courtyard"]), other] for other, fp in placed.items()
                        if other != ref and fp["courtyard"] and not other.startswith("TP"))
    close[ref] = {"edge_gap_mm": {edge: round(gap,4) for edge, gap in gaps.items()},
                  "nearest_courtyards": neighbours[:5]}
pairs = {f"{first}/{second}": box_gap(placed[first]["courtyard"], placed[second]["courtyard"])
         for first, second in [("J_PWR1","J_AUX_IN1"), ("J_AUX_IN1","JP_PWR_SEL1"),
                               ("J_I2S_PI1","J_UART_PI1"), ("J_LED1","JP_LED1"), ("J_LED1","J_PS2"),
                               ("MOD_AMP1","J_LED1"), ("J_I2S_PI1","MOD_PCA1"), ("J_UART_PI1","MOD_PCA1"),
                               ("J_PS2","MOD_STM1"), ("J_LED1","C11"), ("J_PS2","C12")]
         + [(f"J{i}", f"J{i+1}") for i in range(1,6)]}

def eagle(file):
    return ET.parse(root / "01_specs/vendor" / file).find("./drawing/board")

def element(eda, ref):
    return eda.find(f"./elements/element[@name='{ref}']")

def eagle_xy(eda, ref, pin):
    el = element(eda, ref)
    package = eda.find(f"./libraries/library[@name='{el.get('library')}']/packages/package[@name='{el.get('package')}']")
    pad = package.find(f"./pad[@name='{pin}']")
    angle = math.radians(float(el.get("rot", "R0").removeprefix("R")))
    x, y = float(pad.get("x")), float(pad.get("y"))
    return [float(el.get("x"))+x*math.cos(angle)-y*math.sin(angle),
            float(el.get("y"))+x*math.sin(angle)+y*math.cos(angle)]

def eagle_net(eda, ref, pad):
    hits = [sig.attrib["name"] for sig in eda.findall("./signals/signal")
            if sig.find(f"./contactref[@element='{ref}'][@pad='{pad}']") is not None]
    assert len(hits) == 1, (ref, pad, hits)
    return hits[0]

def padxy(ref, pin):
    hits = [p["xy"] for p in pad_rows[ref] if p["pin"] == str(pin)]
    assert len(hits) == 1, (ref, pin, hits)
    return hits[0]

def transform(eda, fp, connector, p1, p2):
    ea = eagle_xy(eda, *connector, p1)
    eb = eagle_xy(eda, *connector, p2)
    pa, pb = padxy(fp, p1), padxy(fp,p2)
    angle = math.atan2(-(pb[1]-pa[1]), pb[0]-pa[0]) - math.atan2(eb[1]-ea[1], eb[0]-ea[0])
    def convert(v):
        x, y = v[0]-ea[0], v[1]-ea[1]
        return [round(pa[0]+x*math.cos(angle)-y*math.sin(angle), 5),
                round(pa[1]-x*math.sin(angle)-y*math.cos(angle), 5)]
    return convert

amp = eagle("Adafruit_MAX98357_3006.brd")
ap = transform(amp, "MOD_AMP1", ("JP1",), "1", "7")
amp_pins = [{"module_net": eagle_net(amp,"JP1",i), "carrier_net": pnet("MOD_AMP1", i),
             "module_xy": ap(eagle_xy(amp,"JP1",i)), "pcb_xy": padxy("MOD_AMP1",i)} for i in range(1,8)]
amp_speaker = [{"X1_pin": i, "module_net": eagle_net(amp,"X1",i), "xy": ap(eagle_xy(amp,"X1",i))}
               for i in (1,2)]
pca = eagle("Adafruit_PCA9685_rev_C.brd")
pp = transform(pca, "MOD_PCA1", ("JP4",), "2", "6")
pca_pins = [{"pin": i, "module_net": eagle_net(pca,"JP4",i),
             "module_xy": pp(eagle_xy(pca,"JP4",i)),
             "pcb_xy": padxy("MOD_PCA1",i) if i>1 else None,
             "carrier_net": pnet("MOD_PCA1",i) if i>1 else None} for i in range(1,7)]
pwm = []
for j, c in enumerate([0,1,2,5,10,15],1):
    sig = pca.find(f"./signals/signal[@name='PWM{c}']")
    resistor = next(el for el in sig.findall("contactref") if el.get("element") != "U1")
    resistor_ref, pin = resistor.get("element"), str(9-int(resistor.get("pad")))
    other_net = eagle_net(pca, resistor_ref,pin)
    header = next(n for n in pca.find(f"./signals/signal[@name='{other_net}']").findall("contactref")
                  if n.get("element").startswith("JP"))
    name, num = header.get("element"), header.get("pad")
    pwm.append({"servo": f"J{j}", "channel": c, "module_output": f"{name}.{num}", "through": resistor_ref,
                "module_xy": pp(eagle_xy(pca,name,num)), "pcb_xy": padxy("MOD_PCA1",101+c),
                "carrier_net": pnet("MOD_PCA1",101+c), "servo_net": pnet(f"J{j}",1)})

results = {
    "board_sha256": hashlib.sha256(board_path.read_bytes()).hexdigest(),
    "board_edges_mm": edges, "board_thickness_mm": mm(board.GetDesignSettings().GetBoardThickness()),
    "schematic_components": len(sch_components), "pcb_footprints": len(footprints),
    "layers": dict(Counter(f["layer"] for f in placed.values())),
    "pad_types": dict(Counter(p["type"] for pads in pad_rows.values() for p in pads)),
    "pcb_unique_named_pad_nets": len(pcb_pads), "sch_unique_named_pad_nets": len(sch_pads),
    "pcb_only": sorted(pcb_pads - sch_pads), "schematic_only": sorted(sch_pads - pcb_pads),
    "component_mismatch": sorted(set(pcb_components.items()) ^ set(sch_components.items())),
    "bom_qty_by_category": dict(Counter({c: sum(int(r["Qty"]) for r in bom if r["Category"] == c)
                                        for c in sorted({r["Category"] for r in bom})})),
    "bom_primary_refs": len(base_bom), "bom_missing_on_board": sorted(base_bom.keys() - footprints.keys()),
    "board_missing_in_bom": sorted(footprints.keys() - base_bom.keys()), "bom_diff_descriptions": bom_strings,
    "models": model_rows, "models_unique_paths": len({r["file"] for r in model_rows}),
    "missing_model_files": [r for r in model_rows if not r["bytes"]],
    "unmodelled_components": sorted(component_refs - {r["ref"] for r in model_rows}),
    "only_unmodelled_pcb_features": sorted(footprints.keys() - {r["ref"] for r in model_rows}),
    "placements": placed, "pads": pad_rows, "access": close, "courtyard_pair_gaps_mm": pairs,
    "vendor": {"amp_pins": amp_pins, "amp_speaker": amp_speaker, "pca_pins": pca_pins, "pca_pwm": pwm,
               "pca_R7_value": element(pca,"R7").get("value"),
               "pca_R7_nets": [eagle_net(pca,"R7",i) for i in (1,2)],
               "amp_R1_value": element(amp,"R1").get("value"),
               "amp_R1_nets": [eagle_net(amp,"R1",i) for i in (1,2)]},
}
(out / "audit.json").write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print(json.dumps({k:v for k,v in results.items() if k not in {"models","placements","pads","access"}}, indent=2))




