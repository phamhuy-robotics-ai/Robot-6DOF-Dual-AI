"""Independently audit the saved board and native XML netlist against Rev P2.1."""
from collections import Counter
from math import hypot, isclose
from pathlib import Path
import xml.etree.ElementTree as ET

import pcbnew


def inspect(board_path: Path, xml_path: Path):
    board = pcbnew.LoadBoard(str(board_path))
    footprints = {f.GetReference(): f for f in board.GetFootprints()}
    pcb_pins = {}
    for ref, footprint in footprints.items():
        assert footprint.GetLayer() == pcbnew.F_Cu, ref
        for pad in footprint.Pads():
            if not pad.GetNumber():
                continue
            key = (ref, pad.GetNumber())
            name = pad.GetNetname()
            assert pcb_pins.setdefault(key, name) == name, key

    root = ET.parse(xml_path).getroot()
    sch_parts = {comp.get("ref") for comp in root.findall("./components/comp")}
    sch_pins = {
        (pad.get("ref"), pad.get("pin")): net.get("name")
        for net in root.findall("./nets/net")
        for pad in net.findall("./node")
        if not pad.get("ref").startswith("#FLG")
    }
    assert set(footprints) == sch_parts
    assert pcb_pins == sch_pins
    assert {"J_ESTOP1","J_AMP_BTL1","J_SPK1","TP5","TP6"}.isdisjoint(sch_parts)
    assert {f for f in sch_parts if f.startswith("C")} == {
        "C1","C2","C3","C5","C7","C8","C9","C11","C12"
    }
    assert {f for f in sch_parts if footprints[f].GetValue() == "KF301-5.08-2P"} == {"J_AUX_IN1"}
    assert {f for f in sch_parts if "104" in footprints[f].GetValue()} == {"C3","C8","C9"}
    assert all("BTL" not in name and "SPK" not in name for name in sch_pins.values())

    # Chosen contacts and net names are deliberately literal and independent of design_v2.py.
    groups = {
        "V_SERVO": "F1.2 JP_PWR_SEL1.3 C1.1 C2.1 C3.2 R_DIS1.1 R_SER1.1 TP1.1",
        "5V_MAIN_IN": "J_PWR1.2 F1.1",
        "PGND": "J_PWR1.1 J_AUX_IN1.2 C1.2 C2.2 C3.1 R_DIS1.2 D1.1 NT1.1 TP2.1",
        "5V_AUX_IN": "J_AUX_IN1.1 JP_PWR_SEL1.1",
        "5V_AUX": "JP_PWR_SEL1.2 MOD_STM1.23 C9.2 U1.3 C11.1 F2.1 F3.1",
        "3V3_LOGIC": "MOD_STM1.21 MOD_PCA1.2 R_OE1.1 TP3.1",
        "PCA_OE_N": "MOD_STM1.13 MOD_PCA1.5 R_OE1.2 TP4.1",
        "GND_AUDIO": "J_I2S_PI1.1 MOD_AMP1.2 C7.2 C8.2 NT1.3",
        "GND_LOGIC": "J_UART_PI1.1 MOD_PCA1.6 MOD_STM1.19 MOD_STM1.20 MOD_STM1.22 "
                     "J_LED1.2 J_PS2.1 C5.2 C9.1 C11.2 C12.2 U1.1 D2.1 NT1.2",
        "AMP_5V": "F3.2 MOD_AMP1.1 C7.1 C8.1",
        "LED_FUSED": "F2.2 JP_LED1.1",
        "LED_5V": "JP_LED1.2 J_LED1.1 C5.1",
        "3V3_PS2": "U1.2 C12.1 R_PSLED1.1 J_PS2.2",
        "PS2_ATT_N": "J_PS2.3 MOD_STM1.40",
        "PS2_CLK": "J_PS2.4 MOD_STM1.39",
        "PS2_DAT_CABLE": "J_PS2.5 R_DAT1.2",
        "PS2_DAT_STM": "R_DAT1.1 MOD_STM1.38",
        "PS2_CMD": "J_PS2.6 MOD_STM1.37",
        "PI_BCLK": "J_I2S_PI1.2 MOD_AMP1.6",
        "PI_LRC": "J_I2S_PI1.3 MOD_AMP1.7",
        "PI_DIN": "J_I2S_PI1.4 MOD_AMP1.5",
        "PI_TX": "J_UART_PI1.2 R_RX1.2",
        "STM_RX": "R_RX1.1 MOD_STM1.8",
        "PI_RX": "J_UART_PI1.3 R_TX1.2",
        "STM_TX": "R_TX1.1 MOD_STM1.7",
        "I2C1_SCL": "MOD_STM1.27 MOD_PCA1.4",
        "I2C1_SDA": "MOD_STM1.26 MOD_PCA1.3",
        "SERVO_LED_A": "R_SER1.2 D1.2",
        "PS2_LED_A": "R_PSLED1.2 D2.2",
    }
    for i, channel in enumerate((0,1,2,5,10,15), 1):
        groups[f"PWM{channel}"] = f"J{i}.1 MOD_PCA1.{101+channel}"
        groups["V_SERVO"] += f" J{i}.2"
        groups["PGND"] += f" J{i}.3"
    for name, members in groups.items():
        actual = {k for k, v in pcb_pins.items() if v == f"/{name}"}
        assert actual == {tuple(contact.split(".")) for contact in members.split()}, (name, actual)
    assert len({v for v in pcb_pins.values() if not v.startswith("unconnected-")}) == len(groups)
    for nc in [("MOD_AMP1","3"),("MOD_AMP1","4"),("MOD_STM1","18")]:
        assert pcb_pins[nc].startswith("unconnected-")
    assert ("MOD_PCA1","1") not in pcb_pins

    def mm(point):
        return tuple(round(pcbnew.ToMM(i), 6) for i in (point.x, point.y))

    def pad_point(ref, number):
        return mm(next(p for p in footprints[ref].Pads() if p.GetNumber() == str(number)).GetPosition())

    pitches = {"J_AUX_IN1":5.08, "JP_PWR_SEL1":2.54, "JP_LED1":2.54,
               "J_I2S_PI1":2.50, "J_UART_PI1":2.50, "J_PS2":2.50, "J_LED1":2.50,
               **{f"J{i}":2.54 for i in range(1,7)}}
    for ref, pitch in pitches.items():
        pads = sorted(p.GetNumber() for p in footprints[ref].Pads())
        for a,b in zip(pads,pads[1:]):
            assert isclose(hypot(*(x-y for x,y in zip(pad_point(ref,b),pad_point(ref,a)))), pitch)

    tracks = [t for t in board.GetTracks() if not isinstance(t, pcbnew.PCB_VIA)]
    power = {}
    for net, layer, inj_ref, inj_pin, servo_pin in (
        ("V_SERVO", pcbnew.B_Cu, "F1", 2, 2), ("PGND", pcbnew.F_Cu, "J_PWR1", 1, 3)
    ):
        segments = [(mm(t.GetStart()),mm(t.GetEnd())) for t in tracks
                    if t.GetNetname() == "/"+net and t.GetLayer() == layer and pcbnew.ToMM(t.GetWidth()) >= 6.2]
        connected = {pad_point(inj_ref, inj_pin)}
        pending = list(segments)
        while True:
            additions = {p for segment in pending if connected.intersection(segment) for p in segment}
            if additions <= connected:
                break
            connected |= additions
        assert all(set(s) <= connected for s in segments)
        lengths = []
        for i in range(1,7):
            tip = pad_point(f"J{i}", servo_pin)
            options = [(mm(t.GetStart()),mm(t.GetEnd()),pcbnew.ToMM(t.GetWidth())) for t in tracks
                       if t.GetNetname() == "/"+net and t.GetLayer() == layer
                       and tip in (mm(t.GetStart()), mm(t.GetEnd()))]
            branch = next((a,b,w) for a,b,w in options if isclose(w,1.5))
            a,b,width = branch
            end = b if a == tip else a
            assert any(y1 == y2 == end[1] and min(x1,x2) <= end[0] <= max(x1,x2)
                       for (x1,y1),(x2,y2) in segments)
            lengths.append(round(hypot(end[0]-tip[0],end[1]-tip[1]), 3))
        power[net] = {"layer":board.GetLayerName(layer),"minimum_trunk_mm":6.2,
                      "trunk_length_mm":round(sum(hypot(x-u,y-v) for (x,y),(u,v) in segments),3),
                      "servo_branch_mm":lengths,"servo_branch_width_mm":1.5,
                      "feed":f"{inj_ref}.{inj_pin}"}
    raw = [t for t in tracks if t.GetNetname() == "/5V_MAIN_IN"]
    assert all(t.GetLayer() == pcbnew.F_Cu and pcbnew.ToMM(t.GetWidth()) >= 6.2 for t in raw)
    assert {pad_point("J_PWR1",2),pad_point("F1",1)} <= {
        p for t in raw for p in (mm(t.GetStart()),mm(t.GetEnd()))
    }
    power["5V_MAIN_IN"] = {"layer":"F.Cu","minimum_trunk_mm":6.2,
                           "trunk_length_mm":round(sum(pcbnew.ToMM(t.GetLength()) for t in raw),3)}
    drilled = Counter((round(pcbnew.ToMM(p.GetDrillSize().x),3)) for f in footprints.values()
                      for p in f.Pads() if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH)
    assert drilled == {3.2:4, 2.5:4, 2.7:1}
    for ref in ("H1","H2","H3","H4"):
        pad = next(iter(footprints[ref].Pads()))
        assert pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH and pcbnew.ToMM(pad.GetDrillSize().x) == 3.2

    return {"pcb_references":len(footprints),"schematic_pin_to_net_pairs":len(sch_pins),
            "matched_named_nets":len(groups),"pitch_checks_mm":pitches,"main_copper":power,
            "npth_by_diameter_mm":dict(drilled)}
