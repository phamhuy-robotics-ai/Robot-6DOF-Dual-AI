"""Cross-check carrier footprint coordinates and contact order against Adafruit Eagle files."""
from math import cos, radians, sin
from pathlib import Path
import xml.etree.ElementTree as ET

from design_v2 import CHANNELS, PARTS


def eagle_board(path):
    return ET.parse(path).find("./drawing/board")


def element(board,name):
    return board.find(f"./elements/element[@name='{name}']")


def position(board,ref,pin):
    part = element(board,ref)
    lib = board.find(f"./libraries/library[@name='{part.get('library')}']")
    copper = lib.find(f"./packages/package[@name='{part.get('package')}']/pad[@name='{pin}']")
    theta = radians(float(part.get("rot","R0").removeprefix("R")))
    x,y = float(copper.get("x")),float(copper.get("y"))
    return (round(float(part.get("x"))+x*cos(theta)-y*sin(theta),4),
            round(float(part.get("y"))+x*sin(theta)+y*cos(theta),4))


def signals(board):
    return {s.get("name"):{(n.get("element"),n.get("pad")) for n in s.findall("contactref")}
            for s in board.findall("./signals/signal")}


def compare_vendor(directory: Path):
    pca = eagle_board(directory/"Adafruit_PCA9685_rev_C.brd")
    amp = eagle_board(directory/"Adafruit_MAX98357_3006.brd")
    pca_sig,amp_sig = signals(pca),signals(amp)
    checks = []

    def check(desc,valid):
        checks.append((desc,bool(valid)))

    for index,name in enumerate(("5.0V","VCC","SDA","SCL","OE","GND"),1):
        check(f"PCA JP4.{index} → {name}",("JP4",str(index)) in pca_sig[name])
    check("PCA R7 10 kΩ OE → GND",element(pca,"R7").get("value") == "10K" and
          ("R7","1") in pca_sig["OE"] and ("R7","2") in pca_sig["GND"])
    carrier = PARTS["MOD_PCA1"]
    pca_pads = {p.num:(p.x,p.y) for p in carrier.pads if p.num}
    for index in range(2,7):
        x,y = position(pca,"JP4",index)
        check(f"PCA carrier pad {index} at {x},{-y}",pca_pads[str(index)] == (x,-y))
    check("PCA V+ pad omitted","1" not in pca_pads)
    for ch in CHANNELS:
        resistor,idx = next((r,p) for r,p in pca_sig[f"PWM{ch}"] if r != "U1")
        pin = (resistor,str(9-int(idx)))
        breakout = next(s for s in pca_sig.values() if pin in s)
        ref,num = next((r,p) for r,p in breakout if r.startswith("JP"))
        x,y = position(pca,ref,num)
        check(f"PCA CH{ch} {ref}.{num} through {resistor}, x={x} y={-y}",
              pca_pads[str(ch+101)] == (x,-y))
    mounts = [(float(p.get("x")),-float(p.get("y"))) for p in pca.findall("./elements/element")
              if p.get("value")=="MOUNTINGHOLE2.5"]
    check("PCA 4× Ø2.50, spacing 55.88×19.05",
          sorted(mounts) == sorted((p.x,p.y) for p in carrier.pads if p.drill==2.5))
    carrier_amp = PARTS["MOD_AMP1"]
    for i,(name,p) in enumerate(zip(("VDD","GND","SD_MODE","GAIN","DIN","BCLK","LRCLK"),
                                      carrier_amp.pads,strict=True),1):
        x,y = position(amp,"JP1",i)
        check(f"AMP JP1.{i} {name}",
              ("JP1",str(i)) in amp_sig[name] and (round(16.51-x,4),round(y-2.54,4)) == (p.x,p.y))
    check("AMP X1.1 VO− and X1.2 VO+",("X1","1") in amp_sig["VO-"] and ("X1","2") in amp_sig["VO+"])
    for number, expected in ((1,(9.42,12.954)),(2,(5.92,12.954))):
        x,y = position(amp,"X1",number)
        local = (round(16.51-x,4),round(y-2.54,4))
        check(f"AMP X1.{number} terminal lands at local {local}", local == expected)
    check("AMP component envelope inside lower-left mounting region",
          carrier_amp.y+16.76 < 90 and carrier_amp.x-1.52 > 8.5)
    check("AMP R1 1 MΩ SD bias to VDD",element(amp,"R1").get("value")=="1M" and
          ("R1","1") in amp_sig["SD_MODE"] and ("R1","2") in amp_sig["VDD"])
    return checks

