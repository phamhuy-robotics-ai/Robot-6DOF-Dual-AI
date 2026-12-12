"""Physical BOM. Composite module footprints are expanded to orderable items."""
import csv

from design_v2 import PARTS

SOCKETS = (
    ("MOD_STM1","Socket MOD_STM1.A","1×20 2.54 mm (row A)","Soldered socket",1),
    ("MOD_STM1","Socket MOD_STM1.B","1×20 2.54 mm (row B)","Soldered socket",1),
    ("MOD_PCA1","Socket MOD_PCA1.JP4","1×5 2.54 mm","Soldered socket",1),
    ("MOD_PCA1","Socket MOD_PCA1.CH0–2","1×3 2.54 mm","Soldered socket",1),
    *[("MOD_PCA1",f"Socket MOD_PCA1.CH{ch}","1×1 2.54 mm","Soldered socket",1) for ch in (5,10,15)],
    ("MOD_AMP1","Socket MOD_AMP1","1×7 2.54 mm","Soldered socket",1),
)
ACCESSORIES = (
    ("F1","FUSE_F1","Schurter 0001.2514 SPT 5×20 10 A time-lag","Plug-in fuse",1),
    ("JP_PWR_SEL1","SHUNT_PWR","2.54 mm rated shunt, defaults to AUX","Shunt",1),
    ("JP_LED1","SHUNT_LED","2.54 mm rated shunt","Shunt",1),
    ("H1–H4","SPACER_M3","M3 insulated standoff","Mechanical",4),
    ("H1–H4","SCREW_M3","M3 screw assembly, washer within Ø7 envelope","Mechanical",4),
    ("MOD_PCA1","SPACER_M2P5","M2.5 nylon standoff, length matched to sockets","Mechanical",4),
    ("MOD_PCA1","SCREW_M2P5","M2.5 nylon screw assembly","Mechanical",8),
    ("J_PWR1","S_STOP","LA38-11ZS NC, exact DC switching qualification pending","Off-board",1),
    ("MOD_AMP1","SPK1","4 Ω 3 W speaker","Off-board",1),
    ("J_PWR1","LOOM_PWR","Main DC loom including mating XT60 and retention","Off-board",1),
    ("J_AUX_IN1","LOOM_AUX","5 V clean source wiring with ferrules","Off-board",1),
    ("J_PWR1","LOOM_NC","Upstream +5 V interrupt and branch protection, design qualification pending","Off-board",1),
    ("J_LED1","LOOM_LED","LED loom, XHP-2 plus crimp contacts","Off-board",1),
    ("J_UART_PI1","LOOM_UART","UART loom, XHP-3 plus crimp contacts","Off-board",1),
    ("J_I2S_PI1","LOOM_I2S","I2S loom, XHP-4 plus crimp contacts","Off-board",1),
    ("J_PS2","LOOM_PS2","PS2 loom, XHP-6 plus crimp contacts","Off-board",1),
    ("MOD_AMP1","LOOM_BTL","Floating pair from module X1 VO−/VO+ directly to speaker","Off-board",1),
    ("MOD_PCA1","MOD_CONTACTS","Downward male: 1×5, 1×3, three singles","Module-side hardware",5),
    ("MOD_AMP1","AMP_CONTACTS","1×7 male strip and supplier 3.5 mm 2P terminal","Module-side hardware",2),
    ("MOD_STM1","STM_CONTACTS","Downward male 1×20 strips, included/verify","Module-side hardware",2),
)


def bom(path):
    rows = []
    for p in PARTS.values():
        status = "Plug-in module" if p.status == "Module assembly" else p.status
        rows.append((p.ref,p.ref,p.value,status,1,p.description))
    rows.extend((*row,"See assembly notes.") for row in SOCKETS+ACCESSORIES)
    with path.open("w",encoding="utf-8-sig",newline="") as f:
        writer = csv.writer(f)
        writer.writerow(("PCB_reference","Item","Description","Category","Qty","Notes"))
        writer.writerows(rows)

