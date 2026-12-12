"""Authoritative Rev P2.1 connectivity, placement and model bindings.

Coordinates are millimetres, viewed from Top. KiCad Y increases down the page.
"""
from dataclasses import dataclass
from pathlib import Path

PWR, G, A, L = "PGND", "GND_LOGIC", "GND_AUDIO", "3V3_LOGIC"
V, RAW, AUX, AUX_IN = "V_SERVO", "5V_MAIN_IN", "5V_AUX", "5V_AUX_IN"
WIDTH, HEIGHT = 100, 90
CHANNELS = (0, 1, 2, 5, 10, 15)
PARTS, MARKS, MODELS = {}, [], {}
FLAG = "PWR_FLAG"
FLAGS = (G, AUX, V, L)
CLEARANCE = .25
STAR_COPPER = ((0, 0, 2.10, 0, 1.1), (0, 0, 0, 2.10, 1.1))
LOCAL = "\u0024{KIPRJMOD}/3dmodels"
STOCK = f"{LOCAL}/kicad-stock"


@dataclass(frozen=True)
class Pad:
    num: str
    pin: str
    net: str
    x: float
    y: float
    w: float
    h: float
    drill: float = 0
    kind: str = "smd"
    shape: str = "rect"
    etype: str = "passive"


@dataclass(frozen=True)
class Part:
    ref: str
    value: str
    x: float
    y: float
    pads: tuple
    body: tuple
    group: str
    status: str
    description: str
    assembly: bool
    side: str = "F"


@dataclass(frozen=True)
class Model:
    uri: str
    xyz: tuple = (0, 0, 0)
    rz: float = 0


def stock(lib, name, xyz=(0, 0, 0), rz=0):
    return Model(f"{STOCK}/{lib}.3dshapes/{name}.step", xyz, rz)


def local(name, xyz=(0, 0, 0), rz=0):
    return Model(f"{LOCAL}/{name}.wrl", xyz, rz)


def format_model_sexpr(model):
    x, y, z = model.xyz
    return (f'(model "{model.uri}" (offset (xyz {x} {y} {z})) '
            f'(scale (xyz 1 1 1)) (rotate (xyz 0 0 {model.rz})))')


def models_for_part(part):
    return MODELS[part.ref]


def add(ref, value, x, y, pads, body, group, models=(), status="Soldered", note=""):
    assert ref not in PARTS
    PARTS[ref] = Part(ref, value, x, y, tuple(pads), body, group, status, note,
                      status == "Soldered")
    MODELS[ref] = models


def th(num, pin, net, x, y, drill=1, w=1.8, h=None, shape="circle"):
    return Pad(str(num), pin, net, x, y, w, h or w, drill, "thru_hole", shape)


def sm(num, pin, net, x, y, w, h, etype="passive"):
    return Pad(str(num), pin, net, x, y, w, h, etype=etype)


def hole(pin, x, y, d):
    return Pad("", pin, "", x, y, d, d, d, "np_thru_hole", "circle")


def mark(label, x, y, size=.8, angle=0):
    MARKS.append((label, x, y, size, "F", angle))


def abs_pad(ref, num):
    part = PARTS[ref]
    pad = next(k for k in part.pads if k.num == str(num))
    return round(part.x + pad.x, 5), round(part.y + pad.y, 5)


def pair(ref, value, x, y, nets, group, *, pitch, d, land, body, model, axis="x", note=""):
    pads = [th(i, name, net, pitch*(i-1) if axis == "x" else 0,
               pitch*(i-1) if axis == "y" else 0, d, land,
               shape="rect" if i == 1 else "circle") for i, (name, net) in enumerate(nets, 1)]
    add(ref, value, x, y, pads, body, group, (model,), note=note)


def header(ref, value, x, y, nets, group, *, vertical=False, note=""):
    n = len(nets)
    span = (n-1)*2.54+1.52
    body = (-1.52,-1.52,1.52,span) if vertical else (-1.52,-1.52,span,1.52)
    pair(ref, value, x, y, nets, group, pitch=2.54, d=1, land=1.70, body=body,
         model=stock("Connector_PinHeader_2.54mm", f"PinHeader_1x{n:02d}_P2.54mm_Vertical",
                     rz=0 if vertical else -90),
         axis="y" if vertical else "x", note=note)


def socket(n, xyz=(0, 0, 0), rz=0):
    return stock("Connector_PinSocket_2.54mm", f"PinSocket_1x{n:02d}_P2.54mm_Vertical", xyz, rz)


def screw(ref, x, y, nets, group, *, left=False, note=""):
    # Component-side axis +X, wire entry toward PCB +Y; rotation +90 puts entry at -X.
    body = (-3.9, -2.8, 4.7, 7.88) if left else (-2.8, -4.3, 7.88, 3.7)
    pair(ref, "KF301-5.08-2P", x, y, nets, group, pitch=5.08, d=1.30, land=3.2,
         body=body, model=local("KF301_5p08", rz=90 if left else 0),
         axis="y" if left else "x", note=note)


def xh(ref, x, y, nets, group, *, right=False):
    n = len(nets)
    length = (n-1)*2.5
    pads = [th(i, name, net, 0 if right else (i-1)*2.5, (i-1)*2.5 if right else 0,
               .95 if n > 2 else 1, 1.70 if not right else 1.95,
               1.95 if not right else 1.70, "rect" if i == 1 else "oval")
            for i, (name, net) in enumerate(nets, 1)]
    body = (-3.9, -2.85, 2.85, length+2.85) if right else (-2.85, -2.85, length+2.85, 3.90)
    add(ref, f"JST B{n}B-XH-A / 2.50 mm", x, y, pads, body, group,
        (stock("Connector_JST", f"JST_XH_B{n}B-XH-A_1x{n:02d}_P2.50mm_Vertical",
               rz=90 if right else 0),),
        note=f"Vertical 2.50 mm. XHP-{n} housing, SXH-001T-P0.6 contacts.")


def resistor(ref, value, x, y, first, second, group, *, note=""):
    pair(ref, value, x, y, (("1",first),("2",second)), group, pitch=7.62, d=.8, land=1.70,
         body=(-.95,-1.55,8.57,1.55),
         model=stock("Resistor_THT", "R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal"),
         note="THT 1/4 W. " + note)


def disc(ref, x, y, first, second, group):
    pair(ref, "100 nF 104 X7R", x, y, (("1",first),("2",second)), group, pitch=2.5, d=.8,
         land=1.55, body=(-1.55,-1.55,4.05,1.55),
         model=stock("Capacitor_THT", "C_Disc_D5.0mm_W2.5mm_P2.50mm"))


def bulk(ref, value, x, y, first, second, group, dia, pitch, note="", model=None):
    half = dia/2+.25
    pair(ref, value, x, y, (("+",first),("-",second)), group, pitch=pitch, d=.90, land=1.95,
         body=(pitch/2-half, -half, pitch/2+half, half),
         model=model or stock("Capacitor_THT", f"CP_Radial_D{dia:.1f}mm_P{pitch:.2f}mm"),
         note=note)


def led(ref, value, x, y, anode, cathode, group, dia):
    # Stock LED models use pin 1 K at the origin and pin 2 A at +2.54.
    r = dia/2+.25
    pair(ref,value,x,y,(("K",cathode),("A",anode)),group,pitch=2.54,d=.9,land=1.8,
         body=(1.27-r,-r,1.27+r,r),
         model=local("LED_Green_5mm") if dia == 5 else stock("LED_THT", f"LED_D{dia:.1f}mm"))


def ptc(ref, value, x, y, out, group, pitch, note, *, vertical=False):
    span = pitch+2.2
    body = (-1.8,-2.2,1.8,span) if vertical else (-2.2,-1.8,span,1.8)
    pair(ref,value,x,y,(("IN",AUX),("OUT",out)),group,pitch=pitch,d=1,land=2.0,
         body=body,model=local(value,rz=90 if vertical else 0),
         axis="y" if vertical else "x",note=note)


for i, (x, y) in enumerate(((5,5),(95,5),(95,85.6),(5,85)), 1):
    add(f"H{i}", "M3 NPTH 3.2", x, y, [hole("M3", 0, 0, 3.2)], (-3.5,-3.5,3.5,3.5),
        "Mechanical", status="PCB feature", note="Observe washer and spacer radius 3.5 mm.")

for i, ch in enumerate(CHANNELS, 1):
    x = 14 + (i-1)*13.3
    header(f"J{i}",f"Servo CH{ch}",x,7,
           [("PWM",f"PWM{ch}"),("+5V",V),("PGND",PWR)],"Servo",
           note="2.54 mm servo header. Qualify current, polarity and retention per mated contact.")
    mark(f"CH{ch}", x+2.54, 3.55, .90)
    mark("S", x, 9.84, .82)
    mark("+", x+2.54, 9.84, .82)
    mark("-", x+5.08, 9.84, .82)

add("J_PWR1", "AMASS XT60-M vertical", 8, 22,
    (th(1,"PGND",PWR,0,0,4.5,6.2,shape="rect"), th(2,"+5V",RAW,0,7.2,4.5,6.2)),
    (-4.60,-4.65,4.60,11.85), "Servo",
    (stock("Connector_AMASS", "AMASS_XT60-M_1x02_P7.2mm_Vertical", rz=90),),
    note="Top-entry. Validate polarity and through pins on the exact PCB-mount AMASS part.")
add("F1", "Schurter 0031.8201 / 5x20", 18.0, 31.0,
    (th(1,"IN",RAW,0,0,1.3,3), th(2,"V_SERVO",V,0,22.5,1.3,3),
     hole("Holder locating peg", 0,11.25,2.7)), (-5.05,-1.75,5.05,24.25),"Servo",
    (stock("Fuse","Fuseholder_Cylinder-5x20mm_Schurter_0031_8201_Horizontal_Open",rz=90),
     local("Fuse_5x20", xyz=(0,-11.25,0), rz=90)), note="Open holder, install the specified 10 A fuse.")
bulk("C1", "2200 uF 16 V",31,17,V,PWR,"Servo",10,5,
     "Required Ø10×20.5 case. Verify ripple, ESR, tolerances and available exact series.",local("Cap_2200u_10x20p5"))
bulk("C2", "2200 uF 16 V",16,17,V,PWR,"Servo",10,5,
     "Required Ø10×20.5 case. Verify ripple, ESR, tolerances and available exact series.",local("Cap_2200u_10x20p5"))
disc("C3",40.5,17,PWR,V,"Servo")
resistor("R_DIS1","1 k 1/4 W",23.8,27.0,V,PWR,"Servo",note="Servo discharge.")
resistor("R_SER1","1 k 1/4 W",64,17,V,"SERVO_LED_A","Servo")
led("D1","Green LED 5 mm",76.5,17,"SERVO_LED_A",PWR,"Servo",5)

screw("J_AUX_IN1", 5.5,43, (("+5V AUX",AUX_IN),("PGND",PWR)), "Aux", left=True,
      note="Use a current-limited isolated 5 V source with verified common return, independent from Pi.")
header("JP_PWR_SEL1","AUX / COM / MAIN",4.3,54,
       (("AUX",AUX_IN),("COM",AUX),("MAIN",V)),"Aux", vertical=True,
       note="One shunt only. 1–2 AUX default; 2–3 MAIN after F1. Qualify assembled header and shunt.")
ptc("F2","RUEF110",40.4,74,"LED_FUSED","Aux",5.08,"Littelfuse PolySwitch; 1.10 A Ihold at 20 °C.",vertical=True)
header("JP_LED1","LED ON 1-2",31.0,81.3,(("FUSED","LED_FUSED"),("ON","LED_5V")),"Aux")
bulk("C5","470 uF 16 V",32,75.3,"LED_5V",G,"Aux",8,3.5,
     "Required Ø8×12.5. Verify vendor series.",local("Cap_470u_8x12p5"))
xh("J_LED1",31,86,(("+5V","LED_5V"),("GND",G)),"Aux")

ptc("F3","RUEF135",13.8,62.5,"AMP_5V","Audio",5.08,"Littelfuse PolySwitch; 1.35 A Ihold at 20 °C.")
bulk("C7","470 uF 16 V",30.6,59.3,"AMP_5V",A,"Audio",8,3.5,
     "Required Ø8×12.5. Verify vendor series.",local("Cap_470u_8x12p5"))
disc("C8",23.3,64,"AMP_5V",A,"Audio")
amp_names = (("VIN","AMP_5V"),("GND",A),("SD_MODE",""),("GAIN",""),
             ("DIN","PI_DIN"),("BCLK","PI_BCLK"),("LRC","PI_LRC"))
add("MOD_AMP1","Adafruit 3006 MAX98357A",11,70,
    [th(i,name,net,(i-1)*2.54,0,1.0,1.70,shape="rect" if i == 1 else "circle")
     for i,(name,net) in enumerate(amp_names,1)],
    (-1.52,-2.79,16.76,16.76), "Audio",
    (socket(7,rz=-90), local("Module_Adafruit3006_MAX98357A")), "Module assembly",
    "One 1×7 receptacle. VIN on pad 1. Gain and SD NC on carrier. Speaker connects directly to the module terminal X1; VO± are floating.")
xh("J_I2S_PI1",96,34,(("GND",A),("GPIO18 BCLK","PI_BCLK"),("GPIO19 LRC","PI_LRC"),
   ("GPIO21 DIN","PI_DIN")),"Audio",right=True)
xh("J_UART_PI1",96,47.4,(("GND",G),("GPIO14 TX","PI_TX"),("GPIO15 RX","PI_RX")),"UART",right=True)
resistor("R_RX1","220 R 1/4 W",78.5,56.85,"STM_RX","PI_TX","UART")
resistor("R_TX1","220 R 1/4 W",88.6,56.85,"STM_TX","PI_RX","UART")

pca_pins = [th(i, name, net, 58.42, -2.54*(i-1), 1.05, 1.8, shape="rect" if i == 2 else "circle")
            for i, (name, net) in enumerate((("V+ NC",""),("VCC",L),("SDA","I2C1_SDA"),
                ("SCL","I2C1_SCL"),("OE","PCA_OE_N"),("GND",G)),1) if i != 1]
pwm_x = (5.08,7.62,10.16,20.32,38.10,53.34)
pca_pins.extend(th(101+ch,f"CH{ch}",f"PWM{ch}",dx,0,1.05,1.8) for ch,dx in zip(CHANNELS,pwm_x))
pca_pins.extend(hole("M2.5 PCA standoff",x,y,2.5) for x in (1.27,57.15) for y in (3.302,-15.748))
pca_sockets = (socket(5,(58.42,12.70,0)),socket(3,(5.08,0,0),-90))
pca_sockets += tuple(socket(1,(x,0,0)) for x in pwm_x[3:])
add("MOD_PCA1","Adafruit 815 Rev C / 0x40",30,48,pca_pins,(-1.905,-18.923,60.325,6.477),
    "Control",pca_sockets+(local("Module_Adafruit815_PCA9685"),),"Module assembly",
    "JP4 positions 2–6. V+ position 1 has no carrier hole/contact. 1×3 and three individual PWM sockets.")
resistor("R_OE1","1.8 k 1% 1/4 W",66.5,56.85,L,"PCA_OE_N","Control",
         note="Direct PB0 active low. Bias against 10 kΩ onboard R7.")

a_pins = "VBAT PC13 PC14 PC15 PA0 PA1 PA2 PA3 PA4 PA5 PA6 PA7 PB0 PB1 PB10 PB11 NRST 3V3 GND GND".split()
b_pins = "3V3 GND 5V PB9 PB8 PB7 PB6 PB5 PB4 PB3 PA15 PA12 PA11 PA10 PA9 PA8 PB15 PB14 PB13 PB12".split()
stm_nets = {"PA2":"STM_TX","PA3":"STM_RX","PB0":"PCA_OE_N","3V3":L,"GND":G,"5V":AUX,
            "PB7":"I2C1_SDA","PB6":"I2C1_SCL","PB15":"PS2_CMD","PB14":"PS2_DAT_STM",
            "PB13":"PS2_CLK","PB12":"PS2_ATT_N"}
stm_pins = [th(1+r*20+i,k,"" if r == 0 and k == "3V3" else stm_nets.get(k,""),
               round(i*2.54,2),(1-r)*15.24,1,1.68,
               shape="rect" if i == 0 else "circle") for r,row in enumerate((a_pins,b_pins)) for i,k in enumerate(row)]
add("MOD_STM1","Blue Pill STM32F103C8T6",45.1,62.4,stm_pins,(-2.3,-3.9,50.7,19.14),
    "Control",(socket(20,rz=-90),socket(20,(0,-15.24,0),-90),
               local("Module_BluePill_STM32F103")),"Module assembly",
    "Top view, two 1×20 receptacles, 15.24 mm row centerline. 3V3 feeds from pad 21; pad 18 NC on carrier. Qualify exact board and VBUS isolation.")
disc("C9",46.5,56.9,G,AUX,"Control")

add("U1","AMS1117-3.3 (AMS)",37.8,67.3,
    [sm(1,"GND",G,-3.15,-2.3,2,1.5,"power_in"),sm(2,"OUT","3V3_PS2",-3.15,0,2,1.5,"power_out"),
     sm(3,"IN",AUX,-3.15,2.3,2,1.5,"power_in"),sm(2,"TAB","3V3_PS2",3.15,0,2,3.8)],
    (-4.4,-3.6,4.4,3.6),"PS2",(stock("Package_TO_SOT_SMD","SOT-223"),),
    note="SOT-223 2.30 mm; pin 2 and tab VOUT. Match regulator die vendor to verified capacitor ESR.")
bulk("C11","100 uF 16 V CIN",38.8,86.5,AUX,G,"PS2",6.3,2.5,
     "Preliminary Ø6.3 mm case; fit exact vendor before release.")
bulk("C12","100 uF 16 V COUT",46.0,86.5,"3V3_PS2",G,"PS2",6.3,2.5,
     "Preliminary aluminium radial footprint. Validate stability across temperature, loads and cap ESR.")
resistor("R_PSLED1","1 k 1/4 W",70.8,86.7,"3V3_PS2","PS2_LED_A","PS2")
led("D2","Red LED 3 mm",80.9,87.25,"PS2_LED_A",G,"PS2",3)
resistor("R_DAT1","1 k 1/4 W",82.1,83.45,"PS2_DAT_STM","PS2_DAT_CABLE","PS2")
xh("J_PS2",54.5,86,(("GND",G),("3V3", "3V3_PS2"),("ATT","PS2_ATT_N"),("CLK","PS2_CLK"),
                    ("DAT","PS2_DAT_CABLE"),("CMD","PS2_CMD")),"PS2")

add("NT1","Ground star / copper only",24.2,51.8,
    (sm(1,"PGND",PWR,0,0,1.7,1.7),sm(2,"LOGIC",G,2.1,0,1.7,1.7),
     sm(3,"AUDIO",A,0,2.1,1.7,1.7)),(-1,-1,3.1,3.1),"Servo",
    status="PCB feature",note="Single native net tie footprint. Copper only; no paste or fitted part.")

for ref, x, y, net in (("TP1",42.5,22,V),("TP2",57.5,17,PWR),
                          ("TP3",51.7,56.85,L),("TP4",62.0,56.85,"PCA_OE_N")):
    add(ref, net, x,y,[sm(1,net,net,0,0,1.4,1.4)],
        (-.85,-.85,.85,.85),"Test", status="Test pad", note="Bare probe pad.")
    mark(ref,x,y-1.60,.70)

for label,x,y,angle in (
    ("P2.1 REVIEW",53,28,0),("5V IN",9.05,16.33,0),("-",12.6,22,0),("+",12.6,29.2,0),("F1 10A",23.8,43,90),
    ("AUX 5V",5.5,39.2,0),("+",11.0,43,0),("-",11.0,48.08,0),
    ("1 AUX",8.6,54,0),("2 COM",8.6,56.54,0),("3 MAIN",8.6,59.08,0),
    ("LED ON",36.8,81.35,0),("1",28.45,82.5,0),("1",51.0,84,0),
    ("STAR",24.2,49.5,0),("I2S",98.9,38,90),("UART",98.9,49.6,90),
    ("1",91.25,34,0),("1",91.25,47.4,0),
    ("PS2 3V3",61.0,82.15,0),("BTL",13.7,88.85,0),("+",16.92,88.85,0),("-",20.42,88.85,0),
    ("PCA V+ NC",74,28,0),("USB",97.8,70,90)):
    mark(label,x,y,.72,angle)

SECTIONS = {
    "Servo": ("Servo power and PWM outputs", [
        "OFF BOARD: PSU +5 V -> upstream protection -> E-STOP DC interrupt -> XT60-F +.",
        "PSU 0 V -> XT60-F -; do not fit the loom until DC switching and protection are approved.",
        "ON CARRIER: J_PWR1 -> F1 -> V_SERVO. Plus rail holds capacitor energy after opening.",
        "NT1 is the carrier's sole physical join for the three returns."]),
    "Test": ("Test pads", ["TP1 V_SERVO; TP2 PGND; TP3 3V3_LOGIC; TP4 PCA_OE_N."]),
    "Mechanical": ("Board mechanics", ["H1–H4: 3.2 mm NPTH. Additional locating and PCA support holes."]),
    "Control": ("STM32F103 / PCA9685", ["PB6 SCL / PB7 SDA / PB0 OE. R7 is on Adafruit 815 Rev C.",
                "Only six PWM pads plus five control contacts. Do not fit V+."]),
    "PS2": ("PS2 receiver", ["3V3_PS2 is supplied solely by the AMS1117 circuit.",
            "J_PS2 only. DAT uses 1 k series and STM32 input without a pull."]),
    "UART": ("Pi UART connection", ["GPIO14 TX to STM PA3. GPIO15 RX from STM PA2; 115200 baud."]),
    "Audio": ("I2S audio and floating BTL", ["Pi -> MAX98357A at 5 V. GAIN and SD carrier pins NC.",
              "OFF BOARD: MOD_AMP1 X1 VO-/VO+ -> 4 ohm / 3 W speaker. No ground connection."]),
    "Aux": ("Selected auxiliary and LED rail", ["One shunt JP_PWR_SEL1, 1–2 AUX or 2–3 MAIN after F1.",
            "JP_LED1 1–2 closes LED branch. J_AUX_IN1 return runs separately to the star."]),
}
