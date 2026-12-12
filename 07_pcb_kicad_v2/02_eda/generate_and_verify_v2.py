"""Generate the Rev P2.1 review bundle with KiCad 10 and bundled Python."""
import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory
from uuid import NAMESPACE_URL, uuid5
from zipfile import ZIP_DEFLATED, ZipFile

from design_v2 import *
from route_v2 import route
from models_v2 import generate_models
from bom_v2 import bom
from vendor_checks_v2 import compare_vendor
from audit_v2 import inspect

NAME = "Robot_6DOF_RPi5_V2"
HERE = Path(__file__).resolve().parent
ROOT_ID = str(uuid5(NAMESPACE_URL, NAME))

def uid(*keys):
    return str(uuid5(NAMESPACE_URL,NAME+":"+"/".join(str(x) for x in keys)))

def quoted(s):
    return json.dumps(str(s),ensure_ascii=False)

def fmt(n):
    return f"{n:.6f}".rstrip("0").rstrip(".") or "0"

def put(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(data,encoding="utf-8",newline="\n")

def reference(ref):
    # KiCad requires an ending number. Functional aliases stay on silk and in the BOM.
    return ref if ref[-1].isdigit() else ref+"1"

def ident(p):
    return "CarrierV2_"+p.ref

def refsym(p):
    return "CarrierV2:"+ident(p)

def group_pins(p):
    return list(dict.fromkeys(t.num for t in p.pads if t.num))

def pin_list(p):
    return [next(t for t in p.pads if t.num==n) for n in group_pins(p)]

def effect(s=.95,tail=""):
    return f'(effects (font (size {s} {s})){tail})'

def property_sch(name,value,x,y,visible=True):
    return f'(property {quoted(name)} {quoted(value)} (at {fmt(x)} {fmt(y)} 0) {effect(.95,"" if visible else " (hide yes)")})'

def pin_placement(p):
    pins=pin_list(p)
    if p.ref.startswith(("MOD","U","NT")) or (p.ref[0] in "CRFD" and len(pins)==2):
        split=(len(pins)+1)//2
    else:
        split=len(pins)
    left,right=pins[:split],pins[split:]
    w=10.16 if p.ref.startswith(("MOD","U","J")) else 5.08
    return w-2.54, max(2.54,(max(len(left),len(right))+1)*1.27),[
        (t,s*w,(2*i-len(pl)+1)*1.27,s) for s,pl in ((-1,left),(1,right)) for i,t in enumerate(pl)]

def lib_symbol(p,name):
    w,h,pins=pin_placement(p)
    s=name.rsplit(":",1)[-1]
    pref=re.match("[A-Za-z]+",p.ref).group()
    if p.ref.startswith("C") and len(pins)==2:
        graphics="".join(f'(polyline (pts (xy {x} -1.5) (xy {x} 1.5)) (stroke (width .3) (type default)) (fill (type none)))'
                         for x in (-.65,.65))
        graphics+="".join(f'(polyline (pts (xy {a} 0) (xy {b} 0)) (stroke (width .25) (type default)) (fill (type none)))'
                          for a,b in ((-2.54,-.65),(.65,2.54)))
    elif not pins:
        graphics='(circle (center 0 0) (radius 1.27) (stroke (width .2) (type default)) (fill (type none)))'
    else:
        graphics=f'(rectangle (start {-w} {fmt(h)}) (end {w} {fmt(-h)}) (stroke (width .20) (type default)) (fill (type background)))'
    symbols=[]
    for t,x,y,side in pins:
        pin=t.pin if len(pins)>2 or p.ref.startswith(("J","U")) else "~"
        symbols.append(f'(pin {t.etype} line (at {fmt(x)} {fmt(-y)} {0 if side<0 else 180}) (length 2.54)'
                       f'(name {quoted(pin)} {effect(.90)}) (number {quoted(t.num)} {effect(.85)}))')
    return (f'(symbol {quoted(name)} (pin_names (offset .48)) (exclude_from_sim no) (in_bom yes) (on_board yes)'
            +property_sch("Reference",pref,0,h+2)+property_sch("Value",p.value,0,-h-2)
            +property_sch("Footprint",refsym(p),0,0,False)+property_sch("Datasheet","",0,0,False)
            +f'(symbol "{s}_0_1" {graphics})(symbol "{s}_1_1" {"".join(symbols)}))')

def flag_lib(name):
    return (f'(symbol {quoted(name)} (power) (exclude_from_sim no) (in_bom no) (on_board yes)'
            +property_sch("Reference","#FLG",0,1.5,False)+property_sch("Value","PWR_FLAG",0,3)
            +'''(symbol "PWR_FLAG_0_1" (polyline (pts (xy 0 0) (xy 0 1.27) (xy -1.27 2.03)
               (xy 0 2.79) (xy 1.27 2.03) (xy 0 1.27)) (stroke (width .2) (type default)) (fill (type none))))
               (symbol "PWR_FLAG_1_1" (pin power_out line (at 0 0 90) (length 0)
               (name "~" (effects (font (size .9 .9)))) (number "1" (effects (font (size .9 .9)))))))''')

def wire(a,b,k):
    return f'(wire (pts (xy {fmt(a[0])} {fmt(a[1])}) (xy {fmt(b[0])} {fmt(b[1])})) (stroke (width 0) (type default)) (uuid {uid("wire",k)}))'

def label(net,x,y,k):
    return f'(label {quoted(net)} (at {fmt(x)} {fmt(y)} 0) {effect(.90," (justify left bottom)")} (uuid {uid("label",k)}))'

def instance(ref,lib,value,fp,x,y,h,part=None):
    flag=part is None
    text=(f'(symbol (lib_id {quoted(lib)}) (at {fmt(x)} {fmt(y)} 0) (unit 1)'
          f'(in_bom {"no" if flag else "yes"}) (on_board yes) (dnp {"yes" if part and part.status=="DNP" else "no"})'
          f'(uuid {uid("sym",ref)})')
    text+=property_sch("Reference",reference(ref),x,y-h-2,not flag)+property_sch("Value",value,x,y+h+2)
    text+=property_sch("Footprint",fp,x,y,False)+property_sch("Datasheet","",x,y,False)
    text+="".join(f'(pin {quoted(n)} (uuid {uid("sympin",ref,n)}))' for n in (group_pins(part) if part else ["1"]))
    return text+f'(instances (project "{NAME}" (path "/{ROOT_ID}" (reference {quoted(reference(ref))}) (unit 1)))))'

def section_text(s,x,y,size):
    return f'(text {quoted(s)} (at {fmt(x)} {fmt(y)} 0) {effect(size," (justify left)")} (uuid {uid("note",s,x,y)}))'

def on_grid(n):
    return round(n/1.27)*1.27

def write_schematic(path):
    blocks=[f'(kicad_sch (version 20231120) (generator "eeschema") (uuid {ROOT_ID})',
            '(paper "A0") (title_block (title "Robot 6-DOF | Raspberry Pi 5 carrier") (rev "P2.1 - REVIEW ONLY"))',
            '(lib_symbols '+'\n'.join(lib_symbol(p,refsym(p)) for p in PARTS.values())+flag_lib("CarrierV2:PWR_FLAG")+')']
    panels=(("Servo","Test"),("Control","Mechanical"),("PS2","UART"),("Audio","Aux"))
    for col,column in enumerate(panels):
        x0=18+col*290
        y=18
        for group in column:
            title,notes=SECTIONS[group]
            blocks.append(section_text(title,x0,y,2.55))
            y+=7
            for note in notes:
                blocks.append(section_text(note,x0,y,1.18))
                y+=3.4
            y+=6
            parts=[p for p in PARTS.values() if p.group==group]
            for off in range(0,len(parts),3):
                row=parts[off:off+3]
                height=max(pin_placement(p)[1] for p in row)
                center=on_grid(y+height)
                for i,p in enumerate(row):
                    x=on_grid(x0+40+93*i)
                    _,h,pins=pin_placement(p)
                    blocks.append(instance(p.ref,refsym(p),p.value,refsym(p),x,center,h,p))
                    for t,dx,dy,side in pins:
                        px,py=x+dx,center+dy
                        k=p.ref+"/"+t.num
                        if t.net:
                            ex=px+side*(24.13 if side<0 else 5.08)
                            blocks.extend([wire((px,py),(ex,py),k),label(t.net,ex,py,k)])
                        elif t.etype!="no_connect":
                            blocks.append(f'(no_connect (at {fmt(px)} {fmt(py)}) (uuid {uid("nc",k)}))')
                y+=2*height+13
            y+=12
    blocks.append(section_text("Power sources and rail continuity flags",18,735,2))
    for i,net in enumerate(FLAGS):
        x,y=on_grid(26+(i%8)*105),on_grid(750+(i//8)*16)
        ref=f"#FLG{i+1:02d}"
        blocks.extend([instance(ref,"CarrierV2:PWR_FLAG","PWR_FLAG","",x,y,3),
                       wire((x,y),(x+7.62,y),ref),label(net,x+7.62,y,ref)])
    blocks.append('(sheet_instances (path "/" (page "1")))\n)')
    put(path,"\n".join(blocks)+"\n")
    put(path.parent/"CarrierV2.kicad_sym",
        '(kicad_symbol_lib (version 20231120) (generator "kicad_symbol_editor")\n'
        +'\n'.join(lib_symbol(p,ident(p)) for p in PARTS.values())+"\n"+flag_lib("PWR_FLAG")+"\n)\n")
    put(path.parent/"sym-lib-table",'(sym_lib_table (version 7) (lib (name "CarrierV2")(type "KiCad")(uri "${KIPRJMOD}/CarrierV2.kicad_sym")(options "")(descr "")))\n')

LAYER_ROWS=[(0,"F.Cu","signal",""),(31,"B.Cu","signal",""),
 (32,"B.Adhes","user","B.Adhesive"),(33,"F.Adhes","user","F.Adhesive"),
 (34,"B.Paste","user",""),(35,"F.Paste","user",""),
 (36,"B.SilkS","user","B.Silkscreen"),(37,"F.SilkS","user","F.Silkscreen"),
 (38,"B.Mask","user",""),(39,"F.Mask","user",""),
 (44,"Edge.Cuts","user",""),(46,"B.CrtYd","user","B.Courtyard"),(47,"F.CrtYd","user","F.Courtyard"),
 (48,"B.Fab","user",""),(49,"F.Fab","user","")]

def xy(pt):
    return " ".join(fmt(x) for x in pt)

def pcb_line(kind,a,b,w,layer,k):
    return f'({kind} (start {xy(a)}) (end {xy(b)}) (stroke (width {fmt(w)}) (type solid)) (layer "{layer}") (uuid {uid(kind,k)}))'

def pcb_text(kind,value,x,y,sz,layer,k,ang=0,hidden=False):
    side=layer[0]
    f=f'(effects (font (size {fmt(sz)} {fmt(sz)}) (thickness {fmt(max(.12,sz*.14))}))'
    f+=(" (justify mirror)" if side=="B" else "")+(" (hide yes)" if hidden else "")+")"
    return f'({kind} {quoted(value)} (at {fmt(x)} {fmt(y)} {ang}) (layer "{layer}") {f} (uuid {uid(kind,k)}))'

def pad_sexpr(p,t,nets,side,library,index,nc):
    layers='"*.Cu" "*.Mask"' if t.drill else f'"{side}.Cu" "{side}.Mask"'+(
        "" if p.ref in ("NT1",) or p.ref.startswith("TP") else f' "{side}.Paste"')
    if t.kind=="np_thru_hole":
        layers='"*.Cu" "*.Mask"'
    flip=p.side=="B"
    x=-t.x if flip else t.x
    y=-t.y if flip and not library else t.y
    angle=" 180" if flip and not library else ""
    drill=f'(drill {fmt(t.drill)})' if t.drill else ''
    n=t.net or nc.get((reference(p.ref),t.num),"")
    printed=("/"+n) if t.net else n
    net=f'(net {nets[n]} {quoted(printed)})' if n and not library else '' 
    return (f'(pad {quoted(t.num)} {t.kind} {t.shape} (at {fmt(x)} {fmt(y)}{angle}) (size {fmt(t.w)} {fmt(t.h)}) {drill}'
            f'(layers {layers}) {net} (uuid {uid("pad",p.ref,index)}))')

def footprint(p,nets,*,library=False,nc=None):
    side="F" if library else p.side
    ident_name=ident(p) if library else refsym(p)
    bits=[f'(footprint {quoted(ident_name)}'+(' (version 20240108) (generator "pcbnew")' if library else ''),
          f'(layer "{side}.Cu")']
    if not library:
        bits+= [f'(at {fmt(p.x)} {fmt(p.y)} {"180" if side=="B" else "0"})',f'(uuid {uid("fp",p.ref)})',
                f'(path "/{ROOT_ID}/{uid("sym",p.ref)}")', '(sheetfile "'+NAME+'.kicad_sch")']
    attrs=["smd" if all(not t.drill for t in p.pads) else "through_hole"]
    if not p.assembly:
        attrs.append("exclude_from_pos_files")
    if library:
        attrs=attrs[:1]
    if p.status=="DNP" and not library:
        attrs.append("dnp")
    bits.append(f'(attr {" ".join(attrs)})')
    properties=(("Reference","REF**" if library else reference(p.ref)),("Value",p.value),
                ("Footprint",""),("Datasheet",""),("Description",""))
    for field,value in properties:
        item=pcb_text("property",value,0,-2 if field=="Reference" else 0,.68,f"{side}.Fab",
                      (p.ref,field),hidden=(field!="Reference"))
        bits.append(item.replace("(property ",f'(property "{field}" ',1))
    x,y,u,v=p.body
    for layer,w in [(f"{side}.CrtYd",.05),(f"{side}.Fab",.10)]:
        pts=[(x,y),(u,y),(u,v),(x,v),(x,y)]
        for i,(a,b) in enumerate(zip(pts,pts[1:])):
            bits.append(pcb_line("fp_line",a,b,w,layer,(p.ref,layer,i)))
    if p.ref=="NT1":
        bits += ['(net_tie_pad_groups "1,2,3")']
        for i,(x,y,u,v,w) in enumerate(STAR_COPPER):
            bits.append(pcb_line("fp_line",(x,y),(u,v),w,"F.Cu",(p.ref,i)))
    bits.extend(pad_sexpr(p,t,nets,side,library,i,nc or {}) for i,t in enumerate(p.pads))
    bits.extend(format_model_sexpr(s) for s in models_for_part(p))
    return "\n".join(bits)+')'

def write_board(path,tracks,vias,nc=None):
    nc=nc or {}
    net_ids={n:i for i,n in enumerate(sorted({t.net for p in PARTS.values() for t in p.pads if t.net}|set(nc.values())),1)}
    data=['(kicad_pcb (version 20240108) (generator "pcbnew")',
        '(general (thickness 1.6) (legacy_teardrops no)) (paper "A3")',
        '(title_block (title "Robot 6-DOF | Pi5 carrier") (rev "P2.1 - REVIEW ONLY"))',
        '(layers '+''.join(f'({i} "{n}" {typ} {quoted(user) if user else ""})' for i,n,typ,user in LAYER_ROWS)+')',
        '''(setup (stackup
          (layer "F.SilkS" (type "Top Silk Screen"))
          (layer "F.Mask" (type "Top Solder Mask"))
          (layer "F.Cu" (type "copper") (thickness 0.07))
          (layer "dielectric 1" (type "core") (thickness 1.46) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))
          (layer "B.Cu" (type "copper") (thickness 0.07))
          (layer "B.Mask" (type "Bottom Solder Mask"))
          (layer "B.SilkS" (type "Bottom Silk Screen"))
          (copper_finish "None") (dielectric_constraints no))
          (pad_to_mask_clearance 0) (allow_soldermask_bridges_in_footprints no)
          (aux_axis_origin 0 90))''',
        '(net 0 "")']
    data.extend(f'(net {i} {quoted(n if n.startswith("unconnected-") else "/"+n)})' for n,i in net_ids.items())
    data.extend(footprint(p,net_ids,nc=nc) for p in PARTS.values())
    pts=[(0,0),(WIDTH,0),(WIDTH,HEIGHT),(0,HEIGHT),(0,0)]
    data.extend(pcb_line("gr_line",a,b,.05,"Edge.Cuts",i) for i,(a,b) in enumerate(zip(pts,pts[1:])))
    data.extend(pcb_text("gr_text",label,x,y,sz,f"{side}.SilkS",i,angle)
                for i,(label,x,y,sz,side,angle) in enumerate(MARKS))
    for i,(net,side,w,a,b) in enumerate(tracks):
        data.append(f'(segment (start {xy(a)}) (end {xy(b)}) (width {fmt(w)}) (layer "{side}.Cu") (net {net_ids[net]}) (uuid {uid("track",i)}))')
    for i,(net,x,y,diam,drill) in enumerate(vias):
        data.append(f'(via (at {fmt(x)} {fmt(y)}) (size {fmt(diam)}) (drill {fmt(drill)}) (layers "F.Cu" "B.Cu") (net {net_ids[net]}) (uuid {uid("via",i)}))')
    data.append(')')
    put(path,"\n".join(data)+"\n")


def write_footprint_library(directory):
    for part in PARTS.values():
        put(directory/"CarrierV2.pretty"/(ident(part)+".kicad_mod"),
            footprint(part,{},library=True)+"\n")
    put(directory/"fp-lib-table",'(fp_lib_table (version 7) (lib (name "CarrierV2")'
        '(type "KiCad")(uri "${KIPRJMOD}/CarrierV2.pretty")(options "")(descr "")))\n')


def write_project(path):
    rules={"min_clearance":.2,"min_track_width":.24,"min_copper_edge_clearance":.35,
           "min_hole_clearance":.25,"min_hole_to_hole":.25,"min_through_hole_diameter":.3,
           "min_via_diameter":.7,"min_via_annular_width":.15,"min_text_height":.65,"min_text_thickness":.12,
           "min_connection":0.0,"min_silk_clearance":.08}
    if path.exists():
        spec = json.loads(path.read_text(encoding="utf-8-sig"))
    else:
        spec = {"meta":{"filename":path.name,"version":1},
                "net_settings":{"meta":{"version":3},"classes":[{"name":"Default","clearance":.2,
                    "track_width":.25,"via_diameter":.72,"via_drill":.30,"wire_width":6}],
                    "netclass_assignments":{},"netclass_patterns":[]}}
    board = spec.setdefault("board",{})
    board.setdefault("design_settings",{}).setdefault("rules",{}).update(rules)
    board.setdefault("ipc2581",{}).update(bom_rev="P2.1",sch_revision="P2.1")
    put(path,json.dumps(spec,indent=2)+"\n")

CAM_LAYERS = ("F.Cu","B.Cu","F.Mask","B.Mask","F.Silkscreen","B.Silkscreen","Edge.Cuts")
RENDERS = (("board_3d_top_iso.png","top","-36,0,30"),
           ("board_3d_top.png","top","0,0,0"),
           ("board_3d_bottom_iso.png","bottom","-35,0,30"))


def native(args, env, accepted=(0,)):
    proc = subprocess.run([str(x) for x in args],env=env,capture_output=True,
                          text=True,encoding="utf-8",errors="replace")
    print(f"> {' '.join(str(x) for x in args)}\n{proc.stdout}{proc.stderr}",flush=True)
    if proc.returncode not in accepted:
        raise RuntimeError(f"KiCad exited with code {proc.returncode}")
    return proc.stdout.strip()


def pin_nets(path):
    data = re.split(r'\n\s*\(nets\b',path.read_text(encoding="utf-8-sig"),maxsplit=1)[1]
    entries = {}
    for block in re.split(r'\(net\s+\(code\s+"[^"]+"\)',data)[1:]:
        net = re.search(r'\(name "([^"]+)"\)',block)[1]
        for ref,pin in re.findall(r'\(node\s*\(ref "([^"]+)"\)\s*\(pin "([^"]+)"\)',block):
            entries[ref,pin] = net
    return entries


def audit_cam(gerbers, archive, files, vias):
    from collections import Counter

    expected = {"PTH":Counter(), "NPTH":Counter()}
    for part in PARTS.values():
        for pad in part.pads:
            if pad.drill:
                kind = "NPTH" if pad.kind == "np_thru_hole" else "PTH"
                point = (pad.drill, round(part.x+pad.x,3), round(HEIGHT-part.y-pad.y,3))
                expected[kind][point] += 1
    for _,x,y,_,drill in vias:
        expected["PTH"][drill,round(x,3),round(HEIGHT-y,3)] += 1
    counts = {}
    for kind in ("PTH","NPTH"):
        path = gerbers/f"{NAME}-{kind}.drl"
        tools, hits = {}, Counter()
        active = None
        for line in path.read_text(encoding="ascii").splitlines():
            if m := re.fullmatch(r"T(\d+)C([.\d]+)",line):
                tools[m[1]] = float(m[2])
            elif m := re.fullmatch(r"T(\d+)",line):
                active = tools[m[1]]
            elif m := re.fullmatch(r"X(-?[.\d]+)Y(-?[.\d]+)",line):
                hits[active,float(m[1]),float(m[2])] += 1
        if hits != expected[kind]:
            raise ValueError(f"{kind} drill mismatch; extra {hits-expected[kind]}, missing {expected[kind]-hits}")
        counts[kind] = sum(hits.values())
    for path in files:
        if archive.read(path.name) != path.read_bytes():
            raise ValueError(f"ZIP payload differs for {path.name}")
        if path.suffix != ".drl":
            data = path.read_text(encoding="ascii")
            if "%TF.FileFunction," not in data or not data.rstrip().endswith("M02*"):
                raise ValueError(f"Missing Gerber metadata or terminator: {path.name}")
    return dict(gerber_layers=len(files)-2,drills=counts,zip_members=len(files),drill_coordinates="matched")


def report(ver, release, expected, tracks, vias, version, vendor_checks, cam_audit, render_sizes, checks_only):
    from collections import Counter
    import csv
    from itertools import combinations
    from PIL import Image

    drc = json.loads((ver/"native_drc.json").read_text(encoding="utf-8-sig"))
    erc = (ver/"native_erc.rpt").read_text(encoding="utf-8-sig")
    errors, warnings = re.search(r"Errors\s+(\d+)\s+Warnings\s+(\d+)",erc).groups()
    counts = {key:len(drc[key]) for key in ("violations","unconnected_items","schematic_parity")}
    drc_codes = Counter(x["type"] for x in drc["violations"])
    vendor_misses = [desc for desc,valid in vendor_checks if not valid]
    totals = Counter()
    with (release/"BOM.csv").open(encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            totals[row["Category"]] += int(row["Qty"])
    misses = [(ref,num,net,actual) for ref,num,net,actual in expected
              if (actual != "/"+net if net else not actual.startswith("unconnected-"))]
    holes = Counter(pad.drill for p in PARTS.values() for pad in p.pads if pad.kind=="np_thru_hole")
    vias_by_net = Counter(net for net, *_ in vias)
    power_vias = {net:vias_by_net[net] for net in (RAW,V,PWR,AUX,G,A,"AMP_5V","LED_5V")}
    models = [model.uri for p in PARTS.values() for model in MODELS[p.ref]]
    missing = [model for model in models if not Path(model.replace(LOCAL,str(HERE/"3dmodels"))).is_file()]
    if missing:
        raise FileNotFoundError(missing)
    collisions = []

    def extent(p):
        x1,y1,x2,y2 = p.body
        return p.x+x1,p.y+y1,p.x+x2,p.y+y2
    for a,b in combinations(PARTS.values(),2):
        x,y,u,v = extent(a)
        q,r,s,t = extent(b)
        if min(u,s)-max(x,q) > .0001 and min(v,t)-max(y,r) > .0001:
            collisions.append((a.ref,b.ref))
    pngs = []
    for file,_,_ in RENDERS:
        path = release/file
        if not checks_only:
            with Image.open(path) as img:
                pngs.append((file,*img.size,img.mode))
    checks = [
        "# Kiểm chứng tự động · Rev P2.1",
        "",
        "**REVIEW ONLY — chưa phát hành gia công.**",
        "",
        f"- KiCad CLI {version}, xác minh bằng --version.",
        f"- ERC native **{errors} lỗi / {warnings} cảnh báo**, dùng --exit-code-violations.",
        f"- DRC native với --schematic-parity **{counts['violations']} violation / "
        f"{counts['unconnected_items']} unconnected / {counts['schematic_parity']} parity**.",
        f"- Loại DRC {dict(drc_codes)}. Báo cáo native giữ nguyên đầu ra.",
        "- Độc lập: XML netlist native ↔ PCB lưu trên đĩa bằng pcbnew, kiểm tất cả chân và nhóm net cố định theo brief. "
        "Xem [tệp kiểm chứng độc lập](independent_parity.json).",
        "",
        "## Các kiểm tra mặc định KiCad 10.0.8 không chạy",
        "",
        "Các mức độ quy tắc của P2 được giữ nguyên. Các check ignore trùng với mặc định KiCad 10.0.8 quan sát được, không thêm exclusion hay tắt quy tắc.",
        "",
        "- ERC: global label xuất hiện một lần và giao bốn nhánh không áp dụng cho schematic dùng local label/wire ngắn. "
        "Kiểm SPICE mặc định bỏ qua vì hồ sơ không dùng mô hình mô phỏng điện. Kiểm bộ lọc footprint mặc định bỏ qua "
        "vì symbol gán trực tiếp thư viện CarrierV2.",
        "- DRC: thiếu courtyard mặc định bỏ qua, nhưng mọi footprint có courtyard và kiểm giao nhau vẫn chạy. "
        "Check track endpoint không ở tâm via mặc định bỏ qua, còn connectivity và clearance của via vẫn chạy. "
        "Không có tuning profile để kiểm. Footprint filter và loại linh kiện so với pad bỏ qua mặc định, "
        "board vẫn được đối soát theo ref, pad, net và mặt lắp.",
        f"- Mã check DRC: {', '.join(row['key'] for row in drc['ignored_checks'])}.",
        "",
        "## Định lượng bộ xuất",
        "",
        f"- Đối chiếu {len(expected)} chân netlist với khai báo. Sai khác {misses}.",
        f"- {len(PARTS)} footprint mặt Top, {len(tracks)} segment, {len(vias)} via.",
        f"- Khoan NPTH theo đường kính mm {dict(holes)}.",
        f"- Via theo net nguồn/hồi, gồm cả nhánh probe và decoupling {power_vias}. Hai bus chính có đường liên tục riêng, không đổi lớp qua via.",
        f"- Giao courtyard / envelope hình chữ nhật {collisions}.",
        f"- {len(models)} lượt gắn model, {len(set(models))} tệp khác nhau. Model thiếu {missing}.",
        f"- BOM cộng Qty {dict(totals)}.",
        f"- Render PNG thực xuất {pngs}.",
        f"- Kích thước raytrace native trước cắt viền {render_sizes}. Cắt giữa 1920 × 1200, không resample.",
        f"- Đối chiếu bản vẽ Eagle hãng {len(vendor_checks)} điểm. Sai khác {vendor_misses}.",
        f"- Đối chiếu CAM của lần xuất này {cam_audit}.",
        "",
        "Đọc kiểm tra hình ảnh ở MANUFACTURING_NOTES.md.",
        "Đọc soát điện và điều kiện phát hành ở rev_p2_minimal_spec.md.",
    ]
    put(ver/"automated_erc_drc_report.md","\n".join(checks)+"\n")
    if int(errors) or int(warnings) or any(counts.values()) or misses or vendor_misses or collisions:
        raise RuntimeError("Review the native and automated reports for failed checks")


def execute(cli, checks_only=False):
    root = HERE.parent
    vendor_checks = compare_vendor(root/"01_specs/vendor")
    bad = [desc for desc,valid in vendor_checks if not valid]
    if bad:
        raise RuntimeError(f"Carrier contacts disagree with the Eagle source: {bad}")
    release = root/"03_manufacturing"
    ver = root/"04_verification"
    gerbers = release/"gerbers"
    for target in (release,ver,gerbers):
        target.mkdir(exist_ok=True)
    stock_dir = cli.parent.parent/"share/kicad/3dmodels"
    stem = HERE/NAME
    project = stem.with_suffix(".kicad_pro")
    schematic = stem.with_suffix(".kicad_sch")
    board = stem.with_suffix(".kicad_pcb")
    netlist = ver/"native_netlist.net"
    xml_netlist = ver/"native_netlist.xml"
    erc = ver/"native_erc.rpt"
    drc = ver/"native_drc.json"
    generate_models(HERE/"3dmodels")
    stock_root = HERE/"3dmodels/kicad-stock"
    stock_files = {m.uri.removeprefix(STOCK+"/") for p in PARTS.values()
                   for m in MODELS[p.ref] if m.uri.startswith(STOCK+"/")}
    for relative in sorted(stock_files):
        installed = stock_dir/relative
        bundled = stock_root/relative
        if not bundled.is_file():
            bundled.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(installed,bundled)
    with TemporaryDirectory(prefix="p21-kicad-") as cfg:
        env = os.environ.copy()
        env.update(KICAD_CONFIG_HOME=cfg,KICAD10_3DMODEL_DIR=str(stock_dir))
        template = cli.parent.parent/"share/kicad/template"
        for table in ("sym-lib-table","fp-lib-table"):
            if (template/table).is_file():
                shutil.copyfile(template/table,Path(cfg)/table)
        version = native([cli,"--version"],env)
        if version != "10.0.8":
            raise ValueError(f"Rev P2.1 was qualified for KiCad CLI 10.0.8, found {version}")
        write_project(project)
        write_schematic(schematic)
        write_footprint_library(HERE)
        native([cli,"sch","export","netlist","--format","kicadsexpr","-o",netlist,schematic],env)
        native([cli,"sch","export","netlist","--format","kicadxml","-o",xml_netlist,schematic],env)
        native([cli,"sch","erc","--exit-code-violations","-o",erc,schematic],env,(0,5))
        loaded = pin_nets(netlist)
        expected = [(p.ref,t.num,t.net,loaded.get((p.ref,t.num),"")) for p in PARTS.values()
                    for t in pin_list(p)]
        nc = {key:net for key,net in loaded.items() if net.startswith("unconnected-")}
        tracks,vias = route()
        write_board(board,tracks,vias,nc=nc)
        native([cli,"pcb","drc","--schematic-parity","--format","json","--exit-code-violations",
                "-o",drc,board],env,(0,5))
        put(ver/"independent_parity.json",json.dumps(inspect(board,xml_netlist),indent=2)+"\n")
        bom(release/"BOM.csv")
        cam_audit = "chưa xuất, chạy với --checks-only"
        render_sizes = []
        if not checks_only:
            # A failed native check must never be followed by fresh manufacturing outputs.
            report(ver,release,expected,tracks,vias,version,vendor_checks,cam_audit,render_sizes,True)
            plot = Path(cfg)/"cam"
            plot.mkdir()
            native([cli,"pcb","export","gerbers","--layers",",".join(CAM_LAYERS),"--use-drill-file-origin",
                    "--subtract-soldermask","-o",plot,board],env)
            native([cli,"pcb","export","drill","--drill-origin","plot","--excellon-separate-th",
                    "-o",plot,board],env)
            plotted = sorted(p for p in plot.iterdir() if p.suffix.lower() in
                             {".gtl",".gbl",".gts",".gbs",".gto",".gbo",".gm1",".drl"})
            if len(plotted) != 9:
                raise RuntimeError(f"Expected seven Gerbers and two drill files: {plotted}")
            manufacturing = [gerbers/p.name for p in plotted]
            for source,destination in zip(plotted,manufacturing,strict=True):
                shutil.copyfile(source,destination)
            with ZipFile(release/(NAME+"_gerbers.zip"),"w",ZIP_DEFLATED) as zipfile:
                for path in manufacturing:
                    zipfile.write(path,path.name)
            with ZipFile(release/(NAME+"_gerbers.zip")) as zipfile:
                if zipfile.testzip() is not None:
                    raise RuntimeError("Failed archive CRC")
                cam_audit = audit_cam(gerbers,zipfile,manufacturing,vias)
            native([cli,"pcb","export","svg","--mode-single","--fit-page-to-board","--exclude-drawing-sheet",
                    "--layers","B.Cu,F.Cu,F.Silkscreen,Edge.Cuts","-o",release/"board_layout_preview.svg",board],env)
            for filename,side,angles in RENDERS:
                from PIL import Image
                raw = Path(cfg)/filename
                # The KiCad 10 raytracer aligns the output buffer to packet boundaries.
                native([cli,"pcb","render","--width","1980","--height","1260","--side",side,
                        "--rotate",angles,"--background","opaque","--quality","high",
                        "--zoom","0.84" if side == "bottom" else "0.88","-o",raw,board],env)
                with Image.open(raw) as img:
                    render_sizes.append((filename,*img.size))
                    if img.width < 1920 or img.height < 1200:
                        raise ValueError(f"KiCad raytrace buffer too small: {img.size}")
                    x,y = (img.width-1920)//2,(img.height-1200)//2
                    img.crop((x,y,x+1920,y+1200)).save(release/filename)
        report(ver,release,expected,tracks,vias,version,vendor_checks,cam_audit,render_sizes,checks_only)


if __name__ == "__main__":
    cli_default = Path(os.environ.get("LOCALAPPDATA",""))/"Programs/KiCad/10.0/bin/kicad-cli.exe"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kicad-cli",type=Path,default=cli_default)
    parser.add_argument("--checks-only",action="store_true")
    args = parser.parse_args()
    execute(args.kicad_cli.resolve(),args.checks_only)


