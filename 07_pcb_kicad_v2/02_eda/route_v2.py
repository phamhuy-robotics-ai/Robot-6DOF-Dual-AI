"""Deterministic two-layer routing from explicit heavy-copper paths and a grid search.

The final clearance and connectivity authority is KiCad native DRC on the PCB.
"""
from collections import defaultdict
from heapq import heappop, heappush
from math import ceil, floor, inf, sqrt

import numpy as np

from design_v2 import A, AUX, AUX_IN, CHANNELS, G, HEIGHT, L, PARTS, PWR, RAW, V, WIDTH, abs_pad

STEP = .25
NX, NY = round(WIDTH/STEP)+1, round(HEIGHT/STEP)+1
GAP = .33
VIA_D, VIA_DRILL = .76, .35
MOVES = ((1,0,1),(-1,0,1),(0,1,1),(0,-1,1),
         (1,1,sqrt(2)),(-1,1,sqrt(2)),(1,-1,sqrt(2)),(-1,-1,sqrt(2)))


def grid(point, layer):
    return (round(point[0]/STEP), round(point[1]/STEP), layer)


def coord(node):
    return node[0]*STEP, node[1]*STEP


def raster(mask, layers, a, b, radius, rectangle=None):
    if rectangle:
        rx, ry = rectangle
    else:
        rx = ry = 0
    x0 = max(0, floor((min(a[0], b[0])-radius-rx)/STEP))
    y0 = max(0, floor((min(a[1], b[1])-radius-ry)/STEP))
    x1 = min(NX, ceil((max(a[0], b[0])+radius+rx)/STEP)+1)
    y1 = min(NY, ceil((max(a[1], b[1])+radius+ry)/STEP)+1)
    x, y = np.ogrid[x0:x1, y0:y1]
    xx, yy = x*STEP-a[0], y*STEP-a[1]
    vx, vy = b[0]-a[0], b[1]-a[1]
    if rectangle:
        distance = np.maximum(abs(xx)-rx,0)**2 + np.maximum(abs(yy)-ry,0)**2
    elif vx or vy:
        t = np.clip((xx*vx+yy*vy)/(vx*vx+vy*vy),0,1)
        distance = (xx-t*vx)**2+(yy-t*vy)**2
    else:
        distance = xx**2+yy**2
    for layer in layers:
        mask[layer,x0:x1,y0:y1] |= distance < radius*radius-1e-9


class Router:
    def __init__(self):
        self.tracks = []
        self.vias = []
        self.pads = defaultdict(list)
        self.obstacles = []
        self.completed = defaultdict(set)
        self.nodes = defaultdict(set)
        for part in PARTS.values():
            for p in part.pads:
                point = (round(part.x+p.x,6), round(part.y+p.y,6))
                layers = (0,1) if p.drill else (0,)
                if p.net:
                    self.pads[p.net].append((point, layers, part.ref, p.num))
                w, h = p.w, p.h
                if p.kind == "np_thru_hole":
                    if part.ref.startswith("H"):
                        w = h = 7
                    elif part.ref == "MOD_PCA1":
                        w = h = 4.6
                rect = None if p.shape == "circle" else (w/2,h/2)
                radius = 0 if rect else w/2
                self.obstacles.append((p.net or "NC",layers,point,point,radius,rect))
        # Reserve the footprint-owned physical net-tie bridges against an unrelated track.
        ox, oy = PARTS["NT1"].x, PARTS["NT1"].y
        from design_v2 import STAR_COPPER
        for x,y,u,v,w in STAR_COPPER:
            self.obstacles.append(("STAR_CORE",(0,),(ox+x,oy+y),(ox+u,oy+v),w/2,None))

    def segment(self, net, layer, width, a, b):
        if a != b:
            self.tracks.append((net,"F" if layer == 0 else "B",width,a,b))
            self.obstacles.append((net,(layer,),a,b,width/2,None))

    def lead(self, net, layer, width, *points, seed=False):
        for a,b in zip(points, points[1:]):
            self.segment(net, layer, width, a, b)
        if seed:
            for point in points:
                self.nodes[net].add((grid(point, layer),point))
                for pad_point,layers,ref,num in self.pads[net]:
                    if point == pad_point and layer in layers:
                        self.completed[net].add((ref,num,pad_point))
                        self.nodes[net].update((grid(point,z),point) for z in layers)

    def via(self, net, point):
        self.vias.append((net,*point,VIA_D,VIA_DRILL))
        self.obstacles.append((net,(0,1),point,point,VIA_D/2,None))

    def mask(self, net, width):
        mask = np.zeros((2,NX,NY), dtype=bool)
        via = np.zeros_like(mask)
        outer = ceil((.40+width/2)/STEP)
        via_outer = ceil((.40+VIA_D/2)/STEP)
        for array, m in ((mask, outer),(via,via_outer)):
            array[:,:m,:] = array[:,-m:,:] = array[:,:,:m] = array[:,:,-m:] = True
        for owner,layers,a,b,r,rect in self.obstacles:
            if owner == net or (owner == "STAR_CORE" and net in (PWR,G,A)):
                continue
            raster(mask,layers,a,b,r+GAP+width/2,rect)
            raster(via,layers,a,b,r+GAP+VIA_D/2,rect)
        # Keep a via clear of every physical drill, including those on the same net.
        for part in PARTS.values():
            for pad in part.pads:
                if pad.drill:
                    pt = (part.x+pad.x,part.y+pad.y)
                    raster(via,(0,1),pt,pt,pad.drill/2+VIA_DRILL/2+.32)
        for owner,x,y,d,drill in self.vias:
            pt = (x,y)
            raster(via,(0,1),pt,pt,drill/2+VIA_DRILL/2+.32)
        return mask, np.any(via,axis=0)

    def join(self, net, width, source, targets=None):
        point,layers,ref,num = source
        mask, via = self.mask(net,width)
        if targets is None:
            targets = self.nodes[net]
        goals = {node:end for node,end in sorted(targets) if not mask[node[2],node[0],node[1]]}
        starts = [idx for z in layers if not mask[z,(idx:=grid(point,z))[0],idx[1]]]
        if not starts or not goals:
            raise ValueError(f"No endpoint for {net} at {ref}.{num} {point}: starts={starts}, targets={list(targets)[:10]}")
        chain = find_path(mask,via,starts,goals)
        if not chain:
            raise ValueError(f"No route for {net} at {ref}.{num} {point}")
        self.segment(net,chain[0][2],width,point,coord(chain[0]))
        start = prev = chain[0]
        direction = None
        for node in chain[1:]:
            delta = tuple(a-b for a,b in zip(node,prev))
            if node[2] != prev[2]:
                self.segment(net,prev[2],width,coord(start),coord(prev))
                self.via(net,coord(node))
                start, direction = node, None
            elif delta != direction:
                self.segment(net,prev[2],width,coord(start),coord(prev))
                start, direction = prev, delta
            prev = node
        self.segment(net,prev[2],width,coord(start),coord(prev))
        self.segment(net,prev[2],width,coord(prev),goals[prev])
        self.completed[net].add((ref,num,point))
        self.nodes[net].update((grid(point,z),point) for z in layers)
        self.nodes[net].update((node,coord(node)) for node in chain[::4])

    def connect_pad(self, net, width, ref, num, targets=None):
        source = next(pad for pad in self.pads[net] if pad[2:] == (ref,str(num)))
        self.join(net,width,source,targets)

    def net(self, net, width, first=None):
        pads = self.pads[net]
        if not self.nodes[net]:
            source = next(p for p in pads if p[2:] == first) if first else pads[0]
            pt,layers,ref,num = source
            self.nodes[net].update((grid(pt,z),pt) for z in layers)
            self.completed[net].add((ref,num,pt))
        remaining = [p for p in pads if (p[2],p[3],p[0]) not in self.completed[net]]
        while remaining:
            def distance(pad):
                x,y = pad[0]
                return min((x-a)**2+(y-b)**2 for _,(a,b) in self.nodes[net])
            source = min(remaining,key=distance)
            local_branches = {"C8", "MOD_PCA1", "U1"}
            branch_width = min(width,.43) if source[2] in local_branches else width
            self.join(net,branch_width,source)
            remaining.remove(source)


def find_path(mask, via, starts, goals):
    # Octile lower bound to the nearest end; weighted search favours short routes.
    end = [(a,b) for a,b,_ in goals]
    xmin,xmax = min(a for a,b in end),max(a for a,b in end)
    ymin,ymax = min(b for a,b in end),max(b for a,b in end)

    def h(x,y):
        dx,dy = max(xmin-x,0,x-xmax),max(ymin-y,0,y-ymax)
        return 1.35*(max(dx,dy)+.4142*min(dx,dy))

    heap = [(h(x,y),0,(x,y,z)) for x,y,z in starts]
    heap.sort()
    distance = dict.fromkeys(starts,0)
    previous = {}
    while heap:
        _,cost,node = heappop(heap)
        if cost != distance[node]:
            continue
        if node in goals:
            path = [node]
            while node in previous:
                node = previous[node]
                path.append(node)
            return path[::-1]
        x,y,z = node
        for dx,dy,length in MOVES:
            ax,ay = x+dx,y+dy
            if mask[z,ax,ay] or (dx and dy and (mask[z,ax,y] or mask[z,x,ay])):
                continue
            other = (ax,ay,z)
            g = cost+length+(0.015 if z else 0)
            if g < distance.get(other,inf):
                distance[other], previous[other] = g,node
                heappush(heap,(g+h(ax,ay),g,other))
        if not via[x,y] and not mask[1-z,x,y]:
            other = (x,y,1-z)
            g = cost+20
            if g < distance.get(other,inf):
                distance[other], previous[other] = g,node
                heappush(heap,(g+h(x,y),g,other))
    return None


def route():
    r = Router()
    p = abs_pad
    # Main servo delivery stays on the indicated layer from the source terminal to the bus.
    r.lead(RAW,0,6.2,p("J_PWR1",2),(15.7,29.2),p("F1",1),seed=True)
    r.lead(V,1,6.2,p("F1",2),(24.8,46.7),(24.8,21.5),
           (30,21.5),(47,21.5),(65,21.5),(83.04,21.5),seed=True)
    r.lead(PWR,0,6.2,p("J_PWR1",1),(8,12.2),(21,12.2),(40,12.2),
           (56,12.2),(72,12.2),(85.58,12.2),seed=True)
    for i,ch in enumerate(CHANNELS,1):
        ref = f"J{i}"
        x,y = p(ref,2)
        r.lead(V,1,1.5,(x,y),(x,21.5),seed=True)
        x,y = p(ref,3)
        r.lead(PWR,0,1.5,(x,y),(x,12.2),seed=True)
    # J1 power joins at the left of the cross-board segment.
    r.lead(V,1,6.2,(16.54,21.5),(24.8,21.5),seed=True)
    # Reserve the two bulk capacitor returns and the fused MAIN selector tap.
    r.lead(V,1,1.5,p("C2",1),(16,21.5),seed=True)
    r.lead(PWR,0,1.5,p("C2",2),(21,12.2),seed=True)
    r.connect_pad(V,1.15,"JP_PWR_SEL1",3)
    # Route the dedicated auxiliary input return to the tie before joining servo ground.
    star = p("NT1",1)
    r.connect_pad(PWR,1.5,"J_AUX_IN1",2,{(grid(star,0),star)})
    r.connect_pad(PWR,1.5,"NT1",1,
                  {(grid(q,0),q) for q in (p("J_PWR1",1),(8,12.2),(21,12.2),(40,12.2))})
    r.lead(G,0,.60,p("C9",1),(46.5,60.5),p("MOD_STM1",22),seed=True)
    r.lead(AUX,0,.85,p("C9",2),(49,60.5),p("MOD_STM1",23),seed=True)
    r.lead(A,0,1.2,p("NT1",3),seed=True)
    r.connect_pad(A,1.2,"MOD_AMP1",2)
    r.connect_pad(A,1.2,"C7",2)
    r.connect_pad(G,.82,"NT1",2)
    r.connect_pad(G,.60,"MOD_STM1",19)
    r.lead(G,1,.65,p("MOD_STM1",19),p("MOD_STM1",20),seed=True)
    r.lead(L,1,.58,p("MOD_STM1",21),seed=True)
    r.connect_pad(L,.43,"TP3",1)
    # Carry the two rightmost servo signals over V_SERVO before the dense PCA fanout.
    r.lead("PWM10",1,.31,p("J5",1),(67.25,7.05),(67.25,16.75),seed=True)
    r.via("PWM10",(67.25,16.75))
    r.lead("PWM10",0,.31,(67.25,16.75),(67.25,47.15),p("MOD_PCA1",111),seed=True)
    r.lead("PWM15",1,.31,p("J6",1),(81,7.5),(81,16.25),seed=True)
    r.via("PWM15",(81,16.25))
    r.lead("PWM15",0,.31,(81,16.25),(81,42),(83.34,44.34),p("MOD_PCA1",116),seed=True)
    groups = (
        (AUX_IN,1.1),(AUX,1.15),("LED_FUSED",.85),("LED_5V",.85),("AMP_5V",.95),
        (A,1.20),(RAW,1.1),(PWR,.57),(V,.57),
        ("3V3_PS2",.6),(L,.58),(G,.63),
        *((f"PWM{n}",.31) for n in CHANNELS),
        ("PCA_OE_N",.32),("I2C1_SCL",.32),("I2C1_SDA",.32),
        ("PI_BCLK",.32),("PI_LRC",.32),("PI_DIN",.32),
        ("PI_TX",.32),("PI_RX",.32),("STM_TX",.32),("STM_RX",.32),
        ("PS2_ATT_N",.31),("PS2_CLK",.31),("PS2_DAT_STM",.31),("PS2_DAT_CABLE",.31),("PS2_CMD",.31),
        ("SERVO_LED_A",.31),("PS2_LED_A",.31),
    )
    assert {net for net,width in groups} == set(r.pads)
    priority = (L, "PCA_OE_N", "I2C1_SCL", "I2C1_SDA", "PI_TX","PI_RX","STM_RX","STM_TX","PI_DIN", "PI_LRC", "PI_BCLK",
                "PS2_CMD","PS2_ATT_N","PS2_CLK","PS2_DAT_STM","PS2_DAT_CABLE",
                AUX, AUX_IN, "AMP_5V", "LED_FUSED", "LED_5V",
                *(f"PWM{ch}" for ch in CHANNELS),
                "PS2_LED_A","SERVO_LED_A")
    for net,width in sorted(groups,key=lambda item: priority.index(item[0]) if item[0] in priority else len(priority)):
        print(f"Routing {net}", flush=True)
        r.net(net,width,("NT1","3") if net == A else ("NT1","2") if net == G else None)
    # This grid tail extends beyond an existing ground junction on F.Cu.
    redundant_tail = (G,"F",.43,(39,57.25),(39.25,57))
    return [track for track in r.tracks if track != redundant_tail],r.vias
