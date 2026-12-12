"""Mechanical placeholders for parts without a stock KiCad model."""
from pathlib import Path
from math import cos, pi, sin


def vector(*values):
    return " ".join(f"{value/2.54:.6f}" for value in values)


def box(x,y,z,a,b,c,color):
    return (f"Transform {{ translation {vector(x,y,z)} children [ Shape {{ appearance "
            f"Appearance {{ material Material {{ diffuseColor {color} }} }} "
            f"geometry Box {{ size {vector(a,b,c)} }} }} ] }}")


def cylinder(x,y,z,r,h,color,axis="z",n=32):
    # KiCad renders IndexedFaceSet primitives reliably.
    pts = []
    for end in (-1,1):
        for i in range(n):
            angle = 2*pi*i/n
            a,b,c = r*cos(angle),r*sin(angle),end*h/2
            if axis == "x":
                a,b,c = c,a,b
            pts.append(vector(x+a,y+b,z+c))
    faces = [tuple(reversed(range(n))),tuple(range(n,n*2))]
    faces += [(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
    indices = ", ".join(" ".join(map(str,face))+" -1" for face in faces)
    return (f"Shape {{ appearance Appearance {{ material Material {{ diffuseColor {color} }} }} "
            f"geometry IndexedFaceSet {{ creaseAngle 0.65 coord Coordinate {{ point [ "
            f"{', '.join(pts)} ] }} coordIndex [ {indices} ] }} }}")


def generate_models(directory: Path):
    directory.mkdir(exist_ok=True)

    def write(name,shapes):
        (directory/(name+".wrl")).write_text("#VRML V2.0 utf8\n"+"\n".join(shapes)+"\n",encoding="utf-8")

    copper, silver = ".72 .48 .22", ".72 .75 .77"
    for name,dia,h,pitch in (("Cap_2200u_10x20p5",10,20.5,5),("Cap_470u_8x12p5",8,12.5,3.5)):
        write(name,[cylinder(pitch/2,0,h/2,dia/2,h,".09 .12 .19"),
                    cylinder(pitch/2,0,h+.03,dia/2-.22,.06,silver),
                    box(pitch/2+dia/2-.25,0,h/2,.48,dia*.28,h*.92,".73 .75 .71"),
                    *[cylinder(x,0,-.45,.30,2.4,silver) for x in (0,pitch)]])
    write("KF301_5p08",[
        box(2.54,.30,5,10.16,7.6,10,".07 .46 .23"),
        *[primitive for x in (0,5.08) for primitive in
          (cylinder(x,0,9.97,1.6,.16,silver),box(x,0,10.06,2.3,.32,.075,".12 .13 .14"),
           box(x,-3.49,4.1,3.35,.075,3.65,".10 .12 .13"),cylinder(x,0,-.55,.47,3.8,copper))]])
    write("Fuse_5x20",[cylinder(0,0,6.4,2.48,14.1,".82 .85 .81","x"),
                      *[cylinder(x,0,6.4,2.51,3,silver,"x") for x in (-8.5,8.5)]])
    for name,w,h in (("RUEF110",7.4,14.2),("RUEF135",8.9,13.5)):
        write(name,[box(2.54,0,(h+3)/2,w,2.7,h-3,".76 .63 .16"),
                    *[cylinder(x,0,1,.255,6,silver) for x in (0,5.08)]])

    # Eagle PID 3006: X' = 16.51 - X and Y' = 2.54 - Y for the module model.
    # The PCB top is at 12.64 mm on the provisional 8.5 mm socket stack.
    write("Module_Adafruit3006_MAX98357A",[
        box(7.62,-6.985,11.84,17.78,19.05,1.6,".20 .17 .45"),
        box(7.62,0,9.77,17.78,2.5,2.54,".09 .09 .10"),
        *[box(i*2.54,0,8.8,.63,.63,7,".72 .57 .22") for i in range(7)],
        box(7.62,-5.08,13.02,3,3,.76,".09 .09 .11"),
        box(7.62,-12.95,16.84,7,6.4,8.4,".07 .28 .62"),
        *[primitive for x in (5.92,9.42) for primitive in
          (cylinder(x,-12.95,21.05,1.2,.13,silver),
           box(x,-16.17,15.5,2.5,.08,3,".09 .10 .11"))],
        *[primitive for x in (1.27,13.97) for primitive in
          (cylinder(x,-13.97,12.68,1.7,.08,".73 .56 .22"),
           cylinder(x,-13.97,12.74,1.24,.08,".10 .10 .13"))]])

    write("LED_Green_5mm",[
        cylinder(1.27,0,1.50,2.50,.45,".09 .49 .07"),
        cylinder(1.27,0,4.25,2.25,5.10,".05 .63 .10"),
        cylinder(1.27,0,7.0,1.90,.50,".06 .66 .12"),
        cylinder(1.27,0,7.40,1.36,.30,".08 .63 .14"),
        *[box(x,0,-.3,.50,.50,4.6,silver) for x in (0,2.54)]])

    # Eagle geometry and populated contact coordinates, in the module footprint's axes.
    from design_v2 import pwm_x
    pca = [box(29.21,6.223,11.84,62.23,25.4,1.60,".045 .13 .48"),
           box(29.21,6.477,13.27,9.6,4.4,1.25,".08 .08 .095"),
           box(29.21,15.113,16.8,7.6,7.2,8.3,".06 .29 .62"),
           cylinder(9.906,14.732,17.65,3.9,10,".10 .11 .15"),
           cylinder(9.906,14.732,22.68,3.7,.06,silver),
           box(4.953,14.2875,12.93,.95,1.8,.56,".095 .08 .06")]
    for x in (1.27,57.15):
        for y in (15.748,-3.302):
            pca += [cylinder(x,y,5.52,2.25,11.04,".85 .84 .74",n=6),
                    cylinder(x,y,13.5,2.13,1.6,silver),
                    box(x,y,14.35,2.6,.29,.065,".13 .14 .17"),
                    box(x,y,14.35,.29,2.6,.065,".13 .14 .17")]
    for x in (27.51,31.01):
        pca.append(cylinder(x,15.113,21.0,1.24,.08,silver))
    for i in range(5):
        y = 2.54*(i+1)
        pca += [box(58.42,y,9.77,2.45,2.45,2.54,".10 .10 .12"),
                box(58.42,y,10.58,.62,.62,4.88,".78 .62 .28")]
    for x in pwm_x:
        pca += [box(x,0,9.77,2.44,2.44,2.54,".10 .10 .12"),
                box(x,0,10.4,.62,.62,4.8,".78 .62 .28")]
    for gx in (5.08,17.78,30.48,43.18):
        for y,color in ((0,".72 .57 .07"),(-2.54,".58 .085 .06"),(-5.08,".09 .09 .10")):
            pca.append(box(gx+3.81,y,13.91,10.10,2.47,2.54,color))
            pca.extend(box(gx+2.54*i,y,16.5,.64,.64,7.72,".78 .62 .28") for i in range(4))
    pca.extend(box(38.989+2.54*i,16.605,12.7,1.25,1.65,.12,".85 .67 .28") for i in range(6))
    write("Module_Adafruit815_PCA9685",pca)

