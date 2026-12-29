"""The robot. Outlines are traced in pixels of the front render (1224 px wide view):
X = px - 612, Z = 943 - py. 'R' parts are traced (image left); 'L' parts are their mirror."""
import numpy as np
from geom import *

HEIGHT_M = 0.60
SCALE = HEIGHT_M / 935.0

class Node:
    def __init__(s, name, parent, pivot=None, mesh=None, mat=None, ex=(0, 0, 0), joint=None):
        s.name, s.parent, s.mesh, s.mat, s.joint = name, parent, mesh, mat, joint
        s.ex = np.asarray(ex, float)
        if pivot is None:
            pivot = (mesh[0].min(0)+mesh[0].max(0))/2 if mesh is not None else parent.pivot
        s.pivot = np.asarray(pivot, float); s.children = []; s.uv = None
        if parent: parent.children.append(s)
    def walk(s):
        yield s
        for c in s.children: yield from c.walk()

_names = {}
def part(name, parent, mesh, mat, ex=(0, 0, 0)):
    _names[name] = _names.get(name, 0)+1
    if _names[name] > 1: name = f"{name}.{_names[name]-1:03d}"
    return Node(name, parent, mesh=mesh, mat=mat, ex=ex)
def empty(name, parent, pivot, ex=(0, 0, 0)): return Node(name, parent, pivot=pivot, ex=ex)
def joint(name, parent, c, axis, lo, hi, zone, halfw, ex=(0, 0, 0)):
    return Node(name, parent, pivot=c, ex=ex, joint=dict(axis=unit(np.array(axis, float)), design=(lo, hi), zone=zone, halfw=halfw))

def XZ(px, py): return (px-612, 943-py)
def O(pts, k=1, **kw):
    return smooth_outline([(k*(px-612), 943-py) for px, py in pts], **kw)
def lerp_k(z0, z1, k0, k1): return lambda z, y=0: float(np.interp(z, [z0, z1], [k0, k1]))

def zslab(outline_xy, z0, z1, bevel=5, top_inset=0):
    b = min(bevel, (z1-z0)*.45)
    P = np.asarray(outline_xy, float)
    V, F = slab(P, z0, z1, bevel=b)
    V = V[:, [0, 2, 1]].copy()
    if top_inset:
        c = (P.min(0)+P.max(0))/2; half = (P.max(0)-P.min(0))/2
        t = ((V[:, 2]-z0)/(z1-z0))[:, None]
        V[:, :2] = c + (V[:, :2]-c)*(1 - t*top_inset/half)
    return fix(V, F)

def led_lens(name, parent, c, normal, r, ex=(0, 0, 0)):
    c = np.array(c, float); n = unit(np.array(normal, float)); ex = np.array(ex, float)
    part(name+"_Housing", parent, lathe(c, n, [(r*.7, -14), (r, -10), (r, 3), (r*.92, 8), (r*.74, 8), (r*.7, 3)]), 'black', ex)
    part(name+"_LEDRing", parent, ring(c+n*6, n, r*.71, r*.5, 7), 'led_blue', ex+n*22)
    part(name+"_Cap", parent, lathe(c, n, [(0, -4), (r*.49, -4), (r*.49, 6), (r*.36, 11), (0, 13)]), 'navy', ex+n*44)

def bolts(name, parent, c, axis, radius, n=4, r=4, ex=(0, 0, 0)):
    u, v, a = basis(axis)
    for i in range(n):
        t = 2*np.pi*(i+.5)/n
        part(name, parent, cyl(np.array(c)+radius*(np.cos(t)*u+np.sin(t)*v), a, r, 7, 1.2, 10), 'silver', ex)

def interface(name, parent, c, axis, r, ex=(0, 0, 0)):
    """modular coupling: flange, spigot, bolt circle and alignment pin"""
    c = np.array(c, float); a = unit(np.array(axis, float)); ex = np.array(ex, float)
    part(name+"_Flange", parent, ring(c, a, r, r*.45, 8), 'silver', ex)
    part(name+"_Spigot", parent, ring(c+a*7, a, r*.43, r*.22, 8), 'gunmetal', ex)
    bolts(name+"_Bolt", parent, c+a*5, a, r*.72, 4, max(2.2, r*.09), ex)
    u = basis(a)[0]
    part(name+"_KeyPin", parent, cyl(c+a*9+u*r*.72, a, max(2, r*.07), 12, 1, 8), 'copper', ex)

def servo(name, parent, c, axis, size=44, ex=(0, 0, 0)):
    c = np.array(c, float); u, v, a = basis(axis); s = size
    R = np.stack([u, v, a], 1)
    part(name+"_Case", parent, box(c, (s*.85, s, s*.75), 4, R), 'gunmetal', ex)
    part(name+"_Horn", parent, cyl(c+a*s*.45, a, s*.3, s*.16), 'silver', np.array(ex)+a*30)
    part(name+"_Label", parent, box(c+v*s*.52, (s*.5, 3, s*.3), 1, R), 'led_blue', ex)

def hinge(name, prox, dist, c, axis, r, w, up, down, up_len, down_len, ex_up=(0, 0, 0)):
    """clevis on the proximal node, tongue on the distal joint node, one pin on the axis"""
    c = np.array(c, float); a = unit(np.array(axis, float)); t = w*.17
    up = unit(np.array(up, float)); down = unit(np.array(down, float))
    for i, s in enumerate((-1, 1)):
        side = "AB"[i]
        part(f"{name}_Fork{side}", prox, cyl(c+a*s*(w/2-t/2), a, r, t), 'black', ex_up)
        part(f"{name}_Cap{side}", prox, ring(c+a*s*(w/2+2), a, r*.62, r*.34, 5), 'silver', np.array(ex_up)+a*s*28)
        part(f"{name}_CapLED{side}", prox, cyl(c+a*s*(w/2+2.5), a, r*.33, 6), 'led_blue', np.array(ex_up)+a*s*44)
    def beam(d, start, length, width, thick):
        side = unit(np.cross(a, d)); R = np.stack([a, side, d], 1)
        return box(c+d*(start+length/2), (width, thick, length), 4, R)
    if up_len > 0: part(name+"_Yoke", prox, beam(up, r*.98, up_len, w, r*1.25), 'gunmetal', ex_up)
    part(name+"_Pin", prox, cyl(c, a, r*.26, w+5, 1, 16), 'silver', np.array(ex_up)+a*(w+20))
    inner = w-2*t-3
    part(name+"_Tongue", dist, ring(c, a, r*.86, r*.29, inner), 'gunmetal')
    part(name+"_Bearing", dist, ring(c, a, r*.5, r*.29, inner+1.5), 'silver', (0, 0, -18))
    if down_len > 0: part(name+"_Stem", dist, beam(down, r*.8, down_len, inner, r*1.05), 'black')

def rib_stack(name, parent, A, B, w, d, n=3, ex=(0, 0, 0)):
    A = np.array(A, float); B = np.array(B, float); z = unit(B-A); L = np.linalg.norm(B-A)
    y = unit(np.cross(z, V3(1, 0, 0))); x = np.cross(y, z); R = np.stack([x, y, z], 1)
    part(name+"_Core", parent, cyl((A+B)/2, z, min(w, d)*.3, L), 'gunmetal', ex)
    h = L/n
    for i in range(n):
        part(name+"_Rib", parent, box(A+z*h*(i+.5), (w, d, h*.62), 4, R), 'black', ex)

def pod(name, parent, outline, y0, front, back, bevel=22, dfn=None, ex=(0, 0, 0), mat='white', gap=1.2):
    """armour pod as two hollow shells (front/back) so that servos and wiring sit inside"""
    ex = np.array(ex, float)
    part(name+"_ShellFront", parent, cup(outline, front-gap, -1, y0-gap, bevel, 7, dfn), mat, ex+(0, -95, 0))
    part(name+"_ShellBack", parent, cup(outline, back-gap, 1, y0+gap, bevel, 7, dfn), mat, ex+(0, 95, 0))

# ------------------------------------------------------------------ head
def build_head(neck):
    head = empty("MOD_Head", neck, (0, 0, 712), ex=(0, 0, 150))
    outline = superoutline(0, 804, 171, 105, n=3.5, m=96)
    def headd(z, s): return float(np.interp(z, [699, 740, 804, 868, 909], [.8, .96, 1, .96, .8] if s < 0 else [.7, .93, 1, .93, .7]))
    part("Head_ShellFront", head, cup(outline, 134, -1, -1, 62, 8, headd), 'white', (0, -250, 0))
    part("Head_ShellBack", head, cup(outline, 136, 1, 1, 112, 8, headd), 'white', (0, 170, 0))
    part("Head_SeamBand", head, _band(superoutline(0, 804, 172.5, 106.5, 3.5, 96), superoutline(0, 804, 160, 95, 3.5, 96), -2.5, 2.5), 'silver')
    part("Head_ScreenBezel", head, slab(superoutline(0, 801, 157, 87, 3.8, 96), -138, -128, 3), 'black', (0, -340, 0))
    sc = part("Head_FaceScreen", head, slab(superoutline(0, 801, 149, 80, 3.6, 96), -143, -137, 2), 'screen_face', (0, -410, 0))
    sc.uv = (-150, 150, 723, 881)      # crop of the reference in X/Z
    # top camera module
    part("Head_CameraMount", head, box((0, -78, 905), (60, 44, 18), 5), 'gunmetal', (0, 0, 70))
    part("Head_CameraBody", head, slab(O([(562, 12), (663, 12), (666, 50), (560, 50)], step=8), -112, -52, 10), 'black', (0, 0, 110))
    for i, (px, r) in enumerate([(588, 13), (616, 13), (641, 5)]):
        x, z = XZ(px, 31)
        part(f"Head_CameraLens{i}_Bezel", head, ring((x, -114, z), (0, -1, 0), r, r*.62, 7), 'silver', (0, -45, 110))
        part(f"Head_CameraLens{i}_Glass", head, lathe((x, -112, z), (0, -1, 0), [(0, -2), (r*.63, -2), (r*.63, 3), (0, 6)]), 'glass', (0, -80, 110))
    # ear speaker pods
    for k, sd in ((-1, "R"), (1, "L")):
        n = (k, 0, 0); c = lambda x: (k*x, 12, 800)
        part(f"Head_Ear{sd}_Ring", head, ring(c(171), n, 77, 50, 18, 5), 'white', (k*110, 0, 0))
        part(f"Head_Ear{sd}_Trim", head, ring(c(183), n, 70, 46, 7), 'black', (k*135, 0, 0))
        part(f"Head_Ear{sd}_VioletLED", head, ring(c(191), n, 64, 50, 9), 'led_violet', (k*160, 0, 0))
        part(f"Head_Ear{sd}_Housing", head, ring(c(204), n, 57, 40, 18, 4), 'black', (k*185, 0, 0))
        part(f"Head_Ear{sd}_BlueLED", head, ring(c(214), n, 47, 32, 9), 'led_blue', (k*215, 0, 0))
        part(f"Head_Ear{sd}_Cap", head, lathe(c(204), n, [(0, 0), (33, 0), (33, 12), (24, 18), (0, 21)]), 'navy', (k*245, 0, 0))
        part(f"Head_Speaker{sd}_Frame", head, ring(c(152), n, 46, 30, 22), 'silver', (k*60, 0, 0))
        part(f"Head_Speaker{sd}_Cone", head, lathe(c(152), n, [(8, -6), (30, 6), (31, 9), (9, -2)]), 'black', (k*75, 0, 0))
    # rear vent
    part("Head_RearPanel", head, slab(O([(548, 76), (676, 76), (684, 206), (540, 206)]), 120, 143, 9), 'black', (0, 260, 0))
    for i in range(5):
        part("Head_RearLouvre", head, box((0, 145, 832-i*17), (96, 8, 7), 2), 'gunmetal', (0, 290, 0))
    # internals
    part("Head_MainboardPCB", head, box((0, -55, 800), (190, 8, 112), 2), 'pcb', (0, -90, 0))
    for x, z, w, h in [(-50, 815, 46, 46), (25, 828, 38, 24), (55, 782, 28, 36), (-10, 768, 60, 14)]:
        part("Head_Chip", head, box((x, -63, z), (w, 9, h), 2), 'black', (0, -105, 0))
    part("Head_Heatsink", head, box((0, -35, 800), (80, 26, 66), 2), 'silver', (0, -50, 0))
    for i in range(6): part("Head_HeatsinkFin", head, box((-33+i*13, -14, 800), (4, 18, 66), 1), 'silver', (0, -50, 0))
    part("Head_Microphone", head, box((0, 55, 862), (60, 40, 30), 6), 'gunmetal', (0, 60, 60))
    part("Head_Wiring", head, tube([(-40, -45, 760), (-22, 10, 735), (-8, 15, 710)], 4), 'copper', (0, 40, 0))
    interface("Head_NeckSocket", head, (0, 4, 712), (0, 0, -1), 26, (0, 0, -55))
    part("Head_ChinPlate", head, zslab(superoutline(0, 0, 60, 46, 3, 40), 700, 710, 3), 'black', (0, 0, -30))
    return head

def _band(outer, inner, y0, y1):
    n = len(outer); V = []
    for P, y in ((outer, y0), (outer, y1), (inner, y1), (inner, y0)):
        V += [(x, y, z) for x, z in P]
    F = []
    for r in range(4):
        a, b = r*n, ((r+1) % 4)*n
        for i in range(n):
            j = (i+1) % n
            F += [(a+i, a+j, b+j), (a+i, b+j, b+i)]
    return fix(V, F)

# ------------------------------------------------------------------ torso
def build_torso(waist):
    torso = empty("MOD_Torso", waist, (0, 0, 366), ex=(0, 0, 70))
    outline = O([(508, 262), (716, 262), (736, 280), (762, 302), (770, 390), (762, 455), (733, 505), (692, 546),
                 (676, 578), (548, 578), (532, 546), (491, 505), (462, 455), (454, 390), (462, 302), (488, 280)])
    def depth(z, sign): return float(np.interp(z, [363, 430, 500, 610, 681], [.62, .84, 1, .96, .72]))
    part("Torso_ShellFront", torso, cup(outline, 116, -1, -1.5, 36, 8, depth), 'white', (0, -290, 0))
    part("Torso_ShellBack", torso, cup(outline, 96, 1, 1.5, 48, 8, depth), 'white', (0, 200, 0))
    part("Torso_SeamBand", torso, _band(outline*[1.012, 1.004]-[0, 1.9], outline*[.92, .95]+[0, 23.5], -2.5, 2.5), 'black')
    part("Torso_ScreenFrame", torso, slab(superoutline(1, 527, 137, 99, 5, 96), -137, -100, 8), 'black', (0, -390, 0))
    sc = part("Torso_Touchscreen", torso, slab(superoutline(1, 527, 128, 91, 6, 96), -145, -136, 2), 'screen_chest', (0, -480, 0))
    sc.uv = (-127, 129, 436, 618)
    part("Torso_TriangleBezel", torso, slab(O([(576, 524), (649, 524), (653, 533), (619, 576), (606, 576), (572, 533)], step=8), -112, -88, 4), 'black', (0, -290, -20))
    part("Torso_TriangleLED", torso, slab(O([(579, 526), (646, 526), (613, 574)], cut=.12, step=6), -118, -108, 2), 'led_blue', (0, -350, -20))
    part("Torso_TriangleInner", torso, slab(O([(596, 536), (629, 536), (613, 559)], cut=.1, step=5), -120, -115, 1), 'navy', (0, -390, -20))
    part("Torso_Collar", torso, ring((0, 4, 682), (0, 0, 1), 72, 44, 14), 'black', (0, 0, 40))
    part("Torso_NeckCameraBody", torso, box((0, -92, 667), (64, 34, 42), 8), 'black', (0, -240, 60))
    part("Torso_NeckCameraBezel", torso, ring((0, -110, 667), (0, -1, 0), 14, 8, 8), 'silver', (0, -270, 60))
    part("Torso_NeckCameraGlass", torso, cyl((0, -110, 667), (0, -1, 0), 8, 6), 'glass', (0, -295, 60))
    for k, sd in ((-1, "R"), (1, "L")):
        part(f"Torso_TopTrim{sd}", torso, tube([(k*92, -66, 682), (k*128, -56, 666), (k*152, -38, 636)], 7), 'navy', (k*40, -230, 40))
        interface(f"Torso_ShoulderSocket{sd}", torso, (k*156, 8, 611), (k, 0, 0), 56, (k*45, 0, 0))
        part(f"Torso_FlankPanel{sd}", torso, slab(O([(700, 405), (756, 395), (746, 470), (704, 535), (680, 535), (706, 470)], k), 58, 90, 6), 'black', (k*30, 285, 0))
    # back details
    part("Torso_BackPlate", torso, slab(O([(540, 312), (684, 312), (702, 330), (698, 470), (672, 496), (552, 496), (526, 470), (522, 330)]), 88, 108, 8), 'white', (0, 290, 0))
    part("Torso_BackSlot", torso, box((0, 108, 596), (70, 8, 16), 3), 'black', (0, 330, 0))
    part("Torso_BackSlotLED", torso, box((0, 113, 596), (44, 3, 4), 1), 'led_blue', (0, 345, 0))
    for i in range(3): part("Torso_BackLouvre", torso, box((0, 109, 552-i*13), (58, 5, 4), 1.5), 'silver', (0, 320, 0))
    part("Torso_LowerBackPanel", torso, slab(O([(560, 510), (664, 510), (650, 560), (574, 560)]), 60, 90, 6), 'black', (0, 270, -40))
    # internals
    part("Torso_MainControllerPCB", torso, box((0, -34, 548), (190, 8, 140), 2), 'pcb', (0, -100, 0))
    for x, z, w, h in [(-42, 570, 52, 52), (30, 592, 44, 28), (52, 530, 34, 34), (-30, 506, 70, 18), (60, 578, 14, 40)]:
        part("Torso_Chip", torso, box((x, -43, z), (w, 10, h), 2), 'black', (0, -115, 0))
    for i in range(8): part("Torso_Capacitor", torso, cyl((-80+i*9 if i < 4 else 40+i*7, -44, 486), (0, -1, 0), 4, 14), 'silver', (0, -130, 0))
    part("Torso_BatteryTray", torso, box((0, 50, 463), (150, 56, 100), 5), 'gunmetal', (0, 80, -150))
    for i in range(3):
        for j in range(2):
            part("Torso_BatteryCell", torso, box((-45+i*45, 50, 440+j*47), (40, 62, 42), 8), 'yellow', (0, 100+j*20, -150+j*20))
    part("Torso_FanFrame", torso, ring((0, 45, 578), (0, 1, 0), 52, 43, 24), 'black', (0, 110, 70))
    part("Torso_FanHub", torso, cyl((0, 45, 578), (0, 1, 0), 15, 22), 'silver', (0, 150, 70))
    for i in range(7):
        R = rot((0, 1, 0), i*360/7); c = np.array((0, 45, 578))+R @ (27, 0, 0)
        part("Torso_FanBlade", torso, box(c, (30, 4, 16), 1.5, R @ rot((1, 0, 0), 30)), 'gunmetal', (0, 130, 70))
    part("Torso_SpeakerFrame", torso, ring((0, -52, 418), (0, -1, 0), 34, 22, 24), 'silver', (0, -130, -90))
    part("Torso_SpeakerCone", torso, lathe((0, -52, 418), (0, -1, 0), [(6, -6), (22, 6), (23, 9), (7, -2)]), 'black', (0, -150, -90))
    for k in (-1, 1):
        part("Torso_SensorBoard", torso, box((k*108, -30, 560), (26, 10, 60), 2), 'pcb', (k*90, -90, 0))
        part("Torso_Sensor", torso, cyl((k*108, -38, 572), (0, -1, 0), 8, 10), 'silver', (k*90, -105, 0))
        for n, col, dz in (("Power", 'led_violet', 0), ("Data", 'copper', 14)):
            part(f"Torso_{n}Harness", torso, tube([(k*55, 30, 505+dz), (k*100, 5, 520+dz), (k*118, 8, 575+dz/2), (k*145, 8, 610)], 4), col, (k*70, 0, 0))
    interface("Torso_WaistCoupling", torso, (0, 0, 371), (0, 0, -1), 58, (0, 0, -60))
    return torso

# ------------------------------------------------------------------ arm
def build_arm(torso, k, sd):
    """k = +1 as traced (robot's right), -1 mirrored (robot's left)"""
    m = lambda x, y, z: np.array((k*x, y, z), float)
    X = -k    # outward direction
    sp = joint(f"JNT_ShoulderPitch_{sd}", torso, m(-190, 8, 611), (-1, 0, 0), -60, 150, 60, 45, ex=(X*200, 0, 0))
    part(f"Shoulder{sd}_ActuatorDrum", sp, cyl(m(-170, 8, 611), (1, 0, 0), 48, 20, 5), 'black')
    for dx, r in ((-163, 53), (-178, 52)):
        part(f"Shoulder{sd}_DrumRim", sp, ring(m(dx, 8, 611), (1, 0, 0), r, 40, 8), 'gunmetal')
    part(f"Shoulder{sd}_DrumLED", sp, ring(m(-170, 8, 611), (1, 0, 0), 49.5, 45, 4), 'silver')
    sr = joint(f"JNT_ShoulderRoll_{sd}", sp, m(-200, 8, 648), (0, k, 0), -5, 90, 34, 40, ex=(X*55, 0, 0))
    part(f"Shoulder{sd}_RollShaft", sr, cyl(m(-200, 8, 648), (0, 1, 0), 9, 70), 'silver')
    arm = empty(f"MOD_Arm_{sd}", sr, m(-205, 8, 611))
    o = O([(333, 320), (346, 290), (385, 273), (418, 281), (427, 302), (425, 362), (404, 379), (362, 376), (337, 350)], k)
    pod(f"UpperArm{sd}_ShoulderPod", arm, o, 8, 56, 56, 24)
    part(f"UpperArm{sd}_PodTrim", arm, slab(O([(336, 346), (362, 370), (406, 372), (424, 356), (423, 370), (405, 386), (360, 384), (336, 358)], k), -14, 50, 5), 'black', (0, 0, -35))
    led_lens(f"UpperArm{sd}_ShoulderLens", arm, m(-262, -32, 626), (X*.72, -.68, .14), 40, (X*70, -110, 20))
    servo(f"UpperArm{sd}_Servo", arm, m(-222, 8, 620), (k, 0, 0), 46)
    E = m(-256, 8, 512)
    rib_stack(f"UpperArm{sd}_Strut", arm, m(-236, 8, 568), m(-254, 8, 538), 52, 56, 2, ex=(0, 0, -45))
    el = joint(f"JNT_Elbow_{sd}", arm, E, (-1, 0, 0), 0, 120, 32, 34, ex=(X*25, 0, -130))
    hinge(f"Elbow{sd}", arm, el, E, (1, 0, 0), 23, 58, (.3*k, 0, 1), (-.45*k, 0, -1), 14, 30, (0, 0, -80))
    fa = O([(281, 455), (312, 440), (330, 466), (372, 468), (396, 476), (401, 492), (387, 534), (367, 561), (332, 566), (302, 549), (266, 520), (262, 486)], k)
    front = lambda z, s: float(np.interp(z, [440, 503], [1, .55])) if s < 0 else 1
    pod(f"Forearm{sd}", el, fa, 8, 52, 52, 22, front, ex=(0, 0, -40))
    servo(f"Forearm{sd}_Servo", el, m(-292, 8, 440), (k, 0, .3), 46, (0, 0, -40))
    led_lens(f"Forearm{sd}_Lens", el, m(-338, -24, 464), (X*.78, -.6, .15), 32, (X*90, -40, -40))
    bp = O([(339, 473), (372, 481), (364, 522), (331, 513)], k, step=6)
    part(f"Forearm{sd}_ButtonPanel", el, slab(bp, -56, -38, 4), 'black', (0, -170, -40))
    for py in (486, 508):
        x, z = XZ(353 - (py-486)*.2, py)
        part(f"Forearm{sd}_Button", el, box((k*x, -57, z), (20, 4, 4), 1.2), 'led_blue' if py < 500 else 'gunmetal', (0, -195, -40))
    d = unit(m(-.3, 0, -1)); W = m(-300, 8, 372)
    interface(f"Forearm{sd}_WristSocket", el, m(-293, 8, 394), d, 31, (0, 0, -70))
    wr = joint(f"JNT_WristRoll_{sd}", el, W-d*10, d, -90, 90, 34, 36, ex=(X*10, 0, -130))
    part(f"Wrist{sd}_RollCollar", wr, ring(W-d*10, d, 29, 11, 10), 'black')
    wp = joint(f"JNT_WristPitch_{sd}", wr, W, (0, -k, 0), -35, 45, 28, 40, ex=(0, 0, -30))
    hinge(f"Wrist{sd}", wr, wp, W, (0, 1, 0), 14, 44, -d, d, 0, 14)
    build_hand(wp, k, sd)

def build_hand(wp, k, sd):
    m = lambda x, y, z: np.array((k*x, y, z), float)
    X = -k
    hand = empty(f"MOD_Hand_{sd}", wp, wp.pivot, ex=(0, 0, -50))
    part(f"Hand{sd}_Palm", hand, box(m(-312, 8, 338), (38, 92, 50), 10, rot((0, 1, 0), k*12)), 'black')
    part(f"Hand{sd}_BackPlate", hand, box(m(-332, 8, 340), (15, 82, 46), 6, rot((0, 1, 0), k*12)), 'white', (X*55, 0, 0))
    part(f"Hand{sd}_BackLight", hand, box(m(-340, 8, 340), (4, 30, 20), 1.5, rot((0, 1, 0), k*12)), 'navy', (X*85, 0, 0))
    def finger(name, base, angles, lengths, width):
        parent = hand; p = np.array(base, float)
        for i, (ang, L) in enumerate(zip(angles, lengths)):
            a = np.radians(ang); d = V3(k*np.sin(a), 0, -np.cos(a)); out = V3(-k*np.cos(a), 0, -np.sin(a))
            R = np.stack([np.cross(V3(0, 1, 0), d), V3(0, 1, 0), d], 1)
            j = joint(f"JNT_{name}{i+1}_{sd}", parent, p, (0, -k, 0), -10, 60, 13, width, ex=(0, 0, -20))
            part(f"Hand{sd}_{name}{i+1}_Knuckle", j, cyl(p, (0, 1, 0), width*.5, width*.96), 'silver' if i == 0 else 'gunmetal')
            part(f"Hand{sd}_{name}{i+1}_Link", j, box(p+d*(L*.56), (width*.78, width*.84, L*.72), 4, R), 'black')
            part(f"Hand{sd}_{name}{i+1}_Armor", j, box(p+d*(L*.54)+out*width*.42, (width*.34, width*.9, L*.56), 2.5, R), 'white', tuple(out*24))
            p = p + d*L; parent = j
        part(f"Hand{sd}_{name}_Tip", parent, box(p, (width*.8, width*.82, width*.9), 7, R), 'black', (0, 0, -18))
    for i, (name, y, s) in enumerate((("Index", -27, 1.1), ("Middle", -3, 1.17), ("Ring", 21, 1.1), ("Little", 44, .92))):
        finger(name, m(-316, y, 309), (4, 28, 55), (31*s, 25*s, 20*s), 22)
    finger("Thumb", m(-291, -42, 347), (50, 20), (36, 31), 24)

# ------------------------------------------------------------------ leg
def build_leg(pelvis, k, sd):
    m = lambda x, y, z: np.array((k*x, y, z), float)
    X = -k
    hr = joint(f"JNT_HipRoll_{sd}", pelvis, m(-100, 0, 338), (0, k, 0), -5, 35, 56, 50, ex=(X*90, 0, -90))
    part(f"Hip{sd}_RollHub", hr, cyl(m(-96, 0, 338), (1, 0, 0), 34, 26), 'silver')
    hp = joint(f"JNT_HipPitch_{sd}", hr, m(-116, 0, 338), (-1, 0, 0), -35, 80, 52, 50, ex=(X*40, 0, -20))
    part(f"Hip{sd}_PitchDrum", hp, cyl(m(-118, 0, 338), (1, 0, 0), 43, 30, 5), 'black')
    part(f"Hip{sd}_PitchRim", hp, ring(m(-108, 0, 338), (1, 0, 0), 47, 34, 8), 'gunmetal')
    leg = empty(f"MOD_Leg_{sd}", hp, m(-116, 0, 338))
    th = O([(448, 580), (474, 565), (507, 575), (516, 618), (524, 660), (521, 689), (503, 690), (496, 668), (462, 664), (454, 688), (432, 680), (427, 625), (436, 592)], k)
    def thd(z, s): return float(np.interp(z, [253, 305], [.55 if s > 0 else .85, 1]))
    pod(f"Thigh{sd}", leg, th, 0, 58, 54, 24, thd)
    servo(f"Thigh{sd}_Servo", leg, m(-137, 0, 310), (k, 0, 0), 50)
    led_lens(f"Thigh{sd}_HipLens", leg, m(-174, -36, 327), (X*.72, -.7, 0), 38, (X*95, -30, 0))
    K = m(-144, 20, 232)
    rib_stack(f"Thigh{sd}_Strut", leg, m(-141, 14, 290), m(-143, 19, 265), 60, 46, 1, ex=(0, 0, -45))
    rib_stack(f"Knee{sd}_FrontBellows", leg, m(-142, -34, 286), m(-144, -34, 238), 70, 22, 2, ex=(0, -150, -60))
    kn = joint(f"JNT_Knee_{sd}", leg, K, (1, 0, 0), 0, 100, 36, 42, ex=(0, 0, -120))
    hinge(f"Knee{sd}", leg, kn, K, (1, 0, 0), 25, 68, (0, -.15, 1), (0, .05, -1), 10, 32, (0, 0, -75))
    sh = O([(414, 750), (440, 725), (454, 724), (461, 756), (502, 756), (510, 724), (521, 724), (534, 748), (546, 822),
            (527, 840), (510, 840), (500, 826), (440, 826), (430, 840), (404, 840), (390, 822)], k)
    def shd(z, s): return float(np.interp(z, [150, 219], [1, .5 if s > 0 else .85]))
    pod(f"Shin{sd}", kn, sh, 14, 66, 60, 24, shd, ex=(0, 0, -30))
    servo(f"Shin{sd}_Servo", kn, m(-150, 14, 158), (k, 0, 0), 52, (0, 0, -30))
    led_lens(f"Shin{sd}_InnerLens", kn, m(-76, -12, 165), (-X*.85, -.52, 0), 39, (-X*55, -130, -30))
    led_lens(f"Shin{sd}_OuterLens", kn, m(-214, 8, 160), (X*.93, -.36, 0), 34, (X*110, 0, -30))
    A = m(-156, 20, 108)
    
    ap = joint(f"JNT_AnklePitch_{sd}", kn, A, (-1, 0, 0), -30, 30, 34, 48, ex=(0, 0, -120))
    ar = joint(f"JNT_AnkleRoll_{sd}", ap, A+(0, 0, -22), (0, 1, 0), -12, 12, 26, 42, ex=(0, 0, -30))
    hinge(f"Ankle{sd}", kn, ap, A, (1, 0, 0), 20, 72, (0, -.1, 1), (0, 0, -1), 12, 0, (0, 0, -70))
    part(f"Ankle{sd}_RollTrunnion", ap, cyl(A+(0, 0, -22), (0, 1, 0), 11, 62), 'silver')
    rib_stack(f"Ankle{sd}_Bellows", kn, m(-154, -28, 138), m(-156, -28, 104), 76, 20, 2, ex=(0, -170, -30))
    build_foot(ar, k, sd)

def build_foot(ar, k, sd):
    m = lambda x, y, z: np.array((k*x, y, z), float)
    X = -k
    foot = empty(f"MOD_Foot_{sd}", ar, ar.pivot, ex=(0, 0, -60))
    def XY(pts): return smooth_outline([(k*x, y) for x, y in pts], step=12)
    part(f"Foot{sd}_AnkleBlock", foot, box(m(-156, 20, 64), (78, 76, 28), 9), 'black', (0, 0, 25))
    part(f"Foot{sd}_Chassis", foot, zslab(XY([(-240, -95), (-100, -95), (-78, -50), (-80, 90), (-110, 115), (-225, 115), (-258, 90), (-262, -50)]), 15, 52, 8), 'gunmetal')
    part(f"Foot{sd}_Sole", foot, zslab(XY([(-252, -116), (-88, -116), (-60, -70), (-64, 98), (-100, 126), (-232, 126), (-274, 98), (-280, -70)]), 0, 17, 5), 'black', (0, 0, -55))
    part(f"Foot{sd}_Instep", foot, zslab(XY([(-214, -88), (-112, -88), (-100, -40), (-104, 24), (-222, 24), (-228, -40)]), 46, 80, 8, 14), 'white', (0, -20, 85))
    part(f"Foot{sd}_ToeBlock", foot, slab(O([(397, 941), (392, 912), (410, 893), (486, 893), (504, 912), (500, 941)], k, step=9), -126, -86, 6), 'gunmetal', (0, -100, 0))
    for i in range(2):
        part(f"Foot{sd}_ToeStep", foot, box(m(-164, -127, 16+i*14), (66, 7, 7), 2), 'black', (0, -135, 0))
    part(f"Foot{sd}_ToeLED", foot, box(m(-164, -127, 46), (60, 5, 5), 1.5), 'led_blue', (0, -150, 0))
    guards = {"Outer": [(332, 938), (329, 908), (346, 868), (364, 856), (388, 862), (397, 938)],
              "Inner": [(497, 938), (503, 872), (520, 862), (540, 876), (552, 910), (550, 938)]}
    for name, pts in guards.items():
        outward = X if name == "Outer" else -X
        part(f"Foot{sd}_{name}Guard", foot, slab(O(pts, k, step=9), -112, 66, 14, lerp_k(30, 86, 1, .66)), 'navy', (outward*85, -30, 0))
        a, b, c = ((348, 926), (356, 892), (374, 872)) if name == "Outer" else ((510, 926), (514, 892), (532, 876))
        path = [(k*(px-612), -114, 943-py) for px, py in (a, b, c)]
        part(f"Foot{sd}_{name}GuardLED", foot, tube(path, 5.5, 8, 20), 'led_blue', (outward*85, -100, 0))
    led_lens(f"Foot{sd}_OuterHub", foot, m(-264, 55, 55), (X, 0, 0), 34, (X*90, 40, 0))
    led_lens(f"Foot{sd}_InnerHub", foot, m(-72, 38, 60), (-X*.9, -.45, 0), 30, (-X*65, 40, 0))

# ------------------------------------------------------------------ root
def build():
    _names.clear()
    root = Node("Robot", None, pivot=(0, 0, 0))
    pelvis = empty("MOD_Pelvis", root, (0, 0, 335))
    part("Pelvis_Block", pelvis, slab(O([(540, 579), (685, 579), (698, 600), (684, 640), (652, 660), (573, 660), (541, 640), (527, 600)]), -58, 58, 16), 'black')
    part("Pelvis_FrontArmor", pelvis, slab(O([(566, 586), (659, 586), (648, 636), (577, 636)]), -70, -54, 6), 'gunmetal', (0, -130, 0))
    part("Pelvis_RearArmor", pelvis, slab(O([(556, 588), (669, 588), (652, 648), (573, 648)]), 54, 74, 8), 'white', (0, 130, 0))
    part("Pelvis_WaistRing", pelvis, ring((0, 0, 363), (0, 0, 1), 62, 26, 9), 'gunmetal', (0, 0, 30))
    for k, sd in ((1, "R"), (-1, "L")):
        interface(f"Pelvis_HipSocket{sd}", pelvis, (-k*78, 0, 336), (-k, 0, 0), 23, (-k*45, 0, 0))
    waist = joint("JNT_WaistYaw", pelvis, (0, 0, 368), (0, 0, 1), -60, 60, 70, 30, ex=(0, 0, 80))
    torso = build_torso(waist)
    ny = joint("JNT_NeckYaw", torso, (0, 4, 688), (0, 0, 1), -80, 80, 56, 30, ex=(0, 0, 90))
    part("Neck_YawTurret", ny, lathe((0, 4, 682), (0, 0, 1), [(0, 3), (34, 3), (38, 5), (30, 7), (33, 9), (26, 12), (0, 12)]), 'black')
    part("Neck_GearRing", ny, ring((0, 4, 683), (0, 0, 1), 43, 30, 4), 'silver', (0, 0, -30))
    npj = joint("JNT_NeckPitch", ny, (0, 4, 712), (1, 0, 0), -20, 20, 44, 52, ex=(0, 0, 40))
    hinge("Neck", ny, npj, (0, 4, 712), (1, 0, 0), 14, 56, (0, 0, -1), (0, 0, 1), 0, 0)
    build_head(npj)
    for k, sd in ((1, "R"), (-1, "L")):
        build_arm(torso, k, sd)
        build_leg(pelvis, k, sd)
    return root
