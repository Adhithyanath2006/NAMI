"""Mesh primitives. Units = pixels of the front reference (1224 px wide view), Blender axes:
+X robot's left, -Y front, +Z up. Every mesh returned is a closed solid (V, F)."""
import numpy as np

def V3(*a): return np.array(a, float)
def unit(v): return v / np.linalg.norm(v)

def fix(V, F):
    """orient outward (positive signed volume)"""
    V = np.asarray(V, float); F = np.asarray(F, int)
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    if np.einsum('ij,ij->i', a, np.cross(b, c)).sum() < 0: F = F[:, ::-1]
    return V, F

def basis(n):
    n = unit(np.asarray(n, float))
    u = np.cross(n, V3(0, 0, 1) if abs(n[2]) < .9 else V3(1, 0, 0)); u = unit(u)
    return u, np.cross(n, u), n

def lathe(c, axis, profile, seg=40):
    """profile: [(radius, height along axis)], a closed loop or ending on radius 0"""
    u, v, n = basis(axis); c = np.asarray(c, float)
    t = np.linspace(0, 2*np.pi, seg, endpoint=False)
    ring = np.outer(np.cos(t), u) + np.outer(np.sin(t), v)
    V = np.vstack([c + ring*max(r, .02) + n*h for r, h in profile]); F = []
    m = len(profile)
    closed = profile[0][0] > 0 and profile[-1][0] > 0
    for k in range(m if closed else m-1):
        a, b = k*seg, ((k+1) % m)*seg
        for i in range(seg):
            j = (i+1) % seg
            F += [(a+i, a+j, b+j), (a+i, b+j, b+i)]
    return fix(V, F)

def cyl(c, axis, r, length, bevel=2.5, seg=36):
    """cylinder centred on c"""
    h = length/2; b = min(bevel, r*.4, h*.6)
    return lathe(c, axis, [(0, -h), (r-b, -h), (r, -h+b), (r, h-b), (r-b, h), (0, h)], seg)

def ring(c, axis, r_out, r_in, length, bevel=1.5, seg=40):
    h = length/2; b = min(bevel, (r_out-r_in)*.4, h*.6)
    return lathe(c, axis, [(r_in, -h+b), (r_in+b, -h), (r_out-b, -h), (r_out, -h+b),
                           (r_out, h-b), (r_out-b, h), (r_in+b, h), (r_in, h-b)], seg)

def box(c, size, r=4, R=None, n=4):
    """rounded box: a cube-sphere pushed out from an inner box. R columns = local axes"""
    half = np.asarray(size, float)/2; r = min(r, half.min()*.95); inner = half - r
    V = []; F = []; index = {}
    ts = np.concatenate([np.linspace(-1, 0, n), np.linspace(0, 1, n)])  # doubled centre = flat face
    m = len(ts)
    for ax in range(3):
        for s in (-1, 1):
            ids = np.zeros((m, m), int)
            for i, a in enumerate(ts):
                for j, b in enumerate(ts):
                    d = np.zeros(3); d[ax] = s; d[(ax+1) % 3] = a; d[(ax+2) % 3] = b
                    side = np.zeros(3); side[ax] = s
                    side[(ax+1) % 3] = 1 if i >= n else -1
                    side[(ax+2) % 3] = 1 if j >= n else -1
                    nd = np.zeros(3); nd[ax] = s
                    nd[(ax+1) % 3] = np.tan(a*np.pi/4)
                    nd[(ax+2) % 3] = np.tan(b*np.pi/4)
                    nd = unit(nd)
                    p = side*inner + r*nd
                    key = tuple(np.round(p, 4))
                    if key not in index: index[key] = len(V); V.append(p)
                    ids[i, j] = index[key]
            for i in range(m-1):
                for j in range(m-1):
                    q = [ids[i, j], ids[i+1, j], ids[i+1, j+1], ids[i, j+1]]
                    if s < 0: q = q[::-1]
                    for tri in ((q[0], q[1], q[2]), (q[0], q[2], q[3])):
                        if len(set(tri)) == 3: F.append(tri)
    V = np.array(V)
    if R is not None: V = V @ np.asarray(R).T
    return fix(V + np.asarray(c, float), F)

def rot(axis, deg):
    x, y, z = unit(np.asarray(axis, float)); t = np.radians(deg); c, s = np.cos(t), np.sin(t); C = 1-c
    return np.array([[c+x*x*C, x*y*C-z*s, x*z*C+y*s], [y*x*C+z*s, c+y*y*C, y*z*C-x*s],
                     [z*x*C-y*s, z*y*C+x*s, c+z*z*C]])

def smooth_outline(pts, cut=.18, it=2, step=14):
    """Chaikin-rounded polygon with long edges subdivided"""
    P = np.asarray(pts, float)
    for _ in range(it):
        Q = []
        for i in range(len(P)):
            a, b = P[i], P[(i+1) % len(P)]
            Q += [a + (b-a)*cut, a + (b-a)*(1-cut)]
        P = np.array(Q); cut = .25
    out = []
    for i in range(len(P)):
        a, b = P[i], P[(i+1) % len(P)]
        k = max(1, int(np.linalg.norm(b-a)/step))
        out += [a + (b-a)*j/k for j in range(k)]
    return np.array(out)

def superoutline(cx, cz, hw, hh, n=4, m=72):
    t = np.linspace(0, 2*np.pi, m, endpoint=False); c, s = np.cos(t), np.sin(t)
    return np.stack([cx + hw*np.sign(c)*np.abs(c)**(2/n), cz + hh*np.sign(s)*np.abs(s)**(2/n)], 1)

def earclip(P):
    n = len(P); idx = list(range(n))
    area = sum(P[i, 0]*P[(i+1) % n, 1] - P[(i+1) % n, 0]*P[i, 1] for i in range(n))
    if area < 0: idx = idx[::-1]
    def cr(o, a, b): return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    T = []; guard = 0
    while len(idx) > 3:
        m = len(idx); best = None
        for k in range(m):
            i, j, l = idx[k-1], idx[k], idx[(k+1) % m]
            a, b, c = P[i], P[j], P[l]
            if cr(a, b, c) <= 1e-9: continue
            Q = P[[q for q in idx if q not in (i, j, l)]]
            def side(p0, p1): return (p1[0]-p0[0])*(Q[:, 1]-p0[1]) - (p1[1]-p0[1])*(Q[:, 0]-p0[0])
            if np.any((side(a, b) >= -1e-9) & (side(b, c) >= -1e-9) & (side(c, a) >= -1e-9)): continue
            # prefer well shaped ears
            e = max(np.sum((a-b)**2), np.sum((b-c)**2), np.sum((c-a)**2))
            q = cr(a, b, c)/e
            if best is None or q > best[0]: best = (q, k, (i, j, l))
            if q > .3: break
        if best is None: best = (0, 0, (idx[-1], idx[0], idx[1]))
        T.append(best[2]); idx.pop(best[1])
    T.append(tuple(idx))
    return T

def plate(outline, y_of_ring, scales, cz=None, cx=None, depth_fn=None, y0=0):
    """loft an XZ outline through rings (y offset, inset) and cap both ends. Solid."""
    return _loft(outline, [(y, d) for y, d in zip(y_of_ring, scales)], depth_fn, y0)

def _scaled(P, d):
    lo, hi = P.min(0), P.max(0); c = (lo+hi)/2; half = (hi-lo)/2
    return c + (P-c)*np.maximum(1 - d/half, .05)

def ccw(P):
    a = np.sum(P[:, 0]*np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1)*P[:, 1])
    return P if a > 0 else P[::-1]

def _loft(P, rings, depth_fn, y0):
    P = ccw(P); n = len(P); V = []
    for y, d in rings:
        Q = _scaled(P, d)
        k = np.array([depth_fn(z, y) for z in Q[:, 1]]) if depth_fn else 1
        V.append(np.stack([Q[:, 0], y0 + y*k*np.ones(n), Q[:, 1]], 1))
    V = np.vstack(V); F = []
    for r in range(len(rings)-1):
        a, b = r*n, (r+1)*n
        for i in range(n):
            j = (i+1) % n
            F += [(a+i, a+j, b+j), (a+i, b+j, b+i)]
    T = earclip(P); last = (len(rings)-1)*n
    for t in T:
        a, b, c = t
        F.append((b, a, c)); F.append((last+a, last+b, last+c))
    return fix(V, F)

def slab(outline, y0, y1, bevel=4, depth_fn=None):
    """solid bevelled plate between depths y0 < y1"""
    b = min(bevel, (y1-y0)*.45)
    return _loft(np.asarray(outline, float), [(y0, b), (y0+b*.3, b*.3), (y0+b, 0),
                 (y1-b, 0), (y1-b*.3, b*.3), (y1, b)], depth_fn, 0)

def cup(outline, depth, sign, y0=0, bevel=20, t=7, depth_fn=None):
    """hollow half shell: rim at y0, dome closed toward sign*depth. A closed solid with wall t."""
    P = ccw(np.asarray(outline, float)); n = len(P)
    def rings(dp, bv, extra):
        out = [(0, extra), (dp-bv, extra)]
        for a in (30, 60, 90):
            a = np.radians(a)
            out.append((dp-bv+bv*np.sin(a), extra + bv*(1-np.cos(a))))
        return out
    bv = min(bevel, depth*.7)
    outer = rings(depth, bv, 0); inner = rings(depth-t, max(bv-t*.6, 2), t)
    def verts(rs):
        V = []
        for y, d in rs:
            Q = _scaled(P, d)
            k = np.array([depth_fn(z, sign) for z in Q[:, 1]]) if depth_fn else 1
            V.append(np.stack([Q[:, 0], y0 + sign*y*k*np.ones(n), Q[:, 1]], 1))
        return np.vstack(V)
    Vo, Vi = verts(outer), verts(inner); V = np.vstack([Vo, Vi]); m = len(outer); off = len(Vo); F = []
    def band(a, b, flip):
        for i in range(n):
            j = (i+1) % n
            q = [(a+i, a+j, b+j), (a+i, b+j, b+i)]
            F.extend([t_[::-1] for t_ in q] if flip else q)
    for r in range(m-1):
        band(r*n, (r+1)*n, False)
        band(off+r*n, off+(r+1)*n, True)
    band(off, 0, False)                      # rim
    for a, b, c in earclip(P):
        F.append((off-n+a, off-n+b, off-n+c))
        F.append((len(V)-n+a, len(V)-n+c, len(V)-n+b))
    return fix(V, F)

def tube(path, r, seg=10, samples=40):
    P = np.asarray(path, float)
    Q = np.vstack([2*P[0]-P[1], P, 2*P[-1]-P[-2]]); pts = []
    for s in np.linspace(0, len(P)-1, samples):
        i = min(int(s), len(P)-2); t = s-i; p0, p1, p2, p3 = Q[i:i+4]
        pts.append(.5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t*t+(-p0+3*p1-3*p2+p3)*t**3))
    pts = np.array(pts); V = []; u = None
    for i, p in enumerate(pts):
        d = unit(pts[min(i+1, len(pts)-1)] - pts[max(i-1, 0)])
        if u is None: u = basis(d)[0]
        u = unit(u - d*np.dot(u, d)); v = np.cross(d, u)
        for a in np.linspace(0, 2*np.pi, seg, endpoint=False):
            V.append(p + r*(np.cos(a)*u + np.sin(a)*v))
    F = []
    for k in range(len(pts)-1):
        a, b = k*seg, (k+1)*seg
        for i in range(seg):
            j = (i+1) % seg
            F += [(a+i, a+j, b+j), (a+i, b+j, b+i)]
    last = (len(pts)-1)*seg
    for i in range(1, seg-1):
        F += [(0, i+1, i), (last, last+i, last+i+1)]
    return fix(V, F)
