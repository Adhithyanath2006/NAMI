import numpy as np, json, struct, io
from PIL import Image, ImageFilter
from geom import unit, rot
from robot import SCALE

# name: (sRGB, metallic, roughness, emissive strength)
MATS = {'white': ((236, 239, 244), 0.0, .16, 0), 'black': ((22, 24, 29), .1, .62, 0), 'gunmetal': ((58, 63, 72), .7, .38, 0),
        'silver': ((184, 190, 200), 1.0, .26, 0), 'navy': ((14, 32, 112), .35, .15, 0), 'glass': ((10, 16, 34), .2, .04, 0),
        'led_blue': ((20, 130, 255), 0, .3, 3.0), 'led_violet': ((130, 55, 255), 0, .3, 2.2), 'pcb': ((20, 100, 66), .2, .5, 0),
        'yellow': ((238, 184, 30), 0, .4, 0), 'copper': ((204, 120, 60), .9, .35, 0),
        'screen_face': ((255, 255, 255), 0, .08, 1.0), 'screen_chest': ((255, 255, 255), 0, .08, 1.0)}

def textures(ref):
    im = Image.open(ref).convert('RGB'); s = im.width/1224
    crop = lambda b, size: im.crop(tuple(int(round(v*s)) for v in b)).resize(size, Image.LANCZOS)
    return {'screen_face': crop((464, 63, 760, 220), (640, 340)), 'screen_chest': crop((493, 328, 746, 506), (640, 450))}

def uvs(node, V):
    x0, x1, z0, z1 = node.uv
    return np.stack([(V[:, 0]-x0)/(x1-x0), (z1-V[:, 2])/(z1-z0)], 1).clip(0, 1)

def split_normals(V, F, crease=40):
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    fn = np.cross(b-a, c-a); fu = fn/np.maximum(np.linalg.norm(fn, axis=1), 1e-12)[:, None]
    at = [[] for _ in range(len(V))]
    for i, f in enumerate(F):
        for v in f: at[v].append(i)
    limit = np.cos(np.radians(crease)); key = {}; P = []; N = []; I = []
    for i, f in enumerate(F):
        for v in f:
            fs = at[v]
            sel = [j for j in fs if fu[j] @ fu[i] > limit] or [i]
            n = fn[sel].sum(0); n = n/max(np.linalg.norm(n), 1e-12)
            k = (v, tuple(np.round(n, 2)))
            if k not in key: key[k] = len(P); P.append(V[v]); N.append(n)
            I.append(key[k])
    return np.array(P), np.array(N), np.array(I).reshape(-1, 3)

_cache = {}
def split(node):
    if id(node) not in _cache: _cache[id(node)] = split_normals(*node.mesh)
    return _cache[id(node)]

# ---------------------------------------------------------------- GLB
def export_glb(root, path, tex, explode=0.0, limits=None, top=None):
    top = top or root
    conv = lambda v: np.stack([v[..., 0], v[..., 2], -v[..., 1]], -1)
    g = dict(asset={'version': '2.0', 'generator': 'companion-robot builder'}, scene=0, scenes=[{'nodes': [0]}],
             nodes=[], meshes=[], materials=[], accessors=[], bufferViews=[], images=[], textures=[],
             samplers=[{'wrapS': 33071, 'wrapT': 33071}], extensionsUsed=['KHR_materials_emissive_strength'])
    blob = bytearray()
    def view(data, target=None):
        while len(blob) % 4: blob.append(0)
        v = {'buffer': 0, 'byteOffset': len(blob), 'byteLength': len(data)}
        if target: v['target'] = target
        blob.extend(data); g['bufferViews'].append(v); return len(g['bufferViews'])-1
    def acc(a, ctype, typ, target, minmax=False):
        d = {'bufferView': view(a.tobytes(), target), 'componentType': ctype, 'count': len(a), 'type': typ}
        if minmax: d['min'] = a.min(0).tolist(); d['max'] = a.max(0).tolist()
        g['accessors'].append(d); return len(g['accessors'])-1
    mid = {}
    def material(name):
        if name in mid: return mid[name]
        rgb, met, rough, em = MATS[name]; lin = [(c/255)**2.2 for c in rgb]
        m = {'name': name, 'pbrMetallicRoughness': {'baseColorFactor': lin+[1], 'metallicFactor': met, 'roughnessFactor': rough}}
        if name in tex:
            b = io.BytesIO(); tex[name].save(b, 'PNG')
            g['images'].append({'bufferView': view(b.getvalue()), 'mimeType': 'image/png', 'name': name})
            g['textures'].append({'source': len(g['images'])-1, 'sampler': 0})
            m['pbrMetallicRoughness']['baseColorFactor'] = [.01, .01, .012, 1]
            m['emissiveFactor'] = [1, 1, 1]; m['emissiveTexture'] = {'index': len(g['textures'])-1}
        elif em:
            m['emissiveFactor'] = lin
            m['extensions'] = {'KHR_materials_emissive_strength': {'emissiveStrength': em}}
        g['materials'].append(m); mid[name] = len(g['materials'])-1; return mid[name]
    def node(n, parent_pivot):
        i = len(g['nodes']); d = {'name': n.name}; g['nodes'].append(d)
        t = n.pivot - parent_pivot + n.ex*explode
        d['translation'] = (conv(t)*SCALE).tolist()
        if n.joint:
            lo, hi = (limits or {}).get(n.name, n.joint['design'])
            d['extras'] = {'joint_type': 'hinge', 'axis': np.round(n.joint['axis'], 4).tolist(),
                           'limit_min_deg': float(lo), 'limit_max_deg': float(hi)}
        if n.mesh is not None:
            P, N, I = split(n)
            prim = {'attributes': {'POSITION': acc((conv(P-n.pivot)*SCALE).astype('<f4'), 5126, 'VEC3', 34962, True),
                                   'NORMAL': acc(conv(N).astype('<f4'), 5126, 'VEC3', 34962)},
                    'indices': acc(I.astype('<u4').reshape(-1), 5125, 'SCALAR', 34963), 'material': material(n.mat)}
            if n.uv: prim['attributes']['TEXCOORD_0'] = acc(uvs(n, P).astype('<f4'), 5126, 'VEC2', 34962)
            g['meshes'].append({'name': n.name, 'primitives': [prim]}); d['mesh'] = len(g['meshes'])-1
        kids = [node(c, n.pivot) for c in n.children]
        if kids: d['children'] = kids
        return i
    node(top, top.pivot if top is not root else np.zeros(3))
    for k in ('images', 'textures'):
        if not g[k]: del g[k]
    if 'textures' not in g: del g['samplers']
    while len(blob) % 4: blob.append(0)
    g['buffers'] = [{'byteLength': len(blob)}]
    j = json.dumps(g, separators=(',', ':')).encode(); j += b' '*(-len(j) % 4)
    with open(path, 'wb') as f:
        f.write(struct.pack('<III', 0x46546C67, 2, 28+len(j)+len(blob)))
        f.write(struct.pack('<II', len(j), 0x4E4F534A)+j+struct.pack('<II', len(blob), 0x004E4942)+bytes(blob))

# ---------------------------------------------------------------- joint sweep
D = unit(np.array([.5377, .6153, .5761])); U = unit(np.cross(D, (0, 0, 1))); W = np.cross(D, U)
class Solid:
    def __init__(s, n):
        V, F = n.mesh; s.name = n.name
        s.a = V[F[:, 0]]; e1 = V[F[:, 1]]-s.a; e2 = V[F[:, 2]]-s.a; s.e1, s.e2 = e1, e2
        s.p = np.cross(D, e2); det = np.einsum('ij,ij->i', e1, s.p); s.inv = 1/np.where(np.abs(det) < 1e-9, 1e-9, det)
        T = V[F]; tu, tv = T @ U, T @ W
        s.lu, s.hu, s.lv, s.hv = tu.min(1), tu.max(1), tv.min(1), tv.max(1)
        s.lo, s.hi = V.min(0), V.max(0)
        pts = np.vstack([V, V[F].mean(1)]); s.pts = pts[::max(1, len(pts)//260)]
    def inside(s, P):
        out = np.zeros(len(P), bool)
        sel = np.where(np.all((P > s.lo+.6) & (P < s.hi-.6), axis=1))[0]
        for c in range(0, len(sel), 128):
            ids = sel[c:c+128]; Q = P[ids]; u_, v_ = Q @ U, Q @ W
            i, t = np.nonzero((u_[:, None] >= s.lu) & (u_[:, None] <= s.hu) & (v_[:, None] >= s.lv) & (v_[:, None] <= s.hv))
            if not len(i): continue
            tv = Q[i]-s.a[t]; u = np.einsum('ij,ij->i', tv, s.p[t])*s.inv[t]
            q = np.cross(tv, s.e1[t]); v = (q @ D)*s.inv[t]; d = np.einsum('ij,ij->i', s.e2[t], q)*s.inv[t]
            hit = (u >= 0) & (v >= 0) & (u+v <= 1) & (d > 0)
            out[ids] = np.bincount(i[hit], minlength=len(Q)) % 2 == 1
        return out

def sweep(root, step=5):
    """For every joint: how far it turns each way before structure outside its housing interpenetrates."""
    solids = {id(n): Solid(n) for n in root.walk() if n.mesh is not None}
    limits = {}; blockers = {}
    for j in [n for n in root.walk() if n.joint]:
        J = j.joint; c = j.pivot; ax = J['axis']
        sub = {id(n) for n in j.walk() if n.mesh is not None}
        moving = [solids[i] for i in solids if i in sub]; fixed = [solids[i] for i in solids if i not in sub]
        def free(p):
            q = p-c; al = q @ ax; rad = np.linalg.norm(q-np.outer(al, ax), axis=1)
            return p[~((rad < J['zone']) & (np.abs(al) < J['halfw']))]
        mp = [(s, free(s.pts)) for s in moving]; fp = [(s, free(s.pts)) for s in fixed]
        def hits(deg):
            R = rot(ax, deg); found = set()
            for m, P in mp:
                if not len(P): continue
                Q = (P-c) @ R.T + c; lo, hi = Q.min(0), Q.max(0)
                for f in fixed:
                    if np.all(lo < f.hi) and np.all(hi > f.lo):
                        for i in np.nonzero(f.inside(Q))[0]: found.add((m.name, f.name, 'm', i))
            for f, P in fp:
                if not len(P): continue
                Q = (P-c) @ R + c                       # inverse rotation
                lo, hi = Q.min(0), Q.max(0)
                for m in moving:
                    if np.all(lo < m.hi) and np.all(hi > m.lo):
                        for i in np.nonzero(m.inside(Q))[0]: found.add((m.name, f.name, 'f', i))
            return found
        base = hits(0); res = []
        for target in J['design']:
            ok = 0.0
            sign = np.sign(target)
            for a in np.arange(step, abs(target)+1e-6, step):
                new = hits(sign*a) - base
                if len(new) > 3:
                    pairs = [(h[0], h[1]) for h in new]
                    blockers[(j.name, int(target))] = max(set(pairs), key=pairs.count)
                    break
                ok = sign*a
            res.append(float(ok))
        limits[j.name] = tuple(res)
    return limits, blockers

# ---------------------------------------------------------------- renderer
def world(root, pose=None, explode=0.0):
    pose = pose or {}; out = []
    def go(n, R, t):
        ex = n.ex*explode
        if n.joint and n.name in pose:
            Q = rot(n.joint['axis'], pose[n.name])
            t = R @ (n.pivot - Q @ n.pivot + ex) + t; R = R @ Q
        else:
            t = R @ ex + t
        if n.mesh is not None:
            P, N, I = split(n)
            out.append((n, P @ R.T + t, N @ R.T, I))
        for c in n.children: go(c, R, t)
    go(root, np.eye(3), np.zeros(3)); return out

def render(root, path, tex, az=0, el=0, size=(1100, 1100), pose=None, explode=0.0, ss=2, scale=None):
    items = world(root, pose, explode)
    a, e = np.radians(az), np.radians(el)
    fwd = np.array([-np.sin(a)*np.cos(e), np.cos(a)*np.cos(e), -np.sin(e)])
    right = np.array([np.cos(a), np.sin(a), 0]); up = np.cross(right, fwd)
    M = np.stack([right, up, fwd])
    cam = [P @ M.T for _, P, _, _ in items]
    lo = np.min([c.min(0) for c in cam], 0); hi = np.max([c.max(0) for c in cam], 0)
    w, h = size[0]*ss, size[1]*ss
    sc = scale*ss if scale else .93*min(w/(hi[0]-lo[0]), h/(hi[1]-lo[1]))
    mid = (lo+hi)/2
    Z = np.full((h, w), np.inf); Nb = np.zeros((h, w, 3)); Mb = np.full((h, w), -1); UV = np.zeros((h, w, 2))
    names = list(MATS)
    for (node, P, N, I), C in zip(items, cam):
        sx = (C[:, 0]-mid[0])*sc+w/2; sy = h/2-(C[:, 1]-mid[1])*sc; sz = C[:, 2]
        t = uvs(node, split(node)[0]) if node.uv else None
        m = names.index(node.mat)
        X, Y, D_ = sx[I], sy[I], sz[I]
        area = (X[:, 1]-X[:, 0])*(Y[:, 2]-Y[:, 0])-(X[:, 2]-X[:, 0])*(Y[:, 1]-Y[:, 0])
        x0 = np.maximum(np.ceil(X.min(1)-.5), 0).astype(int); x1 = np.minimum(np.floor(X.max(1)-.5), w-1).astype(int)
        y0 = np.maximum(np.ceil(Y.min(1)-.5), 0).astype(int); y1 = np.minimum(np.floor(Y.max(1)-.5), h-1).astype(int)
        for k in np.nonzero((area < -1e-9) & (x1 >= x0) & (y1 >= y0))[0]:
            gx = np.arange(x0[k], x1[k]+1)+.5; gy = (np.arange(y0[k], y1[k]+1)+.5)[:, None]
            ax, bx, cx = X[k]; ay, by, cy = Y[k]
            l0 = ((bx-gx)*(cy-gy)-(cx-gx)*(by-gy))/area[k]
            l1 = ((cx-gx)*(ay-gy)-(ax-gx)*(cy-gy))/area[k]
            l2 = 1-l0-l1
            inside = (l0 >= -1e-6) & (l1 >= -1e-6) & (l2 >= -1e-6)
            if not inside.any(): continue
            z = l0*D_[k, 0]+l1*D_[k, 1]+l2*D_[k, 2]
            sl = (slice(y0[k], y1[k]+1), slice(x0[k], x1[k]+1))
            win = inside & (z < Z[sl])
            if not win.any(): continue
            L = np.stack([l0[win], l1[win], l2[win]], 1)
            yy, xx = np.nonzero(win); yy += y0[k]; xx += x0[k]
            Z[yy, xx] = z[win]; Nb[yy, xx] = L @ N[I[k]]; Mb[yy, xx] = m
            if t is not None: UV[yy, xx] = L @ t[I[k]]
    hit = Mb >= 0
    n = Nb[hit]; n /= np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None]
    nc = n @ M.T; nc[:, 2] *= -1                      # camera space, z toward viewer
    ids = Mb[hit]
    base = np.array([MATS[k][0] for k in names])[ids]/255.0
    base = base**2.2
    met = np.array([MATS[k][1] for k in names])[ids][:, None]
    rough = np.array([MATS[k][2] for k in names])[ids][:, None]
    em = np.array([MATS[k][3] for k in names])[ids][:, None]
    key, fill = unit(np.array([-.45, .6, .66])), unit(np.array([.7, .15, .7]))
    diff = .26+.16*nc[:, 1:2]+.55*np.clip(nc @ key, 0, None)[:, None]+.2*np.clip(nc @ fill, 0, None)[:, None]
    hv = unit(key+(0, 0, 1)); power = 4+(1-rough)**3*220
    spec = np.clip(nc @ hv, 0, None)[:, None]**power*(1-rough)*.9
    refl = 2*nc*nc[:, 2:3]-(0, 0, 1)
    strip = np.exp(-((refl[:, 0:1]+.6)/.16)**2)+.7*np.exp(-((refl[:, 0:1]-.75)/.12)**2)
    env = .08+.5*np.clip(refl[:, 1:2], 0, None)+strip*.6
    fres = .035+.55*(1-np.clip(nc[:, 2:3], 0, 1))**4
    refw = (1-rough)*(met*.8+fres*(1-met))
    col = base*diff*(1-met*.75) + refw*env*np.where(met > .3, base*1.6+.1, 1) + spec*np.where(met > .5, base+.2, 1)
    col = np.where(em > 0, base*(.75+.3*np.clip(nc[:, 2:3], 0, 1))*1.25+.04, col)
    for name, img in tex.items():
        sel = ids == names.index(name)
        if sel.any():
            T = np.asarray(img)/255.0; uv = UV[hit][sel]
            x = (uv[:, 0]*(T.shape[1]-1)).astype(int); y = (uv[:, 1]*(T.shape[0]-1)).astype(int)
            col[sel] = T[y, x]**2.2+spec[sel]*.25
    img = np.ones((h, w, 3))
    zf = np.where(hit, Z, Z[hit].max()+60).astype(np.float32)
    def blur(a, r):
        from scipy.ndimage import uniform_filter
        return uniform_filter(uniform_filter(a, r), r)
    ao = 1-np.clip((zf-blur(zf, int(14*ss)))/45, 0, .55)
    img[hit] = np.clip(col*ao[hit][:, None], 0, 1)**(1/2.2)
    glow = np.zeros((h, w, 3), np.float32); tmp = np.zeros((len(ids), 3))
    tmp[em[:, 0] > 1.5] = base[em[:, 0] > 1.5]; glow[hit] = tmp
    for c in range(3): glow[:, :, c] = blur(glow[:, :, c], 9*ss)
    g = np.clip(glow*1.1, 0, 1)
    img = img*(1-g*.55)+np.sqrt(g)*g*.55
    out = Image.fromarray((np.clip(img, 0, 1)*255).astype(np.uint8)).resize(size, Image.LANCZOS)
    out.save(path)
