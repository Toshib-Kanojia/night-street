#!/usr/bin/env python3
# Converts the two-wheelers in assets/cars_src (GLB, one fused mesh each) into the game's small traffic-mesh files (assets/traffic/*.nsv).
# python3 stdlib only.  usage: python3 -I tools/bike2nsv.py assets/cars_src assets/traffic
# File: 'NSV1', uint32 vertex count, then per vertex (triangle list): float x y z (metres, y up, front +z, wheels on the ground),
#       int8 normal xyz, uint8 kind, uint8 r g b (gamma), uint8 roughness.   kind: 0 plain, 1 paint the game may recolour, 2 fixed paint, 3 rubber, 4 bright metal
import sys, json, struct, zlib, math, os

def load(path):
    b = open(path, 'rb').read(); jl = struct.unpack_from('<I', b, 12)[0]
    return json.loads(b[20:20 + jl]), b[20 + jl + 8:]

def png(data):   # 8-bit PNG → (w, h, rows of rgb tuples)
    pos = 8; idat = b''; pal = None
    while pos < len(data):
        n, t = struct.unpack_from('>I4s', data, pos); d = data[pos + 8:pos + 8 + n]; pos += 12 + n
        if t == b'IHDR': w, h, bd, ct = struct.unpack_from('>IIBB', d)
        elif t == b'PLTE': pal = d
        elif t == b'IDAT': idat += d
    assert bd == 8, 'bit depth %d' % bd
    ch = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}[ct]; raw = zlib.decompress(idat); stride = w * ch; prev = bytearray(stride); rows = []; p = 0
    for y in range(h):
        f = raw[p]; cur = bytearray(raw[p + 1:p + 1 + stride]); p += 1 + stride
        for i in range(stride):
            a = cur[i - ch] if i >= ch else 0; b_ = prev[i]; c = prev[i - ch] if i >= ch else 0
            if f == 1: cur[i] = (cur[i] + a) & 255
            elif f == 2: cur[i] = (cur[i] + b_) & 255
            elif f == 3: cur[i] = (cur[i] + (a + b_) // 2) & 255
            elif f == 4:
                pa, pb, pc = abs(b_ - c), abs(a - c), abs(a + b_ - 2 * c)
                cur[i] = (cur[i] + (a if pa <= pb and pa <= pc else b_ if pb <= pc else c)) & 255
        prev = cur; row = []
        for x in range(w):
            q = cur[x * ch:x * ch + ch]
            row.append(tuple(pal[q[0] * 3:q[0] * 3 + 3]) if ct == 3 else (q[0],) * 3 if ct in (0, 4) else tuple(q[:3]))
        rows.append(row)
    return w, h, rows

def read(path):
    j, bin_ = load(path); A = j['accessors']; BV = j['bufferViews']
    def acc(i):
        a = A[i]; bv = BV[a['bufferView']]; n = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}[a['type']]
        fmt, sz = {5126: ('f', 4), 5125: ('I', 4), 5123: ('H', 2), 5121: ('B', 1)}[a['componentType']]
        st = bv.get('byteStride') or sz * n; off = bv.get('byteOffset', 0) + a.get('byteOffset', 0)
        return [struct.unpack_from('<%d%s' % (n, fmt), bin_, off + k * st) for k in range(a['count'])]
    tris = []   # (material, [(p, n, uv) x3])
    tex = {}
    for mi, m in enumerate(j.get('materials', [])):
        t = m.get('pbrMetallicRoughness', {}).get('baseColorTexture')
        if t is not None:
            im = j['images'][j['textures'][t['index']]['source']]; bv = BV[im['bufferView']]
            tex[mi] = png(bin_[bv.get('byteOffset', 0):bv.get('byteOffset', 0) + bv['byteLength']])
    for n in j['nodes']:
        if 'mesh' not in n or n.get('name') == 'Cube': continue
        for pr in j['meshes'][n['mesh']]['primitives']:
            at = pr['attributes']; P = acc(at['POSITION']); N = acc(at['NORMAL']) if 'NORMAL' in at else None; T = acc(at['TEXCOORD_0']) if 'TEXCOORD_0' in at else None
            I = [i[0] for i in acc(pr['indices'])] if 'indices' in pr else list(range(len(P)))
            for k in range(0, len(I) - 2, 3):
                tris.append((pr.get('material', 0), [(P[i], N[i] if N else None, T[i] if T else (0, 0)) for i in I[k:k + 3]]))
    cols = [m.get('pbrMetallicRoughness', {}).get('baseColorFactor', [1, 1, 1, 1])[:3] for m in j.get('materials', [])]
    return tris, cols, tex

def g8(lin): return max(0, min(255, int(round(255 * max(0.0, lin) ** (1 / 2.2)))))

# per model: file, output, length (m), flip front/back, {material index: (kind, colour override or None, roughness)}; 'pal' = colours come from a palette picture
MODELS = [
    ('polypizza_low_poly_scooter_awXCP7/low_poly_scooter.glb', 'scooter_a', 1.78, False,
     {0: (0, None, .8), 1: (1, None, .3), 2: (0, None, .4), 3: (0, None, .6), 4: (0, None, .7), 5: (0, None, .4), 6: (1, None, .3), 7: (1, None, .3), 8: (3, (0.02, 0.02, 0.02), .9), 9: (4, None, .3), 10: (0, None, .75)}),
    ('polypizza_vespa_blGLcl/vespa.glb', 'scooter_c', 1.77, False,
     {0: (1, None, .3), 1: (3, (0.02, 0.02, 0.022), .85), 2: (0, (0.06, 0.06, 0.065), .5), 3: (0, (0.5, 0.45, 0.35), .3), 4: (4, None, .2)}),
    ('polypizza_scooter_eHdEFP/scooter.glb', 'scooter_d', 1.82, False, 'pal'),
    ('polypizza_motorcycle_cFvmAL/motorcycle.glb', 'moto_a', 2.05, False,
     {0: (3, (0.02, 0.02, 0.02), .9), 1: (1, None, .28), 2: (0, (0.07, 0.03, 0.025), .7), 3: (0, (0.07, 0.07, 0.075), .45), 4: (4, None, .25), 5: (4, (0.5, 0.5, 0.5), .15)}),
    ('polypizza_motorcycle_dse64p/motorcycle.glb', 'moto_b', 2.02, False, 'pal'),
]

def convert(src, dst):
    for rel, name, length, flip, table in MODELS:
        tris, cols, tex = read(os.path.join(src, rel))
        # which axis is the length? the longest horizontal one
        lo = [1e9] * 3; hi = [-1e9] * 3
        for _, t in tris:
            for p, _n, _u in t:
                for a in range(3): lo[a] = min(lo[a], p[a]); hi[a] = max(hi[a], p[a])
        swap = hi[0] - lo[0] > hi[2] - lo[2]
        L = (hi[0] - lo[0]) if swap else (hi[2] - lo[2]); sc = length / L
        # centre across the bike on the tyres where the materials name them (some models sit off-centre), else on the bounds
        la = 2 if swap else 0
        cx = (lo[la] + hi[la]) / 2
        if table != 'pal':
            xs = [p[la] for m, t in tris for p, _n, _u in t if table.get(m, (0,))[0] == 3]
            if xs: cx = (min(xs) + max(xs)) / 2
        za = 0 if swap else 2; cz = (lo[za] + hi[za]) / 2; sg = -1.0 if flip else 1.0
        def fix(p): 
            x, z = (p[la] - cx) * sc, (p[za] - cz) * sc
            if swap: x, z = -x, z
            return (x * sg, (p[1] - lo[1]) * sc, z * sg)
        def fixn(n):
            x, z = n[la], n[za]
            if swap: x = -x
            return (x * sg, n[1], z * sg)
        hist = {}
        if table == 'pal':
            for m, t in tris:
                w, h, rows = tex[m]
                u = sum(q[2][0] for q in t) / 3; v = sum(q[2][1] for q in t) / 3
                c = rows[min(h - 1, int((v % 1.0) * h))][min(w - 1, int((u % 1.0) * w))]
                hist[c] = hist.get(c, 0) + 1
            sat = [(n, c) for c, n in hist.items() if max(c) - min(c) > 60]
            mainc = max(sat)[1] if sat else None
        out = bytearray()
        nv = 0
        for m, t in tris:
            P = [fix(q[0]) for q in t]
            if flip != swap: P = [P[0], P[2], P[1]]; t = [t[0], t[2], t[1]]
            e1 = [P[1][a] - P[0][a] for a in range(3)]; e2 = [P[2][a] - P[0][a] for a in range(3)]
            fn = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]]
            fl = math.sqrt(sum(a * a for a in fn))
            if fl < 1e-12: continue
            fn = [a / fl for a in fn]
            if table == 'pal':
                w, h, rows = tex[m]
                u = sum(q[2][0] for q in t) / 3; v = sum(q[2][1] for q in t) / 3
                c = rows[min(h - 1, int((v % 1.0) * h))][min(w - 1, int((u % 1.0) * w))]
                lum = sum(c) / 3
                if c == mainc: kind, rgb, rough = 1, (255, 255, 255), 0.3
                elif lum < 40: kind, rgb, rough = (3 if min(p[1] for p in P) < 0.62 and max(p[1] for p in P) < 0.75 else 0), c, 0.8
                elif max(c) - min(c) < 25 and lum > 120: kind, rgb, rough = 4, c, 0.3
                else: kind, rgb, rough = 0, c, 0.5
            else:
                kind, co, rough = table.get(m, (0, None, .6))
                lin = co if co else cols[m]
                rgb = (255, 255, 255) if kind == 1 else tuple(g8(x) for x in lin)
            for q, p in zip(t, P):
                n = fixn(q[1]) if q[1] else fn
                if sum(n[a] * fn[a] for a in range(3)) < 0: n = fn     # stored normals that disagree with the winding: trust the face
                l = math.sqrt(sum(a * a for a in n)) or 1
                out += struct.pack('<3f3b5B', p[0], p[1], p[2], *[int(round(127 * a / l)) for a in n], kind, rgb[0], rgb[1], rgb[2], int(rough * 255))
                nv += 1
        open(os.path.join(dst, name + '.nsv'), 'wb').write(b'NSV1' + struct.pack('<I', nv) + bytes(out))
        P = [fix(q[0]) for _m, t in tris for q in t]
        print('%s: %d triangles, %.2f x %.2f x %.2f m (w h l)' % (name, nv // 3, max(p[0] for p in P) - min(p[0] for p in P), max(p[1] for p in P), max(p[2] for p in P) - min(p[2] for p in P)))
if __name__ == '__main__': convert(sys.argv[1], sys.argv[2])
