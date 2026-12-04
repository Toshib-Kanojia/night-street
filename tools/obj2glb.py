# OBJ + MTL -> GLB, one node per group, flat material colours, with vertex-clustering decimation.
# Usage: obj2glb.py in.obj in.mtl out.glb [cells_along_length]
import sys, struct, json, math, array
obj, mtl, out = sys.argv[1:4]
cells0 = float(sys.argv[4]) if len(sys.argv) > 4 else 420.0
wcells = float(sys.argv[5]) if len(sys.argv) > 5 else cells0   # coarser grid for wheel parts (they spin, detail is wasted)
cells = cells0
# materials (later definitions with the same name are identical here)
kd = {}; cur = None
for line in open(mtl, errors='replace'):
    t = line.split()
    if not t: continue
    if t[0] == 'newmtl': cur = line.strip()[7:].strip()
    elif t[0] == 'Kd' and cur is not None: kd[cur] = tuple(float(x) for x in t[1:4])
V = []; VN = []; groups = []; gname = 'default'; mname = ''; faces = None
for line in open(obj, errors='replace'):
    if line.startswith('v '):
        t = line.split(); V.append((float(t[1]), float(t[2]), float(t[3])))
    elif line.startswith('vn '):
        t = line.split(); VN.append((float(t[1]), float(t[2]), float(t[3])))
    elif line.startswith('g ') or line.startswith('o '):
        gname = line[2:].strip(); faces = None
    elif line.startswith('usemtl'):
        mname = line[7:].strip(); faces = None
    elif line.startswith('f '):
        if faces is None: faces = []; groups.append((gname, mname, faces))
        idx = []
        for tok in line.split()[1:]:
            pp = tok.split('/'); i = int(pp[0]); ni = int(pp[2]) if len(pp) > 2 and pp[2] else 0
            idx.append((i - 1 if i > 0 else len(V) + i, (ni - 1 if ni > 0 else len(VN) + ni) if ni else -1))
        for k in range(1, len(idx) - 1): faces.append((idx[0], idx[k], idx[k + 1]))
n = len(V)
lo = [min(v[a] for v in V) for a in range(3)]; hi = [max(v[a] for v in V) for a in range(3)]
ext = [hi[a] - lo[a] for a in range(3)]
up = ext.index(min(ext)); length = ext.index(max(ext)); side = 3 - up - length
print('verts', n, 'tris', sum(len(g[2]) for g in groups), 'extents', [round(e, 1) for e in ext], 'up axis', 'xyz'[up], 'length axis', 'xyz'[length])
# is "up" really up? tyres should sit at the low end
ty = [i[0] for g in groups if 'tire' in (g[0] + g[1]).lower() or 'tyre' in (g[0] + g[1]).lower() for f in g[2] for i in f]
flip = False
if ty:
    m = sum(V[i][up] for i in ty[:20000]) / min(len(ty), 20000)
    flip = m > (lo[up] + hi[up]) / 2
    print('tyre mean height fraction', round((m - lo[up]) / ext[up], 2), 'flip up:', flip)
sc = 4.5 / ext[length]
def fix(v):
    y = (hi[up] - v[up]) if flip else (v[up] - lo[up])
    x = v[side] - (lo[side] + hi[side]) / 2; z = v[length] - (lo[length] + hi[length]) / 2
    if flip: x = -x
    return (x * sc, y * sc, z * sc)
def fix_n(v):
    y = -v[up] if flip else v[up]; x = -v[side] if flip else v[side]; z = v[length]
    if not even: x = -x
    l = math.sqrt(x * x + y * y + z * z) or 1.0
    return (x / l, y / l, z / l)
# keep handedness: (side, up, length) must be an even permutation, else mirror x
perm = (side, up, length)
even = perm in ((0, 1, 2), (1, 2, 0), (2, 0, 1))
nodes = []; meshes = []; mats = []; matIndex = {}; accessors = []; views = []; blob = bytearray()
def add_view(data):
    while len(blob) % 4: blob.append(0)
    views.append({'buffer': 0, 'byteOffset': len(blob), 'byteLength': len(data)}); blob.extend(data); return len(views) - 1
total = 0
for gi, (g, mn, F) in enumerate(groups):
    key = {}; P = []; N = []; I = []
    wheely = any(k in (g + ' ' + mn).lower() for k in ('tire', 'tyre', 'rim', 'wheel', 'disk', 'brake', 'caliper', 'rubber'))
    cells = wcells if wheely else cells0
    cell = 4.5 / cells if cells > 0 else 1.0
    for (a, na), (b, nb), (c, nc) in F:
        pa, pb, pc = fix(V[a]), fix(V[b]), fix(V[c])
        if cells <= 0:   # full detail: weld on position + file normal
            tri = [(pa, na), (pb, nb), (pc, nc)]
            if not even: tri = [((-pa[0], pa[1], pa[2]), na), ((-pc[0], pc[1], pc[2]), nc), ((-pb[0], pb[1], pb[2]), nb)]
            (qa, _), (qb, _), (qc, _) = tri
            ux, uy, uz = qb[0] - qa[0], qb[1] - qa[1], qb[2] - qa[2]; vx, vy, vz = qc[0] - qa[0], qc[1] - qa[1], qc[2] - qa[2]
            fn = (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx)
            fl = math.sqrt(fn[0] ** 2 + fn[1] ** 2 + fn[2] ** 2)
            if fl < 1e-12: continue
            for p, ni in tri:
                if ni >= 0:
                    n0 = fix_n(VN[ni])
                    if n0[0] * fn[0] + n0[1] * fn[1] + n0[2] * fn[2] < 0: n0 = (-n0[0], -n0[1], -n0[2])
                else: n0 = (fn[0] / fl, fn[1] / fl, fn[2] / fl)
                k = (round(p[0] * 20000), round(p[1] * 20000), round(p[2] * 20000), round(n0[0] * 30), round(n0[1] * 30), round(n0[2] * 30))
                j = key.get(k)
                if j is None: j = len(P); key[k] = j; P.append([p[0], p[1], p[2], 1]); N.append([n0[0], n0[1], n0[2]])
                I.append(j)
            continue
        if not even: pa, pb, pc = (-pa[0], pa[1], pa[2]), (-pc[0], pc[1], pc[2]), (-pb[0], pb[1], pb[2])
        ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]; vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        # which way the face looks (one of six directions) is part of the key, so the inner and outer skins of a thin panel never merge
        ax, ay, az = abs(nx), abs(ny), abs(nz)
        fd = (0 if nx > 0 else 1) if ax >= ay and ax >= az else (2 if ny > 0 else 3) if ay >= az else (4 if nz > 0 else 5)
        ids = []
        for p in (pa, pb, pc):
            k = (round(p[0] / cell), round(p[1] / cell), round(p[2] / cell), fd)
            j = key.get(k)
            if j is None: j = len(P); key[k] = j; P.append([p[0], p[1], p[2], 1]); N.append([0.0, 0.0, 0.0])
            else: q = P[j]; q[0] += p[0]; q[1] += p[1]; q[2] += p[2]; q[3] += 1
            ids.append(j)
        if ids[0] == ids[1] or ids[1] == ids[2] or ids[0] == ids[2]: continue
        for j in ids: N[j][0] += nx; N[j][1] += ny; N[j][2] += nz
        I.extend(ids)
    if not I: continue
    pos = array.array('f'); nor = array.array('f')
    mn3 = [1e9] * 3; mx3 = [-1e9] * 3
    for q, nn in zip(P, N):
        p = (q[0] / q[3], q[1] / q[3], q[2] / q[3]); pos.extend(p)
        for a in range(3): mn3[a] = min(mn3[a], p[a]); mx3[a] = max(mx3[a], p[a])
        l = math.sqrt(nn[0] ** 2 + nn[1] ** 2 + nn[2] ** 2) or 1.0; nor.extend((nn[0] / l, nn[1] / l, nn[2] / l))
    ind = array.array('I', I)
    pv = add_view(pos.tobytes()); nv = add_view(nor.tobytes()); iv = add_view(ind.tobytes())
    accessors += [{'bufferView': pv, 'componentType': 5126, 'count': len(P), 'type': 'VEC3', 'min': mn3, 'max': mx3},
                  {'bufferView': nv, 'componentType': 5126, 'count': len(P), 'type': 'VEC3'},
                  {'bufferView': iv, 'componentType': 5125, 'count': len(I), 'type': 'SCALAR'}]
    if mn not in matIndex:
        c = kd.get(mn, (0.12, 0.12, 0.13) if 'carbon' in mn.lower() else (0.5, 0.5, 0.5))
        matIndex[mn] = len(mats); mats.append({'name': mn, 'pbrMetallicRoughness': {'baseColorFactor': [c[0] ** 2.2, c[1] ** 2.2, c[2] ** 2.2, 1.0]}})
    meshes.append({'primitives': [{'attributes': {'POSITION': len(accessors) - 3, 'NORMAL': len(accessors) - 2}, 'indices': len(accessors) - 1, 'material': matIndex[mn]}]})
    nodes.append({'name': g, 'mesh': len(meshes) - 1}); total += len(I) // 3
j = {'asset': {'version': '2.0', 'generator': 'obj2glb (night street)'}, 'scene': 0, 'scenes': [{'nodes': list(range(len(nodes)))}], 'nodes': nodes, 'meshes': meshes, 'materials': mats,
     'accessors': accessors, 'bufferViews': views, 'buffers': [{'byteLength': len(blob)}]}
js = json.dumps(j).encode()
while len(js) % 4: js += b' '
while len(blob) % 4: blob.append(0)
with open(out, 'wb') as f:
    f.write(struct.pack('<4sII', b'glTF', 2, 12 + 8 + len(js) + 8 + len(blob))); f.write(struct.pack('<I4s', len(js), b'JSON')); f.write(js); f.write(struct.pack('<I4s', len(blob), b'BIN\0')); f.write(blob)
print('wrote', out, 'triangles', total, 'nodes', len(nodes), 'materials', len(mats))
