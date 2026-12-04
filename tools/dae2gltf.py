#!/usr/bin/env python3
"""COLLADA (.dae) -> glTF (.gltf + .bin + textures/) for tools/meshpack. Standard library only.
   python3 -I tools/dae2gltf.py <in.dae> <out folder> <name> [--tex <folder searched for textures by file name>]
                                [--node <substring>]   only mesh nodes whose name contains this
Written for the Torque3D packs of 3 Tier Digital (several LODs + a collision mesh in one file): unless --node is
given, only the most detailed LOD is kept (the mesh node with the largest trailing number; nodes called
collision/col are ignored). World transforms, the up axis and the unit are baked into the vertices, so the result
is Y-up in metres. One glTF primitive per material; the diffuse image is referenced as base colour, <name>_NRM.png
as normal map when it lies next to it. Textures that exist only as .dds are turned into PNG (sips, or the plain
reader below for uncompressed ones). alphaMode is left alone: meshpack finds cutout materials from the alpha channel."""
import json, math, os, re, shutil, struct, subprocess, sys, urllib.parse, zlib
import xml.etree.ElementTree as ET

IDENT = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]

def mat_mul(a, b):
    return [sum(a[i * 4 + k] * b[k * 4 + j] for k in range(4)) for i in range(4) for j in range(4)]

def node_matrix(n, ns):
    m = IDENT[:]
    for c in n:
        tag = c.tag[len(ns):]
        if not c.text or tag not in ("matrix", "translate", "scale", "rotate"): continue
        f = [float(x) for x in c.text.split()]
        if tag == "matrix" and len(f) == 16: t = f                      # row-major in COLLADA
        elif tag == "translate": t = [1, 0, 0, f[0], 0, 1, 0, f[1], 0, 0, 1, f[2], 0, 0, 0, 1]
        elif tag == "scale": t = [f[0], 0, 0, 0, 0, f[1], 0, 0, 0, 0, f[2], 0, 0, 0, 0, 1]
        elif tag == "rotate":
            x, y, z, a = f; l = math.sqrt(x * x + y * y + z * z) or 1; x /= l; y /= l; z /= l
            c_, s = math.cos(math.radians(a)), math.sin(math.radians(a)); k = 1 - c_
            t = [c_ + x * x * k, x * y * k - z * s, x * z * k + y * s, 0, y * x * k + z * s, c_ + y * y * k, y * z * k - x * s, 0,
                 z * x * k - y * s, z * y * k + x * s, c_ + z * z * k, 0, 0, 0, 0, 1]
        else: continue
        m = mat_mul(m, t)
    return m

def dds_plain_to_png(src, dst):
    """uncompressed 24/32-bit DDS (which sips refuses) -> PNG, top mip only"""
    d = open(src, "rb").read()
    if d[:4] != b"DDS " or struct.unpack_from("<I", d, 80)[0] & 0x4: return False          # FourCC = compressed
    h, w = struct.unpack_from("<II", d, 12); bits, rm, gm, bm, am = struct.unpack_from("<5I", d, 88)
    if bits not in (24, 32): return False
    bpp = bits // 8
    def sh(m): return ((m & -m).bit_length() - 1) // 8 if m else 0
    rs, gs, bs, as_ = sh(rm), sh(gm), sh(bm), sh(am)
    has_a = bits == 32 and am != 0; n = 4 if has_a else 3
    if len(d) < 128 + w * h * bpp: return False
    raw = bytearray()
    for y in range(h):
        row = d[128 + y * w * bpp:128 + (y + 1) * w * bpp]; o = bytearray(w * n)
        o[0::n] = row[rs::bpp]; o[1::n] = row[gs::bpp]; o[2::n] = row[bs::bpp]
        if has_a: o[3::n] = row[as_::bpp]
        raw.append(0); raw.extend(o)
    def chunk(t, b): return struct.pack(">I", len(b)) + t + b + struct.pack(">I", zlib.crc32(t + b) & 0xFFFFFFFF)
    with open(dst, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 6 if has_a else 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(bytes(raw), 6)) + chunk(b"IEND", b""))
    return True

def main():
    a = sys.argv[1:]
    tex_root = None; node_pick = None
    if "--tex" in a: i = a.index("--tex"); tex_root = a[i + 1]; del a[i:i + 2]
    if "--node" in a: i = a.index("--node"); node_pick = a[i + 1].lower(); del a[i:i + 2]
    src, out, name = a[:3]
    tex_root = tex_root or os.path.dirname(src)
    root = ET.parse(src).getroot(); ns = re.match(r"\{.*\}", root.tag).group(0)
    def F(e, p): return e.find(p.replace("c:", ns))
    def FA(e, p): return e.findall(p.replace("c:", ns))
    up = (F(root, ".//c:up_axis").text if F(root, ".//c:up_axis") is not None else "Y_UP").strip()
    unit = F(root, ".//c:unit"); metre = float(unit.get("meter", "1")) if unit is not None else 1.0

    # images, effects, materials
    images = {}
    for im in root.iter(ns + "image"):
        f = F(im, "c:init_from")
        if f is not None and f.text: images[im.get("id")] = os.path.basename(urllib.parse.unquote(f.text.strip()).replace("\\", "/"))
    effect_tex = {}
    for ef in root.iter(ns + "effect"):
        params = {}
        for np_ in ef.iter(ns + "newparam"):
            s = np_.find(f"{ns}surface/{ns}init_from"); s2 = np_.find(f"{ns}sampler2D/{ns}source")
            if s is not None and s.text: params[np_.get("sid")] = s.text.strip()
            elif s2 is not None and s2.text: params[np_.get("sid")] = s2.text.strip()
        def resolve(t):
            for _ in range(4):
                if t in images: return images[t]
                if t in params: t = params[t]
                else: return None
            return None
        tex = None
        for d in ef.iter(ns + "diffuse"):
            t = F(d, "c:texture")
            if t is not None: tex = resolve(t.get("texture"))
        if tex is None:
            for t in ef.iter(ns + "texture"):
                tex = resolve(t.get("texture"))
                if tex: break
        effect_tex[ef.get("id")] = tex
    mat_tex = {}
    for m in root.iter(ns + "material"):
        ie = F(m, "c:instance_effect")
        mat_tex[m.get("id")] = effect_tex.get(ie.get("url", "")[1:]) if ie is not None else None

    geoms = {g.get("id"): g for g in root.iter(ns + "geometry")}

    def geom_tris(g):
        mesh = F(g, "c:mesh"); n = 0
        if mesh is None: return 0
        for c in mesh:
            tag = c.tag[len(ns):]
            if tag == "triangles": n += int(c.get("count", "0"))
            elif tag in ("polylist", "polygons"):
                vc = F(c, "c:vcount")
                n += sum(max(0, int(x) - 2) for x in vc.text.split()) if vc is not None and vc.text else int(c.get("count", "0"))
        return n

    # scene walk; a mesh node without a name takes the name of its parent (3ds Max export)
    inst = []   # (node name, world matrix, geometry, {symbol: material id})
    def walk(n, parent, pname=""):
        w = mat_mul(parent, node_matrix(n, ns)); nm = n.get("name") or pname
        for ig in FA(n, "c:instance_geometry"):
            g = geoms.get(ig.get("url", "")[1:]); bind = {}
            for im in ig.iter(ns + "instance_material"): bind[im.get("symbol")] = im.get("target", "")[1:]
            if g is not None: inst.append((nm or n.get("id") or "", w, g, bind))
        for c in FA(n, "c:node"): walk(c, w, nm)
    for vs in root.iter(ns + "visual_scene"):
        for n in FA(vs, "c:node"): walk(n, IDENT)
    inst = [i for i in inst if not re.search(r"col(lision)?[-_ ]?\d*$|^col", i[0], re.I) and geom_tris(i[2]) > 0]
    if node_pick: inst = [i for i in inst if node_pick in i[0].lower()]
    else:
        def lod(i):
            m = re.search(r"(\d+)$", i[0]); return int(m.group(1)) if m else -1
        if len(inst) > 1 and all(lod(i) >= 0 for i in inst):
            best = max(lod(i) for i in inst); inst = [i for i in inst if lod(i) == best]
    if not inst: print(f"{name}: no mesh nodes"); return 1

    def conv_p(p): return (p[0] * metre, p[2] * metre, -p[1] * metre) if up == "Z_UP" else (p[1] * metre, -p[0] * metre, p[2] * metre) if up == "X_UP" else (p[0] * metre, p[1] * metre, p[2] * metre)
    def conv_n(p): return (p[0], p[2], -p[1]) if up == "Z_UP" else (p[1], -p[0], p[2]) if up == "X_UP" else tuple(p)
    prims = {}   # material id -> (verts dict, pos, nrm, uv, idx)
    total = 0
    for nname, w, g, bind in inst:
        mesh = F(g, "c:mesh"); srcs = {}
        for s in FA(mesh, "c:source"):
            fa = F(s, "c:float_array"); acc = s.find(f"{ns}technique_common/{ns}accessor")
            if fa is None or fa.text is None: continue
            srcs[s.get("id")] = ([float(x) for x in fa.text.split()], int(acc.get("stride", "3")) if acc is not None else 3)
        vmap = {}
        for v in FA(mesh, "c:vertices"):
            vmap[v.get("id")] = {i.get("semantic"): i.get("source")[1:] for i in FA(v, "c:input")}
        for pr in mesh:
            tag = pr.tag[len(ns):]
            if tag not in ("triangles", "polylist", "polygons"): continue
            ins = {}; nin = 0
            for i in FA(pr, "c:input"):
                off = int(i.get("offset", "0")); nin = max(nin, off + 1); sem = i.get("semantic"); sid = i.get("source")[1:]
                if sem == "VERTEX":
                    for s2, id2 in vmap.get(sid, {}).items(): ins.setdefault(s2, (off, id2))
                elif sem == "TEXCOORD":
                    if "TEXCOORD" not in ins or int(i.get("set", "0")) < ins["TEXCOORD"][2]: ins["TEXCOORD"] = (off, sid, int(i.get("set", "0")))
                else: ins.setdefault(sem, (off, sid))
            if "POSITION" not in ins: continue
            polys = []
            if tag == "polygons":
                for p in FA(pr, "c:p"): polys.append([int(x) for x in (p.text or "").split()])
            else:
                p = F(pr, "c:p"); q = [int(x) for x in (p.text or "").split()] if p is not None else []
                if tag == "triangles": polys = [q[i:i + 3 * nin] for i in range(0, len(q) - 3 * nin + 1, 3 * nin)]
                else:
                    at = 0
                    for c in [int(x) for x in F(pr, "c:vcount").text.split()]: polys.append(q[at:at + c * nin]); at += c * nin
            mid = bind.get(pr.get("material"), pr.get("material")) or ""
            verts, pos, nrm, uv, idx = prims.setdefault(mid, ({}, [], [], [], []))
            ps, pst = srcs[ins["POSITION"][1]]
            nsrc = srcs.get(ins["NORMAL"][1]) if "NORMAL" in ins else None
            tsrc = srcs.get(ins["TEXCOORD"][1]) if "TEXCOORD" in ins else None
            for poly in polys:
                corner = []
                for k in range(0, len(poly), nin):
                    pi = poly[k + ins["POSITION"][0]]
                    ni = poly[k + ins["NORMAL"][0]] if nsrc else -1
                    ti = poly[k + ins["TEXCOORD"][0]] if tsrc else -1
                    key = (id(g), nname, pi, ni, ti)
                    vi = verts.get(key)
                    if vi is None:
                        x, y, z = ps[pi * pst:pi * pst + 3]
                        wp = (w[0] * x + w[1] * y + w[2] * z + w[3], w[4] * x + w[5] * y + w[6] * z + w[7], w[8] * x + w[9] * y + w[10] * z + w[11])
                        if nsrc:
                            x, y, z = nsrc[0][ni * nsrc[1]:ni * nsrc[1] + 3]
                            wn = (w[0] * x + w[1] * y + w[2] * z, w[4] * x + w[5] * y + w[6] * z, w[8] * x + w[9] * y + w[10] * z)
                            l = math.sqrt(sum(c * c for c in wn)) or 1; wn = tuple(c / l for c in wn)
                        else: wn = (0.0, 0.0, 1.0) if up == "Z_UP" else (0.0, 1.0, 0.0)
                        t = (tsrc[0][ti * tsrc[1]], 1.0 - tsrc[0][ti * tsrc[1] + 1]) if tsrc else (0.0, 0.0)
                        vi = len(pos); verts[key] = vi; pos.append(conv_p(wp)); nrm.append(conv_n(wn)); uv.append(t)
                    corner.append(vi)
                for k in range(1, len(corner) - 1): idx.extend((corner[0], corner[k], corner[k + 1])); total += 1

    # write
    os.makedirs(os.path.join(out, "textures"), exist_ok=True)
    index = {}
    for dp, _, fs in os.walk(tex_root):
        for f in fs: index.setdefault(f.lower(), os.path.join(dp, f))
    def put_tex(fn, dds=True):
        if not fn: return None
        p = index.get(fn.lower()); stem = os.path.splitext(fn)[0].lower()
        if not p:
            for ext in ("png", "jpg", "jpeg", "tga"):
                if stem + "." + ext in index: p = index[stem + "." + ext]; break
        if not p and dds and stem + ".dds" in index:
            dst = os.path.join(out, "textures", stem + ".png")
            if not os.path.exists(dst) and subprocess.run(["sips", "-s", "format", "png", index[stem + ".dds"], "--out", dst], capture_output=True).returncode != 0:
                dds_plain_to_png(index[stem + ".dds"], dst)
            return "textures/" + stem + ".png" if os.path.exists(dst) else None
        if not p: return None
        dst = os.path.join(out, "textures", os.path.basename(p).replace(" ", "_"))
        if not os.path.exists(dst): shutil.copyfile(p, dst)
        return "textures/" + os.path.basename(dst)
    blob = bytearray(); views = []; accs = []; gprims = []; gmats = []; gimgs = []; gtex = []; missing = []
    def add_view(data, target):
        while len(blob) % 4: blob.append(0)
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(data), "target": target}); blob.extend(data); return len(views) - 1
    def tex_index(uri):
        if uri not in gimgs: gimgs.append(uri); gtex.append({"source": len(gimgs) - 1})
        return gimgs.index(uri)
    for mid, (verts, pos, nrm, uv, idx) in prims.items():
        if not idx: continue
        fn = mat_tex.get(mid); uri = put_tex(fn)
        if fn and not uri: missing.append(fn)
        m = {"name": mid, "doubleSided": True, "pbrMetallicRoughness": {"metallicFactor": 0.0, "roughnessFactor": 0.9}}
        if uri is not None:
            m["pbrMetallicRoughness"]["baseColorTexture"] = {"index": tex_index(uri)}
            stem = os.path.splitext(fn)[0]
            for cand in (stem + "_NRM.png", re.sub(r"_DIF$", "", stem, flags=re.I) + "_NRM.png"):
                nu = put_tex(cand, False)   # DDS normal maps are usually swizzled (DXT5nm): left out
                if nu: m["normalTexture"] = {"index": tex_index(nu)}; break
        gmats.append(m)
        lo = [min(p[k] for p in pos) for k in range(3)]; hi = [max(p[k] for p in pos) for k in range(3)]
        vp = add_view(struct.pack(f"<{len(pos) * 3}f", *[c for p in pos for c in p]), 34962); accs.append({"bufferView": vp, "componentType": 5126, "count": len(pos), "type": "VEC3", "min": lo, "max": hi})
        vn = add_view(struct.pack(f"<{len(nrm) * 3}f", *[c for p in nrm for c in p]), 34962); accs.append({"bufferView": vn, "componentType": 5126, "count": len(nrm), "type": "VEC3"})
        vt = add_view(struct.pack(f"<{len(uv) * 2}f", *[c for p in uv for c in p]), 34962); accs.append({"bufferView": vt, "componentType": 5126, "count": len(uv), "type": "VEC2"})
        vi = add_view(struct.pack(f"<{len(idx)}I", *idx), 34963); accs.append({"bufferView": vi, "componentType": 5125, "count": len(idx), "type": "SCALAR"})
        n = len(accs)
        gprims.append({"attributes": {"POSITION": n - 4, "NORMAL": n - 3, "TEXCOORD_0": n - 2}, "indices": n - 1, "material": len(gmats) - 1})
    g = {"asset": {"version": "2.0", "generator": "dae2gltf.py"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"name": name, "mesh": 0}],
         "meshes": [{"name": name, "primitives": gprims}], "materials": gmats, "accessors": accs, "bufferViews": views,
         "buffers": [{"uri": name + ".bin", "byteLength": len(blob)}]}
    if gimgs: g["images"] = [{"uri": u} for u in gimgs]; g["textures"] = gtex
    with open(os.path.join(out, name + ".bin"), "wb") as f: f.write(blob)
    with open(os.path.join(out, name + ".gltf"), "w") as f: json.dump(g, f)
    allp = [p for v in prims.values() for p in v[1]]
    h = max(p[1] for p in allp) - min(p[1] for p in allp)
    print(f"{name}: {total} tris, {len(gmats)} materials, height {h:.2f} m, nodes {sorted(set(i[0] for i in inst))}, textures {gimgs}" + (f", MISSING {missing}" if missing else ""))
    return 0

sys.exit(main())
