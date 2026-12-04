#!/usr/bin/env python3
"""Textured OBJ -> glTF (.gltf + .bin) for tools/meshpack, and GLB -> glTF with the images written out as files.
Standard library only.
   python3 -I tools/objtex2gltf.py obj <in.obj> <out folder> <name> --diffuse <textures/file> [--normal <textures/file>] [--scale S]
   python3 -I tools/objtex2gltf.py glb <in.glb> <out folder> <name>
obj: the whole file becomes one mesh with one material (the single-texture plants of Yughues/Nobiax); the texture
paths are written as given, relative to the out folder (put the files there yourself, PNG with alpha for cutout).
glb: buffer 0 goes to <name>.bin, embedded images to textures/<image name>.<ext>; everything else is kept as is."""
import json, os, struct, sys

def write_gltf(out, name, pos, nrm, uv, idx, diffuse, normal):
    blob = bytearray(); views = []; accs = []
    def add(data, target, **acc):
        while len(blob) % 4: blob.append(0)
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(data), "target": target}); blob.extend(data)
        accs.append(dict(bufferView=len(views) - 1, **acc)); return len(accs) - 1
    lo = [min(p[k] for p in pos) for k in range(3)]; hi = [max(p[k] for p in pos) for k in range(3)]
    a_p = add(struct.pack(f"<{len(pos) * 3}f", *[c for p in pos for c in p]), 34962, componentType=5126, count=len(pos), type="VEC3", min=lo, max=hi)
    a_n = add(struct.pack(f"<{len(nrm) * 3}f", *[c for p in nrm for c in p]), 34962, componentType=5126, count=len(nrm), type="VEC3")
    a_t = add(struct.pack(f"<{len(uv) * 2}f", *[c for p in uv for c in p]), 34962, componentType=5126, count=len(uv), type="VEC2")
    a_i = add(struct.pack(f"<{len(idx)}I", *idx), 34963, componentType=5125, count=len(idx), type="SCALAR")
    images = [{"uri": diffuse}] + ([{"uri": normal}] if normal else [])
    mat = {"name": name, "doubleSided": True, "pbrMetallicRoughness": {"baseColorTexture": {"index": 0}, "metallicFactor": 0.0, "roughnessFactor": 0.9}}
    if normal: mat["normalTexture"] = {"index": 1}
    g = {"asset": {"version": "2.0", "generator": "objtex2gltf.py"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"name": name, "mesh": 0}],
         "meshes": [{"name": name, "primitives": [{"attributes": {"POSITION": a_p, "NORMAL": a_n, "TEXCOORD_0": a_t}, "indices": a_i, "material": 0}]}],
         "materials": [mat], "images": images, "textures": [{"source": i} for i in range(len(images))],
         "accessors": accs, "bufferViews": views, "buffers": [{"uri": name + ".bin", "byteLength": len(blob)}]}
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, name + ".bin"), "wb") as f: f.write(blob)
    with open(os.path.join(out, name + ".gltf"), "w") as f: json.dump(g, f)
    print(f"{name}: {len(idx) // 3} tris, height {hi[1] - lo[1]:.2f} m")

def obj_main(a):
    opt = {}
    for k in ("--diffuse", "--normal", "--scale"):
        if k in a: i = a.index(k); opt[k] = a[i + 1]; del a[i:i + 2]
    src, out, name = a[:3]; s = float(opt.get("--scale", "1"))
    V = []; VT = []; VN = []; verts = {}; pos = []; nrm = []; uv = []; idx = []
    for line in open(src, errors="replace"):
        t = line.split()
        if not t: continue
        if t[0] == "v": V.append((float(t[1]) * s, float(t[2]) * s, float(t[3]) * s))
        elif t[0] == "vt": VT.append((float(t[1]), 1.0 - float(t[2])))
        elif t[0] == "vn": VN.append((float(t[1]), float(t[2]), float(t[3])))
        elif t[0] == "f":
            corner = []
            for tok in t[1:]:
                pp = (tok.split("/") + ["", ""])[:3]
                def ix(x, n): x = int(x) if x else 0; return x - 1 if x > 0 else n + x if x < 0 else -1
                key = (ix(pp[0], len(V)), ix(pp[1], len(VT)), ix(pp[2], len(VN)))
                vi = verts.get(key)
                if vi is None:
                    vi = len(pos); verts[key] = vi; pos.append(V[key[0]]); uv.append(VT[key[1]] if key[1] >= 0 else (0.0, 0.0)); nrm.append(VN[key[2]] if key[2] >= 0 else (0.0, 1.0, 0.0))
                corner.append(vi)
            for k in range(1, len(corner) - 1): idx.extend((corner[0], corner[k], corner[k + 1]))
    write_gltf(out, name, pos, nrm, uv, idx, opt["--diffuse"], opt.get("--normal"))

def glb_main(a):
    src, out, name = a[:3]
    d = open(src, "rb").read()
    if d[:4] != b"glTF": sys.exit("not a GLB")
    n = struct.unpack_from("<I", d, 12)[0]; g = json.loads(d[20:20 + n]); at = 20 + n
    bn = struct.unpack_from("<I", d, at)[0]; binc = d[at + 8:at + 8 + bn]
    os.makedirs(os.path.join(out, "textures"), exist_ok=True)
    for i, im in enumerate(g.get("images", [])):
        if "bufferView" not in im: continue
        v = g["bufferViews"][im.pop("bufferView")]; data = binc[v.get("byteOffset", 0):v.get("byteOffset", 0) + v["byteLength"]]
        ext = "png" if data[:4] == b"\x89PNG" else "jpg"
        fn = "".join(c if c.isalnum() or c in "_-" else "_" for c in (im.get("name") or f"image{i}")) + "." + ext
        with open(os.path.join(out, "textures", fn), "wb") as f: f.write(data)
        im.pop("mimeType", None); im["uri"] = "textures/" + fn
    g["buffers"][0]["uri"] = name + ".bin"
    with open(os.path.join(out, name + ".bin"), "wb") as f: f.write(binc)
    with open(os.path.join(out, name + ".gltf"), "w") as f: json.dump(g, f)
    print(f"{name}: {len(g.get('images', []))} images, {len(g.get('meshes', []))} meshes")

a = sys.argv[1:]
if len(a) < 4 or a[0] not in ("obj", "glb"): sys.exit(__doc__)
(obj_main if a[0] == "obj" else glb_main)(a[1:])
