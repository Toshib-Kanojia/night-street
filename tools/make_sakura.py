#!/usr/bin/env python3
"""Derives a blossoming (or autumn-coloured) tree from a packed-source tree folder: same geometry, the leaf texture
replaced by one made with build/sakuratex. Standard library only.
   python3 -I tools/make_sakura.py <src folder> <dst folder> --leaf <substring of the leaf image file name>[,..]
           [--scale S] [--bark F] [sakuratex options: --r --pink --seed --density --size --mode --tint]
The glTF is copied with its buffers referenced in place (../<src>/...), bark textures likewise; --scale puts a uniform
scale on the root nodes; --bark F multiplies the base colour of the other materials (cherry bark is dark)."""
import json, os, subprocess, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
a = sys.argv[1:]; opt = {}
for k in ("--leaf", "--scale", "--bark", "--r", "--pink", "--seed", "--density", "--size", "--mode", "--tint"):
    if k in a: i = a.index(k); opt[k] = a[i + 1]; del a[i:i + 2]
src, dst = a[:2]; name = os.path.basename(dst.rstrip("/"))
gf = next(f for f in sorted(os.listdir(src)) if f.endswith(".gltf"))
g = json.load(open(os.path.join(src, gf)))
rel = os.path.relpath(src, dst)
os.makedirs(os.path.join(dst, "textures"), exist_ok=True)
for b in g.get("buffers", []):
    if b.get("uri") and not b["uri"].startswith("data:"): b["uri"] = rel + "/" + b["uri"]
keys = [k.lower() for k in opt["--leaf"].split(",")]
leaf_imgs = set()
for i, im in enumerate(g.get("images", [])):
    uri = im.get("uri", ""); base = os.path.basename(uri)
    if any(k in base.lower() for k in keys) and not any(t in base.lower() for t in ("_nor", "_nrm", "_arm", "_rough", "_spec")):
        out = f"textures/{name}_blossom{len(leaf_imgs)}.png"
        cmd = [os.path.join(ROOT, "build", "sakuratex"), os.path.join(src, uri), os.path.join(dst, out)]
        stem, ext = os.path.splitext(os.path.join(src, uri))
        for fr in ("_diff_", "_diffuse_", "_col_", "_color_"):       # Poly Haven keeps the opacity in a separate file
            if fr in stem.lower():
                j = stem.lower().index(fr)
                for to in ("_alpha_", "_opacity_"):
                    for e in (".jpg", ".png"):
                        c = stem[:j] + to + stem[j + len(fr):] + e
                        if os.path.exists(c) and "--alpha" not in cmd: cmd += ["--alpha", c]
        for k in ("--r", "--pink", "--seed", "--density", "--size", "--mode", "--tint"):
            if k in opt: cmd += [k, opt[k]]
        r = subprocess.run(cmd, capture_output=True, text=True); print((r.stdout + r.stderr).strip())
        if r.returncode: sys.exit(1)
        im["uri"] = out; leaf_imgs.add(i)
    elif uri and not uri.startswith("data:"): im["uri"] = rel + "/" + uri
if not leaf_imgs: sys.exit(f"{name}: no image matches {keys}")
leaf_tex = {i for i, t in enumerate(g.get("textures", [])) if t.get("source") in leaf_imgs}
for m in g.get("materials", []):
    pbr = m.setdefault("pbrMetallicRoughness", {}); bt = pbr.get("baseColorTexture", {}).get("index")
    if bt in leaf_tex:
        m.pop("normalTexture", None); pbr.pop("metallicRoughnessTexture", None); m.pop("occlusionTexture", None)   # they describe the leaves
    elif "--bark" in opt:
        f = float(opt["--bark"]); c = pbr.get("baseColorFactor", [1, 1, 1, 1]); pbr["baseColorFactor"] = [c[0] * f, c[1] * f, c[2] * f, c[3]]
if "--scale" in opt:
    s = float(opt["--scale"]); sc = g["scenes"][g.get("scene", 0)]["nodes"] if g.get("scenes") else range(len(g["nodes"]))
    g["nodes"].append({"name": name, "scale": [s, s, s], "children": list(sc)})
    if g.get("scenes"): g["scenes"][g.get("scene", 0)]["nodes"] = [len(g["nodes"]) - 1]
json.dump(g, open(os.path.join(dst, name + ".gltf"), "w"))
print(f"{name}: derived from {os.path.basename(src.rstrip('/'))}")
