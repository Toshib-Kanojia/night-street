#!/usr/bin/env python3
"""Prepares the tree library for the game (run from the project root after tools/pack_all.py):
  - bakes the far-distance picture card of every species with build/treecard  -> assets/models/_cards/<name>.png
  - packs the leaf pictures four to a layer with build/treeatlas              -> assets/models/_cards/atlas_NN.png
  - writes src/trees.inc: the species list (order = TreeKind = card layer) and the picture alias table.
Build the two tools first (see the first lines of tools/treecard.mm and tools/treeatlas.mm)."""
import hashlib, os, struct, subprocess, sys
M = "assets/models"
# id, model, flags (1 = blossom: lit softly from every side)
SPECIES = [
    ("SAKURA_YOSHINO", "sakura_yoshino", 1), ("SAKURA_TALL", "sakura_tall", 1), ("SAKURA_KAWAZU", "sakura_kawazu", 1),
    ("SAKURA_GRAND", "sakura_grand", 1), ("SAKURA_YOUNG", "sakura_young", 1), ("SAKURA_SAPLING", "sakura_sapling", 1),
    ("MAPLE_RED", "maple_red", 0), ("MAPLE_ORANGE", "maple_orange", 0), ("GINKGO", "ginkgo_gold", 0),
    ("ZELKOVA", "3td_africatree_01", 0), ("GENERIC", "3td_generictree_01", 0), ("CAMPHOR", "3td_ciabatree_01", 0),
    ("MAHOGANY", "3td_africanmahogany_01", 0), ("MAHOGANY2", "3td_africanmahogany_02", 0),
    ("BIRCH", "3td_whitebirch01", 0), ("CONIFER", "3td_conifer04_tall", 0),
    ("BAMBOO", "3td_bamboo01", 0), ("BAMBOO_CANE", "yughues_bamboo", 0),
    ("PINE", "pine_sapling_medium", 0), ("PINE_B", "pine_sapling_medium_b", 0), ("PINE_C", "pine_sapling_medium_c", 0), ("PINE_SHAPED", "3td_acacciatree_01", 0),
    ("PALM1", "3td_palm01", 0), ("PALM2", "3td_palm02", 0), ("PALM3", "3td_palm03", 0), ("PALM_QUEEN", "3td_queenspalm01", 0), ("PALM_BEACH", "3td_beachpalm01", 0),
    ("PALM_BEND", "yughues_palm_bend", 0), ("PALM_DUAL", "yughues_palm_dual", 0), ("PALM_TRIO", "yughues_palm_trio", 0), ("PALM_TALL", "yughues_palm_v2", 0),
    ("BANANA", "3td_banana01", 0), ("BANANA2", "3td_banana02", 0),
    ("SHRUB_A", "searsia_burchellii", 0), ("SHRUB_B", "searsia_burchellii_b", 0), ("SHRUB_C", "searsia_burchellii_c", 0),
    ("SHRUB_D", "othonna_cerarioides", 0), ("SHRUB_E", "othonna_cerarioides_b", 0), ("PACHIRA", "pachira_aquatica_01", 0),
]
# bark pictures that tile (cannot share a layer) stand in for one another: one cherry bark, two broadleaf barks...
BARK = {"sakura_tall_0.png": "sakura_yoshino_0.png", "sakura_kawazu_0.png": "sakura_yoshino_0.png", "sakura_young_0.png": "sakura_yoshino_0.png",
        "sakura_grand_0.png": "sakura_yoshino_0.png", "sakura_sapling_0.png": "sakura_yoshino_0.png",
        "maple_orange_0.png": "3td_generictree_01_0.png", "maple_red_0.png": "3td_africatree_01_0.png",
        "3td_ciabatree_01_0.png": "3td_generictree_01_0.png", "3td_acacciatree_01_0.png": "3td_africatree_01_0.png",
        "3td_africanmahogany_02_0.png": "3td_africanmahogany_01_0.png", "3td_palm03_0.png": "3td_palm01_0.png"}

def subs(name):
    d = open(f"{M}/{name}.nsm", "rb").read()
    _, nv, ni, ns = struct.unpack("<4sIII", d[:16])
    o, out = 40, []
    vo = 40 + ns * 76; io = vo + nv * 32
    for k in range(ns):
        first, count, flags = struct.unpack("<III", d[o:o + 12]); tex = d[o + 12:o + 76].split(b"\0")[0].decode(); o += 76
        idx = set(struct.unpack(f"<{count}I", d[io + first * 4:io + (first + count) * 4]))
        uv = [struct.unpack("<2f", d[vo + i * 32 + 24:vo + i * 32 + 32]) for i in idx]
        inside = all(-0.011 <= u <= 1.011 and -0.011 <= v <= 1.011 for u, v in uv)
        out.append((tex, flags & 1, inside))
    return out

os.makedirs(f"{M}/_cards", exist_ok=True)
rows, canon, atlas, alias, full = [], {}, [], {}, []
for sid, name, fl in SPECIES:
    r = subprocess.run(["build/treecard", M, name, f"{M}/_cards/{name}.png"], capture_output=True, text=True)
    if r.returncode: sys.exit(f"treecard failed for {name}: {r.stderr}")
    _, h, fill, tris = r.stdout.split()[:4]
    rows.append((sid, name, float(h), float(fill), int(tris), fl))
    for tex, cut, inside in subs(name):
        if tex in alias: continue
        t = BARK.get(tex, tex)
        md = hashlib.md5(open(f"{M}/{t}", "rb").read()).hexdigest()
        t = canon.setdefault(md, t)
        if inside and tex not in BARK:
            if t not in atlas: atlas.append(t)
            alias[tex] = ("atlas", atlas.index(t))
        else:
            if t not in full: full.append(t)
            alias[tex] = (t, -1)
for k in range(0, len(atlas), 4):
    if subprocess.run(["build/treeatlas", f"{M}/_cards/atlas_{k // 4:02d}.png"] + [f"{M}/{t}" for t in atlas[k:k + 4]]).returncode: sys.exit("treeatlas failed")
with open("src/trees.inc", "w") as f:
    f.write("// The tree library: written by tools/pack_trees.py (do not edit by hand; edit the lists there and run it again).\n#pragma once\n")
    f.write("// species, in the order of their picture-card layers (a plant spot's kind; kinds below T_FIRST are the old generic ones)\n")
    f.write("enum TreeKind { T_FIRST = 16,\n  " + ", ".join(f"T_{r[0]}" + (" = T_FIRST" if i == 0 else "") for i, r in enumerate(rows)) + ", T_END };\n")
    f.write("// model file, its height (m), how much of its card's height the picture fills, triangles, flags (1 = blossom)\n")
    f.write("struct TreeSpecies { const char *model; float height, fill; int tris; unsigned flags; };\nstatic const TreeSpecies TREES[] = {\n")
    for r in rows: f.write(f'    {{"{r[1]}", {r[2]:.2f}f, {r[3]:.4f}f, {r[4]}, {r[5]}}},\n')
    f.write("};\n// the same species as rows of PLANTS (src/plants.inc): the card pictures the renderer loads\n#define TREE_CARD_ROWS \\\n")
    for i, r in enumerate(rows): f.write(f'    {{"../models/_cards/{r[1]}", {r[2]:.2f}f, {r[3]:.4f}f, T_FIRST + {i}}}, \\\n')
    f.write("\n// pictures that stand in for a model's own: another file (quarter -1), or a quarter of an atlas (0..3: column = q % 2, row = q / 2)\n")
    f.write("struct TreeTex { const char *tex, *to; int quarter; };\nstatic const TreeTex TREE_TEX[] = {\n")
    for tex, (to, q) in alias.items():
        if to == "atlas": f.write(f'    {{"{tex}", "_cards/atlas_{q // 4:02d}.png", {q % 4}}},\n')
        elif to != tex: f.write(f'    {{"{tex}", "{to}", -1}},\n')
    f.write("};\n")
print(f"{len(rows)} species, {len(atlas)} pictures in {(len(atlas) + 3) // 4} atlas layers, {len(full)} full layers: {(len(atlas) + 3) // 4 + len(full)} layers in all")
