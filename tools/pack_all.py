#!/usr/bin/env python3
"""Runs build/meshpack over every model in assets/plants_src and assets/props_src and renders a preview of each.
   python3 tools/pack_all.py [--dry] [name ...]
A model file often holds several things side by side (plant variants a/b/c, clean and rusted versions, the pieces
of a modular kit). Root nodes whose footprints touch are taken as one object; each object is packed on its own:
  plants   every root node is a variant: <name>.nsm is the tallest, others are <name>_b, _c, ... (at most 4)
  props    <name>.nsm is the main object; other versions of similar size are named after their nodes
  kits     (modular_*) every root node is a piece, <name>__<piece>.nsm; the biggest piece gets the kit's triangle budget,
           the others in proportion. modular_electricity_poles is packed as its three ready-made poles instead.
Objects of one model share their textures (<name>_m<material>.png)."""
import os, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOL = os.path.join(ROOT, "build", "meshpack")
OUT = os.path.join(ROOT, "assets", "models")
POTTED = {"potted_plant_01", "potted_plant_02"}
LOW = {"concrete_road_barrier", "concrete_road_barrier_02", "old_tyre", "plastic_crate_03", "cardboard_box_01", "Barrel_01", "fire_hydrant", "water_manhole_cover"}
KITS = {"modular_fire_escape", "modular_electricity_poles", "modular_chainlink_fence", "modular_airduct_rectangular_01", "modular_pipes"}
MAX_PLANT_VARIANTS = 4


def rows_of(folder):
    rows = []
    for line in subprocess.run([TOOL, "--list", folder], capture_output=True, text=True).stdout.splitlines():
        f = line.split("\t")
        rows.append(dict(idx=int(f[0]), name=f[1], tris=int(f[2]), lo=[float(x) for x in f[3:6]], hi=[float(x) for x in f[6:9]]))
    return rows

def obj(nodes):
    nodes = sorted(nodes, key=lambda r: r["idx"])
    return dict(nodes=nodes, tris=sum(r["tris"] for r in nodes), height=max(r["hi"][1] for r in nodes) - min(r["lo"][1] for r in nodes),
                first=nodes[0]["idx"], name=os.path.commonprefix([r["name"] for r in nodes]).rstrip("_. "))

def touching(rows):
    """root nodes whose footprints touch form one object"""
    par = list(range(len(rows)))
    def find(i):
        while par[i] != i: par[i] = par[par[i]]; i = par[i]
        return i
    m = 0.01
    for i, a in enumerate(rows):
        for j in range(i):
            b = rows[j]
            if all(a["lo"][k] - m <= b["hi"][k] and b["lo"][k] - m <= a["hi"][k] for k in (0, 2)): par[find(i)] = find(j)
    groups = {}
    for i, r in enumerate(rows): groups.setdefault(find(i), []).append(r)
    return sorted((obj(g) for g in groups.values()), key=lambda o: o["first"])

def plan(kind, name, folder):
    rows = rows_of(folder)
    if not rows: return []
    jobs = []
    if kind == "plant":
        objs = [obj(rows)] if name in POTTED else sorted((obj([r]) for r in rows), key=lambda o: -o["height"])
        n = 1500 if name in POTTED else 9000 if objs[0]["height"] > 6 else 3000
        for i, o in enumerate(objs[:MAX_PLANT_VARIANTS]):
            jobs.append((name if i == 0 else f"{name}_{chr(ord('a') + i)}", o, n, []))
    elif name == "modular_electricity_poles":   # the presets are complete poles; the loose parts are left out
        presets = {}
        for r in rows:
            if r["name"].startswith("preset_"): presets.setdefault(r["name"][:9], []).append(r)
        for i, k in enumerate(sorted(presets)):
            jobs.append((name if i == 0 else f"{name}_{chr(ord('a') + i)}", obj(presets[k]), 5000, ["--prop", "--texsize", "1024"]))
    elif name in KITS:
        big = max(r["tris"] for r in rows)
        for r in rows:
            piece = r["name"]
            for pre in (name + "_", "modular_chainlink_", "modular_"):
                if piece.startswith(pre): piece = piece[len(pre):]; break
            piece = piece.replace(".", "_")
            jobs.append((f"{name}__{piece}", obj([r]), min(r["tris"], max(300, round(5000 * r["tris"] / big))), ["--prop", "--texsize", "1024"]))
    else:
        objs = touching(rows)
        n = 1200 if name in LOW else 2500
        main_ = next((o for o in objs if any(r["name"] == name for r in o["nodes"])), max(objs, key=lambda o: o["tris"]))
        jobs.append((name, main_, n, ["--prop"])); used = {name}
        for i, o in enumerate(objs):
            if o is main_ or o["tris"] * 10 < main_["tris"] * 3: continue
            out = o["name"] if o["name"].startswith(name) and o["name"] not in used else f"{name}_v{i + 1}"
            used.add(out); jobs.append((out, o, n, ["--prop"]))
    share = len(jobs) > 1 or len(rows) > sum(len(j[1]["nodes"]) for j in jobs)
    return [(out, o, n, extra + (["--sharetex", name] if share else [])) for out, o, n, extra in jobs]

def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]; dry = "--dry" in sys.argv
    os.makedirs(os.path.join(OUT, "_preview"), exist_ok=True)
    for kind, sub in (("plant", "plants_src"), ("prop", "props_src")):
        base = os.path.join(ROOT, "assets", sub)
        for name in sorted(os.listdir(base)):
            folder = os.path.join(base, name)
            if not os.path.isdir(folder) or (args and name not in args): continue
            if not any(f.endswith(".gltf") for f in os.listdir(folder)): print(f"{name}: no glTF in folder, skipped", flush=True); continue
            for out, o, n, extra in plan(kind, name, folder):
                cmd = [TOOL, folder, os.path.join(OUT, out), "--tris", str(n), "--node", ",".join(str(r["idx"]) for r in o["nodes"])] + extra
                if dry: print(out, n, o["tris"], f'{o["height"]:.2f}', [r["name"] for r in o["nodes"]][:4], " ".join(extra)); continue
                r = subprocess.run(cmd, capture_output=True, text=True)
                print((r.stdout.strip() or f"{out}: FAILED") + (" | " + r.stderr.strip() if r.stderr.strip() else ""), flush=True)
                if r.returncode == 0: subprocess.run([TOOL, "--view", os.path.join(OUT, out + ".nsm"), os.path.join(OUT, "_preview", out + ".png")])

main()
