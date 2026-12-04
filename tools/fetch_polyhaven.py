#!/usr/bin/env python3
"""Fetch Poly Haven CC0 models (1k glTF) plus their separate alpha/opacity maps.
   python3 tools/fetch_polyhaven.py <dest root> <name> [<name> ...]
Each model goes to <dest root>/<name>/ with the glTF's relative paths preserved. Alpha maps (which the glTF does not
reference: the 1k JPG base colour has no alpha channel) are saved to <name>/textures/. Models over 400 MB are skipped.
With --alpha-only, only the alpha maps are fetched (for folders that already hold the model)."""
import json, os, subprocess, sys, urllib.request

UA = "asset-fetch"
LIMIT = 400 * 1024 * 1024

def get_json(url):
    req = urllib.request.Request(url, headers={"User-Agent": UA})
    with urllib.request.urlopen(req, timeout=60) as r:
        return json.load(r)

def fetch(url, path, size):
    if os.path.exists(path) and (size is None or os.path.getsize(path) == size):
        return True
    os.makedirs(os.path.dirname(path), exist_ok=True)
    r = subprocess.run(["curl", "-sS", "-L", "--fail", "--retry", "3", "-A", UA, "-o", path + ".part", url])
    if r.returncode != 0:
        return False
    os.replace(path + ".part", path)
    return True

def safe_rel(rel):
    rel = os.path.normpath(rel)
    return None if rel.startswith("..") or os.path.isabs(rel) else rel

def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    alpha_only = "--alpha-only" in sys.argv
    root, names = args[0], args[1:]
    for name in names:
        try:
            j = get_json("https://api.polyhaven.com/files/" + name)
            g = j["gltf"]["1k"]["gltf"]
        except Exception as e:
            print(f"FAIL {name}: {e}"); continue
        inc = g.get("include", {})
        total = g.get("size", 0) + sum(v.get("size", 0) for v in inc.values())
        dest = os.path.join(root, name)
        ok = True
        if not alpha_only:
            if total > LIMIT:
                print(f"SKIP {name}: {total / 1048576:.0f} MB exceeds 400 MB"); continue
            ok = fetch(g["url"], os.path.join(dest, name + ".gltf"), g.get("size"))
            for rel, v in inc.items():
                rel = safe_rel(rel)
                if rel is None: ok = False; continue
                ok = fetch(v["url"], os.path.join(dest, rel), v.get("size")) and ok
        alphas = []
        for key, val in j.items():
            k = key.lower()
            if not isinstance(val, dict) or not (k.endswith("alpha") or k.endswith("opacity") or k.endswith("mask")): continue
            e = val.get("1k", {}).get("jpg") or val.get("1k", {}).get("png")
            if not e: continue
            fn = os.path.basename(e["url"].split("?")[0])
            if fetch(e["url"], os.path.join(dest, "textures", fn), e.get("size")): alphas.append(fn)
            else: ok = False
        print(f"{'OK  ' if ok else 'FAIL'} {name}: {total / 1048576:.1f} MB, alpha maps: {', '.join(alphas) if alphas else 'none'}", flush=True)

main()
