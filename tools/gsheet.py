#!/usr/bin/env python3
# Writes scripts for the garage contact sheets (NS_GSHEET, see src/garagesheet.mm).
#   gsheet.py <outdir> <tag> [cars] [families]     e.g. gsheet.py captures before 0123 wheels,stance,body,paint,livery,lights,wear
import sys
out, tag = sys.argv[1], sys.argv[2]
cars = [int(c) for c in (sys.argv[3] if len(sys.argv) > 3 else "0123")]
fams = (sys.argv[4] if len(sys.argv) > 4 else "wheels,stance,body,paint,livery,lights,wear").split(",")
NAME = ["rx7", "skyline", "supra", "lancer"]
RAW = 1 if tag == "before" else 0
V = {"F": "az=35 el=12 dist=4.9", "S": "az=90 el=5 dist=5.0", "R": "az=145 el=14 dist=4.9", "T": "az=90 el=84 dist=4.7 look=0,0.3,0",
     "Fl": "az=20 el=4 dist=4.2 look=0,0.35,1.2", "Rl": "az=165 el=5 dist=4.2 look=0,0.4,-1.2", "W": "az=75 el=4 dist=3.0 look=0.6,0.35,1.0", "B": "az=180 el=8 dist=4.6 look=0,0.5,-1", "N": "az=0 el=6 dist=4.6 look=0,0.5,1",
     "Rw": "az=150 el=22 dist=3.9 look=0,0.8,-1.3", "Sl": "az=90 el=2 dist=4.2 look=0,0.3,0", "L": "az=-90 el=5 dist=5.0", "FL": "az=-35 el=12 dist=4.9"}
def shot(c, tune, view, label): print(f"shot car={c} mode=1 light=1 raw={RAW} tune={tune or 'x=0'} {V[view]} label={label} {view}")
def sheet(c, fam, n, cols=4): print(f"sheet {out}/{tag}_{NAME[c]}_{fam}{n}.png {cols}")
for c in cars:
    if "wheels" in fams:
        for d in range(8): shot(c, f"wheel={d}", "S", f"wheel {d}"); shot(c, f"wheel={d}", "W", f"wheel {d}")
        sheet(c, "wheels", 1)
        for sz in (-1, 0, 1, 2):
            for pr in (0, 1, 2): shot(c, f"wheel=1,size={sz},profile={pr}", "S", f"size {sz} prof {pr}")
        for sz in (-1, 2): shot(c, f"wheel=0,size={sz},profile={0 if sz < 0 else 2}", "S", f"factory size {sz}")
        for rc in range(6): shot(c, f"wheel=4,rimcol={rc},caliper={rc}", "W", f"rimcol {rc} caliper {rc}")
        sheet(c, "wheels", 2)
    if "stance" in fams:
        for r in range(5): shot(c, f"wheel=1,ride={r}", "S", f"ride {r}"); shot(c, f"wheel=1,ride={r}", "Fl", f"ride {r}")
        for cam in range(5): shot(c, f"wheel=1,camber={cam}", "N", f"camber {cam}"); shot(c, f"wheel=1,camber={cam}", "B", f"camber {cam}")
        sheet(c, "stance", 1)
        for tr in range(4): shot(c, f"wheel=1,track={tr}", "N", f"track {tr}"); shot(c, f"wheel=1,track={tr}", "T", f"track {tr}")
        for w in (0, 5):
            shot(c, f"wheel={w},ride=4,camber=4,track=3,size=2,profile=2", "F", f"wheel {w} all max"); shot(c, f"wheel={w},ride=4,camber=4,track=3,size=2,profile=2", "S", f"wheel {w} all max")
            shot(c, f"wheel={w},ride=4,camber=4,track=3,size=2,profile=2", "N", f"wheel {w} all max"); shot(c, f"wheel={w},ride=4,camber=4,track=3,size=2,profile=2", "B", f"wheel {w} all max")
        sheet(c, "stance", 2)
    if "body" in fams:
        for sp in (1, 2):
            for v in ("F", "Fl", "S", "T"): shot(c, f"splitter={sp}", v, f"splitter {sp}")
        for sk in (1, 2):
            for v in ("F", "Sl", "R", "T"): shot(c, f"skirts={sk}", v, f"skirts {sk}")
        sheet(c, "body", 1)
        for w in range(5):
            for v in ("F", "S", "Rw", "T"): shot(c, f"wing={w}", v, f"wing {w}")
        sheet(c, "wing", 1)
        for e in range(5):
            for v in ("B", "Rl", "R", "S"): shot(c, f"exhaust={e}", v, f"exhaust {e}")
        sheet(c, "exhaust", 1)
        for v in ("F", "S", "R", "T", "Fl", "Rl", "Rw", "Sl"): shot(c, "splitter=2,skirts=2,wing=4,exhaust=4,ride=4,wheel=3", v, "full kit lowered")
        sheet(c, "kit", 1)
    if "paint" in fams:
        for p in range(13): shot(c, f"paint={p}", "F", f"paint {p}")
        for f in range(1, 4): shot(c, f"paint=4,finish={f}", "F", f"paint 4 finish {f}")
        sheet(c, "paint", 1)
        for p in (1, 3, 6, 8):
            for v in ("S", "R", "T", "FL"): shot(c, f"paint={p},finish={p % 5}", v, f"paint {p} finish {p % 5}")
        sheet(c, "paint", 2)
        for p in (1, 6):
            for v in ("F", "Sl", "R", "T"): shot(c, f"paint={p},splitter=1,skirts=1,wing=2", v, f"paint {p} + painted parts")
        sheet(c, "paint", 3)
    if "livery" in fams:
        for l in range(-1 if tag != "before" else 0, 6):
            for v in ("F", "S", "L", "T"): shot(c, f"livery={l}", v, f"livery {l}")
        sheet(c, "livery", 1)
        for l in range(1, 6):
            for v in ("F", "S", "R", "T"): shot(c, f"livery={l},paint={1 if l % 2 else 3}", v, f"livery {l} paint {1 if l % 2 else 3}")
        sheet(c, "livery", 2)
    if "lights" in fams:
        for g in range(6): shot(c, f"glass={g}", "F", f"glass {g}")
        for h in range(5): shot(c, f"head={h}", "N", f"head {h}")
        for u in range(1, 6): shot(c, f"glow={u}", "S", f"glow {u}")
        sheet(c, "lights", 1)
    if "wear" in fams:
        for d in (0.2, 0.4, 0.6, 0.8, 1.0):
            for v in ("F", "S", "R", "T"): shot(c, f"dirt={d}", v, f"dirt {d}")
        sheet(c, "dirt", 1)
        for p in (1, 8):
            for d in (0.5, 1.0):
                for v in ("F", "R"): shot(c, f"paint={p},dirt={d}", v, f"paint {p} dirt {d}")
        sheet(c, "dirt", 2)
        for dm in ("dmgf=0.5", "dmgf=1", "dmgr=0.5", "dmgr=1", "dmgl=0.6", "dmgx=1", "dmgf=1,dmgr=1,dmgl=1,dmgx=1"):
            for v in ("F", "S", "R", "L" if "dmgl" in dm else "T"): shot(c, dm, v, dm)
        sheet(c, "damage", 1)
        for dm in ("dmgf=1,splitter=2,exhaust=4,dmgr=1,skirts=2,wing=3,dmgl=1",):
            for v in ("F", "Fl", "R", "Rl"): shot(c, dm, v, "kit + damage")
        sheet(c, "damage", 2)
