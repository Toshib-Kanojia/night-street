#!/usr/bin/env python3
# gdetail.py <out.png> <cols> <cars> "<tune>|<tune>|..." "<view>,<view>,..."  : one sheet, every car x tune x view (views by name from gsheet.py's table, or raw "az=.. el=.. dist=.. look=..")
import sys
V = {"F": "az=35 el=12 dist=4.9", "S": "az=90 el=5 dist=5.0", "R": "az=145 el=14 dist=4.9", "T": "az=90 el=84 dist=4.7 look=0,0.3,0",
     "Fl": "az=20 el=4 dist=4.2 look=0,0.35,1.2", "Rl": "az=165 el=5 dist=4.2 look=0,0.4,-1.2", "W": "az=75 el=4 dist=3.0 look=0.6,0.35,1.0", "B": "az=180 el=8 dist=4.6 look=0,0.5,-1", "N": "az=0 el=6 dist=4.6 look=0,0.5,1",
     "Rw": "az=150 el=22 dist=3.9 look=0,0.8,-1.3", "Sl": "az=90 el=2 dist=4.2 look=0,0.3,0", "L": "az=-90 el=5 dist=5.0", "FL": "az=-35 el=12 dist=4.9",
     "Rc": "az=155 el=16 dist=2.9 look=0,0.8,-1.6", "Rs": "az=95 el=6 dist=2.6 look=0,0.8,-1.6", "Bc": "az=180 el=6 dist=2.6 look=0,0.5,-1.6", "Bl": "az=200 el=3 dist=2.2 look=0.2,0.3,-1.8",
     "Fc": "az=25 el=8 dist=2.8 look=0,0.4,1.6", "Fs": "az=90 el=3 dist=2.4 look=0,0.35,1.5", "Sc": "az=80 el=6 dist=2.8 look=0.5,0.35,0", "Wr": "az=105 el=4 dist=3.0 look=0.6,0.35,-1.0",
     "Tr": "az=90 el=80 dist=2.6 look=0,0.6,-1.4", "Tf": "az=90 el=80 dist=2.6 look=0,0.4,1.5", "Nc": "az=0 el=4 dist=3.0 look=0,0.4,1.4", "Uf": "az=15 el=1 dist=2.4 look=0,0.2,1.7", "Ur": "az=165 el=1 dist=2.4 look=0,0.25,-1.7"}
out, cols, cars, tunes, views = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4].split("|"), sys.argv[5].split(",")
raw = sys.argv[6] if len(sys.argv) > 6 else "0"
for c in cars:
    for t in tunes:
        for v in views: print(f"shot car={c} mode=1 light=1 raw={raw} tune={t or 'x=0'} {V.get(v, v)} label=car {c} {t} {v}")
print(f"sheet {out} {cols}")
