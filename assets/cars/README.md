# Car models

Downloaded from Poly Pizza. All four are licensed Creative Commons Attribution 3.0 (CC-BY 3.0), so the authors must be credited wherever this is shared:

- `gtr.glb` — "Nissan GTR" by David Sirera — https://poly.pizza/m/a_HKCtYAv2W
- `n180.glb` — "1994 Nissan 180MX" by Grzybek — https://poly.pizza/m/c7vlPQ8dlt
- `rx7.glb` — "Mazda RX-7" by IvOfficial — https://poly.pizza/m/SnIoWlh7S2
- `ae86.glb` — "Toyota AE86" by IvOfficial — https://poly.pizza/m/ZEFWmOPSgh

The loader (`src/carassets.mm`) rescales and recolours them, separates the wheels so they can spin and steer, and skips any node named "Logos".

## Replacing the stand-ins

The Supra and Miata slots currently use the RX-7 and AE86. To use real ones, save a `.glb` here as `supra.glb` or `miata.glb` (also `silvia.glb`, `skyline.glb`) and run `make run`; the loader prefers those files and falls back if one does not fit.
Candidates on Sketchfab, both CC Attribution 4.0 (download needs a signed-in account, choose the GLB format):

- Toyota Supra MK4 (LowPoly) by Mike Farrant — https://sketchfab.com/3d-models/toyota-supra-mk4-lowpoly-36e53ad2f8f04e819baf5519dcb1bf7a
- low poly mazda mx-5 miata na (UPDATE) by SPDWKS — https://sketchfab.com/3d-models/819982eac6944241be32c62343c4d530

## supra.glb

"Toyota GR Supra GT GT300" by kadir kandemir (https://sketchfab.com/3d-models/toyota-gr-supra-gt-gt300-58efbe2b2e144d8e8edfcc0c64e55f88), downloaded by the project owner.
Licence: **Sketchfab Standard**, not Creative Commons. It may be used in this project but the model file must not be redistributed, so remove it before sharing the project.

## skyline.glb

"Nissan R34 Brians Fast Furious | www.vecarz.com" (https://skfb.ly/pNyEz) by vecarz is licensed under Creative Commons Attribution (http://creativecommons.org/licenses/by/4.0/).
Downloaded by the project owner; it replaces `gtr.glb` in the GT-R slot.
