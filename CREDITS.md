# Credits

Third-party assets used by Night Street. Keep this file with the project wherever it is shared.

## Cars

- "Nissan R34 Brians Fast Furious | www.vecarz.com" (https://skfb.ly/pNyEz) by vecarz is licensed under Creative Commons Attribution (http://creativecommons.org/licenses/by/4.0/).
- "1994 Nissan 180MX" (https://poly.pizza/m/c7vlPQ8dlt) by Grzybek is licensed under Creative Commons Attribution (https://creativecommons.org/licenses/by/3.0/).
- "Toyota AE86" (https://poly.pizza/m/ZEFWmOPSgh) by IvOfficial is licensed under Creative Commons Attribution (https://creativecommons.org/licenses/by/3.0/).
- "Mazda RX-7" (https://poly.pizza/m/SnIoWlh7S2) by IvOfficial is licensed under Creative Commons Attribution (https://creativecommons.org/licenses/by/3.0/). Fallback for the Supra slot.
- "Nissan GTR" (https://poly.pizza/m/a_HKCtYAv2W) by David Sirera is licensed under Creative Commons Attribution (https://creativecommons.org/licenses/by/3.0/). Fallback for the GT-R slot.
- "Toyota GR Supra GT GT300" (https://sketchfab.com/3d-models/toyota-gr-supra-gt-gt300-58efbe2b2e144d8e8edfcc0c64e55f88) by kadir kandemir, under the Sketchfab Standard licence. This file may not be redistributed: remove `assets/cars/supra.glb` before sharing the project.

- Mitsubishi Lancer Evolution model (`assets/cars/lancer.glb`, converted from `lancer.obj` with `tools/obj2glb.py`), downloaded by the project owner. **Author, source and licence not yet recorded: add them here before sharing the project.**

## People

- "Man" (https://poly.pizza/m/HMnuH5geEG) and "Woman in Dress" (https://poly.pizza/m/zMyPlQXBzq) by Quaternius, Public Domain (CC0).

## Textures

- Surface textures from Poly Haven (https://polyhaven.com), Public Domain (CC0).

## Added 2026-11-11

- **Mazda RX-7 (tuned)** — `assets/cars/rx7fd.glb`, converted from the owner's download `Mazda+RX7+obj.rar` with `tools/obj2glb.py`.
  Author, source page and licence were not recorded with the download: **fill these in before sharing the project.**
- **Low Poly People Free Sample Pack** by Denys Almaral — `assets/people/crowd.glb` (the standing bystanders).
  https://sketchfab.com/3d-models/low-poly-people-free-sample-pack-f2616c6a06c44841bf1ddf5e9486571e
  Sketchfab Standard licence: usable in the project, but the file itself must not be redistributed — remove `assets/people/crowd.glb` before sharing the source.
- The patrol car and the broadcasting tower are generated in code (`src/cars.cpp`, `src/scene.cpp`); no third-party assets.

Not used: `worker_man.glb` (a 267k-triangle static scan with no skeleton, so it cannot walk or be posed) and the Crown Victoria police
`textures.zip` (textures only; the matching car mesh was not in the download).

## Physics engine (game only)

- **Jolt Physics 5.7.0** by Jorrit Rouwe — https://github.com/jrouwe/JoltPhysics — MIT licence.
  Source in `third_party/JoltPhysics` (library and vehicle samples only), built into `build/libjolt.a` by the Makefile.

## Car surface textures (added 2026-11-18)

All from ambientCG (https://ambientcg.com), licensed Creative Commons CC0 1.0 Universal (https://docs.ambientcg.com/license/). The 1K JPG sets are kept in `assets/cartex_src/`; the maps the game uses are copied to `textures/car_*.jpg`.

| Game file | Source set | Map used |
|---|---|---|
| `car_carbon.jpg` | Fabric004 | Color |
| `car_rubber.jpg` | Rubber004 | Color |
| `car_metal.jpg` | Metal049A | Color |
| `car_leather.jpg` | Leather037 | Color |
| `car_scratches.jpg` | Scratches005 | Opacity |
| `car_imperfections.jpg` | SurfaceImperfections003 | Opacity |

Also downloaded and not yet used: Metal032, Plastic010 (ambientCG, CC0), and `assets/cartex_src/plate/JapaneseLicensePlateDwg.svg` (Wikimedia Commons, released into the public domain by its author: https://commons.wikimedia.org/wiki/File:JapaneseLicensePlateDwg.svg).

## Trees and shrubs (added 2026-11-18)

Every tree and shrub that is drawn as a picture card comes from a Poly Haven model (https://polyhaven.com), licensed CC0 (https://polyhaven.com/license). The models (glTF, 1k textures) are kept in `assets/plants_src/`; `tools/plantbake.mm` renders each one from the front and the side into `assets/plants/<file>.png`, and the game stands those two views up as crossed cards.

| Game picture | Poly Haven model | Used as |
|---|---|---|
| `broadleaf_a.png` | jacaranda_tree | large broadleaf |
| `broadleaf_b.png` | island_tree_02 | broadleaf |
| `small_a.png` | tree_small_02 | small tree |
| `pine_young.png` | pine_sapling_small | pine |
| `fir_young.png` | fir_sapling | young fir |
| `fir_tall.png` | fir_tree_01 | tall fir |
| `bush_a.png` | searsia_lucida | shrub |

Also downloaded and not used: shrub_03, fern_02 (their leaves need a transparency map that the 1k JPG download does not carry).

## Material library (buildings, pavements, roofs, shutters, bark)

71 PBR materials (colour, normal, roughness / AO / metal, 1K) from Poly Haven (https://polyhaven.com), all CC0.
The exact list is in `tools/fetch_materials.py`, which downloads them into `assets/materials/`.

## Tree, shrub and street-furniture models

Poly Haven (https://polyhaven.com), CC0: jacaranda_tree, fir_tree_01, fir_sapling, fir_sapling_medium, pine_sapling_small,
island_tree_01/02/03, tree_small_02, searsia_lucida, shrub_01/02/03/04, fern_02, wild_rooibos_bush, potted_plant_01/02, and the
props listed in `tools/fetch_polyhaven.py`. Reduced to game size by `tools/meshpack.mm` into `assets/models/`.

## meshoptimizer

`third_party/meshoptimizer` (https://github.com/zeux/meshoptimizer), MIT licence, used by the model reduction tool only.


## Radio music (added 2026-11-23)

Every track in `assets/music/` is Public Domain (CC0 1.0, https://creativecommons.org/publicdomain/zero/1.0/), downloaded from OpenGameArt.org.
Files marked (m4a) were converted from the author's WAV/FLAC to AAC with `afconvert`; the MP3s are the authors' own files, renamed.

- "Midnight Cruiser" by Zane Little Music — https://opengameart.org/content/midnight-cruiser — CC0 (`midnight_cruiser.mp3`)
- "Drive" by Zane Little Music — https://opengameart.org/content/drive-0 — CC0 (`drive.mp3`)
- "Freeway Fumes" by Zane Little Music — https://opengameart.org/content/freeway-fumes — CC0 (`freeway_fumes.mp3`)
- "We Drove All Night" (from "We Drove All Night - Game Soundtrack") by Holizna — https://opengameart.org/content/we-drove-all-night-game-soundtrack — CC0 (`we_drove_all_night.m4a`)
- "NIGHTDRIV3R" by R0B B3RY — https://opengameart.org/content/nightdriv3r — CC0 (`nightdriv3r.mp3`)
- "DJ Synth Wave / Funk" by Alex McCulloch (Pro Sensory) — https://opengameart.org/content/dj-synth-wave-funk — CC0 (`dj_synth_wave.mp3`)
- "Blue Rain" by Alex McCulloch (Pro Sensory) — https://opengameart.org/content/blue-rain — CC0 (`blue_rain.mp3`)
- "Coffee House Bump" by OatCog — https://opengameart.org/content/coffee-house-bump — CC0 (`coffee_house_bump.m4a`)
- "Japanese Lofi HipHop Track" by pickentcode — https://opengameart.org/content/japanese-lofi-hiphop-track — CC0 (`japanese_lofi_hiphop.mp3`)
- "Slow Stride" by isaiah658 — https://opengameart.org/content/slow-stride — CC0 (`slow_stride.m4a`)
- "A Day In, Night Out" by Tsorthan Grove — https://opengameart.org/content/a-day-in-night-out — CC0 (`a_day_in_night_out.m4a`)
- "Fever Stadium" and "Fever Stadium (Climax)" by MintoDog — https://opengameart.org/content/fever-stadium — CC0 (`fever_stadium.mp3`, `fever_stadium_climax.mp3`)
- "Technomania101" (no-tempo-change version) by Fupi — https://opengameart.org/content/technomania101-2000s-europop-electronic-dance-music — CC0 (`technomania101.m4a`)


## People (added 2026-11-23): Microsoft Rocketbox avatars and motion capture

The pedestrians are characters and motion-capture clips from the **Microsoft Rocketbox Avatar Library**
(https://github.com/microsoft/Microsoft-Rocketbox), MIT licence. The downloaded originals are kept in
`assets/people_src/rocketbox/` (with the library's own `LICENSE.md`); `tools/peoplepack.mm` converts them into
`assets/people_packed/` (21 characters: Male_Adult_01..08, Female_Adult_01..08, Business_Male_01..03,
Business_Female_01..02; 103 clips), which is what the game loads. The MIT notice must travel with the packed files:

> MIT License. Copyright (c) 2020 Microsoft.
> Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
> documentation files (the "Software"), to deal in the Software without restriction, including without limitation
> the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and
> to permit persons to whom the Software is furnished to do so, subject to the following conditions: The above
> copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO
> THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
> AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF
> CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
> IN THE SOFTWARE.

The library's authors ask that work using it cite: M. Gonzalez-Franco et al., "The Rocketbox Library and the Utility
of Freely Available Rigged Avatars", Frontiers in Virtual Reality, 2020.

`assets/people/crowd.glb` (Low Poly People Free Sample Pack, not redistributable) is **no longer loaded or copied
into the build** and can be deleted. The Quaternius man and woman (CC0) remain only as the fallback used when
`assets/people_packed/` is missing.

## ufbx

`third_party/ufbx` (https://github.com/ufbx/ufbx) by Samuli Raivio, MIT licence (or public domain, at the user's
choice; see `third_party/ufbx/LICENSE`). Used by `tools/peoplepack.mm` only, to read the FBX files; it is not part
of the game binary.

## Tree library (added 2026-11-23)

The trees planted by species (cherries, ginkgo, street broadleaves, maples, birch, conifers, bamboo, pines, palms, bananas,
garden shrubs). All sources are CC0 / public domain: no attribution is required, the credit is given anyway. Full list with the
original archive names: `assets/plants_src/SOURCES.txt`. Models are reduced by `tools/meshpack.mm`; `tools/pack_trees.py`
bakes each species' far picture card (`tools/treecard.mm`) and packs the leaf pictures four to a layer (`tools/treeatlas.mm`).

| Models in `assets/models/` | Source | Author | Licence |
|---|---|---|---|
| `3td_*` (generic tree, ciaba tree, Africa tree, African mahogany 01/02, acacia, white birch, tall conifer, bamboo, palms 01/02/03, queen palm, beach palm, banana 01/02) | "3TD Starter Pack #1", "3TD Tropical Environment Pack v2.0", "3TD Africa Savanna Pack v1.0" — https://opengameart.org/content/3td-starter-pack-1 , https://opengameart.org/content/3td-tropical-environment-pack-v20 , https://opengameart.org/content/3td-africa-savanna-pack-v10 | Ron Kapaun (3 Tier Digital Studios) | CC0 |
| `yughues_palm_bend`, `yughues_palm_dual`, `yughues_palm_trio` | "Free palm treeZ v3" — https://opengameart.org/content/free-palm-treez-v3 | Yughues (Nobiax) | CC0 |
| `yughues_palm_v2` | "Palm tree v2" — https://opengameart.org/content/palm-tree-v2 | Yughues (Nobiax) | CC0 |
| `yughues_bamboo` | "Free Bamboo v1" — https://opengameart.org/content/free-bamboo-v1 | Yughues (Nobiax) | CC0 |
| `ginkgo_gold` (geometry and bark of `musdasch_tree`, foliage re-coloured) | "Tree" — https://opengameart.org/content/tree-24 | musdasch | CC0 |
| `pine_sapling_medium` (+ `_b`, `_c`), `searsia_burchellii` (+ `_b`, `_c`), `othonna_cerarioides` (+ `_b`), `pachira_aquatica_01` | Poly Haven — https://polyhaven.com/a/<name> | the Poly Haven authors credited on each asset's page | CC0 |
| `sakura_yoshino`, `sakura_tall`, `sakura_kawazu`, `sakura_young`, `maple_red`, `maple_orange` | our own derivations: 3TD tree geometry (generic tree, ciaba tree, acacia, umbrella acacia, Africa tree) with foliage pictures regenerated by `tools/sakuratex.mm` | Ron Kapaun (geometry); this project (blossom and autumn foliage) | CC0 |
| `sakura_grand`, `sakura_sapling` | our own derivations of Poly Haven `jacaranda_tree` and `tree_small_02`, foliage regenerated by `tools/sakuratex.mm` | Poly Haven (geometry); this project (blossom) | CC0 |

Also packed but not planted (kept in `assets/models/` for later use): `3td_africanboabab_01`, `3td_cecropiatree01`, `3td_copaltree01`,
`3td_umbrellaacaciaful_01`, `3td_umbreallacacia_02`, `3td_bamboo_02`, `sakura_old_wide`, `yughues_palm_straight`, `yughues_palm_dual_bend`,
`quiver_tree_02` (Poly Haven), and `quaternius_twisted_maple` / `quaternius_twisted_maple2` (TwistedTree_1 / _3 from "Stylized Nature
MegaKit" by Quaternius, CC0, https://opengameart.org/content/stylized-nature-megakit).



## Traffic: scooters and motorcycles

Converted by `tools/bike2nsv.py` (re-centred, scaled, re-coloured; lamps, number plate and rider added by the game) into
`assets/traffic/*.nsv`. All from Poly Pizza, Creative Commons Attribution 3.0 (https://creativecommons.org/licenses/by/3.0/):

- scooter_a: "low poly scooter" (https://poly.pizza/m/awXCP7LUcz6) by Thomas Saint Pierre (s1pierro), CC-BY 3.0
- scooter_c: "Vespa" (https://poly.pizza/m/blGLclvvdEM) by Jasmine Roberts, CC-BY 3.0
- scooter_d: "Scooter" (https://poly.pizza/m/eHdEFPwUfCt) by Poly by Google, CC-BY 3.0
- moto_a: "Motorcycle" (https://poly.pizza/m/cFvmALDjMKw) by Poly by Google, CC-BY 3.0
- moto_b: "Motorcycle" (https://poly.pizza/m/dse64pqMKAR) by Poly by Google, CC-BY 3.0

Every other traffic vehicle (kei car, kei truck, kei van, hatchback, saloon, estate, minivan, taxis, delivery vans, box truck,
city bus) is generated by `src/traffic.cpp`: no third-party model, no manufacturer's marks.

## Car sounds (assets/audio)

The car, tyre, impact and traffic sounds are recordings of real vehicles, cut into loops by `tools/soundbank.cpp` from the
files below (originals in `assets/audio_src`, full list with the unused and the rejected ones in `assets/audio_src/SOURCES.txt`).
CC BY 3.0 material is credited here as that licence requires; it was changed (trimmed, pitch-flattened, looped, equalised).
The Wikimedia Commons files are the sound tracks of YouTube videos their uploaders released under YouTube's Creative Commons
Attribution option; each YouTube page was checked on 2026-11-23 and still states it. Commons itself has not yet reviewed them.

| File | Title | Author | Licence | Source | Used for |
|---|---|---|---|---|---|
| `wikimedia/rx8_cz125.mp3` | MAZDA RX8 FULL GAS - PURE SOUND ON CARGUYS OFFICIAL BRNO MEETING HD | cz125cz125 | CC BY 3.0 | [Commons](https://commons.wikimedia.org/wiki/File:Mazda_RX-8_-_engine_and_exhaust_sound_%28YouTube_u-Lc2Nt3OR8%29.opus) / [YouTube](https://www.youtube.com/watch?v=u-Lc2Nt3OR8) | engine "rotary" |
| `wikimedia/gtr_hks_galaxygold.mp3` | E-BNR32 NISSAN SKYLINE GT-R V・SPEC HKS Super Drager MUFFLER Exhaust sound | GALAXY GOLD FILMS | CC BY 3.0 | [Commons](https://commons.wikimedia.org/wiki/File:Nissan_Skyline_GT-R_with_HKS_exhaust_-_engine_and_exhaust_sound_%28YouTube_3mz7fase9pk%29.opus) / [YouTube](https://www.youtube.com/watch?v=3mz7fase9pk) | engine "rb26" |
| `wikimedia/r34_apelsinka.mp3` | Nissan Skyline R34 GT R   Exhaust and engine sound | ApelSINKA | CC BY 3.0 | [Commons](https://commons.wikimedia.org/wiki/File:Nissan_Skyline_R34_-_engine_and_exhaust_sound_%28YouTube_2L4tuUZNQ_Q%29.opus) / [YouTube](https://www.youtube.com/watch?v=2L4tuUZNQ_Q) | engine "rb26" |
| `wikimedia/gtr_r34_torrisi.mp3` | Nissan Skyline GT-R R34 V-Spec - Raw Sound - 4K | Matteo Torrisi Officina Del Pilota | CC BY 3.0 | [Commons](https://commons.wikimedia.org/wiki/File:Nissan_Skyline_GT-R_R34_-_engine_and_exhaust_sound_%28YouTube_GWgYGT9IM4E%29.opus) / [YouTube](https://www.youtube.com/watch?v=GWgYGT9IM4E) | engine "rb26" |
| `wikimedia/sti_tomei.mp3` | THE BEST EXHAUST EVER! - SUBARU WRX/STi - TOMEI EXPREME Ti | Light Heart Media | CC BY 3.0 | [Commons](https://commons.wikimedia.org/wiki/File:Subaru_WRX_STI_with_Tomei_exhaust_-_engine_and_exhaust_sound_%28YouTube_t9X874j-g1E%29.opus) / [YouTube](https://www.youtube.com/watch?v=t9X874j-g1E) | engine "boxer" |
| `wikimedia/mx5_rideinjapan.mp3` | MAZDA MX5 Miata 1.6L exhaust sound sample | Ride in Japan | CC BY 3.0 | [Commons](https://commons.wikimedia.org/wiki/File:Mazda_MX-5_Miata_-_engine_and_exhaust_sound_%28YouTube_wKeTXxwpkS0%29.opus) / [YouTube](https://www.youtube.com/watch?v=wKeTXxwpkS0) | engine "na4" |
| `wikimedia/eclipse.mp3` | 1995 Mitsubishi Eclipse GSX Stock Acceleration DSM 4G63T | Max Cadenasso | CC BY 3.0 | [Commons](https://commons.wikimedia.org/wiki/File:Mitsubishi_Eclipse_-_engine_and_exhaust_sound_%28YouTube_fBWWURz6LdM%29.opus) / [YouTube](https://www.youtube.com/watch?v=fBWWURz6LdM) | engine "g63", engine "t_car" |
| `wikimedia/200sx_s13.mp3` | SR20DET 200SX S13 - Straight pipe sound | Adam Vrtílka | CC BY 3.0 | [Commons](https://commons.wikimedia.org/wiki/File:Nissan_200SX_%28S13%29_with_modified_exhaust_-_engine_and_exhaust_sound_%28YouTube_QF3N_McYdwk%29.opus) / [YouTube](https://www.youtube.com/watch?v=QF3N_McYdwk) | engine "g63" |
| `wikimedia/is300.mp3` | IS300 Exhaust Sound | Mathieu Bernier | CC BY 3.0 | [Commons](https://commons.wikimedia.org/wiki/File:Lexus_IS300_-_engine_and_exhaust_sound_%28YouTube_686ZpNvX1sY%29.opus) / [YouTube](https://www.youtube.com/watch?v=686ZpNvX1sY) | engine "jz" |
| `wikimedia/jimny.mp3` | Fi EXHAUST Suzuki Jimny Sierra 2019 Exhaust Sound | FiExhaust | CC BY 3.0 | [Commons](https://commons.wikimedia.org/wiki/File:Suzuki_Jimny_with_Fi_Exhaust_-_engine_and_exhaust_sound_%28YouTube_dA0e_tnl2M4%29.opus) / [YouTube](https://www.youtube.com/watch?v=dA0e_tnl2M4) | engine "t_kei" |
| `freesound/supra_dyno.mp3` | Import car revs on Chassis Dyno with Turbo.wav | editboy23 | CC0 1.0 | [Freesound](https://freesound.org/people/editboy23/sounds/496171/) | engine "jz" |
| `freesound/lancer_idle.mp3` | idle_mitsubishi_lancer_exhaust_rear_side.wav | gladkiy | CC0 1.0 | [Freesound](https://freesound.org/people/gladkiy/sounds/332387/) | engine "t_car" |
| `freesound/turbo_bov.mp3` | Turbo Spooling and Blow Off.WAV | EwanPenman11 | CC0 1.0 | [Freesound](https://freesound.org/people/EwanPenman11/sounds/659544/) | bov |
| `freesound/squeal3.mp3` | Chrysler LHS tire squeal 03 (04-25-2009).wav | audible-edge | CC0 1.0 | [Freesound](https://freesound.org/people/audible-edge/sounds/71738/) | squeal_b |
| `freesound/squeal4.mp3` | Chrysler LHS tire squeal 04 (04-25-2009).wav | audible-edge | CC0 1.0 | [Freesound](https://freesound.org/people/audible-edge/sounds/71739/) | squeal_a |
| `freesound/burnout.mp3` | Nissan Maxima burnout (04-25-2009).wav | audible-edge | CC0 1.0 | [Freesound](https://freesound.org/people/audible-edge/sounds/71740/) | spin |
| `freesound/wet_stop.mp3` | abrupt stopping car on wet ground.aif | Ermens | CC0 1.0 | [Freesound](https://freesound.org/people/Ermens/sounds/199525/) | skid_wet |
| `freesound/backfire_mono.mp3` | S012_Engine_Backfire_Mono.wav | Pól | CC0 1.0 | [Freesound](https://freesound.org/people/P%C3%B3l/sounds/385935/) | pop6 |
| `freesound/backfire_reverb.mp3` | S41-25 Car backfires; reverberant.wav | craigsmith | CC0 1.0 | [Freesound](https://freesound.org/people/craigsmith/sounds/675723/) | pop1, pop2, pop3, pop4, pop5 |
| `freesound/shift_elise_in1.mp3` | Shifting Lotus Elise 1-6 Interior | conicity | CC0 1.0 | [Freesound](https://freesound.org/people/conicity/sounds/697836/) | shift1, shift2, shift3 |
| `freesound/horn1.mp3` | car horn honking.wav | 99021905683 | CC0 1.0 | [Freesound](https://freesound.org/people/99021905683/sounds/571348/) | horn_a, horn_c |
| `freesound/horn3.mp3` | car horn 1.wav | 3863 | CC0 1.0 | [Freesound](https://freesound.org/people/3863/sounds/235363/) | horn_b |
| `freesound/crash1.mp3` | Car Crash | squareal | CC0 1.0 | [Freesound](https://freesound.org/people/squareal/sounds/237375/) | crash_a |
| `freesound/crash_glass.mp3` | Car Crash (with Glass) | magnuswaker | CC0 1.0 | [Freesound](https://freesound.org/people/magnuswaker/sounds/592388/) | crash_c |
| `freesound/clank.mp3` | Clank Car Crash Collision | qubodup | CC0 1.0 | [Freesound](https://freesound.org/people/qubodup/sounds/151624/) | clank |
| `freesound/glass.mp3` | Glass Smash.wav | chewiesmissus | CC0 1.0 | [Freesound](https://freesound.org/people/chewiesmissus/sounds/244238/) | glass |
| `freesound/crash2.mp3` | Crash.wav | CogFireStudios | CC0 1.0 | [Freesound](https://freesound.org/people/CogFireStudios/sounds/420356/) | crash_b |
| `freesound/vespa1.mp3` | Vespa | derjuli | CC0 1.0 | [Freesound](https://freesound.org/people/derjuli/sounds/448129/) | engine "t_scooter" |
| `freesound/motorbike_by.mp3` | Motorbike Passing By | JPBILLINGSLEYJR | CC0 1.0 | [Freesound](https://freesound.org/people/JPBILLINGSLEYJR/sounds/484486/) | engine "t_moto" |
| `freesound/bus_idle.mp3` | Bus Engine Idling | bikesnbassboi | CC0 1.0 | [Freesound](https://freesound.org/people/bikesnbassboi/sounds/540398/) | engine "t_bus" |
| `freesound/interior_drive.mp3` | Car Driving Interior | squareal | CC0 1.0 | [Freesound](https://freesound.org/people/squareal/sounds/237374/) | road |
| `freesound/wind.mp3` | Wind Whipping By.wav | FunWithSound | CC0 1.0 | [Freesound](https://freesound.org/people/FunWithSound/sounds/361487/) | wind |
| `freesound/gravel2.mp3` | Tires on Gravel Road 2 | OBXJohn | CC0 1.0 | [Freesound](https://freesound.org/people/OBXJohn/sounds/251662/) | gravel |
