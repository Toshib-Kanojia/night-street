# Fetches the CC0 material library from Poly Haven (1k JPG: colour, normal (GL), AO/roughness/metal).
# usage: python3 -I tools/fetch_materials.py assets/materials
import json, os, sys, urllib.request
from concurrent.futures import ThreadPoolExecutor
NAMES = """concrete_wall_001 concrete_wall_004 concrete_wall_006 concrete_wall_008 preconcrete_wall_001 concrete_slab_wall ribbed_concrete_wall
concrete_tile_facade plastered_wall_02 white_stucco_02 worn_plaster_wall yellow_plaster_02 patterned_concrete_wall wood_textured_concrete
rectangular_facade_tiles rectangular_facade_tiles_02 granite_tile_03 exterior_wall_cladding exterior_wall_cladding_02 concrete_block_wall
red_brick_03 dark_brick_wall white_bricks brick_wall_006 yellow_bricks
corrugated_iron corrugated_iron_02 box_profile_metal_sheet factory_wall painted_metal_shutter rusty_metal_shutter worn_shutter container_side metal_plate_02 rusty_metal_04 blue_metal_plate
japanese_cedar_planks hinoki_planks dark_planks weathered_plank_siding black_painted_planks bamboo_wall
grey_roof_tiles_02 ceramic_roof_01 roof_slates_03 bitumen clay_roof_tiles_02
asphalt_02 asphalt_04 asphalt_pit_lane worn_asphalt concrete_pavers_02 square_concrete_pavers interlocking_concrete_pavers hexagonal_concrete_paving
herringbone_pavement_03 brushed_concrete_03 cracked_concrete concrete_floor_worn_02 gravel_floor_02 anti_slip_concrete grooved_concrete_driveway checkered_pavement_tiles concrete_moss
japanese_cedar_bark pine_bark sakura_bark japanese_zelkova_bark japanese_stone_wall stone_wall_03 rock_embedded_concrete_wall""".split()
out = sys.argv[1]
def get(url, path):
    if os.path.exists(path) and os.path.getsize(path) > 1000: return
    req = urllib.request.Request(url, headers={"User-Agent": "asset-fetch"})
    with urllib.request.urlopen(req, timeout=120) as r, open(path + ".part", "wb") as f: f.write(r.read())
    os.replace(path + ".part", path)
def one(n):
    try:
        req = urllib.request.Request("https://api.polyhaven.com/files/" + n, headers={"User-Agent": "asset-fetch"})
        j = json.load(urllib.request.urlopen(req, timeout=60))
        got = []
        for key, suf in (("Diffuse", "a"), ("nor_gl", "n"), ("arm", "arm")):
            if key not in j: continue
            get(j[key]["1k"]["jpg"]["url"], os.path.join(out, n + "_" + suf + ".jpg")); got.append(suf)
        return n + " " + ",".join(got)
    except Exception as e: return n + " FAILED " + str(e)
with ThreadPoolExecutor(8) as ex:
    for r in ex.map(one, NAMES): print(r)
