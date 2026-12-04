// Building types of a Japanese city, each dressed from the material library. Included inside scene.cpp's private namespace.
// Every wall is mapped by where it stands in the world (see pbr() in the shaders), so the types here only choose a material,
// a window layout and a tint, and then add the things that make the type what it is: balconies, shutters, canopies, pumps.

inline Surf lib(int layer, Col tint = {0.96f, 0.96f, 0.96f}, float scale = 1) { Surf s{tint, 0.8f, MAT_PBR}; s.su = float(layer); s.sv = MATLIB[layer].tpm * scale; return s; }
// window layouts: 0 punched, 1 office ribbon, 2 curtain wall, 3 flats (door + window), 4 sparse small, 5 blank, 6 hotel
inline Surf wallLib(int layer, int style, Col tint = {0.96f, 0.96f, 0.96f}) { Surf s{tint, 0.8f, MAT_FACADE}; s.su = float(layer + 1); s.sv = float(style) + std::min(0.99f, MATLIB[layer].tpm / 4); return s; }

const int TILES[] = {M_RECTANGULAR_FACADE_TILES, M_RECTANGULAR_FACADE_TILES_02, M_GRANITE_TILE_03, M_EXTERIOR_WALL_CLADDING, M_EXTERIOR_WALL_CLADDING_02, M_CONCRETE_TILE_FACADE,
                     M_WHITE_BRICKS, M_RED_BRICK_03, M_DARK_BRICK_WALL, M_YELLOW_BRICKS, M_BRICK_WALL_006};
const int CONCS[] = {M_CONCRETE_WALL_001, M_CONCRETE_WALL_004, M_CONCRETE_WALL_006, M_CONCRETE_WALL_008, M_PRECONCRETE_WALL_001, M_CONCRETE_SLAB_WALL, M_RIBBED_CONCRETE_WALL,
                     M_PATTERNED_CONCRETE_WALL, M_WOOD_TEXTURED_CONCRETE};
const int PLASTERS[] = {M_PLASTERED_WALL_02, M_WHITE_STUCCO_02, M_WORN_PLASTER_WALL, M_YELLOW_PLASTER_02};
const int SIDINGS[] = {M_WEATHERED_PLANK_SIDING, M_WHITE_STUCCO_02, M_PLASTERED_WALL_02, M_YELLOW_PLASTER_02, M_WOOD_TEXTURED_CONCRETE, M_EXTERIOR_WALL_CLADDING};
const int SHEETS[] = {M_CORRUGATED_IRON, M_CORRUGATED_IRON_02, M_BOX_PROFILE_METAL_SHEET, M_FACTORY_WALL, M_CONTAINER_SIDE};
const int SHUTTERS[] = {M_PAINTED_METAL_SHUTTER, M_RUSTY_METAL_SHUTTER, M_WORN_SHUTTER};
const int FLATROOFS[] = {M_BITUMEN, M_BRUSHED_CONCRETE_03, M_ANTI_SLIP_CONCRETE, M_CONCRETE_FLOOR_WORN_02};
const int TIMBERS[] = {M_JAPANESE_CEDAR_PLANKS, M_DARK_PLANKS, M_BLACK_PAINTED_PLANKS, M_HINOKI_PLANKS};

// a wall colour: mostly the material's own, shaded lighter or darker and leaning slightly warm or cool
inline Col tintOf(RNG &R, float lo = 0.62f, float hi = 0.96f) { float g = R.range(lo, hi), a = R.range(-0.07f, 0.07f); return {std::min(0.97f, g * (1 + a)), g, std::min(0.97f, g * (1 - a))}; }

// four walls and a roof, the street and back walls in one finish and the party walls in another
void shell(Scene &S, const Local &W, float w, float d, float y0, float y1, const Surf &front, const Surf &side, const Surf &roof, float xc = 0, float zc = 0) {
  float hw = w / 2, hd = d / 2;
  quad(S, W(xc - hw, y0, zc + hd), W(xc + hw, y0, zc + hd), W(xc + hw, y1, zc + hd), W(xc - hw, y1, zc + hd), W.dir(0, 0, 1), front);
  quad(S, W(xc + hw, y0, zc - hd), W(xc - hw, y0, zc - hd), W(xc - hw, y1, zc - hd), W(xc + hw, y1, zc - hd), W.dir(0, 0, -1), front);
  quad(S, W(xc + hw, y0, zc + hd), W(xc + hw, y0, zc - hd), W(xc + hw, y1, zc - hd), W(xc + hw, y1, zc + hd), W.dir(1, 0, 0), side);
  quad(S, W(xc - hw, y0, zc - hd), W(xc - hw, y0, zc + hd), W(xc - hw, y1, zc + hd), W(xc - hw, y1, zc - hd), W.dir(-1, 0, 0), side);
  quad(S, W(xc - hw, y1, zc + hd), W(xc + hw, y1, zc + hd), W(xc + hw, y1, zc - hd), W(xc - hw, y1, zc - hd), v3(0, 1, 0), roof);
}
// parapet round a flat roof, and the plant every roof carries: tanks, air handling, a stair head
void roofPlant(Scene &S, RNG &R, const Local &W, float w, float d, float h, bool big) {
  const Surf cap{hex(0x6a6862), 0.85f}, metal{hex(0x8a8d90), 0.5f, MAT_METAL}, tank{hex(0xb8b4a8), 0.55f}, louvre = lib(M_BOX_PROFILE_METAL_SHEET, {0.5f, 0.5f, 0.52f});
  for (float sz : {-1.f, 1.f}) box(S, W(0, h + 0.3f, sz * (d / 2 - 0.1f)), w, 0.6f, 0.2f, W.rot, cap);
  for (float sx : {-1.f, 1.f}) box(S, W(sx * (w / 2 - 0.1f), h + 0.3f, 0), 0.2f, 0.6f, d, W.rot, cap);
  if (R.chance(0.7f)) box(S, W(R.range(-w / 4, w / 4), h + 1.3f, -d / 2 + 2.0f), 2.6f, 2.6f, 2.6f, W.rot, lib(M_CONCRETE_WALL_006, {0.7f, 0.7f, 0.7f}));   // stair head
  if (R.chance(0.6f)) {   // water tank on a steel frame
    float x = R.range(-w / 4, w / 4), z = R.range(-d / 6, d / 4);
    box(S, W(x, h + 2.0f, z), 1.7f, 1.5f, 1.7f, W.rot, tank);
    for (float ax : {-0.7f, 0.7f}) for (float az : {-0.7f, 0.7f}) box(S, W(x + ax, h + 0.65f, z + az), 0.1f, 1.3f, 0.1f, W.rot, metal);
  }
  int n = big ? R.irange(2, 5) : R.irange(0, 2);   // air handling units in a row
  for (int k = 0; k < n; k++) { float x = -w / 2 + 1.6f + k * 2.3f; if (x > w / 2 - 1.4f) break; box(S, W(x, h + 0.75f, d / 2 - 1.6f), 1.9f, 1.5f, 1.3f, W.rot, louvre); }
}

// ---------- office block: tile or stone with ribbon windows, or a glass curtain wall; a lit lobby under a canopy ----------
void office(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float fh = 3.1f, h = L.floors * fh, fz = L.d / 2;
  bool glass = R.chance(0.42f);
  int mat = glass ? M_METAL_PLATE_02 : (R.chance(0.5f) ? R.pick(TILES) : R.pick(CONCS));
  Col tint = glass ? Col{0.16f, 0.2f, 0.25f} : tintOf(R, 0.6f);
  Surf front = wallLib(mat, glass ? 2 : 1, tint), side = L.w > 15 || L.corner ? front : wallLib(mat, 4, tint);
  shell(S, W, L.w, L.d, 0, h, front, side, lib(R.pick(FLATROOFS)));
  roofPlant(S, R, W, L.w, L.d, h, true);
  // the ground floor: stone piers, a glazed lobby lit from inside, the firm's name over the door
  const Surf pier = lib(M_GRANITE_TILE_03, {0.55f, 0.55f, 0.57f}), lobby{hex(0x14161a), 0.08f, MAT_PLAIN, hex(R.chance(0.6f) ? 0xfff0d8 : 0xe6f0ff), 0.75f}, steel{hex(0x8f9296), 0.35f, MAT_METAL};
  box(S, W(0, 1.55f, fz + 0.03f), L.w - 0.6f, 3.0f, 0.05f, L.rot, lobby);
  int np = std::max(2, int(L.w / 4.6f));
  for (int k = 0; k <= np; k++) box(S, W(-L.w / 2 + 0.3f + k * (L.w - 0.6f) / np, 1.55f, fz + 0.1f), 0.55f, 3.1f, 0.3f, L.rot, pier);
  box(S, W(0, 3.2f, fz + 0.12f), L.w, 0.28f, 0.34f, L.rot, pier);
  float dx = R.range(-L.w / 5, L.w / 5);
  box(S, W(dx, 3.0f, fz + 1.1f), 4.2f, 0.14f, 2.2f, L.rot, steel);                       // entrance canopy
  for (float sx : {-1.9f, 1.9f}) box(S, W(dx + sx, 1.5f, fz + 2.1f), 0.1f, 3.0f, 0.1f, L.rot, steel);
  addLight(S, W(dx, 2.6f, fz + 1.4f), 9.f, hex(0xfff0d8), 55.f);
  signBoard(S, R, W, 3.75f, fz + 0.1f, std::min(L.w * 0.5f, 6.f), 0.55f, 34 + R.irange(0, 7));
  if (!glass && L.floors >= 7 && R.chance(0.5f)) for (int k = 1; k < np; k++) box(S, W(-L.w / 2 + k * L.w / np, h / 2 + 1.7f, fz + 0.14f), 0.3f, h - 3.4f, 0.28f, L.rot, lib(mat, {tint.r * 0.8f, tint.g * 0.8f, tint.b * 0.8f}));   // full-height piers
  if (L.floors >= 9 && R.chance(0.45f)) {   // the firm's sign on the roof, lit
    Col c = hex(R.pick(NEON));
    box(S, W(0, h + 2.2f, fz - 0.6f), std::min(L.w * 0.6f, 9.f), 1.5f, 0.2f, L.rot, {hex(0x101010), 0.5f, MAT_PLAIN, c, 1.6f});
    for (float sx : {-1.f, 1.f}) box(S, W(sx * std::min(L.w * 0.25f, 3.6f), h + 1.0f, fz - 0.7f), 0.1f, 1.6f, 0.1f, L.rot, steel);
  }
}

// ---------- business hotel: a regular grid of narrow rooms, a lit crown, the name down one corner ----------
void hotel(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float fh = 3.1f, h = L.floors * fh, fz = L.d / 2;
  int mat = R.pick(TILES); Col tint = tintOf(R, 0.66f);
  shell(S, W, L.w, L.d, 0, h, wallLib(mat, 6, tint), wallLib(mat, L.corner ? 6 : 4, tint), lib(R.pick(FLATROOFS)));
  roofPlant(S, R, W, L.w, L.d, h, false);
  Col c = hex(R.pick(NEON));
  box(S, W(0, h - 0.25f, fz + 0.06f), L.w, 0.22f, 0.1f, L.rot, {hex(0x101010), 0.5f, MAT_PLAIN, c, 2.0f});                              // crown line
  box(S, W(0, 1.5f, fz + 0.03f), L.w * 0.6f, 2.8f, 0.05f, L.rot, {hex(0x14161a), 0.08f, MAT_PLAIN, hex(0xffe2b0), 1.0f});               // lobby
  box(S, W(0, 3.1f, fz + 1.2f), L.w * 0.7f, 0.2f, 2.4f, L.rot, lib(M_GRANITE_TILE_03, {0.5f, 0.5f, 0.5f}));                             // porte-cochère
  box(S, W(0, 2.98f, fz + 1.2f), L.w * 0.6f, 0.04f, 2.0f, L.rot, {hex(0x202020), 0.4f, MAT_PLAIN, hex(0xffe2b0), 1.6f});
  addLight(S, W(0, 2.6f, fz + 1.6f), 10.f, hex(0xffe2b0), 70.f);
  signBoard(S, R, W, h - 1.1f, fz + 0.1f, L.w * 0.7f, 1.0f, R.chance(0.3f) ? 11 : 30 + R.irange(0, 3));
  if (R.chance(0.6f)) vending(S, R, W, -L.w / 2 + 0.9f, fz + 0.45f);
}

// ---------- pachinko hall: a blank box that is all sign ----------
void pachinko(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float h = L.floors * 4.2f, fz = L.d / 2;
  Col body = R.chance(0.5f) ? Col{0.12f, 0.13f, 0.2f} : Col{0.75f, 0.74f, 0.72f};
  Surf wall = wallLib(R.chance(0.5f) ? M_BLUE_METAL_PLATE : M_METAL_PLATE_02, 5, body);
  shell(S, W, L.w, L.d, 0, h, wall, wall, lib(M_BITUMEN));
  roofPlant(S, R, W, L.w, L.d, h, true);
  Col c1 = hex(R.pick(NEON)), c2 = hex(R.pick(NEON));
  // a screen the width of the hall, and running bands of colour above and below it
  float sw = L.w * 0.82f, sh = std::min(h * 0.38f, sw * 0.42f), y = h * 0.62f;
  box(S, W(0, y, fz + 0.06f), sw + 0.4f, sh + 0.4f, 0.2f, L.rot, {hex(0x101010), 0.6f});
  Surf scr{{R.f(), R.f(), R.f()}, 0.3f, MAT_SCREEN, {1, 1, 1}, 2.2f};
  quadUV(S, W(-sw / 2, y - sh / 2, fz + 0.17f), W(sw / 2, y - sh / 2, fz + 0.17f), W(sw / 2, y + sh / 2, fz + 0.17f), W(-sw / 2, y + sh / 2, fz + 0.17f), W.dir(0, 0, 1), scr, {0, 0, 1, 1, sw / sh});
  for (int k = 0; k < 4; k++) box(S, W(0, y + (k < 2 ? 1 : -1) * (sh / 2 + 0.5f + (k % 2) * 0.35f), fz + 0.08f), L.w - 0.3f, 0.14f, 0.1f, L.rot, {hex(0x101010), 0.5f, MAT_PLAIN, k % 2 ? c1 : c2, 2.4f});
  for (float sx : {-1.f, 1.f}) box(S, W(sx * (L.w / 2 - 0.12f), h / 2, fz + 0.08f), 0.16f, h - 0.4f, 0.1f, L.rot, {hex(0x101010), 0.5f, MAT_PLAIN, c1, 2.2f});
  // the doors: glass and a wash of white light, flower stands outside for the reopening
  box(S, W(0, 1.5f, fz + 0.03f), L.w * 0.55f, 2.8f, 0.05f, L.rot, {hex(0x202024), 0.06f, MAT_PLAIN, hex(0xf4f8ff), 2.2f});
  box(S, W(0, 3.15f, fz + 0.9f), L.w * 0.62f, 0.2f, 1.8f, L.rot, {hex(0xd0d0d0), 0.4f, MAT_METAL});
  for (int k = 0; k < 4; k++) { float x = (k < 2 ? -1 : 1) * (L.w * 0.3f + 0.6f + (k % 2) * 0.9f); box(S, W(x, 0.75f, fz + 0.5f), 0.1f, 1.5f, 0.1f, L.rot, {hex(0xe8e8e8), 0.5f}); box(S, W(x, 1.55f, fz + 0.5f), 0.7f, 0.6f, 0.3f, L.rot, {hex(k % 2 ? 0xe84a7a : 0xf2d24a), 0.9f}); }
  addLight(S, W(0, 2.6f, fz + 2.4f), 16.f, hex(0xf4f8ff), 170.f);
  addLight(S, W(0, y, fz + 5), 20.f, c1, 130.f);
  signBoard(S, R, W, h - 0.9f, fz + 0.1f, L.w * 0.5f, 1.2f, 26 + R.irange(0, 3));
}

// ---------- mechanical parking tower: a windowless shaft with a lit P ----------
void parkTower(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float h = L.floors * 3.1f, fz = L.d / 2;
  Surf wall = wallLib(R.chance(0.5f) ? M_RIBBED_CONCRETE_WALL : M_BOX_PROFILE_METAL_SHEET, 5, tintOf(R, 0.55f, 0.85f));
  shell(S, W, L.w, L.d, 0, h, wall, wall, lib(M_BITUMEN));
  Col g = hex(R.chance(0.5f) ? 0x19c37d : 0x2a7cff);
  box(S, W(0, h - 2.2f, fz + 0.08f), 2.6f, 2.6f, 0.14f, L.rot, {hex(0x101010), 0.5f, MAT_PLAIN, g, 2.4f});
  box(S, W(0, h - 2.2f, fz + 0.16f), 0.5f, 1.7f, 0.04f, L.rot, {hex(0xffffff), 0.5f, MAT_PLAIN, hex(0xffffff), 2.6f});               // the letter's stem and bowl
  box(S, W(0.35f, h - 1.75f, fz + 0.16f), 0.9f, 0.8f, 0.04f, L.rot, {hex(0xffffff), 0.5f, MAT_PLAIN, hex(0xffffff), 2.6f});
  box(S, W(0, 1.4f, fz + 0.03f), L.w * 0.55f, 2.6f, 0.05f, L.rot, lib(M_PAINTED_METAL_SHUTTER, {0.7f, 0.7f, 0.72f}));                  // the car door
  box(S, W(L.w * 0.36f, 1.2f, fz + 0.12f), 0.5f, 0.8f, 0.2f, L.rot, {hex(0x202020), 0.4f, MAT_PLAIN, hex(0x30ff70), 1.2f});           // call panel
  addLight(S, W(0, 2.8f, fz + 1.6f), 9.f, hex(0xe6f0ff), 45.f);
  for (float sx : {-1.f, 1.f}) box(S, W(sx * (L.w / 2 - 0.3f), h + 0.5f, 0), 0.3f, 0.3f, 0.3f, L.rot, {hex(0x401010), 0.4f, MAT_PLAIN, hex(0xff2a1a), 5.f});
}

// ---------- warehouse: sheet metal, roller doors, a shallow pitched roof ----------
void warehouse(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float h = R.range(7.5f, 10.5f), fz = L.d / 2;
  int sheet = R.pick(SHEETS);
  const uint32_t PAINT[] = {0xc8c6be, 0x8fa3b5, 0x9aa890, 0xb5a48f, 0x6f7f96, 0xd2d0c8};
  Col tint = hex(R.pick(PAINT));
  Surf wall = wallLib(sheet, 5, tint), roof = lib(M_BOX_PROFILE_METAL_SHEET, {tint.r * 0.7f, tint.g * 0.7f, tint.b * 0.72f});
  shell(S, W, L.w, L.d, 0, h, wall, wall, roof);
  gableRoof(S, W, h, L.w, L.d, 1.3f, 0.25f, roof, wall);
  box(S, W(0, 0.5f, fz + 0.02f), L.w, 1.0f, 0.1f, L.rot, lib(M_CONCRETE_WALL_006, {0.75f, 0.75f, 0.75f}));                             // concrete plinth
  int nd = std::max(1, int(L.w / 8.5f));
  const Surf frame{hex(0xd8b020), 0.6f}, steel{hex(0x8a8d90), 0.5f, MAT_METAL};
  for (int k = 0; k < nd; k++) {
    float x = -L.w / 2 + (k + 0.5f) * L.w / nd;
    bool openD = R.chance(0.18f);
    if (openD) box(S, W(x, 2.3f, fz + 0.03f), 4.4f, 4.6f, 0.05f, L.rot, {Col{0.875f, R.f(), 0}, 0.3f, MAT_SHOP, hex(0xe6eeff), 0.9f});
    else box(S, W(x, 2.3f, fz + 0.05f), 4.4f, 4.6f, 0.08f, L.rot, lib(R.pick(SHUTTERS), tintOf(R, 0.6f, 0.9f)));
    for (float sx : {-1.f, 1.f}) box(S, W(x + sx * 2.3f, 2.3f, fz + 0.08f), 0.16f, 4.7f, 0.14f, L.rot, frame);
    box(S, W(x, 4.7f, fz + 0.08f), 4.8f, 0.16f, 0.14f, L.rot, frame);
    box(S, W(x, 5.6f, fz + 0.3f), 0.5f, 0.16f, 0.5f, L.rot, {hex(0x303030), 0.4f, MAT_PLAIN, hex(0xe6f0ff), 2.4f});                   // bulkhead lamp over the door
    addLight(S, W(x, 5.2f, fz + 1.4f), 12.f, hex(0xe0f0ee), 60.f);
    for (float sx : {-2.7f, 2.7f}) { BrkScope bk(S, BK_BOLLARD, L.rot); box(S, W(x + sx, 0.5f, fz + 0.45f), 0.16f, 1.0f, 0.16f, L.rot, frame); }                              // bollards guarding the door posts
  }
  // pallets, drums and a skip along the front
  for (int k = R.irange(1, 3); k > 0; k--) { float x = R.range(-L.w / 2 + 1, L.w / 2 - 1); for (int j = R.irange(1, 4), i = 0; i < j; i++) box(S, W(x, 0.08f + i * 0.16f, fz + 1.0f), 1.2f, 0.14f, 1.0f, L.rot + i * 0.05f, lib(M_HINOKI_PLANKS, {0.6f, 0.55f, 0.45f})); }
  box(S, W(L.w / 2 - 0.2f, h / 2, fz + 0.1f), 0.12f, h, 0.12f, L.rot, steel);
  if (R.chance(0.5f)) prop(S, Scene::P_HANDTRUCK, W(R.range(-L.w / 3, L.w / 3), 0.16f, fz + 0.5f), L.rot + 3.14f);
  for (int k = R.irange(0, 3); k > 0; k--) { V3 bp = W(-L.w / 2 + 1.2f + k * 2.1f, 0.16f, fz + 1.15f); prop(S, Scene::P_BARRIER, bp, L.rot + 1.5708f); }
  prop(S, Scene::P_AIRCON, W(-L.w / 2 - 0.45f, 0.1f, 1.0f), L.rot - 1.5708f);
  signBoard(S, R, W, h - 1.4f, fz + 0.1f, L.w * 0.5f, 1.0f);
}

// ---------- detached house: two floors under a tiled roof, behind a block wall, with a carport and a garden tree ----------
void house(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float fz = L.d / 2, bw = L.w - 2.0f, bd = L.d - 4.0f, zc = -1.4f, h = 5.6f, bx = R.chance(0.5f) ? 0.6f : -0.6f;
  int mat = R.pick(SIDINGS); Col tint = tintOf(R, 0.62f, 0.96f);
  const uint32_t ROOFC[] = {0x3a3d44, 0x4a3530, 0x2f3a48, 0x33312e, 0x5a4034};
  const Surf tile{hex(R.pick(ROOFC)), 0.6f, MAT_ROOF}, wall = wallLib(mat, 0, tint), plain = lib(mat, tint), blockW = lib(M_CONCRETE_BLOCK_WALL, {0.8f, 0.8f, 0.78f}), steel{hex(0x8f9296), 0.4f, MAT_METAL};
  shell(S, W, bw, bd, 0, h, wall, wallLib(mat, 4, tint), plain, bx, zc);
  gableRoof(S, W, h, bw, bd, R.range(1.3f, 1.9f), 0.5f, tile, plain, zc);
  if (R.chance(0.6f)) {   // a lean-to roof over the front door and ground-floor windows
    float l = hypotf(1.0f, 0.4f);
    quad(S, W(bx - bw / 2 - 0.2f, 2.75f, zc + bd / 2 + 1.0f), W(bx + bw / 2 + 0.2f, 2.75f, zc + bd / 2 + 1.0f), W(bx + bw / 2 + 0.2f, 3.15f, zc + bd / 2), W(bx - bw / 2 - 0.2f, 3.15f, zc + bd / 2), W.dir(0, 1.0f / l, 0.4f / l), tile);
  }
  // front door with its lamp, a balcony above it with the washing pole
  float dx = bx + R.range(-bw / 4, bw / 4), yz = zc + bd / 2;
  box(S, W(dx, 1.05f, yz + 0.04f), 0.95f, 2.1f, 0.06f, L.rot, lib(R.pick(TIMBERS), {0.5f, 0.42f, 0.36f}));
  box(S, W(dx + 0.75f, 2.0f, yz + 0.12f), 0.14f, 0.2f, 0.14f, L.rot, {hex(0x302010), 0.4f, MAT_PLAIN, hex(0xffd9a0), 3.f});
  addLight(S, W(dx + 0.75f, 1.9f, yz + 0.7f), 6.f, hex(0xffd9a0), 16.f);
  if (R.chance(0.7f)) {
    float bxx = bx - R.range(-0.5f, 0.5f), bl = std::min(bw * 0.6f, 4.2f);
    box(S, W(bxx, 3.12f, yz + 0.55f), bl, 0.1f, 1.1f, L.rot, lib(M_CONCRETE_WALL_004));
    box(S, W(bxx, 3.65f, yz + 1.08f), bl, 0.95f, 0.05f, L.rot, lib(mat, {tint.r * 0.9f, tint.g * 0.9f, tint.b * 0.9f}));
    for (float sx : {-1.f, 1.f}) box(S, W(bxx + sx * bl / 2, 3.65f, yz + 0.55f), 0.05f, 0.95f, 1.1f, L.rot, lib(mat, {tint.r * 0.9f, tint.g * 0.9f, tint.b * 0.9f}));
    box(S, W(bxx, 4.75f, yz + 0.8f), bl - 0.4f, 0.03f, 0.03f, L.rot, steel);
    if (R.chance(0.5f)) for (int k = 0; k < 3; k++) box(S, W(bxx - 0.8f + k * 0.7f, 4.35f, yz + 0.8f), 0.5f, 0.75f, 0.02f, L.rot, {hex(k == 1 ? 0xe8e4dc : 0x8aa0c0), 0.9f});   // washing left out overnight
  }
  prop(S, Scene::P_AIRCON, W(bx + bw / 2 - 0.7f, 0.1f, zc - bd / 2 - 0.4f), L.rot + 3.1416f);                                              // heat pump round the back
  if (R.chance(0.6f)) for (int k = 0; k < 2; k++) prop(S, Scene::P_LPG, W(bx - bw / 2 - 0.3f, 0.1f, zc + 1.0f + k * 0.45f), L.rot + R.range(0, 6.28f), 1.9f);   // gas cylinders at the kitchen wall
  // the plot's front edge: a block wall with a gap for the gate, and a carport on the side the house leaves free
  float gap0 = dx - 0.9f, gap1 = dx + 0.9f, side = bx > 0 ? -1.f : 1.f, cp0 = side > 0 ? L.w / 2 - 3.2f : -L.w / 2, cp1 = cp0 + 3.2f;
  bool carport = R.chance(0.6f);
  auto wallRun = [&](float a, float b) { if (b - a > 0.3f) { box(S, W((a + b) / 2, 0.6f, fz - 0.15f), b - a, 1.2f, 0.16f, L.rot, blockW); box(S, W((a + b) / 2, 1.23f, fz - 0.15f), b - a + 0.04f, 0.06f, 0.2f, L.rot, {hex(0x6a6862), 0.9f}); } };
  std::vector<std::pair<float, float>> gaps = {{gap0, gap1}};
  if (carport) gaps.push_back({cp0, cp1});
  std::sort(gaps.begin(), gaps.end());
  float cur = -L.w / 2;
  for (auto &g : gaps) { wallRun(cur, g.first); cur = std::max(cur, g.second); }
  wallRun(cur, L.w / 2);
  for (float gx : {gap0, gap1}) box(S, W(gx, 0.75f, fz - 0.15f), 0.3f, 1.5f, 0.3f, L.rot, lib(M_CONCRETE_WALL_004));                    // gate posts, the name plate lit on one
  box(S, W(gap1, 1.2f, fz + 0.01f), 0.2f, 0.12f, 0.02f, L.rot, {hex(0x202020), 0.4f, MAT_PLAIN, hex(0xfff0d0), 1.4f});
  if (carport) {
    float cx = (cp0 + cp1) / 2;
    box(S, W(cx, 2.35f, fz - 2.6f), 3.0f, 0.06f, 5.0f, L.rot, {hex(0x9aa0a8), 0.3f, MAT_METAL});
    for (float sz : {-0.4f, -4.8f}) box(S, W(cx + side * 1.4f, 1.17f, fz + sz), 0.08f, 2.35f, 0.08f, L.rot, steel);
    quad(S, W(cp0, 0.165f, fz - 5.2f), W(cp1, 0.165f, fz - 5.2f), W(cp1, 0.165f, fz), W(cp0, 0.165f, fz), v3(0, 1, 0), lib(M_BRUSHED_CONCRETE_03));
    if (R.chance(0.45f)) S.parking.push_back(simd_make_float4(W(cx, 0, fz - 2.7f).x, W(cx, 0, fz - 2.7f).z, L.rot + (R.chance(0.5f) ? 0.f : float(M_PI)), float(R.irange(0, 2))));
  }
  // a tree or a clipped shrub in the strip of garden, pots by the door
  if (R.chance(0.7f)) { V3 g = W(-side * (L.w / 2 - 1.3f), 0, fz - 1.3f); S.plantSpots.push_back(simd_make_float4(g.x, g.z, R.chance(0.55f) ? 2.f : 3.f, R.range(2.2f, 4.6f))); }
  for (int k = 0; k < 3; k++) if (R.chance(0.5f)) { box(S, W(dx - 0.9f - k * 0.4f, 0.14f, yz + 0.3f), 0.26f, 0.28f, 0.26f, L.rot, {hex(0x7a4a34), 0.9f}); box(S, W(dx - 0.9f - k * 0.4f, 0.45f, yz + 0.3f), 0.34f, 0.4f, 0.34f, L.rot, {hex(0x2c4a22), 0.95f}); }
}

// ---------- apāto: a two-storey walk-up, every flat's door on an open gallery reached by an outside stair ----------
void apato(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float fz = L.d / 2, h = 5.6f, bd = L.d - 2.2f, zc = -1.1f, yz = zc + bd / 2;
  int mat = R.pick(SIDINGS); Col tint = tintOf(R, 0.66f, 0.95f);
  const Surf steel{hex(R.chance(0.5f) ? 0x6a4a3a : 0x55606a), 0.55f, MAT_METAL}, slab = lib(M_CONCRETE_FLOOR_WORN_02);
  shell(S, W, L.w, bd, 0, h, wallLib(mat, 5, tint), wallLib(mat, 4, tint), lib(M_BOX_PROFILE_METAL_SHEET, {0.4f, 0.42f, 0.46f}), 0, zc);
  box(S, W(0, h + 0.1f, zc), L.w + 0.5f, 0.2f, bd + 0.7f, L.rot, lib(M_BOX_PROFILE_METAL_SHEET, {0.4f, 0.42f, 0.46f}));
  box(S, W(-0.6f, 2.78f, yz + 0.6f), L.w - 1.2f, 0.12f, 1.2f, L.rot, slab);                                                               // the gallery
  box(S, W(-0.6f, 3.75f, yz + 1.17f), L.w - 1.2f, 0.05f, 0.05f, L.rot, steel);
  for (float x = -L.w / 2 + 0.1f; x < L.w / 2 - 1.2f; x += 0.16f) box(S, W(x, 3.3f, yz + 1.17f), 0.03f, 0.9f, 0.03f, L.rot, steel);
  for (float x = -L.w / 2 + 0.2f; x < L.w / 2 - 1; x += 3.3f) box(S, W(x, 1.4f, yz + 1.15f), 0.1f, 2.8f, 0.1f, L.rot, steel);
  int units = std::max(2, int((L.w - 1.4f) / 3.3f));
  const uint32_t DOOR[] = {0x6a7a8a, 0x8a5a3a, 0x3f5a4a, 0x7a2a2a, 0x4a4a4e};
  Col dc = hex(R.pick(DOOR));
  for (int f = 0; f < 2; f++) for (int u = 0; u < units; u++) {
    float x = -L.w / 2 + 1.0f + u * (L.w - 1.6f) / units, y = f * 2.84f;
    box(S, W(x, y + 1.02f, yz + 0.03f), 0.85f, 2.0f, 0.05f, L.rot, {dc, 0.5f});
    bool lit = R.chance(0.45f);
    box(S, W(x + 1.25f, y + 1.45f, yz + 0.03f), 1.1f, 0.9f, 0.05f, L.rot, {hex(0x18191c), 0.1f, MAT_PLAIN, hex(0xffcf90), lit ? 1.1f : 0.02f});   // kitchen window beside the door
    box(S, W(x - 0.62f, y + 1.5f, yz + 0.06f), 0.22f, 0.3f, 0.1f, L.rot, {hex(0xd0cec6), 0.6f});                                           // meter box
    if (R.chance(0.3f)) box(S, W(x + 0.9f, y + 0.4f, yz + 0.35f), 0.55f, 0.75f, 0.55f, L.rot, {hex(0xe8e8e4), 0.5f});                       // washing machine on the gallery
  }
  // the stair: steel strings and open treads up one end
  float sx = L.w / 2 - 0.6f;
  for (int k = 0; k < 14; k++) box(S, W(sx, 0.2f + k * 0.2f, fz - 0.2f - k * 0.26f), 1.0f, 0.04f, 0.28f, L.rot, steel);
  beam(S, W(sx - 0.5f, 0.2f, fz - 0.1f), W(sx - 0.5f, 2.9f, fz - 3.7f), 0.08f, steel); beam(S, W(sx + 0.5f, 0.2f, fz - 0.1f), W(sx + 0.5f, 2.9f, fz - 3.7f), 0.08f, steel);
  beam(S, W(sx + 0.5f, 1.1f, fz - 0.1f), W(sx + 0.5f, 3.8f, fz - 3.7f), 0.04f, steel);
  for (float lx : {-L.w / 4, L.w / 4}) { box(S, W(lx, 2.66f, yz + 0.6f), 0.5f, 0.05f, 0.14f, L.rot, {hex(0x303030), 0.4f, MAT_PLAIN, hex(0xeaf2ff), 2.2f}); addLight(S, W(lx, 2.4f, yz + 0.9f), 7.f, hex(0xeaf2ff), 18.f); }
  // bikes and the row of post boxes
  box(S, W(-L.w / 2 + 0.8f, 1.2f, yz + 0.1f), 1.2f, 0.5f, 0.14f, L.rot, {hex(0xa8a8a8), 0.4f, MAT_METAL});
  signBoard(S, R, W, h - 0.7f, yz + 0.06f, 3.0f, 0.45f);
}

// ---------- family restaurant: one storey of big windows under a wide roof, and a sign on a pole you can read from the road ----------
void famires(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float fz = L.d / 2, bd = L.d - 5.0f, zc = -2.5f, yz = zc + bd / 2, h = 3.9f;
  const uint32_t ROOFC[] = {0xa04a28, 0x2f5a48, 0x3a3d44, 0x7a2a22};
  uint32_t rc = R.pick(ROOFC);
  const Surf tile{hex(rc), 0.6f, MAT_ROOF}, brick = lib(R.chance(0.5f) ? M_RED_BRICK_03 : M_YELLOW_BRICKS, tintOf(R, 0.75f)), steel{hex(0x8f9296), 0.4f, MAT_METAL};
  shell(S, W, L.w, bd, 0, h, wallLib(M_WHITE_STUCCO_02, 5), wallLib(M_WHITE_STUCCO_02, 5), lib(M_BITUMEN), 0, zc);
  box(S, W(0, 0.45f, yz + 0.04f), L.w, 0.9f, 0.1f, L.rot, brick);
  Col glow = hex(0xffd9a8);
  box(S, W(0, 2.0f, yz + 0.03f), L.w - 0.8f, 2.2f, 0.05f, L.rot, {Col{0.375f, R.f(), 0}, 0.12f, MAT_SHOP, glow, 1.3f});
  for (float x = -L.w / 2 + 0.4f; x < L.w / 2; x += 2.4f) box(S, W(x, 2.0f, yz + 0.07f), 0.08f, 2.2f, 0.07f, L.rot, {hex(0x2a221c), 0.5f});
  gableRoof(S, W, h, L.w, bd, 2.0f, 1.2f, tile, wallLib(M_WHITE_STUCCO_02, 5), zc);
  box(S, W(0, 3.55f, yz + 0.12f), L.w * 0.5f, 0.7f, 0.12f, L.rot, {hex(0x101010), 0.5f});
  signBoard(S, R, W, 3.55f, yz + 0.15f, L.w * 0.48f, 0.6f);
  addLight(S, W(0, 2.6f, yz + 2.4f), 14.f, glow, 95.f);
  // car park in front: marked bays on asphalt, the sign pole by the road
  quad(S, W(-L.w / 2, 0.165f, yz), W(L.w / 2, 0.165f, yz), W(L.w / 2, 0.165f, fz), W(-L.w / 2, 0.165f, fz), v3(0, 1, 0), lib(M_ASPHALT_PIT_LANE, {0.6f, 0.6f, 0.62f}));
  for (float x = -L.w / 2 + 0.3f; x < L.w / 2; x += 2.6f) box(S, W(x, 0.17f, fz - 2.4f), 0.1f, 0.012f, 4.6f, L.rot, {hex(0xe4e2da), 0.6f, MAT_PAINT});
  float px = (R.chance(0.5f) ? 1 : -1) * (L.w / 2 - 0.8f);
  brkBegin(S, BK_BIGSIGN, W(px, 3.6f, fz - 0.6f), L.rot, 0.14f, 3.6f, 0.14f);   // (crash.h)
  box(S, W(px, 3.6f, fz - 0.6f), 0.28f, 7.2f, 0.28f, L.rot, steel);
  box(S, W(px, 7.6f, fz - 0.6f), 3.2f, 1.9f, 0.4f, L.rot, {hex(rc), 0.5f, MAT_PLAIN, hex(rc), 1.4f});
  Local P{W(px, 0, fz - 0.6f).x, W(px, 0, fz - 0.6f).z, L.rot};
  signBoard(S, R, P, 7.6f, 0.22f, 2.9f, 1.4f);
  { Local Pb{P.x, P.z, L.rot + float(M_PI)}; signBoard(S, R, Pb, 7.6f, 0.22f, 2.9f, 1.4f); }
  brkEnd();
  S.posts.push_back(v3(P.x, P.z, 0.3f));
  addLight(S, W(px, 6.4f, fz + 0.6f), 12.f, hex(0xfff0d8), 45.f);
}

// ---------- fuel pump: cabinet, lit price head, three grades of nozzle each side with their hoses ----------
void fuelPump(Scene &S, RNG &R, const Local &W, float x, float z, Col brand, float rot) {
  const Surf body{hex(0xe8e8e4), 0.4f}, dark{hex(0x18181a), 0.5f}, steel{hex(0xa8acb0), 0.35f, MAT_METAL}, hose{hex(0x0c0c0d), 0.8f};
  const uint32_t GRADE[] = {0xd82020, 0xf0c010, 0x1c9a3a};   // regular, high-octane, diesel: the colours every Japanese forecourt uses
  Local P{W(x, 0, z).x, W(x, 0, z).z, rot};
  box(S, P(0, 0.72f, 0), 0.95f, 1.1f, 0.5f, rot, body);
  box(S, P(0, 0.2f, 0), 0.99f, 0.12f, 0.54f, rot, {brand, 0.5f});                                    // brand stripe round the foot
  box(S, P(0, 1.33f, 0), 0.5f, 0.14f, 0.34f, rot, steel);                                             // neck
  box(S, P(0, 1.72f, 0), 1.0f, 0.62f, 0.44f, rot, body);                                              // head
  box(S, P(0, 2.07f, 0), 1.04f, 0.1f, 0.48f, rot, {brand, 0.5f, MAT_PLAIN, brand, 1.0f});
  for (float sz : {-1.f, 1.f}) {
    box(S, P(0, 1.74f, sz * 0.225f), 0.86f, 0.46f, 0.01f, rot, dark);                                 // display glass
    for (int r = 0; r < 3; r++) {                                                                    // litres, yen, yen per litre
      for (int c = 0; c < (r == 2 ? 3 : 5); c++) box(S, P(0.3f - c * 0.1f, 1.88f - r * 0.14f, sz * 0.232f), 0.06f, 0.09f, 0.004f, rot, {hex(0x101010), 0.4f, MAT_PLAIN, hex(r == 2 ? 0x40ff70 : 0xffb030), 2.4f});
    }
    for (int g = 0; g < 3; g++) {
      float gx = -0.3f + g * 0.3f;
      box(S, P(gx, 1.0f, sz * 0.27f), 0.16f, 0.34f, 0.06f, rot, dark);                                // holster
      box(S, P(gx, 1.06f, sz * 0.32f), 0.07f, 0.24f, 0.09f, rot, {hex(GRADE[g]), 0.5f});              // nozzle grip in its grade colour
      box(S, P(gx, 0.9f, sz * 0.36f), 0.035f, 0.035f, 0.16f, rot, steel);                             // spout
      beam(S, P(gx, 0.96f, sz * 0.3f), P(gx + 0.04f, 0.42f, sz * 0.42f), 0.035f, hose);               // the hose loops down and back up into the cabinet
      beam(S, P(gx + 0.04f, 0.42f, sz * 0.42f), P(gx + 0.1f, 1.2f, sz * 0.26f), 0.035f, hose);
      box(S, P(gx, 1.3f, sz * 0.255f), 0.2f, 0.07f, 0.01f, rot, {hex(GRADE[g]), 0.5f, MAT_PLAIN, hex(GRADE[g]), 0.9f});   // grade label
    }
    box(S, P(0.36f, 0.62f, sz * 0.255f), 0.16f, 0.24f, 0.01f, rot, {hex(0x101010), 0.3f, MAT_PLAIN, hex(0x8ad0ff), 1.3f});   // pay screen
  }
  S.posts.push_back(v3(P.x, P.z, 0.55f));
  S.places.push_back({0, P.x, P.z, rot, 0, 0});   // a working pump: stop beside it to fill the tank (places.cpp)
}

// ---------- petrol station: a lit canopy over two pump islands, the pay kiosk behind, the price pole at the kerb ----------
// The forecourt is open ground a car can drive across; only the kiosk, the columns and the pumps are solid.
void gasStand(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float fz = L.d / 2;
  const uint32_t BRANDS[][2] = {{0xe8421a, 0xf2f2ee}, {0xf2c41a, 0xc81e1e}, {0x1e8a4a, 0xf2f2ee}, {0x1c5ad0, 0xf2f2ee}, {0xe81e6a, 0xf2f2ee}};
  int b = R.irange(0, 4);
  Col c1 = hex(BRANDS[b][0]), c2 = hex(BRANDS[b][1]);
  const Surf white{hex(0xeeeeea), 0.45f}, steel{hex(0xa8acb0), 0.35f, MAT_METAL}, conc = lib(M_BRUSHED_CONCRETE_03, {0.85f, 0.85f, 0.85f}), kerb{hex(0x9a988f), 0.8f};
  quad(S, W(-L.w / 2, 0.165f, -fz), W(L.w / 2, 0.165f, -fz), W(L.w / 2, 0.165f, fz + 1.3f), W(-L.w / 2, 0.165f, fz + 1.3f), v3(0, 1, 0), conc);
  // canopy: a deep white slab on four columns, the brand's band round its edge, light panels in the soffit
  float cw = std::min(L.w - 7.0f, 17.f), cd = 9.6f, cx = 2.2f, cz = 2.2f, cy = 5.3f;
  const bool wash = L.w >= 24;   // room for a drive-through car wash down the far side: the canopy moves over to make way
  if (wash) { cw = 13.5f; cx = -0.6f; }
  box(S, W(cx, cy, cz), cw, 0.7f, cd, L.rot, white, 0, true);
  for (float sz : {-1.f, 1.f}) { box(S, W(cx, cy + 0.12f, cz + sz * (cd / 2 + 0.03f)), cw + 0.1f, 0.34f, 0.05f, L.rot, {c1, 0.5f, MAT_PLAIN, c1, 1.5f}); box(S, W(cx, cy - 0.2f, cz + sz * (cd / 2 + 0.03f)), cw + 0.1f, 0.1f, 0.05f, L.rot, {c2, 0.5f, MAT_PLAIN, c2, 1.2f}); }
  for (float sx : {-1.f, 1.f}) { box(S, W(cx + sx * (cw / 2 + 0.03f), cy + 0.12f, cz), 0.05f, 0.34f, cd + 0.1f, L.rot, {c1, 0.5f, MAT_PLAIN, c1, 1.5f}); box(S, W(cx + sx * (cw / 2 + 0.03f), cy - 0.2f, cz), 0.05f, 0.1f, cd + 0.1f, L.rot, {c2, 0.5f, MAT_PLAIN, c2, 1.2f}); }
  for (float sx : {-1.f, 1.f}) for (float sz : {-1.f, 1.f}) {
    V3 p = W(cx + sx * (cw / 2 - 1.6f), 0, cz + sz * 1.9f);
    box(S, p + v3(0, cy / 2, 0), 0.42f, cy, 0.42f, L.rot, white);
    box(S, p + v3(0, 0.6f, 0), 0.5f, 1.2f, 0.5f, L.rot, {c1, 0.5f});
    S.posts.push_back(v3(p.x, p.z, 0.4f));
  }
  for (int i = 0; i < 3; i++) for (float sz : {-1.f, 1.f}) {
    float lx = cx + (i - 1) * cw * 0.3f;
    box(S, W(lx, cy - 0.36f, cz + sz * 2.6f), 2.6f, 0.04f, 0.9f, L.rot, {hex(0x202020), 0.3f, MAT_PLAIN, hex(0xf4f8ff), 3.0f});
  }
  for (int i = 0; i < 3; i++) addLight(S, W(cx + (i - 1) * cw * 0.3f, cy - 0.9f, cz), 17.f, hex(0xf0f6ff), 230.f, i == 1);
  // two islands, two pumps on each, with crash bollards at the ends; or the Japanese alternative, hoses hung from the canopy
  bool hung = R.chance(0.35f);
  for (float sz : {-1.f, 1.f}) {
    float iz = cz + sz * 1.9f, il = cw - 6.4f;
    box(S, W(cx, 0.24f, iz), il, 0.16f, 1.2f, L.rot, kerb);
    for (float sx : {-1.f, 1.f}) { V3 p = W(cx + sx * (il / 2 - 0.25f), 0.7f, iz); BrkScope bk(S, BK_BOLLARD, L.rot); box(S, p, 0.14f, 0.8f, 0.14f, L.rot, {hex(0xf0c010), 0.5f}); box(S, p + v3(0, 0.15f, 0), 0.15f, 0.12f, 0.15f, L.rot, {hex(0x101010), 0.5f}); }
    if (!hung) for (float sx : {-1.f, 1.f}) fuelPump(S, R, W, cx + sx * il * 0.22f, iz, c1, L.rot);
    else for (float sx : {-1.f, 1.f}) {
      float px = cx + sx * il * 0.22f;
      box(S, W(px, cy - 0.6f, iz), 1.5f, 0.5f, 0.7f, L.rot, white);                                         // reel housing in the soffit
      const uint32_t GRADE[] = {0xd82020, 0xf0c010, 0x1c9a3a};
      for (int g = 0; g < 3; g++) for (float side : {-1.f, 1.f}) {
        V3 top = W(px - 0.45f + g * 0.45f, cy - 0.85f, iz + side * 0.25f), bot = W(px - 0.45f + g * 0.45f, 1.9f, iz + side * 0.3f);
        beam(S, top, bot, 0.035f, {hex(0x0c0c0d), 0.8f});
        box(S, bot - v3(0, 0.14f, 0), 0.08f, 0.28f, 0.1f, L.rot, {hex(GRADE[g]), 0.5f, MAT_PLAIN, hex(GRADE[g]), 0.4f});
      }
      box(S, W(px, 0.95f, iz), 0.4f, 1.3f, 0.3f, L.rot, white);                                              // pay terminal on the island
      box(S, W(px, 1.35f, iz + 0.155f), 0.3f, 0.3f, 0.01f, L.rot, {hex(0x101010), 0.3f, MAT_PLAIN, hex(0x8ad0ff), 1.6f});
      V3 pp = W(px, 0, iz); S.posts.push_back(v3(pp.x, pp.z, 0.3f));
      S.places.push_back({0, pp.x, pp.z, L.rot, 0, 0});
    }
  }
  // the kiosk: shop glass, the brand fascia, the door to the till; tyres, oil and a vending machine outside
  float kw = 8.5f, kd = 5.0f, kx = -L.w / 2 + kw / 2 + 0.8f, kz = -fz + kd / 2 + 0.6f, kh = 3.4f;
  shell(S, W, kw, kd, 0, kh, wallLib(M_WHITE_STUCCO_02, 5), wallLib(M_WHITE_STUCCO_02, 5), lib(M_BITUMEN), kx, kz);
  box(S, W(kx, 1.4f, kz + kd / 2 + 0.03f), kw - 0.8f, 2.3f, 0.05f, L.rot, {Col{0.125f, R.f(), 0}, 0.12f, MAT_SHOP, hex(0xf2f6ff), 1.6f});
  box(S, W(kx, kh - 0.35f, kz + kd / 2 + 0.1f), kw + 0.1f, 0.7f, 0.2f, L.rot, {c1, 0.5f, MAT_PLAIN, c1, 1.4f});
  { Local K{W(kx, 0, kz + kd / 2).x, W(kx, 0, kz + kd / 2).z, L.rot}; signBoard(S, R, K, kh - 0.35f, 0.22f, kw * 0.6f, 0.5f); vending(S, R, K, kw / 2 + 0.7f, 0.2f); }
  addLight(S, W(kx, 2.5f, kz + kd / 2 + 2.0f), 12.f, hex(0xf2f6ff), 80.f);
  for (int k = 0; k < 2; k++) for (int j = R.irange(3, 5), i = 0; i < j; i++) prop(S, Scene::P_TYRE, W(kx - kw / 2 + 0.5f + k * 0.75f, 0.18f + i * 0.2f, kz + kd / 2 + 0.55f), L.rot + i * 0.7f);
  box(S, W(kx + 1.4f, 0.75f, kz + kd / 2 + 0.4f), 1.2f, 1.1f, 0.4f, L.rot, {hex(0x1c4fb0), 0.5f, MAT_METAL});                              // oil rack
  { Scene::Block bl; const float sx[4] = {-1, 1, 1, -1}, sz[4] = {-1, -1, 1, 1}; for (int k = 0; k < 4; k++) { V3 q = W(kx + sx[k] * kw / 2, 0, kz + sz[k] * kd / 2); bl.c[k][0] = q.x; bl.c[k][1] = q.z; } bl.h = kh; S.blocks.push_back(bl); }
  // a drive-through car wash down the far side: in from the road, out into the yard behind the pumps. The brushes and the water
  // are the simulation's (places.cpp); here are the tunnel, its lights and its signs.
  { bool roll = L.w > 23 && R.chance(0.6f); (void)roll; }   // (keeps the generator's sequence as it was)
  if (wash) {
    const float wx = L.w / 2 - 2.9f, wz = 1.5f, hl = 3.4f, hw = 1.75f, wh = 3.5f;
    const Surf panel{hex(0xe6eaee), 0.4f}, blue{hex(0x1c5ad0), 0.4f}, frame{hex(0x2a6ad0), 0.4f, MAT_METAL}, glass{hex(0x16242c), 0.12f, MAT_GLASS};
    for (float sx : {-1.f, 1.f}) {
      box(S, W(wx + sx * hw, 0.5f, wz), 0.3f, 1.0f, hl * 2, L.rot, blue);                               // dado, a band of glazing, the header
      box(S, W(wx + sx * hw, 1.75f, wz), 0.08f, 1.5f, hl * 2, L.rot, glass);
      box(S, W(wx + sx * hw, 3.0f, wz), 0.3f, 1.0f, hl * 2, L.rot, panel);
      for (float z = -hl; z <= hl + 0.01f; z += hl / 3) { box(S, W(wx + sx * hw, wh / 2, wz + z), 0.32f, wh, 0.16f, L.rot, frame); V3 p = W(wx + sx * hw, 0, wz + z); S.posts.push_back(v3(p.x, p.z, 0.35f)); }
      box(S, W(wx + sx * 1.12f, 0.2f, wz), 0.07f, 0.07f, hl * 2 - 0.4f, L.rot, {hex(0xf0c010), 0.5f});     // wheel guides
    }
    box(S, W(wx, wh + 0.15f, wz), hw * 2 + 0.5f, 0.3f, hl * 2 + 0.3f, L.rot, panel, 0, true);
    for (float z : {-1.9f, 0.f, 1.9f}) box(S, W(wx, wh - 0.03f, wz + z), 1.6f, 0.04f, 0.3f, L.rot, {hex(0x202020), 0.3f, MAT_PLAIN, hex(0xeaf4ff), 1.8f});
    addLight(S, W(wx, wh - 0.6f, wz), 8.f, hex(0xe0f0ff), 55.f);
    for (float sz : {-1.f, 1.f}) {   // lit headers over both mouths, and the green lamp that says drive in
      box(S, W(wx, wh - 0.1f, wz + sz * (hl + 0.1f)), hw * 2 + 0.5f, 0.8f, 0.14f, L.rot, blue);
      if (S.townSigns.size() > 4) { Local Wf{W(wx, 0, wz).x, W(wx, 0, wz).z, L.rot + (sz < 0 ? float(M_PI) : 0.f)}; float sw = 3.2f, sh = sw / S.townSigns[4].aspect;
        quadUV(S, Wf(-sw / 2, wh - 0.1f - sh / 2, hl + 0.18f), Wf(sw / 2, wh - 0.1f - sh / 2, hl + 0.18f), Wf(sw / 2, wh - 0.1f + sh / 2, hl + 0.18f), Wf(-sw / 2, wh - 0.1f + sh / 2, hl + 0.18f), Wf.dir(0, 0, 1), {hex(0xffffff), 0.5f, MAT_SIGN, {1, 1, 1}, 1.3f}, S.townSigns[4]); }
      box(S, W(wx + hw + 0.02f, 2.3f, wz + sz * (hl + 0.1f)), 0.2f, 0.2f, 0.06f, L.rot, {hex(0x042004), 0.3f, MAT_PLAIN, hex(0x30ff60), 3.f});
    }
    { V3 c = W(wx, 0, wz); S.places.push_back({1, c.x, c.z, L.rot, 1.35f, hl}); }
  }
  // the price pole at the road: brand header, then the three grades with their prices in lit figures
  float px = L.w / 2 - 1.0f, pz = fz + 0.4f;
  Local P{W(px, 0, pz).x, W(px, 0, pz).z, L.rot + 1.5708f};   // faces along the road, to be read as you approach
  brkBegin(S, BK_BIGSIGN, P(0, 2.0f, 0), P.rot, 0.15f, 2.0f, 0.15f);   // (crash.h)
  box(S, P(0, 2.0f, 0), 0.3f, 4.0f, 0.3f, P.rot, steel);
  box(S, P(0, 5.6f, 0), 2.2f, 3.4f, 0.4f, P.rot, white);
  const uint32_t GRADE[] = {0xd82020, 0xf0c010, 0x1c9a3a};
  for (float sz : {-1.f, 1.f}) {
    box(S, P(0, 6.85f, sz * 0.21f), 2.1f, 0.8f, 0.01f, P.rot, {c1, 0.5f, MAT_PLAIN, c1, 1.6f});
    for (int g = 0; g < 3; g++) {
      float y = 6.0f - g * 0.75f;
      box(S, P(-sz * 0.75f, y, sz * 0.21f), 0.5f, 0.55f, 0.01f, P.rot, {hex(GRADE[g]), 0.5f, MAT_PLAIN, hex(GRADE[g]), 1.2f});
      box(S, P(sz * 0.3f, y, sz * 0.21f), 1.4f, 0.55f, 0.01f, P.rot, {hex(0x08080a), 0.4f});
      for (int d = 0; d < 3; d++) box(S, P(sz * (0.75f - d * 0.42f), y, sz * 0.218f), 0.26f, 0.4f, 0.004f, P.rot, {hex(0x101010), 0.4f, MAT_PLAIN, hex(0xffe8c0), 2.6f});
    }
  }
  brkEnd();
  S.posts.push_back(v3(P.x, P.z, 0.35f));
  addLight(S, P(0, 5.5f, 1.4f), 10.f, c1, 30.f);
  // a low wall along the back and one side, as every station has between it and its neighbours
  box(S, W(0, 0.9f, -fz + 0.12f), L.w, 1.8f, 0.2f, L.rot, lib(M_CONCRETE_BLOCK_WALL, {0.85f, 0.85f, 0.83f}));
  box(S, W(-L.w / 2 + 0.12f, 0.9f, -fz / 2), 0.2f, 1.8f, fz, L.rot, lib(M_CONCRETE_BLOCK_WALL, {0.85f, 0.85f, 0.83f}));
  { V3 c = W(L.w / 2 - 6.5f, 0, -fz + 0.12f); S.places.push_back({8, c.x, c.z, L.rot + 0.5f, 1.8f, L.w > 25.5f ? 1.f : 0.f}); }   // a cat on the back wall (places.cpp)
}
