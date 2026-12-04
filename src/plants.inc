// The plant pictures the game uses (assets/plants/*.png, baked from Poly Haven CC0 models by tools/plantbake.mm).
// file, the model's real height (m), how much of the picture's height the plant fills, kind (0 conifer, 1 broadleaf, 2 small tree, 3 shrub).
// The order is the texture layer order: it must not change without re-running the build.
#pragma once
#include "trees.inc"
struct PlantSpecies { const char *file; float height, fill; int kind; };
static const PlantSpecies PLANTS[] = {
    {"broadleaf_a", 19.47f, 0.5233f, 1},
    {"broadleaf_b", 3.41f, 0.5313f, 1},
    {"small_a", 4.56f, 0.6967f, 2},
    {"pine_young", 1.05f, 0.9395f, 0},
    {"fir_young", 1.30f, 0.9896f, 0},
    {"bush_a", 2.34f, 0.7746f, 3},
    {"fir_tall", 18.94f, 0.9896f, 0},
    TREE_CARD_ROWS   // the tree library (src/trees.inc): one card per species, kind = its TreeKind
};
