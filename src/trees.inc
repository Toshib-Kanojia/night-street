// The tree library: written by tools/pack_trees.py (do not edit by hand; edit the lists there and run it again).
#pragma once
// species, in the order of their picture-card layers (a plant spot's kind; kinds below T_FIRST are the old generic ones)
enum TreeKind { T_FIRST = 16,
  T_SAKURA_YOSHINO = T_FIRST, T_SAKURA_TALL, T_SAKURA_KAWAZU, T_SAKURA_GRAND, T_SAKURA_YOUNG, T_SAKURA_SAPLING, T_MAPLE_RED, T_MAPLE_ORANGE, T_GINKGO, T_ZELKOVA, T_GENERIC, T_CAMPHOR, T_MAHOGANY, T_MAHOGANY2, T_BIRCH, T_CONIFER, T_BAMBOO, T_BAMBOO_CANE, T_PINE, T_PINE_B, T_PINE_C, T_PINE_SHAPED, T_PALM1, T_PALM2, T_PALM3, T_PALM_QUEEN, T_PALM_BEACH, T_PALM_BEND, T_PALM_DUAL, T_PALM_TRIO, T_PALM_TALL, T_BANANA, T_BANANA2, T_SHRUB_A, T_SHRUB_B, T_SHRUB_C, T_SHRUB_D, T_SHRUB_E, T_PACHIRA, T_END };
// model file, its height (m), how much of its card's height the picture fills, triangles, flags (1 = blossom)
struct TreeSpecies { const char *model; float height, fill; int tris; unsigned flags; };
static const TreeSpecies TREES[] = {
    {"sakura_yoshino", 9.16f, 0.6292f, 1717, 1},
    {"sakura_tall", 10.36f, 0.8215f, 1717, 1},
    {"sakura_kawazu", 9.57f, 0.5356f, 1873, 1},
    {"sakura_grand", 12.14f, 0.4958f, 8683, 1},
    {"sakura_young", 5.92f, 0.6410f, 725, 1},
    {"sakura_sapling", 4.66f, 0.5250f, 2946, 1},
    {"maple_red", 7.09f, 0.7287f, 1658, 0},
    {"maple_orange", 6.87f, 0.6292f, 1717, 0},
    {"ginkgo_gold", 13.21f, 0.9896f, 8488, 0},
    {"3td_africatree_01", 16.87f, 0.7287f, 1658, 0},
    {"3td_generictree_01", 11.44f, 0.6292f, 1717, 0},
    {"3td_ciabatree_01", 12.18f, 0.8215f, 1717, 0},
    {"3td_africanmahogany_01", 9.30f, 0.7786f, 1962, 0},
    {"3td_africanmahogany_02", 7.61f, 0.8002f, 2360, 0},
    {"3td_whitebirch01", 28.82f, 0.9896f, 585, 0},
    {"3td_conifer04_tall", 34.10f, 0.9896f, 2117, 0},
    {"3td_bamboo01", 15.47f, 0.6320f, 2328, 0},
    {"yughues_bamboo", 6.14f, 0.9896f, 1440, 0},
    {"pine_sapling_medium", 11.31f, 0.9896f, 8957, 0},
    {"pine_sapling_medium_b", 8.93f, 0.9750f, 8923, 0},
    {"pine_sapling_medium_c", 6.82f, 0.9896f, 8946, 0},
    {"3td_acacciatree_01", 15.95f, 0.5356f, 1873, 0},
    {"3td_palm01", 10.36f, 0.8040f, 672, 0},
    {"3td_palm02", 13.02f, 0.8296f, 676, 0},
    {"3td_palm03", 10.15f, 0.8238f, 688, 0},
    {"3td_queenspalm01", 6.01f, 0.6481f, 248, 0},
    {"3td_beachpalm01", 4.59f, 0.4941f, 384, 0},
    {"yughues_palm_bend", 7.20f, 0.7884f, 940, 0},
    {"yughues_palm_dual", 8.51f, 0.9896f, 1880, 0},
    {"yughues_palm_trio", 8.26f, 0.7080f, 2820, 0},
    {"yughues_palm_v2", 8.79f, 0.9896f, 1032, 0},
    {"3td_banana01", 5.53f, 0.7732f, 332, 0},
    {"3td_banana02", 3.39f, 0.5011f, 260, 0},
    {"searsia_burchellii", 3.25f, 0.3841f, 2810, 0},
    {"searsia_burchellii_b", 2.68f, 0.4503f, 2870, 0},
    {"searsia_burchellii_c", 1.91f, 0.5788f, 2846, 0},
    {"othonna_cerarioides", 2.00f, 0.9896f, 2826, 0},
    {"othonna_cerarioides_b", 1.76f, 0.9417f, 2878, 0},
    {"pachira_aquatica_01", 1.91f, 0.9896f, 2965, 0},
};
// the same species as rows of PLANTS (src/plants.inc): the card pictures the renderer loads
#define TREE_CARD_ROWS \
    {"../models/_cards/sakura_yoshino", 9.16f, 0.6292f, T_FIRST + 0}, \
    {"../models/_cards/sakura_tall", 10.36f, 0.8215f, T_FIRST + 1}, \
    {"../models/_cards/sakura_kawazu", 9.57f, 0.5356f, T_FIRST + 2}, \
    {"../models/_cards/sakura_grand", 12.14f, 0.4958f, T_FIRST + 3}, \
    {"../models/_cards/sakura_young", 5.92f, 0.6410f, T_FIRST + 4}, \
    {"../models/_cards/sakura_sapling", 4.66f, 0.5250f, T_FIRST + 5}, \
    {"../models/_cards/maple_red", 7.09f, 0.7287f, T_FIRST + 6}, \
    {"../models/_cards/maple_orange", 6.87f, 0.6292f, T_FIRST + 7}, \
    {"../models/_cards/ginkgo_gold", 13.21f, 0.9896f, T_FIRST + 8}, \
    {"../models/_cards/3td_africatree_01", 16.87f, 0.7287f, T_FIRST + 9}, \
    {"../models/_cards/3td_generictree_01", 11.44f, 0.6292f, T_FIRST + 10}, \
    {"../models/_cards/3td_ciabatree_01", 12.18f, 0.8215f, T_FIRST + 11}, \
    {"../models/_cards/3td_africanmahogany_01", 9.30f, 0.7786f, T_FIRST + 12}, \
    {"../models/_cards/3td_africanmahogany_02", 7.61f, 0.8002f, T_FIRST + 13}, \
    {"../models/_cards/3td_whitebirch01", 28.82f, 0.9896f, T_FIRST + 14}, \
    {"../models/_cards/3td_conifer04_tall", 34.10f, 0.9896f, T_FIRST + 15}, \
    {"../models/_cards/3td_bamboo01", 15.47f, 0.6320f, T_FIRST + 16}, \
    {"../models/_cards/yughues_bamboo", 6.14f, 0.9896f, T_FIRST + 17}, \
    {"../models/_cards/pine_sapling_medium", 11.31f, 0.9896f, T_FIRST + 18}, \
    {"../models/_cards/pine_sapling_medium_b", 8.93f, 0.9750f, T_FIRST + 19}, \
    {"../models/_cards/pine_sapling_medium_c", 6.82f, 0.9896f, T_FIRST + 20}, \
    {"../models/_cards/3td_acacciatree_01", 15.95f, 0.5356f, T_FIRST + 21}, \
    {"../models/_cards/3td_palm01", 10.36f, 0.8040f, T_FIRST + 22}, \
    {"../models/_cards/3td_palm02", 13.02f, 0.8296f, T_FIRST + 23}, \
    {"../models/_cards/3td_palm03", 10.15f, 0.8238f, T_FIRST + 24}, \
    {"../models/_cards/3td_queenspalm01", 6.01f, 0.6481f, T_FIRST + 25}, \
    {"../models/_cards/3td_beachpalm01", 4.59f, 0.4941f, T_FIRST + 26}, \
    {"../models/_cards/yughues_palm_bend", 7.20f, 0.7884f, T_FIRST + 27}, \
    {"../models/_cards/yughues_palm_dual", 8.51f, 0.9896f, T_FIRST + 28}, \
    {"../models/_cards/yughues_palm_trio", 8.26f, 0.7080f, T_FIRST + 29}, \
    {"../models/_cards/yughues_palm_v2", 8.79f, 0.9896f, T_FIRST + 30}, \
    {"../models/_cards/3td_banana01", 5.53f, 0.7732f, T_FIRST + 31}, \
    {"../models/_cards/3td_banana02", 3.39f, 0.5011f, T_FIRST + 32}, \
    {"../models/_cards/searsia_burchellii", 3.25f, 0.3841f, T_FIRST + 33}, \
    {"../models/_cards/searsia_burchellii_b", 2.68f, 0.4503f, T_FIRST + 34}, \
    {"../models/_cards/searsia_burchellii_c", 1.91f, 0.5788f, T_FIRST + 35}, \
    {"../models/_cards/othonna_cerarioides", 2.00f, 0.9896f, T_FIRST + 36}, \
    {"../models/_cards/othonna_cerarioides_b", 1.76f, 0.9417f, T_FIRST + 37}, \
    {"../models/_cards/pachira_aquatica_01", 1.91f, 0.9896f, T_FIRST + 38}, \

// pictures that stand in for a model's own: another file (quarter -1), or a quarter of an atlas (0..3: column = q % 2, row = q / 2)
struct TreeTex { const char *tex, *to; int quarter; };
static const TreeTex TREE_TEX[] = {
    {"sakura_yoshino_1.png", "_cards/atlas_00.png", 0},
    {"sakura_tall_0.png", "sakura_yoshino_0.png", -1},
    {"sakura_tall_1.png", "_cards/atlas_00.png", 1},
    {"sakura_kawazu_0.png", "sakura_yoshino_0.png", -1},
    {"sakura_kawazu_1.png", "_cards/atlas_00.png", 2},
    {"sakura_kawazu_2.png", "_cards/atlas_00.png", 3},
    {"sakura_grand_0.png", "sakura_yoshino_0.png", -1},
    {"sakura_grand_1.png", "_cards/atlas_01.png", 0},
    {"sakura_grand_2.png", "_cards/atlas_01.png", 1},
    {"sakura_young_0.png", "sakura_yoshino_0.png", -1},
    {"sakura_young_1.png", "_cards/atlas_01.png", 2},
    {"sakura_sapling_0.png", "sakura_yoshino_0.png", -1},
    {"sakura_sapling_1.png", "_cards/atlas_01.png", 3},
    {"sakura_sapling_2.png", "_cards/atlas_02.png", 0},
    {"maple_red_0.png", "3td_africatree_01_0.png", -1},
    {"maple_red_1.png", "_cards/atlas_02.png", 1},
    {"maple_orange_0.png", "3td_generictree_01_0.png", -1},
    {"maple_orange_1.png", "_cards/atlas_02.png", 2},
    {"ginkgo_gold_1.png", "_cards/atlas_02.png", 3},
    {"3td_africatree_01_1.png", "_cards/atlas_03.png", 0},
    {"3td_generictree_01_1.png", "_cards/atlas_03.png", 1},
    {"3td_ciabatree_01_0.png", "3td_generictree_01_0.png", -1},
    {"3td_ciabatree_01_1.png", "_cards/atlas_03.png", 2},
    {"3td_africanmahogany_01_1.png", "_cards/atlas_03.png", 3},
    {"3td_africanmahogany_02_0.png", "3td_africanmahogany_01_0.png", -1},
    {"3td_africanmahogany_02_1.png", "_cards/atlas_04.png", 0},
    {"3td_conifer04_tall_1.png", "_cards/atlas_04.png", 1},
    {"3td_bamboo01_1.png", "_cards/atlas_04.png", 2},
    {"pine_sapling_medium_1.png", "_cards/atlas_04.png", 3},
    {"pine_sapling_medium_b_1.png", "_cards/atlas_05.png", 0},
    {"pine_sapling_medium_c_1.png", "_cards/atlas_05.png", 1},
    {"3td_acacciatree_01_0.png", "3td_africatree_01_0.png", -1},
    {"3td_acacciatree_01_1.png", "_cards/atlas_03.png", 0},
    {"3td_acacciatree_01_2.png", "_cards/atlas_05.png", 2},
    {"3td_palm01_1.png", "_cards/atlas_05.png", 3},
    {"3td_palm01_2.png", "_cards/atlas_06.png", 0},
    {"3td_palm02_0.png", "3td_palm01_0.png", -1},
    {"3td_palm02_1.png", "_cards/atlas_06.png", 1},
    {"3td_palm02_2.png", "_cards/atlas_06.png", 2},
    {"3td_palm03_0.png", "3td_palm01_0.png", -1},
    {"3td_palm03_1.png", "_cards/atlas_06.png", 1},
    {"3td_palm03_2.png", "_cards/atlas_06.png", 3},
    {"3td_palm03_3.png", "_cards/atlas_06.png", 2},
    {"3td_queenspalm01_0.png", "_cards/atlas_07.png", 0},
    {"3td_queenspalm01_1.png", "_cards/atlas_07.png", 1},
    {"3td_beachpalm01_0.png", "_cards/atlas_07.png", 2},
    {"3td_beachpalm01_1.png", "_cards/atlas_07.png", 3},
    {"yughues_palm_dual_0.png", "yughues_palm_bend_0.png", -1},
    {"yughues_palm_trio_0.png", "yughues_palm_bend_0.png", -1},
    {"yughues_palm_v2_0.png", "_cards/atlas_08.png", 0},
    {"3td_banana01_1.png", "_cards/atlas_08.png", 1},
    {"3td_banana01_2.png", "_cards/atlas_08.png", 2},
    {"3td_banana02_0.png", "3td_banana01_0.png", -1},
    {"3td_banana02_1.png", "_cards/atlas_08.png", 1},
    {"3td_banana02_2.png", "_cards/atlas_08.png", 2},
    {"searsia_burchellii_m1.png", "_cards/atlas_08.png", 3},
    {"searsia_burchellii_1.png", "_cards/atlas_09.png", 0},
    {"searsia_burchellii_b_1.png", "_cards/atlas_09.png", 1},
    {"searsia_burchellii_c_1.png", "_cards/atlas_09.png", 2},
    {"othonna_cerarioides_m0.png", "_cards/atlas_09.png", 3},
    {"othonna_cerarioides_1.png", "_cards/atlas_10.png", 0},
    {"othonna_cerarioides_b_1.png", "_cards/atlas_10.png", 1},
    {"pachira_aquatica_01_0.png", "_cards/atlas_10.png", 2},
    {"pachira_aquatica_01_1.png", "_cards/atlas_10.png", 3},
};
