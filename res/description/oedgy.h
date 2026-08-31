// Edgy - worn edge damage cut into mesh objects.
// Copyright (C) 2026 Cornelius Dammrich
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program. If not, see <https://www.gnu.org/licenses/>.
//
// This file is also conveyed by its author, the sole copyright holder,
// under a separate proprietary licence as part of the Edgy plugin for
// Cinema 4D. That does not affect your rights under the GPL above.

#ifndef OEDGY_H__
#define OEDGY_H__

enum
{
  EDGY_AMOUNT             = 1000,
  EDGY_SIZE_MIN           = 1001,
  EDGY_SIZE_MAX           = 1002,
  EDGY_DEPTH_MIN          = 1003,
  EDGY_DEPTH_MAX          = 1004,
  EDGY_RANDOM_OFFSET      = 1005,
  EDGY_SEED               = 1007,
  EDGY_EDGE_THRESHOLD     = 1008,
  // 1009 retired forever (legacy v1 Convex Only checkbox, read nowhere since the 2026-08-06 switch retirement - never reuse)
  EDGY_OFFSET             = 1010,
  EDGY_DETAIL             = 1011,
  EDGY_NOISE_STRENGTH     = 1012,
  EDGY_NOISE_SCALE        = 1013,
  EDGY_AXIS_X             = 1014,
  EDGY_AXIS_Y             = 1015,
  EDGY_AXIS_Z             = 1016,
  // 1017 was a short-lived bitmask variant (retired, do not reuse)
  EDGY_TOPOLOGY           = 1018,
  EDGY_SEC_AMOUNT         = 1019,
  EDGY_SEC_SIZE           = 1020,
  EDGY_SEC_DEPTH          = 1021,
  EDGY_CORNER_PROB        = 1022,
  EDGY_CORNER_MINEDGES    = 1023,
  EDGY_CORNER_SIZE_MIN    = 1024,
  EDGY_CORNER_SIZE_MAX    = 1025,
  EDGY_CORNER_DEPTH_MIN   = 1026,
  EDGY_CORNER_DEPTH_MAX   = 1027,
  EDGY_NORM_ENABLE        = 1028,
  EDGY_NORM_MAXSIZE       = 1029,
  EDGY_STRETCH            = 1030,
  // 1031/1032 retired forever (convex/concave switches, UI-retired 2026-08-06: buildup owns concave edges, ReadParams forces convex-only - never reuse)
  // 1033/1034: HIDDEN diagnostics (build counter / fingerprint counter),
  // written by the plugin when EDGY_DEBUG_COUNTERS is set; deliberately no
  // .res/.str entries. RESERVED - never assign these to real parameters.
  EDGY_DBG_BUILDCOUNT     = 1033,
  EDGY_DBG_FPCOUNT        = 1034,
  // 1035 retired (short-lived Irregularity slider, shipped and reverted
  // 2026-08-05 - scenes from that build may still carry a value)
  EDGY_SURF_AMOUNT        = 1036,
  EDGY_SURF_SIZE_MIN      = 1037,
  EDGY_SURF_SIZE_MAX      = 1038,
  EDGY_SURF_DEPTH_MIN     = 1039,
  EDGY_SURF_DEPTH_MAX     = 1040,
  EDGY_SURF_NOISE         = 1041,
  EDGY_SURF_NOISE_IN      = 1042,
  EDGY_SURF_DETAIL        = 1043,
  EDGY_CORNER_SEC_AMOUNT  = 1044,
  EDGY_CORNER_SEC_SIZE    = 1045,
  EDGY_CORNER_SEC_DEPTH   = 1046,
  EDGY_SURF_SEC_AMOUNT    = 1047,
  EDGY_SURF_SEC_SIZE      = 1048,
  EDGY_SURF_SEC_DEPTH     = 1049,
  // fracture module: three crack levels, contiguous 8-id blocks per level
  EDGY_FRACT_L1_AMOUNT      = 1050,
  EDGY_FRACT_L1_WIDTH       = 1051,
  EDGY_FRACT_L1_DEPTH       = 1052,
  EDGY_FRACT_L1_BIAS        = 1053,
  EDGY_FRACT_L1_CHIPS       = 1054,
  EDGY_FRACT_L1_CHIP_AMOUNT = 1055,
  EDGY_FRACT_L1_CHIP_SIZE   = 1056,
  EDGY_FRACT_L1_CHIP_DEPTH  = 1057,
  EDGY_FRACT_L2_AMOUNT      = 1058,
  EDGY_FRACT_L2_WIDTH       = 1059,
  EDGY_FRACT_L2_DEPTH       = 1060,
  EDGY_FRACT_L2_BIAS        = 1061,
  EDGY_FRACT_L2_CHIPS       = 1062,
  EDGY_FRACT_L2_CHIP_AMOUNT = 1063,
  EDGY_FRACT_L2_CHIP_SIZE   = 1064,
  EDGY_FRACT_L2_CHIP_DEPTH  = 1065,
  EDGY_FRACT_L3_AMOUNT      = 1066,
  EDGY_FRACT_L3_WIDTH       = 1067,
  EDGY_FRACT_L3_DEPTH       = 1068,
  EDGY_FRACT_L3_BIAS        = 1069,
  EDGY_FRACT_L3_CHIPS       = 1070,
  EDGY_FRACT_L3_CHIP_AMOUNT = 1071,
  EDGY_FRACT_L3_CHIP_SIZE   = 1072,
  EDGY_FRACT_L3_CHIP_DEPTH  = 1073,
  EDGY_FRACT_DISP_STRENGTH  = 1074,
  EDGY_FRACT_DISP_SCALE     = 1075,
  // selection tag names, user-editable (empty falls back to the default)
  EDGY_SEL_CHIPS            = 1076,
  EDGY_SEL_CRACK1           = 1077,
  EDGY_SEL_CRACK2           = 1078,
  EDGY_SEL_CRACK3           = 1079,
  EDGY_SEL_HOLES            = 1080,
  EDGY_FRACT_DEPTH_MULT     = 1081, // scales the depth of ALL fracture levels
  // RETIRED 2026-08-16, superseded by EDGY_AVOID_SEL (1184). No .res row any
  // more; ReadParams still READS the stored value so scenes saved before the
  // move keep their fracture-only avoid region. Never assign this id again.
  EDGY_FRACT_AVOID          = 1082,

  EDGY_SEL_BUILDUP          = 1083, // buildup selection tag name
  // buildup module (spec docs/superpowers/specs/2026-08-06): additive
  // material in concave corners - bead, noses, corner piles
  EDGY_BUILD_COVERAGE       = 1084,
  EDGY_BUILD_WIDTH          = 1085,
  EDGY_BUILD_HEIGHT         = 1086,
  EDGY_BUILD_IRREG          = 1087,
  // 1088-1090 retired forever (buildup noses, removed 2026-08-06)
  EDGY_BUILD_CORNER_P       = 1091,
  EDGY_BUILD_CORNER_S       = 1092,
  EDGY_BUILD_BLEND          = 1093, // Ease: droplet smooth-union blend (noses + corner piles)
  // 1094-1099 reserved for future buildup knobs

  // 1100-1105 and group 2020 reserved: the parked rounding-module branch
  // uses them (see memory/branch); never reassign on main
  EDGY_CHIP_SCALE           = 1106,   // Chips tab: size+depth multiplier
  EDGY_CORNER_SCALE         = 1107,   // Corners tab
  EDGY_SURF_SCALE           = 1108,   // Surface tab
  EDGY_BUILD_SCALE          = 1109,   // Buildup tab

  EDGY_FRACT_DETAIL         = 1110,   // Fracture tab: spine sampling + spall tessellation resolution

  // per-level subdivide passes (spec 2026-08-07): area-weighted refinement
  // nucleation, own RNG stream seed+7002. The 1050-1075 stride is frozen
  // (static_assert in edgy_plugin.cpp), so these live outside it.
  EDGY_FRACT_L1_SUBDIV      = 1111,
  EDGY_FRACT_L2_SUBDIV      = 1112,
  EDGY_FRACT_L3_SUBDIV      = 1113,

  // Bundle: each selection can opt into ONE extra combined tag, so a single
  // material restriction addresses several damage kinds at once. The six
  // switches mirror the Selections tab order; 1120 names the combined tag.
  EDGY_SEL_BUNDLE_CHIPS     = 1114,
  EDGY_SEL_BUNDLE_CRACK1    = 1115,
  EDGY_SEL_BUNDLE_CRACK2    = 1116,
  EDGY_SEL_BUNDLE_CRACK3    = 1117,
  EDGY_SEL_BUNDLE_HOLES     = 1118,
  EDGY_SEL_BUNDLE_BUILDUP   = 1119,
  EDGY_SEL_BUNDLE           = 1120,
  // the UNDAMAGED base geometry: every polygon no cutter touched. Derived
  // from the damage tags on the result, so it needs no build support.
  EDGY_SEL_BASE             = 1121,
  EDGY_SEL_BUNDLE_BASE      = 1122,

  // Corners tab resolution knob, precedent Chips 1011 / Surface 1043 /
  // Fracture 1110. Corner craters used to ride the Chips-tab Detail.
  EDGY_CORNER_DETAIL        = 1123,

  // Global tab: one master multiplier ON TOP of every per-module Scale (and
  // the fracture Depth Multiplier). Multiplied into them in ReadParams, so it
  // needs no fingerprint entry of its own.
  EDGY_GLOBAL_SCALE         = 1124,

  // EDGE selections: the BOUNDARY of each damage class against everything
  // else (the outline of every chip/crater/crack), which is what an edge
  // selection is good for - bevel, edge weight, highlighting. Same six damage
  // classes as the polygon side, same bundle logic; base has none, since its
  // rim IS the union of all the others.
  EDGY_SELE_CHIPS           = 1125,
  EDGY_SELE_CRACK1          = 1126,
  EDGY_SELE_CRACK2          = 1127,
  EDGY_SELE_CRACK3          = 1128,
  EDGY_SELE_HOLES           = 1129,
  EDGY_SELE_BUILDUP         = 1130,
  EDGY_SELE_BUNDLE_CHIPS    = 1131,
  EDGY_SELE_BUNDLE_CRACK1   = 1132,
  EDGY_SELE_BUNDLE_CRACK2   = 1133,
  EDGY_SELE_BUNDLE_CRACK3   = 1134,
  EDGY_SELE_BUNDLE_HOLES    = 1135,
  EDGY_SELE_BUNDLE_BUILDUP  = 1136,
  EDGY_SELE_BUNDLE          = 1137,

  // Global > Mesh: SDS crease weights written into one Tsds tag, so a
  // Subdivision Surface keeps chosen edges crisp instead of melting them -
  // what a modelled support loop does, without adding a polygon. Two opposite
  // targets, usable together:
  //   RIM  - the damage outlines (chip/crater/crack boundary): sharp chip
  //          edges, everything else rounds off.
  //   BASE - the edges INTERIOR to the undamaged surface: the model keeps its
  //          modelled hard edges and the damage rounds into worn lips.
  // Deliberately NOT the naive complement of RIM: that would include the chip
  // floors' own triangulation and crease the mesh into facets.
  // Both derive from selections the result already carries, hence behind the
  // cache gate like the names and the bundle: no rebuild, no fingerprint
  // entry. Both 0 = no tag at all.
  EDGY_SDS_WEIGHT_RIM       = 1138,
  EDGY_SDS_WEIGHT_BASE      = 1139,
  // Built-in subdivision: the result is EMITTED wrapped in an Osds generator
  // (same "emit, do not reimplement" call as the parked rounding module's
  // Bevel deformer), so no separate SDS object is needed. 0 = plain polygon
  // object, exactly as before the feature.
  EDGY_SDS_SUBDIV           = 1140,

  // Manual buttons: one per AM tab, deep-linking into the shipped manual.
  // The manual itself is a plain module (edgy_manual_host.py), deliberately
  // NOT a .pyp, loaded through the PythonLibrary::Execute bridge; the
  // "EdgyManual" command (id 1069669) is a separate registration that only
  // puts the object and the command in one Extensions folder. Clicks arrive
  // through both ManualButtonMessage (MSG_DESCRIPTION_COMMAND) and
  // ManualButtonSetDParameter. Contiguous block - dispatch tests the
  // GLOBAL..CORNER range.
  EDGY_MANUAL_GLOBAL        = 1141,
  EDGY_MANUAL_CHIPS         = 1142,
  EDGY_MANUAL_SURFACE       = 1143,
  EDGY_MANUAL_BUILDUP       = 1144,
  EDGY_MANUAL_FRACTURE      = 1145,
  EDGY_MANUAL_CORNER        = 1146,

  // Fracture tab Scale, precedent 1106-1109: multiplies all three levels'
  // Width/Depth and chip Size/Depth together. Global Scale folds into THIS
  // (not into the Depth Multiplier anymore), so it finally reaches crack
  // width - the documented Global-Scale gap, closed 2026-08-08.
  EDGY_FRACT_SCALE          = 1147,

  // Buildup tab Detail, closing the "every damage tab has Scale + Detail as
  // its first two rows" convention (2026-08-08): scales the bead spine
  // sampling + cross-section fan, the pile sphere resolution and the Ease
  // level-set grid. Pure tessellation - the buildup RNG draws all happen
  // before any segment loop, so the layout never moves with it.
  EDGY_BUILD_DETAIL         = 1148,

  // Breaker module (docs/superpowers/specs/2026-08-08-breaker-module-design.md):
  // linked Edgy Breaker gizmos (id 1069670) subtracted from the child as a
  // pre-pass before edge detection - see BreakerSpec/EdgyParams::breakers in
  // edgy_core.h. NOTE: the design doc originally proposed 1148-1156 and group
  // 2026, but by the time this branch's base landed those were already taken
  // by the 2026-08-08 GUI consistency pass (EDGY_BUILD_DETAIL=1148,
  // EDGY_GROUP_SURF_SHAPE=2026); shifted here by the minimum needed to stay
  // append-only (the design doc's table is corrected to match).
  EDGY_BREAK_LIST           = 1149,   // InExclude list of linked Edgy Breaker objects
  EDGY_BREAK_ADD            = 1150,   // spawn-a-breaker button (Task 5)
  EDGY_BREAK_SCALE          = 1151,   // module Scale: multiplies the displacement amplitudes
  EDGY_BREAK_SURFDMG        = 1152,   // admit surface-damage craters onto break faces
  EDGY_BREAK_MANUAL         = 1153,   // Manual button; breaks the 1141-1146 contiguity on purpose

  // Breaker selections: slot 7 in both families, appended AFTER Base (slot 6)
  // - append-only, see the Selections tab note in cpp/CLAUDE.md.
  EDGY_SEL_BREAK            = 1154,
  EDGY_SEL_BREAK_BUNDLE     = 1155,
  EDGY_SELE_BREAK           = 1156,
  EDGY_SELE_BREAK_BUNDLE    = 1157,

  // Per-module Enable switches (2026-08-08): first row of each damage tab,
  // above its Scale row. Off zeroes that module's own amount/probability
  // field(s) in ReadParams before anything else reads them - already hashed
  // via those fields, so no fingerprint entry of their own. Default ON, so
  // scenes saved before this feature keep their look. Breaker gets none (an
  // empty Breakers list already is its off state).
  EDGY_CHIPS_ENABLE        = 1158,
  EDGY_SURF_ENABLE         = 1159,
  EDGY_BUILD_ENABLE        = 1160,
  EDGY_FRACT_ENABLE        = 1161,
  EDGY_CORNER_ENABLE       = 1162,

  // Break rim chips (2026-08-09): the damage is placed on the UNBROKEN mesh
  // now, so the break rim - which the Boolean itself cuts - is frayed by its
  // own pass on the result. Size/Depth are percentages of the Chips tab's
  // primary ranges, the Secondary convention. Amount 0 = off.
  EDGY_BREAK_RIM_AMOUNT    = 1163,
  EDGY_BREAK_RIM_SIZE      = 1164,
  EDGY_BREAK_RIM_DEPTH     = 1165,
  // ...and the module Enable for all of it, the per-module Enable convention
  // (1158-1162): off zeroes the pass's own fields in ReadParams, so ON is
  // byte-identical to the switch being absent and the settings survive a
  // round trip through off. Covers the break-face craters (1152) too - it is
  // one switch for every bit of damage the breaker's own pass produces.
  EDGY_BREAK_RIM_ENABLE    = 1166,

  // Master kill switch (Global tab, default off): folds into every module
  // Enable above AND drops the linked breakers, so the generator hands the
  // child mesh through untouched. Same contract as 1158-1162 - it only zeroes
  // values that are already hashed, so it needs no fingerprint entry.
  EDGY_ALL_OFF             = 1167,

  // Keep the child's UVs (Global > Mesh, default ON): off makes CToManifold
  // ignore the child's UV tag, so the whole numProp-5 path is skipped and the
  // result is byte-identical to before the UV passthrough. It costs real time
  // (+20% at 217k input polys, +28% at 1M - see cpp/CLAUDE.md), which is why
  // it is a switch at all. Same contract as 1158-1162: it only turns an
  // already-hashed input into its absent form, so no fingerprint entry.
  EDGY_KEEP_UVS            = 1168,

  // Input Optimize (Global > Optimize, default OFF): runs C4D's own
  // MCOMMAND_OPTIMIZE over the merged child before anything reads it, which
  // is what makes unwelded CAD imports usable - duplicate points read as an
  // open boundary and send the whole mesh down the passthrough path.
  EDGY_OPT_ENABLE          = 1169,
  EDGY_OPT_TOLERANCE       = 1170,

  // Rim Softness (2026-08-10, spec docs/superpowers/specs/2026-08-10-chip-
  // floor-design.md): the exponent on the chip floor's depth profile, applied
  // as e = 1 + 2*softness. 0% is a vertical wall at the rim (a sharp edge in
  // the silhouette), 100% grazes the surface tangentially. Above roughly 80%
  // the rim feathers out and the chip reads as a dent rather than a break -
  // deliberately not capped, the manual says so.
  // One per tab that owns a spall-shaped element, following the Detail/Noise
  // precedent that a tab's look knobs do not reach another tab's elements.
  // Elements with no slider of their own - surface-crater secondaries, break
  // rim chips - follow EDGY_CHIP_RIMSOFT.
  // Consumes no RNG, so 0% is byte-identical to the parameter being absent.
  EDGY_CHIP_RIMSOFT        = 1171,
  EDGY_CORNER_RIMSOFT      = 1172,
  EDGY_FRACT_RIMSOFT       = 1173,

  // Global Detail (Global tab, 10-400%, default 100%, 2026-08-10): one master
  // multiplier folded into all five per-module Details in ReadParams, exactly
  // the way EDGY_GLOBAL_SCALE (1124) folds into the five per-module Scales.
  // It inherits that construction whole: no fingerprint entry of its own,
  // because the effective product is what already gets hashed, and 100% is
  // byte-identical to the parameter being absent.
  // NO Detail knob in this plugin consumes RNG (see cpp/CLAUDE.md), so
  // lowering this moves no damage element - 25% while working and 100% for
  // the render is provably the same layout in a coarser mesh, which is the
  // whole reason the knob is safe to reach for.
  // Honest limit: the per-cutter segment counts have floors (CutterSegs uses
  // MaxI(6,...) and MaxI(8,...), craters MaxI(8,...)), so chips stop getting
  // cheaper below roughly 43% and craters below 31%.
  EDGY_GLOBAL_DETAIL       = 1174,

  // Interactive Delay (Global tab, milliseconds, 0 = off, default 250,
  // 2026-08-10): while a change keeps arriving IN THE ACTIVE VIEWPORT, serve
  // the cached master unchanged instead of rebuilding, and let the "Edgy
  // Scheduler" MessageData timer trigger the one real build once the user
  // stops. A drag frame then costs what a cache hit costs.
  // Pure behaviour, never geometry: deliberately absent from EdgyParams and
  // from the fingerprint, and read straight from the container in
  // GetVirtualObjects - it never reaches the kernel, so routing it through
  // ReadParams would only suggest that it might.
  EDGY_DEFER_MS            = 1175,

  // Damage Mask (Global tab, 2026-08-11, spec
  // docs/superpowers/specs/2026-08-11-field-weighting-design.md). ONE Field
  // list masking all five damage modules at once: it decides WHERE damage
  // lands, never where an element sits. Empty list = no mask, and then the
  // whole feature is byte-identical to it being absent - the two strengths,
  // the field's dirty state and the object matrix are hashed ONLY while it is
  // non-empty, which is why EDGY_RECIPE_VERSION did not move.
  EDGY_FIELD               = 1176,
  // How strongly the field decides WHETHER an element exists. 0 = keep all.
  // The keep/drop test consumes no RNG (a deterministic per-element hash), so
  // linking a field removes and shrinks elements without relocating any.
  EDGY_FIELD_AMOUNT        = 1177,
  // How strongly the field scales HOW BIG that element is. 0 = no size
  // change. Folded in before the minExtent floor, like every module Scale.
  EDGY_FIELD_SIZE          = 1178,

  EDGY_CLEAN_ENABLE        = 1179,
  EDGY_CLEAN_TOLERANCE     = 1180,

  // 1181-1183 retired forever (the three stateless Mild/Strong/Heavy BUTTONs
  // of 2026-08-14, replaced by the preset LIST below on 2026-08-26 - never
  // reuse). Retiring them is safe precisely because a BUTTON stores nothing:
  // no saved scene carries a value under those ids, so nothing can mis-read.

  // Global Avoid Selection (spec docs/superpowers/specs/2026-08-16): ONE
  // polygon-selection name on the child plus a per-module switch for who
  // honours it. Unlike the Damage Mask (1176-1178) this filters BEFORE a
  // module distributes, so the Amount that would have landed in the region
  // goes to the geometry outside it. Empty name = off, byte-identical.
  EDGY_AVOID_SEL           = 1184,
  EDGY_AVOID_CHIPS         = 1185,
  EDGY_AVOID_SURF          = 1186,
  EDGY_AVOID_BUILD         = 1187,
  EDGY_AVOID_FRACT         = 1188,
  EDGY_AVOID_CORNER        = 1189,

  // Carries the child's own polygon selections onto the result, so a material
  // restricted to one of them survives the generator (spec
  // 2026-08-18-keep-selections). Off is byte-identical to a child without
  // selections; on also forces the faceID stamp outside Keep mode.
  EDGY_KEEP_SEL            = 1190,

  // Fracture Guide Splines (Fracture tab, Options group): IN_EXCLUDE of
  // Ospline. Each linked, tick-enabled spline contributes one level-1 crack
  // per SEGMENT, following the drawn shape instead of growing at random. The
  // guided cracks are created before any nucleation and registered in the same
  // skeleton, so grown cracks end on them and levels 2/3 partition the islands
  // they create. An EMPTY list draws nothing from the RNG at all, which is why
  // this needed no EDGY_RECIPE_VERSION bump (spec
  // 2026-08-18-fracture-guide-splines).
  EDGY_FRACT_GUIDE         = 1191,
  // Tile Offset: the cells the crack network encloses are translated along
  // their own mean normal by a seeded fraction of their OWN shallowest
  // bounding crack depth, so a cracked flat surface stops reading as one
  // unbroken sheet. 0 makes the pass a no-op rather than a zero-length
  // translation, which is why this needed no EDGY_RECIPE_VERSION bump (spec
  // 2026-08-19-fracture-tile-offset).
  EDGY_FRACT_TILE_OFFSET   = 1192,
  EDGY_FRACT_TILE_SEED     = 1193,

  // User presets (spec docs/superpowers/specs/2026-08-26-user-presets-design).
  // The Global tab's Preset row: a LIST whose first three entries are the
  // built-in Mild/Strong/Heavy tables (edgy_presets.h) and whose rest are the
  // user's own .edgypreset files in the C4D preferences directory, plus the
  // three buttons that act on the selection. The list is a POINTER, never a
  // claim about the object's current state - selecting applies nothing, Load
  // does. Its CYCLE is declared empty in the .res and filled per redraw in
  // GetDDescription, which is what makes a saved preset appear without a
  // restart. None of the four is hashed: a preset writes ordinary parameter
  // values, and the cache invalidates through those the way any edit does.
  EDGY_PRESET_LIST         = 1194,
  EDGY_PRESET_LOAD         = 1195,
  EDGY_PRESET_SAVE         = 1196,
  EDGY_PRESET_DELETE       = 1197,

  EDGY_GROUP_DISTRIBUTION = 2000,
  EDGY_GROUP_CHIPS        = 2001,
  EDGY_GROUP_EDGES        = 2002,
  EDGY_GROUP_MESH         = 2003,
  EDGY_GROUP_SECONDARY    = 2004,
  EDGY_GROUP_CORNER       = 2005,
  EDGY_GROUP_DETAIL       = 2006,
  EDGY_GROUP_SURFACE      = 2008,
  EDGY_GROUP_CORNER_SEC   = 2009,
  EDGY_GROUP_SURFACE_SEC  = 2010,
  EDGY_GROUP_MAIN         = 2007,
  EDGY_GROUP_FRACTURE     = 2011,
  EDGY_GROUP_FRACT_L1     = 2012,
  EDGY_GROUP_FRACT_L2     = 2013,
  EDGY_GROUP_FRACT_L3     = 2014,
  EDGY_GROUP_FRACT_DISP   = 2015,
  EDGY_GROUP_SELECTIONS   = 2016,
  EDGY_GROUP_BUILDUP      = 2017,
  // 2018 retired forever (buildup noses group, removed 2026-08-06)
  EDGY_GROUP_BUILD_CORNER = 2019,
  // 2020 reserved (see the 1100-1105 note above)
  EDGY_GROUP_GLOBAL       = 2021,   // Mesh/Edges/Selections merged into one tab
  // 2022 retired forever (one-slider "Detail" group, dissolved 2026-08-08; the
  // Fracture Detail slider sits flat under Scale now, like every other tab's Detail)
  EDGY_GROUP_FRACT_OPTS   = 2023,   // Fracture tab: Depth Multiplier + Avoid Selection
  EDGY_GROUP_SEL_POLY     = 2024,   // Selections tab: polygon selections
  EDGY_GROUP_SEL_EDGE     = 2025,   // Selections tab: edge selections
  // Shape/Noise/Bead groups (2026-08-08 consistency pass round 3): every
  // damage tab groups its element extents under "Shape" and its
  // irregularity knobs under "Noise" (collapsed), mirroring the Chips tab
  EDGY_GROUP_SURF_SHAPE   = 2026,   // Surface: Size/Depth Min/Max
  EDGY_GROUP_SURF_NOISE   = 2027,   // Surface: Outline/Floor Noise
  EDGY_GROUP_CORNER_SHAPE = 2028,   // Corners: Size/Depth Min/Max
  EDGY_GROUP_BUILD_BEAD   = 2029,   // Buildup: Width/Height/Irregularity
  EDGY_GROUP_BREAK        = 2030,   // Breaker tab, LAST among Edgy's own tabs in res GROUP order (moved after Corners 2026-08-08, was after Fracture)
  EDGY_GROUP_BREAK_RIM    = 2031,   // Breaker tab: "Rim Chips" section (2026-08-09)
  EDGY_GROUP_OPTIMIZE     = 2032,   // Global tab: "Optimize" section (2026-08-09)
  EDGY_GROUP_FIELD        = 2033,   // Global tab: "Damage Mask" section (2026-08-11)
  EDGY_GROUP_CLEANUP      = 2034,   // Global tab: "Cleanup" section (2026-08-12)
  EDGY_GROUP_PRESETS      = 2035,   // Global tab: "Preset" section, first child (2026-08-14)
  EDGY_GROUP_AVOID        = 2036,   // Global tab: "Avoid" section (2026-08-16)
  EDGY_GROUP_FRACT_TILE   = 2037,   // Fracture tab: "Tile Offset" (2026-08-19)

  // cycle values for the axis On/Off switches (non-zero = on)
  EDGY_AXIS_OFF           = 0,
  EDGY_AXIS_ON            = 1,

  // cycle values for EDGY_TOPOLOGY
  EDGY_TOPO_TRIANGLES     = 0,
  EDGY_TOPO_QUADS         = 1,
  EDGY_TOPO_NGONS         = 2,
  EDGY_TOPO_KEEP          = 3,
};

#endif
