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

// Edgy core geometry (host-neutral).
//
// Detect exposed edges, group ridges, cut exemplar chips via a Manifold
// Boolean, classify the chip surface, optionally noise-displace it. The parity
// goldens in cpp/tests pin the behavior - same math, constants, and RNG call
// order.
//
// EdgyParams/BreakerSpec/CustomShape and the BuildWornCore/CoreResult seam
// carry the host-neutral EVec/EMat mesh types from edgy_types.h. This header
// itself stays a MIX, permanently: the `#if API_VERSION`/`namespace cinema`
// wrap just below is conditional (EDGY_NS_MACRO_BEGIN/END, gated on
// EDGY_STANDALONE) so the core-standalone build compiles this header without
// c4d.h at all; a C4D build still expands the wrap to `namespace cinema
// { ... }` and needs c4d.h, which is why this file keeps its include-check
// exemption in check_core_neutral.py. A handful of small bridge declarations
// (EM(), BreakerCustomShape, EffectiveBreakerMode, ReadBreakerSpec) are parked
// here on purpose so edgy_plugin.cpp/edgy_breaker.cpp can call them without an
// extra include; the exemption allowlists exactly those lines, while the other
// host-neutral core units (edgy_core.cpp, edgy_fracture.cpp, edgy_internal.h,
// edgy_types.h, edgy_host.h, edgy_adjacency.h, edgy_bvh.h, edgy_noise.h,
// py_random.h) are held to full neutrality and the C4D-facing adapter files
// are correctly not checked at all.
// edgy_types.h brings the manifold-before-c4d.h include ordering with it
// (windows.h's min/max macros break Manifold's headers if c4d.h lands first),
// so it goes first here too.
#pragma once

#include "edgy_types.h"
#include "edgy_host.h"   // EdgyHost, IFieldMask, EdgyParallelFor (host-neutral)
#ifndef EDGY_STANDALONE
#include "c4d.h"
#endif

#include <memory>
#include <string>
#include <vector>

// The classic-API namespace wrap, macro-ized so a standalone build can
// compile the core without c4d.h (EDGY_STANDALONE is defined ONLY by
// cpp/core_standalone/ - no C4D build ever sets it).
// The macro name MUST contain "MACRO" (or be MAXON_-prefixed): the 2024/2025
// ProjectTool pipeline's source processor (cpp/sdk/{Gen}/frameworks/settings/
// sourceprocessor/, a static parser separate from the real compiler) does NOT
// expand user #define macros at their use site - it needs either the literal
// `namespace cinema {` text or an identifier matching its own "skip a macro
// usage" convention. A bare EDGY_NS_BEGIN/END breaks the 2024/2025 build with
// "Unexpected end of file".
#ifdef EDGY_STANDALONE
    #define EDGY_NS_MACRO_BEGIN
    #define EDGY_NS_MACRO_END
#elif API_VERSION >= 2024900
    #define EDGY_NS_MACRO_BEGIN namespace cinema {
    #define EDGY_NS_MACRO_END }
#else
    #define EDGY_NS_MACRO_BEGIN
    #define EDGY_NS_MACRO_END
#endif

// Scalar type shims for standalone builds (EDGY_STANDALONE only; C4D builds
// rely on the C4D SDK's built-in typedefs and NOTOK / LIMIT). Preprocessed
// away entirely when building for C4D, which keeps the plugin byte-identical.
#ifdef EDGY_STANDALONE
#include <cstdint>
#include <cmath>
#include <limits>
using Int32 = int32_t;  using UInt32 = uint32_t;
using Int64 = int64_t;  using UInt64 = uint64_t;
using Float = double;   using Bool  = bool;
static constexpr Int32 NOTOK = -1;
template <typename T> struct LIMIT {
    static constexpr T MAX = std::numeric_limits<T>::max();
    static constexpr T MIN = std::numeric_limits<T>::lowest();
};
// The four scalar math helpers the core still names, transcribed from the SDK
// bodies they stand in for (apibasemath.h Abs/Clamp01, ge_sys_math.h FMin/FMax)
// so the standalone build computes what the C4D build computes. Only Float
// overloads: those are the only ones the core's call sites use.
// Both comparisons are `a < b`, matching the SDK term for term rather than the
// intuitive `a > b` for FMax: the two differ on NaN and on -0.0/+0.0, and
// CloseSheet's bbox loops accumulate through FMax where a near-singular
// transform can produce exactly those.
inline Float Abs(Float v)          { return std::fabs(v); }
inline Float FMin(Float a, Float b) { return a < b ? a : b; }
inline Float FMax(Float a, Float b) { return a < b ? b : a; }
inline Float Clamp01(Float a)      { const Float t = a < 0.0 ? 0.0 : a; return t > 1.0 ? 1.0 : t; }
#endif

// Starting with the 2025 SDK (API_VERSION 2024900; 2024 is 2024500, so this
// is NOT the ">= 2025000" the version number would suggest - verified against
// operatingsystem.h of each SDK), the classic API (Int32, BaseObject,
// ObjectData, ...) moved into namespace cinema; 2024 keeps it global.
// Wrapping the whole file mirrors the SDK's own migration example
// (example.main) and keeps this header a 1:1 declaration set across
// generations.
EDGY_NS_MACRO_BEGIN

// The C4D Matrix -> EMat bridge, needed by every PRODUCER of BreakerSpec.rel/
// EdgyHostParams.fieldMg (edgy_plugin.cpp, edgy_breaker.cpp). The core never
// converts back: the one general affine inverse it needs (CloseSheet) is
// InverseAffine (edgy_types.h), a line-by-line transcription of the SDK's own
// operator validated against the matrix goldens.
// MulPoint/SameEMat live in edgy_types.h; they never needed c4d.h.
#ifndef EDGY_STANDALONE
inline EMat EM(const Matrix& mat)
{
	// parameter deliberately not named `m` - it would shadow the file-scope
	// `namespace m = manifold;` alias the m::vec3 calls below need
	return EMat(m::vec3(mat.sqmat.v1.x, mat.sqmat.v1.y, mat.sqmat.v1.z),
		m::vec3(mat.sqmat.v2.x, mat.sqmat.v2.y, mat.sqmat.v2.z),
		m::vec3(mat.sqmat.v3.x, mat.sqmat.v3.y, mat.sqmat.v3.z),
		m::vec3(mat.off.x, mat.off.y, mat.off.z));
}
#endif

// Nameable selections, in Selections-tab order: 0 chips, 1-3 cracks L1-L3,
// 4 holes, 5 buildup, 6 base, 7 break. APPEND-ONLY (see the Selections tab
// note in cpp/CLAUDE.md): the slot index is stamped into stored masters, so
// base must stay 6. Slots 0-5 and 7 are DAMAGE and come out of the build;
// slot 6 is derived from them afterwards and is therefore never stamped.
constexpr Int32 EDGY_SEL_COUNT = 8;
// The EDGE selections cover the same DAMAGE slots and stop there: the base's
// rim is by definition the union of all of them, so a base entry would only
// duplicate the other seven.
constexpr Int32 EDGY_SELE_COUNT = 7;

// A breaker's CHILD hierarchy resolved to a triangle soup in breaker-local
// space. Baked by EdgyBreaker::GetVirtualObjects through
// GetAndCheckHierarchyClone + MergePolys - the same sanctioned path Edgy uses
// for its own child - and read by Edgy through BreakerCustomShape(), never
// through the breaker's cache. That is what keeps the module's standing
// "by parameters, never by cache" rule intact for an arbitrary mesh.
struct CustomShape
{
	std::vector<EVec> pts;
	std::vector<Int32>  tris;   // 3 indices per triangle
	// Largest bounding-box extent: the reference size the three noise heights
	// are fractions of. Matches what the other modes use - Plane's
	// max(length, width) and Sphere's 2 * radius are each their own solid's
	// largest extent too.
	Float  size = 0.0;
	// Over pts and tris only. SameBreaker and the fingerprint compare THIS, so
	// neither has to walk the mesh.
	UInt64 hash = 0;
};

// The baked child shape of an Edgy Breaker, or nullptr if it has none (defined
// in edgy_breaker.cpp). This is how Edgy reaches the bake WITHOUT touching the
// breaker's cache - a render-hidden gizmo can have no cache in the render
// document, which is the exact trap the module's "by parameters only" rule
// exists to avoid. Declared HERE rather than in edgy_internal.h because
// edgy_plugin.cpp calls it and must stay free of Manifold types.
#ifndef EDGY_STANDALONE
const CustomShape* BreakerCustomShape(BaseObject* br);

// The mode a breaker actually cuts in. A CHILD means Custom, whatever the
// cycle stores: dropping a Sweep under a breaker should not need a trip to
// the dropdown. DERIVED rather than written, so no container write happens
// from GetVirtualObjects, removing the child restores whatever Plane or
// Sphere setup was there, and there is neither an undo entry nor a two-pass
// convergence.
Int32 EffectiveBreakerMode(const BaseObject* br);
#endif

// One linked Edgy Breaker, resolved from its parameters (never its cache).
// All heights/amps are FRACTIONS of the breaker size L; rel is the breaker
// matrix expressed in the Edgy generator's space.

struct BreakerSpec
{
	Int32  mode       = 0;       // 0 = Plane, 1 = Sphere, 2 = Strip, 3 = Custom (BREAKER_MODE_*)
	Bool   flip       = false;   // Plane only: remove the -Y side instead of +Y
	Int32  seed       = 12345;
	Float  length     = 120.0;   // plane footprint X (cm)
	Float  width      = 120.0;   // plane footprint Z (cm)
	Float  radius     = 50.0;    // sphere radius (cm)
	// Strip mode only: the MEAN distance between the two break faces. The two
	// faces carry independent noise (same controls, second salt), so the real
	// gap varies and can close entirely on a thin strip - deliberate, it is
	// what makes a strip read as broken rather than sawn.
	Float  thickness  = 10.0;
	Float  resolution = 1.0;     // 0.25..4, grid density multiplier
	Float  strength   = 1.0;     // master amplitude over all layers
	Float  macroH     = 0.08;    // fractions of L (scale invariance)
	Float  turbH      = 0.07;
	Float  fineH      = 0.03;
	Float  noiseScale = 1.0;     // multiplies all wavelengths
	Float  rimAmp     = 0.13;    // plane only
	Float  rimScale   = 1.0;     // plane only
	// generator-space placement. Explicit identity default: C4D's Matrix()
	// defaults to identity, and edgy_breaker.cpp's own preview code relies on
	// "spec.rel stays identity" for a default-constructed BreakerSpec -
	// m::mat3x4's own default ctor is the ZERO matrix, which would collapse
	// every preview to the origin.
	EMat   rel = EMat(m::la::identity);
	// Custom mode only: the breaker's baked child. Shared rather than copied -
	// a spec is copied per frame and per cutter-cache slot, and the shape can
	// be hundreds of thousands of points. Owned by the breaker's NodeData; the
	// spec holds a NON-OWNING alias, valid for the duration of one build.
	std::shared_ptr<const CustomShape> custom;
	UInt64 customHash = 0;
};

#ifndef EDGY_STANDALONE
// The ONE place a breaker's own container is read into a BreakerSpec (defined
// in edgy_breaker.cpp). `mode` is passed in because it is EFFECTIVE
// (EffectiveBreakerMode), not stored. The Edgy-side scale fold (strength *
// breakScale, which carries the Global Scale) is the CUT's business and
// applied by that caller: the preview runs inside the breaker, which has no
// owner to read a scale from, and therefore previews at 100%. `rel` stays
// identity - the placement is the caller's too.
BreakerSpec ReadBreakerSpec(const BaseContainer* bc, Int32 mode);
#endif

// The parameter block handed to the core: ONLY what the core reads. Percent
// fields are stored 0..1 (read straight, no /100); thresholdDeg is degrees.
// Every scale multiplier is already folded into the ranges here; the host's
// own bookkeeping (selection labels, the Optimize/Cleanup/Keep-UVs switches,
// the SDS block, the Field plumbing, the per-module Scale values themselves)
// lives in EdgyHostParams (edgy_adapter.h) and never crosses the seam.
//
// EdgyGenerator::ReadParams (edgy_plugin.cpp) overwrites every one of these
// fields before a build runs, so the in-struct defaults below matter only to
// a caller that skips ReadParams (the nanobind module's raw struct default,
// a test that builds EdgyParams by hand). Two of them are deliberately NOT
// the product default: sizeMin/sizeMax/depthMin/depthMax and topology are
// the frozen v1 reference values `_edgy_test_util.V1_BASE` pins (ids
// 1001-1004, 1018) - changing them would re-baseline every c4dpy golden.
// breakRimAmount is a separate legacy value with nothing pinning it; kept as
// is rather than "cleaned up" against the refactor-must-not-move-a-golden
// rule. check_params_sync.py's default-value sweep knows both and asserts
// every OTHER direct read-through field agrees with its kEdgyDefaults row.
struct EdgyParams
{
	Int32 amount        = 120;    // total chip count, distributed across edges by length
	Float sizeMin       = 6.0;    // chip half-extent range along the edge (scene units)
	Float sizeMax       = 11.0;
	Float depthMin      = 4.0;    // bite depth range into the corner
	Float depthMax      = 8.0;
	// Rim Softness (id 1171): 0..1, the exponent on the chip floor's depth
	// profile as e = 1 + 2*rimSoft. 0 is a vertical wall at the rim, 1 grazes
	// the surface tangentially. Consumes no RNG, so 0 is byte-identical to the
	// parameter being absent. One per tab that owns a spall-shaped element (see
	// cornerRimSoft / fractRimSoft); elements without one - surface-crater
	// secondaries, break rim chips - follow this value.
	Float chipRimSoft   = 0.0;
	Float offset        = 0.0;    // 0..1 -> uniform slide of ALL chips along their edge
	Float randomOffset  = 0.5;    // 0..1 -> how far each chip jitters off even spacing
	Float detail        = 1.0;    // cutter tessellation scale (1.0 = default look)
	Float noiseStrength = 0.0;    // displacement height on chip interiors (0 = off)
	Float noiseScale    = 8.0;    // noise feature size (scene units)
	Int32 seed          = 5;
	Float thresholdDeg  = 60.0;
	// Per-axis edge switches (ids 1014-1016): a chain is classified by its
	// length-weighted dominant local direction and skipped when that axis is
	// off. All three on == v1 behavior (parity preserved).
	Bool  axisX         = true;
	Bool  axisY         = true;
	Bool  axisZ         = true;
	// Secondary chips (ids 1019-1021): micro-chips along the PRIMARY chip rims,
	// cut in a second pass. secAmount == 0 (default) disables the pass entirely,
	// so v1 parity stays untouched. Configured PER ELEMENT: edge chips, corner
	// craters and surface craters each carry their own Amount/Size/Depth. Sizes
	// are relative to that element's OWN primary size and depth.
	Int32 secAmount     = 0;      // secondary chips PER primary rim loop (0 = off)
	Float secSize       = 0.5;    // size factor relative to the primary chips
	Float secDepth      = 0.15;   // depth factor relative to the primary chips
	// Corner damage (ids 1022-1027): at a vertex where >= cornerMinEdges convex
	// exposed edges meet (and no concave one), a single large spall crater
	// removes the whole corner. cornerProb == 0 (default) skips the pass
	// entirely, so v1 parity stays untouched.
	Float cornerProb     = 0.0;   // 0..1 chance per corner (0 = off)
	Int32 cornerMinEdges = 3;
	Float cornerSizeMin  = 6.0;   // crater half-extent range (scene units)
	Float cornerSizeMax  = 12.0;
	Float cornerDepthMin = 3.0;   // bite depth range along the corner diagonal
	Float cornerDepthMax = 6.0;
	Float cornerRimSoft  = 0.0;   // Rim Softness (id 1172), see chipRimSoft above
	// Crater tessellation (id 1123), independent of the chip `detail` above -
	// a corner crater is one big bite, not an edge chip, so it gets its own
	// resolution.
	Float cornerDetail   = 1.0;
	Int32 cornerSecAmount = 0;    // secondary chips on the corner crater rims
	Float cornerSecSize   = 0.5;
	Float cornerSecDepth  = 0.15;
	// Normalize chip scale + stretch (ids 1028-1030): normEnable caps PRIMARY
	// chip size and depth at normMaxSize * local material thickness (one ray
	// cast into the mesh per chip); stretch elongates PRIMARY chips along the
	// edge tangent. Both default-neutral, so v1 parity stays untouched.
	Bool  normEnable  = false;
	Float normMaxSize = 0.3;    // cap = this fraction of local thickness (0..1)
	Float stretch     = 1.0;    // along-edge elongation factor (1.0 = 100% = neutral)
	// Surface damage (ids 1036-1040): craters on the FLAT areas, area-weighted
	// over the whole mesh, cut from a round ellipsoid bowl rather than the edge
	// chips' prism-and-dome shape. Its own RNG stream, so switching it on never
	// moves an edge chip. 0 = off.
	Int32 surfAmount   = 0;
	Float surfSizeMin  = 3.0;
	Float surfSizeMax  = 9.0;
	Float surfDepthMin = 0.3;
	Float surfDepthMax = 1.5;
	// Two independent noise knobs for the surface craters, both 0 = off and
	// both amplitude-only (the offsets are drawn either way, so neither moves
	// a crater): surfNoise wobbles the OUTLINE, surfNoiseIn dents the FLOOR.
	// The floor one fades out toward the rim, so they never fight.
	// The Chips tab's noiseStrength deliberately does NOT reach craters - they
	// carry a stamped original id and are skipped by ApplyNoise.
	Float surfNoise    = 1.0;
	Float surfNoiseIn  = 0.4;
	// Crater tessellation, independent of the chip `detail` above: craters are
	// larger and smoother, so they need their own resolution.
	Float surfDetail   = 1.0;
	Int32 surfSecAmount = 0;      // secondary chips on the surface crater rims
	Float surfSecSize   = 0.5;
	Float surfSecDepth  = 0.15;
	// Fracture module (ids 1050-1075): three-level concrete crack networks.
	// Level 1 cuts the main cracks, level 2 breaks the level-1 islands, level 3
	// breaks the level-2 islands - each with its own amount (EXACT crack count),
	// width, depth, corner bias (cluster nucleation at the previous level's
	// junction corners; level 1 uses object corners) and optional spall chips
	// fraying that level's crack edges. amount == 0 per level disables it; all
	// three 0 = module off, v1 parity untouched.
	struct FractLevel
	{
		Int32 amount     = 0;      // EXACT crack count (0 = level off)
		Float width      = 2.0;    // slot width at the surface (scene units)
		Float depth      = 6.0;    // slot depth (scene units)
		Float bias       = 0.0;    // 0..1 corner-bias share
		Bool  chips      = true;   // spall chips on this level's crack edges
		Float chipAmount = 4.0;    // spall EVENTS per 100 units of crack length
		Float chipSize   = 2.5;    // chip half-size (scene units)
		Float chipDepth  = 1.0;    // chip depth (scene units)
		// Subdivide (ids 1111-1113): k additional refinement passes after this
		// level's normal cracks are done, each aiming to double the level's own
		// crack count. 0 = off. Lives OUTSIDE the frozen 8-id stride above
		// (static_assert in edgy_plugin.cpp).
		Int32 subdiv = 0;
	};
	// the SHIPPED per-level defaults live in edgy_plugin.cpp's FR_DEF_*
	// tables (level 2/3 differ from these level-1 values); these members are
	// always overwritten by ReadParams
	FractLevel fract[3];
	// crack-line displacement, global across the levels: strength scales the
	// micro relief amplitude AND the walk jitter, scale the relief wavelengths
	Float fractDispStrength = 1.0;
	Float fractDispScale    = 1.0;
	// Fracture tessellation (id 1110), independent of the Chips tab's `detail`
	// above: scales the final-spine cross-section density (more/fewer cutter
	// segments per crack) and the spall chip dome/outline segment counts.
	// 1.0 = the fixed default resolution.
	Float fractDetail       = 1.0;
	// Scale multiplier (id 1147), see chipScale (edgy_adapter.h). Applies to
	// every level's width/depth AND chip size/depth; Global Scale folds into
	// THIS, not into fractDepthMult, so it scales the whole module exactly once.
	// Rim Softness (id 1173), see chipRimSoft above. One value for all three
	// levels' spall chips, beside the Depth Multiplier - both are cross-level
	// modifiers, not per-level shape.
	Float fractRimSoft      = 0.0;
	// global depth multiplier across ALL fracture levels (crack slots only;
	// the per-level chip depths stay independent)
	Float fractDepthMult    = 1.0;
	// Tile Offset (ids 1192/1193). The cells the crack network encloses are
	// translated along their own mean normal by
	//   uniform(-1, +1) * fractTileOffset * (that tile's SHALLOWEST bounding
	//   crack depth * fractDepthMult)
	// so the reference is per TILE and never one global number: a tile can then
	// not sink deeper than the groove it sits in, which is the one way this
	// feature can produce geometry that is simply wrong. A component no crack
	// bounds at all - the untouched back of a solid - has no reference depth
	// and therefore does not move. 0 is a no-op rather than a zero-length
	// translation, which is why this feature needed no EDGY_RECIPE_VERSION
	// bump of its own.
	Float fractTileOffset   = 0.0;
	Int32 fractTileSeed     = 0;
	// Buildup module (ids 1084-1092): ADDITIVE material in concave corners,
	// unioned after every subtract. Coverage 0 disables the bead; corner piles
	// have their own probability switch. All default off = byte-neutral to the
	// v1 golden. The removed noses element's ids 1088-1090 stay RETIRED.
	Float buildCoverage   = 0.0;   // 0..1 share of concave chains with a bead
	Float buildWidth      = 3.0;
	Float buildHeight     = 0.4;
	Float buildIrreg      = 2.33;  // modulation amplitude scale (percent as 0..x)
	Float buildCornerProb = 0.0;   // 0..1 chance per concave-chain junction
	Float buildCornerSize = 3.0;
	// Scale multiplier (id 1109), see chipScale (edgy_adapter.h). Applies to
	// buildWidth/buildHeight/buildCornerSize; NOT buildIrreg (an amplitude, not
	// an extent).
	// Detail (id 1148): tessellation of the buildup solids - bead spine step +
	// cross-section fan, pile sphere segments, Ease SDF grid. Unlike the other
	// Detail knobs it never moves the layout: every buildup RNG draw happens
	// before the segment loops. 1.0 = byte-identical.
	Float buildDetail     = 1.0;
	// Ease (id 1093): 0..2 droplet smooth-union blend for noses + corner piles.
	// 0 = the hard-union OrganicCutter path, which is what pre-feature scenes
	// read, so old looks are preserved.
	Float buildBlend      = 0.0;
	// Output topology (id 1018): 0 = raw Boolean triangles, 1 = coplanar
	// triangles merged back into quads via polygon-normal coplanarity test,
	// 2 = quads plus an N-gon overlay per merged region, 3 = input topology
	// restored on untouched polygons (Keep mode, default). Chips and all damage
	// always stay raw triangles in all modes.
	Int32 topology    = 0;
	// Ask for the base map (id 1190): CoreResult::basePolyOf, per result polygon
	// the index of the INPUT polygon it came from. Also forces the faceID stamp
	// when `topology` alone would not - Keep already stamps, the other three
	// modes do not. Host-neutral name on purpose: C4D turns the map into
	// selection tags, Blender into material indices, and the core knows about
	// neither concept.
	Bool  baseMap     = false;
	// Damage mask: IFieldMask (edgy_host.h), not a concrete host mask - the
	// core queries it through the host-neutral interface only, and it stays
	// nullptr whenever no field is linked so the untouched path costs nothing.
	const IFieldMask* mask = nullptr;
	// Breaker module: the linked Edgy Breaker gizmos resolved to specs by the
	// host (the list needs the document); strength already carries the
	// Breaker Scale and the Global Scale.
	std::vector<BreakerSpec> breakers;
	Bool  breakSurfDmg = false;
	// Break rim chips (ids 1163-1165). The break rim does not exist before the
	// Boolean - the damage is placed on the UNBROKEN mesh - so the rim gets its
	// own pass on the RESULT, sharing the machinery that already frays freshly
	// cut rims (RunSecondaryPass). Size and Depth are percentages of the Chips
	// tab's primary ranges, like the secondary chips. Amount is a TOTAL across
	// all break rims, distributed by arc length exactly like the Chips tab's own
	// Amount - unlike the secondary chips, which ARE per rim loop (the break rim
	// fragments into a count the user cannot predict; edgy_core.cpp's
	// cp.amountPerChain = cls != kBreakRimSlot is where this is decided).
	// 0 = off.
	Int32 breakRimAmount = 40;
	Float breakRimSize   = 1.0;
	Float breakRimDepth  = 1.0;
	// Global Avoid Selection (ids 1185-1189). WHICH region is host-resolved
	// (CoreInput::avoidPoly, one bool per input polygon); these say who honours
	// it. Every module applies its filter BEFORE its first RNG draw, so all
	// five on with no region, or all five off, is byte-identical to absent.
	Bool  avoidChips  = true;
	Bool  avoidSurf   = true;
	Bool  avoidBuild  = true;
	Bool  avoidFract  = true;
	Bool  avoidCorner = true;
};

// Written into every damage selection tag's OWN container: which Selections
// tab slot it belongs to.
// This is what lets a cached master be RENAMED on the way out instead of
// rebuilt when a name changes - once the names are out of the fingerprint,
// the name can no longer serve as the tag's identity. The plugin id doubles
// as the container id, so no C4D tag parameter can collide with it.
constexpr Int32 EDGY_SEL_SLOT_ID = 1069343;

// Second-level, IN-MEMORY cache of the PLACED damage cutters, owned by the
// generator instance and handed to BuildWornCore with the fingerprint of
// everything the PLACEMENT depends on (the full fingerprint minus every
// breaker input). Match = detection, ridge grouping and placement are skipped
// entirely, which is what makes dragging a breaker cheap: the breakers are not
// an input to the damage layout, only another cutter in the same Boolean batch.
// NOT carried by CopyTo: it holds live Manifold handles and a clone honestly
// rebuilding once is the correct trade.
// Opaque here because Manifold types must not leak out of edgy_core.cpp.
class EdgyDamageCache;
EdgyDamageCache* DamageCacheAlloc();
void DamageCacheFree(EdgyDamageCache*& cache);

// The DAMAGED MESH half of that cache IS persisted: without it the first
// breaker move of every session pays the whole damage pipeline again. Only the
// mesh, its base id and the cutter id -> class table travel; the cutter SOLIDS
// do not, since a served mesh never needs them (they are only the operands of
// the subtract that produced it). A restored entry therefore carries ids
// without geometry, which is why everything downstream counts `cutterId`,
// never `cutters`. A failed or implausible read degrades silently: the cache
// stays empty and costs one honest rebuild.
//
// The core owns the FORMAT and hands the host a byte buffer; the host only has
// to store a length and those bytes. An empty buffer means "nothing to store",
// which is every scene without a linked breaker. Deserialize returns false on
// any implausibility and leaves the cache empty - see the format notes at the
// definitions in edgy_core.cpp.
std::vector<uint8_t> DamageCacheSerialize(const EdgyDamageCache* cache);
Bool DamageCacheDeserialize(EdgyDamageCache* cache, const uint8_t* data, size_t len);

// --- the neutral seam --------------------------------------------------------
// Everything the host has to hand the core about the input mesh. It is a
// parameter bundle, not an abstraction: `view` and `box` are TWO views of the
// SAME merged child - the arrays the detection/placement passes walk, and the
// Manifold the Boolean starts from. They are not derivable from one another
// here: `box` also carries the child's UV channels and (in Keep mode) the
// per-triangle input polygon index, both of which only the host can read, and
// rebuilding a MeshView out of a MeshGL would copy a million points for
// nothing.
struct CoreInput
{
	MeshView view = MeshView{ nullptr, 0, nullptr, 0 };
	// the same mesh as a Manifold, its single run stamped with `baseId`
	const m::Manifold* box = nullptr;
	Int32 baseId = 0;
	// The host's OWN bounding box, verbatim - midpoint and half-extent, not
	// min/max. C4D derives min/max from these two by subtraction, and the break
	// skirt's cap position lands in emitted vertices, so recomputing them from
	// the points here would agree to within an ULP and not bit-exactly.
	EVec bbMp = EVec(0.0);
	EVec bbRad = EVec(0.0);
	// Avoid Selection, resolved against the host's own mesh (a C4D polygon-
	// selection tag by name). nullptr = no selection, same as an empty
	// EdgyHostParams::avoidSel. Host-resolved like EdgyParams::mask, for the
	// same reason: only the host can look it up. WHICH modules read it is the
	// five EdgyParams::avoid* switches.
	const std::vector<bool>* avoidPoly = nullptr;
	// Fracture Guide Splines: one polyline per spline SEGMENT, in the same
	// space as `view`. Host-resolved like avoidPoly, for the same reason.
	// nullptr or empty = the fracture module places only grown cracks and
	// makes no extra RNG draw.
	const std::vector<std::vector<EVec>>* guideSplines = nullptr;
};

// The ONE input-mesh builder both hosts use. Polygons in, quads and all
// (`abcd` stride 4, c == d marks a triangle; `xyz` stride 3), a float32 MeshGL
// out: one run stamped `originalId`, and - when `stampFaceIds` - faceID = the
// ORIGINAL polygon index on both halves of a quad, which is what BuildTopology's
// Keep mode pairs them back by. `uvs` nullptr = no UV branch (numProp 3,
// byte-identical to the no-UV path); else 8 doubles per polygon (a.u,a.v,b.u,
// b.v,c.u,c.v,d.u,d.v) and the numProp-5 branch: one property vert per distinct
// (point, u, v) - C4D stores UVs per polygon CORNER, Manifold per vertex, so a
// UV seam is the same point present more than once - and mergeFromVert/
// mergeToVert built from the POINT index rather than recovered by
// MeshGL::Merge() (a best-effort float comparison with no manifold guarantee).
// The seam split is bigger than "UV seams": a cutter stays at numProp 3 while
// the base carries u/v, so every damage rim vertex is split too, which is why
// everything that reads the result as topology goes through BuildWeldSlots.
m::Manifold BuildInputManifold(const double* xyz, size_t nv, const int32_t* abcd, size_t np,
	uint32_t originalId, bool stampFaceIds, const double* uvs);

// The core's answer: a finished mesh in host-neutral form, plus the polygon
// index lists the host turns into its own selection tags. The field list is
// exactly what the C4D emitter consumes - nothing here exists for a hypothetical
// second host.
struct CoreResult
{
	// Input was not a closed manifold, or nothing was cut: the host hands back
	// its input unchanged. `polys` empty with passthrough FALSE is the other
	// honest outcome - the damage consumed the whole solid (see BuildWornCore).
	Bool passthrough = false;
	// Final welded points and the polygons indexing them. A polygon is a
	// triangle when c == d, same convention as CPolygon. Noise displacement is
	// already applied to `points`.
	std::vector<EVec>     points;
	std::vector<EdgyPoly> polys;
	// UV passthrough. `propCorner` holds 4 MeshGL property verts per polygon
	// (NOTOK for a triangle's unused fourth) and `mesh` is what they index - its
	// vertProperties carry u/v in channels 3 and 4. Both empty / numProp 3 when
	// the child brought no UVs, which is what keeps the no-UV path
	// byte-identical. `mesh` is kept rather than resolved into a flat UV array
	// because resolving it would copy 8 doubles per polygon for nothing; note its
	// POSITIONS are pre-noise and `points` is authoritative.
	m::MeshGL mesh;
	std::vector<Int32> propCorner;
	// Per result polygon, the index of the INPUT polygon it came from, or NOTOK
	// for anything a cutter produced (chip walls, crater floors, crack flanks,
	// break faces) and for a polygon merged across two different inputs. Empty
	// unless EdgyParams::baseMap asked for it. Host-neutral: C4D turns the map
	// into polygon selection tags, Blender into material indices.
	std::vector<Int32> basePolyOf;
	// Damage polygons per Selections slot (edgy_core.h's EDGY_SEL_COUNT order):
	// 0 chips, 1-3 cracks, 4 holes, 5 buildup, 7 break. Slot 6 (base) is derived
	// by the host after its cache gate and never appears here.
	std::vector<Int32> chipPolys;
	std::vector<Int32> crackPolys[3];
	std::vector<Int32> holePolys;
	std::vector<Int32> buildPolys;
	std::vector<Int32> breakPolys;
};

// Cut worn-edge chips into `in` and return the damaged mesh. Host-neutral: no
// C4D type appears in the signature and no C4D symbol at all in the
// implementation - `edgy_noise.h` is the core's own Perlin, and
// build_core_standalone.ps1 compiles this file with no SDK on the include path.
// `host` is a separate argument rather than an EdgyParams member: EdgyParams is
// the recipe, host is WHO is asking.
CoreResult BuildWornCore(const CoreInput& in, const EdgyParams& params,
	const EdgyHost& host, EdgyDamageCache* cache = nullptr,
	UInt64 cacheFingerprint = 0);

// Edgy Breaker registration (defined in edgy_breaker.cpp) - called once from
// PluginStart, right after the Edgy object itself. A C4D plugin-registration
// entry point, not part of the neutral surface, so it stays behind the same
// bridge guard as the other C4D-only declarations in this file.
#ifndef EDGY_STANDALONE
Bool RegisterEdgyBreaker();
#endif

EDGY_NS_MACRO_END
