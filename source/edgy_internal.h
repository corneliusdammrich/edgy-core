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

// Internals shared between edgy_core.cpp and edgy_fracture.cpp. Everything
// here lives in namespace edgy (inside the cinema wrap on 2025+); the two .cpp
// files pull it in with a using-directive. NOT part of the public API -
// edgy_core.h stays the C4D-only interface.
//
// Manifold first: c4d.h pulls in windows.h, whose min/max macros break
// manifold's headers if they land after it.
#pragma once

#include "edgy_types.h"  // EdgyPoly/EVec/EMat - also brings manifold/common.h first
#include "edgy_host.h"   // EdgyHost - PlaceFracture takes one
#include "manifold/manifold.h"

#include "edgy_core.h"   // brings in c4d.h + EdgyParams
#include "py_random.h"

#include <vector>
#include <map>
#include <string>
#include <utility>
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace m = manifold;

EDGY_NS_MACRO_BEGIN

namespace edgy {

// --- fixed constants ---------------------------------------------------------
constexpr double FLAT_EPS    = 0.001;
constexpr double MARGIN      = 5.0;
constexpr double TILT_DEG    = 6.0;
constexpr int    DOME_SEG    = 14;   // sphere segments for the concave floor
constexpr int    OUTLINE_N   = 16;   // points around the chip opening
constexpr int    SURF_SEG    = 26;   // sphere segments for the organic surface crater
                                     // (finer than DOME_SEG: the noise IS the shape here,
                                     //  so a coarse sphere reads as faceted, not organic)
// The chip outline's fixed ellipse aspect. A shape CONTRACT, not a tuning
// value: cpp/CLAUDE.md names it twice, and roadmap item 1 (exemplar chip
// splines) is defined as the change that replaces it.
constexpr double SPALL_ASPECT = 0.65;
// The outline's maximum radius: 1 + three harmonics of amplitude <= 0.13,
// i.e. 1 + 3*0.13 = 1.39. MakeSpallOutline is where those come from; the
// blocked-end clamp needs the bound three functions away.
// LITERAL on purpose, not derived: `1.0 + 3 * 0.13` rounds to
// 1.3900000000000001 (one ULP above 1.39) in IEEE 754 double, which is not
// the value this replaced. Do not fold this back into the arithmetic form.
constexpr double SPALL_MAX_RADIUS = 1.39;

inline double MaxD(double a, double b) { return a > b ? a : b; }  // avoid windows.h min/max macros
inline int    MaxI(int a, int b)       { return a > b ? a : b; }

// Python's int(round(x)) is round-half-to-even; std::nearbyint honours the
// default FE_TONEAREST rounding mode, which is also round-half-to-even.
inline Int32 PyRound(double x) { return (Int32)std::nearbyint(x); }

// The two calls BuildWorn/PlaceFracture make INTO the host, wrapping the
// std::function null checks EdgyHost's "empty member = no-op" contract
// requires.
inline void HostStatus(const EdgyHost& host, const std::string& phase, int pct)
{
	if (host.statusText) host.statusText(phase.c_str());
	if (host.statusBar) host.statusBar(pct);
}
inline void HostLog(const EdgyHost& host, const std::string& msg)
{
	if (host.log) host.log(msg.c_str());
}

// EdgyPoly/EVec/EMat come from edgy_types.h (included explicitly above, and
// transitively again through edgy_core.h - harmless, #pragma once). The EM()
// bridge helper lives in edgy_core.h instead, not here: it takes a C4D
// `Matrix`, so it needs c4d.h already visible, which edgy_types.h deliberately
// precedes.

// --- property-vert welding ---------------------------------------------------
// With UVs in play a MeshGL vertex is a PROPERTY vert, not a point: the same
// position appears once per distinct (u,v), and mergeFromVert/mergeToVert carry
// the geometric identity. Every consumer that reads the MeshGL as a TOPOLOGY -
// C4D conversion, quad pairing, rim detection, the noise seam - must collapse
// those first, or two triangles meeting across a split look unconnected. That
// is not a corner case: a cutter stays at numProp 3 while the base carries u/v,
// so EVERY damage rim vertex is split.
//
// Fills `slotOf` (MeshGL vert -> dense point slot) and returns the slot count.
// At numProp 3 it returns 0 and leaves `slotOf` empty, which every caller reads
// as the identity - so the no-UV path allocates nothing and behaves as before.
//
// Lives here rather than in edgy_core.cpp: it is pure MeshGL arithmetic with
// no host in it; BuildTopology and RunSecondaryPass in the core call it.
inline Int32 BuildWeldSlots(const m::MeshGL& mesh, std::vector<Int32>& slotOf)
{
	slotOf.clear();
	if (mesh.numProp < 5)
		return 0;
	const Int32 nv = (Int32)mesh.NumVert();
	std::vector<Int32> rep((size_t)nv);
	for (Int32 i = 0; i < nv; i++)
		rep[(size_t)i] = i;
	const size_t n = mesh.mergeFromVert.size() < mesh.mergeToVert.size()
		? mesh.mergeFromVert.size() : mesh.mergeToVert.size();
	for (size_t k = 0; k < n; k++)
	{
		const Int32 from = (Int32)mesh.mergeFromVert[k];
		const Int32 to = (Int32)mesh.mergeToVert[k];
		// Manifold's doc calls these "simply a union", so chains are possible
		if (from >= 0 && from < nv && to >= 0 && to < nv)
			rep[(size_t)from] = to;
	}
	for (Int32 i = 0; i < nv; i++)
	{
		Int32 r = i;
		// bounded: a cyclic merge set (no current producer emits one - both
		// hosts build these vectors acyclic by construction and Manifold's
		// own are unions) must degrade to "no welding", never spin a worker
		// thread forever
		Int32 hops = 0;
		while (rep[(size_t)r] != r && hops++ < nv)
			r = rep[(size_t)r];
		if (rep[(size_t)r] != r)
			return 0;
		rep[(size_t)i] = r;   // path compression, one pass
	}
	slotOf.assign((size_t)nv, NOTOK);
	Int32 next = 0;
	for (Int32 i = 0; i < nv; i++)
		if (rep[(size_t)i] == i)
			slotOf[(size_t)i] = next++;
	for (Int32 i = 0; i < nv; i++)
		if (rep[(size_t)i] != i)
			slotOf[(size_t)i] = slotOf[(size_t)rep[(size_t)i]];
	return next;
}

inline std::pair<Int32, Int32> EdgeKey(Int32 a, Int32 b)
{
	return a < b ? std::make_pair(a, b) : std::make_pair(b, a);
}

// An exposed object edge with the polygon representations that carry it.
struct ExposedEdge
{
	Int32 p0 = 0, p1 = 0;
	Bool  convex = false;
	std::vector<std::pair<Int32, Int32>> reprs;   // (poly index, side)
};

// Avoid Selection (id 1184): is this exposed edge INSIDE the region? True
// only when EVERY polygon carrying the edge is flagged - the same "both sides
// flagged" rule DetectExposed's skipPoly already applies to break faces. An
// edge with one side outside is NOT avoided, which is what keeps the visible
// silhouette of an excluded back face chipped. `reprs` carries both
// representatives (DetectExposed fills them together), so this is a property
// of data that already exists, not new bookkeeping.
inline bool EdgeAvoided(const ExposedEdge& e, const std::vector<bool>* avoid)
{
	if (avoid == nullptr || e.reprs.empty())
		return false;
	for (const std::pair<Int32, Int32>& r : e.reprs)
	{
		const size_t pi = (size_t)r.first;
		if (pi >= avoid->size() || !(*avoid)[pi])
			return false;
	}
	return true;
}

// Which kind of damage a cutter makes. Secondary chips are configured per
// element, so every cutter has to stay identifiable after the Boolean; the
// first three values double as the slots in the per-class secondary parameter
// arrays (the fracture classes have no secondary pass - the fracture module's
// own per-level chips ARE its fraying). Fracture cracks carry their LEVEL in
// the class so each level can feed its own selection tag. Buildup is
// ADDITIVE (material joins rather than a cutter subtracts), has no secondary
// pass of its own, and feeds its own "Buildup Surface" selection. Break is
// the Breaker module's cutter class: the break solids are ordinary cutters in
// the one Boolean batch (the pipeline analyses the UNBROKEN mesh) and the rim
// they cut gets its own damage pass on the result (RunSecondaryPass's break
// phase); no other module sees a break rim.
enum class DamageClass : Int32 { Edge = 0, Corner = 1, Surface = 2,
	Fracture1 = 3, Fracture2 = 4, Fracture3 = 5, FractureChip = 6,
	Buildup = 7, Break = 8 };

// A ridge chain: a polyline of points plus the exposed edges along it.
// A "blocked" end terminates against material (a concave junction - e.g. a
// bump's vertical edge ending on the face it stands on): chips must not
// overhang it, or they carve a pocket into the neighbouring face. Free
// convex corners stay unblocked - overhang there is natural corner wear.
struct Chain
{
	std::vector<Int32> points;
	std::vector<ExposedEdge*> edges;
	Float length = 0.0;
	bool blockedStart = false, blockedEnd = false;
};

// --- rot_axis, Rodrigues -----------------------------------------------------
inline m::vec3 RotAxis(const m::vec3& v, const m::vec3& axis, double ang)
{
	const double L = m::la::length(axis);
	const m::vec3 a = axis / (L != 0.0 ? L : 1.0);
	const double c = std::cos(ang), s = std::sin(ang);
	return v * c + m::la::cross(a, v) * s + a * (m::la::dot(a, v) * (1.0 - c));
}

// Cutter tessellation from the Detail percentage and the cutter's own size
// relative to the largest its module can draw. The floors (6/8) are
// shape-validity policy for Manifold input - keep them in ONE place.
//
// ratio is clamped to [0, 1]: today's counts are the CEILING, so a reference
// value computed too low costs saving and can never produce a coarser cutter
// than intended. It carries NO object-derived term (no bounding box, no chain
// length, no local thickness, no Field weight) - a copied generator must build
// the same mesh on any child.
inline void CutterSegs(Float detail, Float ratio, int& domeSeg, int& outlineN)
{
	const Float r = ratio < 0.0 ? 0.0 : (ratio > 1.0 ? 1.0 : ratio);
	// detail is clamped by both hosts (C4D 800%, Global 400%; Blender the same
	// as hard bpy maxima), but the module is a public surface and PyRound's
	// int conversion is UB out of range - measured: detail 1e9 produced the
	// COARSEST cutter instead of the finest (audit 2026-08-22).
	const Float d = detail > 1e6 ? 1e6 : (detail > 0.0 ? detail : 0.0);
	domeSeg = MaxI(6, PyRound(DOME_SEG * d * r));
	outlineN = MaxI(8, PyRound(OUTLINE_N * d * r));
}

// Edge lookup by point pair over a chain set's edges.
inline std::map<std::pair<Int32, Int32>, ExposedEdge*> BuildEdgeMap(const std::vector<Chain>& chains)
{
	std::map<std::pair<Int32, Int32>, ExposedEdge*> emap;
	for (const Chain& ch : chains)
		for (ExposedEdge* e : ch.edges)
			emap[EdgeKey(e->p0, e->p1)] = e;
	return emap;
}

// The spall chip cutter (defined in edgy_core.cpp) - the fracture module's
// per-level chips reuse it for the shoulder fraying.
m::SimplePolygon MakeSpallOutline(double su, double sv, PyRandom& rng, int n);
// rimSoft is the Rim Softness exponent (0 = vertical wall at the rim, 1 =
// tangential). No default: every call site must state which tab's value it
// carries, or a new one silently gets 0.
m::Manifold SpallCutter(const m::vec3& p0, const m::vec3& tangent, const m::vec3& nout,
	double su, double sv, double depth, PyRandom& rng, int domeSeg, int outlineN,
	double rimSoft);

// The Breaker module (defined in edgy_core.cpp): a displaced heightfield
// surface (plane sheet or sphere) resolved from a linked Edgy Breaker gizmo,
// cut into the mesh as a large-scale break/erosion cutter.
struct BreakSurface
{
	std::vector<EVec>   pts;
	std::vector<Int32>  tris;   // 3 indices per triangle
};
// The displaced break SURFACE in breaker-local space (preview + cutter share it).
BreakSurface BuildBreakSurface(const BreakerSpec& s, Float ampScale);
// Strip mode's two shifted faces from one set of controls (the second at
// seed + 1000): the cut closes them, the preview shows them raw.
void BuildStripSheets(const BreakerSpec& s, Float ampScale, BreakSurface& top, BreakSurface& bot);
// The closed cutter solid in GENERATOR space; bbMin/bbMax = child bounds in
// generator space (the plane skirt must clear them on the +Y side). The host
// derives them from its own object bounds and hands them in through
// CoreInput::bbMp/bbRad, so the subtraction that turns those into min/max is
// bit-identical to what C4D itself would produce.
m::Manifold BuildBreakCutter(const BreakerSpec& s, Float ampScale,
	const EVec& bbMin, const EVec& bbMax);

// Custom mode. BreakerCustomShape is declared in edgy_core.h instead - its
// signature is C4D-only. This header stays the one carrying the Manifold-typed
// FUNCTIONS (BuildBreakCutter, BuildCustomCutter, ...); edgy_plugin.cpp does
// not include it.
// The custom cutter solid in GENERATOR space (refined, warped, then placed by
// rel), and the same geometry in LOCAL space for the breaker's own preview.
m::Manifold BuildCustomCutter(const BreakerSpec& s, Float ampScale);
BreakSurface BuildCustomSurface(const BreakerSpec& s, Float ampScale);
// The two halves of BuildCustomCutter, split so a drag can cache the first:
// the refined+warped solid in BREAKER-LOCAL space, and its placement.
m::Manifold BuildCustomLocal(const BreakerSpec& s, Float ampScale);
m::Manifold PlaceCustom(const m::Manifold& local, const EMat& rel);

// MeshView lives in edgy_types.h so host-neutral consumers of it (edgy_bvh.h)
// do not need to include this c4d.h-bearing header just for the struct.

// Fracture module entry point (defined in edgy_fracture.cpp): three-level
// concrete crack networks. Appends per-segment V-cutters (with their level in
// crackLevels, 0-based) and spall-chip cutters to the output vectors; no-op
// while every level's amount is 0 AND no guide spline is linked. Draws from
// seed+7000 (network) and seed+7001 (spalls) only.
// `guideSplines` (id 1191) are user-drawn level-1 crack paths, one polyline
// per spline segment, in the same space as `meshView`. They are laid down
// before any nucleation and draw nothing extra from the RNG, so an empty or
// null list is byte-identical to the module without the feature.
void PlaceFracture(MeshView meshView, const EVec* pts,
	const std::vector<EVec>& normals, const std::vector<Chain>& chains,
	const EdgyParams& params, const EdgyHost& host,
	const std::vector<bool>* avoidPoly,
	const std::vector<std::vector<EVec>>* guideSplines,
	std::vector<m::Manifold>& crackCutters,
	std::vector<Int32>& crackLevels, std::vector<m::Manifold>& spallCutters);

} // namespace edgy

// --- the in-memory damage cache (edgy_cache.cpp) -----------------------------
// Everything the damage PLACEMENT produces, keyed by a fingerprint that covers
// every input it reads and no breaker input at all (see EdgyDamageCache in
// edgy_core.h for why it is never persisted). Manifold objects are refcounted
// handles onto already-evaluated meshes, so holding a few hundred is cheap.
class EdgyDamageCache
{
public:
	UInt64 fp = 0;
	Bool valid = false;
	std::vector<m::Manifold> cutters;
	std::vector<Int32> cutterClass;
	std::vector<Int32> cutterId;
	std::vector<m::Manifold> buildup;
	std::vector<Int32> buildId;
	// Per-breaker BUILT cutter solids, positional against params.breakers and
	// keyed by each breaker's own spec plus the input's bounding box (the only
	// two things BuildBreakCutter reads). A drag moves ONE breaker; the others'
	// solids are 33k triangles each at resolution 1.0 and rebuilding them every
	// frame was pure waste. Stamped state like `cutters` above - the entry is
	// the post-AsOriginal solid, so a hit reuses the id too.
	std::vector<BreakerSpec> breakSpec;
	std::vector<m::Manifold> breakCutter;
	EVec breakBbMin = EVec(0.0);
	EVec breakBbMax = EVec(0.0);
	// CUSTOM mode only, and one level deeper: the LOCAL solid, before the
	// placement is applied. Refine and warp run in breaker-local space, so a
	// move changes nothing about the solid itself - only where it sits. Worth
	// caching only here: a custom cube at resolution 100% is ~37k triangles
	// against Plane's 2182, which is why Plane has no equivalent.
	std::vector<m::Manifold> breakLocal;
	// The DAMAGED MESH itself - base minus every damage cutter - which is a pure
	// function of the same damage inputs the cutters above are keyed on. A
	// breaker drag then subtracts only the break solids from this instead of
	// re-running the whole batch.
	// `damagedBaseId` travels with it because the base run's original id is
	// minted per build and a served mesh carries the id it was BUILT with -
	// everything downstream that classifies by base id (the rim pass,
	// BuildTopology) has to be told which one this mesh actually uses.
	m::Manifold damaged;
	Bool hasDamaged = false;
	Int32 damagedBaseId = 0;
};


// The cache API BuildWornCore drives (edgy_cache.cpp); Alloc/Free/Serialize/
// Deserialize are the host-facing half, declared in edgy_core.h.
Bool DamageCacheTake(EdgyDamageCache* c, UInt64 fp,
	std::vector<m::Manifold>& cutters, std::vector<Int32>& cutterClass,
	std::vector<Int32>& cutterId, std::vector<m::Manifold>& buildup,
	std::vector<Int32>& buildId);
void DamageCacheStore(EdgyDamageCache* c, UInt64 fp,
	const std::vector<m::Manifold>& cutters, const std::vector<Int32>& cutterClass,
	const std::vector<Int32>& cutterId, const std::vector<m::Manifold>& buildup,
	const std::vector<Int32>& buildId);
// Drops every held Manifold handle and marks the cache empty.
void DamageCacheClear(EdgyDamageCache* c);
// Field-by-field BreakerSpec comparisons (padding forbids memcmp): the whole
// spec (a per-breaker cutter-cache hit) and the shape-only subset (Custom's
// pre-placement solid, keyed without `rel`).
Bool SameBreaker(const BreakerSpec& a, const BreakerSpec& b);
Bool SameCustomLocal(const BreakerSpec& a, const BreakerSpec& b);

EDGY_NS_MACRO_END
