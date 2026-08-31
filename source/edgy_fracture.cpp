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

// Edgy fracture module - three-level concrete crack networks cut into the
// surfaces. The shared internals live in edgy_internal.h and the only entry
// point is PlaceFracture (declared there).
//
// Manifold first: c4d.h pulls in windows.h, whose min/max macros break
// manifold's headers if they land after it.
#include "manifold/manifold.h"

#include "edgy_internal.h"   // brings in edgy_host.h -> IFieldMask: the damage mask, faded along a crack

#include <vector>
#include <unordered_map>
#include <map>
#include <utility>
#include <algorithm>
#include <array>
#include <tuple>
#include <cmath>
#include <cstdint>
#include <limits>

// See edgy_core.h: 2025+ SDK classic API lives in namespace cinema.
EDGY_NS_MACRO_BEGIN

using namespace edgy;   // shared internals (edgy_internal.h)

namespace
{
// ============================================================================
// Fracture module (C++-only) - concrete crack networks cut into the surfaces.
//
// Three LEVELS: level 1 cuts the main cracks, level 2 breaks the level-1
// islands, level 3 breaks the level-2 islands, optionally clustered at the
// previous level's junction corners. Cracks grow geodesically over the
// triangle mesh (distance-based sequential growth, T-junctions via attraction
// + snap), get smoothed final spines with micro relief, and are carved as
// per-segment convex-hull V-cutters plus optional spall-chip runs on the
// shoulders. Everything joins the primary Boolean batch.
// ============================================================================

// network internals. All LENGTHS scale with FrNetScale(area) below so bigger
// scenes keep the look; angles are scale-free.
// ponytail: the scale heuristic is surface-area-based - if a scene mixes a
// huge floor with tiny props under ONE generator, the per-object generator
// model already splits them.
constexpr double FR_REF_SQRT_AREA  = 518.0;  // sqrt(268000)
constexpr double FR_STEP           = 5.0;    // marching step
constexpr double FR_SIGMA_DEG      = 5.5;    // heading jitter per step (OU)
constexpr double FR_REVERT         = 0.3;    // mean reversion of the jitter
constexpr double FR_KINK_P         = 0.045;  // permanent kink chance per step
constexpr double FR_KINK_DEG_MIN   = 9.0;
constexpr double FR_KINK_DEG_MAX   = 26.0;
constexpr double FR_START_JIT_DEG  = 28.0;   // start-heading jitter (else grid)
constexpr double FR_CURVE_TOT_DEG  = 30.0;   // sigma of TOTAL arc per crack
constexpr double FR_ATTRACT_R      = 18.0;   // attraction zone radius
constexpr double FR_ATTRACT_W      = 0.55;   // steering blend at zero distance
constexpr double FR_SNAP_R         = 4.0;    // impact distance
constexpr double FR_CLOSE_R        = 22.0;   // junction closure reach
constexpr double FR_NORMAL_DOT    = 0.35;    // same-side filter (thin walls)
constexpr double FR_CORNER_SCALE   = 28.0;   // corner-bias falloff distance
constexpr double FR_EDGE_SAMPLE    = 8.0;    // exposed-edge sample spacing
constexpr double FR_MARGIN         = 4.0;    // cover block above the surface
constexpr double FR_CUT_STEP       = 3.5;    // cross-section spacing
constexpr int    FR_CHAIKIN        = 2;      // corner-cutting rounds
constexpr double FR_WAVE1          = 6.5;    // micro-relief wavelengths
constexpr double FR_WAVE2          = 2.7;
constexpr double FR_TAPER_FRAC     = 0.18;   // free-end taper fraction
constexpr double FR_SPALL_RUN_MIN  = 2.0;    // chips per spall event
constexpr double FR_SPALL_RUN_MAX  = 4.0;
constexpr double FR_SPALL_ASP_MIN  = 0.35;   // across-crack size fraction
constexpr double FR_SPALL_ASP_MAX  = 0.6;
constexpr double FR_SPALL_OFF_MIN  = 0.15;   // one-shoulder lateral offset
constexpr double FR_SPALL_OFF_MAX  = 0.55;
constexpr double FR_SPALL_EDGE_BOOST = 0.6;  // rim-crumble boost at the edges
constexpr double FR_SHATTER_BIAS            = 0.65;   // Corner Bias >= 65% is SHATTER mode
constexpr Int32  FR_ATTEMPT_BUDGET_SHATTER  = 40;
constexpr Int32  FR_ATTEMPT_BUDGET_NORMAL   = 14;

inline double FrNetScale(double area)
{
	double s = std::sqrt(MaxD(area, 1.0)) / FR_REF_SQRT_AREA;
	if (s < 0.25) s = 0.25;
	if (s > 8.0)  s = 8.0;
	return s;
}

// Box-Muller, fresh pair per call: deterministic on the PyRandom stream, no
// cached spare (CPython's gauss caching is parity-irrelevant here - the
// fracture module has no Python twin to match bit-for-bit).
double FrGauss(PyRandom& rng, double sigma)
{
	const double u1 = MaxD(1e-12, rng.Random());
	const double u2 = rng.Random();
	return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * m::kPi * u2) * sigma;
}

inline int FrRandRange(PyRandom& rng, int n)
{
	// Guard here rather than at every call site, where the arithmetic is:
	// n <= 0 would otherwise hand back an index the callers use unguarded.
	// Draws nothing when there is nothing to pick, which keeps the streams
	// identical for every reachable n >= 1.
	if (n <= 0)
		return 0;
	int k = (int)(rng.Random() * n);
	return k >= n ? n - 1 : k;
}

inline m::vec3 FrNorm(const m::vec3& v)
{
	const double L = m::la::length(v);
	return L > 1e-12 ? v / L : v;
}

// Triangulated working mesh with adjacency for the geodesic walk. Quads split
// (a,b,c)+(a,c,d) exactly like CToManifold, `src` remembers the source
// polygon (nucleation needs "which triangles belong to this face").
struct FrTriMesh
{
	struct Tri { Int32 v[3]; Int32 nbr[3]; Int32 src; };
	std::vector<m::vec3> verts;
	std::vector<Tri> tris;
	std::vector<m::vec3> nrm;
	// Triangle range of each source polygon, as a prefix index: polygon i owns
	// tris[srcStart[i] .. srcStart[i+1]). Sized vcnt + 1. The split below emits
	// triangles in polygon order, which is what makes the runs contiguous.
	std::vector<Int32> srcStart;
	double area = 0.0;
};

void FrBuildTriMesh(MeshView meshIn, FrTriMesh& mesh)
{
	const Int32 pcnt = meshIn.npts;
	const Int32 vcnt = meshIn.npolys;
	const EVec* pts = meshIn.pts;
	const EdgyPoly* polys = meshIn.polys;
	mesh.verts.resize((size_t)pcnt);
	for (Int32 i = 0; i < pcnt; i++)
		mesh.verts[(size_t)i] = pts[i];
	mesh.tris.reserve((size_t)vcnt * 2);
	mesh.srcStart.resize((size_t)vcnt + 1, 0);
	for (Int32 i = 0; i < vcnt; i++)
	{
		mesh.srcStart[(size_t)i] = (Int32)mesh.tris.size();
		const EdgyPoly& cp = polys[i];
		FrTriMesh::Tri t1{ { cp.a, cp.b, cp.c }, { -1, -1, -1 }, i };
		mesh.tris.push_back(t1);
		if (cp.c != cp.d)
		{
			FrTriMesh::Tri t2{ { cp.a, cp.c, cp.d }, { -1, -1, -1 }, i };
			mesh.tris.push_back(t2);
		}
	}
	mesh.srcStart[(size_t)vcnt] = (Int32)mesh.tris.size();
	// Edge -> the (at most two) triangles carrying it, under a packed vertex
	// pair - the same idiom as DetectBreakRim. Two entries are all this ever
	// needs on the watertight mesh it only ever runs on, and enough even on
	// non-manifold input: the neighbour rule below is "the first entry that
	// is not me", and whichever of the two `t` is, the other one is still the
	// first entry that is not `t`. The walk, the RNG order and every golden
	// follow from that rule - do not change it.
	auto ekey = [](Int32 a, Int32 b) {
		return a < b ? ((UInt64)(UInt32)a << 32) | (UInt32)b
					 : ((UInt64)(UInt32)b << 32) | (UInt32)a;
	};
	std::unordered_map<UInt64, std::pair<Int32, Int32>> emap;
	emap.reserve(mesh.tris.size() * 2);   // ~1.5 edges per triangle, closed mesh
	for (size_t t = 0; t < mesh.tris.size(); t++)
		for (int e = 0; e < 3; e++)
		{
			const UInt64 k = ekey(mesh.tris[t].v[e], mesh.tris[t].v[(e + 1) % 3]);
			auto ins = emap.emplace(k, std::make_pair((Int32)t, (Int32)NOTOK));
			if (!ins.second && ins.first->second.second == NOTOK)
				ins.first->second.second = (Int32)t;
		}
	for (size_t t = 0; t < mesh.tris.size(); t++)
	{
		for (int e = 0; e < 3; e++)
		{
			auto it = emap.find(ekey(mesh.tris[t].v[e], mesh.tris[t].v[(e + 1) % 3]));
			if (it == emap.end())
				continue;
			const Int32 f = it->second.first, s = it->second.second;
			mesh.tris[t].nbr[e] = f != (Int32)t ? f : s;   // s stays NOTOK on a boundary edge
		}
	}
	mesh.nrm.resize(mesh.tris.size());
	for (size_t t = 0; t < mesh.tris.size(); t++)
	{
		const FrTriMesh::Tri& tr = mesh.tris[t];
		const m::vec3 n = m::la::cross(mesh.verts[tr.v[1]] - mesh.verts[tr.v[0]],
									   mesh.verts[tr.v[2]] - mesh.verts[tr.v[0]]);
		mesh.area += 0.5 * m::la::length(n);
		mesh.nrm[t] = FrNorm(n);
	}
}

// Containing (or nearest) triangle of source polygon `face` for p.
Int32 FrTriOfFacePoint(const FrTriMesh& mesh, Int32 face, const m::vec3& p)
{
	if (face < 0 || (size_t)face + 1 >= mesh.srcStart.size())
		return 0;
	const Int32 first = mesh.srcStart[(size_t)face];
	const Int32 end = mesh.srcStart[(size_t)face + 1];
	if (first >= end)
		return 0;
	Int32 best = first;
	double bestD = std::numeric_limits<double>::infinity();
	// ascending triangle index
	for (Int32 ti = first; ti < end; ti++)
	{
		const FrTriMesh::Tri& tr = mesh.tris[(size_t)ti];
		const m::vec3& a = mesh.verts[tr.v[0]];
		const m::vec3& b = mesh.verts[tr.v[1]];
		const m::vec3& c = mesh.verts[tr.v[2]];
		const m::vec3& n = mesh.nrm[(size_t)ti];
		const bool inside =
			m::la::dot(m::la::cross(b - a, p - a), n) >= -1e-6 &&
			m::la::dot(m::la::cross(c - b, p - b), n) >= -1e-6 &&
			m::la::dot(m::la::cross(a - c, p - c), n) >= -1e-6;
		if (inside)
			return ti;
		const double d = m::la::length(p - (a + b + c) / 3.0);
		if (d < bestD) { bestD = d; best = ti; }
	}
	return best;
}

// Geodesic walk: advance `dist` along the surface, rotating the heading by
// the dihedral when crossing a triangle edge (cracks run around sharp object
// edges this way). Returns false on an open mesh boundary.
bool FrMarch(const FrTriMesh& mesh, Int32& tri, m::vec3& pos, m::vec3& dirn, double dist)
{
	int guard = 0;
	while (dist > 1e-7 && guard < 400)
	{
		guard++;
		const m::vec3 n = mesh.nrm[(size_t)tri];
		m::vec3 d = FrNorm(dirn - n * m::la::dot(dirn, n));
		const FrTriMesh::Tri& tr = mesh.tris[(size_t)tri];
		double tBest = std::numeric_limits<double>::infinity();
		int eBest = -1;
		for (int e = 0; e < 3; e++)
		{
			const m::vec3& A = mesh.verts[tr.v[e]];
			const m::vec3& B = mesh.verts[tr.v[(e + 1) % 3]];
			const m::vec3 AB = B - A;
			const double denom = m::la::dot(m::la::cross(d, AB), n);
			if (std::fabs(denom) < 1e-12)
				continue;
			const double t = m::la::dot(m::la::cross(A - pos, AB), n) / denom;
			const double s = m::la::dot(m::la::cross(A - pos, d), n) / denom;
			if (t > 1e-6 && s >= -1e-4 && s <= 1.0 + 1e-4 && t < tBest)
			{
				tBest = t;
				eBest = e;
			}
		}
		if (eBest < 0)
		{
			// numerical corner: nudge toward the centroid and retry
			const m::vec3 cen = (mesh.verts[tr.v[0]] + mesh.verts[tr.v[1]] + mesh.verts[tr.v[2]]) / 3.0;
			pos = pos + (cen - pos) * 0.02;
			dirn = d;
			continue;
		}
		if (tBest >= dist)
		{
			pos = pos + d * dist;
			dirn = d;
			return true;
		}
		pos = pos + d * tBest;
		dist -= tBest;
		const Int32 nb = tr.nbr[eBest];
		if (nb < 0)
			return false;
		const m::vec3& A = mesh.verts[tr.v[eBest]];
		const m::vec3& B = mesh.verts[tr.v[(eBest + 1) % 3]];
		const m::vec3 axis = FrNorm(B - A);
		const m::vec3 n2 = mesh.nrm[(size_t)nb];
		const double ang = std::atan2(m::la::dot(m::la::cross(n, n2), axis), m::la::dot(n, n2));
		d = RotAxis(d, axis, ang);
		tri = nb;
		pos = pos + d * 1e-5;
		dirn = d;
	}
	return true;
}

// Skeleton entry + spatial hash for nearest-crack queries. Distances are
// Euclidean with a normal-compatibility filter so a thin wall does not see
// the crack on its far side.
struct FrEntry
{
	m::vec3 pos, nrm, tan;
	Int32 crack = -1, gen = 0, tri = -1, idx = 0;
};

struct FrCrack
{
	std::vector<m::vec3> pts, nrms;
	std::vector<Int32> tris;
	Int32 gen = 1;
	bool hit = false;
	// drawn by the user (Guide Splines, id 1191) instead of grown. Its ends are
	// where the user put them, so FrCloseFreeEnds must not extend them.
	bool guided = false;
	Int32 hitCrack = -1, bornOn = -1;
	std::vector<m::vec3> fP, fN;   // final spine (smoothed + relief)
};

struct FrHash
{
	double cell = FR_ATTRACT_R;
	std::map<std::tuple<Int32, Int32, Int32>, std::vector<FrEntry>> d;

	std::tuple<Int32, Int32, Int32> Key(const m::vec3& p) const
	{
		return { (Int32)std::floor(p.x / cell), (Int32)std::floor(p.y / cell),
				 (Int32)std::floor(p.z / cell) };
	}
	void Add(const FrEntry& e) { d[Key(e.pos)].push_back(e); }

	template <typename SKIP>
	bool Nearest(const m::vec3& pos, double radius, const m::vec3* normal,
		SKIP skip, FrEntry& out, double& outD) const
	{
		const Int32 r = (Int32)(radius / cell) + 1;
		const auto k0 = Key(pos);
		bool found = false;
		double best = radius;
		for (Int32 dx = -r; dx <= r; dx++)
			for (Int32 dy = -r; dy <= r; dy++)
				for (Int32 dz = -r; dz <= r; dz++)
				{
					auto it = d.find({ std::get<0>(k0) + dx, std::get<1>(k0) + dy,
									   std::get<2>(k0) + dz });
					if (it == d.end())
						continue;
					for (const FrEntry& e : it->second)
					{
						if (skip(e))
							continue;
						if (normal != nullptr && m::la::dot(e.nrm, *normal) < FR_NORMAL_DOT)
							continue;
						const double dd = m::la::length(e.pos - pos);
						if (dd < best)
						{
							best = dd;
							out = e;
							found = true;
						}
					}
				}
		outD = best;
		return found;
	}
};

m::vec3 FrClosestOnSeg(const m::vec3& p, const m::vec3& a, const m::vec3& b)
{
	const m::vec3 ab = b - a;
	const double L2 = m::la::dot(ab, ab);
	if (L2 < 1e-12)
		return a;
	double t = m::la::dot(p - a, ab) / L2;
	if (t < 0.0) t = 0.0;
	if (t > 1.0) t = 1.0;
	return a + ab * t;
}

// Expected free run from pos0 along dir0 until ANY existing boundary (foreign
// crack of any level, or an exposed object edge): straight-line sampling
// against the two spatial hashes. Used to (a) gate high-bias nucleation to
// spots where the next boundary is already CLOSE - that is what makes shatter
// zones mini cells at the borders instead of medium cells everywhere - and
// (b) budget the per-crack arc over the run the crack will actually make.
// Consumes no RNG.
// `stepOverride`: subdivision passes in a DENSE shatter cluster have cells
// only a few FR_STEP*ns wide - the default probe stride can jump clean over
// the near boundary and mis-measure the run (false-long, wrongly rejected by
// the densify gate). Subdivision passes a finer local stride; normal callers
// omit it and get the unchanged default, byte-identical.
double FrFreeRun(const FrHash& skel, const FrHash& edgeHash, const m::vec3& pos0,
	const m::vec3& dir0, Int32 parentId, const m::vec3& n0, double ns, double cap,
	double stepOverride = -1.0)
{
	const double step = stepOverride > 0.0 ? stepOverride : FR_STEP * ns;
	const double near_ = FR_SNAP_R * ns * 1.6;
	const double blind = 3.0 * FR_SNAP_R * ns;
	const double parentBlind = 2.0 * FR_ATTRACT_R * ns;   // mirror of FrGrowCrack
	FrEntry q;
	double qd = 0.0;
	for (double s = step; s < cap; s += step)
	{
		const m::vec3 p = pos0 + dir0 * s;
		if (skel.Nearest(p, near_, &n0, [&](const FrEntry& e) {
				return e.crack == parentId && m::la::length(e.pos - pos0) < parentBlind;
			}, q, qd))
			return s;
		if (s > blind && edgeHash.Nearest(p, near_, nullptr,
				[](const FrEntry&) { return false; }, q, qd))
			return s;
	}
	return cap;
}

// Closest point on the OTHER crack's raw polyline near entry `ent`. NO
// overshoot - the flush fit comes from snapping onto the FINAL spine later.
m::vec3 FrJunctionPoint(const m::vec3& pos, const FrEntry& ent,
	const std::vector<FrCrack>& cracks)
{
	const FrCrack& oc = cracks[(size_t)ent.crack];
	m::vec3 best = ent.pos;
	double bd = m::la::length(ent.pos - pos);
	for (Int32 j = ent.idx - 1; j <= ent.idx; j++)
	{
		if (j >= 0 && j + 1 < (Int32)oc.pts.size())
		{
			const m::vec3 cp = FrClosestOnSeg(pos, oc.pts[(size_t)j], oc.pts[(size_t)j + 1]);
			const double dd = m::la::length(cp - pos);
			if (dd < bd) { bd = dd; best = cp; }
		}
	}
	return best;
}

// March one crack. Heading model: mean-reverting jitter (a plain random walk
// drifts into spaghetti) plus rare permanent kinks and a gentle per-crack arc
// whose TOTAL degrees are budgeted over `curveLen` (a per-step curve rate
// hooks long cracks). Steering toward perpendicular happens only while
// APPROACHING a foreign crack; after passing it would wrap into a hook.
//
// COMPLETION SEMANTICS: a crack starts on a boundary (edge or crack) and
// grows until it MEETS a boundary again - a foreign crack or an exposed
// object edge. It is never killed by a length budget (`maxLen` is only a
// runaway guard far above any real path), because a crack dying mid-field
// leaves its island UNCLOSED: everything ends up one connected "island"
// and higher levels roam across it. Every completed crack splits one
// island in two, so the network is a true partition by construction -
// Voronoi-like separation without tracking cell polygons.
// `stepOverride`: see FrFreeRun - a dense-cluster subdivision crack
// marching at the default FR_STEP*ns stride can complete in 1-3 points
// (below the no-whisker floor of 4) because the cell it is crossing is only
// a few steps wide. Subdivision passes a finer local stride; normal callers
// omit it and get the unchanged default, byte-identical (this only touches
// the march distance and the curve budget's own per-step unit, both of
// which must scale together or the total curve applied over `curveLen`
// would drift with the step size).
void FrGrowCrack(const FrTriMesh& mesh, const FrHash& skel, const FrHash& edgeHash,
	const std::vector<FrCrack>& cracks, const std::vector<bool>* avoidTri,
	Int32 tri, m::vec3 pos, m::vec3 dirn,
	Int32 crackId, Int32 parentId, double maxLen, double curveLen, double sigma,
	double ns, PyRandom& rng, FrCrack& out, double stepOverride = -1.0)
{
	out.pts = { pos };
	out.nrms = { mesh.nrm[(size_t)tri] };
	out.tris = { tri };
	out.hit = false;
	out.hitCrack = -1;
	const m::vec3 startPos = pos;
	const double step = stepOverride > 0.0 ? stepOverride : FR_STEP * ns;
	double length = 0.0, dev = 0.0;
	const double curve = (FrGauss(rng, FR_CURVE_TOT_DEG) * m::kPi / 180.0)
		* step / MaxD(curveLen, step);
	const double snapR = FR_SNAP_R * ns, attractR = FR_ATTRACT_R * ns;
	const double blind = 3.0 * snapR;
	// the parent is blinded over a LARGE radius around the birth point: with
	// only a small blind zone the attraction steers the newborn crack back
	// into its own parent, completing as a stub whisker on the parent line.
	// Beyond this radius a genuine wander back is a legitimate rejoin.
	const double parentBlind = 2.0 * attractR;

	auto skip = [&](const FrEntry& e)
	{
		if (e.crack == crackId)
			return true;
		return e.crack == parentId && m::la::length(e.pos - startPos) < parentBlind;
	};

	while (length < maxLen)
	{
		const m::vec3 n = mesh.nrm[(size_t)tri];
		FrEntry q;
		double qd = 0.0;
		if (skel.Nearest(pos, attractR, &n, skip, q, qd))
		{
			if (qd < snapR)
			{
				out.pts.push_back(FrJunctionPoint(pos, q, cracks));
				out.nrms.push_back(n);
				out.tris.push_back(tri);
				out.hit = true;
				out.hitCrack = q.crack;
				break;
			}
			const m::vec3 to = q.pos - pos;
			if (m::la::dot(to, dirn) > 0.0)
			{
				m::vec3 perp = to - q.tan * m::la::dot(to, q.tan);
				perp = perp - n * m::la::dot(perp, n);
				if (m::la::length(perp) > 1e-9)
				{
					const double w = FR_ATTRACT_W * (1.0 - qd / attractR);
					dirn = FrNorm(dirn * (1.0 - w) + FrNorm(perp) * w);
				}
			}
		}
		// exposed object edges are island boundaries too: meeting one
		// COMPLETES the crack (slightly overshooting past the rim so the cut
		// visibly reaches it). Blind near the start, or an edge-nucleated
		// crack would terminate on its own birth edge.
		if (m::la::length(pos - startPos) > blind)
		{
			FrEntry qe;
			double qed = 0.0;
			if (edgeHash.Nearest(pos, snapR, nullptr,
					[](const FrEntry&) { return false; }, qe, qed))
			{
				out.pts.push_back(qe.pos + dirn * 1.5 * ns);
				out.nrms.push_back(n);
				out.tris.push_back(tri);
				out.hit = true;      // edge-completed: full width, no taper
				break;
			}
		}
		const double newDev = (dev + FrGauss(rng, sigma)) * (1.0 - FR_REVERT);
		double turn = newDev - dev + curve;
		dev = newDev;
		if (rng.Random() < FR_KINK_P)
		{
			const double kink = rng.Uniform(FR_KINK_DEG_MIN, FR_KINK_DEG_MAX) * m::kPi / 180.0;
			turn += rng.Random() < 0.5 ? -kink : kink;
		}
		dirn = RotAxis(dirn, n, turn);
		if (!FrMarch(mesh, tri, pos, dirn, step))
			break;
		// the avoid region's border is an island boundary: stepping into it
		// COMPLETES the crack at the last point outside (never inside)
		if (avoidTri != nullptr && (*avoidTri)[(size_t)tri])
		{
			out.hit = true;
			break;
		}
		out.pts.push_back(pos);
		out.nrms.push_back(mesh.nrm[(size_t)tri]);
		out.tris.push_back(tri);
		length += step;
	}
}

// Nearest point on the mesh to `p`, as (triangle index, point). Brute force
// on purpose: it runs ONCE per guide segment, not once per sample, so an
// acceleration structure would have no customer here (EdgyBVH is ray-only).
// If guide splines ever carry hundreds of segments, bucket triangle centroids
// in an FrHash-style grid.
Int32 FrNearestTri(const FrTriMesh& mesh, const m::vec3& p, m::vec3& outPos)
{
	Int32 best = -1;
	double bestD = std::numeric_limits<double>::infinity();
	for (size_t t = 0; t < mesh.tris.size(); t++)
	{
		const FrTriMesh::Tri& tr = mesh.tris[t];
		const m::vec3& a = mesh.verts[(size_t)tr.v[0]];
		const m::vec3& b = mesh.verts[(size_t)tr.v[1]];
		const m::vec3& c = mesh.verts[(size_t)tr.v[2]];
		const m::vec3& n = mesh.nrm[t];
		// project onto the triangle's plane, then clamp to its edges when the
		// foot falls outside. The edge clamp is what makes a spline hovering
		// off the object collapse onto the nearest border rather than onto a
		// phantom point on an infinite plane.
		m::vec3 q = p - n * m::la::dot(p - a, n);
		const bool inside =
			m::la::dot(m::la::cross(b - a, q - a), n) >= 0.0 &&
			m::la::dot(m::la::cross(c - b, q - b), n) >= 0.0 &&
			m::la::dot(m::la::cross(a - c, q - c), n) >= 0.0;
		if (!inside)
		{
			const m::vec3 e0 = FrClosestOnSeg(p, a, b);
			const m::vec3 e1 = FrClosestOnSeg(p, b, c);
			const m::vec3 e2 = FrClosestOnSeg(p, c, a);
			q = e0;
			if (m::la::length(e1 - p) < m::la::length(q - p)) q = e1;
			if (m::la::length(e2 - p) < m::la::length(q - p)) q = e2;
		}
		const double d = m::la::length(q - p);
		if (d < bestD) { bestD = d; best = (Int32)t; outPos = q; }
	}
	return best;
}

// Guide Splines (id 1191): a crack the user DREW. Seat the first sample on the
// nearest surface point, then walk the surface aiming at each following sample
// in turn. Re-aiming every step bounds the drift on a curved surface to about
// one step, and FrMarch already rotates the heading across the dihedral, which
// is what carries a guided crack around an object edge without extra work.
// Draws NOTHING from the RNG - that is what keeps a scene with an empty guide
// list byte-identical and this feature free of a recipe bump.
bool FrGuidedCrack(const FrTriMesh& mesh, const std::vector<EVec>& poly,
	double step, FrCrack& out)
{
	if (poly.size() < 2 || mesh.tris.empty() || step <= 1e-9)
		return false;
	// 1. resample the drawn polyline to the spine density the rest of the
	//    module works at, so a coarse spline and a dense one behave alike
	std::vector<m::vec3> S;
	S.push_back(poly[0]);
	for (size_t i = 1; i < poly.size(); i++)
	{
		const m::vec3 a = S.back();
		const m::vec3 b = poly[i];
		const double L = m::la::length(b - a);
		if (L < 1e-9)
			continue;
		const int n = (int)std::ceil(L / step);
		for (int k = 1; k <= n; k++)
			S.push_back(a + (b - a) * ((double)k / (double)n));
	}
	if (S.size() < 2)
		return false;
	// 2. seat the head
	m::vec3 pos;
	Int32 tri = FrNearestTri(mesh, S[0], pos);
	if (tri < 0)
		return false;
	out.pts.push_back(pos);
	out.nrms.push_back(mesh.nrm[(size_t)tri]);
	out.tris.push_back(tri);
	// 3. follow
	for (size_t i = 1; i < S.size(); i++)
	{
		const m::vec3 n = mesh.nrm[(size_t)tri];
		m::vec3 d = S[i] - pos;
		d = d - n * m::la::dot(d, n);      // into the current triangle's plane
		const double dist = m::la::length(d);
		if (dist < 1e-9)
			continue;
		m::vec3 dirn = d / dist;
		if (!FrMarch(mesh, tri, pos, dirn, dist))
			break;                          // ran off an open mesh boundary
		out.pts.push_back(pos);
		out.nrms.push_back(mesh.nrm[(size_t)tri]);
		out.tris.push_back(tri);
	}
	out.guided = true;
	return out.pts.size() >= 4;             // the same floor grown cracks use
}

void FrRegisterCrack(FrHash& skel, std::vector<FrEntry>& allPoints,
	const FrCrack& c, Int32 crackId)
{
	for (size_t i = 0; i < c.pts.size(); i++)
	{
		const m::vec3& a = c.pts[i > 0 ? i - 1 : 0];
		const m::vec3& b = c.pts[i + 1 < c.pts.size() ? i + 1 : c.pts.size() - 1];
		FrEntry e;
		e.pos = c.pts[i];
		e.nrm = c.nrms[i];
		e.tan = FrNorm(b - a);
		e.crack = crackId;
		e.gen = c.gen;
		e.tri = c.tris[i];
		e.idx = (Int32)i;
		skel.Add(e);
		allPoints.push_back(e);
	}
}

// A crack that died by max length WHERE IT STOOD may stop a few units short
// of another crack or the object edge - visibly disconnected. Extend such
// ends straight onto the nearest crack centreline or past the nearest exposed
// edge; ends with nothing in reach stay tapering hairlines (intended).
void FrCloseFreeEnds(std::vector<FrCrack>& cracks, const FrHash& skel,
	const std::vector<m::vec3>& edgePts, double ns)
{
	const double closeR = FR_CLOSE_R * ns;
	for (size_t ci = 0; ci < cracks.size(); ci++)
	{
		FrCrack& c = cracks[ci];
		// a guided crack ends where the user drew it; extending it would
		// silently change the shape they asked for
		if (c.hit || c.guided || c.pts.size() < 2)
			continue;
		const m::vec3 end = c.pts.back();
		const m::vec3 dEnd = FrNorm(end - c.pts[c.pts.size() - 2]);
		const m::vec3 nEnd = c.nrms.back();
		FrEntry q;
		double qd = 0.0;
		if (skel.Nearest(end, closeR, &nEnd,
				[&](const FrEntry& e) { return e.crack == (Int32)ci; }, q, qd))
		{
			const m::vec3 target = FrJunctionPoint(end, q, cracks);
			const m::vec3 dirn = FrNorm(target - end);
			if (m::la::dot(dirn, dEnd) > -0.3)   // forward-ish only, no hooks
			{
				c.pts.push_back(target);
				c.nrms.push_back(nEnd);
				c.tris.push_back(c.tris.back());
				c.hit = true;
				c.hitCrack = q.crack;
			}
			continue;
		}
		double bestD = std::numeric_limits<double>::infinity();
		size_t bestI = 0;
		for (size_t i = 0; i < edgePts.size(); i++)
		{
			const double dd = m::la::length(edgePts[i] - end);
			if (dd < bestD) { bestD = dd; bestI = i; }
		}
		if (bestD < closeR)
		{
			const m::vec3 dirn = FrNorm(edgePts[bestI] - end);
			if (m::la::dot(dirn, dEnd) > -0.3)
			{
				c.pts.push_back(edgePts[bestI] + dirn * 1.5 * ns);
				c.nrms.push_back(nEnd);
				c.tris.push_back(c.tris.back());
				c.hit = true;   // edge-closed: full width to the rim, no taper
			}
		}
	}
}

// Corner-cutting smoothing with pinned endpoints (junctions stay put).
void FrChaikin(std::vector<m::vec3>& P, std::vector<m::vec3>& N, int iters)
{
	for (int it = 0; it < iters; it++)
	{
		if (P.size() < 3)
			return;
		std::vector<m::vec3> Q, M;
		Q.reserve(P.size() * 2);
		M.reserve(P.size() * 2);
		Q.push_back(P[0]);
		M.push_back(N[0]);
		for (size_t i = 0; i + 1 < P.size(); i++)
		{
			Q.push_back(P[i] * 0.75 + P[i + 1] * 0.25);
			M.push_back(FrNorm(N[i] * 0.75 + N[i + 1] * 0.25));
			Q.push_back(P[i] * 0.25 + P[i + 1] * 0.75);
			M.push_back(FrNorm(N[i] * 0.25 + N[i + 1] * 0.75));
		}
		Q.push_back(P.back());
		M.push_back(N.back());
		P.swap(Q);
		N.swap(M);
	}
}

void FrResample(std::vector<m::vec3>& P, std::vector<m::vec3>& N, double spacing)
{
	if (P.size() < 2)
		return;
	std::vector<m::vec3> Q = { P[0] }, M = { N[0] };
	double acc = 0.0;
	for (size_t i = 1; i < P.size(); i++)
	{
		const double L = m::la::length(P[i] - P[i - 1]);
		if (L < 1e-9)
			continue;
		acc += L;
		if (acc >= spacing)
		{
			Q.push_back(P[i]);
			M.push_back(N[i]);
			acc = 0.0;
		}
	}
	if (m::la::length(Q.back() - P.back()) > 1e-9)
	{
		Q.push_back(P.back());
		M.push_back(N.back());
	}
	P.swap(Q);
	N.swap(M);
}

// Phase 1: the crack's FINAL centreline - smoothed + micro relief. Cutters
// and junction snapping both work on THIS line, never on the raw walk, so
// what children attach to is exactly what gets carved.
void FrFinalSpine(FrCrack& c, double width, double dispStrength, double dispScale,
	double detail, double ns, PyRandom& rng)
{
	c.fP = c.pts;
	c.fN = c.nrms;
	FrChaikin(c.fP, c.fN, FR_CHAIKIN);
	// spine sampling density (id 1110): detail 2.0 halves the step, doubling
	// the cross-section count for smoother cracks. The ONE place this is
	// scaled - FrSampleAtArc and the cutter section loop below both just
	// walk whatever spine this produced, so they inherit the density for
	// free. No RNG draw lives in this loop or the per-section loops that
	// consume its output, so the draw COUNT never changes with detail.
	FrResample(c.fP, c.fN, FR_CUT_STEP * ns / detail);
	if (c.fP.size() < 3)
		return;
	double total = 0.0;
	for (size_t i = 0; i + 1 < c.fP.size(); i++)
		total += m::la::length(c.fP[i + 1] - c.fP[i]);
	const double amp0 = (0.22 * width + 0.04 * ns) * dispStrength;
	const double w1 = FR_WAVE1 * ns * dispScale, w2 = FR_WAVE2 * ns * dispScale;
	const double ph0 = rng.Uniform(0.0, 2.0 * m::kPi);
	const double ph1 = rng.Uniform(0.0, 2.0 * m::kPi);
	const double fadeLen = 6.0 * ns;
	double arc = 0.0;
	for (size_t i = 1; i + 1 < c.fP.size(); i++)
	{
		arc += m::la::length(c.fP[i] - c.fP[i - 1]);
		const m::vec3 t = FrNorm(c.fP[i + 1] - c.fP[i - 1]);
		const m::vec3 bn = FrNorm(m::la::cross(c.fN[i], t));
		double fade = (arc / fadeLen) < 1.0 ? arc / fadeLen : 1.0;
		const double fade2 = ((total - arc) / fadeLen) < 1.0 ? (total - arc) / fadeLen : 1.0;
		fade *= MaxD(fade2, 0.0);
		const double off = 0.6 * std::sin(2.0 * m::kPi * arc / w1 + ph0)
						 + 0.4 * std::sin(2.0 * m::kPi * arc / w2 + ph1);
		c.fP[i] = c.fP[i] + bn * (amp0 * off * MaxD(fade, 0.0));
	}
}

m::vec3 FrClosestOnPolyline(const m::vec3& p, const std::vector<m::vec3>& P)
{
	m::vec3 best = P[0];
	double bd = std::numeric_limits<double>::infinity();
	for (size_t j = 0; j + 1 < P.size(); j++)
	{
		const m::vec3 cp = FrClosestOnSeg(p, P[j], P[j + 1]);
		const double dd = m::la::length(cp - p);
		if (dd < bd) { bd = dd; best = cp; }
	}
	return best;
}

// Phase 2: pin junction endpoints EXACTLY onto the target crack's final spine
// (both the birth point and the impact point). No overshoot, no shortfall:
// the child's V at the parent's centreline is always narrower and shallower
// than the parent's slot, so ending ON the line is flush by construction.
void FrSnapSpines(std::vector<FrCrack>& cracks)
{
	for (FrCrack& c : cracks)
	{
		if (c.fP.size() < 2)
			continue;
		if (c.bornOn >= 0 && cracks[(size_t)c.bornOn].fP.size() >= 2)
			c.fP.front() = FrClosestOnPolyline(c.fP.front(), cracks[(size_t)c.bornOn].fP);
		if (c.hitCrack >= 0 && cracks[(size_t)c.hitCrack].fP.size() >= 2)
			c.fP.back() = FrClosestOnPolyline(c.fP.back(), cracks[(size_t)c.hitCrack].fP);
	}
}

// V-profile cutters: per pair of consecutive cross-sections one convex hull
// (guaranteed-valid Manifold input whatever the turn). Cross-section is a
// pentagon: cover block above the surface + V below, width at the surface.
void FrBuildCrackCutters(const FrCrack& c, double width, double depth, double detail,
	double ns, PyRandom& rng, std::vector<m::Manifold>& cutters, const IFieldMask* mask)
{
	const std::vector<m::vec3>& P = c.fP;
	const std::vector<m::vec3>& N = c.fN;
	if (P.size() < 2)
		return;
	double total = 0.0;
	for (size_t i = 0; i + 1 < P.size(); i++)
		total += m::la::length(P[i + 1] - P[i]);
	const double ph0 = rng.Uniform(0.0, 2.0 * m::kPi);
	const double ph1 = rng.Uniform(0.0, 2.0 * m::kPi);
	const double ph2 = rng.Uniform(0.0, 2.0 * m::kPi);
	// taperLen's floor is "~4 cross-sections' worth of length" - the section
	// spacing is detail-scaled (FrFinalSpine), so the floor must scale with it
	// too, or low detail (coarse sections) leaves a fixed-length floor spanning
	// too few sections and the free-end fade collapses into one abrupt segment.
	const double taperLen = MaxD(4.0 * FR_CUT_STEP * ns / detail, FR_TAPER_FRAC * total);
	const double margin = FR_MARGIN * ns;

	std::vector<std::array<m::vec3, 5>> secs;
	secs.reserve(P.size());
	double arc = 0.0;
	for (size_t i = 0; i < P.size(); i++)
	{
		if (i > 0)
			arc += m::la::length(P[i] - P[i - 1]);
		const m::vec3& a = P[i > 0 ? i - 1 : 0];
		const m::vec3& b = P[i + 1 < P.size() ? i + 1 : P.size() - 1];
		const m::vec3 t = FrNorm(b - a);
		const m::vec3 n = FrNorm(N[i]);
		const m::vec3 bn = FrNorm(m::la::cross(n, t));
		// slow per-crack width/depth modulation (aggregate-scale variation)
		const double mMod = 1.0 + 0.18 * std::sin(2.0 * m::kPi * 2.0 * arc / total + ph0)
								+ 0.12 * std::sin(2.0 * m::kPi * 5.0 * arc / total + ph1);
		double w = width * mMod;
		double d = depth * (1.0 + 0.25 * std::sin(2.0 * m::kPi * 3.0 * arc / total + ph2));
		// Damage mask, per CROSS-SECTION. A crack network is a connected
		// partition: every crack ends on a boundary or on another crack, so
		// REMOVING one would leave its neighbours ending in mid-air and break
		// the invariant the whole module is built on. The mask therefore
		// fades a crack's width and depth - to a hairline where the field
		// reads zero - and never deletes one. Same reasoning as the buildup
		// bead, and like it this consumes no RNG (all three phase draws
		// happen above), so masking moves no other crack.
		if (mask != nullptr)
		{
			const double mf = mask->FadeScale(P[i]);
			w *= mf;
			d *= mf;
		}
		if (!c.hit)                      // free end: taper to a hairline
		{
			double fade = (total - arc) / taperLen;
			if (fade > 1.0) fade = 1.0;
			w *= MaxD(fade, 0.04);
			d *= MaxD(fade, 0.04);
		}
		const double hw = MaxD(w * 0.5, 0.02);
		const m::vec3& p = P[i];
		secs.push_back({ p - bn * hw + n * margin,
						 p + bn * hw + n * margin,
						 p + bn * hw,
						 p - n * d,
						 p - bn * hw });
	}
	for (size_t i = 0; i + 1 < secs.size(); i++)
	{
		std::vector<m::vec3> pts10;
		pts10.reserve(10);
		for (int k = 0; k < 5; k++) pts10.push_back(secs[i][(size_t)k]);
		for (int k = 0; k < 5; k++) pts10.push_back(secs[i + 1][(size_t)k]);
		cutters.push_back(m::Manifold::Hull(pts10));
	}
}

void FrSampleAtArc(const std::vector<m::vec3>& P, const std::vector<m::vec3>& N,
	double s, m::vec3& pos, m::vec3& tan, m::vec3& nrm)
{
	double acc = 0.0;
	for (size_t i = 0; i + 1 < P.size(); i++)
	{
		const double L = m::la::length(P[i + 1] - P[i]);
		if (acc + L >= s || i + 2 == P.size())
		{
			tan = FrNorm(P[i + 1] - P[i]);
			double lt = s - acc;
			if (lt < 0.0) lt = 0.0;
			if (lt > L) lt = L;
			pos = P[i] + tan * lt;
			nrm = FrNorm(N[i]);
			return;
		}
		acc += L;
	}
	pos = P.back();
	tan = FrNorm(P.back() - P[P.size() - 2]);
	nrm = FrNorm(N.back());
}

// Spalling in RUNS: several overlapping chips marching along a stretch of the
// crack on the same shoulder side (isolated chips read as postage stamps).
// Near exposed OBJECT edges the runs get bigger and longer - rim crumble.
// Chips NEVER touch the crack endpoints (user requirement): events keep a
// margin from both ends, every chip's along-crack footprint is clamped inside
// it, and cracks too short for the margin get no chips at all.
// The mask gates the chips ELEMENT BY ELEMENT (KeepW), not by the continuous
// fade the crack itself takes: a spall chip is a discrete element like a Chips
// tab chip, and fading one leaves a shrunken chip sitting in a region the user
// asked to keep clean. `chipIdx` runs across ALL cracks so which chips survive
// does not depend on how many earlier ones did.
void FrSpallOnCrack(const FrCrack& c, double width, double chipPerLen,
	double chipSize, double chipDepth, const std::vector<m::vec3>& edgePts,
	double ns, PyRandom& rng, double detail, double rimSoft,
	const IFieldMask* mask, int32_t maskStream, Int32& chipIdx,
	std::vector<m::Manifold>& cutters)
{
	// chips must sit on the line that is actually CARVED: the final spine
	// (smoothed + relief + junction-snapped), not the raw walk - the two
	// diverge by 1-2 units, which breaks the thin-blade and endpoint-margin
	// guarantees
	const bool haveSpine = c.fP.size() >= 2;
	const std::vector<m::vec3>& P = haveSpine ? c.fP : c.pts;
	const std::vector<m::vec3>& N = haveSpine ? c.fN : c.nrms;
	if (P.size() < 2)
		return;
	double total = 0.0;
	for (size_t i = 0; i + 1 < P.size(); i++)
		total += m::la::length(P[i + 1] - P[i]);
	// stochastic rounding of the fractional event: plain (int) truncation
	// gives every crack under 100/amount units EXACTLY zero events, silencing
	// whole dense shatter levels (L3 cracks are short by design)
	const double evExp = total * chipPerLen;
	int nEv = (int)evExp;
	if (rng.Random() < evExp - (double)nEv)
		nEv++;
	for (int k = 0; k < nEv; k++)
	{
		// draw the event first (fixed RNG consumption per event), then apply
		// the end margin; an event too close to an endpoint is skipped
		const double sRaw = total * rng.Random();
		m::vec3 pEv, tEv, nEv_;
		FrSampleAtArc(P, N, sRaw, pEv, tEv, nEv_);
		double prox = 0.0;
		if (!edgePts.empty())
		{
			double dMin = std::numeric_limits<double>::infinity();
			for (const m::vec3& e : edgePts)
			{
				const double dd = m::la::length(e - pEv);
				if (dd < dMin) dMin = dd;
			}
			prox = std::exp(-dMin / (FR_CORNER_SCALE * 1.7 * ns));
		}
		const double boost = 1.0 + FR_SPALL_EDGE_BOOST * prox;
		const int run = (int)std::nearbyint(rng.Uniform(FR_SPALL_RUN_MIN, FR_SPALL_RUN_MAX) * boost);
		const double sideSign = rng.Random() < 0.5 ? 1.0 : -1.0;
		// event margin: worst-case run spread plus one chip half-extent
		const double mEv = chipSize * boost * 2.2;
		if (total <= 2.0 * mEv)
			continue;
		const double s = sRaw < mEv ? mEv : (sRaw > total - mEv ? total - mEv : sRaw);
		for (int j = 0; j < run; j++)
		{
			// The size factor is ALSO the tessellation ratio, so keep it rather
			// than recovering it as size / (chipSize * 1.4 * boost): that form
			// divides two products, needs a zero guard, and cancels chipSize
			// and boost algebraically but not bit-exactly.
			//
			// Measured, so it is not mistaken for a fix: rewriting it this way
			// changed NOTHING on either host. The float32/float64 property
			// difference behind the two divergent Blender mirrors sits in the
			// parameters, not in the shape of this expression.
			const double sizeFactor = 0.6 + 0.8 * rng.Random();
			const double size = chipSize * sizeFactor * boost;
			// clamp the chip's own footprint [sj - size, sj + size] clear of
			// both endpoints, with a little air on top
			const double mChip = size * 1.15;
			if (total <= 2.0 * mChip)
				continue;
			double sj = s + (j - run * 0.5) * size * 0.85;
			if (sj < mChip) sj = mChip;
			if (sj > total - mChip) sj = total - mChip;
			m::vec3 p0, t, n;
			FrSampleAtArc(P, N, sj, p0, t, n);
			const m::vec3 side = FrNorm(m::la::cross(n, t)) * sideSign;
			const double su = size;
			const double sv = size * rng.Uniform(FR_SPALL_ASP_MIN, FR_SPALL_ASP_MAX);
			// clamp the lateral offset so the chip always straddles the slot;
			// otherwise a paper-thin BLADE of material survives between the
			// scoop wall and the V wall and reads as a black fin
			double offMag = size * rng.Uniform(FR_SPALL_OFF_MIN, FR_SPALL_OFF_MAX);
			const double offCap = MaxD(0.0, sv - width * 0.7);
			if (offMag > offCap) offMag = offCap;
			p0 = p0 + side * offMag;
			const double depth = chipDepth * (0.7 + 0.6 * rng.Random());
			// Measured against its own maximum factor (1.4), so chipSize and
			// boost never enter and the ratio is the random factor alone,
			// spanning 0.43 to 1.0. Nothing object-derived, nothing
			// host-dependent, and no divisor that can be zero.
			int domeSeg = 0, outlineN = 0;
			CutterSegs(detail, sizeFactor / 1.4, domeSeg, outlineN);
			// Damage mask, AFTER every draw above so the RNG stream is
			// identical whether or not a field is linked. SpallCutter draws the
			// outline harmonics itself, so a masked chip is still BUILT and
			// then dropped - skipping the call would move every later chip.
			bool masked = false;
			double sizeScale = 1.0;
			if (mask != nullptr)
			{
				const double w0 = mask->WeightIfUsed(p0);   // one sample serves both
				masked = !mask->KeepW(w0, chipIdx, maskStream);
				sizeScale = mask->SizeScaleW(w0);
				// scaled to nothing is a degenerate cutter, not a tiny chip
				if (sizeScale <= 1e-3)
				{
					masked = true;
					sizeScale = 1e-3;
				}
			}
			chipIdx++;
			m::Manifold cut = SpallCutter(p0, t, n, su * sizeScale, sv * sizeScale,
				depth * sizeScale, rng, domeSeg, outlineN, rimSoft);
			if (!masked)
				cutters.push_back(std::move(cut));
		}
	}
}

} // anonymous namespace

namespace edgy {

// Stage A-C orchestrator: network on the triangle mesh, final spines with
// exact junction snapping, V-cutters + spall runs. Networks draw from
// seed+7000, spalls from seed+7001, subdivision passes from seed+7002, so
// toggling a level's chips (or its Subdivide count) never moves the others.
// Subdivide (ids 1111-1113): k additional refinement PASSES after a level's
// normal cracks are done. Each pass targets N = the level's own crack count so
// far (normal cracks + earlier passes), so k passes double the level's cell
// count k times. A DENSIFIER, not an equalizer: nucleation is arc-length-
// weighted ON the level's OWN crack points (`allPoints` stores each entry's
// `gen` and FrRegisterCrack drops one entry roughly every FR_STEP of walked
// length, so a longer crack already contributes proportionally more entries),
// and a crack is only ACCEPTED when the next boundary in its heading is
// already close - the same FrFreeRun probe the shatter levels use - so
// subdivision only splits the level's already-small tiles and leaves big open
// faces alone. No corner bias. Own RNG stream (rngSubdiv, seed+7002), so
// subdiv 0 leaves the network/spall streams bit-identical.
// Never reintroduce an area-weighted draw here (it split the calm big faces).
static void FrSubdivideLevel(const FrTriMesh& mesh, FrHash& skel, const FrHash& edgeHash,
	const std::vector<bool>* avoidTri, std::vector<FrEntry>& allPoints,
	std::vector<FrCrack>& cracks, Int32 g, Int32 subdivPasses, double ns, double safetyCap,
	const EdgyParams& params, const EdgyHost& host, PyRandom& rngSubdiv)
{
	// FROZEN ceiling: measured ONCE from the BASE network (the level's
	// cracks as normal growth left them), then reused for every pass.
	// Recomputing it per pass lets short subdivision cracks drag the
	// median down and starve later passes - refinement targets the base
	// network's dense zones, so the goalposts must not move once
	// subdivision starts.
	std::vector<double> baseLens;
	for (const FrCrack& c : cracks)
	{
		if (c.gen != g)
			continue;
		double len = 0.0;
		for (size_t i = 0; i + 1 < c.pts.size(); i++)
			len += m::la::length(c.pts[i + 1] - c.pts[i]);
		baseLens.push_back(len);
	}
	if (!baseLens.empty())   // guard: nothing accepted for this level - no-op
	{
		std::sort(baseLens.begin(), baseLens.end());
		const double freeRunCeiling = 1.5 * baseLens[baseLens.size() / 2];
		// post-growth RESULT gate: the pre-growth probe is
		// a straight-line corridor (near_ = 1.6x FR_SNAP_R) wider than
		// FrGrowCrack's actual snap radius, and heading jitter/kinks can
		// steer around a boundary that looked close on the probe - an
		// accepted crack can still escape and legally complete far
		// across a big face. Cap the ACTUALLY-GROWN length too, closing
		// the leak regardless of which mechanism let it through.
		const double resultCeiling = 2.0 * freeRunCeiling;
		// local march/probe stride: a dense
		// shatter cluster's cells can be only a few FR_STEP*ns wide, so
		// the default stride both (a) lets a crack complete in 1-3
		// points - below the no-whisker floor of 4 - and (b) lets
		// FrFreeRun's probe jump clean over a near boundary and
		// mis-measure the run as longer than it is (false-long ->
		// wrongly gate-rejected). Never coarser than the normal stride.
		double subdivStep = freeRunCeiling / 8.0;
		if (subdivStep < 0.5 * ns) subdivStep = 0.5 * ns;
		if (subdivStep > FR_STEP * ns) subdivStep = FR_STEP * ns;

		for (int pass = 0; pass < subdivPasses; pass++)
		{
			// each pass doubles the level's cell count, so these are the
			// slowest passes of all - report them individually
			HostStatus(host, "fracture level " + std::to_string(g)
				+ " subdivide " + std::to_string(pass + 1)
				+ "/" + std::to_string(subdivPasses), 30 + g * 5);
			Int32 levelSoFar = 0;
			for (const FrCrack& c : cracks)
				if (c.gen == g)
					levelSoFar++;
			std::vector<size_t> levelPtIdx;
			for (size_t i = 0; i < allPoints.size(); i++)
				if (allPoints[i].gen == g)
					levelPtIdx.push_back(i);

			const Int32 passTarget = levelSoFar;
			const Int32 passBudget = passTarget * 10;
			Int32 passAccepted = 0, passAttempts = 0;
			while (passAccepted < passTarget && passAttempts < passBudget)
			{
				passAttempts++;
				// arc-length-anchored nucleation: a random point already
				// registered on one of the level's own cracks (any
				// gen==g crack, including earlier subdivision passes)
				const FrEntry& ent = allPoints[levelPtIdx[(size_t)FrRandRange(rngSubdiv, (int)levelPtIdx.size())]];
				const m::vec3 n0 = ent.nrm;
				m::vec3 side = FrNorm(m::la::cross(n0, ent.tan));
				if (rngSubdiv.Random() < 0.5)
					side = side * -1.0;
				const m::vec3 pos0 = ent.pos;
				const Int32 tri0 = ent.tri;
				const Int32 parent = ent.crack;
				const m::vec3 dir0 = RotAxis(side, n0,
					rngSubdiv.Uniform(-FR_START_JIT_DEG, FR_START_JIT_DEG) * m::kPi / 180.0);

				// crowding guard: check RIGHT AT the nucleation point, not
				// projected ahead - a probe-ahead point almost always lands
				// on the tile's FAR wall in a dense cluster (the correct,
				// intended target for the free-run gate below to find), so it
				// rejects legitimate "grow into this small tile" starts as if
				// they were duplicates. Radius is FR_SNAP_R*ns, the system's
				// own "coincident" distance - literally "another crack sits
				// right here", nothing more.
				const double room = FR_SNAP_R * ns;
				FrEntry qr;
				double qrd = 0.0;
				if (skel.Nearest(pos0, room, &n0,
						[&](const FrEntry& e) { return e.crack == parent; }, qr, qrd))
					continue;

				// densify gate: only where the next boundary in this
				// heading is already close - rejected attempts are
				// discarded right here, never grown (the shatter
				// no-whiskers precedent)
				const double run = FrFreeRun(skel, edgeHash, pos0, dir0, parent, n0, ns, safetyCap, subdivStep);
				if (run > freeRunCeiling)
					continue;

				FrCrack c;
				c.gen = g;
				c.bornOn = parent;
				// curveLen is the ceiling too - subdivision
				// cracks are short by design, so their arc budget should
				// be local, not the whole-mesh passCellG scale
				FrGrowCrack(mesh, skel, edgeHash, cracks, avoidTri, tri0, pos0, dir0,
					(Int32)cracks.size(), parent, safetyCap, 2.6 * freeRunCeiling,
					FR_SIGMA_DEG * params.fractDispStrength * m::kPi / 180.0,
					ns, rngSubdiv, c, subdivStep);
				// a grown-but-uncompleted crack is a whisker - discard it
				// too (the shatter no-whiskers precedent, post-growth)
				if (c.pts.size() < 4 || !c.hit)
					continue;
				// escape-leak gate: cap the crack that
				// ACTUALLY got grown, not just what the probe promised
				double grownLen = 0.0;
				for (size_t i = 0; i + 1 < c.pts.size(); i++)
					grownLen += m::la::length(c.pts[i + 1] - c.pts[i]);
				if (grownLen > resultCeiling)
					continue;
				FrRegisterCrack(skel, allPoints, c, (Int32)cracks.size());
				cracks.push_back(std::move(c));
				passAccepted++;
			}
			if (passAccepted < passTarget)
				HostLog(host, "[Edgy] Fracture level " + std::to_string(g)
					+ " subdivide pass " + std::to_string(pass + 1) + ": placed "
					+ std::to_string(passAccepted) + " of " + std::to_string(passTarget)
					+ " cracks (out of room)");
		}
	}
}

void PlaceFracture(MeshView meshView, const EVec* pts,
	const std::vector<EVec>& normals, const std::vector<Chain>& chains,
	const EdgyParams& params, const EdgyHost& host,
	const std::vector<bool>* avoidPoly,
	const std::vector<std::vector<EVec>>* guideSplines,
	std::vector<m::Manifold>& crackCutters,
	std::vector<Int32>& crackLevels, std::vector<m::Manifold>& spallCutters)
{
	// Guide Splines (id 1191) are cracks in their own right, so the module has
	// work to do even with every level's Amount at 0 - that IS the "only the
	// drawn crack" workflow.
	const bool haveGuides = guideSplines != nullptr && !guideSplines->empty();
	if (!haveGuides && params.fract[0].amount <= 0 && params.fract[1].amount <= 0
		&& params.fract[2].amount <= 0)
		return;

	FrTriMesh mesh;
	FrBuildTriMesh(meshView, mesh);
	if (mesh.tris.empty() || mesh.area <= 0.0)
		return;
	// avoid region mapped onto the working triangles via their source polygon
	std::vector<bool> avoidTriV;
	const std::vector<bool>* avoidTri = nullptr;
	if (avoidPoly != nullptr)
	{
		avoidTriV.resize(mesh.tris.size(), false);
		for (size_t t = 0; t < mesh.tris.size(); t++)
		{
			const Int32 src = mesh.tris[t].src;
			if (src >= 0 && src < (Int32)avoidPoly->size())
				avoidTriV[t] = (*avoidPoly)[(size_t)src];
		}
		avoidTri = &avoidTriV;
	}
	const double ns = FrNetScale(mesh.area);
	const EdgyPoly* polysR = meshView.polys;

	// exposed-edge samples: nucleation sources, bias targets, closure targets
	struct FrEdgeSample { m::vec3 pos, tan; Int32 faces[2]; };
	std::vector<FrEdgeSample> edgeSamples;
	std::vector<m::vec3> edgePts;
	std::map<std::pair<Int32, Int32>, ExposedEdge*> emap = BuildEdgeMap(chains);
	std::vector<m::vec3> objCorners;
	for (const Chain& ch : chains)
	{
		const std::vector<Int32>& P = ch.points;
		if (P.size() >= 2 && P.front() != P.back())
		{
			// open chains split at mesh corners; their endpoints ARE the
			// object corners (level-1 corner-bias targets)
			objCorners.push_back(pts[P.front()]);
			objCorners.push_back(pts[P.back()]);
		}
		for (size_t i = 0; i + 1 < P.size(); i++)
		{
			const m::vec3 pa = pts[P[i]], pb = pts[P[i + 1]];
			const double L = m::la::length(pb - pa);
			if (L < 1e-9)
				continue;
			const m::vec3 tan = (pb - pa) / L;
			auto it = emap.find(EdgeKey(P[i], P[i + 1]));
			Int32 f0 = -1, f1 = -1;
			if (it != emap.end())
			{
				for (const auto& r : it->second->reprs)
				{
					if (f0 < 0) f0 = r.first;
					else if (r.first != f0 && f1 < 0) f1 = r.first;
				}
			}
			const int nS = MaxI(1, (int)(L / (FR_EDGE_SAMPLE * ns)));
			for (int k = 0; k < nS; k++)
			{
				FrEdgeSample s;
				s.pos = pa + (pb - pa) * ((k + 0.5) / nS);
				s.tan = tan;
				s.faces[0] = f0;
				s.faces[1] = f1;
				edgeSamples.push_back(s);
				edgePts.push_back(s.pos);
			}
		}
	}

	auto faceCenter = [&](Int32 face)
	{
		const EdgyPoly& cp = polysR[face];
		m::vec3 c = pts[cp.a] + pts[cp.b] + pts[cp.c];
		double n = 3.0;
		if (cp.c != cp.d) { c = c + pts[cp.d]; n = 4.0; }
		return c / n;
	};
	auto faceArea = [&](Int32 face)
	{
		const EdgyPoly& cp = polysR[face];
		const m::vec3 a = pts[cp.a], b = pts[cp.b], cc = pts[cp.c];
		double ar = m::la::length(m::la::cross(b - a, cc - a)) * 0.5;
		if (cp.c != cp.d)
		{
			const m::vec3 d = pts[cp.d];
			ar += m::la::length(m::la::cross(cc - a, d - a)) * 0.5;
		}
		return ar;
	};

	PyRandom rngNet((uint32_t)(params.seed + 7000));
	// Subdivide (ids 1111-1113): own stream, so subdiv 0
	// never perturbs the network/spall draw sequences above and below.
	PyRandom rngSubdiv((uint32_t)(params.seed + 7002));
	FrHash skel;
	skel.cell = FR_ATTRACT_R * ns;
	FrHash edgeHash;                    // exposed edges as island boundaries
	edgeHash.cell = FR_ATTRACT_R * ns;
	for (const m::vec3& p : edgePts)
	{
		FrEntry e;
		e.pos = p;
		edgeHash.Add(e);
	}
	std::vector<FrEntry> allPoints;
	std::vector<FrCrack> cracks;

	// Guide Splines (id 1191): the cracks the user DREW, laid down BEFORE any
	// nucleation and registered in the same skeleton. That order is the whole
	// point - a grown crack then ENDS on a drawn one instead of running
	// through it, and levels 2 and 3 nucleate on it like on any level-1 crack,
	// so they partition the islands the drawn shape created. No RNG draw
	// happens in here.
	if (haveGuides)
	{
		const double guideStep = FR_CUT_STEP * ns / params.fractDetail;
		for (const std::vector<EVec>& guide : *guideSplines)
		{
			FrCrack c;
			c.gen = 1;
			if (!FrGuidedCrack(mesh, guide, guideStep, c))
				continue;
			FrRegisterCrack(skel, allPoints, c, (Int32)cracks.size());
			cracks.push_back(std::move(c));
		}
		if (cracks.empty())
			HostLog(host, "[Edgy] Fracture: no guide spline reached the mesh");
	}

	for (Int32 g = 1; g <= 3; g++)
	{
		const auto& lvl = params.fract[(size_t)(g - 1)];
		const Int32 target = lvl.amount;
		if (target <= 0)
			continue;
		// the crack network is by far the longest stretch inside the "placing
		// chips" phase (30-60%), so it reports its own progress per level
		HostStatus(host, "fracture level " + std::to_string(g)
			+ " (" + std::to_string(target) + " cracks)", 30 + g * 5);
		const double cellG = std::sqrt(mesh.area / MaxD(1.0, (double)target));
		// runaway guard only - completion (hitting a crack or an edge) is what
		// actually ends a crack, never a length budget
		const double safetyCap = 2.0 * std::sqrt(mesh.area);
		const double bias = lvl.bias;
		const std::vector<m::vec3>* cornerSrc = &objCorners;
		std::vector<m::vec3> lvlCorners;
		if (g > 1)
		{
			// junction corners of the previous level: attached endpoints
			for (const FrCrack& c : cracks)
			{
				if (c.gen != g - 1)
					continue;
				lvlCorners.push_back(c.pts.front());
				if (c.hit)
					lvlCorners.push_back(c.pts.back());
			}
			cornerSrc = &lvlCorners;
		}

		// candidate pool: edge samples + points on earlier-level cracks. The
		// corner bias is a DRAW bias (with probability = bias the candidate
		// comes from the corner-zone subset) - an acceptance gate gets
		// outvoted by the uniform pool and never clusters.
		struct Cand { bool edge; size_t idx; };
		std::vector<Cand> cand;
		for (size_t i = 0; i < edgeSamples.size(); i++)
			cand.push_back({ true, i });
		for (size_t i = 0; i < allPoints.size(); i++)
			if (allPoints[i].gen < g)
				cand.push_back({ false, i });
		if (cand.empty())
			continue;
		std::vector<size_t> cornerIdx;
		if (bias > 0.0 && !cornerSrc->empty())
		{
			const double reach = 1.5 * FR_CORNER_SCALE * ns;
			for (size_t i = 0; i < cand.size(); i++)
			{
				const m::vec3 p = cand[i].edge ? edgeSamples[cand[i].idx].pos
											   : allPoints[cand[i].idx].pos;
				for (const m::vec3& cc : *cornerSrc)
				{
					if (m::la::length(cc - p) < reach)
					{
						cornerIdx.push_back(i);
						break;
					}
				}
			}
		}

		// shatter zones SELF-DENSIFY: the first mini crack of a cluster only
		// passes the gate where geometry already offers a close boundary, and
		// every accepted crack widens the acceptable zone around it - so the
		// high-bias levels need a much larger attempt budget to let clusters
		// grow from their nuclei
		Int32 accepted = 0, attempts = 0;
		const Int32 budget = target * (lvl.bias >= FR_SHATTER_BIAS ? FR_ATTEMPT_BUDGET_SHATTER : FR_ATTEMPT_BUDGET_NORMAL);
		while (accepted < target && attempts < budget)
		{
			attempts++;
			const Cand& pick = (bias > 0.0 && !cornerIdx.empty() && rngNet.Random() < bias)
				? cand[cornerIdx[(size_t)FrRandRange(rngNet, (int)cornerIdx.size())]]
				: cand[(size_t)FrRandRange(rngNet, (int)cand.size())];

			Int32 tri0 = -1, parent = -1;
			m::vec3 pos0, dir0, n0;
			bool fromEdge = pick.edge;
			m::vec3 edgeOrigin;
			if (fromEdge)
			{
				const FrEdgeSample& s = edgeSamples[pick.idx];
				const Int32 nFaces = s.faces[1] >= 0 ? 2 : (s.faces[0] >= 0 ? 1 : 0);
				if (nFaces == 0)
					continue;
				// pick the adjacent face AREA-weighted: on a thin slab a 50/50
				// pick wastes half of all cracks as short nubs on the narrow
				// side faces (with completion semantics they die at the next
				// rim almost immediately)
				Int32 face = s.faces[0];
				if (nFaces == 2)
				{
					const double a0 = faceArea(s.faces[0]);
					const double a1 = faceArea(s.faces[1]);
					if (rngNet.Random() * (a0 + a1) >= a0)
						face = s.faces[1];
				}
				n0 = FrNorm(normals[face]);
				dir0 = FrNorm(m::la::cross(n0, s.tan));
				if (m::la::dot(dir0, faceCenter(face) - s.pos) < 0.0)
					dir0 = dir0 * -1.0;
				pos0 = s.pos + dir0 * (FR_STEP * ns * 0.25);
				tri0 = FrTriOfFacePoint(mesh, face, pos0);
				if (avoidTri != nullptr && (*avoidTri)[(size_t)tri0])
					continue;   // no nucleation into the avoid region
				edgeOrigin = s.pos;
			}
			else
			{
				const FrEntry& ent = allPoints[pick.idx];
				n0 = ent.nrm;
				m::vec3 side = FrNorm(m::la::cross(n0, ent.tan));
				if (rngNet.Random() < 0.5)
					side = side * -1.0;
				pos0 = ent.pos;
				tri0 = ent.tri;
				dir0 = side;
				parent = ent.crack;
			}
			dir0 = RotAxis(dir0, n0,
				rngNet.Uniform(-FR_START_JIT_DEG, FR_START_JIT_DEG) * m::kPi / 180.0);

			// corner proximity relaxes the room check and shortens the crack;
			// the clustering itself comes from the biased draw above
			double proxC = 0.0;
			if (!cornerSrc->empty())
			{
				double dc = std::numeric_limits<double>::infinity();
				for (const m::vec3& cc : *cornerSrc)
				{
					const double dd = m::la::length(cc - pos0);
					if (dd < dc) dc = dd;
				}
				proxC = std::exp(-dc / (FR_CORNER_SCALE * ns));
			}
			// room check: near a biased corner the requirement SHRINKS -
			// shatter zones are dense on purpose. (Euclidean probe: a
			// shortcut, fine on flat-ish regions.)
			const double room = cellG * 0.45 * (1.0 - 0.75 * bias * proxC);
			const m::vec3 probe = pos0 + dir0 * (room * 1.2);
			FrEntry q;
			double qd = 0.0;
			if (skel.Nearest(probe, room, &n0,
					[&](const FrEntry& e) { return e.crack == parent; }, q, qd))
				continue;

			// SHATTER GATE, high bias only (>= 0.65): the crack may only start
			// where the next boundary in its heading is already close, so the
			// level makes many MINI cells at borders/junctions instead of
			// medium cells everywhere. Mid and low bias must not be gated -
			// subdividing big islands is exactly their job.
			const Bool shatter = bias >= FR_SHATTER_BIAS;
			const double probeCap = 2.6 * cellG;
			// Only the shatter gate and the shatter leash read `run`, and
			// FrFreeRun consumes no RNG (:376), so skipping it on the other
			// levels is free and changes no golden. Product defaults are bias
			// 0.0 / 0.5 / 0.85, so levels 1 and 2 used to pay a full corridor
			// probe per nucleation attempt and use nothing.
			const double run = shatter
				? FrFreeRun(skel, edgeHash, pos0, dir0, parent, n0, ns, probeCap)
				: 0.0;
			if (shatter)
			{
				const double gate = cellG * (2.6 - 2.2 * bias);
				if (run > gate)
					continue;
			}

			// Completion, not a length budget, ends a crack. Shatter cracks
			// still get a generous leash (a MISSED nearby boundary must not
			// turn a mini crack into an island-crossing arc - the closure
			// pass catches the leashed end in the dense zone); the arc budget
			// stays on the stable level scale, or short expected runs would
			// concentrate the whole curve into circles.
			const double leash = shatter
				? MaxD(run * 2.5, 8.0 * FR_STEP * ns)
				: safetyCap;
			FrCrack c;
			c.gen = g;
			c.bornOn = parent;
			FrGrowCrack(mesh, skel, edgeHash, cracks, avoidTri, tri0, pos0, dir0,
				(Int32)cracks.size(), parent, leash, 2.6 * cellG,
				FR_SIGMA_DEG * params.fractDispStrength * m::kPi / 180.0,
				ns, rngNet, c);
			if (c.pts.size() < 4)
				continue;
			// a shatter crack that MISSED its nearby boundary (leash fired,
			// no hit) would register as a dangling whisker - discard it and
			// let the attempt budget try another spot. Shatter levels contain
			// only COMPLETED mini cells this way.
			if (shatter && !c.hit)
				continue;
			if (fromEdge)
			{
				// edge-nucleated: reach visibly OUT of the rim, no start gap
				c.pts.insert(c.pts.begin(), edgeOrigin - dir0 * 1.5 * ns);
				c.nrms.insert(c.nrms.begin(), c.nrms.front());
				c.tris.insert(c.tris.begin(), c.tris.front());
			}
			FrRegisterCrack(skel, allPoints, c, (Int32)cracks.size());
			cracks.push_back(std::move(c));
			accepted++;
		}
		if (accepted < target)
			HostLog(host, "[Edgy] Fracture level " + std::to_string(g) + ": placed "
				+ std::to_string(accepted) + " of " + std::to_string(target)
				+ " cracks (out of room)");

		// Subdivide (ids 1111-1113): k additional refinement PASSES after this
		// level's normal cracks are done - see FrSubdivideLevel above for the
		// densifier semantics and its own RNG stream.
		if (lvl.subdiv > 0)
			FrSubdivideLevel(mesh, skel, edgeHash, avoidTri, allPoints, cracks, g, lvl.subdiv,
				ns, safetyCap, params, host, rngSubdiv);
	}
	FrCloseFreeEnds(cracks, skel, edgePts, ns);

	// final spines, exact junction snapping, then the solids
	for (FrCrack& c : cracks)
		FrFinalSpine(c, params.fract[(size_t)(c.gen - 1)].width,
			params.fractDispStrength, params.fractDispScale, params.fractDetail,
			ns, rngNet);
	FrSnapSpines(cracks);
	for (const FrCrack& c : cracks)
	{
		const size_t before = crackCutters.size();
		FrBuildCrackCutters(c, params.fract[(size_t)(c.gen - 1)].width,
			params.fract[(size_t)(c.gen - 1)].depth * params.fractDepthMult,
			params.fractDetail, ns, rngNet, crackCutters, params.mask);
		for (size_t i = before; i < crackCutters.size(); i++)
			crackLevels.push_back(c.gen - 1);
	}

	// spall chips on their own stream: chip toggles never move a crack
	PyRandom rngSpall((uint32_t)(params.seed + 7001));
	Int32 spallIdx = 0;   // running across all cracks, see FrSpallOnCrack
	for (const FrCrack& c : cracks)
	{
		const auto& lvl = params.fract[(size_t)(c.gen - 1)];
		if (!lvl.chips || lvl.chipAmount <= 0.0)
			continue;
		// spall tessellation rides the fracture module's OWN Detail (id 1110),
		// not the Chips tab's - a deliberate semantic break: Chips Detail
		// never affects fracture chips.
		FrSpallOnCrack(c, lvl.width, lvl.chipAmount / 100.0, lvl.chipSize,
			lvl.chipDepth, edgePts, ns, rngSpall, params.fractDetail,
			params.fractRimSoft, params.mask, params.seed + 7001, spallIdx,
			spallCutters);
	}
}

} // namespace edgy

EDGY_NS_MACRO_END
