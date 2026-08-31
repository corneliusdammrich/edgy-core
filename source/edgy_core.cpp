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
// Manifold first: c4d.h pulls in windows.h, whose min/max macros break
// manifold's headers if they land after it.
#include "manifold/manifold.h"

#include "edgy_core.h"   // brings in c4d.h (C4D builds only), edgy_host.h -> IFieldMask
#include "py_random.h"
#include "edgy_internal.h"
#include "edgy_bvh.h"    // EdgyBVH - own ray probe, replaces GeRayCollider
#include "edgy_adjacency.h"  // EdgyAdjacency - own adjacency, replaces Neighbor
#include "edgy_noise.h"  // EdgyNoise - own Perlin, replaces C4D Noise()
#include "obreaker.h"    // BREAKER_MODE_* - the Breaker's own id space
#include "oedgy.h"       // EDGY_TOPO_* - the topology cycle values

#include <vector>
#include <unordered_set>
#include <unordered_map>
#include <map>
#include <utility>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

// Set to 1 for per-phase rebuild timings in the console. Both the switch and
// the ProfClock helpers under it must stay HERE, above everything they guard,
// or every `#if EDGY_PROFILE` above them silently compiles out.
#define EDGY_PROFILE 0

#if EDGY_PROFILE
#include <chrono>
namespace
{
using ProfClock = std::chrono::steady_clock;
inline double ProfMs(ProfClock::time_point a, ProfClock::time_point b)
{
	return std::chrono::duration<double, std::milli>(b - a).count();
}
}
#endif

namespace m = manifold;

// See edgy_core.h: 2025+ SDK classic API lives in namespace cinema.
EDGY_NS_MACRO_BEGIN

using namespace edgy;   // shared internals (edgy_internal.h)

namespace
{

// --- poly_normal, Newell's method --------------------------------------------
EVec PolyNormal(const EVec* pts, const EdgyPoly& cp)
{
	Int32 idx[4];
	int k;
	if (cp.c == cp.d) { idx[0] = cp.a; idx[1] = cp.b; idx[2] = cp.c; k = 3; }
	else              { idx[0] = cp.a; idx[1] = cp.b; idx[2] = cp.c; idx[3] = cp.d; k = 4; }
	EVec n(0.0);
	for (int i = 0; i < k; i++)
	{
		const EVec& cur = pts[idx[i]];
		const EVec& nxt = pts[idx[(i + 1) % k]];
		n.x += (cur.y - nxt.y) * (cur.z + nxt.z);
		n.y += (cur.z - nxt.z) * (cur.x + nxt.x);
		n.z += (cur.x - nxt.x) * (cur.y + nxt.y);
	}
	// C4D's Vector::Normalize() computes il = 1/Sqrt(...) once and multiplies
	// (x *= il); m::la::normalize is a/length(a), true division on every
	// component - reciprocal-multiply vs. divide is not bit-identical, so this
	// mirrors Normalize()'s own operation, not just its zero-guard.
	const double L = m::la::length(n);
	if (L > 0)
		n = n * (1.0 / L);
	return n;
}

// Per-polygon Newell normals. Pure function of the point/polygon arrays, so it
// parallelizes as-is.
std::vector<EVec> PolyNormals(const EVec* pts, const EdgyPoly* polys, Int32 vcnt)
{
	std::vector<EVec> normals((size_t)vcnt);
	EdgyParallelFor(0, (int64_t)vcnt, [&](int64_t i)
	{
		normals[(size_t)i] = PolyNormal(pts, polys[i]);
	});
	return normals;
}

// --- _turn_angle -------------------------------------------------------------
double TurnAngle(const EVec* pts, Int32 a, Int32 b, Int32 c)
{
	EVec u = pts[b] - pts[a];
	EVec v = pts[c] - pts[b];
	double lu = m::la::length(u), lv = m::la::length(v);
	if (lu == 0.0 || lv == 0.0)
		return m::kPi;
	double d = m::la::dot(u, v) / (lu * lv);
	if (d > 1.0) d = 1.0;
	if (d < -1.0) d = -1.0;
	return std::acos(d);
}

// --- detect_exposed ----------------------------------------------------------
// `normals` is the caller's per-polygon Newell normal array - the caller needs
// it anyway, and recomputing it here would cost a second full pass over the mesh.
// `skipPoly` (Breaker module) flags the polygons of a damage class whose
// INTERIOR must not produce exposed edges - a break surface is a displaced
// heightfield, so at a low edge threshold every one of its facets would read as
// an object edge and pull the whole chip distribution onto it. Its RIM (exactly
// one side flagged) stays exposed, which is the point: chips, cracks and
// buildup then reach the break exactly like any modelled edge.
// The rim ALONE - edges with exactly one side flagged - is DetectBreakRim's
// job below; it needs neither this function's whole-mesh adjacency pass nor its
// per-polygon normals, which is what makes the break rim cheap.
void DetectExposed(MeshView in, const std::vector<EVec>& normals,
	Float thresholdDeg, std::vector<ExposedEdge>& exposed,
	const EdgyHost& host, const std::vector<Bool>* skipPoly = nullptr)
{
	const Int32 vcnt = in.npolys;
	const EVec* pts = in.pts;
	const EdgyPoly* polys = in.polys;

#if EDGY_PROFILE
	const auto tn0 = ProfClock::now();
#endif
	// Own adjacency - same emitter and scan-order contract C4D's
	// `Neighbor`/`PolyInfo` imposes (see edgy_adjacency.h), which is what keeps
	// the edge ORDER, and with it every chip layout, unmoved.
	EdgyAdjacency nb;
	if (!nb.Build(in))
		return;   // no polygons: empty `exposed` degrades to passthrough
#if EDGY_PROFILE
	HostLog(host, "[EdgyPROF-nb] polys=" + std::to_string(vcnt)
		+ " nbInit=" + std::to_string(ProfMs(tn0, ProfClock::now())) + "ms");
#endif

	const double thr = thresholdDeg * m::kPi / 180.0;

	for (Int32 pi = 0; pi < vcnt; pi++)
	{
		const EdgyAdjInfo* info = nb.GetInfo(pi);
		const EdgyPoly& cp = polys[pi];
		const Int32 verts[4] = { cp.a, cp.b, cp.c, cp.d };
		for (int side = 0; side < 4; side++)
		{
			// mark == false marks the polygon that GENERATED the edge, i.e. the
			// first one to touch it in ascending scan order (edgy_adjacency.h -
			// the same contract C4D's PolyInfo::mark carries). Visiting only
			// generators hits every edge exactly once, in that order.
			if (info->mark[side])
				continue;
			const Int32 pa = verts[side], pb = verts[(side + 1) & 3];
			if (pa == pb)                       // degenerate side of a triangle
				continue;

			// the neighbour across this side is already in the adjacency info
			const Int32 f0 = pi, f1 = info->face[side];
			if (f1 < 0)                         // boundary / non-manifold -> never exposed
				continue;
			// class-aware skip: the interior of a flagged region (both sides
			// flagged) produces no exposed edge; its rim does.
			if (skipPoly != nullptr && (*skipPoly)[(size_t)f0] && (*skipPoly)[(size_t)f1])
				continue;

			const EVec& n0 = normals[f0];
			const EVec& n1 = normals[f1];
			double dot = m::la::dot(n0, n1);
			if (dot > 1.0) dot = 1.0;
			if (dot < -1.0) dot = -1.0;
			const double angle = std::acos(dot);
			if (angle <= FLAT_EPS)              // coplanar -> flat, reject
				continue;

			// convex vs concave, winding-independent
			const EdgyPoly& cp1 = polys[f1];
			const Int32 q4[4] = { cp1.a, cp1.b, cp1.c, cp1.d };
			Int32 far = pa;
			for (int qi = 0; qi < 4; qi++)
			{
				const Int32 q = q4[qi];
				if (q != pa && q != pb) { far = q; break; }
			}
			const Bool convex = m::la::dot(n0, pts[far] - pts[pa]) < 0.0;

			if (angle > thr)
			{
				ExposedEdge e;
				e.p0 = pa;
				e.p1 = pb;
				e.convex = convex;
				e.reprs.push_back({ pi, side });
					// mirror repr: the neighbour's own side carrying this edge,
					// matched by point pair. Both reprs are known right here.
				const Int32 q4b[4] = { cp1.a, cp1.b, cp1.c, cp1.d };
				for (int s2 = 0; s2 < 4; s2++)
				{
					const Int32 qa = q4b[s2], qb = q4b[(s2 + 1) & 3];
					if (qa == qb)
						continue;
					if ((qa == pa && qb == pb) || (qa == pb && qb == pa))
					{
						e.reprs.push_back({ f1, s2 });
						break;
					}
				}
				exposed.push_back(std::move(e));
			}
		}
	}
}

// The break rim, straight off the MeshGL. Everything DetectExposed needs to
// find it is already there - `breakFace` classifies each triangle, `triVerts`
// carries the adjacency - so the whole-mesh adjacency the general path builds
// is pure bookkeeping here.
//
// The prune is what makes it cheap: a rim edge belongs to a break triangle, so
// both its endpoints lie on the break patch. Marking those vertices reduces
// the mesh to the patch plus a one-triangle-wide collar before a single hash
// lookup happens; the collar's own edges are discarded by the same class test
// the general path applies.
//
// Emits EXACTLY the flagged region's rim, in the same order DetectExposed
// would have visited it if it had been asked for that subset - in the same
// ORDER - the chip layout rides on it. That means keeping DetectExposed's two
// conventions: an edge is emitted by the LOWER-index of the two triangles
// sharing it (what `PolyInfo::mark` encodes), and a triangle stored as
// CPolygon(a,b,c,c) carries its edges on sides 0, 1 and 3.
// `tris` are the WELDED triangles (see BuildWeldSlots) and `pts`/`nv` the
// welded points - never the raw MeshGL arrays. With UVs on, the break faces
// come off a numProp-3 cutter while the base carries u/v, so every rim vertex
// exists twice in the MeshGL and the edge pairing below would never match.
void DetectBreakRim(const EdgyPoly* tris, Int32 nt, Int32 nv,
	const std::vector<Bool>& breakFace,
	const EVec* pts, const std::vector<EVec>& normals,
	Float thresholdDeg, std::vector<ExposedEdge>& exposed)
{
	if (nt <= 0 || nv <= 0)
		return;

	std::vector<Bool> touched((size_t)nv, false);
	for (Int32 t = 0; t < nt; t++)
	{
		if (!breakFace[(size_t)t])
			continue;
		touched[(size_t)tris[t].a] = true;
		touched[(size_t)tris[t].b] = true;
		touched[(size_t)tris[t].c] = true;
	}

	// key -> the two sides carrying it, packed as 4*tri+side and stored
	// first-seen first, which by the ascending scan IS the generator.
	std::unordered_map<UInt64, std::pair<Int32, Int32>> cand;
	const double thr = thresholdDeg * m::kPi / 180.0;
	static const int kSide[3] = { 0, 1, 3 };   // side 2 is the degenerate c-d
	auto key = [](Int32 a, Int32 b) {
		return a < b ? ((UInt64)(UInt32)a << 32) | (UInt32)b
					 : ((UInt64)(UInt32)b << 32) | (UInt32)a;
	};

	for (int pass = 0; pass < 2; pass++)
	{
		for (Int32 t = 0; t < nt; t++)
		{
			const Int32 v[3] = { tris[t].a, tris[t].b, tris[t].c };
			if (!touched[(size_t)v[0]] && !touched[(size_t)v[1]] && !touched[(size_t)v[2]])
				continue;   // the whole-mesh cost is this test and nothing else
			for (int k = 0; k < 3; k++)
			{
				const Int32 pa = v[k], pb = v[(k + 1) % 3];
				if (pa == pb || !touched[(size_t)pa] || !touched[(size_t)pb])
					continue;
				const Int32 e0 = 4 * t + kSide[k];
				const UInt64 kk = key(pa, pb);
				if (pass == 0)
				{
					auto ins = cand.emplace(kk, std::make_pair(e0, NOTOK));
					if (!ins.second && ins.first->second.second == NOTOK)
						ins.first->second.second = e0;
					continue;
				}
				auto it = cand.find(kk);
				if (it == cand.end() || it->second.first != e0)
					continue;   // the neighbour generated this edge, not us
				if (it->second.second == NOTOK)
					continue;   // no second face: boundary, never exposed
				const Int32 f1 = it->second.second / 4, s1 = it->second.second % 4;

				const Bool b0 = breakFace[(size_t)t], b1 = breakFace[(size_t)f1];
				if (b0 == b1)
					continue;   // patch interior, or collar against collar

				const EVec& n0 = normals[(size_t)t];
				const EVec& n1 = normals[(size_t)f1];
				double dot = m::la::dot(n0, n1);
				if (dot > 1.0) dot = 1.0;
				if (dot < -1.0) dot = -1.0;
				const double angle = std::acos(dot);
				if (angle <= FLAT_EPS || angle <= thr)
					continue;

				Int32 far = pa;
				const Int32 fv[3] = { tris[f1].a, tris[f1].b, tris[f1].c };
				for (int qi = 0; qi < 3; qi++)
				{
					const Int32 q = fv[qi];
					if (q != pa && q != pb) { far = q; break; }
				}
				ExposedEdge e;
				e.p0 = pa;
				e.p1 = pb;
				e.convex = m::la::dot(n0, pts[far] - pts[pa]) < 0.0;
				e.reprs.push_back({ t, kSide[k] });
				e.reprs.push_back({ f1, s1 });
				exposed.push_back(std::move(e));
			}
		}
	}
}

// --- group_object_edges ------------------------------------------------------
void GroupObjectEdges(std::vector<ExposedEdge>& exposed, const EVec* pts,
	Float thresholdDeg, std::vector<Chain>& chains)
{
	const double turnCeiling = thresholdDeg * m::kPi / 180.0 + FLAT_EPS;

	std::unordered_map<Int32, std::vector<ExposedEdge*>> inc;
	for (auto& e : exposed)
	{
		inc[e.p0].push_back(&e);
		inc[e.p1].push_back(&e);
	}
	auto other = [](ExposedEdge* e, Int32 p) { return e->p0 == p ? e->p1 : e->p0; };

	std::unordered_set<ExposedEdge*> assigned;

	auto extend = [&](std::vector<Int32>& chainPts, std::vector<ExposedEdge*>& chainEdges,
		Int32 fromPt, Int32 curPt, bool append)
	{
		while (true)
		{
			ExposedEdge* best = nullptr;
			double bestTurn = turnCeiling;
			Int32 bestNext = -1;
			auto itInc = inc.find(curPt);
			if (itInc != inc.end())
			{
				for (ExposedEdge* e : itInc->second)
				{
					if (assigned.count(e))
						continue;
					const Int32 nxt = other(e, curPt);
					if (nxt == fromPt)
						continue;
					const double t = TurnAngle(pts, fromPt, curPt, nxt);
					if (t < bestTurn) { best = e; bestTurn = t; bestNext = nxt; }
				}
			}
			if (best == nullptr)
				return;
			assigned.insert(best);
			// Points AND edges grow at the SAME end (audit 2026-08-22, HIGH 2).
			// The backward pass used to append the edge while prepending the
			// point, so `edges` came out rotated - [seed, forward..., backward...]
			// against a `points` array in polyline order. BuildupBead and
			// PlaceBuildupCorners index the two together, so their cross-section
			// bisectors and pile directions were built from unrelated edges on
			// every open chain the backward pass touched, and the blocked-end
			// test below paired each endpoint with the wrong own edge.
			// The 180 deg rim call in RunSecondaryPass builds long chains and
			// runs this pass constantly, but was never affected: its buckets
			// are filtered `e.convex`, so `concaveInc` stays empty and the
			// blocked-end block is skipped, and its only consumer PlaceCutters
			// resolves segments through BuildEdgeMap by point pair.
			if (append)
			{
				chainEdges.push_back(best);
				chainPts.push_back(bestNext);
			}
			else
			{
				chainEdges.insert(chainEdges.begin(), best);
				chainPts.insert(chainPts.begin(), bestNext);
			}
			fromPt = curPt;
			curPt = bestNext;
		}
	};

	for (auto& seed : exposed)
	{
		if (assigned.count(&seed))
			continue;
		assigned.insert(&seed);
		const Int32 pa = seed.p0, pb = seed.p1;
		Chain ch;
		ch.points = { pa, pb };
		ch.edges = { &seed };
		extend(ch.points, ch.edges, pa, pb, true);    // grow forward end
		extend(ch.points, ch.edges, pb, pa, false);   // grow backward end
		double length = 0.0;
		for (ExposedEdge* e : ch.edges)
			length += m::la::length(pts[e->p1] - pts[e->p0]);
		ch.length = length;
		chains.push_back(std::move(ch));
	}

	// Blocked chain ends: an endpoint where a CONCAVE exposed edge (other
	// than the chain's own end edge) comes in has material past the end -
	// the surface turns and continues there, so a chip overhanging that end
	// would carve a pocket into the neighbouring face. Same veto signal the
	// corner-damage pass uses. Closed loops (front == back) have no ends.
	std::unordered_map<Int32, int> concaveInc;
	for (const ExposedEdge& e : exposed)
	{
		if (!e.convex)
		{
			concaveInc[e.p0]++;
			concaveInc[e.p1]++;
		}
	}
	if (!concaveInc.empty())
	{
		auto blocked = [&](Int32 v, const ExposedEdge* own)
		{
			auto it = concaveInc.find(v);
			if (it == concaveInc.end())
				return false;
			return it->second - (own->convex ? 0 : 1) > 0;
		};
		for (Chain& ch : chains)
		{
			if (ch.points.front() == ch.points.back())
				continue;
			ch.blockedStart = blocked(ch.points.front(), ch.edges.front());
			ch.blockedEnd   = blocked(ch.points.back(),  ch.edges.back());
		}
	}
}


// Stable perpendicular to `axis`: any non-parallel helper axis works (the
// outline is random anyway); 0.9 is the numerical-robustness threshold.
m::vec3 PerpFrame(const m::vec3& axis)
{
	const m::vec3 up = std::fabs(axis.y) < 0.9 ? m::vec3(0.0, 1.0, 0.0) : m::vec3(1.0, 0.0, 0.0);
	m::vec3 t = m::la::cross(up, axis);
	const double tl = m::la::length(t);
	return t / (tl != 0.0 ? tl : 1.0);
}

} // anonymous namespace

// Shared with edgy_fracture.cpp (declared in edgy_internal.h), so these
// two need external linkage in namespace edgy.
namespace edgy {

// --- make_spall_outline ------------------------------------------------------
m::SimplePolygon MakeSpallOutline(double su, double sv, PyRandom& rng, int n)
{
	struct H { double amp, ph; int k; };
	const int ks[3] = { 2, 3, 5 };
	H harmonics[3];
	for (int i = 0; i < 3; i++)
	{
		harmonics[i].amp = rng.Uniform(0.05, 0.13);
		harmonics[i].ph  = rng.Uniform(0.0, 2.0 * m::kPi);
		harmonics[i].k   = ks[i];
	}
	const double asym = rng.Uniform(-0.18, 0.18);

	m::SimplePolygon pts;
	pts.reserve(n);
	for (int i = 0; i < n; i++)
	{
		const double a = 2.0 * m::kPi * i / n;
		double r = 1.0;
		for (const H& h : harmonics)
			r += h.amp * std::cos(h.k * a + h.ph);
		if (r < 0.55) r = 0.55;
		const double u = std::cos(a) * su * r;
		const double v = std::sin(a) * sv * r + asym * sv * std::fabs(std::cos(a));
		pts.push_back(m::vec2(u, v));
	}
	// shoelace area; enforce CCW (positive) so FillRule::Positive keeps it
	double area = 0.0;
	for (int i = 0; i < n; i++)
	{
		const m::vec2& p = pts[i];
		const m::vec2& q = pts[(i + 1) % n];
		area += p.x * q.y - q.x * p.y;
	}
	if (area < 0.0)
		std::reverse(pts.begin(), pts.end());
	return pts;
}

// --- the chip body -----------------------------------------------------------
// The outline extruded from MARGIN above the surface down to the rim, then
// rings of the SAME outline scaled inward to the apex. Ring 0 sits at scale
// 1.0 exactly, which is what makes the rim BE the outline in every size/depth
// combination.
//
// `rimSoft` rounds the RIM OUTWARD into a fillet, so the flat surface runs
// tangentially into the chip wall instead of meeting it at an edge. The fillet
// radius is `rimSoft * depth`, so 100% turns the whole wall into the rounding
// and 0% is no fillet at all. A rounding must WIDEN the opening, never narrow
// it: an exponent on the depth profile pulls the rings INWARD while they barely
// descend, which makes the visible cavity smaller instead of softer.
// check_chip_floor case 4 pins that direction.
//
// No RNG here, deliberately - the draw count must not move or every chip
// layout shifts. Same rule as the Detail knobs (see CutterSegs).
static m::Manifold BowlCutter(const m::SimplePolygon& outline, double su, double depth,
	double rimSoft, int rings)
{
	const int n = (int)outline.size();
	if (n < 3)
		return m::Manifold();
	const int nr = MaxI(2, rings);
	// The fillet is an ellipse, not a quarter circle: its horizontal reach onto
	// the surface and its vertical drop are set independently, because they
	// answer different halves of "soft".
	//
	// RIM_SOFT_DROP caps the drop at half the depth so the bowl below it NEVER
	// vanishes. At the full depth it does, and the floor degenerates into a
	// flat disc - a machined pocket with a straight rim. A chip must keep a
	// curved floor at every slider value.
	//
	// RIM_SOFT_REACH is the wide, shallow run-out onto the surrounding face,
	// which is the part that reads as soft when you look ALONG the surface
	// rather than at the chip's profile.
	const double RIM_SOFT_DROP = 0.5;
	const double RIM_SOFT_REACH = 0.5;
	const double Rz = rimSoft * RIM_SOFT_DROP * depth;
	// f is in the outline's own scale, so the reach follows the local outline
	// radius and is wider where the chip is wider.
	const double f = rimSoft * RIM_SOFT_REACH;
	const int nf = (Rz > 1e-9 && f > 1e-9) ? MaxI(2, nr / 2) : 0;
	const double outer = 1.0 + f;

	std::vector<m::vec3> verts;
	std::vector<uint32_t> tris;
	verts.reserve((size_t)n * (size_t)(nr + nf + 1) + 2);
	tris.reserve(((size_t)4 * n + (size_t)2 * n * (nr + nf - 1)) * 3);

	// ring T: the outline at z = 0, MARGIN outside the material, so the cutter
	// breaks the surface even where the child curves away under it. At the
	// fillet's outer width, so the whole solid stays convex-walled above the
	// surface.
	for (int i = 0; i < n; i++)
		verts.push_back(m::vec3(outline[i].x * outer, outline[i].y * outer, 0.0));
	// the fillet, a quarter ELLIPSE centred at (outer, MARGIN + Rz): horizontal
	// tangent where it meets the surface, vertical where it meets the wall
	for (int j = 0; j < nf; j++)
	{
		const double th = (m::kPi * 0.5) * (double)j / (double)nf;
		const double s = outer - f * std::sin(th);
		const double z = MARGIN + Rz - Rz * std::cos(th);
		for (int i = 0; i < n; i++)
			verts.push_back(m::vec3(outline[i].x * s, outline[i].y * s, z));
	}
	// rings 0..nr-1: the bowl, from the rim (scale 1, already Rz deep) to the
	// apex. Vertical at its own rim, so it joins the fillet smoothly, and at
	// least half the depth deep whatever the slider says.
	for (int j = 0; j < nr; j++)
	{
		const double phi = (m::kPi * 0.5) * (double)j / (double)nr;
		const double s = std::cos(phi);
		const double z = MARGIN + Rz + (depth - Rz) * std::sin(phi);
		for (int i = 0; i < n; i++)
			verts.push_back(m::vec3(outline[i].x * s, outline[i].y * s, z));
	}
	const uint32_t apex = (uint32_t)verts.size();
	verts.push_back(m::vec3(0.0, 0.0, MARGIN + depth));
	const uint32_t top = (uint32_t)verts.size();
	verts.push_back(m::vec3(0.0, 0.0, 0.0));

	auto tri = [&tris](uint32_t a, uint32_t b, uint32_t c)
	{
		tris.push_back(a); tris.push_back(b); tris.push_back(c);
	};
	// top cap, fanned around the centre. MakeSpallOutline is CCW in the u/v
	// plane and +z runs INTO the material, so this winding puts the cap's
	// normal on -z, pointing out of the solid.
	for (int i = 0; i < n; i++)
		tri(top, (uint32_t)((i + 1) % n), (uint32_t)i);
	// quad strips: ring T down through the fillet rings and the bowl rings
	const int nAll = nf + nr;
	for (int j = 0; j < nAll; j++)
	{
		const uint32_t a = (uint32_t)(j * n), b = (uint32_t)((j + 1) * n);
		for (int i = 0; i < n; i++)
		{
			const uint32_t i2 = (uint32_t)((i + 1) % n);
			tri(a + (uint32_t)i, a + i2, b + i2);
			tri(a + (uint32_t)i, b + i2, b + (uint32_t)i);
		}
	}
	// last ring closes onto the apex
	const uint32_t last = (uint32_t)(nAll * n);
	for (int i = 0; i < n; i++)
		tri(last + (uint32_t)i, last + (uint32_t)((i + 1) % n), apex);

	m::MeshGL mesh;
	mesh.numProp = 3;
	mesh.vertProperties.resize(verts.size() * 3);
	for (size_t i = 0; i < verts.size(); i++)
	{
		mesh.vertProperties[i * 3 + 0] = (float)verts[i].x;
		mesh.vertProperties[i * 3 + 1] = (float)verts[i].y;
		mesh.vertProperties[i * 3 + 2] = (float)verts[i].z;
	}
	mesh.triVerts = std::move(tris);
	return m::Manifold(mesh);
}

// --- spall_cutter ------------------------------------------------------------
m::Manifold SpallCutter(const m::vec3& p0, const m::vec3& tangent, const m::vec3& nout,
	double su, double sv, double depth, PyRandom& rng, int domeSeg, int outlineN,
	double rimSoft)
{
		// No depth clamp: ring 0 IS the surface, so a cutter can never sit
		// wholly inside the material and carve a sealed invisible cavity.
	const m::SimplePolygon outline = MakeSpallOutline(su, sv, rng, outlineN);
	m::Manifold cutter = BowlCutter(outline, su, depth, rimSoft, domeSeg);

	m::vec3 ev = m::la::cross(nout, tangent);
	const double evL = m::la::length(ev);
	ev = ev / (evL != 0.0 ? evL : 1.0);
	const double tilt = rng.Uniform(-TILT_DEG, TILT_DEG) * m::kPi / 180.0;
	const m::vec3 ev_t = RotAxis(ev, tangent, tilt);
	const m::vec3 z_t = RotAxis(nout * -1.0, tangent, tilt);
	const m::vec3 t = p0 + nout * MARGIN;
	// 3x4 [tangent | ev_t | z_t | t] as manifold column-major mat3x4
	const m::mat3x4 M(tangent, ev_t, z_t, t);
	return cutter.Transform(M);
}

} // namespace edgy

namespace
{
// Outward normal of an exposed edge = normalized sum of its adjacent face
// normals; for a CONCAVE edge this points into the open wedge. The sorted
// unique-face order is load-bearing: it fixes the summation order, and with it
// the chip layout, bit for bit.
m::vec3 EdgeOutNormal(const ExposedEdge& e, const std::vector<EVec>& normals)
{
	std::vector<Int32> faces;
	for (auto& r : e.reprs)
		if (std::find(faces.begin(), faces.end(), r.first) == faces.end())
			faces.push_back(r.first);
	std::sort(faces.begin(), faces.end());
	m::vec3 sum(0.0, 0.0, 0.0);
	for (Int32 f : faces)
		sum = sum + normals[f];
	const double L = m::la::length(sum);
	return sum / (L != 0.0 ? L : 1.0);
}

// --- organic surface crater (C++-only) ---------------------------------------
// Surface damage is NOT a spall: there is no edge to bite into, so the
// exemplar prism-and-dome shape (with its fixed 0.65 aspect and three low
// harmonics) would stamp the same lens all over the flats. Instead the cutter
// is a noise-displaced ellipsoid sitting with its CENTRE on the surface, so
// the lower half is the crater and the rim is wherever the displaced surface
// happens to cross - irregular by construction, no outline curve involved.
//
// `unit` is Manifold's unit sphere mesh, built once by the caller and reused;
// only its vertex positions change here, never its topology.
m::Manifold OrganicCutter(const m::MeshGL& unit, const m::vec3& p0, const m::vec3& nrm,
	double su, double sv, double depth, double roughOut, double roughIn,
	const EVec& noiseOffset, double spin)
{
	m::MeshGL mesh = unit;
	const Int32 np = (Int32)mesh.numProp;
	const size_t nv = mesh.vertProperties.size() / (size_t)np;
	for (size_t i = 0; i < nv; i++)
	{
		float* v = &mesh.vertProperties[i * (size_t)np];
		m::vec3 d(v[0], v[1], v[2]);
		const double len = m::la::length(d);
		if (len > 0.0)
			d = d / len;
			// Noise on the OUTLINE only: the radial scale depends on the azimuth
			// alone, so it wobbles the rim while every cross-section keeps the same
			// smooth round profile - the floor stays a clean bowl. Displacing in 3D
			// instead tears the whole body up and reads as shattered rather than
			// worn.
			// Sampled on a circle so it is periodic in the azimuth by construction,
			// with a second, finer turn for a little irregularity.
		const double a = std::atan2(d.y, d.x);
		const double ca = std::cos(a), sa = std::sin(a);
		const EVec n1(ca * 1.3 + noiseOffset.x, sa * 1.3 + noiseOffset.y, noiseOffset.z);
		const EVec n2(ca * 3.4 + noiseOffset.z, sa * 3.4 + noiseOffset.x, noiseOffset.y);
		const double r = 1.0
			+ roughOut * 0.13 * (EdgyNoise(n1) - 0.5) * 2.0
			+ roughOut * 0.05 * (EdgyNoise(n2) - 0.5) * 2.0;
		const double rr = r > 0.4 ? r : 0.4;

		// FLOOR noise, along the depth axis only and faded out toward the rim
		// (|d.z| is 0 exactly where the bowl meets the surface), so the two
		// knobs never fight: the outline one owns the rim, this one owns the
		// inside of the bowl.
		double zScale = 1.0;
		if (roughIn > 0.0)
		{
			const double fade = std::fabs(d.z);
			const EVec m1(d.x * 2.2 + noiseOffset.y, d.y * 2.2 + noiseOffset.z, d.z * 2.2 + noiseOffset.x);
			const EVec m2 = m1 * 2.6;
			zScale += roughIn * fade * (0.30 * (EdgyNoise(m1) - 0.5) * 2.0
									  + 0.12 * (EdgyNoise(m2) - 0.5) * 2.0);
			if (zScale < 0.15) zScale = 0.15;
		}
		v[0] = (float)(d.x * rr * su);
		v[1] = (float)(d.y * rr * sv);
		v[2] = (float)(d.z * zScale * depth);
	}

	// frame: z along the surface normal (so the ellipsoid's short axis is the
	// depth), x/y spun randomly so craters do not line up
	const m::vec3 t = PerpFrame(nrm);
	const m::vec3 tSpun = RotAxis(t, nrm, spin);
	const m::vec3 bSpun = m::la::cross(nrm, tSpun);
	return m::Manifold(mesh).Transform(m::mat3x4(tSpun, bSpun, nrm, p0));
}

// Local material thickness at a chip position: one ray from just inside the
// surface along the bite direction (-nout), distance to the first exit.
// Returns 0.0 when the cast misses (grazing) - callers treat that as "no cap".
double LocalThickness(const EdgyBVH* bvh, const m::vec3& p0, const m::vec3& nout, double rayLen)
{
	const double eps = 0.01;   // inset the origin so the two faces meeting at the edge cannot self-hit
	const m::vec3 origin = p0 - nout * eps;
	const m::vec3 dir(-nout.x, -nout.y, -nout.z);
	double dist = 0.0;
	if (!bvh->Raycast(origin, dir, rayLen, &dist))
		return 0.0;
	return dist + eps;
}

// Everything PlaceCutters actually reads, decoupled from EdgyParams.
struct ChipPlacement
{
	Int32 amount = 0;
	Float sizeMin = 0.0, sizeMax = 0.0, depthMin = 0.0, depthMax = 0.0;
	Float offset = 0.0, randomOffset = 0.0, detail = 1.0;
	Float stretch = 1.0, normMaxSize = 0.3;
	// Reference size for the per-cutter segment count: the largest size this
	// module can draw. ratio = clamp(drawn size / sizeRef, 0, 1).
	//
	// 0.0 means "no reference", which yields ratio 1.0 and today's counts.
	// That is the deliberate default for the same reason rimSoft is 0 and mask
	// is nullptr: the secondary pass builds this struct field by field, and a
	// field it never sets must not silently inherit one. Here the stakes are
	// higher than usual - the secondary pass must NOT measure its chips
	// against its own already-halved range (every chip would sit at ratio 1.0,
	// which is precisely the case with the most waste in it), so it sets this
	// to the PARENT module's sizeMax explicitly.
	Float sizeRef = 0.0;
	// Rim Softness. Defaults to 0 (vertical wall at the rim) so a placement
	// built field by field - the secondary pass does exactly that - cannot
	// silently inherit a value it never set.
	Float rimSoft = 0.0;
	Int32 seed = 0;
	// Damage mask. nullptr by default for the same reason rimSoft is 0: the
	// secondary pass builds a ChipPlacement field by field, and a field it
	// never sets must not silently inherit one.
	const IFieldMask* mask = nullptr;
	// false: distribute `amount` across all chains by arc length (primary
	// pass); true: place exactly `amount` cutters on EVERY chain (secondary
	// pass, "per chip" semantics - overlapping primaries merge into one
	// cavity with one rim loop)
	Bool  amountPerChain = false;

	static ChipPlacement FromParams(const EdgyParams& p)
	{
		ChipPlacement c;
		c.amount = p.amount;
		c.sizeMin = p.sizeMin;   c.sizeMax = p.sizeMax;
		c.sizeRef = p.sizeMax;
		c.depthMin = p.depthMin; c.depthMax = p.depthMax;
		c.offset = p.offset;     c.randomOffset = p.randomOffset;
		c.detail = p.detail;     c.stretch = p.stretch;
		c.normMaxSize = p.normMaxSize;
		c.rimSoft = p.chipRimSoft;
		c.seed = p.seed;
		c.mask = p.mask;
		return c;
	}
};

// --- place_cutters -----------------------------------------------------------
// Avoid Selection: keep the parts of each chain that lie OUTSIDE the region,
// as chains in their own right, so the module's Amount redistributes over what
// is left instead of being thrown away with the chain.
//
// Chain::edges IS in polyline order (edges[i] spans points[i]..points[i+1]) -
// GroupObjectEdges grows both arrays at the same end. Resolving segments by
// point pair here is therefore no longer a workaround, just the cheapest way
// to slice a chain: a sub-chain's edges have to be looked up anyway, which is
// the same reason PlaceCutters builds an edge map. An end created by a cut is
// BLOCKED: a chip must not overhang into the region it was just kept out of.
static std::vector<Chain> SplitChainsByAvoid(const std::vector<Chain>& in,
	const std::vector<bool>* avoid, const EVec* pts)
{
	if (avoid == nullptr)
		return in;
	// an all-false array (an empty selection tag) must cost nothing and must
	// not even reorder anything - byte-identity is the contract
	bool any = false;
	for (size_t i = 0; i < avoid->size() && !any; i++)
		any = (*avoid)[i];
	if (!any)
		return in;

	std::vector<Chain> out;
	for (const Chain& c : in)
	{
		std::map<std::pair<Int32, Int32>, ExposedEdge*> emap;
		for (ExposedEdge* e : c.edges)
			emap[EdgeKey(e->p0, e->p1)] = e;
		const std::vector<Int32>& P = c.points;
		const size_t nseg = P.size() > 0 ? P.size() - 1 : 0;
		auto segAvoided = [&](size_t k) {
			const auto it = emap.find(EdgeKey(P[k], P[k + 1]));
			// an unmapped segment cannot be proven inside; keep its damage
			return it != emap.end() && EdgeAvoided(*it->second, avoid);
		};
		size_t i = 0;
		while (i < nseg)
		{
			if (segAvoided(i)) { i++; continue; }
			size_t j = i;
			while (j < nseg && !segAvoided(j))
				j++;
			Chain sub;
			sub.points.assign(P.begin() + (std::ptrdiff_t)i,
				P.begin() + (std::ptrdiff_t)j + 1);
			for (size_t k = i; k < j; k++)
				sub.edges.push_back(emap[EdgeKey(P[k], P[k + 1])]);
			double L = 0.0;
			for (size_t k = 0; k + 1 < sub.points.size(); k++)
				L += m::la::length(pts[sub.points[k + 1]] - pts[sub.points[k]]);
			sub.length = L;
			sub.blockedStart = (i == 0) ? c.blockedStart : true;
			sub.blockedEnd   = (j == nseg) ? c.blockedEnd : true;
			out.push_back(std::move(sub));
			i = j;
		}
	}
	return out;
}

std::vector<m::Manifold> PlaceCutters(const std::vector<Chain>& chains,
	const EVec* pts, const std::vector<EVec>& normals, const ChipPlacement& params,
	const EdgyBVH* thicknessBvh, double thicknessRayLen)
{
	std::vector<m::Manifold> cutters;
	if (chains.empty() || params.amount <= 0)
		return cutters;

	std::map<std::pair<Int32, Int32>, ExposedEdge*> emap = BuildEdgeMap(chains);

	struct Seg { m::vec3 pa, pb; double L; ExposedEdge* e; };
	struct ChainData { std::vector<Seg> segs; double length; bool blockedStart, blockedEnd; };
	std::vector<ChainData> chainData;
	double totalLen = 0.0;
	for (const Chain& ch : chains)
	{
		const std::vector<Int32>& P = ch.points;
		std::vector<Seg> segs;
		double length = 0.0;
		for (size_t i = 0; i + 1 < P.size(); i++)
		{
			const Int32 a = P[i], b = P[i + 1];
			const m::vec3 pa = pts[a], pb = pts[b];
			const double L = m::la::length(pb - pa);
			if (L == 0.0)
				continue;
			auto it = emap.find(EdgeKey(a, b));
			segs.push_back({ pa, pb, L, it != emap.end() ? it->second : nullptr });
			length += L;
		}
		if (!segs.empty())
		{
			chainData.push_back({ std::move(segs), length, ch.blockedStart, ch.blockedEnd });
			totalLen += length;
		}
	}
	if (totalLen == 0.0)
		return cutters;

	PyRandom rng((uint32_t)params.seed);

	// Running index across the whole call, feeding the damage mask's
	// deterministic keep/drop hash. Incremented for EVERY chip including
	// masked ones, so which chips survive does not depend on how many earlier
	// ones did.
	Int32 chipIdx = 0;

	for (const ChainData& cd : chainData)
	{
		const int nChips = params.amountPerChain
			? params.amount
			: PyRound(params.amount * cd.length / totalLen);
		if (nChips <= 0)
			continue;
		const double step = cd.length / nChips;
		for (int k = 0; k < nChips; k++)
		{
			const double even = (k + 0.5) * step + params.offset * cd.length;
			const double rnd = rng.Random() * cd.length;                 // draw 1: position jitter
			double s = std::fmod(even + (rnd - even) * params.randomOffset, cd.length);
			if (s < 0.0) s += cd.length;                                 // Python % is non-negative
			if (s > cd.length - 1e-6) s = cd.length - 1e-6;
			double su = rng.Uniform(params.sizeMin, params.sizeMax);      // draw 2
			// The tessellation reference is the value as DRAWN. su itself is
			// mutated twice below - the blocked-chain clamp reads the chain
			// LENGTH and the Normalize cap reads the local THICKNESS, and both
			// are object geometry, which the ratio must never depend on.
			const double suDrawn = su;
			double depth = rng.Uniform(params.depthMin, params.depthMax); // draw 3
			// Blocked-end clamp, AFTER the draws (the RNG stream is identical
			// whether or not it binds): keep the chip's whole tangent footprint
			// inside the chain so it cannot overhang a concave junction and
			// carve the face behind it. 1.39 is the outline's maximum radius
			// (1 + three 0.13-amplitude harmonics). A chain shorter than the
			// footprint shrinks the chip to fit instead of dropping it.
			if (cd.blockedStart || cd.blockedEnd)
			{
				double half = su * params.stretch * SPALL_MAX_RADIUS;
				if (2.0 * half > cd.length)
				{
					half = cd.length * 0.5;
					su = half / (params.stretch * SPALL_MAX_RADIUS);
				}
				if (cd.blockedStart && s < half) s = half;
				if (cd.blockedEnd && s > cd.length - half) s = cd.length - half;
			}
			double acc = 0.0;
			for (const Seg& sg : cd.segs)
			{
				if (acc + sg.L >= s)
				{
					const double lt = (s - acc) / sg.L;
					const m::vec3 p0 = sg.pa + (sg.pb - sg.pa) * lt;
					const m::vec3 tangent = (sg.pb - sg.pa) / sg.L;
					const m::vec3 nout = sg.e != nullptr
						? EdgeOutNormal(*sg.e, normals)
						: m::vec3(0.0, 1.0, 0.0);
					// normalize chip scale: cap size and depth INDEPENDENTLY at
					// normMaxSize * local thickness. The caps come AFTER the
					// draws, so the RNG stream is identical on or off.
					if (thicknessBvh != nullptr)
					{
						const double t = LocalThickness(thicknessBvh, p0, nout, thicknessRayLen);
						if (t > 0.0)
						{
							const double cap = params.normMaxSize * t;
							if (su > cap) su = cap;
							if (depth > cap) depth = cap;
						}
					}
					// Damage mask, AFTER every draw above, so the stream is
					// identical whether or not a field is linked.
					//
					// The decision is taken here but acted on BELOW, because
					// SpallCutter consumes RNG itself (the outline harmonics):
					// skipping the call would shift the stream and move every
					// later chip, which is exactly what this feature promises
						// never do. So a masked chip is still BUILT and then
						// dropped. The waste is the cutter construction alone;
						// the Boolean it would have joined is genuinely saved,
						// and the Boolean is the part that scales with the mesh.
					Bool masked = false;
					double sizeScale = 1.0;
					if (params.mask != nullptr)
					{
						const double w0 = params.mask->WeightIfUsed(p0);   // one sample serves both
						masked = !params.mask->KeepW(w0, chipIdx, params.seed);
						sizeScale = params.mask->SizeScaleW(w0);
						// A chip scaled to nothing is not a tiny chip, it is a
						// degenerate cutter - Manifold's input contract calls
						// for real extents. Drop it instead, and keep the
						// build below on a sane size.
						if (sizeScale <= 1e-3)
						{
							masked = true;
							sizeScale = 1e-3;
						}
					}
					chipIdx++;

					const double sv = su * SPALL_ASPECT * sizeScale;
					// stretch along the edge tangent only: the cross-edge width
					// (sv) and depth stay put, so the thickness cap keeps ruling
					// the chip cross-section. 1.0 multiplies bit-exactly.
					const double suAlong = su * params.stretch * sizeScale;
					int domeSeg = 0, outlineN = 0;
					CutterSegs(params.detail,
						params.sizeRef > 0.0 ? suDrawn / params.sizeRef : 1.0,
						domeSeg, outlineN);
					m::Manifold cut = SpallCutter(p0, tangent, nout, suAlong, sv,
						depth * sizeScale, rng, domeSeg, outlineN, params.rimSoft);
					if (!masked)
						cutters.push_back(std::move(cut));
					break;
				}
				acc += sg.L;
			}
		}
	}
	return cutters;
}

// --- surface damage (C++-only) -----------------------------------------------
// Craters on the FLAT areas, distributed by AREA rather than per polygon - a
// per-polygon draw would pile them onto dense regions and leave big faces
// bare. Everything is drawn from its own RNG stream (seed + 5000), so turning
// surface damage on never moves a single edge chip, and the edge/corner
// layouts stay bit-identical whatever these settings do.
// `skipPoly` (Breaker module) takes polygons out of the area table entirely -
// zero area is never picked - so craters stay off the break faces unless
// "Surface Damage on Break Faces" is on. The draws happen either way, so the
// crater stream is unaffected by which polygons are eligible.
std::vector<m::Manifold> PlaceSurfaceCutters(MeshView in,
	const std::vector<EVec>& normals, const std::vector<ExposedEdge>& exposed,
	const EdgyParams& params, const std::vector<Bool>* skipPoly = nullptr)
{
	std::vector<m::Manifold> cutters;
	if (params.surfAmount <= 0)
		return cutters;

	const Int32 vcnt = in.npolys;
	const EVec* pts = in.pts;
	const EdgyPoly* polys = in.polys;
	if (vcnt <= 0)
		return cutters;

	// same expression RunSecondaryPass's break-area share already uses -
	// C4D's Cross()/GetLength() and m::la::cross()/length() agree term for term
	auto triArea = [](const EVec& a, const EVec& b, const EVec& c) {
		return m::la::length(m::la::cross(b - a, c - a)) * 0.5;
	};

	// cumulative area over polygons, plus each quad's first-triangle share so a
	// point inside a quad lands in the right half
	std::vector<double> cdf((size_t)vcnt);
	std::vector<double> firstShare((size_t)vcnt, 1.0);
	double total = 0.0;
	for (Int32 i = 0; i < vcnt; i++)
	{
		const EdgyPoly& cp = polys[i];
		const Bool skip = skipPoly != nullptr && (*skipPoly)[(size_t)i];
		const double a1 = skip ? 0.0 : triArea(pts[cp.a], pts[cp.b], pts[cp.c]);
		const double a2 = (!skip && cp.c != cp.d) ? triArea(pts[cp.a], pts[cp.c], pts[cp.d]) : 0.0;
		const double a = a1 + a2;
		if (a > 0.0)
			firstShare[(size_t)i] = a1 / a;
		total += a;
		cdf[(size_t)i] = total;
	}
	if (total <= 0.0)
		return cutters;

	PyRandom rng((uint32_t)(params.seed + 5000));
	// own resolution knob: the craters are bigger and smoother than the edge
	// chips, so they need their own tessellation rather than the chip Detail
	const int seg = MaxI(8, PyRound(SURF_SEG * params.surfDetail));
	const m::MeshGL unit = m::Manifold::Sphere(1.0, seg).GetMeshGL();

	for (Int32 k = 0; k < params.surfAmount; k++)
	{
		const double pick = rng.Random() * total;
		Int32 pi = (Int32)(std::lower_bound(cdf.begin(), cdf.end(), pick) - cdf.begin());
		if (pi >= vcnt)
			pi = vcnt - 1;
		const EdgyPoly& cp = polys[pi];
		const Bool firstTri = rng.Random() < firstShare[(size_t)pi] || cp.c == cp.d;
		const EVec& A = pts[cp.a];
		const EVec& B = firstTri ? pts[cp.b] : pts[cp.c];
		const EVec& C = firstTri ? pts[cp.c] : pts[cp.d];

		// uniform barycentric sample inside the triangle
		const double r1 = std::sqrt(rng.Random()), r2 = rng.Random();
		const EVec p = A * (1.0 - r1) + B * (r1 * (1.0 - r2)) + C * (r1 * r2);

		double su = rng.Uniform(params.surfSizeMin, params.surfSizeMax);
		const double drawn = su;   // the edge cap below shrinks su in place
		const double aspect = rng.Uniform(0.7, 1.0);    // roundish, never a fixed lens ratio
		const double depth = rng.Uniform(params.surfDepthMin, params.surfDepthMax);

		// Keep the bowl on ITS OWN face. The ellipsoid is centred on the
		// surface and oriented by one polygon normal, so as soon as it reaches
		// past an object edge it cuts into the neighbouring face at an angle -
		// which is not a bowl continuing, it is a hard vertical gouge with a
		// straight cut where the rim should be.
		// Shrinking rather than rejecting keeps damage near edges, just
		// smaller; below a quarter of the drawn size the crater is a pinprick
		// and is dropped. Edge damage proper is the Chips tab's job.
		// ponytail: linear scan over the exposed edges per crater. Craters are
		// counted in tens, so this stays well under a millisecond on normal
		// meshes; if someone ever asks for thousands on a dense mesh, bucket
		// the edges into a grid.
		double nearest = std::numeric_limits<double>::infinity();
		for (const ExposedEdge& e : exposed)
		{
			const EVec& a = pts[e.p0];
			const EVec& b = pts[e.p1];
			const EVec ab = b - a;
			const double len2 = m::la::dot(ab, ab);
			double t = 0.0;
			if (len2 > 0.0)
			{
				t = m::la::dot(p - a, ab) / len2;
				if (t < 0.0) t = 0.0;
				if (t > 1.0) t = 1.0;
			}
			const double d = m::la::length(p - (a + ab * t));
			if (d < nearest)
				nearest = d;
		}
		if (nearest < su)
			su = nearest * 0.95;
		// drop below a quarter of the DRAWN size, never the parameter minimum:
		// that let capped craters survive as pinpricks, and Size Min 0 disabled
		// the guard entirely. Absolute floor covers the Size Min 0 case.
		if (su < MaxD(drawn * 0.25, 1e-3))
			continue;
		const double sv = su * aspect;
		const EVec noiseOffset(rng.Uniform(0.0, 1000.0), rng.Uniform(0.0, 1000.0), rng.Uniform(0.0, 1000.0));
		const double spin = rng.Uniform(0.0, 2.0 * m::kPi);

		// Damage mask, placed AFTER the noise-offset and spin draws above
		// rather than next to the position: every draw for this crater has
		// happened by now, so dropping it here cannot shift the stream for
		// the craters that follow. `k` is the crater ordinal and keeps
		// counting through the pinprick drop above, so it is stable.
		// OrganicCutter takes no RNG of its own, so unlike the chip path
		// there is nothing to build-and-discard.
		double ms = 1.0;
		Bool keepCrater = true;
		if (params.mask != nullptr)
		{
			const double wc = params.mask->WeightIfUsed(p);
			keepCrater = params.mask->KeepW(wc, k, params.seed + 5000);
			ms = params.mask->SizeScaleW(wc);
			if (ms <= 1e-3)
				keepCrater = false;
		}
		if (keepCrater)
			cutters.push_back(OrganicCutter(unit, p, normals[pi], su * ms, sv * ms, depth * ms,
				params.surfNoise, params.surfNoiseIn, noiseOffset, spin));
	}
	return cutters;
}

// --- corner damage (C++-only) ------------------------------------------------
// A corner is a vertex where >= cornerMinEdges convex exposed edges meet and
// NO concave exposed edge does (a partially supported corner cannot burst
// off). Detection runs on the full threshold-filtered exposed set, BEFORE the
// convex-concave/axis chain filters - corners are axis-neutral by design. Each
// accepted corner gets one large spall crater aimed along the corner diagonal.
std::vector<m::Manifold> PlaceCornerCutters(const std::vector<ExposedEdge>& exposed,
	const EVec* pts, const EdgyParams& params,
	const std::vector<bool>* avoidPoly = nullptr)
{
	std::vector<m::Manifold> cutters;
	if (params.cornerProb <= 0.0 || exposed.empty())
		return cutters;

	struct CornerInc
	{
		std::vector<const ExposedEdge*> convexEdges;
		bool hasConcave = false;
	};
	std::map<Int32, CornerInc> inc;   // std::map: ascending vertex order = deterministic RNG order
	for (const ExposedEdge& e : exposed)
	{
		// Avoid Selection: an edge inside the region stops making its
		// endpoints corner CANDIDATES, but a concave edge still vetoes - the
		// veto says material stands there, which stays true whether or not
		// the user wants damage in that region. A corner whose convex edges
		// are ALL inside the region then fails the cornerMinEdges test below,
		// which sits BEFORE the probability draw.
		const bool avoided = EdgeAvoided(e, avoidPoly);
		const Int32 ends[2] = { e.p0, e.p1 };
		for (Int32 p : ends)
		{
			CornerInc& slot = inc[p];
			if (e.convex)
			{
				if (!avoided)
					slot.convexEdges.push_back(&e);
			}
			else
				slot.hasConcave = true;
		}
	}

	PyRandom rng((uint32_t)(params.seed + 2));   // primary uses seed, secondary seed+1

	// ordinal of ACCEPTED corners, feeding the damage mask's hash. Corners
	// rejected before the probability draw never reach it, so the numbering
	// follows the same set the RNG stream does.
	Int32 cornerIdx = 0;

	for (auto& kv : inc)
	{
		const Int32 p = kv.first;
		const CornerInc& slot = kv.second;
		if ((Int32)slot.convexEdges.size() < params.cornerMinEdges || slot.hasConcave)
			continue;

		// outward corner diagonal = -(sum of unit directions from the corner
		// along each incident convex edge); degenerate sum -> not a burstable
		// corner (e.g. a straight cross), skip without touching the RNG
		m::vec3 sum(0.0, 0.0, 0.0);
		for (const ExposedEdge* e : slot.convexEdges)
		{
			const Int32 q = (e->p0 == p) ? e->p1 : e->p0;
			const m::vec3 d = pts[q] - pts[p];
			const double L = m::la::length(d);
			if (L > 0.0)
				sum = sum + d / L;
		}
		const double sl = m::la::length(sum);
		if (sl < 1e-6)
			continue;

		if (rng.Random() >= params.cornerProb)   // accept draw FIRST; reject = exactly one draw
			continue;

		const m::vec3 outward = sum / sl * -1.0;
		const m::vec3 tangent = PerpFrame(outward);

		const double su = rng.Uniform(params.cornerSizeMin, params.cornerSizeMax);
		const double sv = su * SPALL_ASPECT;
		const double depth = rng.Uniform(params.cornerDepthMin, params.cornerDepthMax);

		// Damage mask. SpallCutter draws from the RNG, so a masked corner is
		// still BUILT and then dropped - the same reason the chip path does
		// it, and for the same consequence if it did not: every later corner
		// would move the moment a field was linked.
		Bool cornerMasked = false;
		double cms = 1.0;
		if (params.mask != nullptr)
		{
			const double wk = params.mask->WeightIfUsed(pts[p]);
			cornerMasked = !params.mask->KeepW(wk, cornerIdx, params.seed + 2);
			cms = params.mask->SizeScaleW(wk);
			if (cms <= 1e-3)
			{
				cornerMasked = true;
				cms = 1e-3;
			}
		}
		cornerIdx++;

		// the Corners tab's own Detail, not the Chips one (a deliberate break,
		// same as the fracture module's), and the corner's own size range as
		// the reference. su is safe to read directly here: unlike the chip
		// path nothing mutates it between its draw and this call - cms is
		// applied in the argument list, not to su itself.
		//
		// This consumes no RNG. MakeSpallOutline draws exactly seven values
		// whatever outlineN is, so a per-corner segment count cannot move the
		// corner stream. (A previous comment here claimed the opposite; it was
		// wrong, and check_cutter_lod's degenerate case is the standing proof.)
		int domeSeg = 0, outlineN = 0;
		CutterSegs(params.cornerDetail,
			params.cornerSizeMax > 0.0 ? su / params.cornerSizeMax : 1.0,
			domeSeg, outlineN);
		m::Manifold cut = SpallCutter(pts[p], tangent, outward, su * cms, sv * cms,
			depth * cms, rng, domeSeg, outlineN, params.cornerRimSoft);
		if (!cornerMasked)
			cutters.push_back(std::move(cut));
	}
	return cutters;
}

// --- buildup (C++-only) ------------------------------------------------------
// ADDITIVE material in concave corners: a bead (fillet wulst) along covered
// concave chains, plus corner piles at concave junctions. All solids are
// unioned AFTER every subtract in BuildWorn, so buildup always wins overlaps
// and no secondary pass sees its rims. Own RNG streams (seed+8000/8002):
// toggling buildup never moves a chip, a crater, or a crack. Stream 8001
// belonged to a removed element - never reuse it.

constexpr double BUILD_STEP = 3.0;   // bead spine sample spacing (scene units)
constexpr int    BUILD_SEG  = 18;    // unit-sphere resolution for corner piles

// --- buildup ease ------------------------------------------------------------
// With Ease > 0 a corner pile is not a deformed sphere dropped onto
// the mesh but the level set of smin(blob SDF, nearby base faces): a meniscus
// fillet grows against every wall the blob approaches, so the solid reads as a
// viscous droplet conforming to the geometry instead of a half-buried marble.
// The base is modeled as the union of the nearby faces' INFINITE half-spaces -
// correct in the concave nooks buildup lives in by definition; a thin fin
// inside the blend radius could draw a phantom fillet (known limit, accepted).

constexpr int BUILD_SDF_RES = 12;   // level-set grid cells across the blob extent

struct BuildPlane { m::vec3 n; double off; };   // dot(n, p) - off: > 0 = outside material

// Planes of all polygons whose AABB touches the sphere (c, r). No dedup: the
// base SDF takes a min over the planes, which is idempotent over duplicates,
// and the gathered sets are small on the low-poly target geometry.
std::vector<BuildPlane> GatherPlanes(const m::vec3& c, double r,
	const EdgyPoly* polys, Int32 vcnt, const EVec* pts,
	const std::vector<EVec>& normals)
{
	std::vector<BuildPlane> out;
	for (Int32 i = 0; i < vcnt; i++)
	{
		const EdgyPoly& cp = polys[i];
		EVec lo = pts[cp.a], hi = pts[cp.a];
		const Int32 idx[3] = { cp.b, cp.c, cp.d };   // d == c on triangles, harmless
		for (Int32 v : idx)
		{
			const EVec& q = pts[v];
			lo.x = q.x < lo.x ? q.x : lo.x; lo.y = q.y < lo.y ? q.y : lo.y; lo.z = q.z < lo.z ? q.z : lo.z;
			hi.x = q.x > hi.x ? q.x : hi.x; hi.y = q.y > hi.y ? q.y : hi.y; hi.z = q.z > hi.z ? q.z : hi.z;
		}
		const double dx = c.x < lo.x ? lo.x - c.x : (c.x > hi.x ? c.x - hi.x : 0.0);
		const double dy = c.y < lo.y ? lo.y - c.y : (c.y > hi.y ? c.y - hi.y : 0.0);
		const double dz = c.z < lo.z ? lo.z - c.z : (c.z > hi.z ? c.z - hi.z : 0.0);
		if (dx * dx + dy * dy + dz * dz > r * r)
			continue;
		m::vec3 n = normals[(size_t)i];
		const double L = m::la::length(n);
		if (L < 1e-12)
			continue;   // degenerate polygon
		n = n / L;
		out.push_back({ n, m::la::dot(n, pts[cp.a]) });
	}
	return out;
}

// Polynomial smooth min over negative-inside SDFs: dips below min(a, b) where
// a and b are close - that dip IS the meniscus material.
double SminP(double a, double b, double k)
{
	double t = 0.5 + 0.5 * (b - a) / k;
	t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
	return b + (a - b) * t - k * t * (1.0 - t);
}

// The droplet solid. p0/nrm/su/sv/h/noiseOffset/spin mean exactly what they
// mean for OrganicCutter (p0 already sunk into the corner by the caller). The
// Irregularity noise is baked into a 1D azimuth table OUTSIDE the SDF lambda:
// same look as OrganicCutter's rim wobble, and the lambda stays pure math -
// safe under LevelSet's parallel grid sampling.
m::Manifold BlendedBlob(const m::vec3& p0, const m::vec3& nrm,
	double su, double sv, double h, double irreg,
	const EVec& noiseOffset, double spin, double blend, double detail,
	const EdgyPoly* polys, Int32 vcnt, const EVec* pts,
	const std::vector<EVec>& normals)
{
	// azimuth radius table - the OrganicCutter outline noise, sampled once
	constexpr int TAB = 256;
	double rr[TAB + 1];
	for (int i = 0; i <= TAB; i++)
	{
		const double a = 2.0 * m::kPi * i / TAB - m::kPi;
		const double ca = std::cos(a), sa = std::sin(a);
		const EVec n1(ca * 1.3 + noiseOffset.x, sa * 1.3 + noiseOffset.y, noiseOffset.z);
		const EVec n2(ca * 3.4 + noiseOffset.z, sa * 3.4 + noiseOffset.x, noiseOffset.y);
		const double r = 1.0
			+ irreg * 0.13 * (EdgyNoise(n1) - 0.5) * 2.0
			+ irreg * 0.05 * (EdgyNoise(n2) - 0.5) * 2.0;
		rr[i] = r > 0.4 ? r : 0.4;
	}

	const double maxExt = MaxD(MaxD(su, sv), h);
	const double k = MaxD(blend * 0.5 * maxExt, 1e-3);   // meniscus blend radius
	const double el = maxExt / (BUILD_SDF_RES * detail); // grid edge length (Detail densifies)
	const double eps = el;                               // skirt sink below the walls
	const double half = maxExt * (1.0 + 0.18 * irreg) + k + 3.0 * el;
	const std::vector<BuildPlane> planes = GatherPlanes(p0, half * 1.7321,
		polys, vcnt, pts, normals);                      // sphere circumscribing the box

	// local frame - the OrganicCutter transform, inverted (orthonormal)
	const m::vec3 t = PerpFrame(nrm);
	const m::vec3 tS = RotAxis(t, nrm, spin);
	const m::vec3 bS = m::la::cross(nrm, tS);

	auto sdf = [&](m::vec3 w) -> double
	{
		const m::vec3 d = w - p0;
		const m::vec3 q(m::la::dot(d, tS), m::la::dot(d, bS), m::la::dot(d, nrm));
		// azimuth on the pre-scale unit sphere, the OrganicCutter definition
		const m::vec3 u(q.x / su, q.y / sv, q.z / h);
		double r = 1.0;
		if (m::la::length(u) > 1e-12)
		{
			const double az = std::atan2(u.y, u.x);              // -pi..pi
			const double ft = (az + m::kPi) / (2.0 * m::kPi) * TAB;
			const int i0 = (int)ft < TAB ? (int)ft : TAB - 1;
			const double fr = ft - i0;
			r = rr[i0] * (1.0 - fr) + rr[i0 + 1] * fr;
		}
		// ellipsoid SDF (k0/k1 approximation), negative inside
		const m::vec3 rad(r * su, r * sv, h);
		const m::vec3 p1(q.x / rad.x, q.y / rad.y, q.z / rad.z);
		const m::vec3 p2(q.x / (rad.x * rad.x), q.y / (rad.y * rad.y), q.z / (rad.z * rad.z));
		const double k0 = m::la::length(p1);
		const double k1 = m::la::length(p2);
		const double minRad = rad.x < rad.y ? (rad.x < rad.z ? rad.x : rad.z) : (rad.y < rad.z ? rad.y : rad.z);
		const double blob = k1 > 1e-12 ? k0 * (k0 - 1.0) / k1 : -minRad;
		// base: union of the nearby half-spaces, sunk by eps so the far-field
		// skirt hides just below the walls instead of z-fighting them
		double base = 1e30;
		for (const BuildPlane& pl : planes)
		{
			const double dp = m::la::dot(pl.n, w) - pl.off;
			base = dp < base ? dp : base;
		}
		base += eps;
		// clip to the blob dilated by 2k: the meniscus lives within ~k of the
		// blob, so this keeps the fillet exactly and removes the unbounded
		// half-space skirt (which turns into a solid box on thin material)
		const double v = SminP(blob, base, k);
		const double clip = blob - 2.0 * k;
		return -(v > clip ? v : clip);   // max = intersect (negative-inside); Manifold wants positive INSIDE
	};
	const m::vec3 hv(half, half, half);
	m::Manifold solid = m::Manifold::LevelSet(sdf, m::Box(p0 - hv, p0 + hv), el);
	// the marching grid tessellates the smooth regions far denser than the
	// sphere; a quarter-cell tolerance collapses them without touching
	// the fillet shape
	return solid.Simplify(0.25 * el);
}

// One bead along one chain: per pair of consecutive cross-sections one convex
// hull (the fracture cutter pattern, additive profile). Cross-section: a
// half-ellipse fan across the corner (ends embedded in the two faces) plus a
// seat point INSIDE the corner, so the union seals without slivers. The
// spine is the chain polyline itself - NOT smoothed: the bead must hug the
// concave junction line exactly, smoothing would lift it off the corner.
void BuildupBead(const Chain& ch, const EVec* pts,
	const std::vector<EVec>& normals, const EdgyParams& params,
	PyRandom& rng, std::vector<m::Manifold>& out)
{
	// every covered chain consumes exactly two draws, even degenerate ones -
	// stream stability for every chain covered after this one
	const double ph0 = rng.Uniform(0.0, 2.0 * m::kPi);   // draw 1
	const double ph1 = rng.Uniform(0.0, 2.0 * m::kPi);   // draw 2

	const std::vector<Int32>& P = ch.points;
	const size_t n = P.size();
	if (n < 2 || ch.edges.empty())
		return;
	const bool loop = P.front() == P.back();

	// per polyline point: position + bisector (average of the two adjacent
	// edges' outward normals; open ends use their single edge, loops wrap)
	std::vector<m::vec3> pos(n), bis(n);
	for (size_t i = 0; i < n; i++)
	{
		pos[i] = pts[P[i]];
		const ExposedEdge* ePrev = i > 0 ? ch.edges[i - 1]
			: (loop ? ch.edges.back() : ch.edges.front());
		const ExposedEdge* eNext = i < n - 1 ? ch.edges[i]
			: (loop ? ch.edges.front() : ch.edges.back());
		m::vec3 b = EdgeOutNormal(*ePrev, normals) + EdgeOutNormal(*eNext, normals);
		const double L = m::la::length(b);
		bis[i] = b / (L != 0.0 ? L : 1.0);
	}

	// subdivide to BUILD_STEP so the width modulation has samples to act on;
	// Detail densifies the sampling only - the taper length below keeps the
	// BASE step so the end fade's world-space look is detail-independent
	// (fracture Detail precedent: lengths measured in steps must not shrink)
	const double step = BUILD_STEP / params.buildDetail;
	std::vector<m::vec3> sp, sb;
	for (size_t i = 0; i + 1 < n; i++)
	{
		const double L = m::la::length(pos[i + 1] - pos[i]);
		const int steps = MaxI(1, (int)std::ceil(L / step));
		for (int k = 0; k < steps; k++)
		{
			const double t = (double)k / steps;
			sp.push_back(pos[i] + (pos[i + 1] - pos[i]) * t);
			m::vec3 b = bis[i] * (1.0 - t) + bis[i + 1] * t;
			const double bl = m::la::length(b);
			sb.push_back(b / (bl != 0.0 ? bl : 1.0));
		}
	}
	sp.push_back(pos.back());
	sb.push_back(bis.back());
	if (sp.size() < 2)
		return;

	double total = 0.0;
	for (size_t i = 0; i + 1 < sp.size(); i++)
		total += m::la::length(sp[i + 1] - sp[i]);
	if (total <= 0.0)
		return;

	const double taperLen = MaxD(2.0 * BUILD_STEP, 0.15 * total);

	// half-ellipse fan resolution (fan+1 rim points): 6 at Detail 100%
	const int fan = MaxI(3, (int)std::lround(6.0 * params.buildDetail));
	std::vector<std::vector<m::vec3>> secs;
	secs.reserve(sp.size());
	double arc = 0.0;
	for (size_t i = 0; i < sp.size(); i++)
	{
		if (i > 0)
			arc += m::la::length(sp[i] - sp[i - 1]);
		// closed loops wrap the tangent neighbours (sp.front() == sp.back())
		// so the seam section gets the same central-difference tangent as
		// every other section instead of a one-sided stub that twists the
		// cross-section's width axis at the join
		const m::vec3& a = i > 0 ? sp[i - 1] : (loop ? sp[sp.size() - 2] : sp[0]);
		const m::vec3& b2 = i + 1 < sp.size() ? sp[i + 1] : (loop ? sp[1] : sp[sp.size() - 1]);
		m::vec3 t = b2 - a;
		const double tl = m::la::length(t);
		t = t / (tl != 0.0 ? tl : 1.0);
		const m::vec3& nb = sb[i];
		m::vec3 e = m::la::cross(nb, t);
		const double el = m::la::length(e);
		e = e / (el != 0.0 ? el : 1.0);
		// two sinusoids, INTEGER wave counts: periodic on closed loops by
		// construction, so a ring bead meets itself seamlessly
		const double mod = 1.0 + params.buildIrreg
			* (0.25 * std::sin(2.0 * m::kPi * 2.0 * arc / total + ph0)
			 + 0.15 * std::sin(2.0 * m::kPi * 5.0 * arc / total + ph1));
		double w = MaxD(params.buildWidth * 0.5 * mod, 1e-3);
		double h = MaxD(params.buildHeight * mod, 1e-3);
		// Damage mask, per SAMPLE so the bead tapers off where the field
		// does instead of vanishing whole. Consumes no RNG - both bead draws
		// happen at the top of this function - so masking cannot move a
		// single other buildup element. The 1e-3 floor is the existing one:
		// a fully masked bead becomes a hairline rather than degenerate
		// geometry, exactly as the end taper already does.
		if (params.mask != nullptr)
		{
			const double mf = params.mask->FadeScale(sp[i]);
			w = MaxD(w * mf, 1e-3);
			h = MaxD(h * mf, 1e-3);
		}
		if (!loop)   // open ends taper to a sliver (fracture free-end style)
		{
			const double fadeIn = arc / taperLen;
			const double fadeOut = (total - arc) / taperLen;
			double fade = fadeIn < fadeOut ? fadeIn : fadeOut;
			if (fade > 1.0) fade = 1.0;
			if (fade < 0.04) fade = 0.04;
			w *= fade;
			h *= fade;
		}
		std::vector<m::vec3> sec((size_t)fan + 2);
		for (int k = 0; k <= fan; k++)
		{
			const double ang = m::kPi * k / fan;   // 0..pi across the corner
			sec[(size_t)k] = sp[i] + e * (w * std::cos(ang)) + nb * (h * std::sin(ang));
		}
		sec[(size_t)fan + 1] = sp[i] - nb * (0.35 * h);   // the seat inside the corner
		secs.push_back(std::move(sec));
	}
	for (size_t i = 0; i + 1 < secs.size(); i++)
	{
		std::vector<m::vec3> hull;
		hull.reserve(2 * ((size_t)fan + 2));
		for (int k = 0; k < fan + 2; k++) hull.push_back(secs[i][(size_t)k]);
		for (int k = 0; k < fan + 2; k++) hull.push_back(secs[i + 1][(size_t)k]);
		out.push_back(m::Manifold::Hull(hull));
	}
}

// Corner piles: at a vertex where >= 2 concave chain ENDPOINTS coincide (an
// inner room corner), one larger blob seated in the nook, bulging along the
// summed outward normals of the incident chain ends. std::map keeps the
// visit order ascending = deterministic RNG order (corner-damage precedent).
// Independent of Coverage by design.
// A junction vertex touched by any CONVEX exposed edge is vetoed: a base
// seam breaking at a footprint corner leaves two concave chain ends there,
// but the corner itself is convex (a box edge rising from it) and a pile
// there reads as a growth on an outer corner.
// Mirrors corner damage's no-concave veto in the opposite direction; the
// veto runs before any draw, so scenes without mixed junctions keep their
// exact pile layout. `all` is the full chain set - every exposed edge lives
// in exactly one chain, so it carries the complete convex incidence.
void PlaceBuildupCorners(const std::vector<const Chain*>& concave,
	const std::vector<Chain>& all, const EVec* pts,
	const EdgyPoly* polys, Int32 vcnt,
	const std::vector<EVec>& normals, const EdgyParams& params,
	std::vector<m::Manifold>& out)
{
	struct Junc { int count = 0; bool convexTouched = false;
		m::vec3 dir = m::vec3(0.0, 0.0, 0.0); };
	std::map<Int32, Junc> junc;
	for (const Chain* c : concave)
	{
		if (c->points.front() == c->points.back())   // closed loop: no ends
			continue;
		Junc& a = junc[c->points.front()];
		a.count++; a.dir = a.dir + EdgeOutNormal(*c->edges.front(), normals);
		Junc& b = junc[c->points.back()];
		b.count++; b.dir = b.dir + EdgeOutNormal(*c->edges.back(), normals);
	}
	for (const Chain& c : all)
	{
		for (const ExposedEdge* e : c.edges)
		{
			if (!e->convex)
				continue;
			auto it = junc.find(e->p0);
			if (it != junc.end()) it->second.convexTouched = true;
			it = junc.find(e->p1);
			if (it != junc.end()) it->second.convexTouched = true;
		}
	}
	PyRandom rng((uint32_t)(params.seed + 8002));
	// ordinal of ACCEPTED piles, feeding the damage mask's hash
	Int32 pileIdx = 0;
	// Detail scales the pile sphere; 18 at 100% keeps it byte-identical
	const int seg = MaxI(6, (int)std::lround(BUILD_SEG * params.buildDetail));
	const m::MeshGL unit = m::Manifold::Sphere(1.0, seg).GetMeshGL();
	for (auto& kv : junc)
	{
		if (kv.second.count < 2 || kv.second.convexTouched)
			continue;
		const double dl = m::la::length(kv.second.dir);
		if (dl < 1e-6)
			continue;
		if (rng.Random() >= params.buildCornerProb)   // accept FIRST; reject = one draw
			continue;
		const m::vec3 dir = kv.second.dir / dl;
		const double su = params.buildCornerSize * rng.Uniform(0.8, 1.2);
		const double sv = params.buildCornerSize * rng.Uniform(0.8, 1.2);
		const double h = params.buildCornerSize * 0.6;
		const EVec noiseOffset(rng.Uniform(0.0, 1000.0),
			rng.Uniform(0.0, 1000.0), rng.Uniform(0.0, 1000.0));
		const double spin = rng.Uniform(0.0, 2.0 * m::kPi);

		// Damage mask. A pile IS a discrete element, unlike the bead, so it
		// takes the same keep/drop gate the chips and corners do. Every draw
		// for this pile has happened above and neither builder consumes RNG,
		// so skipping here cannot move the piles that follow.
		double pms = 1.0;
		if (params.mask != nullptr)
		{
			const double wp = params.mask->WeightIfUsed(pts[kv.first]);
			const Bool keepPile = params.mask->KeepW(wp, pileIdx, params.seed + 8002);
			pms = params.mask->SizeScaleW(wp);
			pileIdx++;
			if (!keepPile || pms <= 1e-3)
				continue;
		}

		if (params.buildBlend > 0.0)
			out.push_back(BlendedBlob(pts[kv.first] - dir * (0.3 * h * pms), dir,
				MaxD(su * pms, 1e-3), MaxD(sv * pms, 1e-3), MaxD(h * pms, 1e-3),
				params.buildIrreg, noiseOffset, spin, params.buildBlend,
				params.buildDetail, polys, vcnt, pts, normals));
		else
			out.push_back(OrganicCutter(unit, pts[kv.first] - dir * (0.3 * h * pms), dir,
				MaxD(su * pms, 1e-3), MaxD(sv * pms, 1e-3), MaxD(h * pms, 1e-3),
				params.buildIrreg, 0.0, noiseOffset, spin));
	}
}

// Coverage pick + beads + corner piles. `chains` must be the UNFILTERED set
// (chainsAll in BuildWorn) - concave chains never survive the chip filters.
std::vector<m::Manifold> PlaceBuildup(const std::vector<Chain>& chains,
	const EVec* pts, const EdgyPoly* polys, Int32 vcnt,
	const std::vector<EVec>& normals, const EdgyParams& params)
{
	std::vector<m::Manifold> out;
	const Bool beadOn = params.buildCoverage > 0.0;
	const Bool cornerOn = params.buildCornerProb > 0.0;
	if (!beadOn && !cornerOn)
		return out;

	// concave candidates, majority rule (the same classification the chip
	// filter uses, so an edge is never both chipped and beaded)
	std::vector<const Chain*> concave;
	for (const Chain& c : chains)
	{
		int cc = 0;
		for (ExposedEdge* e : c.edges)
			if (e->convex) cc++;
		if (!((double)cc > (double)c.edges.size() / 2.0))
			concave.push_back(&c);
	}

	if (beadOn)
	{
		std::vector<const Chain*> covered;
		PyRandom rng((uint32_t)(params.seed + 8000));
		for (const Chain* c : concave)
		{
			// one draw per candidate chain, ALWAYS - moving the slider re-picks
			// but never shifts the draws of the chains before it
			if (rng.Random() < params.buildCoverage)
				covered.push_back(c);
		}
		for (const Chain* c : covered)
			BuildupBead(*c, pts, normals, params, rng, out);
	}
	if (cornerOn)
		PlaceBuildupCorners(concave, chains, pts, polys, vcnt, normals, params, out);
	return out;
}


// --- secondary chips: micro-chips along the PRIMARY chip rims ----------------
// A second detection pass on the intermediate result finds the freshly cut
// chip rims as sharp convex chains; only RIM edges (adjacent faces straddle
// the chip/base boundary) get secondary cutters. Manifold's original ids
// survive the extra Boolean, so the final chip classification picks up both
// generations without extra logic. All amounts 0 (default) skips everything -
// v1 parity untouched.

// Edge, Corner, Surface: the DamageClass values that double as slots in the
// per-class secondary tables (the fracture classes have no secondary pass).
// Break is admitted as a fourth slot but does NOT double as its class value -
// a break rim is not "secondary" damage at all, it is the only pass the break
// rim ever gets, since the rim is cut by this very Boolean and therefore
// cannot exist during the primary detection.
constexpr int kSecondaryClasses = 4;
constexpr int kBreakRimSlot     = 3;

// Which per-class table slot a damage class draws its rim settings from,
// -1 = this class's rims are left alone (fracture and buildup own their fraying).
inline int RimSlotOf(Int32 cls)
{
	if (cls >= 0 && cls <= (Int32)DamageClass::Surface)
		return (int)cls;
	if (cls == (Int32)DamageClass::Break)
		return kBreakRimSlot;
	return -1;
}

// One damage class's secondary settings: the element's own PRIMARY size and
// depth ranges plus the secondary factors relative to them, so "50%" means
// the same thing in every tab.
struct SecondarySpec
{
	Int32 amount;
	Float sizeMin, sizeMax, depthMin, depthMax;
	Float sizeF, depthF;
	Int32 seed;
	// Rim Softness inherited from the bucket's PARENT tab: edge secondaries
	// from Chips, corner secondaries from Corners. The surface-crater
	// secondaries and the break rim chips have no tab slider of their own and
	// follow the Chips value - the breaker's rim chips already take their
	// Size/Depth from the Chips ranges, so this extends a rule rather than
	// inventing one, and a Surface slider could not shape the craters
	// themselves (those are OrganicCutter, with no outline curve).
	Float rimSoft;
};

// `breakPhase` splits the pass in two, which is what lets the damage half live
// inside the cached mesh (see BuildWorn): false does the chip/corner/crater
// rims on the unbroken mesh, true does the break rim and the break-face craters
// on the mesh the breakers just cut. Each half early-outs when its own buckets
// are empty, so the common case still pays for exactly one mesh conversion -
// only a scene with BOTH secondary chips and break rim chips pays for two.
// Craters on the BREAK faces (EDGY_BREAK_SURFDMG): the whole-object Amount
// scaled by the break faces' AREA SHARE - what the primary pass on the
// unbroken mesh distributed over the part the break then removed - so the two
// passes reproduce one pass over everything rather than multiplying the total.
// Own RNG stream by construction (PlaceSurfaceCutters re-seeds seed+5000).
// Stamped, unlike the rim chips: a crater belongs in "holes_P" wherever it
// sits, and only a stamp says so.
static void PlaceBreakFaceCraters(const MeshView& midView, const std::vector<EVec>& mnormals,
	const std::vector<ExposedEdge>& midExposed, const std::vector<Bool>& breakFace,
	const EdgyParams& params, std::unordered_map<Int32, Int32>& idToClass,
	std::vector<m::Manifold>& secCutters)
{
	const Int32 midTris = midView.npolys;
	const EVec* mpts = midView.pts;
	const EdgyPoly* mpolys = midView.polys;
	std::vector<Bool> notBreak((size_t)midTris, true);
	double area = 0.0, breakArea = 0.0;
	for (Int32 i = 0; i < midTris; i++)
	{
		const EdgyPoly& cp = mpolys[i];
		const double a = m::la::length(m::la::cross(mpts[cp.b] - mpts[cp.a], mpts[cp.c] - mpts[cp.a])) * 0.5;
		area += a;
		if (breakFace[(size_t)i])
		{
			notBreak[(size_t)i] = false;
			breakArea += a;
		}
	}
	EdgyParams bp = params;
	bp.surfAmount = area > 0.0 ? PyRound(params.surfAmount * breakArea / area) : 0;
	// Own stream by construction: PlaceSurfaceCutters re-seeds seed+5000, so
	// this pass never depends on how many craters the primary one drew.
	std::vector<m::Manifold> bc = PlaceSurfaceCutters(midView, mnormals, midExposed,
		bp, &notBreak);
	for (m::Manifold& one : bc)
	{
		// stamped, unlike the rim chips: a crater belongs in "holes_P"
		// wherever it sits, and only a stamp says so
		one = one.AsOriginal();
		idToClass[(Int32)one.OriginalID()] = (Int32)DamageClass::Surface;
		secCutters.push_back(std::move(one));
	}
}

m::Manifold RunSecondaryPass(m::Manifold result, Int32 baseId,
	std::unordered_map<Int32, Int32>& idToClass, const EdgyParams& params,
	const EdgyHost& host, Bool breakPhase)
{
	// seed+1 for edge chips is the historical stream and stays put so its
	// goldens hold. COMPLETE offset registry: seed primary, +1 edge secondary,
	// +2 corners, +5000 surface, +6000 corner secondary, +6001 surface
	// secondary, +7000 fracture network, +7001 fracture spalls, +7002 fracture
	// subdivide (nucleation + growth for the per-level refinement passes),
	// +9000 break rim chips. Pick a new module's offset clear of ALL of these.
	const Bool hasBreak = !params.breakers.empty();
	const SecondarySpec spec[kSecondaryClasses] = {
		{ breakPhase ? 0 : params.secAmount, params.sizeMin, params.sizeMax,
		  params.depthMin, params.depthMax,
		  params.secSize, params.secDepth, params.seed + 1, params.chipRimSoft },
		{ breakPhase ? 0 : params.cornerSecAmount, params.cornerSizeMin, params.cornerSizeMax,
		  params.cornerDepthMin, params.cornerDepthMax,
		  params.cornerSecSize, params.cornerSecDepth, params.seed + 6000, params.cornerRimSoft },
		{ breakPhase ? 0 : params.surfSecAmount, params.surfSizeMin, params.surfSizeMax,
		  params.surfDepthMin, params.surfDepthMax,
		  params.surfSecSize, params.surfSecDepth, params.seed + 6001, params.chipRimSoft },
		// break rim chips: percentages of the CHIPS tab's primary ranges, since
		// the break rim is an object edge in every sense except when it appears
		{ breakPhase && hasBreak ? params.breakRimAmount : 0, params.sizeMin, params.sizeMax,
		  params.depthMin, params.depthMax,
		  params.breakRimSize, params.breakRimDepth, params.seed + 9000, params.chipRimSoft },
	};
	// craters on the break faces (EDGY_BREAK_SURFDMG) are placed here for the
	// same reason the rim chips are: the break faces do not exist before the
	// Boolean. They ride this pass rather than converting the result a second
	// time - the mid mesh, its normals and its class table are all right here.
	const Bool wantBreakCraters = breakPhase && hasBreak && params.breakSurfDmg
		&& params.surfAmount > 0;
	if (spec[0].amount <= 0 && spec[1].amount <= 0 && spec[2].amount <= 0
		&& spec[3].amount <= 0 && !wantBreakCraters)
		return result;
	if (result.NumTri() == 0)   // the damage consumed everything - nothing to fray
		return result;

#if EDGY_PROFILE
	const auto ts0 = ProfClock::now();
#endif
	const m::MeshGL mid = result.GetMeshGL();
#if EDGY_PROFILE
	const auto ts1 = ProfClock::now();
#endif

	const Int32 midTris = (Int32)(mid.triVerts.size() / 3);
	std::vector<bool> isChip((size_t)midTris, false);
	// which KIND of damage each chip triangle belongs to, via the id stamped
	// on its cutter - this is what makes per-element secondary settings
	// possible at all
	std::vector<Int32> triClass((size_t)midTris, NOTOK);
	const Int32 nMidRun = (Int32)mid.runOriginalID.size();
	if ((Int32)mid.runIndex.size() >= nMidRun + 1)
	{
		for (Int32 r = 0; r < nMidRun; r++)
		{
			if ((Int32)mid.runOriginalID[r] != baseId)
			{
				const Int32 t0 = (Int32)(mid.runIndex[r] / 3);
				const Int32 t1 = (Int32)(mid.runIndex[r + 1] / 3);
				auto itc = idToClass.find((Int32)mid.runOriginalID[r]);
				const Int32 cls = itc != idToClass.end() ? itc->second : NOTOK;
				for (Int32 t = t0; t < t1 && t < midTris; t++)
				{
					isChip[(size_t)t] = true;
					triClass[(size_t)t] = cls;
				}
			}
		}
	}

	// The break surface is a displaced heightfield: without the class-aware skip
	// every one of its facets reads as an object edge here, which would both
	// swamp the rim bucketing and - because `midExposed` doubles as the
	// edge-distance table for the break-face craters below - shrink every one of
	// those craters to nothing. Its RIM (exactly one side flagged) stays in.
	std::vector<Bool> breakFace;
	if (hasBreak && breakPhase)   // the damage phase runs before any break face exists
	{
		breakFace.assign((size_t)midTris, false);
		for (Int32 t = 0; t < midTris; t++)
			breakFace[(size_t)t] = triClass[(size_t)t] == (Int32)DamageClass::Break;
	}
	const Bool rimOnly = breakPhase && !breakFace.empty() && !wantBreakCraters;

	// ONE welded read of the MeshGL for both halves of the pass.
	const Int32 mv = (Int32)mid.NumVert();
	const Int32 np = (Int32)mid.numProp;
	// welded like every other MeshGL read - the break faces come off a
	// numProp-3 cutter, so with UVs on EVERY break rim vertex is split and
	// the edge pairing would never find the rim (see BuildWeldSlots)
	std::vector<Int32> slotOf;
	const Int32 welded = BuildWeldSlots(mid, slotOf);
	const Int32 nv = welded > 0 ? welded : mv;
	// `weldSlot`, not `slot`: the rim bucketing further down has its own `slot`
	auto weldSlot = [&](Int32 v) { return slotOf.empty() ? v : slotOf[(size_t)v]; };
	std::vector<EVec> midPtBuf((size_t)nv, EVec(0.0));
	for (Int32 i = 0; i < mv; i++)
	{
		const Int32 s = weldSlot(i);
		if (s >= 0 && s < nv)
			midPtBuf[(size_t)s] = EVec(mid.vertProperties[(size_t)i * np + 0],
										 mid.vertProperties[(size_t)i * np + 1],
										 mid.vertProperties[(size_t)i * np + 2]);
	}
	std::vector<EdgyPoly> midTriBuf((size_t)midTris);
	for (Int32 i = 0; i < midTris; i++)
		midTriBuf[(size_t)i] = EdgyPoly{ weldSlot((Int32)mid.triVerts[(size_t)i * 3 + 0]),
										weldSlot((Int32)mid.triVerts[(size_t)i * 3 + 1]),
										weldSlot((Int32)mid.triVerts[(size_t)i * 3 + 2]),
										weldSlot((Int32)mid.triVerts[(size_t)i * 3 + 2]) };
	const EVec* mpts = midPtBuf.data();
	const EdgyPoly* mpolys = midTriBuf.data();
	const MeshView midView{ mpts, nv, mpolys, midTris };
#if EDGY_PROFILE
	const auto ts2 = ProfClock::now();
#endif
	const std::vector<EVec> mnormals = PolyNormals(mpts, mpolys, midTris);
#if EDGY_PROFILE
	const auto ts3 = ProfClock::now();
#endif

	std::vector<ExposedEdge> midExposed;
	// In the break phase the other three buckets are zeroed (see `spec` above),
	// so the ONLY edges anything reads are those that land in rim[3] - and that
	// needs a Break triangle on exactly one side. Everything else is detected,
	// allocated and discarded. The one other consumer of the full set is the
	// break-face crater pass, which uses midExposed as its edge-distance table,
	// so the narrowing is off whenever that runs.
	// DetectBreakRim reads the MeshGL directly instead - same edges, same
	// order (see its header).
	// The damage phase deliberately keeps the full detection (its buckets are
	// the chip/corner/crater rims, which are everywhere, so nothing prunes), so
	// full rebuilds are unaffected - this is a breaker-drag lever only.
	if (rimOnly)
		DetectBreakRim(mpolys, midTris, (Int32)midPtBuf.size(), breakFace, mpts,
			mnormals, params.thresholdDeg, midExposed);
	else
		DetectExposed(midView, mnormals, params.thresholdDeg, midExposed, host,
			breakFace.empty() ? nullptr : &breakFace);
#if EDGY_PROFILE
	const auto ts4 = ProfClock::now();
#endif

	// one bucket per damage class, so each gets its own settings
	std::vector<ExposedEdge> rim[kSecondaryClasses];
	for (const ExposedEdge& e : midExposed)
	{
		Bool onChip = false, onBase = false;
		Int32 cls = NOTOK;
		for (const auto& r : e.reprs)
		{
			if (r.first >= 0 && r.first < midTris)
			{
				if (isChip[(size_t)r.first])
				{
					onChip = true;
					if (cls == NOTOK)
						cls = triClass[(size_t)r.first];
				}
				else
					onBase = true;
			}
		}
		const int slot = RimSlotOf(cls);
		if (onChip && onBase && e.convex
			&& slot >= 0 && spec[slot].amount > 0)
			rim[slot].push_back(e);
	}

	// Walk the rims as LOOPS, not as ridge chains: the turn-angle ceiling
	// that keeps object-edge chains from cutting corners must not apply
	// here, because a chip rim turns sharply at every one of its outline
	// points. With the object threshold it fragments into one chain per rim
	// EDGE, which makes Amount per Chip mean something else entirely and
	// dominates the rebuild. 180 deg accepts any continuation; junctions
	// still take the straightest. Each class scales its micro-chips off ITS
	// OWN primary size and depth and draws from its own seed offset, so
	// tuning corner secondaries never disturbs the chip ones.
	std::vector<m::Manifold> secCutters;
#if EDGY_PROFILE
	Int32 loopCount[kSecondaryClasses] = { 0, 0, 0, 0 };
#endif
	for (int cls = 0; cls < kSecondaryClasses; cls++)
	{
		if (spec[cls].amount <= 0 || rim[cls].empty())
			continue;
		std::vector<Chain> rimChains;
		GroupObjectEdges(rim[cls], mpts, 180.0, rimChains);
	#if EDGY_PROFILE
		loopCount[cls] = (Int32)rimChains.size();
	#endif

		ChipPlacement cp;
		cp.amount   = spec[cls].amount;
		cp.sizeMin  = spec[cls].sizeMin * spec[cls].sizeF;
		cp.sizeMax  = spec[cls].sizeMax * spec[cls].sizeF;
		// NOT cp.sizeMax: that is this pass's OWN, already-halved range, and
		// measuring against it would put every secondary chip at ratio 1.0 -
		// the full segment budget for a half-size chip, which is exactly the
		// waste this feature exists to remove. Measured against the parent's
		// sizeMax, a secondary at 0.5 lands near 7/8 and carries the same
		// facet size as a primary chip.
		cp.sizeRef  = params.sizeMax;
		cp.depthMin = spec[cls].depthMin * spec[cls].depthF;
		cp.depthMax = spec[cls].depthMax * spec[cls].depthF;
		cp.offset       = params.offset;
		cp.randomOffset = params.randomOffset;
		cp.detail       = params.detail;
		cp.seed         = spec[cls].seed;
		cp.rimSoft      = spec[cls].rimSoft;
		cp.stretch = 1.0;                // stretch is a PRIMARY-chip feature
			// Secondary chips are per rim LOOP: a chip's rim is one loop per chip,
			// so "2 per chip" is the only reading that means anything there.
			// The BREAK rim is not - it fragments into as many loops as the break
			// surface leaves boundaries, a count the user cannot see or predict,
			// and per-loop silently multiplies Amount by it. So Break's Amount is
			// a TOTAL across all break rims, distributed by arc length exactly
			// like the Chips tab's own Amount.
		cp.amountPerChain = cls != kBreakRimSlot;

		std::vector<m::Manifold> c = PlaceCutters(rimChains, mpts, mnormals, cp, nullptr, 0.0);
		for (m::Manifold& one : c)
			secCutters.push_back(std::move(one));
	}

	// craters on the break faces (see PlaceBreakFaceCraters)
	if (wantBreakCraters)
		PlaceBreakFaceCraters(midView, mnormals, midExposed, breakFace, params, idToClass, secCutters);

#if EDGY_PROFILE
	const auto ts5 = ProfClock::now();
#endif
	EdgyParallelFor(0, (int64_t)secCutters.size(), [&secCutters](int64_t i)
	{
		secCutters[(size_t)i].NumTri();
	});
#if EDGY_PROFILE
	const auto ts6 = ProfClock::now();
	HostLog(host, "[EdgyPROF-rim] midTris=" + std::to_string(midTris)
		+ " secCutters=" + std::to_string(secCutters.size())
		+ " breakRimEdges=" + std::to_string(rim[3].size())
		+ " breakLoops=" + std::to_string(loopCount[3]));
	HostLog(host, "[EdgyPROF-rim2] otherRimEdges=" + std::to_string(rim[0].size())
		+ "/" + std::to_string(rim[1].size()) + "/" + std::to_string(rim[2].size())
		+ " otherLoops=" + std::to_string(loopCount[0]) + "/" + std::to_string(loopCount[1])
		+ "/" + std::to_string(loopCount[2]));
	HostLog(host, "[EdgyPROF-rim3] getMeshGL=" + std::to_string(ProfMs(ts0, ts1))
		+ "ms meshview=" + std::to_string(ProfMs(ts1, ts2))
		+ "ms normals=" + std::to_string(ProfMs(ts2, ts3))
		+ "ms detect=" + std::to_string(ProfMs(ts3, ts4))
		+ "ms placeRim=" + std::to_string(ProfMs(ts4, ts5))
		+ "ms forceCut=" + std::to_string(ProfMs(ts5, ts6)) + "ms");
#endif
	for (const m::Manifold& cu : secCutters)
		result = result - cu;

	return result;
}

// --- topology rebuild from Manifold's coplanar faces -------------------------
// Which triangles are chip surface comes from Manifold's run ids (the same
// classification the "Chip Surface" selection uses). Coplanarity is decided
// here from the polygon normals with the same 0.5 degree tolerance the
// untriangulate command is configured with, NOT from Manifold's own
// `faceID`/`coplanarID`: that grouping is a flood fill with a float tolerance
// and splits a large flat face into thousands of patches.
//
// The N-gon OVERLAY on top still goes through the modeling command - see the
// plugin's topology block for why `NgonBase::BuildNgon` is not usable here.
//
// Chips are never merged: they are curved, and leaving them raw keeps the
// "Chip Surface" selection identical to triangle mode.
//
// Mode 3 (keep) pairs by input `faceID` instead of coplanarity and restores
// untouched input polygons exactly, including non-planar quads.
constexpr Float COPLANAR_COS = 0.99996192;   // cos(0.5 deg)

struct TopoBuild
{
	std::vector<EdgyPoly> polys;         // final polygon array
	std::vector<Int32>    chipPolys;     // final indices of the chip polygons
	std::vector<Int32>    crackPolys[3]; // fracture-crack polygons, per level
	std::vector<Int32>    holePolys;     // surface-crater polygons
	std::vector<Int32>    chipTris;      // MESH triangle indices (noise pass only)
	std::vector<Int32>    buildPolys;    // buildup surface (additive material)
	std::vector<Int32>    breakPolys;    // Breaker pre-pass cut surface
		// UV passthrough, all empty when the mesh carries no
	// UVs. `propCorner` holds 4 MeshGL property verts per emitted polygon
	// (NOTOK for a triangle's unused fourth) - the emitter reads the UVs off
	// them. `geoOf` maps every MeshGL vert to its welded C4D point slot,
	// because a UV seam splits one point into several property verts and the
	// result must not carry that split as duplicate points.
	std::vector<Int32>    propCorner;
	std::vector<Int32>    geoOf;
	Int32                 weldedCount = 0;
	// Per emitted polygon, the INPUT polygon index it came from, or NOTOK.
	// Only filled when the caller asked for it (EdgyParams::baseMap) and the
	// mesh actually carries faceID; empty otherwise, which is what keeps the
	// default path allocation-free.
	std::vector<Int32>    basePolyOf;
};

// Planar quad p0..p3 is convex when every corner turns the same way as the
// face normal. Concave (or self-intersecting) quads are left as two triangles.
Bool ConvexQuad(const EVec v[4], const EVec& n)
{
	for (int i = 0; i < 4; i++)
	{
		// operand-for-operand what C4D's Cross/Dot compute (same component
		// formula, same left-to-right fold), so the sign test is bit-identical
		const EVec e0 = v[(i + 1) & 3] - v[i];
		const EVec e1 = v[(i + 2) & 3] - v[(i + 1) & 3];
		if (m::la::dot(m::la::cross(e0, e1), n) < 0.0)
			return false;
	}
	return true;
}

// The state the two quad-pairing strategies share: the welded triangles
// (`tris`, overwritten IN PLACE with the quad as each pairing's last act), the
// raw property verts behind them, the classification, and the mate/used
// bookkeeping the emit loop reads.
struct TopoPairing
{
	const m::MeshGL& mesh;
	Int32 nt;
	Int32 nv;
	Bool haveUV;
	// Positions indexed by WELDED slot, which is what `tris` holds. Reading
	// mesh.vertProperties with a slot was the audit 2026-08-22 HIGH 1 defect:
	// the two index spaces coincide only while nothing is welded, and welding
	// happens exactly when the mesh carries UVs, so Keep UVs decided which
	// triangles merge.
	// EMPTY unless the caller merges: only PairByCoplanarity reads it, so the
	// default (Keep) path pays nothing. Read it from anywhere else - a Pos call
	// added to PairByFaceID, say - and fill it there first.
	const std::vector<EVec>& pos;
	std::vector<EdgyPoly>& tris;
	std::vector<EdgyPoly>& triProps;
	const std::vector<Bool>& isChip;
	std::vector<Int32>& mate;
	std::vector<Bool>& used;
};

static EVec Pos(const TopoPairing& P, Int32 slot)
{
	return P.pos[(size_t)slot];
}

// the property vert of welded corner `v` in triangle `t`. Only valid while
// tris[t] still holds its original triangle, which is the case at every call
// site - both pairings overwrite tris[t] as their last act.
static Int32 PropAt(const TopoPairing& P, Int32 t, Int32 v)
{
	const EdgyPoly& c = P.tris[(size_t)t];
	const EdgyPoly& p = P.triProps[(size_t)t];
	if (c.a == v) return p.a;
	if (c.b == v) return p.b;
	return p.c;
}

// Keep mode: base-run triangles carry their input polygon index as faceID
// (stamped by the host's conversion, maintained through both Booleans). An
// untouched quad survives as exactly its 2 triangles and is reassembled across
// its ORIGINAL diagonal - no coplanarity test, so a non-planar input quad comes
// back exactly as modelled; any other count means a cutter split the polygon
// and its fragments stay raw. Cutter runs are excluded - their faceIDs are
// Manifold's coplanarID fallback and can collide numerically with polygon
// indices (never group by faceID across runs).
static void PairByFaceID(TopoPairing& P, const EdgyPoly* inPolys, Int32 inCnt)
{
	std::vector<Int32> cnt((size_t)inCnt, 0);
	std::vector<Int32> tri0((size_t)inCnt, NOTOK);
	std::vector<Int32> tri1((size_t)inCnt, NOTOK);
	for (Int32 t = 0; t < P.nt; t++)
	{
		if (P.isChip[(size_t)t])
			continue;
		const Int32 f = (Int32)P.mesh.faceID[(size_t)t];
		if (f < 0 || f >= inCnt)
			continue;
		const Int32 c = ++cnt[(size_t)f];
		if (c == 1)
			tri0[(size_t)f] = t;
		else if (c == 2)
			tri1[(size_t)f] = t;
	}
	for (Int32 f = 0; f < inCnt; f++)
	{
		if (cnt[(size_t)f] != 2 || inPolys[f].c == inPolys[f].d)
			continue;
		const Int32 t = tri0[(size_t)f], j = tri1[(size_t)f];
		const EdgyPoly& ct = P.tris[(size_t)t];
		const EdgyPoly& cj = P.tris[(size_t)j];
		const Int32 tv[3] = { ct.a, ct.b, ct.c };
		const Int32 jv[3] = { cj.a, cj.b, cj.c };
		// find t's directed edge p->q whose endpoints both lie in j: the
		// shared diagonal (it runs q->p in j by consistent winding)
		Int32 p = NOTOK, q = NOTOK, rest = NOTOK;
		for (int s = 0; s < 3; s++)
		{
			const Int32 e0 = tv[s], e1 = tv[(s + 1) % 3];
			const Bool in0 = e0 == jv[0] || e0 == jv[1] || e0 == jv[2];
			const Bool in1 = e1 == jv[0] || e1 == jv[1] || e1 == jv[2];
			if (in0 && in1)
			{
				p = e0;
				q = e1;
				rest = tv[(s + 2) % 3];
				break;
			}
		}
		if (p == NOTOK)
			continue;   // two disjoint fragments of a cut quad - stay raw
		Int32 far = NOTOK;
		for (int k = 0; k < 3; k++)
			if (jv[k] != p && jv[k] != q)
				far = jv[k];
		if (far == NOTOK)
			continue;
		// no ConvexQuad / coplanarity test on purpose: non-planar input
		// quads must come back exactly as modelled
		if (P.haveUV)
		{
			// both halves are the same INPUT polygon, which carried one
			// UVWStruct, so the shared diagonal cannot be a seam here -
			// unlike the coplanar merge below, which needs a guard
			P.triProps[(size_t)t] = EdgyPoly{ PropAt(P, t, p), PropAt(P, j, far),
											PropAt(P, t, q), PropAt(P, t, rest) };
		}
		P.tris[(size_t)t] = EdgyPoly{ p, far, q, rest };
		P.mate[(size_t)t] = j;
		P.used[(size_t)t] = P.used[(size_t)j] = true;
	}
}

// Quads / N-gons: coplanar neighbouring triangles of the un-chipped surfaces,
// greedily and in triangle order (0.5 deg COPLANAR_COS, convex quads only,
// never across a UV seam).
static void PairByCoplanarity(TopoPairing& P)
{
	std::vector<EVec> tn((size_t)P.nt);
	EdgyParallelFor(0, (int64_t)P.nt, [&](int64_t i)
	{
		const EdgyPoly& c = P.tris[(size_t)i];
		EVec n = m::la::cross(Pos(P, c.b) - Pos(P, c.a), Pos(P, c.c) - Pos(P, c.a));
		const double len = m::la::length(n);
		// C4D's Vector::Normalize reciprocates ONCE and multiplies (maxon
		// vec.h: il = Inverse(Sqrt(..)); x *= il), so this must too -
		// m::la::normalize divides component-wise and would land a ULP off,
		// which is enough to flip a borderline COPLANAR_COS decision.
		if (len > 0)
			n = n * (1.0 / len);
		tn[(size_t)i] = n;
	});
	// Own adjacency (edgy_adjacency.h). Only face[] is read here, and the mesh
	// is Manifold output welded back to one index per point, so every edge has
	// exactly two triangles.
	EdgyAdjacency nb;
	// no adjacency (an empty mesh) skips the pairing entirely - the emit loop
	// below then simply produces unmerged triangles
	if (nb.Build(MeshView{ nullptr, P.nv, P.tris.data(), P.nt }))
	{
	const int sides[3] = { 0, 1, 3 };   // side 2 is the degenerate c-d of a triangle
	for (Int32 t = 0; t < P.nt; t++)
	{
		if (P.used[(size_t)t] || P.isChip[(size_t)t])
			continue;
		const EdgyAdjInfo* info = nb.GetInfo(t);
		const EdgyPoly& ct = P.tris[(size_t)t];
		const Int32 tv[4] = { ct.a, ct.b, ct.c, ct.d };
		const EVec n = tn[(size_t)t];
		for (int si = 0; si < 3; si++)
		{
			const int s = sides[si];
			const Int32 j = info->face[s];
			if (j < 0 || j >= P.nt || j == t || P.used[(size_t)j])
				continue;
			if (P.isChip[(size_t)j] || m::la::dot(n, tn[(size_t)j]) < COPLANAR_COS)
				continue;
			const Int32 p = tv[s], q = tv[(s + 1) & 3];
			// third vertex of BOTH triangles by exclusion - a triangle is
			// stored as (a,b,c,c), so tv[(s+2)&3] would hand back c again
			// for side 1 and silently drop a corner
			const EdgyPoly& cj = P.tris[(size_t)j];
			const Int32 tv3[3] = { ct.a, ct.b, ct.c };
			const Int32 jv[3] = { cj.a, cj.b, cj.c };
			Int32 rest = NOTOK, far = NOTOK;
			for (int k = 0; k < 3; k++)
			{
				if (rest == NOTOK && tv3[k] != p && tv3[k] != q) rest = tv3[k];
				if (far == NOTOK && jv[k] != p && jv[k] != q) far = jv[k];
			}
			if (far == NOTOK || rest == NOTOK)
				continue;
			// t is p->q->rest, the neighbour replaces p->q with p->far->q
			const EVec quad[4] = { Pos(P, p), Pos(P, far), Pos(P, q), Pos(P, rest) };
			if (!ConvexQuad(quad, n))
				continue;
			// never merge ACROSS a UV seam: a C4D quad carries one UV per
			// corner, so a shared edge whose two sides disagree would lose
			// one of them silently. Unlike Keep mode these two triangles
			// can come from different input polygons.
			if (P.haveUV && (PropAt(P, t, p) != PropAt(P, j, p)
						|| PropAt(P, t, q) != PropAt(P, j, q)))
				continue;
			if (P.haveUV)
				P.triProps[(size_t)t] = EdgyPoly{ PropAt(P, t, p), PropAt(P, j, far),
												PropAt(P, t, q), PropAt(P, t, rest) };
			P.tris[(size_t)t] = EdgyPoly{ p, far, q, rest };
			P.mate[(size_t)t] = j;
			P.used[(size_t)t] = P.used[(size_t)j] = true;
			break;
		}
	}
	}
}

void BuildTopology(const m::MeshGL& mesh, Int32 baseId, Int32 topology,
	Bool wantChipTris, const std::unordered_map<Int32, Int32>& idToClass,
	const EdgyPoly* inPolys, Int32 inCnt, Bool baseMap, TopoBuild& tb)
{
	const Int32 nv = (Int32)mesh.NumVert();
	const Int32 nt = (Int32)mesh.NumTri();

	// A UV seam splits one geometric point into several property verts. ALL
	// topology work below - quad pairing, Keep-mode restoration, the adjacency
	// pass - is adjacency work and must see ONE index per point, or two
	// triangles meeting across a seam look unconnected and every seam stays
	// triangles. Manifold hands us the identity in mergeFromVert/mergeToVert;
	// its own doc calls them "simply a union", so chains are resolved rather
	// than assumed to be depth 1.
	tb.weldedCount = BuildWeldSlots(mesh, tb.geoOf);
	const Bool haveUV = tb.weldedCount > 0;
	auto geo = [&](Int32 v) { return haveUV ? tb.geoOf[(size_t)v] : v; };

	std::vector<Bool> isChip((size_t)nt, false);
	// Per-kind classification via the id stamped on each cutter: fracture
	// cracks carry their LEVEL (own selection per level, dark slot material),
	// surface craters get their own "holes" selection, fracture spall chips
	// join the chips. The Chips tab's noise reaches none of those three -
	// craters carry their own floor noise, the fracture module owns its own
	// displacement.
	std::vector<Bool> noNoise((size_t)nt, false);
	std::vector<Int32> crackLvl((size_t)nt, NOTOK);   // 0..2 for fracture cracks
	std::vector<Bool> isHole((size_t)nt, false);
	std::vector<Bool> isBuild((size_t)nt, false);
	std::vector<Bool> isBreak((size_t)nt, false);
	const Int32 nRun = (Int32)mesh.runOriginalID.size();
	const Bool merge = topology == EDGY_TOPO_QUADS || topology == EDGY_TOPO_NGONS;
	const Bool keep = topology == EDGY_TOPO_KEEP;
	if ((Int32)mesh.runIndex.size() >= nRun + 1)
	{
		for (Int32 r = 0; r < nRun; r++)
		{
			const Int32 t0 = (Int32)(mesh.runIndex[r] / 3);
			const Int32 t1 = (Int32)(mesh.runIndex[r + 1] / 3);
			const Bool chip = (Int32)mesh.runOriginalID[r] != baseId;
			auto itc = idToClass.find((Int32)mesh.runOriginalID[r]);
			const Int32 cls = itc != idToClass.end() ? itc->second : NOTOK;
			const Int32 lvl = (cls >= (Int32)DamageClass::Fracture1
							&& cls <= (Int32)DamageClass::Fracture3)
				? cls - (Int32)DamageClass::Fracture1 : NOTOK;
			const Bool hole = cls == (Int32)DamageClass::Surface;
			const Bool build = cls == (Int32)DamageClass::Buildup;
			const Bool brk = cls == (Int32)DamageClass::Break;
			const Bool quiet = hole || build || brk || cls >= (Int32)DamageClass::Fracture1;
			for (Int32 t = t0; t < t1 && t < nt; t++)
			{
				isChip[(size_t)t] = chip;
				noNoise[(size_t)t] = quiet;
				crackLvl[(size_t)t] = lvl;
				isHole[(size_t)t] = hole;
				isBuild[(size_t)t] = build;
				isBreak[(size_t)t] = brk;
			}
		}
	}

	// EdgyPoly, not a host polygon type: the pairing pass below feeds them
	// straight to EdgyAdjacency. Same (a,b,c,c) triangle storage, so every
	// side/edge convention holds.
	std::vector<EdgyPoly> tris((size_t)nt);
	// the RAW property verts behind each triangle, same corner order - the
	// emitter reads the UVs off them, and the quad pairing carries them along
	std::vector<EdgyPoly> triProps;
	if (haveUV)
		triProps.resize((size_t)nt);
	for (Int32 t = 0; t < nt; t++)
	{
		const Int32 a = (Int32)mesh.triVerts[t * 3 + 0];
		const Int32 b = (Int32)mesh.triVerts[t * 3 + 1];
		const Int32 c = (Int32)mesh.triVerts[t * 3 + 2];
		if (haveUV)
			triProps[(size_t)t] = EdgyPoly{ a, b, c, c };
		tris[(size_t)t] = EdgyPoly{ geo(a), geo(b), geo(c), geo(c) };
	}
	// pair coplanar neighbours into quads, greedily and in triangle order
	std::vector<Int32> mate((size_t)nt, NOTOK);   // the triangle merged INTO this one
	std::vector<Bool> used((size_t)nt, false);
	// One position per welded slot, built the way the result writeback does it
	// (iterate RAW verts, map to slot) - never the reverse. Without UVs there
	// is no welding, so the slot IS the raw index and the array is raw-sized.
	// Only the coplanar pairing reads it: PairByFaceID never calls `Pos`, so
	// Keep (the default) and Triangles allocate nothing.
	std::vector<EVec> weldedPos;
	if (merge)
	{
		const Int32 np = (Int32)mesh.numProp;
		weldedPos.resize((size_t)(haveUV ? tb.weldedCount : nv));
		for (Int32 i = 0; i < nv; i++)
		{
			const Int32 slot = haveUV ? tb.geoOf[(size_t)i] : i;
			if (slot < 0 || (size_t)slot >= weldedPos.size())
				continue;
			weldedPos[(size_t)slot] = EVec(mesh.vertProperties[(size_t)i * np + 0],
				mesh.vertProperties[(size_t)i * np + 1],
				mesh.vertProperties[(size_t)i * np + 2]);
		}
	}
	// `nv` in the SAME space as `tris`: the adjacency sizes its buckets from it,
	// and the raw count would be the very index-space mismatch fixed above.
	TopoPairing pairing{ mesh, nt, haveUV ? tb.weldedCount : nv, haveUV, weldedPos,
						tris, triProps, isChip, mate, used };
	if (keep && inPolys != nullptr && (Int32)mesh.faceID.size() == nt)
		PairByFaceID(pairing, inPolys, inCnt);
	if (merge)
		PairByCoplanarity(pairing);

	// emit in triangle order: quad owners carry their partner, partners vanish
	std::vector<Bool> consumed((size_t)nt, false);
	for (Int32 t = 0; t < nt; t++)
		if (mate[(size_t)t] != NOTOK)
			consumed[(size_t)mate[(size_t)t]] = true;

	// The base map (EdgyParams::baseMap): which INPUT polygon each emitted
	// polygon came from. Only base-run triangles qualify - cutter runs carry
	// faceIDs too, but those are Manifold's coplanarID fallback and collide
	// numerically with real polygon indices, so `isChip` is a correctness
	// filter here and not an optimisation (never group by faceID across runs).
	const Bool wantBase = baseMap && (Int32)mesh.faceID.size() == nt;
	auto baseOf = [&](Int32 t) -> Int32
	{
		if (isChip[(size_t)t])
			return NOTOK;
		const Int32 f = (Int32)mesh.faceID[(size_t)t];
		return (f >= 0 && f < inCnt) ? f : NOTOK;
	};

	tb.polys.reserve((size_t)nt);
	if (haveUV)
		tb.propCorner.reserve((size_t)nt * 4);
	if (wantBase)
		tb.basePolyOf.reserve((size_t)nt);
	for (Int32 t = 0; t < nt; t++)
	{
		if (consumed[(size_t)t])
			continue;
		const Int32 idx = (Int32)tb.polys.size();
		tb.polys.push_back(tris[(size_t)t]);
		if (wantBase)
		{
			// A merged polygon takes the id its halves agree on. In Keep mode
			// they agree by construction (PairByFaceID pairs BY that id); a
			// coplanarity merge can join two DIFFERENT input polygons, and then
			// the honest answer is "neither" rather than an arbitrary winner -
			// a quad in two selections at once has no correct material.
			const Int32 mt = mate[(size_t)t];
			const Int32 bt = baseOf(t);
			tb.basePolyOf.push_back(mt == NOTOK || baseOf(mt) == bt ? bt : NOTOK);
		}
		if (haveUV)
		{
			const EdgyPoly& pc = triProps[(size_t)t];
			const Bool quad = tris[(size_t)t].c != tris[(size_t)t].d;
			tb.propCorner.push_back(pc.a);
			tb.propCorner.push_back(pc.b);
			tb.propCorner.push_back(pc.c);
			tb.propCorner.push_back(quad ? pc.d : NOTOK);
		}
		if (crackLvl[(size_t)t] != NOTOK)
		{
			tb.crackPolys[(size_t)crackLvl[(size_t)t]].push_back(idx);
		}
		else if (isHole[(size_t)t])
		{
			tb.holePolys.push_back(idx);
		}
		else if (isBuild[(size_t)t])
		{
			tb.buildPolys.push_back(idx);
		}
		else if (isBreak[(size_t)t])
		{
			tb.breakPolys.push_back(idx);
		}
		else if (isChip[(size_t)t])
		{
			tb.chipPolys.push_back(idx);
			if (wantChipTris && !noNoise[(size_t)t])
				tb.chipTris.push_back(t);
		}
	}

}

// --- noise displacement ------------------------------------------------------
// Displaces `points` (the welded output points) in place. `EdgyNoise` is a pure
// function of position, and `pv / sc` goes through EVec's genuine elementwise
// division (linalg's op_div), not C4D Vector's reciprocal-multiplying operator/.
void ApplyNoise(EVec* points, Int32 pointCount, const m::MeshGL& mesh,
	const std::vector<Int32>& chipTris, const EdgyParams& params,
	const std::vector<Int32>& geoOf, Int32 weldedCount)
{
	const Int32 nt = (Int32)mesh.NumTri();
	const Int32 mv = (Int32)mesh.NumVert();
	const Int32 np = (Int32)mesh.numProp;
	// EVERYTHING here works in welded point slots, not MeshGL verts. With UVs
	// on, a cutter stays at numProp 3 while the base carries u/v, so every
	// chip RIM vertex is split into two property verts - and the rim detection
	// below is precisely "a vertex that is in a chip triangle AND a base one".
	// Unwelded, neither half would ever qualify, every rim point would count
	// as chip interior, and the noise would tear the seam open.
	const Int32 nv = weldedCount > 0 ? weldedCount : mv;
	auto slot = [&](Int32 v) { return geoOf.empty() ? v : geoOf[(size_t)v]; };
	std::vector<m::vec3> posOf((size_t)nv, m::vec3(0.0, 0.0, 0.0));
	for (Int32 v = 0; v < mv; v++)
	{
		const Int32 s = slot(v);
		if (s >= 0 && s < nv)
			posOf[(size_t)s] = m::vec3(mesh.vertProperties[(size_t)v * np + 0],
									   mesh.vertProperties[(size_t)v * np + 1],
									   mesh.vertProperties[(size_t)v * np + 2]);
	}
	auto pos = [&](Int32 s) { return posOf[(size_t)s]; };

	std::vector<bool> mask((size_t)nt, false);
	for (Int32 t : chipTris)
		mask[t] = true;

	std::vector<bool> inChip((size_t)nv, false), inBase((size_t)nv, false);
	for (Int32 t = 0; t < nt; t++)
	{
		const Int32 a = slot((Int32)mesh.triVerts[t * 3 + 0]);
		const Int32 b = slot((Int32)mesh.triVerts[t * 3 + 1]);
		const Int32 c = slot((Int32)mesh.triVerts[t * 3 + 2]);
		if (mask[t]) { inChip[a] = inChip[b] = inChip[c] = true; }
		else         { inBase[a] = inBase[b] = inBase[c] = true; }
	}
	std::vector<Int32> interior, rim;
	for (Int32 v = 0; v < nv; v++)
	{
		if (inChip[v] && !inBase[v]) interior.push_back(v);   // chip-only verts
		if (inChip[v] && inBase[v])  rim.push_back(v);        // seam verts
	}
	if (interior.empty())
		return;

	// area-weighted vertex normals from chip triangles only
	std::vector<m::vec3> vn((size_t)nv, m::vec3(0.0, 0.0, 0.0));
	for (Int32 t = 0; t < nt; t++)
	{
		if (!mask[t])
			continue;
		const Int32 a = slot((Int32)mesh.triVerts[t * 3 + 0]);
		const Int32 b = slot((Int32)mesh.triVerts[t * 3 + 1]);
		const Int32 c = slot((Int32)mesh.triVerts[t * 3 + 2]);
		const m::vec3 fn = m::la::cross(pos(b) - pos(a), pos(c) - pos(a));
		vn[a] = vn[a] + fn;
		vn[b] = vn[b] + fn;
		vn[c] = vn[c] + fn;
	}

	const double sc = MaxD(1e-6, params.noiseScale);
	// smoothstep falloff toward the rim so the seam stays put. Only rim
	// vertices closer than half = 0.5*sc matter - beyond that the weight
	// clamps to 1.0 anyway - so the rim is bucketed into a uniform grid of
	// cell size `half` and each interior vertex scans 27 cells. Never scan
	// every rim vertex per interior vertex: that is O(interior x rim) and
	// freezes chip-heavy scenes for seconds.
	std::vector<double> w(interior.size(), 1.0);
	if (!rim.empty())
	{
		const double half = 0.5 * sc;
		auto cellOf = [&](double v) { return (int64_t)std::floor(v / half); };
		// Masked, not trusted to the range (audit 2026-08-22, LOW 26). Out of
		// range the old form was worse than a collision: a NEGATIVE biased cell
		// let its sign bits swallow the other two fields, and the z field's << 42
		// overflowed int64_t, which is UB. Masking keeps collisions at 2^21 cells
		// apart, which no real object spans.
		auto packKey = [](int64_t x, int64_t y, int64_t z) -> int64_t
		{
			return ((x + (1 << 20)) & 0x1FFFFF)
				| (((y + (1 << 20)) & 0x1FFFFF) << 21)
				| (((z + (1 << 20)) & 0x1FFFFF) << 42);
		};
		std::unordered_map<int64_t, std::vector<Int32>> grid;
		grid.reserve(rim.size());
		for (Int32 rv : rim)
		{
			const m::vec3 rp = pos(rv);
			grid[packKey(cellOf(rp.x), cellOf(rp.y), cellOf(rp.z))].push_back(rv);
		}
		for (size_t i = 0; i < interior.size(); i++)
		{
			const m::vec3 iv = pos(interior[i]);
			const int64_t bx = cellOf(iv.x), by = cellOf(iv.y), bz = cellOf(iv.z);
			double dmin = std::numeric_limits<double>::infinity();
			for (int64_t dx = -1; dx <= 1; dx++)
				for (int64_t dy = -1; dy <= 1; dy++)
					for (int64_t dz = -1; dz <= 1; dz++)
					{
						auto it = grid.find(packKey(bx + dx, by + dy, bz + dz));
						if (it == grid.end())
							continue;
						for (Int32 rv : it->second)
						{
							const m::vec3 d = iv - pos(rv);
							const double dd = m::la::dot(d, d);
							if (dd < dmin) dmin = dd;
						}
					}
			if (dmin == std::numeric_limits<double>::infinity())
				continue;   // nothing within reach -> weight stays 1.0
			dmin = std::sqrt(dmin);
			double ww = dmin / half;
			if (ww < 0.0) ww = 0.0;
			if (ww > 1.0) ww = 1.0;
			w[i] = ww * ww * (3.0 - 2.0 * ww);
		}
	}

	const EVec off(params.seed * 37.61, params.seed * 71.23, params.seed * 13.37);
	for (size_t i = 0; i < interior.size(); i++)
	{
		const Int32 idx = interior[i];
		if (idx < 0 || idx >= pointCount)
			continue;
		const m::vec3 p = pos(idx);
		double ln = m::la::length(vn[idx]);
		if (ln == 0.0) ln = 1.0;
		const EVec pv(p.x, p.y, p.z);
		// EdgyNoise returns 0..1 - center it so chips dent in AND out
		const double d = (EdgyNoise(pv / sc + off) - 0.5) * 2.0;
		const m::vec3 n = vn[idx] * (params.noiseStrength * d * w[i] / ln);
		points[idx] = EVec(p.x + n.x, p.y + n.y, p.z + n.z);
	}
}

} // anonymous namespace


// --- BuildWorn ---------------------------------------------------------------

m::Manifold BuildInputManifold(const double* xyz, size_t nv, const int32_t* abcd, size_t np,
	uint32_t originalId, bool stampFaceIds, const double* uvs)
{
	m::MeshGL mesh;
	if (uvs == nullptr)
	{
		mesh.numProp = 3;
		mesh.vertProperties.resize(nv * 3);
		for (size_t i = 0; i < nv * 3; i++)
			mesh.vertProperties[i] = (float)xyz[i];
		for (size_t i = 0; i < np; i++)
		{
			const int32_t* cp = abcd + i * 4;
			mesh.triVerts.push_back((uint32_t)cp[0]);
			mesh.triVerts.push_back((uint32_t)cp[1]);
			mesh.triVerts.push_back((uint32_t)cp[2]);
			if (stampFaceIds)
				mesh.faceID.push_back((uint32_t)i);
			if (cp[2] != cp[3])
			{
				mesh.triVerts.push_back((uint32_t)cp[0]);
				mesh.triVerts.push_back((uint32_t)cp[2]);
				mesh.triVerts.push_back((uint32_t)cp[3]);
				if (stampFaceIds)
					mesh.faceID.push_back((uint32_t)i);   // same id for both halves of a quad
			}
		}
		// one run covering everything; the constructor fills runIndex itself
		mesh.runOriginalID.push_back(originalId);
		return m::Manifold(mesh);
	}

	mesh.numProp = 5;
	mesh.vertProperties.reserve(nv * 5);
	// A property vert is a distinct (point, u, v). Manifold's own docs describe
	// exactly this split and ask for the merge vectors built below (its mesh.h,
	// the cube-with-normals example). Almost every point has one UV, so the
	// per-point chain is length 1 and costs a single compare; only a seam adds
	// a link.
	std::vector<Int32> headProp(nv, NOTOK);
	std::vector<Int32> nextProp;
	nextProp.reserve(nv);
	auto propFor = [&](Int32 point, float u, float v) -> uint32_t
	{
		for (Int32 p = headProp[(size_t)point]; p != NOTOK; p = nextProp[(size_t)p])
		{
			if (mesh.vertProperties[(size_t)p * 5 + 3] == u
				&& mesh.vertProperties[(size_t)p * 5 + 4] == v)
				return (uint32_t)p;
		}
		const Int32 p = (Int32)(mesh.vertProperties.size() / 5);
		mesh.vertProperties.push_back((float)xyz[(size_t)point * 3 + 0]);
		mesh.vertProperties.push_back((float)xyz[(size_t)point * 3 + 1]);
		mesh.vertProperties.push_back((float)xyz[(size_t)point * 3 + 2]);
		mesh.vertProperties.push_back(u);
		mesh.vertProperties.push_back(v);
		nextProp.push_back(headProp[(size_t)point]);
		headProp[(size_t)point] = p;
		return (uint32_t)p;
	};

	for (size_t i = 0; i < np; i++)
	{
		const int32_t* cp = abcd + i * 4;
		const double* uv = uvs + i * 8;   // a.u,a.v, b.u,b.v, c.u,c.v, d.u,d.v
		const uint32_t a = propFor(cp[0], (float)uv[0], (float)uv[1]);
		const uint32_t b = propFor(cp[1], (float)uv[2], (float)uv[3]);
		const uint32_t c = propFor(cp[2], (float)uv[4], (float)uv[5]);
		mesh.triVerts.push_back(a);
		mesh.triVerts.push_back(b);
		mesh.triVerts.push_back(c);
		if (stampFaceIds)
			mesh.faceID.push_back((uint32_t)i);
		if (cp[2] != cp[3])
		{
			const uint32_t d = propFor(cp[3], (float)uv[6], (float)uv[7]);
			mesh.triVerts.push_back(a);
			mesh.triVerts.push_back(c);
			mesh.triVerts.push_back(d);
			if (stampFaceIds)
				mesh.faceID.push_back((uint32_t)i);
		}
	}
	// A point no polygon references still has to exist, or the vertex count
	// silently changes for the orphan points that survive the no-UV path.
	for (size_t i = 0; i < nv; i++)
	{
		if (headProp[i] == NOTOK)
			propFor((Int32)i, 0.0f, 0.0f);
	}
	// Every extra property vert of a point merges into that point's first.
	// propFor pushes to the FRONT, so headProp holds the newest and the chain
	// behind it is the rest - all of them merge into head, which is one of
	// them, so the union is the whole point either way.
	for (size_t i = 0; i < nv; i++)
	{
		const Int32 head = headProp[i];
		if (head == NOTOK)
			continue;
		for (Int32 p = nextProp[(size_t)head]; p != NOTOK; p = nextProp[(size_t)p])
		{
			mesh.mergeFromVert.push_back((uint32_t)p);
			mesh.mergeToVert.push_back((uint32_t)head);
		}
	}

	mesh.runOriginalID.push_back(originalId);
	return m::Manifold(mesh);
}

// ---------------------------------------------------------------------------
// Tile Offset (ids 1192/1193). The cells a crack network encloses are not
// objects, not selections and not anything the rest of this file names - but
// they ARE the connected components of the undamaged base surface, which the
// emit stage already knows: the host derives its "surface_P" selection from
// exactly the same complement (edgy_result.cpp, ApplyBaseSelection).
//
// TWO barriers define a tile and BOTH are load-bearing. A damage polygon is
// never part of a tile, and a hard dihedral edge of the object itself blocks
// the flood fill. Drop the second one and every cell stays connected around
// the solid's undamaged back side: the whole mesh becomes ONE component, this
// pass translates the object rigidly, and the feature is silently dead with no
// error anywhere. That is not hypothetical - it is what the spike measured
// before the barrier existed (22 components on a slab, one of them holding
// 42051 of 47000 polygons). check_tile_offset case 5 is the witness.
//
// A point shared by two tiles is PINNED, not averaged. Averaging the two
// translations inverts polygons at the seam (14 of 2654 at 40% offset,
// measured); pinning inverts none, because the tile still travels rigidly and
// only the handful of polygons touching the seam stretch.
//
// Nothing here changes topology, only positions. The groove wall between two
// tiles at different heights simply stretches, so the welded closed mesh the
// Boolean produced stays welded and closed.
constexpr double TILE_CREASE_DOT = 0.9396926;   // cos(20 deg)

// `polys` and `basePolyOf` are passed in rather than read off `tb`, and that is
// not a style choice: by the time this runs, the emit stage has already MOVED
// both out of the TopoBuild and into the result (out.polys, out.basePolyOf).
// Reading tb.polys here would see an empty vector and the pass would silently
// do nothing at all. The damage index lists are still owned by `tb` at that
// point, so those do come from it.
static void ApplyTileOffset(EVec* points, Int32 pointCount,
	const std::vector<EdgyPoly>& polys, const std::vector<Int32>& basePolyOf,
	const TopoBuild& tb, const std::vector<bool>* avoidPoly,
	const EdgyParams& params)
{
	const Int32 npoly = (Int32)polys.size();
	if (!(params.fractTileOffset > 0.0) || npoly <= 0 || pointCount <= 0)
		return;

	// class per emitted polygon: 0 base, -1 damage, -2 base but avoided
	std::vector<Int32> cls((size_t)npoly, 0);
	auto markDamage = [&](const std::vector<Int32>& v)
	{
		for (Int32 i : v)
			if (i >= 0 && i < npoly)
				cls[(size_t)i] = -1;
	};
	markDamage(tb.chipPolys);
	markDamage(tb.holePolys);
	markDamage(tb.buildPolys);
	markDamage(tb.breakPolys);
	// A crack polygon carries its level, and that is what gives the tile on the
	// other side of it a reference depth further down.
	std::vector<Int32> lvlOf((size_t)npoly, NOTOK);
	for (Int32 l = 0; l < 3; l++)
	{
		for (Int32 i : tb.crackPolys[(size_t)l])
		{
			if (i >= 0 && i < npoly)
			{
				cls[(size_t)i] = -1;
				lvlOf[(size_t)i] = l;
			}
		}
	}
	// The Avoid region is a barrier exactly like damage is, and its points are
	// frozen on top of that. basePolyOf is only filled when the caller asked
	// for the base map, so an empty one means "nothing to honour" rather than
	// an error.
	if (avoidPoly != nullptr && (Int32)basePolyOf.size() == npoly)
	{
		for (Int32 i = 0; i < npoly; i++)
		{
			const Int32 b = basePolyOf[(size_t)i];
			if (cls[(size_t)i] == 0 && b >= 0 && (size_t)b < avoidPoly->size()
				&& (*avoidPoly)[(size_t)b])
				cls[(size_t)i] = -2;
		}
	}

	auto faceNormal = [&](const EdgyPoly& p)
	{
		const EVec a = points[p.a], b = points[p.b];
		const EVec c = points[p.c], d = points[p.d];
		return p.c != p.d ? m::la::cross(c - a, d - b)
						  : m::la::cross(b - a, c - a);
	};
	auto cornerCount = [](const EdgyPoly& p) { return p.c != p.d ? 4 : 3; };
	auto cornerAt = [](const EdgyPoly& p, Int32 k)
	{
		return k == 0 ? p.a : (k == 1 ? p.b : (k == 2 ? p.c : p.d));
	};

	std::vector<Int32> parent((size_t)npoly);
	for (Int32 i = 0; i < npoly; i++)
		parent[(size_t)i] = i;
	auto find = [&parent](Int32 x)
	{
		while (parent[(size_t)x] != x)
		{
			parent[(size_t)x] = parent[(size_t)parent[(size_t)x]];
			x = parent[(size_t)x];
		}
		return x;
	};

	// One sweep over every polygon builds the edge map; the SECOND face on an
	// edge is where both the union and the level bookkeeping happen.
	std::unordered_map<UInt64, Int32> firstOf;
	firstOf.reserve((size_t)npoly * 2);
	// (base face, crack level) pairs, folded in after every union below - a
	// root is only final once the whole map has been walked
	std::vector<std::pair<Int32, Int32>> bounding;
	// points a real crease passes through - see the point merge below
	std::vector<bool> creasePt((size_t)pointCount, false);
	for (Int32 i = 0; i < npoly; i++)
	{
		const EdgyPoly& p = polys[(size_t)i];
		const Int32 n = cornerCount(p);
		for (Int32 k = 0; k < n; k++)
		{
			const Int32 u = cornerAt(p, k);
			const Int32 v = cornerAt(p, k == 0 ? n - 1 : k - 1);
			const UInt64 key = ((UInt64)(UInt32)(u < v ? u : v) << 32)
				| (UInt64)(UInt32)(u < v ? v : u);
			auto it = firstOf.find(key);
			if (it == firstOf.end())
			{
				firstOf.emplace(key, i);
				continue;
			}
			const Int32 j = it->second;
			const Int32 ci = cls[(size_t)i], cj = cls[(size_t)j];
			if (ci == 0 && cj == 0)
			{
				const EVec ni = faceNormal(polys[(size_t)i]);
				const EVec nj = faceNormal(polys[(size_t)j]);
				const double li = m::la::length(ni), lj = m::la::length(nj);
				if (li > 1e-12 && lj > 1e-12)
				{
					if (m::la::dot(ni / li, nj / lj) >= TILE_CREASE_DOT)
					{
						const Int32 ra = find(i), rb = find(j);
						if (ra != rb)
							parent[(size_t)rb] = ra;
					}
					else
					{
						// a real crease of the object runs along this edge, so
						// both its endpoints sit ON that crease
						if (u >= 0 && u < pointCount)
							creasePt[(size_t)u] = true;
						if (v >= 0 && v < pointCount)
							creasePt[(size_t)v] = true;
					}
				}
			}
			else if (ci == 0 && cj == -1 && lvlOf[(size_t)j] != NOTOK)
				bounding.emplace_back(i, lvlOf[(size_t)j]);
			else if (cj == 0 && ci == -1 && lvlOf[(size_t)i] != NOTOK)
				bounding.emplace_back(j, lvlOf[(size_t)i]);
		}
	}
	// Two tiles that share a POINT are not separated by a groove there. The mesh
	// runs straight through that vertex, so nothing can absorb a difference
	// between them: pinning it shears the polygons around it into a flat facet,
	// and because those polygons are small next to the offset (median edge 0.85
	// against a 0.5 shift, measured) the facet stands up at 30 to 50 degrees.
	// That is what the promo wall showed as "perfect straight cuts" - 195
	// tilted base polygons, of which 181 were pinned by exactly this. So the
	// tiles travel together.
	//
	// EXCEPT where a real crease passes through the point. That is the object's
	// own hard edge, the thing the crease barrier exists to keep apart, and
	// merging there chains a slab's top face to its sides and around the back
	// until the whole object is ONE tile again - the failure this pass is built
	// to avoid. The test is on EDGES because that is where the crease barrier
	// is defined: a point is on a crease when a base-base edge through it bends
	// more than the limit. Measured with this rule: the wall drops to 28 tilted
	// polygons while the slab and the cube references do not merge at all.
	{
		std::vector<Int32> ownerOf((size_t)pointCount, NOTOK);
		for (Int32 i = 0; i < npoly; i++)
		{
			if (cls[(size_t)i] != 0)
				continue;
			const EdgyPoly& p = polys[(size_t)i];
			const Int32 n = cornerCount(p);
			for (Int32 k = 0; k < n; k++)
			{
				const Int32 v = cornerAt(p, k);
				if (v < 0 || v >= pointCount || creasePt[(size_t)v])
					continue;
				Int32& own = ownerOf[(size_t)v];
				if (own == NOTOK)
				{
					own = find(i);
					continue;
				}
				const Int32 ra = find(own), rb = find(i);
				if (ra != rb)
					parent[(size_t)rb] = ra;
				own = ra;
			}
		}
	}

	std::vector<Int32> minLvl((size_t)npoly, NOTOK);
	for (const auto& pr : bounding)
	{
		const Int32 r = find(pr.first);
		const Int32 cur = minLvl[(size_t)r];
		// the SHALLOWEST bounding crack wins, and the three levels' depths are
		// independent parameters, so compare DEPTHS and not level indices
		if (cur == NOTOK
			|| params.fract[(size_t)pr.second].depth < params.fract[(size_t)cur].depth)
			minLvl[(size_t)r] = pr.second;
	}

	std::vector<EVec> nsum((size_t)npoly, EVec(0.0));
	for (Int32 i = 0; i < npoly; i++)
		if (cls[(size_t)i] == 0)
			nsum[(size_t)find(i)] += faceNormal(polys[(size_t)i]);

	// WHICH tile is allowed to move at all.
	//
	// A tile translates rigidly only if every one of its points travels with
	// it. Two things break that: a point shared with another tile - the mesh
	// runs straight through it, there is no groove to absorb a difference - and
	// a point carried by the Avoid region, which must not move by definition.
	// The first version pinned those points and let the rest of the tile travel,
	// which does not translate a tile, it STRETCHES it. On the promo wall that
	// produced 159 tilted base polygons: some steep and small at crack
	// junctions, and - far worse to look at - 2 to 7 degree ramps across the
	// big undamaged triangles along the Avoid border, up to 16 units long. A
	// shallow tilt over a large flat triangle reads as a perfectly straight
	// cut, which is exactly how it was reported.
	//
	// So a tile that cannot move rigidly does not move. Measured with this rule
	// the off-axis base area is 0.00 on every test body, and on that wall 84 of
	// 140 tiles still move, carrying 36.5% of the surface.
	//
	// Requiring the boundary to be CRACK specifically was tried and is too
	// tight: on a surface that also carries craters it leaves 14 tiles and 2.4%
	// of the area. A crater rim separates two tiles exactly as a crack does.
	// pconf is a SEPARATE flag and not a magic value in pcomp: NOTOK is -1, and
	// using -1 for "conflicting" as well means a point touched by a THIRD tile
	// reads as unset again and takes that tile as its owner, quietly losing the
	// conflict. On the slab reference that let 15 tiles move where 5 may.
	std::vector<Int32> pcomp((size_t)pointCount, NOTOK);
	std::vector<bool> pconf((size_t)pointCount, false);
	std::vector<bool> frozen((size_t)pointCount, false);
	for (Int32 i = 0; i < npoly; i++)
	{
		const Int32 c = cls[(size_t)i];
		if (c == -1)
			continue;
		const EdgyPoly& p = polys[(size_t)i];
		const Int32 n = cornerCount(p);
		const Int32 r = c == 0 ? find(i) : NOTOK;
		for (Int32 k = 0; k < n; k++)
		{
			const Int32 v = cornerAt(p, k);
			if (v < 0 || v >= pointCount)
				continue;
			if (c == -2)
			{
				frozen[(size_t)v] = true;
				continue;
			}
			if (pconf[(size_t)v])
				continue;
			if (pcomp[(size_t)v] == NOTOK)
				pcomp[(size_t)v] = r;
			else if (pcomp[(size_t)v] != r)
			{
				pconf[(size_t)v] = true;
				pcomp[(size_t)v] = NOTOK;
			}
		}
	}
	std::vector<bool> blocked((size_t)npoly, false);
	for (Int32 i = 0; i < npoly; i++)
	{
		if (cls[(size_t)i] != 0)
			continue;
		const EdgyPoly& p = polys[(size_t)i];
		const Int32 n = cornerCount(p);
		for (Int32 k = 0; k < n; k++)
		{
			const Int32 v = cornerAt(p, k);
			if (v >= 0 && v < pointCount
				&& (frozen[(size_t)v] || pconf[(size_t)v]))
			{
				blocked[(size_t)find(i)] = true;
				break;
			}
		}
	}

	// Drawn in ascending ROOT order so the stream never depends on hash
	// iteration order: the same seed has to give the same mesh on every host
	// and every run, which is the whole cross-host parity contract.
	PyRandom rng((uint32_t)(params.seed + 7003 + params.fractTileSeed));
	std::vector<EVec> shift((size_t)npoly, EVec(0.0));
	for (Int32 i = 0; i < npoly; i++)
	{
		if (cls[(size_t)i] != 0 || find(i) != i)
			continue;
		// The draw happens for every tile, including the ones that turn out not
		// to move, so switching the Avoid region on or adding a crack elsewhere
		// does not reshuffle the tiles that were already free.
		const double u = rng.Uniform(-1.0, 1.0);
		const Int32 l = minLvl[(size_t)i];
		// A tile no crack bounds - the untouched back of a solid - has no
		// reference depth and does not move. That is the rule and not a special
		// case: the offset is a fraction of the groove a tile actually sits in,
		// and with no groove there is nothing to take a fraction of.
		if (l == NOTOK || blocked[(size_t)i])
			continue;
		const double depth = params.fract[(size_t)l].depth * params.fractDepthMult;
		const EVec n = nsum[(size_t)i];
		const double len = m::la::length(n);
		if (len > 1e-12)
			shift[(size_t)i] = n * (u * params.fractTileOffset * depth / len);
	}

	// Only whole tiles move, so a point simply follows the tile that owns it.
	// A groove-bottom point carries no base polygon at all and stays where it
	// is, which is what lets the crack wall stretch instead of the mesh tearing.
	for (Int32 v = 0; v < pointCount; v++)
	{
		const Int32 r = pcomp[(size_t)v];
		if (r >= 0 && !frozen[(size_t)v])
			points[v] += shift[(size_t)r];
	}
}

// Detection, grouping and every placement pass, on the UNBROKEN input: the
// damage cutters (edge chips, corners, craters, fracture) stamped with their
// Manifold original ids and classified, plus the buildup solids. Reads no
// breaker input at all - which is what lets BuildWornCore cache the result
// across a breaker drag (EdgyDamageCache).
static void PlaceDamage(const CoreInput& in, const EdgyParams& params, const EdgyHost& host,
	std::vector<m::Manifold>& cutters, std::vector<Int32>& cutterClass,
	std::vector<Int32>& cutterId, std::vector<m::Manifold>& buildup,
	std::vector<Int32>& buildId)
{
	// Every detection/placement pass reads the same host-neutral arrays the
	// caller handed in (CoreInput::view).
	const Int32 vcnt = in.view.npolys;
	const EVec* pts = in.view.pts;
	const EdgyPoly* polys = in.view.polys;
	const std::vector<EVec> normals = PolyNormals(pts, polys, vcnt);

	HostStatus(host, "detecting edges", 15);
	std::vector<ExposedEdge> exposed;
	DetectExposed(in.view, normals, params.thresholdDeg, exposed, host);
	std::vector<Chain> chains;
	GroupObjectEdges(exposed, pts, params.thresholdDeg, chains);

	// fracture nucleates on the UNFILTERED chains (the convex/concave and axis
	// switches below are chip semantics, not crack semantics) - the vectors of
	// pointers stay valid, `exposed` never moves past this point
	const std::vector<Chain> chainsAll = chains;

	// edge chips are convex-only (ids 1009/1031/1032 are retired forever;
	// concave edges feed Buildup): keep the chains whose majority of edges is
	// convex, in order
	{
		std::vector<Chain> kept;
		for (Chain& c : chains)
		{
			int cc = 0;
			for (ExposedEdge* e : c.edges)
				if (e->convex) cc++;
			if ((double)cc > (double)c.edges.size() / 2.0)
				kept.push_back(std::move(c));
		}
		chains.swap(kept);
	}

	// per-axis edge switches: classify each chain by its length-weighted
	// dominant LOCAL direction and skip chains whose axis is turned off
	// (e.g. axisX/axisZ off leaves only vertical room corners). All three on
	// is a no-op, so v1 parity is untouched.
	if (!params.axisX || !params.axisY || !params.axisZ)
	{
		std::vector<Chain> kept;
		for (Chain& c : chains)
		{
			m::vec3 w(0.0, 0.0, 0.0);
			const std::vector<Int32>& P = c.points;
			for (size_t i = 0; i + 1 < P.size(); i++)
			{
				const m::vec3 d = pts[P[i + 1]] - pts[P[i]];
				w = w + m::vec3(std::abs(d.x), std::abs(d.y), std::abs(d.z));
			}
			int dom = 0;            // ties resolve X, then Y, then Z
			double best = w.x;
			if (w.y > best) { dom = 1; best = w.y; }
			if (w.z > best) { dom = 2; }
			const Bool on = dom == 0 ? params.axisX : (dom == 1 ? params.axisY : params.axisZ);
			if (on)
				kept.push_back(std::move(c));
		}
		chains.swap(kept);
	}

	// Avoid Selection (id 1184) for the Chips module: a third chain filter,
	// deliberately in the same place as the axis switches - PlaceCutters sums
	// totalLen over the chains it is HANDED, so removing chains here moves the
	// Amount onto the ones that are left instead of dropping it.
	if (params.avoidChips)
		chains = SplitChainsByAvoid(chains, in.avoidPoly, pts);

	HostStatus(host, "placing chips (" + std::to_string(chains.size()) + " chains)", 30);
	// normalize chip scale: thickness probe on the INPUT mesh, built only
	// when the feature is on; nullptr disables the cap entirely
	EdgyBVH thicknessBvh;
	const EdgyBVH* bvhUse = nullptr;
	double thicknessRayLen = 0.0;
	if (params.normEnable)
	{
		thicknessBvh.Build(in.view);
		bvhUse = &thicknessBvh;
		thicknessRayLen = 2.0 * m::la::length(in.bbRad) + 100.0;
	}
	cutters = PlaceCutters(chains, pts, normals,
		ChipPlacement::FromParams(params), bvhUse, thicknessRayLen);
	// corner damage and surface craters join the SAME batch as the primary
	// chips - one Boolean subtract; corners run on `exposed` (pre chain
	// filters, axis-neutral)
	//
	// Every cutter records WHICH KIND of damage it is. Secondary chips are
	// configured per element (edge chips, corners, surface craters each carry
	// their own Amount/Size/Depth), so the secondary pass has to be able to
	// look at a rim and say where it came from - and a rim is just a chip/base
	// boundary on the intermediate result, indistinguishable by geometry.
	// The answer is Manifold's original ids: each cutter gets its own via
	// AsOriginal() below, and this vector remembers what that id means.
	cutterClass.assign((size_t)cutters.size(), (Int32)DamageClass::Edge);
	{
		std::vector<m::Manifold> cornerCutters = PlaceCornerCutters(exposed, pts, params,
			params.avoidCorner ? in.avoidPoly : nullptr);
		for (m::Manifold& c : cornerCutters)
		{
			cutters.push_back(std::move(c));
			cutterClass.push_back((Int32)DamageClass::Corner);
		}
	}
	{
		// break faces do not exist on this mesh at all; the craters
		// that belong on them (EDGY_BREAK_SURFDMG) go on in the rim pass, on
		// the result, which is the first place those faces exist
		// Avoid Selection for Surface: skipPoly zeroes a polygon's AREA in the
		// cumulative table, so the craters redistribute onto the faces that
		// are left - the same redistribution the chain split gives the chips.
		std::vector<m::Manifold> surfCutters = PlaceSurfaceCutters(in.view, normals, exposed,
			params, params.avoidSurf ? in.avoidPoly : nullptr);
		for (m::Manifold& c : surfCutters)
		{
			cutters.push_back(std::move(c));
			cutterClass.push_back((Int32)DamageClass::Surface);
		}
	}
	{
		// The Avoid Selection is a polygon selection on the CHILD, so
		// resolving its NAME is the host's job (CoreInput::avoidPoly). It
		// indexes the INPUT polygons, which is exactly the mesh being
		// analysed.
		std::vector<m::Manifold> frCrack, frSpall;
		std::vector<Int32> frLevel;
		PlaceFracture(in.view, pts, normals, chainsAll, params, host,
			params.avoidFract ? in.avoidPoly : nullptr, in.guideSplines,
			frCrack, frLevel, frSpall);
		for (size_t i = 0; i < frCrack.size(); i++)
		{
			cutters.push_back(std::move(frCrack[i]));
			cutterClass.push_back((Int32)DamageClass::Fracture1 + frLevel[i]);
		}
		for (m::Manifold& c : frSpall)
		{
			cutters.push_back(std::move(c));
			cutterClass.push_back((Int32)DamageClass::FractureChip);
		}
	}
	// buildup solids (additive): placed on the UNFILTERED
	// chains like fracture. Computed before the empty check so a buildup-only
	// setup does not fall into the empty-cutters passthrough.
	// Avoid Selection for Buildup: the same split the chips get, applied to
	// the UNFILTERED chains it needs (concave chains never survive the chip
	// filters). Coverage is a fraction rather than a count, so nothing
	// redistributes - the region simply stays clean.
	const std::vector<Chain> buildChains = params.avoidBuild
		? SplitChainsByAvoid(chainsAll, in.avoidPoly, pts)
		: chainsAll;
	buildup = PlaceBuildup(buildChains, pts, polys, vcnt, normals, params);

	// Stamp every damage cutter with its own Manifold original id, in parallel:
	// each cutter is a lazy prism^dome intersection that would otherwise
	// evaluate serially inside the batched subtract, and AsOriginal() both
	// forces that evaluation and hands out the id the rim pass and the
	// selections classify by. Each cutter owns an independent CSG tree, so
	// concurrency is safe - and the geometry is bit-identical (same ops, just
	// computed earlier), which keeps the Python parity intact. ReserveIDs is
	// atomic. EdgyParallelFor (edgy_host.h) wraps tbb::parallel_for directly;
	// std::execution clashes with the SDK's exception settings.
	cutterId.assign(cutters.size(), NOTOK);
	EdgyParallelFor(0, (int64_t)cutters.size(), [&cutters, &cutterId](int64_t i)
	{
		cutters[(size_t)i] = cutters[(size_t)i].AsOriginal();
		cutterId[(size_t)i] = (Int32)cutters[(size_t)i].OriginalID();
	});
	if (!buildup.empty())
	{
		buildId.assign(buildup.size(), NOTOK);
		EdgyParallelFor(0, (int64_t)buildup.size(), [&buildup, &buildId](int64_t i)
		{
			buildup[(size_t)i] = buildup[(size_t)i].AsOriginal();
			buildId[(size_t)i] = (Int32)buildup[(size_t)i].OriginalID();
		});
	}
}

// The linked breakers' break solids, one per BreakerSpec, each stamped with its
// own original id and classified Break - served from the per-breaker cutter
// cache when spec and input bbox agree, Custom's local solid re-placed when
// only `rel` moved, built otherwise. Kept in their OWN list: the damage
// subtract is cached as one already-cut mesh, and these are exactly the part
// that must not be.
static void ResolveBreakSolids(const CoreInput& in, const EdgyParams& params, const EdgyHost& host,
	EdgyDamageCache* cache, std::unordered_map<Int32, Int32>& idToClass,
	std::vector<m::Manifold>& breakSolids)
{
	HostStatus(host, "breaking " + std::to_string(params.breakers.size())
		+ " breakers", 50);
	// midpoint -/+ half-extent, exactly the subtraction C4D itself does to
	// turn GetMp()/GetRad() into a min/max pair - so the two agree bit for
	// bit rather than to within an ULP (see CoreInput::bbMp)
	const EVec bbMin = in.bbMp - in.bbRad;
	const EVec bbMax = in.bbMp + in.bbRad;
	// A cached solid is only valid for the same bounding box, since that is
	// the other half of what BuildBreakCutter reads. A child that reshapes
	// within the same box genuinely produces the same cutter.
	const Bool sameBox = cache != nullptr
		&& SameEVec(cache->breakBbMin, bbMin) && SameEVec(cache->breakBbMax, bbMax);
	std::vector<m::Manifold> builtCut;
	std::vector<m::Manifold> builtLocal;
	builtCut.reserve(params.breakers.size());
	builtLocal.reserve(params.breakers.size());
	for (size_t i = 0; i < params.breakers.size(); i++)
	{
		const BreakerSpec& s = params.breakers[i];
		m::Manifold cut;
		m::Manifold local;   // Custom only; stays empty in the sheet modes
		if (sameBox && i < cache->breakSpec.size()
			&& SameBreaker(cache->breakSpec[i], s))
		{
			cut = cache->breakCutter[i];   // refcount bump, no geometry rebuilt
			if (i < cache->breakLocal.size())
				local = cache->breakLocal[i];
		}
		else if (s.mode == BREAKER_MODE_CUSTOM
			&& cache != nullptr && i < cache->breakSpec.size()
			&& i < cache->breakLocal.size()
			&& cache->breakLocal[i].NumTri() != 0
			&& SameCustomLocal(cache->breakSpec[i], s))
		{
				// Only the PLACEMENT changed - the drag case. Refine and warp ran
				// in local space, so the solid itself is untouched and this frame
				// owes only a Transform.
			local = cache->breakLocal[i];
			cut = PlaceCustom(local, s.rel);
			if (cut.NumTri() != 0)
				cut = cut.AsOriginal();
		}
		else
		{
				// the host's list resolution already folded breakScale (and the
				// Global Scale on top of it) into spec.strength
			if (s.mode == BREAKER_MODE_CUSTOM)
			{
				local = BuildCustomLocal(s, s.strength);
				cut = PlaceCustom(local, s.rel);
			}
			else
			{
				cut = BuildBreakCutter(s, s.strength, bbMin, bbMax);
			}
			// stamp here so the cached entry carries its id, exactly like
			// the damage cutters above
			if (cut.NumTri() != 0)
				cut = cut.AsOriginal();
		}
		// positional like builtCut below, and for the same reason
		builtLocal.push_back(local);
		// kept positionally even when degenerate, so one bad breaker cannot
		// shift every later breaker onto the wrong cached solid
		builtCut.push_back(cut);
		if (cut.NumTri() == 0)
		{
			HostLog(host, "[Edgy] a linked Breaker produced no cutter solid - skipped");
			continue;
		}
		idToClass[(Int32)cut.OriginalID()] = (Int32)DamageClass::Break;
		breakSolids.push_back(std::move(cut));
	}
	if (cache != nullptr)
	{
		cache->breakSpec = params.breakers;
		// spec.custom is a NON-owning alias into the breaker's own baked shape,
		// valid for one build only (edgy_plugin.cpp, where it is constructed).
		// The cache outlives that, so the alias must not ride along (audit
		// 2026-08-22, LOW 24). Nothing dereferences it today - comparisons use
		// customHash and solids come from the live spec - which is exactly why it
		// is worth removing before something does.
		for (BreakerSpec& s : cache->breakSpec)
			s.custom = nullptr;
		cache->breakCutter = std::move(builtCut);
		cache->breakLocal = std::move(builtLocal);
		cache->breakBbMin = bbMin;
		cache->breakBbMax = bbMax;
	}
}

// The DAMAGED MESH: base minus every damage cutter, the damage rim pass and
// the buildup union - the whole block a breaker cannot affect, served from the
// cache when its fingerprint matches (`baseId` then becomes the id that mesh
// was BUILT with), built and - with a breaker linked - stored otherwise.
static m::Manifold BuildOrServeDamagedMesh(const m::Manifold& box,
	const std::vector<m::Manifold>& cutters, const std::vector<m::Manifold>& buildup,
	const EdgyParams& params, const EdgyHost& host, EdgyDamageCache* cache,
	UInt64 cacheFingerprint, std::unordered_map<Int32, Int32>& idToClass, Int32& baseId)
{
	m::Manifold result;
	if (cache != nullptr && cache->hasDamaged && cache->fp == cacheFingerprint)
	{
		result = cache->damaged;
		baseId = cache->damagedBaseId;
	}
	else
	{
		result = box;
		for (const m::Manifold& cu : cutters)
			result = result - cu;
		// Rim pass over the DAMAGE rims (chips, corner craters, surface
		// craters). No-op while all three amounts are 0, so v1 parity is
		// untouched. The break bucket is handled by the second call below.
		result = RunSecondaryPass(std::move(result), baseId, idToClass, params,
			host, false);
		// buildup wins overlaps against every damage cutter (cement pressed in
		// later) and no rim pass sees its rims - both still hold, since the only
		// subtract left after this point is the breaker's.
		for (const m::Manifold& b : buildup)
			result = result + b;
		// Stored only when a breaker is linked - the same gate the cutters use
		// and for the same reason (see DamageCacheStore's call site): without
		// one the persistent master cache answers every repeat call before
		// BuildWorn is entered, so this could never be hit again.
		// Forcing the lazy CSG tree is what makes the entry worth having; an
		// unevaluated node would just be evaluated again by the first consumer.
		if (cache != nullptr && !params.breakers.empty())
		{
			result.NumTri();
			// Canonicalise through the same MeshGL64 round trip the scene file
			// uses, so the in-memory path and the restored one are the SAME
			// mesh rather than two meshes that agree to within slivers.
				// The round trip is geometrically lossless in double precision but
				// not internally: the reconstruction gives every triangle its own
				// coplanarID (`ref.coplanarID = tri` in Manifold's impl.h) and
				// recomputes the groups, so the break subtract that follows
				// retriangulates a handful of rim triangles differently for it.
				// Doing it on BOTH paths costs one round trip per damage rebuild -
				// never per drag - and buys back determinism: the same scene at the
				// same breaker position is the same mesh whether or not it has been
				// through a save. Idempotent, since the reconstruction never reads
				// the input's coplanar grouping.
			// Gated on a linked breaker like the store itself, so every scene
			// without one stays byte-identical (the goldens pin that).
			result = m::Manifold(result.GetMeshGL64());
			cache->damaged = result;
			cache->damagedBaseId = baseId;
			cache->hasDamaged = true;
		}
	}
	return result;
}

CoreResult BuildWornCore(const CoreInput& in, const EdgyParams& params,
	const EdgyHost& host, EdgyDamageCache* cache, UInt64 cacheFingerprint)
{
	CoreResult out;
	auto passthrough = [&]() -> CoreResult
	{
		out.passthrough = true;
		return out;
	};
#if EDGY_PROFILE
	const auto tp0 = ProfClock::now();
#endif
	// status-bar phases: the same five stages the profiler measures, so the
	// bar tracks where the time actually goes (see HostStatus in edgy_internal.h)
	HostStatus(host, "reading mesh (" + std::to_string(in.view.npolys) + " polys)", 5);
	// not const: a served damaged mesh (see EdgyDamageCache) carries the base id
	// it was BUILT with, and everything downstream classifies against that one
	Int32 baseId = in.baseId;
	// The host converted the mesh (with the child's UVs, and in Keep mode the
	// per-triangle input polygon index as faceID) and minted `baseId` for the
	// single input run - see CoreInput. Only the host can read those two, which
	// is why the conversion sits on its side of the border.
	const m::Manifold& box = *in.box;
	if (box.Status() != m::Manifold::Error::NoError || box.NumTri() == 0)
	{
		HostLog(host, "[Edgy] input is not a watertight manifold - passthrough (chips need a closed mesh)");
		return passthrough();
	}
#if EDGY_PROFILE
	const auto tp1 = ProfClock::now();
#endif

	// which cutter id means which damage class - filled for the damage cutters
	// and the break solids alike, they all go through the one batch below
	std::unordered_map<Int32, Int32> idToClass;

	// Everything below analyses the UNBROKEN mesh. The linked break solids are
	// ordinary cutters in the one Boolean batch further down, and the rim they
	// cut gets its own damage pass on the result (RunSecondaryPass). Two things
	// follow, and both are the point: the damage layout depends on no breaker
	// input at all - so it can be CACHED across a breaker drag - and Amount does
	// not redistribute over the surviving chains every time a breaker moves,
	// which is what makes the chips boil under the gizmo.
	std::vector<m::Manifold> cutters;
	std::vector<Int32> cutterClass;
	std::vector<Int32> cutterId;
	std::vector<m::Manifold> buildup;
	std::vector<Int32> buildId;

	// Second-level cache (in memory only, see EdgyDamageCache in edgy_core.h):
	// its fingerprint covers every input the PLACEMENT reads and no breaker
	// input, so a hit skips detection, ridge grouping and placement outright.
	// Serving this cache and clearing it are ONE decision, and they have to stay
	// one. With no breaker linked the damage fingerprint IS the full fingerprint
	// (nothing is hashed after the damage snapshot in ComputeFingerprint), so the
	// persistent master answers every repeat call before BuildWorn is even
	// entered - this cache can never be hit again in that state and is dropped
	// rather than consulted, which is also where the held handles should be
	// freed: on the very rebuild that unlinks the last breaker.
	// Splitting them into two decisions is a silent output bug: a RESTORED entry
	// carries ids WITHOUT solids (DamageCacheRead), unlinking leaves the damage
	// fingerprint untouched, so the entry is taken with an empty `cutters` while
	// the clear right after it drops the `damaged` mesh that made a solid-less
	// entry safe - leaving the subtract below running over nothing, i.e. the
	// undamaged input silently replacing the whole build.
	const Bool cacheLive = cache != nullptr && !params.breakers.empty();
	if (cache != nullptr && !cacheLive)
		DamageCacheClear(cache);
	const Bool placed = cacheLive
		&& DamageCacheTake(cache, cacheFingerprint, cutters, cutterClass, cutterId,
			buildup, buildId);
	if (!placed)
	{
		PlaceDamage(in, params, host, cutters, cutterClass, cutterId, buildup, buildId);
		// stamped and evaluated is exactly the state worth keeping across a
		// breaker drag, so the cache is filled here rather than at placement -
		// but ONLY when a breaker is actually linked (see the cacheLive comment
		// above for why a breaker-less entry could never be hit again).
		// for free.
		if (cache != nullptr && !params.breakers.empty())
			DamageCacheStore(cache, cacheFingerprint, cutters, cutterClass, cutterId,
				buildup, buildId);
	}
	// Counted over the ID arrays, never over the solids: a cache entry restored
	// from the scene file carries the ids without the cutter geometry (see
	// DamageCacheRead), and this table is what classifies the served mesh's
	// polygons - driving it off `cutters` would leave every chip unclassified.
	for (size_t i = 0; i < cutterId.size(); i++)
		idToClass[cutterId[i]] = cutterClass[i];
	for (size_t i = 0; i < buildId.size(); i++)
		idToClass[buildId[i]] = (Int32)DamageClass::Buildup;

	// The break solids are stamped and classified like any other cutter, but
	// they are kept in their OWN list rather than appended to `cutters`: the
	// damage subtract below is cached as one already-cut mesh, and the breakers
	// are exactly the part that must not be. They are built after the damage
	// cutters so nothing the cache holds depends on a breaker.
	std::vector<m::Manifold> breakSolids;
#if EDGY_PROFILE
	const auto tp2b = ProfClock::now();   // splits `place` into damage vs break cutter
#endif
	if (!params.breakers.empty())
		ResolveBreakSolids(in, params, host, cache, idToClass, breakSolids);
	// break solids checked for the same reason the buildup is: a breaker alone
	// is a real result, and handing back the untouched input would ignore it
	// ids again, not solids: a restored entry proves damage exists without
	// holding a single cutter
	if (cutterId.empty() && buildId.empty() && breakSolids.empty())
		return passthrough();
#if EDGY_PROFILE
	const auto tp3 = ProfClock::now();
#endif

	// ONE Boolean batch per list: Manifold flattens a subtract chain into a
	// union of the cutters followed by a single subtract, so there is nothing to
	// hand-optimise inside either loop.
	// the cutter COUNT is the one number that predicts this phase's cost
	// (~0.4 ms each, near-independent of mesh size), so it is what the bar says
	HostStatus(host, "cutting " + std::to_string(cutterId.size() + breakSolids.size())
		+ " cutters", 60);
	// THE WHOLE DAMAGED MESH is cached, not just the damage subtract: the
	// requirement is that moving a breaker recomputes nothing that a breaker
	// cannot affect. So everything here reads damage inputs only - the damage
	// subtract, the rim pass over the chip/crater/corner rims, and the buildup
	// union - and all three sit inside the cache. What is left outside is
	// exactly what the break cut creates and therefore cannot exist before it:
	// the break solids' own subtract and the break rim pass.
	//
	// Subtracts commute, so (damage - breakers) is the same SET as
	// base - (damage + breakers), but the pipeline order genuinely differs on a
	// breaker scene - the damage rims are detected on the UNBROKEN mesh and the
	// buildup is unioned BEFORE the break cut. Both are deliberate and both
	// change the result. Scenes with no breaker store nothing and force nothing,
	// so they stay byte-identical.
	m::Manifold result = BuildOrServeDamagedMesh(box, cutters, buildup, params, host, cache,
		cacheFingerprint, idToClass, baseId);
#if EDGY_PROFILE
	// Force the damage tree HERE, not at the break subtract below. Manifold is
	// lazy, so BuildOrServeDamagedMesh returns an unevaluated CSG tree and
	// `damage` would otherwise time only its construction while its evaluation
	// landed in whichever later phase happened to touch the result. On a scene
	// with NO breakers that put the entire damage Boolean under `break` - 600
	// to 3600 ms attributed to a phase whose loop does not execute, which cost
	// a full investigation on 2026-08-19 before the label was doubted.
	result.NumTri();
	const auto tp3a = ProfClock::now();
#endif
	// A breaker cuts the BUILDUP as well: a piece that breaks off takes its
	// buildup with it, exactly as it takes its chips. Leaving the union outside
	// the cached mesh would also mean a breaker move re-ran it.
	for (const m::Manifold& cu : breakSolids)
		result = result - cu;
#if EDGY_PROFILE
	// force the lazy CSG tree so the split reads as "break subtract" then
	// "break rim" instead of lumping both into whichever phase touches it first
	result.NumTri();
	const auto tp3b = ProfClock::now();
#endif

	// The break rim's own chips and the craters on the break faces: the one pass
	// that cannot move into the cache above, since the rim it frays is cut by
	// the subtract right before it and moves with the breaker.
	if (!breakSolids.empty())
		result = RunSecondaryPass(std::move(result), baseId, idToClass, params,
			host, true);
#if EDGY_PROFILE
	const auto tp3c = ProfClock::now();
#endif

	m::MeshGL mesh = result.GetMeshGL();
#if EDGY_PROFILE
	const auto tp4 = ProfClock::now();
#endif
	HostStatus(host, "building mesh (" + std::to_string(result.NumTri()) + " tris)", 90);
	// polygon array + chip classification in one pass: triangle mode emits the
	// raw Boolean triangles, quads/ngons rebuild the un-chipped faces from
	// Manifold's coplanar ids (no modeling kernel, see BuildTopology)
	// Keep mode pairs against the INPUT polygon table - the faceIDs the output
	// carries are input polygon indices, stamped by the host's own conversion.
	TopoBuild tb;
	BuildTopology(mesh, baseId, params.topology, params.noiseStrength > 0.0, idToClass,
		in.view.polys, in.view.npolys, params.baseMap, tb);

	// Cutters (and breakers) can legitimately consume the ENTIRE solid - size/
	// depth are unbounded upward, and dragging a breaker past the far side of
	// the object is a normal interaction. That is a real, honest EMPTY result
	// (Manifold::Status() is NoError at every stage getting here), not an
	// error - so it must not silently fall back to passthrough(), which would
	// hand back the UNCUT input and make the object snap back to pristine
	// with no error shown at all. Empty `polys` with `passthrough` FALSE is how
	// that outcome travels back over the seam; the host turns it into the
	// nullptr its GetVirtualObjects already treats as a supported outcome
	// (emits an Onull, before the master cache refresh) and prints the one
	// console line, since only the host has an instance to gate it on.
	if (tb.polys.empty())
		return out;

	const Int32 mv = (Int32)mesh.NumVert();
	// welded point count: a UV seam splits one point into several property
	// verts inside Manifold, and those must not reach the result as duplicates
	const Int32 nv = tb.weldedCount > 0 ? tb.weldedCount : mv;
	const Int32 np = (Int32)mesh.numProp;
	out.points.assign((size_t)nv, EVec(0.0));
	for (Int32 i = 0; i < mv; i++)
	{
		const Int32 slot = tb.geoOf.empty() ? i : tb.geoOf[(size_t)i];
		if (slot >= 0 && slot < nv)
			out.points[(size_t)slot] = EVec(mesh.vertProperties[i * np + 0],
											mesh.vertProperties[i * np + 1],
											mesh.vertProperties[i * np + 2]);
	}
	out.polys = std::move(tb.polys);
	// UVs the child fed in and Manifold interpolated across the cut travel as
	// the property-vert indices plus the mesh they index; the host reads the
	// pairs off them. Damage polygons come out at (0,0) - a cutter stays at
	// numProp 3 and Manifold pads the missing channels with zeroes (its
	// mesh.h) - and the host gives them a cube projection instead, after its
	// own N-gon overlay.
	// out.polys, not tb.polys: it was moved from just above
	if (np >= 5 && tb.propCorner.size() == out.polys.size() * 4)
		out.propCorner = std::move(tb.propCorner);
	// The size guard is not defensive noise: a mismatch means the emit loop and
	// the polygon array disagreed, and a misaligned map would silently assign
	// the wrong material to a face rather than fail loudly.
	if (tb.basePolyOf.size() == out.polys.size())
		out.basePolyOf = std::move(tb.basePolyOf);

	// the noise pass never reads the selection tag - never gate it on the tag
	// allocation. It runs BEFORE the points leave here.
	if (params.noiseStrength > 0.0 && !tb.chipTris.empty())
		ApplyNoise(out.points.data(), nv, mesh, tb.chipTris, params, tb.geoOf,
			tb.weldedCount);

	// Tile Offset runs AFTER the noise. Both are additive point displacements
	// over disjoint polygon sets, so the order changes nothing numerically -
	// but it has to be FIXED for determinism, and a tile's rigid translation is
	// the right thing to have the last word on where that tile sits.
	ApplyTileOffset(out.points.data(), nv, out.polys, out.basePolyOf, tb,
		params.avoidFract ? in.avoidPoly : nullptr, params);

	// chip vs base classification via Manifold's per-run original id. Fracture
	// cracks carry their own selection next to the chips; the crack lists only
	// exist when cracks were cut. The host turns each list into its own tag,
	// stamped with the slot (see EDGY_SEL_SLOT_ID): the name is user-editable
	// and changing it must not force a rebuild, so the served master gets
	// renamed by slot instead. Slot 6 (base) is derived host-side afterwards.
	for (Int32 l = 0; l < 3; l++)
		out.crackPolys[l] = std::move(tb.crackPolys[(size_t)l]);
	out.holePolys = std::move(tb.holePolys);
	out.buildPolys = std::move(tb.buildPolys);
	out.breakPolys = std::move(tb.breakPolys);
	out.chipPolys = std::move(tb.chipPolys);
	out.mesh = std::move(mesh);
#if EDGY_PROFILE
	const auto tp5 = ProfClock::now();
	// `damage` is the whole cached block (subtract + damage rim + buildup) and
	// reads ~0 on a breaker drag; `break`/`brim` are what a drag actually pays.
	HostLog(host, "[EdgyPROF] toManifold=" + std::to_string(ProfMs(tp0, tp1))
		+ "ms detect+place=" + std::to_string(ProfMs(tp1, tp2b))
		+ "ms bcut=" + std::to_string(ProfMs(tp2b, tp3))
		+ "ms damage=" + std::to_string(ProfMs(tp3, tp3a))
		+ "ms break=" + std::to_string(ProfMs(tp3a, tp3b))
		+ "ms brim=" + std::to_string(ProfMs(tp3b, tp3c))
		+ "ms mesh=" + std::to_string(ProfMs(tp3c, tp4))
		+ "ms toC4D=" + std::to_string(ProfMs(tp4, tp5))
		+ "ms cutters=" + std::to_string(cutters.size())
		+ " buildup=" + std::to_string(buildup.size()));
#endif
	return out;
}

EDGY_NS_MACRO_END
