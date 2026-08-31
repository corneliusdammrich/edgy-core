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

// EdgyAdjacency - host-neutral polygon adjacency replacing C4D's
// `Neighbor`/`PolyInfo` in the core (DetectExposed and BuildTopology's quad
// pairing). Host-neutral: no c4d.h, only edgy_types.h (EdgyPoly/MeshView).
//
// It is deliberately shaped like `PolyInfo` so the two loop bodies that read it
// change only in the type they name. The contract it reproduces (the in-repo
// template is DetectBreakRim in edgy_core.cpp, which already hand-rolls it for
// the break rim):
//
//  - face[side] = the OTHER polygon sharing that side's edge, -1 if the edge is
//    open (only one polygon touches it).
//  - mark[side] = true iff this polygon is NOT the edge's EMITTER. The emitter
//    is the first polygon to touch the edge in the ascending scan below, which
//    - the scan being polygon index ascending, sides 0..3 in order - is the
//    LOWER-INDEX polygon of the pair. This is what C4D documents for
//    PolyInfo::mark ("false if that polygon generated an edge").
//  - a polygon stored as (a,b,c,c) - i.e. a triangle - carries its edges on
//    sides 0, 1 and 3; side 2 is the degenerate c-d and never registers.
//
// Why the order matters enough to spell out: DetectExposed emits an exposed
// edge from its EMITTER only, so the emitter choice and the scan order together
// fix the order of the `exposed` list, which feeds ridge grouping, which feeds
// the order chips are placed in - and therefore the order the RNG is consumed
// in. Any change here silently re-places every chip in every scene.
//
// Non-manifold input (3+ polygons on one edge) is where C4D's own class stops
// making promises - it documents "assumes an edge is only shared by two
// polygons... otherwise the information may not be correct". So does this one,
// in a defined way: the first two sightings form the linked pair, and every
// further polygon gets face = the emitter with mark = true. The edge is still
// emitted exactly once, by the same polygon C4D's ascending enumeration picks;
// only WHICH neighbour the extra polygons name can differ from C4D's, and
// this divergence never matters because both call sites are gated behind
// Manifold's watertight check: BuildWornCore returns passthrough when the
// input mesh is not 2-manifold (Manifold rejects any edge on !=2 triangles),
// and the second site runs on welded Manifold OUTPUT, 2-manifold by
// construction. WARNING: relaxing the manifold passthrough gate would make
// this divergence reachable and must revisit this header.
#pragma once

#include "edgy_types.h"

#include <cstdint>
#include <vector>

struct EdgyAdjInfo
{
	int32_t face[4];
	bool    mark[4];
};

class EdgyAdjacency
{
public:
	// Returns false only for an empty/absent polygon array - a container
	// allocation failure is not representable here (std containers throw where
	// Neighbor::Init returned false), which is why both call sites keep their
	// existing "no adjacency, degrade gracefully" branch rather than growing a
	// new one.
	bool Build(const MeshView& mesh)
	{
		info_.clear();
		if (mesh.polys == nullptr || mesh.npolys <= 0 || mesh.npts <= 0)
			return false;
		const int32_t n = mesh.npolys;
		const int32_t nPts = mesh.npts;
		info_.assign((size_t)n, EdgyAdjInfo{ { -1, -1, -1, -1 }, { false, false, false, false } });

		// Bucket every polygon SIDE under its LOWER endpoint by counting sort:
		// two linear passes over the sides plus a prefix sum, no hashing.
		//
		// NOT a packed-key unordered_map (the DetectBreakRim/FrBuildTriMesh
		// idiom): a hash is the wrong shape for a WHOLE-MESH pass - at 1M input
		// quads it roughly doubles the analysis front end, 248 -> 551 ns per
		// quad. DetectBreakRim's hash is fine there because it hashes a pruned
		// rim, not four million sides.
		std::vector<int32_t> start((size_t)nPts + 1, 0);
		for (int32_t p = 0; p < n; p++)
		{
			const EdgyPoly& cp = mesh.polys[p];
			const int32_t v[4] = { cp.a, cp.b, cp.c, cp.d };
			for (int s = 0; s < 4; s++)
			{
				const int32_t a = v[s], b = v[(s + 1) & 3];
				if (!RealSide(a, b, nPts))
					continue;
				start[(size_t)(a < b ? a : b) + 1]++;
			}
		}
		for (int32_t i = 1; i <= nPts; i++)
			start[(size_t)i] += start[(size_t)i - 1];

		// Filled in ASCENDING scan order (polygon index, then side), so within a
		// bucket the first entry of an edge is that edge's emitter - the whole
		// order contract, carried by nothing more than the loop order here.
		const int32_t total = start[(size_t)nPts];
		std::vector<int32_t> other((size_t)total);   // the side's HIGHER endpoint
		std::vector<int32_t> owner((size_t)total);   // packed 4*poly+side
		std::vector<int32_t> cursor(start.begin(), start.begin() + nPts);
		for (int32_t p = 0; p < n; p++)
		{
			const EdgyPoly& cp = mesh.polys[p];
			const int32_t v[4] = { cp.a, cp.b, cp.c, cp.d };
			for (int s = 0; s < 4; s++)
			{
				const int32_t a = v[s], b = v[(s + 1) & 3];
				if (!RealSide(a, b, nPts))
					continue;
				const int32_t lo = a < b ? a : b, hi = a < b ? b : a;
				const int32_t k = cursor[(size_t)lo]++;
				other[(size_t)k] = hi;
				owner[(size_t)k] = 4 * p + s;
			}
		}

		// Pair inside each bucket. A bucket holds the sides whose LOWER endpoint
		// is this vertex, so it is half the vertex's valence - two or three
		// entries on any ordinary mesh, which is why the inner scan is a plain
		// linear one rather than a second index.
		// ponytail: O(k^2) per bucket, k = incident edges to higher-indexed
		// neighbours. A pathological fan (one vertex the lower end of thousands
		// of edges) would show; sort the bucket by `other` if one ever does.
		for (int32_t v = 0; v < nPts; v++)
		{
			const int32_t b0 = start[(size_t)v], b1 = start[(size_t)v + 1];
			for (int32_t i = b0; i < b1; i++)
			{
				const int32_t pi = owner[(size_t)i] / 4, si = owner[(size_t)i] % 4;
				if (info_[(size_t)pi].mark[si])
					continue;   // already linked to an earlier emitter in this bucket
				const int32_t w = other[(size_t)i];
				for (int32_t j = i + 1; j < b1; j++)
				{
					if (other[(size_t)j] != w)
						continue;
					const int32_t pj = owner[(size_t)j] / 4, sj = owner[(size_t)j] % 4;
					info_[(size_t)pj].face[sj] = pi;
					info_[(size_t)pj].mark[sj] = true;
					if (info_[(size_t)pi].face[si] < 0)
						info_[(size_t)pi].face[si] = pj;   // only the FIRST partner links back
				}
			}
		}
		return true;
	}

	const EdgyAdjInfo* GetInfo(int32_t poly) const { return &info_[(size_t)poly]; }

private:
	// A side carries a real edge: two distinct endpoints, both in range. The
	// degenerate c-d of a triangle stored (a,b,c,c) fails it, which is what keeps
	// side 2 out of the edge set. The range test is not defensive noise - a bad
	// index here would be an out-of-bounds WRITE into the bucket arrays, the same
	// reason DamageCacheRead range-checks its stored triangle indices.
	static bool RealSide(int32_t a, int32_t b, int32_t nPts)
	{
		return a != b && a >= 0 && a < nPts && b >= 0 && b < nPts;
	}

	std::vector<EdgyAdjInfo> info_;
};
