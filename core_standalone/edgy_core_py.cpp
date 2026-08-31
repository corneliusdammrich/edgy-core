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

// Nanobind binding surface for the host-neutral Edgy core: Params (a
// field-for-field binding of EdgyParams, edgy_core.h), build_worn (the
// standalone equivalent of edgy_adapter.cpp's BuildWorn - same CoreInput
// construction, minus the C4D-only I/O a PolygonObject would have supplied),
// the session Cache and MeshWeightMask (the module's own damage mask).
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include "manifold/manifold.h"
#include "oedgy.h"       // EDGY_TOPO_KEEP
#include "edgy_bvh.h"    // EdgyBvhTree - the tree half ClosestPointBVH shares with EdgyBVH
#include "edgy_core.h"   // EdgyParams/CoreInput/CoreResult/BuildWornCore/EdgyHost -
                          // EDGY_STANDALONE (set by CMakeLists.txt for this target
                          // only) drops its c4d.h include and the namespace wrap,
                          // so everything below is reached with no qualification.

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace nb = nanobind;
namespace m = manifold;

namespace {

using PointsIn = nb::ndarray<double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu>;
// build_worn takes POLYGONS, not triangles: int32 (M,4), c==d for a triangle -
// EdgyPoly/CPolygon's own convention. The C4D path hands MeshView the child's
// quads verbatim, and the edge-order contract (lower-index polygon emits,
// sides 0/1/3, ascending scan - see edgy_core.h's "edge-order contract"
// comment) rides on polygon COUNT and ORDER; a pre-triangulated feed cannot
// reproduce that order, so there is deliberately no (M,3) convenience path.
using PolysIn = nb::ndarray<int32_t, nb::shape<-1, 4>, nb::c_contig, nb::device::cpu>;
// Per-corner UV input mirroring CToManifold's UVWTag read: row i holds
// polygon i's four corner (u,v) pairs in a/b/c/d order,
// the 4th ignored for a triangle. `.none()` on the def() below is what lets
// this bind Python None (build_worn's own default, "no UVs") - see
// type_caster<ndarray<...>>::from_python's accepts_none branch
// (nanobind/ndarray.h) for how a None argument becomes an ndarray whose
// is_valid() is false rather than a bound-but-empty array.
using UvsIn = nb::ndarray<double, nb::shape<-1, 4, 2>, nb::c_contig, nb::device::cpu>;
// Damage mask surface: float64 (N,), one weight per INPUT POINT -
// MeshWeightMask's own Weight() source, see that
// class below. `.none()` on the def() lets this bind Python None, UvsIn's own
// convention for "not supplied".
using WeightsIn = nb::ndarray<double, nb::shape<-1>, nb::c_contig, nb::device::cpu>;
// Global Avoid Selection surface (CoreInput::avoidPoly, edgy_core.h): bool
// (M,), one entry per input POLYGON. Independent of the mask above - no
// strength knob, just presence per polygon.
using AvoidIn = nb::ndarray<bool, nb::shape<-1>, nb::c_contig, nb::device::cpu>;

// Wraps a heap vector as a numpy array the caller owns; nanobind frees it via
// the capsule once the returned array is garbage-collected.
// An empty vector's data() is allowed to be null (libstdc++/MSVC both do this
// for a default-constructed vector), but DLPack requires dltensor.data to
// point at accessible memory even for a 0-length array - the reserve(1) below
// forces a real allocation without touching size(), so the passthrough path
// (build_worn on a non-manifold input, res.points/polys/tri_class all empty)
// never hands nanobind a null pointer.
template <typename T>
nb::ndarray<nb::numpy, T> ToNumpy2D(std::vector<T>&& data, size_t cols)
{
	auto* owned = new std::vector<T>(std::move(data));
	if (owned->empty())
		owned->reserve(1);
	nb::capsule owner(owned, [](void* p) noexcept { delete static_cast<std::vector<T>*>(p); });
	return nb::ndarray<nb::numpy, T>(owned->data(), { owned->size() / cols, cols }, owner);
}

// Same trick, one more dimension - the "uvs" output's (K,4,2) shape.
template <typename T>
nb::ndarray<nb::numpy, T> ToNumpy3D(std::vector<T>&& data, size_t d1, size_t d2)
{
	auto* owned = new std::vector<T>(std::move(data));
	if (owned->empty())
		owned->reserve(1);
	nb::capsule owner(owned, [](void* p) noexcept { delete static_cast<std::vector<T>*>(p); });
	return nb::ndarray<nb::numpy, T>(owned->data(), { owned->size() / (d1 * d2), d1, d2 }, owner);
}

template <typename T>
nb::ndarray<nb::numpy, T> ToNumpy1D(std::vector<T>&& data)
{
	auto* owned = new std::vector<T>(std::move(data));
	if (owned->empty())
		owned->reserve(1);
	nb::capsule owner(owned, [](void* p) noexcept { delete static_cast<std::vector<T>*>(p); });
	return nb::ndarray<nb::numpy, T>(owned->data(), { owned->size() }, owner);
}

// --- build_worn ---------------------------------------------------------
// The standalone equivalent of edgy_adapter.cpp's BuildWorn: builds the same
// CoreInput the C4D adapter builds (input as POLYGONS, quads and all - see
// PolysIn above for why triangulating the input is not an option), calls the
// one shared BuildWornCore, and turns the CoreResult into plain numpy arrays
// instead of C4D tags. UVs arrive through build_worn(uvs=...).

// The module's input builder: BuildInputManifold (edgy_core.h) over the numpy
// buffers PolysIn/UvsIn already validated - POLYGON for polygon rather than
// pre-flattened to triangles (the edge-order contract rides on polygon COUNT
// and ORDER), `stampFaceIds` only at topology 3 (Keep mode) exactly like the
// C4D adapter, `uvs` nullptr = no UV tag on the child. See BuildInputManifold's
// own comment for the property-vert / merge-chain contract.
m::Manifold BuildBoxManifold(const double* pts, size_t nv, const std::vector<EdgyPoly>& polys,
	uint32_t originalId, bool stampFaceIds, const double* uvs)
{
	// One implementation for both hosts. EdgyPoly is four contiguous int32
	// (a,b,c,d), the stride the core reads.
	static_assert(sizeof(EdgyPoly) == 4 * sizeof(int32_t), "EdgyPoly must be abcd int32");
	return BuildInputManifold(pts, nv, polys.empty() ? nullptr : &polys[0].a, polys.size(),
		originalId, stampFaceIds, uvs);
}

// Fresh EdgyDamageCache per call (the fallback when the caller passes no
// session Cache - see PyDamageCache below), freed on every exit path
// including an exception out of BuildWornCore.
struct CacheGuard
{
	EdgyDamageCache* cache = DamageCacheAlloc();
	~CacheGuard() { DamageCacheFree(cache); }
};

// Session-persistent damage cache: the host-side owner of one
// EdgyDamageCache. The core decides everything about it (engages only
// with breakers linked, clears itself when the list empties, hit iff the
// stored fingerprint matches) - this class only owns the allocation.
//
// THREAD CAVEAT: one Cache must never be handed to two concurrent
// build_worn() calls - the core mutates it in place with no locking of its
// own. Blender's usage is main-thread-serial (one rebuild at a time), which
// is the only usage this class is designed for.
class PyDamageCache
{
public:
	PyDamageCache() : cache_(DamageCacheAlloc()) {}
	~PyDamageCache() { DamageCacheFree(cache_); }
	PyDamageCache(const PyDamageCache&) = delete;
	PyDamageCache& operator=(const PyDamageCache&) = delete;
	EdgyDamageCache* get() { return cache_; }
private:
	EdgyDamageCache* cache_;
};

// --- MeshWeightMask: the module's own damage mask ------------------------
// C4D's FieldMask (cpp/source/edgy_field.h/.cpp) samples a world-space Field;
// this module has no Field, so MeshWeightMask samples a per-INPUT-POINT
// weight instead, interpolated at the closest point on the input mesh's
// surface. The WEIGHT SOURCE is the one thing that differs: the SEMANTICS
// downstream of it are C4D's, so Keep/SizeScale/FadeScale must stay
// transcribed from FieldMask's own bodies (edgy_field.cpp) verbatim - same
// thresholds, same hash, same Amount/Size folds.


// Closest-point-on-triangle over a median-split BVH. EdgyBVH (edgy_bvh.h)
// only answers ray/nearest-HIT queries (the Normalize Chip Scale thickness
// probe) - no closest-POINT query - so this is a second, small BVH rather
// than an EdgyBVH extension. It shares EdgyBvhTree (edgy_bvh.h) for the
// traversal prunes by squared distance to a box instead of a ray slab test,
// and returns the closest triangle's barycentric weights instead of a hit
// distance.
class ClosestPointBVH
{
public:
	void Build(const EVec* pts, const std::vector<EdgyPoly>& polys)
	{
		tris_.clear();
		tree_ = EdgyBvhTree();
		tris_.reserve(polys.size() * 2);
		for (const EdgyPoly& p : polys)
		{
			tris_.push_back({ pts[p.a], pts[p.b], pts[p.c], p.a, p.b, p.c });
			if (p.c != p.d)
				tris_.push_back({ pts[p.a], pts[p.c], pts[p.d], p.a, p.c, p.d });
		}
		if (tris_.empty())
			return;
		std::vector<AABB> box(tris_.size());
		for (size_t i = 0; i < tris_.size(); i++)
		{
			AABB b;
			b.Grow(tris_[i].v0); b.Grow(tris_[i].v1); b.Grow(tris_[i].v2);
			box[i] = b;
		}
		tree_.Build(box);
	}

	// Interpolated weight at the closest surface point to `p`, using
	// per-point weights `w` (one entry per point Build() was given). Returns
	// 1.0 - the same failure value FieldMask::Weight returns on a failed
	// sample - when the mesh has no triangles, since "cannot be sampled"
	// must never erase damage.
	double ClosestWeight(const EVec& p, const std::vector<double>& w) const
	{
		if (tree_.Empty())
			return 1.0;
		double bestSq = std::numeric_limits<double>::max();
		int32_t bestTri = -1;
		double bu = 0.0, bv = 0.0, bw = 0.0;
		Query(0, p, bestSq, bestTri, bu, bv, bw);
		if (bestTri < 0)
			return 1.0;
		const Tri& t = tris_[(size_t)bestTri];
		return bu * w[(size_t)t.i0] + bv * w[(size_t)t.i1] + bw * w[(size_t)t.i2];
	}

private:
	struct Tri { EVec v0, v1, v2; int32_t i0, i1, i2; };
	using AABB = EdgyBvhTree::AABB;
	using Node = EdgyBvhTree::Node;

	std::vector<Tri> tris_;
	EdgyBvhTree      tree_;   // the shared tree half (edgy_bvh.h)

	static double SqDistPointAABB(const EVec& p, const AABB& b)
	{
		double sq = 0.0;
		if (p.x < b.lo.x)      sq += (b.lo.x - p.x) * (b.lo.x - p.x);
		else if (p.x > b.hi.x) sq += (p.x - b.hi.x) * (p.x - b.hi.x);
		if (p.y < b.lo.y)      sq += (b.lo.y - p.y) * (b.lo.y - p.y);
		else if (p.y > b.hi.y) sq += (p.y - b.hi.y) * (p.y - b.hi.y);
		if (p.z < b.lo.z)      sq += (b.lo.z - p.z) * (b.lo.z - p.z);
		else if (p.z > b.hi.z) sq += (p.z - b.hi.z) * (p.z - b.hi.z);
		return sq;
	}

	// Ericson, "Real-Time Collision Detection" 5.1.5: closest point on
	// triangle (a,b,c) to p, returned as barycentric weights (u,v,w) over
	// (a,b,c) respectively - u+v+w == 1, each in [0,1].
	static EVec ClosestPtTri(const EVec& p, const EVec& a, const EVec& b, const EVec& c,
		double& u, double& v, double& w)
	{
		const EVec ab = b - a, ac = c - a, ap = p - a;
		const double d1 = m::la::dot(ab, ap), d2 = m::la::dot(ac, ap);
		if (d1 <= 0.0 && d2 <= 0.0) { u = 1; v = 0; w = 0; return a; }

		const EVec bp = p - b;
		const double d3 = m::la::dot(ab, bp), d4 = m::la::dot(ac, bp);
		if (d3 >= 0.0 && d4 <= d3) { u = 0; v = 1; w = 0; return b; }

		const double vc = d1 * d4 - d3 * d2;
		if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
		{
			const double t = d1 / (d1 - d3);
			u = 1 - t; v = t; w = 0;
			return a + ab * t;
		}

		const EVec cp = p - c;
		const double d5 = m::la::dot(ab, cp), d6 = m::la::dot(ac, cp);
		if (d6 >= 0.0 && d5 <= d6) { u = 0; v = 0; w = 1; return c; }

		const double vb = d5 * d2 - d1 * d6;
		if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
		{
			const double t = d2 / (d2 - d6);
			u = 1 - t; v = 0; w = t;
			return a + ac * t;
		}

		const double va = d3 * d6 - d5 * d4;
		if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
		{
			const double t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
			u = 0; v = 1 - t; w = t;
			return b + (c - b) * t;
		}

		const double denom = 1.0 / (va + vb + vc);
		v = vb * denom; w = vc * denom; u = 1 - v - w;
		return a + ab * v + ac * w;
	}

	void Query(int32_t nodeIdx, const EVec& p, double& bestSq, int32_t& bestTri,
		double& bu, double& bv, double& bw) const
	{
		const Node& n = tree_.nodes[(size_t)nodeIdx];
		if (SqDistPointAABB(p, n.box) >= bestSq)
			return;
		if (n.IsLeaf())
		{
			for (int32_t oi = n.start; oi < n.start + n.count; oi++)
			{
				const int32_t triIdx = tree_.order[(size_t)oi];
				const Tri& t = tris_[(size_t)triIdx];
				double u, v, w;
				const EVec cp = ClosestPtTri(p, t.v0, t.v1, t.v2, u, v, w);
				const EVec d = cp - p;
				const double sq = m::la::dot(d, d);
				if (sq < bestSq) { bestSq = sq; bestTri = triIdx; bu = u; bv = v; bw = w; }
			}
			return;
		}
		const double dl = SqDistPointAABB(p, tree_.nodes[(size_t)n.left].box);
		const double dr = SqDistPointAABB(p, tree_.nodes[(size_t)n.right].box);
		if (dl <= dr) { Query(n.left, p, bestSq, bestTri, bu, bv, bw); Query(n.right, p, bestSq, bestTri, bu, bv, bw); }
		else          { Query(n.right, p, bestSq, bestTri, bu, bv, bw); Query(n.left, p, bestSq, bestTri, bu, bv, bw); }
	}
};

// C4D's FieldMask counterpart (edgy_field.h/.cpp): ClosestPointBVH above
// supplies Weight(); Keep/SizeScale/FadeScale are the shared IFieldMask
// arithmetic (edgy_host.h), so nothing here is transcribed. Active()==false
// must behave exactly like a null IFieldMask* - this class honors that by
// construction: BuildWornPy only sets active_=true when weights are present
// AND at least one of amount_/size_ is positive, mirroring PrepareFieldMask's
// own "both strengths zero costs nothing" gate.
class MeshWeightMask : public IFieldMask
{
public:
	bool Active() const override { return active_; }

	// FieldMask::Weight samples a C4D Field and Clamp01()s the result;
	// this samples the closest-point BVH instead
	// and clamps the same way. Both return 1.0 on any failure.
	double Weight(const EVec& p) const override
	{
		if (!active_)
			return 1.0;
		return Clamp01(bvh_->ClosestWeight(p, *weights_));
	}

	// Keep / SizeScale / FadeScale are IFieldMask's own (edgy_host.h): the
	// arithmetic and the keep/drop hash exist ONCE for both hosts, this class
	// supplies only the weight source and the two strengths.
	double Amount() const override { return amount_; }
	double Size() const override { return size_; }

	bool active_ = false;
	double amount_ = 0.0;
	double size_ = 0.0;
	const ClosestPointBVH* bvh_ = nullptr;
	const std::vector<double>* weights_ = nullptr;
};

// The result half of build_worn: CoreResult -> the Python dict (points, polys,
// tri_class, uvs, passthrough, counts). `haveUvsIn` decides whether `uvs` is a
// (K,4,2) array (NaN on every damage corner and a triangle's unused 4th) or
// None ("not asked for").
static nb::dict ResultToDict(const CoreResult& res, bool haveUvsIn)
{
	// tri_class: per-polygon damage class, in EDGY_SEL_COUNT's own slot order
	// (edgy_core.h) - 0 chips, 1-3 cracks L1-L3, 4 holes, 5 buildup, 6 base
	// (default: no cutter stamped it, same "everything else" meaning
	// ApplyBaseSelection gives slot 6 at the C4D layer), 7 break. Mirrors
	// exactly what edgy_adapter.cpp's emitSelection calls encode as separate
	// tags - "chips-class" below is class 0, the same "chips" every check_*
	// test and _edgy_test_util.counts() means by "chip selection".
	std::vector<int32_t> triClass(res.polys.size(), 6);
	for (int l = 0; l < 3; l++)
		for (Int32 idx : res.crackPolys[l])
			triClass[(size_t)idx] = 1 + l;
	for (Int32 idx : res.holePolys)  triClass[(size_t)idx] = 4;
	for (Int32 idx : res.buildPolys) triClass[(size_t)idx] = 5;
	for (Int32 idx : res.breakPolys) triClass[(size_t)idx] = 7;
	for (Int32 idx : res.chipPolys)  triClass[(size_t)idx] = 0;

	std::vector<double> ptsFlat(res.points.size() * 3);
	for (size_t i = 0; i < res.points.size(); i++)
	{
		ptsFlat[i * 3 + 0] = res.points[i].x;
		ptsFlat[i * 3 + 1] = res.points[i].y;
		ptsFlat[i * 3 + 2] = res.points[i].z;
	}
	std::vector<int32_t> polysFlat(res.polys.size() * 4);
	for (size_t i = 0; i < res.polys.size(); i++)
	{
		polysFlat[i * 4 + 0] = res.polys[i].a;
		polysFlat[i * 4 + 1] = res.polys[i].b;
		polysFlat[i * 4 + 2] = res.polys[i].c;
		polysFlat[i * 4 + 3] = res.polys[i].d;
	}

	nb::dict d;
	d["points"] = ToNumpy2D(std::move(ptsFlat), 3);
	d["polys"] = ToNumpy2D(std::move(polysFlat), 4);
	// base_poly: per result polygon, the INPUT polygon it came from, or -1 for
	// anything a cutter produced. Present only when Params.base_map asked for
	// it - an empty array, not None, because unlike `uvs` there is no per-entry
	// value that could mean "not asked for": -1 already means "no input polygon"
	// and an all -1 array is a legitimate result (a mesh cut away entirely).
	{
		std::vector<int32_t> baseFlat(res.basePolyOf.begin(), res.basePolyOf.end());
		d["base_poly"] = ToNumpy1D(std::move(baseFlat));
	}
	// uvs: None when the call had no uvs input (documented in build_worn's own
	// docstring below) - a (K,4,2) all-NaN array would claim "no UV" per
	// corner just as well, but None is the honest "not asked for" signal and
	// costs the caller nothing to check. When uvs WAS supplied, NaN marks two
	// kinds of corner with no real UV: a triangle's unused 4th corner
	// (res.propCorner's own NOTOK, EdgyPoly's c==d convention - the ONLY
	// thing the core itself marks NOTOK, see CoreResult's comment) and, a
	// module-only decision, every DAMAGE polygon
	// (tri_class != 6) regardless of what its property vert holds - its value
	// is Manifold's own UV-less padding, not a real base UV, and NaN is what
	// tells the Blender addon's own cube-projection pass (mirroring
	// ApplyDamageUVs, edgy_plugin.cpp) which corners are its job rather than
	// the core's.
	if (haveUvsIn)
	{
		const size_t np2 = res.polys.size();
		std::vector<double> uvOut(np2 * 8, std::numeric_limits<double>::quiet_NaN());
		if (res.propCorner.size() == np2 * 4)
		{
			const m::MeshGL& mesh = res.mesh;
			const int32_t mv = (int32_t)mesh.NumVert();
			const int32_t np = (int32_t)mesh.numProp;
			for (size_t i = 0; i < np2; i++)
			{
				if (triClass[i] != 6)
					continue;   // damage polygon: no real UV, stays NaN
				for (int k = 0; k < 4; k++)
				{
					const Int32 q = res.propCorner[i * 4 + (size_t)k];
					if (q == NOTOK || q < 0 || q >= mv)
						continue;   // triangle's unused 4th corner: stays NaN
					uvOut[i * 8 + (size_t)k * 2 + 0] = mesh.vertProperties[(size_t)q * (size_t)np + 3];
					uvOut[i * 8 + (size_t)k * 2 + 1] = mesh.vertProperties[(size_t)q * (size_t)np + 4];
				}
			}
		}
		// else: propCorner did not line up with the result (a passthrough or
		// an otherwise UV-less result even though uvs was supplied) - the
		// all-NaN array built above IS the "no UV exists anywhere" answer.
		d["uvs"] = ToNumpy3D(std::move(uvOut), 4, 2);
	}
	else
	{
		d["uvs"] = nb::none();
	}
	d["tri_class"] = ToNumpy1D(std::move(triClass));
	// Input was not a closed manifold: the core hands back nothing (points/
	// polys/tri_class are empty here) and the caller's OWN input mesh IS the
	// result, same contract edgy_adapter.cpp's passthrough() lambda has.
	d["passthrough"] = res.passthrough;
	// (points, polys, chips) - the same triple convention every check_* test
	// reads via cpp/tests/_edgy_test_util.py's counts().
	d["counts"] = std::make_tuple((int64_t)res.points.size(), (int64_t)res.polys.size(),
		(int64_t)res.chipPolys.size());
	return d;
}

nb::dict BuildWornPy(PointsIn points, PolysIn polysIn, const EdgyParams& params,
	PyDamageCache* cache, uint64_t cacheFingerprint, UvsIn uvsIn,
	WeightsIn maskWeightsIn, double maskAmount, double maskSize, AvoidIn avoidPolysIn,
	std::vector<PointsIn> guideSplinesIn)
{
	const size_t nv = points.shape(0);
	const size_t nt = polysIn.shape(0);
	if (nv == 0 || nt == 0)
		throw std::invalid_argument("build_worn: empty mesh");
	// uvsIn.is_valid() is false for a None argument (UvsIn's own accepts_none
	// caster, see its declaration above) - `haveUvsIn` is the one place that
	// distinguishes "no UVs" from "UVs" for the whole rest of this function.
	const bool haveUvsIn = uvsIn.is_valid();
	if (haveUvsIn && (size_t)uvsIn.shape(0) != nt)
		throw std::invalid_argument("build_worn: uvs must have one row per polygon");
	// Same is_valid() convention as haveUvsIn - both damage-mask surfaces are
	// independently optional (a call can supply avoid_polys with no
	// mask_weights, or the reverse).
	const bool haveMaskIn = maskWeightsIn.is_valid();
	if (haveMaskIn && (size_t)maskWeightsIn.shape(0) != nv)
		throw std::invalid_argument("build_worn: mask_weights must have one entry per input point");
	const bool haveAvoidIn = avoidPolysIn.is_valid();
	if (haveAvoidIn && (size_t)avoidPolysIn.shape(0) != nt)
		throw std::invalid_argument("build_worn: avoid_polys must have one entry per input polygon");

	// --- GIL ordering contract -----------------------------------------
	// The GIL is released around the BuildWornCore call below (Blender's UI
	// would otherwise freeze for the whole build), so NOTHING that region
	// touches may be owned by a Python object - not through the nanobind API
	// and not through a raw pointer either. `call_guard<gil_scoped_release>`
	// on the def() would wrap the WHOLE function, including the ndarray and
	// Params reads here and the numpy result construction at the end, which is
	// exactly wrong; the release is therefore an explicit scope around the one
	// call, and everything BuildWornCore reads is copied into C++ storage
	// FIRST:
	//   points  -> `pts` just below (the caller's ndarray buffer is a Python
	//              object's memory - another thread could write or resize it
	//              while we read, and MeshView reads it for the whole build)
	//   polys   -> `polys`, the range-checked EdgyPoly copy (already so)
	//   params  -> `prm`, because a bound Params IS a Python object holding an
	//              EdgyParams by value, strings and vectors included
	//   box     -> a Manifold built from those copies, before the release
	//   cache   -> `cachePtr` below, a raw EdgyDamageCache*. A PyDamageCache
	//              (the bound `Cache` class) IS a Python object, but the
	//              pointer it hands back via get() is plain C++-owned memory
	//              with no Python object wrapped around anything the core
	//              touches - safe to read and mutate across the release.
	//   mask    -> `maskWeights`/`maskBvh`/`meshMask` below - the whole point
	//              of a C++-owned MeshWeightMask (as opposed to a Python
	//              callback) is that it is plain C++ storage the core may
	//              touch from the released region with nothing to deadlock.
	//   avoid   -> `avoidVec` below, same rule as pts/polys.
	// The only Python-owned things still alive across the release are the
	// argument handles themselves, and they are merely HELD, never read.
	const std::vector<double> pts(points.data(), points.data() + nv * 3);
	EdgyParams prm = params;   // not const: the mask block below sets prm.mask
	// Copied into C++ storage before the release scope, same rule as pts/polys
	// above - empty when the caller passed no uvs.
	const std::vector<double> uvsVec = haveUvsIn
		? std::vector<double>(uvsIn.data(), uvsIn.data() + nt * 8)
		: std::vector<double>();
	// Same rule, for the damage mask: copied here, read only from
	// `meshMask`/`avoidVec` below, never touched
	// again through the ndarray handle.
	const std::vector<double> maskWeights = haveMaskIn
		? std::vector<double>(maskWeightsIn.data(), maskWeightsIn.data() + nv)
		: std::vector<double>();
	std::vector<bool> avoidVec;
	if (haveAvoidIn)
	{
		avoidVec.resize(nt);
		const bool* ad = avoidPolysIn.data();
		for (size_t i = 0; i < nt; i++)
			avoidVec[i] = ad[i];
	}
	// Fracture Guide Splines: one polyline per spline segment, already in the
	// mesh's own space (the caller transforms, exactly as the C4D host does).
	// Same GIL rule as pts/polys - copied into C++ storage here, never read
	// through the ndarray handles across the release below.
	std::vector<std::vector<EVec>> guideVec;
	guideVec.reserve(guideSplinesIn.size());
	for (const PointsIn& g : guideSplinesIn)
	{
		const size_t n = g.shape(0);
		if (n < 2)
			continue;   // a one-point curve is not a path
		const double* gd = g.data();
		std::vector<EVec> poly;
		poly.reserve(n);
		for (size_t i = 0; i < n; i++)
			poly.push_back(EVec(gd[i * 3], gd[i * 3 + 1], gd[i * 3 + 2]));
		guideVec.push_back(std::move(poly));
	}

	// MeshView (the analysis/placement passes' input) reinterprets the raw
	// double buffer as EVec directly, the same zero-copy trick
	// edgy_adapter.cpp uses over C4D's own Vector array: EVec (edgy_types.h)
	// is a plain 3-double struct with no padding, layout-identical to a
	// numpy (N,3) float64 row.
	static_assert(sizeof(EVec) == 3 * sizeof(double), "EVec must be 3 plain doubles");

	// Range-checked: an out-of-bounds vertex index reaches raw pointer math
	// below (MeshView, BuildBoxManifold) with no further guard, the same
	// crash-not-degrade risk EdgyBreaker::Read range-checks a stored triangle
	// index for - throw here instead.
	std::vector<EdgyPoly> polys(nt);
	const int32_t* polyData = polysIn.data();
	for (size_t i = 0; i < nt; i++)
	{
		const int32_t a = polyData[i * 4 + 0], b = polyData[i * 4 + 1],
			c = polyData[i * 4 + 2], d = polyData[i * 4 + 3];
		if (a < 0 || a >= (int32_t)nv || b < 0 || b >= (int32_t)nv
			|| c < 0 || c >= (int32_t)nv || d < 0 || d >= (int32_t)nv)
			throw std::invalid_argument("build_worn: polygon index out of range");
		polys[i] = EdgyPoly{ a, b, c, d };
	}

	CoreInput in;
	in.view = MeshView{ reinterpret_cast<const EVec*>(pts.data()), (int32_t)nv,
		polys.data(), (int32_t)nt };

	// bbMp/bbRad: the host's own bounding box, midpoint + half-extent (see
	// CoreInput) - no PolygonObject to ask GetMp()/GetRad(), so computed
	// directly from the points, which is exactly what those would report for
	// the same geometry.
	const double* p = pts.data();
	EVec bbMin(p[0], p[1], p[2]), bbMax = bbMin;
	for (size_t i = 0; i < nv; i++)
	{
		bbMin.x = std::min(bbMin.x, p[i * 3 + 0]); bbMax.x = std::max(bbMax.x, p[i * 3 + 0]);
		bbMin.y = std::min(bbMin.y, p[i * 3 + 1]); bbMax.y = std::max(bbMax.y, p[i * 3 + 1]);
		bbMin.z = std::min(bbMin.z, p[i * 3 + 2]); bbMax.z = std::max(bbMax.z, p[i * 3 + 2]);
	}
	in.bbMp = (bbMin + bbMax) * 0.5;
	in.bbRad = (bbMax - bbMin) * 0.5;

	in.baseId = (Int32)m::Manifold::ReserveIDs(1);
	// Keep mode (topology 3, the product default) pairs output triangles back
	// to their input polygon by faceID, and base_map asks for that same mapping
	// as a returned array - stamp for either, exactly like CToManifold, so a
	// build wanting neither stays byte-identical to one with no faceID at all.
	const bool stampFaceIds = (prm.topology == EDGY_TOPO_KEEP) || prm.baseMap;
	const m::Manifold box = BuildBoxManifold(pts.data(), nv, polys, (uint32_t)in.baseId,
		stampFaceIds, haveUvsIn ? uvsVec.data() : nullptr);
	in.box = &box;
	if (haveAvoidIn)
		in.avoidPoly = &avoidVec;
	if (!guideVec.empty())
		in.guideSplines = &guideVec;
	// else stays nullptr - no Global Avoid Selection, same as an empty
	// avoid selection name on the C4D side.

	// --- Damage mask (MeshWeightMask) -------------------------------------
	// Built here, before the GIL release, same rule as `box` above - the BVH
	// and the weight copy are the ONLY things prm.mask reads once inside
	// BuildWornCore. Mirrors PrepareFieldMask's own "both strengths zero
	// costs nothing" gate: with no weights, or weights with both knobs at
	// zero, this whole block is skipped and
	// prm.mask stays nullptr - byte-identical to the feature never having
	// existed (no BVH built, no per-element Weight() call anywhere below).
	ClosestPointBVH maskBvh;
	MeshWeightMask meshMask;
	// Clamped once, here - the module's own equivalent of the Clamp01 that
	// ReadParams (edgy_plugin.cpp) applies to EDGY_FIELD_AMOUNT/
	// EDGY_FIELD_SIZE. FieldMask's bodies (and this transcription) are
	// written on the premise that amount_/size_ never leave [0,1] - left
	// unclamped, amount_ > 1.0 with a sub-1 weight drives FadeScale negative,
	// and FrBuildCrackCutters (edgy_fracture.cpp) floors the crack cutter's
	// WIDTH after the fold but not its DEPTH, so the V-bottom lifts above the
	// surface and the cutter silently degenerates instead of erroring.
	const double clampedMaskAmount = Clamp01(maskAmount);
	const double clampedMaskSize = Clamp01(maskSize);
	if (haveMaskIn && (clampedMaskAmount > 0.0 || clampedMaskSize > 0.0))
	{
		maskBvh.Build(in.view.pts, polys);
		meshMask.active_ = true;
		meshMask.amount_ = clampedMaskAmount;
		meshMask.size_ = clampedMaskSize;
		meshMask.bvh_ = &maskBvh;
		meshMask.weights_ = &maskWeights;
		prm.mask = &meshMask;
	}

	EdgyHost host;   // every callback unset = silent no-op (see EdgyHost)
	// Per-call fallback: always allocated (an EdgyDamageCache is a handful of
	// empty vectors, trivially cheap) so a cache=None caller needs no extra
	// branching. When the caller passes a
	// session Cache, its pointer and fingerprint are used instead and this
	// guard's own cache sits unused.
	CacheGuard guard;
	EdgyDamageCache* const cachePtr = cache ? cache->get() : guard.cache;
	const UInt64 fp = cache ? cacheFingerprint : 0;
	CoreResult res;
	{
		// Pure C++ from here to the closing brace - see the GIL ordering
		// contract above. EdgyHost's callbacks are all unset on this surface,
		// so the core cannot call back into anything either.
		nb::gil_scoped_release nogil;
		res = BuildWornCore(in, prm, host, cachePtr, fp);
	}

	return ResultToDict(res, haveUvsIn);
}

} // namespace

// The product version, baked in at build time by build_core_standalone.ps1
// (read from cpp/edgy_manual_host.py's __version__ by regex - the one version
// source, never imported; repo root CLAUDE.md, plugin versioning). A build
// without the define stamps 0.0.0-dev so a dev build can never impersonate a
// release.
#ifndef EDGY_CORE_VERSION
#define EDGY_CORE_VERSION "0.0.0-dev"
#endif

NB_MODULE(edgy_core_py, mod)
{
	mod.attr("__version__") = EDGY_CORE_VERSION;

	// FractLevel: one struct per fracture level (Level 1/2/3), reached off
	// Params via fract1/fract2/fract3 below - see EdgyParams::FractLevel
	// (edgy_core.h) for what each field means.
	nb::class_<EdgyParams::FractLevel>(mod, "FractLevel")
		.def(nb::init<>())
		.def_rw("amount", &EdgyParams::FractLevel::amount)
		.def_rw("width", &EdgyParams::FractLevel::width)
		.def_rw("depth", &EdgyParams::FractLevel::depth)
		.def_rw("bias", &EdgyParams::FractLevel::bias)
		.def_rw("chips", &EdgyParams::FractLevel::chips)
		.def_rw("chip_amount", &EdgyParams::FractLevel::chipAmount)
		.def_rw("chip_size", &EdgyParams::FractLevel::chipSize)
		.def_rw("chip_depth", &EdgyParams::FractLevel::chipDepth)
		.def_rw("subdiv", &EdgyParams::FractLevel::subdiv);

	// CustomShape: the breaker's baked Custom-mode child (edgy_core.h) - the
	// break solid for BREAKER_MODE_CUSTOM, owned by the breaker and aliased
	// non-owning by BreakerSpec::custom. pts is exposed as an (N,3) float64
	// array (build_worn's own point convention) rather than a list of EVec,
	// since EVec itself is not bound on this surface; tris is already flat (3
	// indices per triangle, EdgyPoly's own convention) so nanobind's
	// vector<int32_t> caster binds it directly with no wrapper.
	nb::class_<CustomShape>(mod, "CustomShape")
		.def(nb::init<>())
		.def_prop_rw("pts",
			[](const CustomShape& c) {
				std::vector<double> flat(c.pts.size() * 3);
				for (size_t i = 0; i < c.pts.size(); i++)
				{
					flat[i * 3 + 0] = c.pts[i].x;
					flat[i * 3 + 1] = c.pts[i].y;
					flat[i * 3 + 2] = c.pts[i].z;
				}
				return ToNumpy2D(std::move(flat), 3);
			},
			[](CustomShape& c, PointsIn pts) {
				const size_t n = pts.shape(0);
				const double* p = pts.data();
				c.pts.resize(n);
				for (size_t i = 0; i < n; i++)
					c.pts[i] = EVec(p[i * 3 + 0], p[i * 3 + 1], p[i * 3 + 2]);
			},
			// def_prop_rw hardcodes rv_policy::reference_internal for every
			// getter (nanobind's own property convention - right for a getter
			// that reflects a value living INSIDE the parent). This getter
			// instead returns a freshly heap-allocated, independently owned
			// ndarray (ToNumpy2D's own capsule), so reference_internal fails
			// with "ndarray already has an owner". An explicit policy extra
			// is applied AFTER the hardcoded one (nanobind processes extras in
			// call order, last write wins - verified empirically, not assumed),
			// so this overrides it back to the ndarray's own ownership.
			nb::rv_policy::automatic)
		.def_rw("tris", &CustomShape::tris)
		.def_rw("size", &CustomShape::size)
		.def_rw("hash", &CustomShape::hash);

	// BreakerSpec: one linked Edgy Breaker resolved to parameters (edgy_core.h)
	// - bound field for field in STRUCT DECLARATION ORDER, the same review
	// contract as Params below.
	// `rel` is exposed as a flat 12-double sequence rather than a bound EMat
	// type (nothing else on this surface needs a general matrix type):
	// TRANSLATION-FIRST (off.x, off.y, off.z, then v1, v2, v3), the exact
	// convention ComputeFingerprint's breaker block uses (edgy_plugin.cpp) and
	// DumpParamsJson's "rel" array follows (edgy_adapter.cpp) - reassembling
	// it in any other order silently places the cutter wrong with nothing to
	// crash on.
	// `shape` mirrors the C4D-side `custom` shared_ptr as a plain CustomShape
	// value (None when absent) rather than binding shared_ptr<const
	// CustomShape> itself - simplest correct surface, and a BreakerSpec is
	// small enough that copying the shape in/out costs nothing at parity-case
	// scale.
	nb::class_<BreakerSpec>(mod, "BreakerSpec")
		.def(nb::init<>())
		.def_rw("mode", &BreakerSpec::mode)
		.def_rw("flip", &BreakerSpec::flip)
		.def_rw("seed", &BreakerSpec::seed)
		.def_rw("length", &BreakerSpec::length)
		.def_rw("width", &BreakerSpec::width)
		.def_rw("radius", &BreakerSpec::radius)
		.def_rw("thickness", &BreakerSpec::thickness)
		.def_rw("resolution", &BreakerSpec::resolution)
		.def_rw("strength", &BreakerSpec::strength)
		.def_rw("macro_h", &BreakerSpec::macroH)
		.def_rw("turb_h", &BreakerSpec::turbH)
		.def_rw("fine_h", &BreakerSpec::fineH)
		.def_rw("noise_scale", &BreakerSpec::noiseScale)
		.def_rw("rim_amp", &BreakerSpec::rimAmp)
		.def_rw("rim_scale", &BreakerSpec::rimScale)
		.def_prop_rw("rel",
			[](const BreakerSpec& b) {
				std::vector<double> out(12);
				for (int r = 0; r < 3; r++) out[(size_t)r] = b.rel[3][r];
				for (int c = 0; c < 3; c++)
					for (int r = 0; r < 3; r++)
						out[(size_t)(3 + c * 3 + r)] = b.rel[c][r];
				return out;
			},
			[](BreakerSpec& b, const std::vector<double>& v) {
				if (v.size() != 12)
					throw std::invalid_argument(
						"rel needs exactly 12 doubles, translation-first "
						"(off.x, off.y, off.z, v1.x..z, v2.x..z, v3.x..z)");
				const m::vec3 off(v[0], v[1], v[2]);
				const m::vec3 v1(v[3], v[4], v[5]);
				const m::vec3 v2(v[6], v[7], v[8]);
				const m::vec3 v3(v[9], v[10], v[11]);
				b.rel = EMat(v1, v2, v3, off);
			})
		.def_prop_rw("shape",
			[](const BreakerSpec& b) -> nb::object {
				if (!b.custom)
					return nb::none();
				return nb::cast(*b.custom);
			},
			[](BreakerSpec& b, nb::object obj) {
				if (obj.is_none())
					b.custom = nullptr;
				else
					b.custom = std::make_shared<const CustomShape>(
						nb::cast<const CustomShape&>(obj));
			})
		.def_rw("custom_hash", &BreakerSpec::customHash);

	// Params: EVERY POD field of EdgyParams (edgy_core.h), bound below in the
	// STRUCT'S OWN DECLARATION ORDER - REVIEW THIS BLOCK FIELD FOR FIELD
	// AGAINST edgy_core.h BEFORE TRUSTING IT: a missed field silently keeps
	// the C++ struct default forever, and only a parity case that happens to
	// exercise exactly that field would ever catch the gap.
	// Deliberately NOT bound: mask (const IFieldMask*) is not settable as a
	// raw pointer from Python (there is no host-side Field implementation to
	// hand it one) - build_worn's own mask_weights/mask_amount/mask_size
	// kwargs build a C++ MeshWeightMask internally and set prm.mask to point
	// at it. A C4D Field still cannot be reproduced module-side, which is why
	// the cross-host A/B (check_crosshost.py) keeps refusing any dump whose
	// mask_present is true - see MeshWeightMask above for the module's own
	// mask.
	// breakers (std::vector<BreakerSpec>) IS bound - see the
	// BreakerSpec/CustomShape classes just above and the `breakers` property
	// on Params below.
	// fract[3] is a fixed C array - nanobind cannot bind it as a plain data
	// member, so it gets fract1/fract2/fract3 as FractLevel references below.
	nb::class_<EdgyParams>(mod, "Params")
		.def(nb::init<>())
		.def_rw("amount", &EdgyParams::amount)
		.def_rw("size_min", &EdgyParams::sizeMin)
		.def_rw("size_max", &EdgyParams::sizeMax)
		.def_rw("depth_min", &EdgyParams::depthMin)
		.def_rw("depth_max", &EdgyParams::depthMax)
		.def_rw("chip_rim_soft", &EdgyParams::chipRimSoft)
		.def_rw("offset", &EdgyParams::offset)
		.def_rw("random_offset", &EdgyParams::randomOffset)
		.def_rw("detail", &EdgyParams::detail)
		.def_rw("noise_strength", &EdgyParams::noiseStrength)
		.def_rw("noise_scale", &EdgyParams::noiseScale)
		.def_rw("seed", &EdgyParams::seed)
		.def_rw("threshold_deg", &EdgyParams::thresholdDeg)
		.def_rw("axis_x", &EdgyParams::axisX)
		.def_rw("axis_y", &EdgyParams::axisY)
		.def_rw("axis_z", &EdgyParams::axisZ)
		.def_rw("sec_amount", &EdgyParams::secAmount)
		.def_rw("sec_size", &EdgyParams::secSize)
		.def_rw("sec_depth", &EdgyParams::secDepth)
		.def_rw("corner_prob", &EdgyParams::cornerProb)
		.def_rw("corner_min_edges", &EdgyParams::cornerMinEdges)
		.def_rw("corner_size_min", &EdgyParams::cornerSizeMin)
		.def_rw("corner_size_max", &EdgyParams::cornerSizeMax)
		.def_rw("corner_depth_min", &EdgyParams::cornerDepthMin)
		.def_rw("corner_depth_max", &EdgyParams::cornerDepthMax)
		.def_rw("corner_rim_soft", &EdgyParams::cornerRimSoft)
		.def_rw("corner_detail", &EdgyParams::cornerDetail)
		.def_rw("corner_sec_amount", &EdgyParams::cornerSecAmount)
		.def_rw("corner_sec_size", &EdgyParams::cornerSecSize)
		.def_rw("corner_sec_depth", &EdgyParams::cornerSecDepth)
		.def_rw("norm_enable", &EdgyParams::normEnable)
		.def_rw("norm_max_size", &EdgyParams::normMaxSize)
		.def_rw("stretch", &EdgyParams::stretch)
		.def_rw("surf_amount", &EdgyParams::surfAmount)
		.def_rw("surf_size_min", &EdgyParams::surfSizeMin)
		.def_rw("surf_size_max", &EdgyParams::surfSizeMax)
		.def_rw("surf_depth_min", &EdgyParams::surfDepthMin)
		.def_rw("surf_depth_max", &EdgyParams::surfDepthMax)
		.def_rw("surf_noise", &EdgyParams::surfNoise)
		.def_rw("surf_noise_in", &EdgyParams::surfNoiseIn)
		.def_rw("surf_detail", &EdgyParams::surfDetail)
		.def_rw("surf_sec_amount", &EdgyParams::surfSecAmount)
		.def_rw("surf_sec_size", &EdgyParams::surfSecSize)
		.def_rw("surf_sec_depth", &EdgyParams::surfSecDepth)
		// fract[3] (struct EdgyParams::FractLevel, in struct declaration
		// position between surfSecDepth and fractDispStrength above/below):
		// property getters default to rv_policy::reference_internal in
		// nanobind, so `params.fract1.amount = 10` mutates the real member.
		.def_prop_ro("fract1", [](EdgyParams& p) -> EdgyParams::FractLevel& { return p.fract[0]; })
		.def_prop_ro("fract2", [](EdgyParams& p) -> EdgyParams::FractLevel& { return p.fract[1]; })
		.def_prop_ro("fract3", [](EdgyParams& p) -> EdgyParams::FractLevel& { return p.fract[2]; })
		.def_rw("fract_disp_strength", &EdgyParams::fractDispStrength)
		.def_rw("fract_disp_scale", &EdgyParams::fractDispScale)
		.def_rw("fract_detail", &EdgyParams::fractDetail)
		.def_rw("fract_rim_soft", &EdgyParams::fractRimSoft)
		.def_rw("fract_depth_mult", &EdgyParams::fractDepthMult)
		.def_rw("fract_tile_offset", &EdgyParams::fractTileOffset)
		.def_rw("fract_tile_seed", &EdgyParams::fractTileSeed)
		.def_rw("build_coverage", &EdgyParams::buildCoverage)
		.def_rw("build_width", &EdgyParams::buildWidth)
		.def_rw("build_height", &EdgyParams::buildHeight)
		.def_rw("build_irreg", &EdgyParams::buildIrreg)
		.def_rw("build_corner_prob", &EdgyParams::buildCornerProb)
		.def_rw("build_corner_size", &EdgyParams::buildCornerSize)
		.def_rw("build_detail", &EdgyParams::buildDetail)
		.def_rw("build_blend", &EdgyParams::buildBlend)
		.def_rw("topology", &EdgyParams::topology)
		.def_rw("base_map", &EdgyParams::baseMap)
		// the damage mask reaches the core through build_worn's own mask_weights/
		// mask_amount/mask_size kwargs (MeshWeightMask); `mask` (const IFieldMask*)
		// is a host object and stays unbound
		// The getter returns a COPY (nanobind's vector<BreakerSpec> caster
		// converts to a fresh Python list each call) - `params.breakers[0].mode
		// = 1` mutates that throwaway copy and is a silent no-op. Build the
		// list, mutate it there, then assign the whole thing back:
		// `bl = params.breakers; bl[0].mode = 1; params.breakers = bl`.
		.def_prop_rw("breakers",
			[](const EdgyParams& p) { return p.breakers; },
			[](EdgyParams& p, const std::vector<BreakerSpec>& v) { p.breakers = v; })
		.def_rw("break_surf_dmg", &EdgyParams::breakSurfDmg)
		.def_rw("break_rim_amount", &EdgyParams::breakRimAmount)
		.def_rw("break_rim_size", &EdgyParams::breakRimSize)
		.def_rw("break_rim_depth", &EdgyParams::breakRimDepth)
		// Global Avoid Selection: WHICH region is build_worn's own
		// `avoid_polys` kwarg; these five say who honours it.
		.def_rw("avoid_chips", &EdgyParams::avoidChips)
		.def_rw("avoid_surf", &EdgyParams::avoidSurf)
		.def_rw("avoid_build", &EdgyParams::avoidBuild)
		.def_rw("avoid_fract", &EdgyParams::avoidFract)
		.def_rw("avoid_corner", &EdgyParams::avoidCorner);

	// Cache: a session-persistent EdgyDamageCache. No-arg
	// constructor allocs, garbage collection frees - nanobind's own instance
	// lifetime, no manual free surface on this class. Pass the SAME Cache
	// instance across repeated build_worn() calls on the same logical object
	// (e.g. one per Blender object) to get the core's damage-cache hit path;
	// a fresh Cache (or None, the default) always misses. See PyDamageCache's
	// own comment above for the thread caveat: never share one Cache between
	// concurrent build_worn() calls.
	nb::class_<PyDamageCache>(mod, "Cache",
		"Session-persistent damage cache. Pass the same instance to repeated "
		"build_worn() calls (with a matching cache_fingerprint) to skip "
		"re-detecting and re-placing damage cutters when only a breaker "
		"moved. One instance must never be used by two concurrent "
		"build_worn() calls.")
		.def(nb::init<>())
		// The persisted half of the cache, as the core's own byte format
		// (DamageCacheSerialize/Deserialize - what the C4D plugin stores in
		// the .c4d at disklevel 3). serialize() is empty bytes for a cache
		// with nothing to store (no breaker ever linked); deserialize()
		// returns False and leaves the cache empty on any implausible input.
		// Bound so a host can persist the damaged mesh across sessions the
		// way C4D does, and so cpp/tests/check_module_persist.py can replay
		// a restore in a FRESH interpreter - the only way to test that a
		// restored entry survives Manifold's process-global id counter
		// starting over.
		.def("serialize", [](PyDamageCache& self) {
			const std::vector<uint8_t> buf = DamageCacheSerialize(self.get());
			return nb::bytes(reinterpret_cast<const char*>(buf.data()), buf.size());
		}, "The persisted half of this cache as bytes (empty when there is nothing to store).")
		.def("deserialize", [](PyDamageCache& self, nb::bytes data) {
			return DamageCacheDeserialize(self.get(),
				reinterpret_cast<const uint8_t*>(data.c_str()), data.size()) ? true : false;
		}, nb::arg("data"),
		"Restore the persisted half from bytes serialize() produced. False (and an empty cache) on any implausible input.");

	mod.def("build_worn", &BuildWornPy, nb::arg("points"), nb::arg("polys"), nb::arg("params"),
		nb::arg("cache") = nb::none(), nb::arg("cache_fingerprint") = 0,
		nb::arg("uvs").none() = nb::none(),
		nb::arg("mask_weights").none() = nb::none(),
		nb::arg("mask_amount") = 1.0, nb::arg("mask_size") = 0.0,
		nb::arg("avoid_polys").none() = nb::none(),
		nb::arg("guide_splines") = std::vector<PointsIn>(),
		"Cut worn-edge damage into a mesh (float64 (N,3) points, int32 (M,4) "
		"polygons - EdgyPoly/CPolygon convention, c==d for a triangle, index "
		"range-checked) using `params` (a Params instance) and return a dict: "
		"points (float64 (K,3)), polys (int32 (K2,4) - EdgyPoly quads, "
		"(a,b,c,c) for a triangle), tri_class (int32 (K2,) per-polygon damage "
		"class in EDGY_SEL_COUNT slot order: 0 chips, 1-3 cracks L1-L3, 4 "
		"holes, 5 buildup, 6 base, 7 break), passthrough (bool - true means "
		"the input was not a closed manifold and points/polys/tri_class come "
		"back empty; the caller's OWN input mesh is the result), uvs (None "
		"when the call had no uvs input; otherwise float64 (K2,4,2), NaN on a "
		"triangle's unused 4th corner and on every damage polygon's corners - "
		"the caller must supply its own projection for those, mirroring the "
		"C4D adapter's ApplyDamageUVs cube projection), and counts "
		"(points, polys, chips) matching cpp/tests/_edgy_test_util.py's "
		"counts() triple. topology == 3 (Keep) stamps per-polygon faceIDs "
		"exactly like the C4D adapter, so Keep-mode parity cases work "
		"standalone too. The GIL is released for the duration of the build "
		"(inputs are copied into C++ storage first), so other Python threads - "
		"the host's UI among them - keep running. `cache` (a Cache instance, "
		"default None) and `cache_fingerprint` (default 0) opt into the core's "
		"session damage cache: pass the same Cache across repeated calls with "
		"the fingerprint of everything except the breaker block to skip "
		"re-detection and re-placement on a hit. cache=None always misses, "
		"matching pre-cache behavior exactly. `uvs` (float64 (M,4,2), one row "
		"per input polygon, corners a/b/c/d - the 4th ignored for a triangle - "
		"default None) mirrors CToManifold's UV branch: a property vert per "
		"distinct (point, u, v), so a UV seam survives the Boolean without "
		"cross-seam averaging. None keeps the build byte-identical to before "
		"this parameter existed. `mask_weights` (float64 (N,), one entry per "
		"input point, default None) is this module's own damage mask: no "
		"Field concept exists on this surface, so the weight is sampled at "
		"the closest point on the input mesh's surface instead - the "
		"documented host difference (docs/superpowers/specs/"
		"2026-08-14-blender-mask-design.md); the SEMANTICS downstream of the "
		"weight (Keep/SizeScale/FadeScale) mirror C4D's FieldMask exactly. "
		"`mask_amount`/`mask_size` (default 1.0/0.0, mirroring "
		"EDGY_FIELD_AMOUNT/EDGY_FIELD_SIZE's own Init defaults) are the same "
		"two strengths: Amount drives discrete removal (chips/craters/corner "
		"craters/buildup piles), Size shrinks those same elements without "
		"removing them, and the buildup bead and fracture crack networks "
		"fade under the stronger of the two instead of being removed - "
		"linking a mask never MOVES an element, only removes or shrinks it. "
		"mask_weights=None (default) costs nothing and is byte-identical to "
		"no mask; weights with both knobs at zero are the same as no mask. "
		"`avoid_polys` (bool (M,), one entry per input polygon, default "
		"None) is the Global Avoid Selection surface (CoreInput::"
		"avoidPoly): a crack neither nucleates in a flagged polygon's region "
		"nor grows into it. `guide_splines` (a list of float64 (P,3) arrays, "
		"default empty) are the Fracture Guide Splines (CoreInput::"
		"guideSplines): one drawn level-1 crack path per array, in the mesh's "
		"own space. An empty list draws nothing from the RNG and is "
		"byte-identical to the module without the feature.");
}
