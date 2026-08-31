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

// Edgy core - the damage cache, host-neutral: what a breaker drag reuses (the
// placed damage cutters, the built break solids and the WHOLE damaged mesh),
// plus its persisted half as a byte buffer whose FORMAT the core owns (the
// host stores a length and the bytes). The class lives in edgy_internal.h so
// BuildWornCore (edgy_core.cpp) can drive it; the host reaches it only through
// the opaque handle in edgy_core.h.
#include "manifold/manifold.h"

#include "edgy_core.h"
#include "edgy_internal.h"

#include <vector>
#include <cstdint>
#include <cstring>
#include <limits>

namespace m = manifold;

// See edgy_core.h: 2025+ SDK classic API lives in namespace cinema.
EDGY_NS_MACRO_BEGIN

using namespace edgy;   // shared internals (edgy_internal.h)

// Everything BuildCustomCutter reads BEFORE the placement - the fields that
// shape the SOLID itself, which is what a Custom breaker's pre-placement cache
// (breakLocal) is keyed by. `rel` is deliberately absent, which is the whole
// point: two specs that differ only in where the breaker sits share one local
// solid. bbMin/bbMax are absent too - Custom never closes against the child
// bounds the way Plane's skirt does.
static Bool SameShapeFields(const BreakerSpec& a, const BreakerSpec& b)
{
	return a.mode == b.mode && a.seed == b.seed
		&& a.resolution == b.resolution && a.strength == b.strength
		&& a.macroH == b.macroH && a.turbH == b.turbH && a.fineH == b.fineH
		&& a.noiseScale == b.noiseScale
		// unconditional (customHash is hashed only at Custom, thickness only at
		// Strip): a stale cutter is worse than a spurious rebuild, and outside
		// their mode both sides are their defaults anyway
		&& a.customHash == b.customHash;
}

Bool SameCustomLocal(const BreakerSpec& a, const BreakerSpec& b)
{
	return SameShapeFields(a, b);
}

// Field-by-field on purpose: BreakerSpec mixes Bool/Int32/Float/EMat, so it
// has padding and memcmp would compare uninitialised bytes. Every field is
// either in SameShapeFields or listed here - a new field goes into one of
// the two, never neither.
Bool SameBreaker(const BreakerSpec& a, const BreakerSpec& b)
{
	return SameShapeFields(a, b)
		&& a.flip == b.flip
		&& a.length == b.length && a.width == b.width && a.radius == b.radius
		&& a.thickness == b.thickness
		&& a.rimAmp == b.rimAmp && a.rimScale == b.rimScale
		&& SameEMat(a.rel, b.rel);
}

EdgyDamageCache* DamageCacheAlloc()
{
	return new EdgyDamageCache;
}

void DamageCacheFree(EdgyDamageCache*& cache)
{
	delete cache;
	cache = nullptr;
}

Bool DamageCacheTake(EdgyDamageCache* c, UInt64 fp,
	std::vector<m::Manifold>& cutters, std::vector<Int32>& cutterClass,
	std::vector<Int32>& cutterId, std::vector<m::Manifold>& buildup,
	std::vector<Int32>& buildId)
{
	if (!c->valid || c->fp != fp)
		return false;
	cutters = c->cutters;         // refcount bumps, no geometry copied
	cutterClass = c->cutterClass;
	cutterId = c->cutterId;
	buildup = c->buildup;
	buildId = c->buildId;
	return true;
}

void DamageCacheStore(EdgyDamageCache* c, UInt64 fp,
	const std::vector<m::Manifold>& cutters, const std::vector<Int32>& cutterClass,
	const std::vector<Int32>& cutterId, const std::vector<m::Manifold>& buildup,
	const std::vector<Int32>& buildId)
{
	c->fp = fp;
	c->cutters = cutters;
	c->cutterClass = cutterClass;
	c->cutterId = cutterId;
	c->buildup = buildup;
	c->buildId = buildId;
	c->valid = true;
	// Fresh cutters mean the mesh they were subtracted from is stale, whether or
	// not the fingerprint moved. It is re-stored a few lines further down in
	// BuildWorn, once the subtract has actually run.
	c->damaged = m::Manifold();
	c->hasDamaged = false;
}

// Drops every held Manifold handle (freeing the underlying evaluated meshes
// once their refcount hits zero) and marks the cache empty. Used once a
// breaker-less scene proves this cache can never be hit again - see the call
// site in BuildWorn.
void DamageCacheClear(EdgyDamageCache* c)
{
	c->valid = false;
	c->cutters.clear();
	c->cutterClass.clear();
	c->cutterId.clear();
	c->buildup.clear();
	c->buildId.clear();
	c->breakSpec.clear();
	c->breakCutter.clear();
	c->breakLocal.clear();
	c->breakBbMin = EVec(0.0);
	c->breakBbMax = EVec(0.0);
	c->damaged = m::Manifold();
	c->hasDamaged = false;
}

// --- persisting the damaged mesh ---------------------------------------------
// Only the MESH half of the cache goes into the scene file: the damaged mesh,
// the base id it was built with, and the cutter id -> class table that
// classifies its polygons. The cutter SOLIDS stay out - they are the operands
// of a subtract that has already happened, so a served mesh never touches them.
// The core produces the BYTE BUFFER and the host only stores it: the format is
// the one thing a second host must reproduce exactly to read the same scenes.
//
// The wire format is a MeshGL64, Manifold's own documented lossless round trip
// (manifold/mesh.h). The 64 matters: the single-precision MeshGL quantizes
// positions to float while Manifold works in double, and that round trip moves
// every rim vertex just enough for the break Boolean to retriangulate
// differently. Positions therefore go out as doubles, while the INDEX arrays
// are narrowed back to 32 bits (MeshGL64 indexes with uint64_t and this plugin
// is nowhere near 4G vertices). The run data is load-bearing: `runOriginalID`
// carries every cutter's stamp through, which is what the break rim pass and
// BuildTopology classify against, and `mergeFromVert`/`mergeToVert` let the
// reconstruction recover manifold topology without floating-point vertex
// matching. faceID rides along for Keep mode, `runFlags` because the
// reconstruction reads its backside bit per run. `halfedgeTangent` is
// deliberately dropped - a Refine/Smooth input this plugin never produces.
//
// Byte order is the machine's; both shipped architectures are little-endian,
// and a stream that differed would fail the header checks below and degrade to
// one rebuild, never to wrong geometry. Every count is validated against both
// a ceiling and the bytes actually left - a bad read must degrade rather than
// serve garbage.
namespace
{

// Ceiling on any single array so a corrupt count cannot ask for a huge
// allocation. 64M elements is ~20M triangles of indices - orders of magnitude
// past anything this plugin produces.
constexpr Int32 kMaxCacheArray = 64 * 1024 * 1024;
// 'E','D','G','C' plus a format version of our own. The version is what lets a
// future format change be REFUSED rather than misread; the object's disklevel
// is the host's coarser gate on top of it.
constexpr uint32_t kCacheMagic = 0x43474445u;
constexpr uint32_t kCacheFormat = 1;

// --- writing -----------------------------------------------------------------
template <typename T>
void PutPod(std::vector<uint8_t>& buf, const T& v)
{
	const uint8_t* p = reinterpret_cast<const uint8_t*>(&v);
	buf.insert(buf.end(), p, p + sizeof(T));
}

template <typename T>
void PutArr(std::vector<uint8_t>& buf, const std::vector<T>& v)
{
	PutPod(buf, (int32_t)v.size());
	if (v.empty())
		return;
	const uint8_t* p = reinterpret_cast<const uint8_t*>(v.data());
	buf.insert(buf.end(), p, p + v.size() * sizeof(T));
}

// MeshGL64's index arrays are uint64_t; they go to disk as int32 (see the
// header comment above). A value that would not fit is a mesh far outside
// anything this plugin builds - refuse rather than truncate.
Bool PutIdx(std::vector<uint8_t>& buf, const std::vector<uint64_t>& v)
{
	std::vector<int32_t> narrow(v.size());
	for (size_t i = 0; i < v.size(); i++)
	{
		if (v[i] > (uint64_t)LIMIT<Int32>::MAX)
			return false;
		narrow[i] = (int32_t)v[i];
	}
	PutArr(buf, narrow);
	return true;
}

// --- reading -----------------------------------------------------------------
struct ByteReader
{
	const uint8_t* p;
	const uint8_t* end;
	Bool ok = true;

	template <typename T>
	T Pod()
	{
		T v = T();
		if (!ok || (size_t)(end - p) < sizeof(T))
		{
			ok = false;
			return v;
		}
		std::memcpy(&v, p, sizeof(T));
		p += sizeof(T);
		return v;
	}

	// count first, then `count` raw elements - refuses a count that is
	// negative, past the ceiling, or larger than the bytes actually left
	template <typename T>
	void Arr(std::vector<T>& out)
	{
		out.clear();
		const int32_t n = Pod<int32_t>();
		if (!ok || n < 0 || n > kMaxCacheArray
			|| (size_t)(end - p) < (size_t)n * sizeof(T))
		{
			ok = false;
			return;
		}
		out.resize((size_t)n);
		if (n > 0)
		{
			std::memcpy(out.data(), p, (size_t)n * sizeof(T));
			p += (size_t)n * sizeof(T);
		}
	}

	void Idx(std::vector<uint64_t>& out)
	{
		std::vector<int32_t> narrow;
		Arr(narrow);
		if (!ok)
			return;
		out.resize(narrow.size());
		for (size_t i = 0; i < narrow.size(); i++)
		{
			if (narrow[i] < 0)
			{
				ok = false;
				return;
			}
			out[i] = (uint64_t)narrow[i];
		}
	}
};

} // namespace

std::vector<uint8_t> DamageCacheSerialize(const EdgyDamageCache* cache)
{
	std::vector<uint8_t> buf;
	if (cache == nullptr || !cache->valid || !cache->hasDamaged)
		return buf;   // empty = nothing to store, which is every breaker-less scene
	const m::MeshGL64 mg = cache->damaged.GetMeshGL64();
	PutPod(buf, kCacheMagic);
	PutPod(buf, kCacheFormat);
	PutPod(buf, (uint64_t)cache->fp);
	PutPod(buf, (int32_t)cache->damagedBaseId);
	PutArr(buf, cache->cutterId);
	PutArr(buf, cache->cutterClass);
	PutArr(buf, cache->buildId);
	PutPod(buf, (int32_t)mg.numProp);
	PutPod(buf, (double)mg.tolerance);
	PutArr(buf, mg.vertProperties);
	const Bool idxOk = PutIdx(buf, mg.triVerts)
		&& PutIdx(buf, mg.mergeFromVert)
		&& PutIdx(buf, mg.mergeToVert)
		&& PutIdx(buf, mg.runIndex);
	PutArr(buf, mg.runOriginalID);
	PutArr(buf, mg.runTransform);
	PutArr(buf, mg.runFlags);
	if (!idxOk || !PutIdx(buf, mg.faceID))
		buf.clear();   // a mesh past 2G indices: store nothing, rebuild instead
	return buf;
}

Bool DamageCacheDeserialize(EdgyDamageCache* cache, const uint8_t* data, size_t len)
{
	if (cache != nullptr)
		DamageCacheClear(cache);
	if (cache == nullptr || data == nullptr || len == 0)
		return false;

	ByteReader r = { data, data + len };
	if (r.Pod<uint32_t>() != kCacheMagic || r.Pod<uint32_t>() != kCacheFormat)
		return false;
	const uint64_t fp = r.Pod<uint64_t>();
	int32_t baseId = r.Pod<int32_t>();   // remapped below, hence not const
	std::vector<Int32> cutterId, cutterClass, buildId;
	r.Arr(cutterId);
	r.Arr(cutterClass);
	r.Arr(buildId);
	const int32_t numProp = r.Pod<int32_t>();
	const double tolerance = r.Pod<double>();
	m::MeshGL64 mg;
	r.Arr(mg.vertProperties);
	r.Idx(mg.triVerts);
	r.Idx(mg.mergeFromVert);
	r.Idx(mg.mergeToVert);
	r.Idx(mg.runIndex);
	r.Arr(mg.runOriginalID);
	r.Arr(mg.runTransform);
	r.Arr(mg.runFlags);
	r.Idx(mg.faceID);
	if (!r.ok)
		return false;   // truncated: the caller degrades to "no cache"

	// Structural plausibility BEFORE handing it to Manifold - a garbage stream
	// that happens to parse must not become a mesh that silently replaces a
	// correct rebuild. Manifold's own Status() below is the second gate.
	mg.numProp = (uint64_t)numProp;
	mg.tolerance = tolerance;
	const size_t nVert = numProp > 0 ? mg.vertProperties.size() / (size_t)numProp : 0;
	// 3 = positions only, 5 = positions + the child's UVs - checked explicitly,
	// since the modulo below is only meaningful for those two.
	if ((numProp != 3 && numProp != 5) || nVert == 0
		|| mg.vertProperties.size() % (size_t)numProp != 0
		|| mg.triVerts.empty() || mg.triVerts.size() % 3 != 0
		|| cutterId.size() != cutterClass.size()
		|| mg.mergeFromVert.size() != mg.mergeToVert.size()
		|| mg.runOriginalID.empty()
		|| (mg.runIndex.size() != mg.runOriginalID.size()
			&& mg.runIndex.size() != mg.runOriginalID.size() + 1)
		|| (!mg.faceID.empty() && mg.faceID.size() != mg.triVerts.size() / 3)
		|| (!mg.runTransform.empty() && mg.runTransform.size() != mg.runOriginalID.size() * 12))
		return false;
	for (uint64_t v : mg.triVerts)
		if ((size_t)v >= nVert)
			return false;
	// runIndex VALUES, not only its length (audit 2026-08-22, MEDIUM 3).
	// Manifold validates the length and then uses the values as raw triangle
	// bounds; its VecView bounds assert is compiled out in shipping builds
	// (MANIFOLD_ASSERT defaults to OFF and neither setup_deps.ps1 nor
	// build_mac_deps.sh enables it). `% 3` is not a safety condition by itself
	// (an unaligned value only truncates on division, it does not overrun) -
	// it is the run-boundary-to-triangle-boundary alignment GetMeshGL64
	// guarantees, and a value off that alignment is not a run boundary at all.
	uint64_t prevRun = 0;
	for (uint64_t run : mg.runIndex)
	{
		if (run % 3 != 0 || run < prevRun || run > mg.triVerts.size())
			return false;
		prevRun = run;
	}
	// The runs must also COVER every triangle, not merely stay inside them:
	// GetMeshGL64 always starts the first run at 0 and, when it appends the
	// sentinel entry, ends the last run exactly at triVerts.size(). A blob
	// that opens or closes short leaves a gap Manifold's triRef.resize_nofill()
	// never initialises - an indeterminate heap READ rather than an
	// out-of-bounds WRITE, but still on data arriving inside a downloaded
	// .c4d. Neither condition can reject anything this plugin writes.
	if (mg.runIndex.front() != 0
		|| (mg.runIndex.size() == mg.runOriginalID.size() + 1
			&& mg.runIndex.back() != mg.triVerts.size()))
		return false;

	// Session-independent ids. Manifold's original ids are a process-global
	// counter starting at 1, so every id in this blob - cutterId, buildId,
	// damagedBaseId and the runOriginalIDs inside the mesh - is relative to the
	// session that SAVED it, and a new session mints its own ids from 1 again.
	// Two things then go wrong on the first drag after a restore: a fresh break
	// cutter's id can EQUAL a restored chip cutter's id, so the id -> class
	// table labels that chip as break; and because GetMeshGL sorts triangles by
	// originalID while the break rim pass consumes its RNG in that order, a
	// fresh id sorting BEFORE the restored ones reorders the rim loops and
	// moves the rim chips. Reserve a fresh block for every
	// distinct restored id and rewrite all four holders through one ORDER-
	// PRESERVING map: no id minted from now on can equal a restored id, and
	// every one of them sorts after all of them - exactly the relation the
	// saving session had. cpp/tests/check_module_persist.py replays this
	// restore in a dozen fresh interpreters; check_persist_ids.py is the
	// c4dpy two-process integration half.
	{
		std::vector<Int32> distinct;
		distinct.reserve(cutterId.size() + buildId.size() + mg.runOriginalID.size() + 1);
		auto collect = [&](Int32 id) { if (id >= 0) distinct.push_back(id); };
		for (Int32 id : cutterId)
			collect(id);
		for (Int32 id : buildId)
			collect(id);
		for (uint32_t id : mg.runOriginalID)
			collect((Int32)id);
		collect(baseId);
		std::sort(distinct.begin(), distinct.end());
		distinct.erase(std::unique(distinct.begin(), distinct.end()), distinct.end());
		if (!distinct.empty())
		{
			const uint32_t first = m::Manifold::ReserveIDs((uint32_t)distinct.size());
			auto remap = [&](Int32 id) -> Int32
			{
				if (id < 0)
					return id;
				const auto it = std::lower_bound(distinct.begin(), distinct.end(), id);
				return (Int32)(first + (uint32_t)(it - distinct.begin()));
			};
			for (Int32& id : cutterId)
				id = remap(id);
			for (Int32& id : buildId)
				id = remap(id);
			for (uint32_t& id : mg.runOriginalID)
				id = (uint32_t)remap((Int32)id);
			baseId = remap(baseId);
		}
	}

	const m::Manifold man(mg);
	if (man.Status() != m::Manifold::Error::NoError || man.NumTri() == 0)
		return false;

	cache->fp = fp;
	cache->cutterId = std::move(cutterId);
	cache->cutterClass = std::move(cutterClass);
	cache->buildId = std::move(buildId);
	cache->damaged = man;
	cache->damagedBaseId = baseId;
	cache->hasDamaged = true;
	// `valid` is what lets DamageCacheTake serve this entry at all, and it is
	// set LAST and only together with hasDamaged: an entry without cutter
	// solids is only safe to serve because the mesh they cut is right here.
	cache->valid = true;
	return true;
}


EDGY_NS_MACRO_END
