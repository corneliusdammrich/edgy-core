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

// Edgy core - the Breaker's break geometry, host-neutral: the lattice noise,
// the displaced heightfield sheet (plane or sphere), closing it into a solid,
// Strip mode's two sheets and the Custom-shape path (refine + warp of the
// breaker's own child). Declared in edgy_internal.h; called by BuildWornCore
// (edgy_core.cpp) and by the breaker's own preview (edgy_breaker.cpp).
// Draws NOTHING from the RNG streams: every noise here is a pure function of
// position, which is what keeps the Breaker off the parity contract's books.
#include "manifold/manifold.h"

#include "edgy_core.h"
#include "edgy_internal.h"
#include "obreaker.h"    // BREAKER_MODE_* - the Breaker's own id space

#include <vector>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>

namespace m = manifold;

// See edgy_core.h: 2025+ SDK classic API lives in namespace cinema.
EDGY_NS_MACRO_BEGIN

namespace edgy {

// --- Breaker noise: lattice hash, deterministic, NO RNG-stream draws ---------
// A pure function of position (not PyRandom), so it never touches the RNG
// streams the parity contract guards - Breaker draws nothing at all.
static Float BrHash01(Int64 ix, Int64 iz, Int64 salt)
{
	Int64 h = (ix * 374761393LL + iz * 668265263LL + salt * 2246822519LL) & 0xFFFFFFFFLL;
	h = ((h ^ (h >> 13)) * 1274126177LL) & 0xFFFFFFFFLL;
	h = h ^ (h >> 16);
	return (Float)h / 4294967296.0;
}
static Float BrValueNoise(Float x, Float z, Float scale, Int64 salt)
{
	const Float xs = x / scale, zs = z / scale;
	const Int64 ix = (Int64)std::floor(xs), iz = (Int64)std::floor(zs);
	const Float fx = xs - (Float)ix, fz = zs - (Float)iz;
	const Float u = fx * fx * (3.0 - 2.0 * fx), w = fz * fz * (3.0 - 2.0 * fz);
	const Float n00 = BrHash01(ix, iz, salt),     n10 = BrHash01(ix + 1, iz, salt);
	const Float n01 = BrHash01(ix, iz + 1, salt), n11 = BrHash01(ix + 1, iz + 1, salt);
	return (n00 * (1 - u) + n10 * u) * (1 - w) + (n01 * (1 - u) + n11 * u) * w;
}
// The octave loop shared by the fBm and turbulence variants in 2D and 3D:
// `noise(scale, salt)` samples the value noise at the caller's own point. The
// ternary picks Abs() and the return form, nothing else - a float-order change
// here moves every breaker golden.
template <typename NoiseAt>
static Float BrOctaves(NoiseAt&& noise, Float scale, Int64 salt, Int32 oct, Bool turbulence)
{
	Float total = 0.0, amp = 1.0, norm = 0.0;
	for (Int32 o = 0; o < oct; o++)
	{
		const Float n = noise(scale / (Float)(1 << o), salt + o) - 0.5;
		total += (turbulence ? Abs(n) : n) * 2.0 * amp;
		norm += amp; amp *= 0.5;
	}
	// turbulence: creases point up as ridges, ~[-1,1]
	return turbulence ? 1.0 - 2.0 * (total / norm) : total / norm;
}
static Float BrFbm(Float x, Float z, Float scale, Int64 salt, Int32 oct)
{
	return BrOctaves([&](Float sc, Int64 sa) { return BrValueNoise(x, z, sc, sa); }, scale, salt, oct, false);
}
static Float BrTurbulence(Float x, Float z, Float scale, Int64 salt, Int32 oct)
{
	return BrOctaves([&](Float sc, Int64 sa) { return BrValueNoise(x, z, sc, sa); }, scale, salt, oct, true);
}

// Seamless 3D variant for sphere mode: same hash extended to a 3D lattice,
// sampled at (unit direction * radius) so the wavelengths match the plane's
// (x,z) coordinate magnitudes.
static Float BrHash01v(Int64 ix, Int64 iy, Int64 iz, Int64 salt)
{
	Int64 h = (ix * 374761393LL + iy * 3266489917LL + iz * 668265263LL
			   + salt * 2246822519LL) & 0xFFFFFFFFLL;
	h = ((h ^ (h >> 13)) * 1274126177LL) & 0xFFFFFFFFLL;
	h = h ^ (h >> 16);
	return (Float)h / 4294967296.0;
}
static Float BrValueNoise3(const EVec& p, Float scale, Int64 salt)
{
	// * (1/scale), not / scale: C4D's Vector/scalar was reciprocal-multiply,
	// Manifold's operator/ is true division - different enough to flip the
	// floor() below across a cell boundary at some inputs (BREAKER_NOISE_SCALE
	// has MIN 25.0, so no zero-guard needed).
	const EVec s = p * (1.0 / scale);
	const Int64 ix = (Int64)std::floor(s.x), iy = (Int64)std::floor(s.y), iz = (Int64)std::floor(s.z);
	const Float fx = s.x - (Float)ix, fy = s.y - (Float)iy, fz = s.z - (Float)iz;
	const Float u = fx * fx * (3 - 2 * fx), v = fy * fy * (3 - 2 * fy), w = fz * fz * (3 - 2 * fz);
	Float c[2][2][2];
	for (Int32 a = 0; a < 2; a++) for (Int32 b = 0; b < 2; b++) for (Int32 d = 0; d < 2; d++)
		c[a][b][d] = BrHash01v(ix + a, iy + b, iz + d, salt);
	const Float x0 = c[0][0][0] * (1 - u) + c[1][0][0] * u, x1 = c[0][1][0] * (1 - u) + c[1][1][0] * u;
	const Float x2 = c[0][0][1] * (1 - u) + c[1][0][1] * u, x3 = c[0][1][1] * (1 - u) + c[1][1][1] * u;
	return (x0 * (1 - v) + x1 * v) * (1 - w) + (x2 * (1 - v) + x3 * v) * w;
}
static Float BrFbm3(const EVec& p, Float scale, Int64 salt, Int32 oct)
{
	return BrOctaves([&](Float sc, Int64 sa) { return BrValueNoise3(p, sc, sa); }, scale, salt, oct, false);
}
static Float BrTurbulence3(const EVec& p, Float scale, Int64 salt, Int32 oct)
{
	return BrOctaves([&](Float sc, Int64 sa) { return BrValueNoise3(p, sc, sa); }, scale, salt, oct, true);
}

// Plane grid cell counts: `n` cells along the LONG edge (clamped, resolution
// controlled), the short edge proportional. Pure function of `s` so
// BuildBreakSurface and BuildBreakCutter always agree on the same topology.
static void PlaneGridDims(const BreakerSpec& s, Int32& nx, Int32& nz)
{
	Int32 n = (Int32)(128.0 * s.resolution);
	if (n < 32) n = 32;
	if (n > 512) n = 512;
	if (s.length >= s.width)
	{
		nx = n;
		nz = MaxI(1, PyRound(n * (double)(s.width / s.length)));
	}
	else
	{
		nz = n;
		nx = MaxI(1, PyRound(n * (double)(s.length / s.width)));
	}
}

// --- BuildBreakSurface -------------------------------------------------------
// The displaced break surface in breaker-local space: a plane sheet spanning
// the footprint exactly (the footprint IS the cut region), or a closed UV
// sphere. `ampScale` folds in strength * Edgy breakScale * Global Scale.
BreakSurface BuildBreakSurface(const BreakerSpec& s, Float ampScale)
{
	BreakSurface bs;
	const Float ns = s.noiseScale;
	const Int64 sd = (Int64)s.seed;

	if (s.mode == BREAKER_MODE_SPHERE)
	{
		const Float L = 2.0 * s.radius;
		Int32 nSeg = (Int32)(128.0 * s.resolution);
		if (nSeg < 32) nSeg = 32;
		if (nSeg > 512) nSeg = 512;
		const Int32 rings = MaxI(2, nSeg / 2);
		const Int32 nMid = rings - 1;   // middle rings, excluding the two poles

		auto vecAt = [](Float theta, Float phi) -> EVec
		{
			return EVec(std::sin(theta) * std::cos(phi), std::cos(theta), std::sin(theta) * std::sin(phi));
		};
		auto radiusAt = [&](const EVec& dir) -> Float
		{
			const EVec p = dir * s.radius;
			const Float turb  = BrTurbulence3(p, 0.18 * L * ns, sd, 3)    * s.turbH;
			const Float macro = ((BrValueNoise3(p, 0.50 * L * ns, sd + 50) - 0.5) * 2.0) * s.macroH;
			const Float rough = BrFbm3(p, 0.08 * L * ns, sd + 100, 4)     * s.fineH;
			return s.radius * (1.0 + (macro + turb + rough) * ampScale);
		};

		bs.pts.resize((size_t)(2 + nMid * nSeg));
		const EVec north = vecAt(0.0, 0.0);
		bs.pts[0] = north * radiusAt(north);
		for (Int32 r = 1; r <= nMid; r++)
		{
			const Float theta = m::kPi * (Float)r / (Float)rings;
			for (Int32 si = 0; si < nSeg; si++)
			{
				const Float phi = 2.0 * m::kPi * (Float)si / (Float)nSeg;
				const EVec dir = vecAt(theta, phi);
				bs.pts[(size_t)(1 + (r - 1) * nSeg + si)] = dir * radiusAt(dir);
			}
		}
		const Int32 southIdx = 1 + nMid * nSeg;
		const EVec south = vecAt(m::kPi, 0.0);
		bs.pts[(size_t)southIdx] = south * radiusAt(south);

		// ring(r, si): vertex index of middle ring r (1..nMid) at segment si,
		// si wrapping mod nSeg - the one place this indexing is written down.
		auto ring = [&](Int32 r, Int32 si) { return 1 + (r - 1) * nSeg + (si % nSeg); };

		const Int32 bandTris = nMid >= 2 ? (nMid - 1) * nSeg * 2 : 0;
		bs.tris.reserve((size_t)(2 * nSeg + bandTris) * 3);
		for (Int32 si = 0; si < nSeg; si++)   // north cap fan, outward normal
		{
			bs.tris.push_back(0);
			bs.tris.push_back(ring(1, si + 1));
			bs.tris.push_back(ring(1, si));
		}
		for (Int32 r = 1; r < nMid; r++)      // mid bands, outward normal
		{
			for (Int32 si = 0; si < nSeg; si++)
			{
				const Int32 a = ring(r, si), b = ring(r, si + 1);
				const Int32 c = ring(r + 1, si), d = ring(r + 1, si + 1);
				bs.tris.push_back(a); bs.tris.push_back(b); bs.tris.push_back(d);
				bs.tris.push_back(a); bs.tris.push_back(d); bs.tris.push_back(c);
			}
		}
		for (Int32 si = 0; si < nSeg; si++)   // south cap fan, outward normal
		{
			bs.tris.push_back(southIdx);
			bs.tris.push_back(ring(nMid, si));
			bs.tris.push_back(ring(nMid, si + 1));
		}
		return bs;
	}

	// Plane: wavelengths macro 0.50*L, turb 0.18*L, fine 0.08*L, rim 0.28*L;
	// rim band width 0.15*L. Heights are fractions of L, times ampScale.
	const Float L = FMax(s.length, s.width);
	auto height = [&](Float x, Float z) -> Float
	{
		const Float turb  = BrTurbulence(x, z, 0.18 * L * ns, sd, 3)      * s.turbH  * L;
		const Float macro = ((BrValueNoise(x, z, 0.50 * L * ns, sd + 50) - 0.5) * 2.0) * s.macroH * L;
		const Float rough = BrFbm(x, z, 0.08 * L * ns, sd + 100, 4)       * s.fineH * L;
		const Float distIn = FMin(s.length * 0.5 - Abs(x), s.width * 0.5 - Abs(z));
		const Float t = Clamp01(distIn / (0.15 * L));
		const Float wgt = 1.0 - t * t * (3.0 - 2.0 * t);
		const Float rim = ((BrValueNoise(x, z, 0.28 * L * s.rimScale, sd + 200) - 0.5) * 2.0)
						  * s.rimAmp * L * wgt;
		return (macro + turb + rough + rim) * ampScale;
	};

	Int32 nx, nz;
	PlaneGridDims(s, nx, nz);
	const Int32 n1x = nx + 1, n1z = nz + 1;
	auto vid = [n1z](Int32 i, Int32 j) { return i * n1z + j; };

	// The sheet spans the footprint exactly - the footprint IS the cut region.
	bs.pts.resize((size_t)n1x * (size_t)n1z);
	for (Int32 i = 0; i < n1x; i++)
	{
		const Float x = -s.length * 0.5 + s.length * (Float)i / (Float)nx;
		for (Int32 j = 0; j < n1z; j++)
		{
			const Float z = -s.width * 0.5 + s.width * (Float)j / (Float)nz;
			bs.pts[(size_t)vid(i, j)] = EVec(x, height(x, z), z);
		}
	}
	bs.tris.reserve((size_t)nx * (size_t)nz * 6);
	for (Int32 i = 0; i < nx; i++)
	{
		for (Int32 j = 0; j < nz; j++)
		{
			const Int32 a = vid(i, j), b = vid(i + 1, j), c = vid(i, j + 1), d = vid(i + 1, j + 1);
			bs.tris.push_back(a); bs.tris.push_back(b); bs.tris.push_back(c);   // sheet, faces -Y
			bs.tris.push_back(b); bs.tris.push_back(d); bs.tris.push_back(c);
		}
	}
	return bs;
}

// Triangle soup in breaker-local space -> Manifold in GENERATOR space. An
// empty or degenerate soup comes back as an empty Manifold, which every
// caller already treats as "this breaker produced no cutter".
// `place` rather than s.rel: Custom mode builds its solid in LOCAL space (the
// noise is evaluated where the shape was modelled) and applies rel only after
// the refine and warp, so it passes the identity here.
static m::Manifold LocalToManifold(const EMat& place,
	const std::vector<EVec>& verts, const std::vector<Int32>& tris)
{
	m::MeshGL mesh;
	mesh.numProp = 3;
	mesh.vertProperties.resize(verts.size() * 3);
	for (size_t i = 0; i < verts.size(); i++)
	{
		const EVec gp = MulPoint(place, verts[i]);   // breaker-local -> generator space
		mesh.vertProperties[i * 3 + 0] = (float)gp.x;
		mesh.vertProperties[i * 3 + 1] = (float)gp.y;
		mesh.vertProperties[i * 3 + 2] = (float)gp.z;
	}
	mesh.triVerts.resize(tris.size());
	for (size_t i = 0; i < tris.size(); i++)
		mesh.triVerts[i] = (uint32_t)tris[i];

	const m::Manifold result(mesh);
	return result.NumTri() == 0 ? m::Manifold() : result;
}

// --- CloseSheet ---------------------------------------------------------------
// Close a displaced PLANE sheet into a watertight half-space solid in generator
// space: a flat cap on the `capAbove` side, high enough to clear the child
// bounds, plus four skirt walls fanned from the sheet boundary to that cap's
// corners.
// It takes `capAbove` instead of reading s.flip: Strip mode asks the same code
// for BOTH sides, one sheet each; Plane passes !s.flip.
static m::Manifold CloseSheet(const BreakSurface& sheet, const BreakerSpec& s,
	Bool capAbove, const EVec& bbMin, const EVec& bbMax)
{
	Int32 nx, nz;
	PlaneGridDims(s, nx, nz);
	const Int32 n1z = nz + 1;
	auto vid = [n1z](Int32 i, Int32 j) { return i * n1z + j; };

	const Float L = FMax(s.length, s.width);
	// InverseAffine (edgy_types.h) mirrors the SDK's own `~Matrix` term by term.
	// capY below lands straight in the emitted mesh's vertex positions, so that
	// transcription must stay line-by-line, not merely mathematically equivalent.
	const EMat inv = InverseAffine(s.rel);
	Float minLocalY = std::numeric_limits<Float>::max();
	Float maxLocalY = std::numeric_limits<Float>::lowest();
	for (int c = 0; c < 8; c++)
	{
		const EVec corner((c & 1) ? bbMax.x : bbMin.x,
							 (c & 2) ? bbMax.y : bbMin.y,
							 (c & 4) ? bbMax.z : bbMin.z);
		const Float ly = MulPoint(inv, corner).y;
		minLocalY = FMin(minLocalY, ly);
		maxLocalY = FMax(maxLocalY, ly);
	}
	Float sheetMinY = std::numeric_limits<Float>::max();
	Float sheetMaxY = std::numeric_limits<Float>::lowest();
	for (const EVec& p : sheet.pts)
	{
		sheetMinY = FMin(sheetMinY, p.y);
		sheetMaxY = FMax(sheetMaxY, p.y);
	}
	Float capY;
	if (!capAbove)
	{
		// mirror of the block below: cap on the MIN side, so the closed
		// solid covers the -Y side of the sheet instead of +Y
		capY = minLocalY - 0.1 * L;
		if (capY > sheetMinY)
			capY = sheetMinY - 0.1 * L;   // degenerate (bounds do not clear the sheet) but valid
	}
	else
	{
		capY = maxLocalY + 0.1 * L;
		if (capY < sheetMaxY)
			capY = sheetMaxY + 0.1 * L;   // degenerate (bounds do not clear the sheet) but valid
	}

	// The cap and its 4 skirt walls are each perfectly planar - the cap at
	// constant Y=capY, each wall at constant X or Z - so their contribution
	// to the closed solid's volume is exactly determined by their outer
	// boundary, regardless of how finely the interior is tessellated; only
	// the noisy sheet needs per-vertex resolution. So the cap needs only
	// its 4 corners and each skirt wall is a fan from one shared corner to
	// the sheet boundary: a triangle fan's signed area/volume sum is
	// independent of the fan point - the same identity the shoelace formula
	// relies on - so this is a retriangulation of the same planar regions,
	// O(n) instead of O(n^2). One geometric trade-off: the i-th fan triangle
	// (counting from the shared corner) has a minimum altitude of roughly
	// clearance/i, clearance being capY's margin above the sheet - so the far
	// end of a wall reaches Manifold's epsilon at a clearance about nx times
	// larger than a per-vertex ladder would need. Only reachable via the
	// degenerate fallback branches above, when `maxLocalY + 0.1*L` lands
	// within ~5e-5*L of `sheetMaxY`.
	const Int32 V = (Int32)sheet.pts.size();
	const Int32 idx00 = vid(0, 0), idxN0 = vid(nx, 0), idx0N = vid(0, nz), idxNN = vid(nx, nz);
	const Int32 cap00 = V + 0, capN0 = V + 1, cap0N = V + 2, capNN = V + 3;
	std::vector<EVec> verts = sheet.pts;
	verts.reserve((size_t)V + 4);
	verts.push_back(EVec(sheet.pts[(size_t)idx00].x, capY, sheet.pts[(size_t)idx00].z));
	verts.push_back(EVec(sheet.pts[(size_t)idxN0].x, capY, sheet.pts[(size_t)idxN0].z));
	verts.push_back(EVec(sheet.pts[(size_t)idx0N].x, capY, sheet.pts[(size_t)idx0N].z));
	verts.push_back(EVec(sheet.pts[(size_t)idxNN].x, capY, sheet.pts[(size_t)idxNN].z));

	std::vector<Int32> tris = sheet.tris;   // sheet faces -Y, built by BuildBreakSurface
	const Int32 skirtTris = 2 * (nx + nz) + 4;   // (n+1) triangles per wall, 4 walls
	tris.reserve(tris.size() + (size_t)(2 + skirtTris) * 3);
	tris.push_back(cap00); tris.push_back(cap0N); tris.push_back(capN0);   // cap, faces +Y
	tris.push_back(capN0); tris.push_back(cap0N); tris.push_back(capNN);

	for (Int32 i = 0; i < nx; i++)   // z=-half / z=+half walls, fan from the i=0 corner
	{
		const Int32 a = vid(i, 0), b = vid(i + 1, 0);
		tris.push_back(cap00); tris.push_back(b); tris.push_back(a);              // z=-half, faces -Z
		const Int32 c = vid(i, nz), d = vid(i + 1, nz);
		tris.push_back(cap0N); tris.push_back(c); tris.push_back(d);              // z=+half, faces +Z
	}
	tris.push_back(cap00); tris.push_back(capN0); tris.push_back(vid(nx, 0));     // z=-half closing
	tris.push_back(cap0N); tris.push_back(vid(nx, nz)); tris.push_back(capNN);    // z=+half closing

	for (Int32 j = 0; j < nz; j++)   // x=-half / x=+half walls, fan from the j=0 corner
	{
		const Int32 a = vid(0, j), b = vid(0, j + 1);
		tris.push_back(cap00); tris.push_back(a); tris.push_back(b);              // x=-half, faces -X
		const Int32 c = vid(nx, j), d = vid(nx, j + 1);
		tris.push_back(capN0); tris.push_back(d); tris.push_back(c);              // x=+half, faces +X
	}
	tris.push_back(cap00); tris.push_back(vid(0, nz)); tris.push_back(cap0N);     // x=-half closing
	tris.push_back(capN0); tris.push_back(capNN); tris.push_back(vid(nx, nz));    // x=+half closing

	// Cap below: the sheet/cap/skirt triangle formulas above are unchanged and
	// Y-position-independent (the cap's winding only depends on X/Z
	// differences, the skirt's on the sheet-to-cap direction) - so with the cap
	// on the other side, every one of those faces' normals points INTO the
	// solid instead of out of it. Reversing every triangle's winding here
	// restores a consistently outward-oriented closed solid, the mirror image
	// of the cap-above one.
	if (!capAbove)
	{
		for (size_t i = 0; i < tris.size(); i += 3)
			std::swap(tris[i + 1], tris[i + 2]);
	}
	return LocalToManifold(s.rel, verts, tris);
}

// --- Custom shape ------------------------------------------------------------
// The Sphere field, verbatim (see radiusAt above): the same three octave stacks
// over the same 3D value noise, all three heights fractions of L. Sphere
// applies the scalar RADIALLY; a custom shape has no radial direction, so it is
// applied as a VECTOR displacement - the same field at three seed salts, one
// per axis.
// ponytail: vector warp, swap for normal displacement if the isotropic wobble
// reads wrong. Normals would need a GetMeshGL round trip after the refine to
// accumulate face normals per vertex, because Manifold::Warp hands the lambda a
// position and nothing else - twenty lines against four, which is why this is
// the first cut and not the second.
static Float CustomNoise(const EVec& p, const BreakerSpec& s, Float L,
	Float ampScale, Int64 salt)
{
	const Float ns = s.noiseScale;
	const Int64 sd = (Int64)s.seed + salt;
	const Float turb  = BrTurbulence3(p, 0.18 * L * ns, sd, 3)                   * s.turbH  * L;
	const Float macro = ((BrValueNoise3(p, 0.50 * L * ns, sd + 50) - 0.5) * 2.0) * s.macroH * L;
	const Float rough = BrFbm3(p, 0.08 * L * ns, sd + 100, 4)                    * s.fineH  * L;
	return (macro + turb + rough) * ampScale;
}

// Cells across the reference size. 50 rather than Plane's 128 because a closed
// solid has roughly six faces' worth of area against a sheet's one: a cube at
// L/50 lands near 30k triangles, which is where a Plane sheet sits at
// resolution 1 (~32k). The clamp mirrors Plane's 32..512 cell clamp and bounds
// the triangle count by construction.
static Float CustomRefineLength(const BreakerSpec& s, Float L)
{
	Int32 cells = (Int32)(50.0 * s.resolution);
	if (cells < 16)  cells = 16;
	if (cells > 256) cells = 256;
	return L / (Float)cells;
}

// The refined, warped solid in BREAKER-LOCAL space - everything about the
// cutter except where it sits. Split from the placement so a drag can reuse
// it: see EdgyDamageCache::breakLocal.
m::Manifold BuildCustomLocal(const BreakerSpec& s, Float ampScale)
{
	if (!s.custom || s.custom->tris.empty() || s.custom->size <= 0.0)
		return m::Manifold();
	const Float L = s.custom->size;
	// LOCAL space: the noise is evaluated where the shape was modelled, which
	// is what makes the result position independent in the first place.
	m::Manifold solid = LocalToManifold(EMat(m::la::identity), s.custom->pts, s.custom->tris);
	if (solid.NumTri() == 0)
		return m::Manifold();
	solid = solid.RefineToLength((double)CustomRefineLength(s, L));
	solid = solid.Warp([&s, L, ampScale](m::vec3& v)
	{
		const EVec p = v;   // sample all three axes at the SAME undisplaced position
		v.x += (double)CustomNoise(p, s, L, ampScale, 0);
		v.y += (double)CustomNoise(p, s, L, ampScale, 300);
		v.z += (double)CustomNoise(p, s, L, ampScale, 400);
	});
	return solid;
}

// Breaker-local -> generator space.
m::Manifold PlaceCustom(const m::Manifold& local, const EMat& rel)
{
	if (local.NumTri() == 0)
		return m::Manifold();
	return local.Transform(rel);
}

m::Manifold BuildCustomCutter(const BreakerSpec& s, Float ampScale)
{
	return PlaceCustom(BuildCustomLocal(s, ampScale), s.rel);
}

// The same geometry in LOCAL space, for the breaker's own preview: what
// actually cuts, rather than the raw child.
BreakSurface BuildCustomSurface(const BreakerSpec& s, Float ampScale)
{
	BreakSurface bs;
	BreakerSpec local = s;
	local.rel = EMat(m::la::identity);
	const m::Manifold solid = BuildCustomCutter(local, ampScale);
	if (solid.NumTri() == 0)
		return bs;
	const m::MeshGL mesh = solid.GetMeshGL();
	bs.pts.resize(mesh.NumVert());
	for (size_t i = 0; i < bs.pts.size(); i++)
		bs.pts[i] = EVec(mesh.vertProperties[i * mesh.numProp + 0],
			mesh.vertProperties[i * mesh.numProp + 1],
			mesh.vertProperties[i * mesh.numProp + 2]);
	bs.tris.assign(mesh.triVerts.begin(), mesh.triVerts.end());
	return bs;
}

// --- BuildBreakCutter ---------------------------------------------------------
// The cutter solid a linked Breaker subtracts, in generator space.
// Sphere is already closed; Plane closes its one sheet on the side Invert
// selects; Strip builds TWO sheets and combines them (see below).
// Strip mode's two faces from ONE set of controls: the second is the same
// noise field at another salt (+1000 clears every offset BuildBreakSurface
// derives from the seed - sd, sd+50, sd+100, sd+200, plus up to +3 per
// octave), shifted +-Thickness/2 so the slab is centred on the gizmo. The cut
// closes them (BuildBreakCutter), the breaker's preview shows them raw.
void BuildStripSheets(const BreakerSpec& s, Float ampScale, BreakSurface& top, BreakSurface& bot)
{
	const Float half = 0.5 * s.thickness;
	top = BuildBreakSurface(s, ampScale);
	for (EVec& p : top.pts)
		p.y += half;
	BreakerSpec s2 = s;
	s2.seed = s.seed + 1000;
	bot = BuildBreakSurface(s2, ampScale);
	for (EVec& p : bot.pts)
		p.y -= half;
}

m::Manifold BuildBreakCutter(const BreakerSpec& s, Float ampScale,
	const EVec& bbMin, const EVec& bbMax)
{
	// Custom is resolved by ResolveBreakSolids (edgy_core.cpp) before this is
	// ever called - its own PlaceCustom/BuildCustomLocal path never reaches
	// here, so this function's caller never passes s.mode == BREAKER_MODE_CUSTOM.
	if (s.mode == BREAKER_MODE_SPHERE)
	{
		const BreakSurface sheet = BuildBreakSurface(s, ampScale);
		return LocalToManifold(s.rel, sheet.pts, sheet.tris);
	}
	if (s.mode == BREAKER_MODE_STRIP)
	{
		BreakSurface top, bot;
		BuildStripSheets(s, ampScale, top, bot);
		// Not inverted: cap ABOVE the top face and BELOW the bottom one, so the
		// union is everything outside the slab and the slab survives.
		// Inverted: the caps swap sides and the intersection IS the slab, which
		// is what cuts a chunk clean out.
		// Where the two faces cross - a thin strip under strong noise - the
		// union severs the strip and the intersection pinches the chunk shut.
		// Both fall out of the same expression and both are the intended look.
		const m::Manifold a = CloseSheet(top, s, !s.flip, bbMin, bbMax);
		const m::Manifold b = CloseSheet(bot, s, s.flip, bbMin, bbMax);
		return s.flip ? (a ^ b) : (a + b);
	}
	const BreakSurface sheet = BuildBreakSurface(s, ampScale);
	return CloseSheet(sheet, s, !s.flip, bbMin, bbMax);
}

} // namespace edgy

EDGY_NS_MACRO_END
