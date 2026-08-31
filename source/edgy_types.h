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

// Host-neutral mesh element types - deliberately minimal and C4D-free.
//
// Must include the FULL manifold/manifold.h, not the narrower
// manifold/common.h: on the edgy_plugin.cpp translation unit common.h alone
// produces MSVC C3668/C3861 errors deep in <stdexcept>/<system_error>
// (_Doraise override mismatch, _RAISE undefined), the STL-vs-exception-settings
// conflict this codebase already has one entry for (see build_edgy.ps1's
// SelfTest note on std::execution::par). Something the full header pulls in
// settles that state before c4d.h gets to it. The price is that a consumer
// (edgy_plugin.cpp, edgy_breaker.cpp) compiles all of Manifold to store an
// EVec.
//
// Included by both edgy_core.h and edgy_internal.h, ahead of c4d.h in both -
// the established manifold-before-c4d.h ordering (windows.h's min/max macros
// break Manifold's headers if c4d.h lands first). No cinema-namespace wrap:
// c4d.h has not been included yet at this point (that is the whole reason
// this header exists), so API_VERSION is not defined and the wrap cannot be
// decided here. Declaring these at global/manifold scope is not a problem -
// code inside `namespace cinema { ... }` (2025+ SDKs) already reaches `m::`
// itself the same way, via ordinary enclosing-namespace lookup.
#pragma once

#include "manifold/manifold.h"

#include <cmath>

namespace m = manifold;

// EdgyPoly mirrors CPolygon's layout on purpose: a triangle is stored
// (a,b,c,c) and carries its edges on sides 0,1,3 - the edge-order contract
// rides on this shape.
struct EdgyPoly { int32_t a, b, c, d; };
using EVec = m::vec3;      // double-precision, same as C4D Vector
using EMat = m::mat3x4;    // rotation+translation, replaces C4D Matrix

// Read-only triangle-mesh view, the core's input currency at the host seam.
// Callers still hold C4D `Vector*`/`CPolygon*` today; EVec is layout-identical
// to C4D Vector and EdgyPoly to CPolygon, but at every current call site the
// caller already has (or cheaply builds) real EVec/EdgyPoly buffers for its own
// host-neutral detection/placement passes, so this stays a plain view over
// already-converted arrays - no cast needed.
// A polygon here can still be a quad (c != d), same as CPolygon; consumers
// that need pure triangles (FrBuildTriMesh, EdgyBVH::Build) split it into
// (a,b,c) and, if c != d, (a,c,d).
// Lives here rather than in edgy_internal.h so host-neutral consumers
// (edgy_bvh.h) can take it without pulling in c4d.h.
struct MeshView {
	const EVec*     pts;    int32_t npts;
	const EdgyPoly* polys;  int32_t npolys;
};

// --- EMat arithmetic (host-neutral) ------------------------------------------

// Transform a point. Summed offset-first, left to right, exactly as C4D's
// Matrix::operator*(Vector) does it (off + v1*x + v2*y + v3*z) - FP addition is
// not associative, so the ORDER has to match, not just the operands.
inline EVec MulPoint(const EMat& m, const EVec& p)
{
	return m[3] + m[0] * p.x + m[1] * p.y + m[2] * p.z;
}

// General affine inverse, a LINE-BY-LINE transcription of the C4D SDK's own
// `Mat3::operator ~` (maxon/matrix.h; identical in the 2024, 2025 and 2026
// SDKs), down to the operand order inside every cofactor and to reciprocating
// the determinant once and multiplying. That is the whole point of it: this
// replaces a round trip through the real C4D operator (`~M4(rel)`), and the
// results land straight in emitted vertex positions, so a differently-ordered
// but equally valid inverse would move the break geometry by a few ULP and
// take the position checksums with it. Mirror, do not "clean up".
// A singular matrix yields the identity, same as the SDK.
inline EMat InverseAffine(const EMat& m)
{
	const EVec& v1 = m[0];
	const EVec& v2 = m[1];
	const EVec& v3 = m[2];
	const EVec& off = m[3];
	double det = v1.x * (v2.y * v3.z - v3.y * v2.z) + v2.x * (v3.y * v1.z - v1.y * v3.z)
		+ v3.x * (v1.y * v2.z - v2.y * v1.z);
	if (det == 0.0)
		return EMat(m::la::identity);
	det = 1.0 / det;
	// SDK order: Mat3(off, v1, v2, v3) - the translation comes FIRST there, so
	// its three components are the first block below even though EMat stores it
	// last.
	const EVec nOff((v2.x * (off.y * v3.z - v3.y * off.z) +
					 v3.x * (off.z * v2.y - off.y * v2.z) +
					 off.x * (v3.y * v2.z - v2.y * v3.z)) * det,
					(v3.x * (off.y * v1.z - v1.y * off.z) +
					 off.x * (v1.y * v3.z - v3.y * v1.z) +
					 v1.x * (v3.y * off.z - off.y * v3.z)) * det,
					(off.x * (v2.y * v1.z - v1.y * v2.z) +
					 v1.x * (v2.z * off.y - v2.y * off.z) +
					 v2.x * (off.z * v1.y - off.y * v1.z)) * det);
	const EVec n1((v2.y * v3.z - v3.y * v2.z) * det,
				  (v3.y * v1.z - v1.y * v3.z) * det,
				  (v1.y * v2.z - v2.y * v1.z) * det);
	const EVec n2((v2.z * v3.x - v3.z * v2.x) * det,
				  (v3.z * v1.x - v1.z * v3.x) * det,
				  (v1.z * v2.x - v2.z * v1.x) * det);
	const EVec n3((v2.x * v3.y - v3.x * v2.y) * det,
				  (v3.x * v1.y - v1.x * v3.y) * det,
				  (v1.x * v2.y - v2.x * v1.y) * det);
	return EMat(n1, n2, n3, nOff);
}

// Field-by-field EMat equality (SameBreaker precedent: BreakerSpec mixes
// types and has padding, so memcmp is out) - avoids relying on whatever
// operator== linalg.h's mat<> template resolves to (component-wise, not a
// single bool).
inline bool SameEVec(const EVec& a, const EVec& b)
{
	return a.x == b.x && a.y == b.y && a.z == b.z;
}

inline bool SameEMat(const EMat& a, const EMat& b)
{
	for (int c = 0; c < 4; c++)
		for (int r = 0; r < 3; r++)
			if (a[c][r] != b[c][r])
				return false;
	return true;
}

// --- relative-matrix drift ---------------------------------------------------
// Two objects under one ANIMATED parent have a mathematically CONSTANT relative
// matrix: `Edgy^-1 * Breaker` cancels the parent's rotation exactly. In floating
// point it does not cancel. Measured on a rotating assembly (2026-08-22, C4D
// 2024): 3 of 12 components move by 1-9 ULP from frame to frame, and a
// component crossing zero flips sign outright - -0.0 and 0.0 are equal as
// numbers and a DIFFERENT bit pattern to a hash.
//
// That matters because Edgy folds such matrices into the fingerprint that
// decides "has anything changed". The drift alone therefore forced a full
// rebuild in EVERY frame of an animation while nothing actually moved, and -
// far worse - the viewport and the renderer form these products along slightly
// different paths, so the two disagreed about the RESULT. A MoGraph Cloner
// resampling that result places its clones somewhere else entirely, which is
// how this became visible at all: up to 42582 of 101798 clones displaced
// between viewport and picture viewer, up to 209 cm apart on a 200 cm object.
//
// Snapping to a grid many orders of magnitude coarser than the drift, and far
// finer than anything anyone can see, makes the cancellation exact again.
// Apply to the VALUE, not just to what gets hashed: a matrix that only hashed
// stably would still cut the geometry a few ULP differently.
constexpr double EDGY_SNAP_AXIS   = 1e-9;   // direction cosines, |component| <= 1
constexpr double EDGY_SNAP_LENGTH = 1e-6;   // scene units (cm) - a hundredth of a nanometre

inline double SnapTo(double v, double q)
{
	const double r = std::floor(v / q + 0.5) * q;
	// normalise -0.0, which compares EQUAL to 0.0 and hashes DIFFERENTLY
	return r == 0.0 ? 0.0 : r;
}

// A position/offset in scene units.
inline EVec SnapLength(const EVec& v)
{
	return EVec(SnapTo(v.x, EDGY_SNAP_LENGTH),
		SnapTo(v.y, EDGY_SNAP_LENGTH),
		SnapTo(v.z, EDGY_SNAP_LENGTH));
}

// Axes on the finer grid, the offset on the length grid: the two carry
// different units and a shared step would be wrong for one of them.
inline EMat SnapRel(const EMat& m)
{
	auto axis = [](const EVec& v) {
		return EVec(SnapTo(v.x, EDGY_SNAP_AXIS),
			SnapTo(v.y, EDGY_SNAP_AXIS),
			SnapTo(v.z, EDGY_SNAP_AXIS));
	};
	return EMat(axis(m[0]), axis(m[1]), axis(m[2]), SnapLength(m[3]));
}
