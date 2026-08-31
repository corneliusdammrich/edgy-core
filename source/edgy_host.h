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

// Host service shims: everything the core (edgy_core.cpp/edgy_fracture.cpp)
// calls INTO the host for - rebuild status/progress, diagnostic logging, the
// damage-mask query surface, and a parallel-for primitive - collected in one
// host-neutral header so the core never names a C4D SDK symbol for any of it.
// C4D wires these in edgy_plugin.cpp/edgy_adapter.h; a future Blender host
// wires the same struct/interface differently.
//
// Host-neutral: no c4d.h include, ever. Included by edgy_core.h ahead of
// c4d.h, same ordering reason as edgy_types.h (windows.h's min/max macros
// break Manifold's headers if c4d.h lands first) - this header pulls in
// edgy_types.h for EVec, so it inherits that constraint.
#pragma once

#include "edgy_types.h"   // EVec

#include <cstdint>
#include <functional>
#include <tbb/parallel_for.h>

// Everything the core needs FROM the host. All members are optional -
// std::function's own empty state is the "null" - callers check before
// invoking (see HostStatus/HostLog in edgy_internal.h), so an unset member
// is a silent no-op rather than a std::bad_function_call.
struct EdgyHost
{
	std::function<void(const char*)> statusText;
	std::function<void(int)>         statusBar;    // 0..100
	std::function<void(const char*)> log;
};

// Field weighting as the host provides it (C4D: Fields; Blender later:
// vertex groups). Signatures mirror FieldMask (edgy_field.h) exactly, with
// Vector -> EVec: every call site already holds an EVec at the point it calls
// in, so the one place that still needs a C4D Vector - FieldMask::Weight's
// FieldInput - converts internally.
// Active()==false must behave exactly like a null IFieldMask*: every
// accessor below returns neutral (weight 1.0, keep everything, scale 1.0)
// without touching anything host-specific - callers may therefore hold a
// mask unconditionally, same contract FieldMask already documents.
struct IFieldMask
{
	// Rule-of-five, spelled out: MSVC's C5267 flags the implicit copy
	// constructor as deprecated once a class has a user-provided destructor
	// (even a defaulted virtual one), and FieldMask (edgy_field.h) genuinely
	// needs to stay copyable - PrepareFieldMask returns one BY VALUE. Defaulting
	// all five explicitly keeps that copy legal and silences the warning
	// instead of accidentally deleting it.
	virtual ~IFieldMask() = default;
	IFieldMask() = default;
	IFieldMask(const IFieldMask&) = default;
	IFieldMask& operator=(const IFieldMask&) = default;
	IFieldMask(IFieldMask&&) = default;
	IFieldMask& operator=(IFieldMask&&) = default;

	virtual bool   Active() const = 0;
	// The weight at `p`, in [0,1]; 1.0 on any failure (a field that cannot be
	// read must leave the damage alone, never erase it). This is the ONE
	// host-specific piece: C4D samples a world-space Field, the Python module
	// a per-input-point vertex weight through a closest-point BVH.
	virtual double Weight(const EVec& p) const = 0;
	// Mask Amount / Mask Size, each already clamped to [0,1] by the host.
	virtual double Amount() const = 0;
	virtual double Size() const = 0;

	// The keep / shrink / fade arithmetic lives HERE, once. Deterministic
	// keep/drop consumes NO RNG: a draw would either move every existing layout
	// (if taken unconditionally) or reshuffle the mesh the moment a field is
	// linked (if taken conditionally), and the feature's central promise is that
	// a mask removes and shrinks elements without relocating any. The *W
	// overloads take a weight already sampled at this position, so a call site
	// that needs both Keep and SizeScale samples the field once instead of
	// twice.
	bool KeepW(double w, int32_t index, int32_t stream) const
	{
		if (!Active() || Amount() <= 0.0)
			return true;
		// threshold 1.0 at strength 0 keeps everything, w at strength 1
		const double thr = 1.0 - Amount() * (1.0 - w);
		return MaskHashUnit(index, stream) <= thr;
	}
	// Multiplier for an element's size and depth. Apply BEFORE the minExtent
	// floor, exactly like the per-module Scale multipliers.
	double SizeScaleW(double w) const
	{
		if (!Active() || Size() <= 0.0)
			return 1.0;
		return 1.0 - Size() * (1.0 - w);
	}
	// The weight only when some strength would read it - a mask with both
	// strengths at zero must cost no sample at all.
	double WeightIfUsed(const EVec& p) const
	{
		return (Active() && (Amount() > 0.0 || Size() > 0.0)) ? Weight(p) : 1.0;
	}
	bool Keep(const EVec& p, int32_t index, int32_t stream) const
	{
		if (!Active() || Amount() <= 0.0)
			return true;
		return KeepW(Weight(p), index, stream);
	}
	double SizeScale(const EVec& p) const
	{
		if (!Active() || Size() <= 0.0)
			return 1.0;
		return SizeScaleW(Weight(p));
	}
	// Continuous fade, for structures that cannot be gated element by element
	// (the buildup bead is one polyline, a crack network is a connected
	// partition). The STRONGER of the two strengths wins, so Mask Amount
	// alone still makes them vanish where the field reads zero.
	double FadeScale(const EVec& p) const
	{
		if (!Active())
			return 1.0;
		const double s = Amount() > Size() ? Amount() : Size();
		if (s <= 0.0)
			return 1.0;
		return 1.0 - s * (1.0 - Weight(p));
	}

	// FNV-1a over two 32-bit words, mapped into [0,1) via the top 53 bits (a
	// double mantissa's width). This is the comparator the keep/drop test uses
	// INSTEAD of an RNG draw, and its being identical on both hosts is what
	// makes their keep/drop decisions agree. Never touch the constants: every
	// mask golden on both hosts hangs on them.
	static double MaskHashUnit(int32_t index, int32_t stream)
	{
		uint64_t h = 1469598103934665603ULL;
		const uint32_t words[2] = { (uint32_t)index, (uint32_t)stream };
		for (int w = 0; w < 2; ++w)
		{
			for (int i = 0; i < 4; ++i)
			{
				h ^= (uint64_t)((words[w] >> (i * 8)) & 0xFF);
				h *= 1099511628211ULL;
			}
		}
		return (double)(h >> 11) / (double)(1ULL << 53);
	}
};

// tbb::parallel_for directly, not maxon::ParallelFor: Manifold already links
// oneTBB statically (MANIFOLD_USE_BUILTIN_TBB, see projectdefinition.txt), so
// this is a new include path, not a new dependency - pointed at the same
// fetched tbb-src tree Manifold's own CMake build pulls its TBB headers from
// (cpp/manifold/build/_deps/tbb-src/include, added to
// AdditionalIncludeDirectories in projectdefinition.txt).
template <typename F>
inline void EdgyParallelFor(int64_t from, int64_t to, F&& fn)
{
	tbb::parallel_for(from, to, [&](int64_t i) { fn(i); });
}
