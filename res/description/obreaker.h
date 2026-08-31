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

#ifndef OBREAKER_H__
#define OBREAKER_H__

// The breaker's own plugin id (the "Edgy Breaker" object). Both edgy_breaker.cpp
// (which registers it) and edgy_plugin.cpp (the EDGY_BREAK_LIST type filter)
// include this header, so a single #define here replaces the two copies those
// files used to carry. #define, not a typed constant: edgy_plugin.cpp includes
// this before its `namespace cinema` wrap begins, where Int32 (the SDK scalar,
// wrapped in that namespace on 2025+) is not yet a valid type - a macro needs
// no type and reads correctly on both sides of the wrap. The `.res` copy
// (oedgy.res's EDGY_BREAK_LIST ACCEPT block) has to stay a raw literal - .res
// is not C++ and cannot see this macro.
#define PLUGIN_ID_BREAKER 1069670

enum
{
  BREAKER_MODE           = 1000,
  BREAKER_SEED           = 1001,
  BREAKER_LENGTH         = 1002,
  BREAKER_WIDTH          = 1003,
  BREAKER_RADIUS         = 1004,
  BREAKER_RESOLUTION     = 1005,
  BREAKER_STRENGTH       = 1006,
  BREAKER_MACRO_H        = 1007,
  BREAKER_TURB_H         = 1008,
  BREAKER_FINE_H         = 1009,
  BREAKER_NOISE_SCALE    = 1010,
  BREAKER_RIM_AMP        = 1011,
  BREAKER_RIM_SCALE      = 1012,
  BREAKER_FLIP           = 1013,
  BREAKER_SHOW_SURFACE   = 1014,
  BREAKER_GIZMO          = 1015,
  BREAKER_GIZMO_WIDTH    = 1016,
  // Plane gizmo styling (2026-08-09): rounded footprint corners and a hatch
  // fill, so a breaker reads as a surface rather than as an outline. Display
  // only, like every other View parameter - Edgy reads BREAKER_MODE..
  // BREAKER_RIM_SCALE and nothing past them.
  BREAKER_GIZMO_ROUND    = 1017,
  BREAKER_HATCH          = 1018,
  BREAKER_HATCH_COLOR    = 1019,
  BREAKER_HATCH_WIDTH    = 1020,
  // Strip mode (spec 2026-08-09): the distance between the two break faces.
  // A MEAN, not a guarantee - the two faces carry independent noise, so the
  // gap varies and can close entirely on a thin strip.
  BREAKER_THICKNESS      = 1021,
  // One Manual button per AM tab, same mechanics as the Edgy object's
  // (edgy_manual.h). These ids are KEYS in edgy_manual_host.py's ONE
  // EDGY_MANUAL map, which both objects' buttons dispatch through - so they
  // must never collide with oedgy.h's EDGY_MANUAL_* / EDGY_BREAK_MANUAL ids
  // even though the two descriptions are otherwise separate id spaces.
  // cpp/tests/check_manual.py asserts that disjointness.
  BREAKER_MANUAL         = 1022,
  BREAKER_MANUAL_VIEW    = 1023,

  BREAKER_GROUP_SIZE     = 2001,
  BREAKER_GROUP_NOISE    = 2002,
  BREAKER_GROUP_EDGE     = 2003,
  BREAKER_GROUP_VIEW     = 2004,

  // cycle values for BREAKER_MODE
  BREAKER_MODE_PLANE     = 0,
  BREAKER_MODE_SPHERE    = 1,
  BREAKER_MODE_STRIP     = 2,
  // Custom (spec 2026-08-10): the breaker's CHILD is the break solid, refined
  // and noise-warped. Usually reached by DERIVATION rather than by selection -
  // a child wins over the stored value, see EffectiveBreakerMode. Unreachable
  // in any scene saved before this shipped, which is what lets the fingerprint
  // block stay conditional and EDGY_RECIPE_VERSION stay at 24.
  BREAKER_MODE_CUSTOM    = 3,
};

#endif
