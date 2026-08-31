# Standalone proof target for the host-neutral Edgy core (core-standalone arc,
# 2026-08-13). It compiles the four core TUs (edgy_core, edgy_break_geo, edgy_cache, edgy_fracture) against nothing but
# Manifold, TBB and the standard library - no Cinema 4D SDK on the include path
# at all - which is what turns "no c4d/maxon symbol appears in these files" into
# "these files do not NEED c4d.h". The static library itself is never shipped or
# linked into anything; the build succeeding IS the deliverable.
#
# EDGY_STANDALONE is defined HERE and nowhere else, ever: it makes edgy_core.h
# drop its c4d.h include, expand the namespace wrap to nothing and supply the
# scalar shims (Int32/Float/Bool/NOTOK/LIMIT) the SDK otherwise provides.
#
# Plain MSVC defaults on purpose - no SDK compiler flags - so new diagnostics
# here are information about the core, not noise to be silenced.
cmake_minimum_required(VERSION 3.20)
project(edgy_core_standalone CXX)

# Static C++ runtime for this whole stack, edgy_core_py included.
#
# The module is loaded into HOST processes we do not control. Blender bundles
# its own msvcp140.dll app-local and loads it at startup, before any addon
# runs: 14.29 (VS2019-era) on Blender 4.5 LTS, 14.44 on 5.2. Windows resolves
# a DLL import by base name against what is already loaded, so a dynamic-CRT
# .pyd binds to whatever version the host happens to ship - and against 14.29
# the module crashed on its first call (EXCEPTION_ACCESS_VIOLATION inside
# MSVCP140.dll). There is no Python-side way to redirect that. A statically
# linked CRT removes the import entirely and makes the module self-contained
# on every host, present and future.
#
# The Cinema 4D plugin builds are NOT affected: they use their own project
# files against cpp/manifold/build, and keep /MD as C4D requires. The deps
# this stack links come from the parallel /MT tree cpp/manifold/build_mt,
# built by cpp/setup_deps.ps1 - mixing CRTs within one binary would not link.
if(MSVC)
	set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded")
endif()

# stdcpp17, matching sdk/<gen>/frameworks/settings/Base.props (the C4D builds'
# own standard).
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

get_filename_component(EDGY_CPP "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)

# One dependency tree per platform, both built from the same pinned manifold
# source (cpp/manifold/PINNED_TAG.txt): build_mt is the Windows static-CRT
# tree (setup_deps.ps1), build_mac the macOS one (build_core_mac.sh).
if(APPLE)
	set(EDGY_DEP_TREE "${EDGY_CPP}/manifold/build_mac")
	# arm64 determinism: clang contracts fp expressions by default on arm64;
	# research/07 names this as the one known float landmine, so it is off for
	# every TU of this stack. ONE source for the flag - cpp/edgy_float_flags.txt
	# - which build_mac_deps.sh reads for the dependency tree, build_edgy_mac.sh
	# for the plugin and the RNG self-test, and this target here.
	file(READ "${EDGY_CPP}/edgy_float_flags.txt" EDGY_FP_FLAGS)
	string(STRIP "${EDGY_FP_FLAGS}" EDGY_FP_FLAGS)
	add_compile_options(${EDGY_FP_FLAGS})
else()
	set(EDGY_DEP_TREE "${EDGY_CPP}/manifold/build_mt")
endif()

# The same fetched TBB source tree Manifold builds its builtin oneTBB from, and
# the same one cpp/projectdefinition.txt points the C4D builds at - edgy_host.h
# includes <tbb/parallel_for.h> directly.
set(EDGY_TBB_INCLUDE "${EDGY_DEP_TREE}/_deps/tbb-src/include")
if(NOT EXISTS "${EDGY_TBB_INCLUDE}/tbb/parallel_for.h")
	message(FATAL_ERROR "TBB headers not found at ${EDGY_TBB_INCLUDE} - run cpp/setup_deps.ps1 first")
endif()

set(EDGY_CLIPPER2_INCLUDE "${EDGY_DEP_TREE}/_deps/clipper2-src/CPP/Clipper2Lib/include")
if(NOT EXISTS "${EDGY_CLIPPER2_INCLUDE}/clipper2/clipper.h")
	message(FATAL_ERROR "Clipper2 headers not found at ${EDGY_CLIPPER2_INCLUDE} - run cpp/setup_deps.ps1 first")
endif()

# Shared by edgy_core and edgy_core_py below - one list, so the two targets
# cannot drift apart as Task 2 grows what the module TU includes.
set(EDGY_CORE_INCLUDES
	"${EDGY_CPP}/source"
	"${EDGY_CPP}/res/description"
	"${EDGY_CPP}/manifold/include"
	"${EDGY_CLIPPER2_INCLUDE}"
	"${EDGY_TBB_INCLUDE}")

add_library(edgy_core STATIC
	"${EDGY_CPP}/source/edgy_core.cpp"
	"${EDGY_CPP}/source/edgy_break_geo.cpp"
	"${EDGY_CPP}/source/edgy_cache.cpp"
	"${EDGY_CPP}/source/edgy_fracture.cpp")

target_compile_definitions(edgy_core PRIVATE EDGY_STANDALONE)

# res/description carries obreaker.h, a plain enum of the Breaker's parameter
# ids that edgy_core.cpp reads for BREAKER_MODE_* - no C4D dependency in it.
target_include_directories(edgy_core PRIVATE ${EDGY_CORE_INCLUDES})

# --- edgy_core_py: the same source tree as a compiled Python extension ------
# (nanobind-module arc, Task 1, 2026-08-13). Entirely OPTIONAL: unlike
# edgy_core above (which needs only headers), this target is a real DLL that
# must resolve every symbol at link time and needs a working Python dev
# environment, so its absence must not break the edgy_core static-lib proof -
# find_package is deliberately non-REQUIRED and everything module-specific is
# gated on Python_FOUND. Python_EXECUTABLE is normally passed in by
# build_core_standalone.ps1, which probes the machine for a CPython >= 3.11
# with dev headers first (spec risk 1); plain `cmake -S` without that flag
# falls back to FindPython's own search.
find_package(Python 3.11 COMPONENTS Interpreter Development.Module)

if(Python_FOUND)
	# A real DLL needs the ACTUAL compiled Manifold/Clipper2/TBB static libs -
	# the same ones cpp/projectdefinition.txt links for the C4D generations -
	# not just their headers.
	if(APPLE)
		# The macOS dep tree's layout is CMake's business, not ours - the
		# authoring guess (lib/, _deps/clipper2-build/, *_release/) was wrong on
		# the very first CI run, where libmanifold.a came out in src/. So each
		# archive is SEARCHED for rather than located by a hardcoded path: the
		# tree is built by cpp/build_core_mac.sh immediately before this, in
		# Release only, so there is exactly one of each, and the STATUS lines
		# record the real layout in the build log. The Windows branch below
		# keeps its explicit paths - they are proven, and the 'mt' token in the
		# oneTBB directory name is load-bearing evidence there (see below).
		function(edgy_find_static_lib out name)
			file(GLOB_RECURSE hits "${EDGY_DEP_TREE}/${name}")
			if(NOT hits)
				message(FATAL_ERROR "${name} not found under ${EDGY_DEP_TREE} - run cpp/build_core_mac.sh first")
			endif()
			list(GET hits 0 first)
			get_filename_component(dir "${first}" DIRECTORY)
			message(STATUS "edgy: ${name} -> ${dir}")
			set(${out} "${dir}" PARENT_SCOPE)
		endfunction()
		edgy_find_static_lib(EDGY_MANIFOLD_LIB_DIR libmanifold.a)
		edgy_find_static_lib(EDGY_CLIPPER2_LIB_DIR libClipper2.a)
		edgy_find_static_lib(EDGY_TBB_LIB_DIR libtbb.a)
		set(EDGY_TBB_LINK tbb tbbmalloc)
	else()
		set(EDGY_MANIFOLD_LIB_DIR "${EDGY_DEP_TREE}/lib/Release")
		set(EDGY_CLIPPER2_LIB_DIR "${EDGY_DEP_TREE}/_deps/clipper2-build/Release")
		file(GLOB EDGY_TBB_LIB_DIRS "${EDGY_DEP_TREE}/msvc_*_mt_release")
		set(EDGY_TBB_LINK tbb12 tbbmalloc)
	endif()

	# APPLE needs no existence check: edgy_find_static_lib above already fails
	# hard when an archive is missing, and it is the same search that produced
	# the directory being checked.
	if(NOT APPLE)
		if(NOT EXISTS "${EDGY_MANIFOLD_LIB_DIR}/manifold.lib")
			message(FATAL_ERROR "manifold.lib not found at ${EDGY_MANIFOLD_LIB_DIR} - run cpp/setup_deps.ps1 first")
		endif()
		if(NOT EXISTS "${EDGY_CLIPPER2_LIB_DIR}/Clipper2.lib")
			message(FATAL_ERROR "Clipper2.lib not found at ${EDGY_CLIPPER2_LIB_DIR} - run cpp/setup_deps.ps1 first")
		endif()
	endif()

	# Windows only - macOS resolved its own TBB directory by search above.
	# oneTBB names its output directory after the compiler AND the CRT it was
	# built with, so the static-CRT tree gives msvc_<ver>_cxx17_64_mt_release.
	# Globbed rather than hardcoded: the version moves with the toolchain, and
	# the 'mt' token is oneTBB's own confirmation that it honored
	# CMAKE_MSVC_RUNTIME_LIBRARY (an _md_release match here would mean the
	# module still imports msvcp140).
	if(NOT APPLE)
		if(NOT EDGY_TBB_LIB_DIRS)
			message(FATAL_ERROR "no static-CRT oneTBB directory (msvc_*_mt_release) under ${EDGY_DEP_TREE} - run cpp/setup_deps.ps1 first")
		endif()
		list(GET EDGY_TBB_LIB_DIRS 0 EDGY_TBB_LIB_DIR)
		if(NOT EXISTS "${EDGY_TBB_LIB_DIR}/tbb12.lib")
			message(FATAL_ERROR "tbb12.lib not found at ${EDGY_TBB_LIB_DIR} - run cpp/setup_deps.ps1 first")
		endif()
	endif()

	include(FetchContent)
	FetchContent_Declare(nanobind
		GIT_REPOSITORY https://github.com/wjakob/nanobind.git
		GIT_TAG v2.14.0) # latest tagged release as of 2026-08-13 (project has no separate GitHub Releases, only tags)
	FetchContent_MakeAvailable(nanobind)

	nanobind_add_module(edgy_core_py NB_STATIC "${EDGY_CPP}/core_standalone/edgy_core_py.cpp")

	# Shares EDGY_STANDALONE and the include dirs with edgy_core above; the
	# module TU includes the whole core surface (edgy_core.h: EdgyParams,
	# BreakerSpec, CustomShape, the Cache, BuildInputManifold).
	target_compile_definitions(edgy_core_py PRIVATE EDGY_STANDALONE)
	# Product version baked into edgy_core_py.__version__; passed in by
	# build_core_standalone.ps1 from cpp/edgy_manual_host.py's __version__.
	# Absent (plain `cmake -S` by hand) the module stamps "0.0.0-dev".
	if(DEFINED EDGY_CORE_VERSION)
		target_compile_definitions(edgy_core_py PRIVATE EDGY_CORE_VERSION="${EDGY_CORE_VERSION}")
	endif()
	target_include_directories(edgy_core_py PRIVATE ${EDGY_CORE_INCLUDES})
	target_link_directories(edgy_core_py PRIVATE
		"${EDGY_MANIFOLD_LIB_DIR}"
		"${EDGY_CLIPPER2_LIB_DIR}"
		"${EDGY_TBB_LIB_DIR}")
	# edgy_core (the static lib target above) is what actually DEFINES
	# BuildWornCore - Task 1's walking skeleton never called it, so this link
	# was never needed until Task 2's real surface started calling in.
	target_link_libraries(edgy_core_py PRIVATE edgy_core manifold Clipper2 ${EDGY_TBB_LINK})
else()
	message(STATUS "edgy_core_py: skipped - no CPython >= 3.11 with Development.Module found. The edgy_core static-lib proof is unaffected.")
endif()
