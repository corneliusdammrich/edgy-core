# Edgy Core

The host-neutral geometry core of [Edgy](https://corneliusdammrich.gumroad.com/l/edgy), a plugin that cuts real chip, crater, crack, buildup and break geometry into the exposed edges and surfaces of a mesh, so the damage shows in the silhouette.

This repository is the complete source of `edgy_core_py`, the compiled Python module the Edgy addon for Blender loads and does all of its geometry work in.
It is published so that every customer who receives that compiled module also receives its source, as the GNU General Public License requires.

## What is here

```
source/            the core: edge detection, cutter placement, the Boolean, the secondary pass,
                   the fracture module, the break geometry, the damage cache
res/description/   the two parameter id enums the core reads
core_standalone/   the CMake target and the nanobind module that turn the core into edgy_core_py
*.ps1  *.sh        the actual build scripts, copied unmodified from the plugin repository
```

There is no Blender code and no Cinema 4D code in here.
The core knows nothing about either host: it takes a mesh and a parameter block and returns a mesh.
That separation is enforced on every build by a gate that fails if a single host type or host include appears in these files.

## Building

The core depends on [Manifold](https://github.com/elalish/manifold) (pinned to a tag), Clipper2 and oneTBB.
`setup_deps.ps1 -DepsOnly` fetches and builds all three with no Cinema 4D SDK involved.

Windows:

```powershell
powershell -File setup_deps.ps1 -DepsOnly
powershell -File build_core_standalone.ps1
```

macOS:

```bash
./build_mac_deps.sh
./build_core_mac.sh
```

`build_core_standalone.ps1 -PythonExe <path>` selects the interpreter the module is built against.
This matters: a compiled Python extension is tied to one CPython ABI, so a module for Blender 4.5 (CPython 3.11) and one for Blender 5.x (CPython 3.13) are different binaries from identical source.

The build also produces a static library target, `edgy_core`, which compiles the same files with no Python and no host at all.
It ships nowhere and is never linked into anything.
It exists because a compiler that never sees a host header is the only thing that can prove the core does not need one.

## Version

`VERSION.txt` and the git tag name the Edgy release this source corresponds to.
Every release is one commit here, so the source for any shipped module is the tag with the same version.

## Licence

GPL-3.0-or-later.
The full text is in `LICENSE`, and every source file carries the notice.

The author is the sole copyright holder and also conveys these same files under a separate proprietary licence as part of the Edgy plugin for Cinema 4D.
That is the author's own right as copyright holder and does not affect your rights under the GPL: what you received here, you received under the GPL, and it stays that way.

Third-party components and their licences are listed in `THIRD-PARTY-LICENSES.txt`.

## Contributing

This repository does not accept pull requests, and the export is one-directional: it is regenerated from the plugin repository on every release, so anything committed here directly would be overwritten.

The reason is the dual licence above.
It only holds while one person holds the copyright to all of this code, and an accepted contribution would end that.
This is not a judgement about anyone's patch.

Bug reports and questions about the plugin are very welcome, but they belong with the product rather than in this mirror.
Fork it, of course - that is what the licence is for.
