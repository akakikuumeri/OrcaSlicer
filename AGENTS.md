# CLAUDE.md

OrcaSlicer — open-source C++17 3D slicer. wxWidgets GUI, CMake build system.

## Build Commands

```bash
# macOS
cmake --build build/arm64 --config RelWithDebInfo --target all --

# Linux
cmake --build build --config RelWithDebInfo --target all --

# Windows (replace %build_type% with Debug/Release/RelWithDebInfo)
cmake --build . --config %build_type% --target ALL_BUILD -- -m
```

## Windows renderer continuity

The shared Windows renderer checkout is `C:\Users\akaki\projects\OrcaSlicer` on
`local/coolpaths` (coolpaths raymarched toolpath preview). Its prepared dependency prefix is
`deps\build\OrcaSlicer_dep`, and its configured Visual Studio build is `build\`.
For renderer work, stay in this checkout and reuse that build directory. Do not
create a new worktree, copy a build tree, or rerun CMake merely to run a test:
CMake records absolute source paths, so those actions invalidate the warmed
cache and trigger a large rebuild.

Before touching renderer code, check the checkout but preserve unrelated work:

```powershell
git status --short --branch
```

Build only the target being changed, then run the bundled real-G-code scene:

```powershell
.\scripts\build_windows_target.cmd renderer
& .\build\tests\libvgcode\Release\extrusion_preview_render.exe --benchy-scenes .\build\tests\libvgcode\benchy-scenes
& .\build\tests\libvgcode\Release\extrusion_preview_render.exe --retract-marker-scene .\build\tests\libvgcode\retract-marker-scene.png
& .\build\tests\libvgcode\Release\extrusion_preview_render.exe --tight-proxy-equivalence
& .\build\tests\libvgcode\Release\extrusion_preview_render.exe --inner-core-depth-equivalence
ctest --test-dir build -C Release -R "extrusion_preview_(benchy_scenes|retract_marker_scene|tight_proxy_equivalence|inner_core_depth_equivalence)" --output-on-failure
```

`--benchy-scenes` writes four production 3DBenchy views (1, 24, 96, and all
visible layers) into the output directory. They use `libvgcode`'s application
defaults, including the enabled tight proxies; provide their absolute paths to
the user for visual review. `--tight-proxy-equivalence` verifies that the
tight edge boxes preserve the parent extrusion SDF rather than drawing visible
per-edge caps. `--retract-marker-scene` writes the layered retract-drop marker
next to a known-width extrusion and verifies that its outward-facing geometry
survives culling. `--inner-core-depth-equivalence` verifies byte-for-byte that
the global conservative diamond-depth guard does not change the detailed SDF
image. The harness validates the preview renderer, not the
surrounding GUI chrome, bed, or sidebar.

For a reproducible performance sample, use the bundled Benchy with the app's
tight proxies and eight-vertex parent SDF chunks:

```powershell
& .\build\tests\libvgcode\Release\extrusion_preview_render.exe --gcode-bench .\tests\libvgcode\data\3DBenchy_PETG_52m30s_orca.gcode --gcode-bench-tight-proxy --gcode-bench-max-chunk-vertices 8
```

It reports medians over 15 timed frames after three warm-up frames, including
CPU submission, GPU wait, segment setup, nearest/guarded bucket work, depth
snapshots, and option rendering. Keep those component timings when optimizing;
they distinguish a real renderer improvement from moving time between passes.
The inner-core prepass is enabled by default; append
`--gcode-bench-no-inner-core-depth-guard` only for an A/B measurement. The
benchmark reports its cost separately from SDF work.
Append `--gcode-bench-frame-breakdown` to inspect one settled 1920×1080
whole-Benchy frame bucket-by-bucket, including proxy count, depth-snapshot
time, and draw time for every depth-ordered bucket.

To build and launch the app after renderer changes:

```powershell
.\scripts\build_windows_target.cmd app
& .\build\src\Release\orca-slicer.exe
```

`app` rebuilds both `OrcaSlicer.dll` and its `orca-slicer.exe` launcher as a
matched pair. Never build only `OrcaSlicer.vcxproj`: an old launcher can load a
new DLL and fail at startup with an unhandled software exception.

Before launching, check for an existing instance with
`Get-Process -Name orca-slicer -ErrorAction SilentlyContinue`. Do not launch a
second copy as a health check: OrcaSlicer intentionally terminates that copy
with exit code `-1` while the first instance holds its single-instance lock.
Only terminate the existing process when the user has asked for it. For a
non-blocking launch, use `Start-Process` from `build\src\Release`, retain its
PID, then verify that *that PID* remains running after a few seconds. This
also verifies that the freshly built launcher and DLL were used.

The `resources` directory under `build\src\Release` is a reparse point in
this checkout. When changing GLSL, confirm the built app sees the edited
shader through that path before visual QA; do not make a second resource copy.

The build helper starts the Visual Studio x64 toolchain and collapses the
duplicate `Path`/`PATH` entries that otherwise make MSBuild fail with
`MSB6001`. If it fails, do not retry with CMake, reconfigure, copy build
folders, or rebuild dependencies; report the exact target and error instead.

Only configure a new build if both `build\CMakeCache.txt` and the prepared
dependency prefix are absent. That is a fresh-machine setup problem, not a
renderer-test step. Do not remove Git locks, reset, stash, prune worktrees, or
switch branches while another task may be using this checkout.

## Testing

Catch2 framework. Tests in `tests/` directory.

```bash
cd build && ctest --output-on-failure           # all tests
ctest --test-dir ./tests/libslic3r              # individual suite
ctest --test-dir ./tests/fff_print
```

## Code Style

- C++17, selective C++20. PascalCase classes, snake_case functions/variables
- `#pragma once` for headers. Smart pointers and RAII preferred
- Parallelization via TBB — be mindful of shared state

## Key Entry Points

- App startup: `src/OrcaSlicer.cpp`
- Slicing pipeline: `src/libslic3r/Print.cpp`
- All print/printer/material settings: `src/libslic3r/PrintConfig.cpp`
- GUI: `src/slic3r/GUI/`
- Core algorithms: `src/libslic3r/` (GCode/, Fill/, Support/, Geometry/, Format/, Arachne/)
- Printer profiles: `resources/profiles/[manufacturer].json`

## Critical Constraints

- **Backward compatibility required** for .3mf project files and printer profiles
- **Cross-platform** — all changes must work on Windows, macOS, and Linux
- Profile/format changes need version migration handling
- Dependencies built separately in `deps/build/`, then linked to main app

## Code review focus areas

- Changes must not cause regressions in existing functionality, defaults, profiles, or project compatibility.
- Features gated by options must not affect existing behavior when those options are disabled.
- Changes should follow the existing code style and architecture. Architectural changes should be justified in code comments and the PR description.
- Add helper functions or utilities only when existing code cannot reasonably be reused. Avoid duplication.
- Keep code concise and clear. Manually simplify AI generated bloated codes before review.
- Include targeted tests or documented verification for behavior changes, especially in slicing logic, profiles, formats, and GUI defaults.
