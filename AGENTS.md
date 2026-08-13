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

## Cursor Cloud specific instructions

Environment: Ubuntu 24.04, x86_64. System build dependencies, the bundled third‑party deps (`deps/build/`), and a `RelWithDebInfo`/`Release` app build already exist in the VM snapshot. The startup update script only refreshes system packages; it does NOT rebuild `deps/` or the app.

### Build (Linux)
- Canonical entry point is `./build_linux.sh` (see README/`build_linux.sh -h`). The bundled deps are already built; do NOT re-run `-d` unless a dependency version changed (OCCT/OpenCV/wxWidgets make it very slow). To rebuild only the app after code changes: `./build_linux.sh -srlL` (`-s` app, `-r` skip RAM check, `-l` Clang, `-L` lld). Add `-t` to also build tests.
- The default C++ compiler resolves to **Clang** (`/usr/bin/c++` → clang). Clang selects the GCC‑14 toolchain, so `libstdc++-14-dev` MUST be installed or linking fails with `cannot find -lstdc++` (the update script installs it). CI builds with Clang+lld (`build_linux.sh -istrlL`), so build with `-l -L` to match.
- Build artifacts: `build/src/Release/orca-slicer` (raw binary) and a self‑contained layout in `build/package/` (`build/package/orca-slicer` launcher, with `resources/` beside it).

### Run the GUI (headless)
- A VNC/noVNC desktop is on `DISPLAY=:1` with Mesa **llvmpipe** software OpenGL 4.5 — this is the display computer-use/manual testing observes. Launch with software GL and an isolated data dir:
  `DISPLAY=:1 LIBGL_ALWAYS_SOFTWARE=1 ./build/package/orca-slicer --datadir /tmp/orca_datadir`
- First launch shows a **SSL certificate** confirmation dialog (click Yes) and then a **Configuration Wizard** (pick a printer, e.g. Bambu Lab X1 Carbon, and Finish). Do not sign in to any account. The GUI works but is slow under software rendering.
- CLI slicing works headless too: `orca-slicer --load-settings ... --load-filaments ... --slice 0 --outputdir <dir> model.stl` (see `orca-slicer --help`).

### Test
- Tests live in `tests/` (Catch2). CI runs `scripts/run_unit_tests.sh <suite>` which is `ctest -LE NotWorking` (excludes network‑only tests tagged `[Http][NotWorking]`). Or run directly: `cd build && ctest -C Release --output-on-failure` (multi‑config build needs `-C Release`).
- Gotcha: the two `[OrcaCloudServiceAgent]` tests ("Orca cloud flat/nested session resolves display name…") spawn a cloud login/session‑refresh child that reaches out to `auth.orcaslicer.com`/`api.orcaslicer.com` and **hang without full cloud connectivity** (they are NOT tagged `NotWorking`, so `-LE NotWorking` still runs them). Always pass `ctest --timeout 90` (or add `-E "Orca cloud"` / `-E "OrcaCloudServiceAgent"`) so they time out instead of blocking the whole run. With that, 242/244 pass here.

### Lint
- No unified lint target. Shell scripts: `shellcheck` (CI workflow lints all `*.sh` + `scripts/linux.d/*`). C++ style: `clang-format` against the repo `.clang-format` — run it on your own diffs; existing files are not fully clang-format-clean, so a repo-wide check reports many pre-existing diffs.
