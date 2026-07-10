# Implementation notes

## Why libvgcode, not GCodeViewer.cpp

OrcaSlicer preview toolpaths are rendered through **libvgcode** (`GCodeViewer` → `LibVGCodeWrapper` → `ViewerImpl`). The old `GCodeViewer.cpp` buffer path is largely superseded for extrusion drawing.

## Current approach

Each drawable polyline chunk is drawn as a **unit-cube AABB proxy**. The fragment shader raymarches an SDF union of edges inside that AABB:

| Cross section | SDF |
|---------------|-----|
| Oval | World-fixed anisotropic capsule |
| Squeeze | Stadium of revolution (pill brush) |
| Rectangle | Chamfered rectangle of revolution |

Chunks merge consecutive edges until a sharp bend (`≥ 5°`), width/height change, or `max_chunk_vertices` (default/hard cap 24). Changing that slider rebuilds the GPU chunk list (CPU pass on settings change, not every frame). Continuous elbows come from the SDF union across edges in a chunk — there is no separate junction mesh pass.

Screen-size LOD (`lod_min_bead_px`): when estimated bead width in pixels is below the threshold, the fragment shader uses a single capsule spanning the chunk instead of the full polyline SDF (and fewer ray steps).

## Shading

`shade_surface()` uses three lights with subtle tints:

- Main highlight — warm (`TINT_HIGHLIGHT`)
- Rim — cool (`TINT_RIM`)
- Backlight — soft violet (`TINT_BACKLIGHT`)

Optional `window_reflection` ports Realistic View's circular porthole highlight from `phong.fs` (`compute_window_reflection`).

## Pitfalls

1. **`MAX_POLYLINE_VERTS` / `MAX_CHUNK_VERTICES` mismatch** between C++ chunk builder and GLSL breaks rendering silently.
2. **Rebuild required** — shaders are compiled at runtime from embedded strings; a full app rebuild is needed after edits.
3. **ES path** is still per-segment (not polyline chunks); keep desktop and ES shading uniforms in sync when changing appearance.
4. **Within-layer Z epsilon** — later extrusions in a layer get a tiny world-Z lift (`0.05 * height` max, ~0.01 mm on a 0.2 mm bead) baked into positions. Keep small; large lifts break visual print order. Raymarch uses coarse steps + binary-search refine for grazing angles.
