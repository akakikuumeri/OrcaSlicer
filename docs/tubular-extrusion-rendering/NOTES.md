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

Chunks merge consecutive edges until a sharp bend (`≥ 20°`, `CHUNK_SPLIT_ANGLE_RAD`), width/height change, or `max_chunk_vertices` (default/hard cap 24). Changing that slider rebuilds the GPU chunk list (CPU pass on settings change, not every frame). Continuous elbows come from the SDF union across edges in a chunk — there is no separate junction mesh pass.

**Neighbor-edge extension (`ext_bits`, chunk tex `.b`)**: each chunk's SDF also unions one edge beyond each end where the polyline continues (the AABB stays core-sized, so nothing extra is drawn). Without this, the two chunks meeting at a junction each drew their own end-cap hemisphere — a sphere internally tangent to the neighbor's cylinder, i.e. two nearly-coincident but different surfaces — which z-fought as large striped "pucks" at every chunk boundary. With the shared union both sides render the identical surface, junction caps vanish, and elbows blend smoothly even across splits. A companion rule discards fragments whose ray *starts* inside the solid (`d(t0) < -eps`): that means the AABB face cut into a bead and the visible surface belongs to the neighbor chunk.

Screen-size LOD (`lod_min_bead_px`): when estimated bead width in pixels is below the threshold, the fragment shader replaces the full polyline SDF with **3 chords through 4 pivot vertices** (continuous — no gaps, unlike sampling individual edges) and fewer ray steps.

### Raymarch robustness & speed

The march combines these mechanisms (`Shaders.hpp` fragment `main()`):

1. **Per-ray edge pruning (prepass)** — before marching, a ray-vs-bounding-capsule test per edge builds `g_edge_mask` (edges this ray could touch, usually 1–3 of 23) and shrinks the march interval `[t0, t1]` to their extent along the ray. Every SDF eval then skips masked-out edges, and no budget is spent on empty AABB space — this is what makes large chunks affordable and low step counts usable.
2. **Step floor** `min_march = clamp((t1-t0)/steps, eps, bead diameter)` — grazing rays otherwise stall (SDF stays tiny along the surface) and exhaust the step budget before reaching their hit, which showed as missing mass near silhouettes.
3. **Straddle midpoint probe** — a floored step can jump a thin crossing; when the two unbounding spheres don't cover the interval, the midpoint is probed. No-op while plain sphere tracing drives the step size.
4. **Near-miss acceptance** — if the ray never got within `eps` but its closest approach is within ~0.6 px (`0.6 / u_px_per_mm`), the closest point is shaded and snapped onto the surface along the normal. This fills grazing silhouette dropouts and stops sub-pixel (LOD) beads from fading/darkening through lost coverage.

### Occlusion culling (early-Z)

Writing `gl_FragDepth` normally disables early-Z, so every AABB fragment used to raymarch even when fully hidden — the main cost on dense prints. Now:

- Proxy cubes draw **front faces** (`glCullFace(GL_BACK)` in `render_segments`), so the rasterized depth is the ray entry point.
- The fragment shader declares `layout(depth_greater) out float gl_FragDepth` (`GL_ARB_conservative_depth`) — the true hit is always deeper than the entry face, so the GPU may early-Z-cull occluded boxes before shading.
- Camera inside a proxy box: the vertex shader mirrors the cube through its center so the inside walls rasterize as front faces (conservative depth degrades gracefully there — drivers clamp).

### Coplanar overlaps: color-keyed lift (`update_color_order_lifts`)

Dithering only matters when the overlapping surfaces have **different rendered colors** — same-color z-fighting is invisible. So: within each layer, every distinct vertex color (in the current view mode) gets an extra Z lift of `5% × height` per color, in first-appearance order (≈ print order), capped at 25 %. Later colors show on top; identical-color geometry stays exactly coincident. Re-baked on every color change (view mode switch) by re-uploading the positions buffer.

Two ordering fudges were tried and **removed** — don't reintroduce them:

- **Print-index world-Z ramp across the layer**: visibly stacked same-layer lines apart at high zoom.
- **Print-order `gl_FragDepth` bias** (order fraction in `hwa.w`, applied in NDC and later as a world-space ray nudge): made later chunks' end-cap hemispheres punch through their same-color neighbors' cylinders as "pucks" at every chunk boundary — any per-chunk bias breaks same-color coincidence, which is exactly what must stay intact.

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
4. **Coplanar overlap order** — resolved per rendered color only (see color-keyed lift above); same-color overlaps intentionally dither.
5. **SSAO depth capture** — grab the scene with `glCopyTexSubImage2D` (as in `_render_ssao_pass`). `glBlitFramebuffer` with `GL_DEPTH_BUFFER_BIT` requires *identical* depth formats and fails silently against the window's packed depth-stencil buffer (the original "SSAO does nothing" bug).
6. **SSAO zoom stability** — the kernel radius is world-sized via the `px_per_mm` uniform, and samples with depth gaps > `2×thresh_max` are rejected as disocclusions; both are required or zoom-out blankets the print in occlusion.
