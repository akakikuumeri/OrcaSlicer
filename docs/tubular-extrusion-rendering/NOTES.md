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

**Projection-correct rays**: perspective rays originate at the camera, while orthographic rays are parallel and use a per-pixel origin projected onto the camera plane. Treating the app's orthographic isometric preview as perspective bends otherwise straight beads and computes `gl_FragDepth` from the wrong ray, causing distant layers to punch through nearer ones.

**Duplicate-vertex bridging**: GCodeProcessor emits a duplicate vertex at nearly every G1 boundary; the zero-length edge is bitset-invalid and — before bridging — shredded every polyline into single-edge chunks with overlapping end caps ("fish scales" over the whole print; diagnosed via the `VGCODE_DUMP` vertex-stream dump). The chunk builder now bridges runs of same-type duplicates sitting on the path (`chunk_break_cause`), bend detection compares the actual drawable edges on either side instead of the invalid adjacent duplicate edge, and the shader prepass masks out zero-length edges. Synthetic test scenes MUST include boundary duplicates (see `make_zigzag_path`) or they lie about real data.

**Neighbor-edge extension (`ext_bits`, chunk tex `.b`)**: each chunk's SDF also unions up to 4 neighbor vertices beyond each end (~1.25 bead-widths of context, hopping bridged zero-length duplicates) where the polyline continues (the AABB stays core-sized, so nothing extra is drawn). Without this, the two chunks meeting at a junction each drew their own end-cap hemisphere — a sphere internally tangent to the neighbor's cylinder, i.e. two nearly-coincident but different surfaces — which z-fought as large striped "pucks" at every chunk boundary. With the shared union both sides render the identical surface, junction caps vanish, and elbows blend smoothly even across splits.

**Span clipping (`v_clip_before` / `v_clip_after`)**: each chunk renders only fragments within its own core vertex span, cut at bisector planes through the shared boundary vertices. Why this exists: the ext-union still terminates at its context horizon with that terminal edge's endpoint-width cap, and wherever line width DECREASES along the path that cap bulges outside the true thinner bead. Un-clipped, the phantom "fat collar" wins the depth test and every chunk split on a variable-width (Arachne) path renders a width step — app-wide dark grooves/nicks on support and interface surfaces (diagnosed by chunk-id tinting + a 512-step brute-force march that showed the artifact lives in the SDF definition, not the march). Both chunks compute the plane from the same three global vertices with duplicate-hopping walks (`JUNCTION_EPS2` must match `EXTRUSION_JUNCTION_EPSILON_MM`), so the two surfaces meet bit-exact: no gap, no overlap, no junction double-draw. A chunk end without continuation (`ext == 0`) keeps its cap — real line ends still look capped. Direction reversals (wipes) fall back to a plane perpendicular to the incoming edge.

**Rays that start inside the solid** (`d(t0) < -eps`: the AABB face cut into a bead at a chunk boundary) need special handling, and both obvious treatments were tried and produced a distinct boundary artifact:

- *Discard* (assume the neighbor draws the pixel): each chunk's proxy AABB is tightly fit to its own core edges only, and at oblique/grazing angles the neighbor's box does not always rasterize the same pixel — both chunks skip it, leaving a dashed dropout seam at chunk boundaries (reproducible on a dead-straight line split only by `max_chunk_vertices` — see `render_chunk_row_preview`).
- *Fall through and accept the entry point as a hit* (`d < eps` is true for negative `d`): writes a flat box-face fragment at garbage depth that wins the depth test — magenta-tint instrumentation showed every boundary notch and dashed z-seam was exactly these fragments.

The correct treatment: **march backward out of the solid** (sphere-trace toward the camera with `|d|` steps, then bisect the crossing). The crossing is the same neighbor-unioned surface the adjacent chunk renders, so depths stay coherent, and the pixel is drawn even when the neighbor's box never rasterizes it. Because these hits can lie before the proxy face, the shader must not declare `layout(depth_greater)`; violating that promise lets early-Z discard real foreground coverage and reveal geometry behind it. Camera-inside-the-solid rays (backward march reaches `t <= 0` without escaping) are discarded.

Screen-size LOD (`lod_min_bead_px`): when estimated bead width in pixels is below the threshold, the fragment shader keeps the exact geometry and shading (the per-ray edge pruning makes the true SDF cheap) and only reduces the step budget with a looser step-floor cap. The LOD slider is a perf knob — it is *supposed* to look identical. (A former 3-chords-through-4-pivots approximation deviated from the real edges and needed pruning slack and full-box fallbacks; removed.)

### Raymarch robustness & speed

The march combines these mechanisms (`Shaders.hpp` fragment `main()`):

1. **Per-ray edge pruning (prepass)** — before marching, a ray-vs-bounding-capsule test per edge builds `g_edge_mask` (edges this ray could touch, usually 1–3 of 23) and shrinks the march interval `[t0, t1]` to their extent along the ray. Every SDF eval then skips masked-out edges, and no budget is spent on empty AABB space — this is what makes large chunks affordable and low step counts usable. The capsule radius is a chunk-wide conservative maximum (`v_chunk_re`, computed once in the vertex shader over core + ext vertices incl. the hanging drop), so the prepass fetches only positions — this per-fragment loop over every edge is the dominant fixed cost of the whole pipeline (it runs for every rasterized proxy-box fragment, hit or miss), which is also why the ray-steps slider barely moves frame time.
2. **Step floor** `min_march = clamp((t1-t0)/steps, eps, bead diameter)` — grazing rays otherwise stall (SDF stays tiny along the surface) and exhaust the step budget before reaching their hit, which showed as missing mass near silhouettes.
3. **Straddle midpoint probe** — a floored step can jump a thin crossing; when the two unbounding spheres don't cover the interval, the midpoint is probed. No-op while plain sphere tracing drives the step size.
4. **Closest-approach golden-section resample** — when the march ends without a hit but came within `cov_eps + step/2` of the surface, the SDF is minimized around the closest approach with a golden-section search and a REAL sub-`eps` hit is taken if the dip goes negative (uniform resampling misses dips thinner than its spacing — grazing silhouette skins are far thinner than a bead). Pure near-misses are **discarded, never accepted**: writing fake coverage at an approximated depth fish-scaled cap rims over every neighboring surface (the depth of a graze is wrong by `miss/dot(N,rd)` — unbounded at grazing angles — so no pushback formula can save it). This acceptance fudge was the root cause of the app-wide "segment end fish-scaling"; the resample alone keeps LOD coverage/brightness at ratio 1.000.

### Occlusion correctness

Proxy cubes draw **front faces** (`glCullFace(GL_BACK)` in `render_segments`), so the rasterized fragment corresponds to the ray entry point. The fragment shader does not declare conservative depth: backward-marched boundary hits may legitimately be nearer than that face. This sacrifices early-Z until the proxy/SDF ownership model can guarantee all written hits satisfy a conservative-depth bound. **Consequence for perf**: every rasterized proxy-box fragment runs the full raymarch regardless of whether later geometry will occlude it — there is currently no occlusion culling of any kind for this shader. This is almost certainly the dominant cost of low fps when zoomed in on dense areas (more screen-space overdraw = proportionally more full raymarches, with no early-out). Restoring some form of culling without reintroducing the depth-order bug the missing `depth_greater` was fixing would need a real design (e.g. a conservative depth pre-pass, or resolving the backward-march writes some other way) — out of scope for a quick fix.

### CPU cost of rebuilding the visible chunk list (layer slider)

Moving the layer-visibility slider calls `set_view_visible_range` → `update_enabled_entities`, which re-walks every vertex in the newly visible range and re-derives chunk topology (bend angle, width-change, neighbor-extension reach) from scratch. Two costs made this scale badly on large prints:

- `update_view_full_range` used to seek the layer window's first vertex by scanning linearly from vertex 0 every call. `Layers` already caches each layer's vertex-index `Range` at load time (`Item::range`); `update_view_full_range` now seeks there directly (`Layers::get_layer_start_vertex`) and only does a small bounded scan from that point for role/option-visibility trimming. Deep-into-the-print slider drags used to be much laggier than shallow ones purely because the scan distance was proportional to how far into `m_vertices` the layer sat, not to how many layers were shown.
- Adjacent-vertex spacing (the `sqrt` inside the duplicate-bridging validity check and the `ext_count` neighbor-reach walk) is a pure function of load-time geometry — it doesn't depend on which layers are currently visible. It's now precomputed once in `load()` into `m_edge_length_mm` and read from there instead of recomputed on every slider tick. The bend-angle check (`edge_joint_angle_rad`) takes two independent edge indices determined by which edges survive the current role/option visibility filter, so it was left as a live call rather than force-fit into a cache that could silently diverge from the filtered edge sequence.

Both changes are seek/cache optimizations only — the chunk topology produced for a given visible range and visibility configuration is bit-for-bit identical to before.

### Coplanar overlaps: true geometry, true depth — no ordering fudge

Everything renders at its exact position with its exact depth; coincident different-color overlaps z-fight and dither (accepted for now). Three ordering fudges were tried and **removed** — don't reintroduce without a design that provably cannot move visible geometry:

- **Print-index world-Z ramp across the layer**: visibly stacked same-layer lines apart at high zoom.
- **Print-order `gl_FragDepth` bias** (order fraction in `hwa.w`, NDC then world-space): made later chunks' end caps punch through same-color neighbors as "pucks" — any per-chunk bias breaks same-color coincidence.
- **Color-keyed Z lift** (per distinct rendered color per layer): at 5%·h it read as delamination; even small lifts moved geometry during a debugging phase where only true-position rendering is trustworthy. If cross-color tie-breaking is wanted later, it must be revisited against a fully clean baseline.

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

## Known issues

- **Missing corners, first layer only, rare** (reported 2026-07-11, not yet root-caused): small black wedge-shaped gaps at some chunk corners, observed on the first printed layer in a real multi-color model. Did not reproduce in any harness scene, including `render_acute_transition_preview` (sharp zigzag corners) and `render_chunk_row_preview`/`render_var_width_field_preview` (forced chunk boundaries) — all pixel-clean. Low priority per the user (rare, cosmetic, first-layer-only); needs a synthetic repro derived from the actual failing model before it's tractable. First layer is the one case with no layer-below neighbor context, so start there if picking this up.

## Performance

Real-world symptom: single-digit fps with a camera zoomed in close on a dense area, fine when zoomed out. Root cause (confirmed via the harness's `--bench` mode, a 40-layer dense serpentine-infill block): **no occlusion culling** — see "Occlusion correctness" above, `layout(depth_greater)` cannot be declared while backward-marching exists, so every rasterized proxy-box fragment pays the full raymarch regardless of what will occlude it later. This is the dominant remaining cost; fixing it needs a bounding-volume/shading redesign that eliminates backward marching's precondition (rays starting inside the solid), not attempted here — a first attempt at just enlarging the AABB to "provably contain the SDF union" made frame time *worse* (bigger boxes cost more in overdraw than early-Z could recoup), so box-growing is not the fix; something structural.

What's been done instead — real, verified wins that don't touch occlusion:
- **CPU-precomputed per-chunk descriptors** (`ChunkDesc` in `update_enabled_entities`, uploaded to `chunk_desc_tex`): AABB, pruning radius, and span-clip planes used to be recomputed by every one of a proxy cube's vertex-shader invocations (~8-36 per chunk per frame, each doing ~100 texel fetches); now computed once per chunk on the CPU and fetched as 4 texels per VS invocation. Same box, same math, ported verbatim — pure relocation, not a sizing change.
- **March-loop edge-range bounding** (`g_edge_lo`/`g_edge_hi` in `Shaders.hpp`): the fragment shader's edge-pruning prepass already narrows `g_edge_mask` to the 1-3 edges (of up to 31) a given ray can touch, but `polyline_sdf()` — called once per march *step*, the hottest loop in the shader — still scanned all 31 mask slots to find them. Spatially adjacent edges get consecutive indices, so touched edges cluster into a small contiguous range; the prepass now also tracks that range's bounds so the march loop's SDF evals scan only it. ~24% faster on the close-up benchmark scene, ~35% on the bed-view scene, pixel-identical regression images (this is a loop-bound tightening under an unchanged bitmask gate, not a behavior change).

Verify future perf changes with `extrusion_preview_render.exe --bench` (median of 15 timed frames, glFinish-bracketed, close-up + bed-view scenes) plus the full regression scene set for correctness — LOD coverage ratio should stay 1.000 and no scene should show gaps/artifacts.

### Windows render-harness build recovery

The normal targeted build is `cmake --build build --config Release --target extrusion_preview_render -- -m`. If MSBuild fails before compiling with `MSB6001`, mentioning duplicate `Path`/`PATH` entries while spawning `cmd.exe` or `CL.exe`, the Codex shell environment is malformed; it is not a source or CMake failure. Do not retry the full target repeatedly. Start a **clean child environment**, call `VC/Auxiliary/Build/vcvars64.bat`, then invoke only `build/tests/libvgcode/extrusion_preview_render.vcxproj` with `Configuration=Release`, `Platform=x64`, and `BuildProjectReferences=false`. This reuses already-built dependencies and avoids the global encoding-check targets. Once the harness executable is current, keep using it for the Benchy iterations rather than rebuilding between measurements.
