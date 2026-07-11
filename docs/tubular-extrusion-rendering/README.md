# Tubular Extrusion Line Rendering

Preview toolpaths rendered as SDF-raymarched tubes with rounded ends and continuous elbows at path joints.

## Status

| Area | Status |
|------|--------|
| G-code / slice preview (libvgcode) | Implemented |
| Support painting gizmo (3DScene legacy) | Not started |

## Goal

Replace the default flat box extrusion preview with:

- **Tubular** cross-sections: Oval, Squeeze (stadium/pill), Rectangle (optional chamfer)
- **Rounded ends** via SDF capsule / brush geometry
- **Continuous elbows** from polyline-chunk SDF unions (no separate junction mesh)

## Architecture

```
Slice / G-code data
        │
        ▼
LibVGCodeWrapper.cpp          PathVertex[] (positions, width, height)
        │
        ▼
    ViewerImpl.cpp                Static chunk descriptors + instanced draw
        │
        ├── SegmentTemplate.cpp   Unit-cube AABB proxy per polyline chunk
        └── Shaders.hpp / ShadersES.hpp   SDF raymarch + Phong shading
```

### Secondary path (unchanged)

`src/slic3r/GUI/3DScene.cpp` → `thick_lines_to_geometry()` — box quads with flat caps. Used only by the FDM support painting gizmo.

## Preview options

Exposed under **Preview → legend → Toolpath appearance**:

| Option | Meaning |
|--------|---------|
| Line cross section | Oval / Squeeze / Rectangle |
| Chamfer size | Rectangle only |
| Option marker size | Size of retract, seam, and related markers |
| SSAO | Optional contact AO post-pass |
| Shading | Ambient, diffuse, specular, shininess, backlight, rim, optional window reflection |

Raymarch quality and chunk topology are internal implementation details. The renderer uses one exact geometry path rather than exposing tuning controls that did not materially change frame time.

Main highlight, rim, and backlight use subtle warm / cool tints so the three lights read as distinct. Window reflection is the Realistic View porthole highlight.

## Build & verify

```powershell
cd C:\Users\akaki\Projects\OrcaSlicer
# Configure and build per project docs (Visual Studio / CMake)
cmake --build build --config Release --target extrusion_preview_render
.\build\tests\libvgcode\Release\extrusion_preview_render.exe
```

1. Slice any model
2. Open **Preview** tab
3. Confirm extrusion lines look tubular with rounded ends/corners
4. Exercise cross-section and shading controls in the legend

## Future work

- [ ] Port tubular geometry to `3DScene.cpp` for support gizmo consistency
- [ ] Optional exterior gore patch for sharper rectangle/squeeze corners (see `JUNCTION_GORE_SPEC.md`)
