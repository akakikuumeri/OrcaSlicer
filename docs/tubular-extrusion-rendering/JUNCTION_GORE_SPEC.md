# Tubular Extrusion Junction / Gore Patch — Future Spec

**Status:** Deferred — not part of the current starting-point commit  
**Scope:** libvgcode extrusion preview (OrcaSlicer G-code viewer)  
**Current behavior:** continuous elbows via polyline-chunk SDF unions (no separate junction mesh)

This document preserves the intended exterior **ruled-surface gore** design for a later pass.
Do not treat it as describing the live code path.

## Problem statement

At path bends, swept cross-sections leave an exterior V-gap (and interior overlap). A future pass should fill only the exterior gap with a ruled-surface gore patch — not a sphere blob, not end-cap closing.

## Acceptance (when resumed)

- Smooth Phong shading on tube body, caps, and gore
- Oval / Squeeze / Rectangle cross-sections with width/height scale
- Exterior joins look continuous (no V-gaps, beaks, or dark slits)
- Verify with `extrusion_preview_render` L-corner and gentle-arc PNGs

## Notes

The previous detailed algorithm (lip slerp, `pill_point_wide`, segment discard, mesh template sync) lived in earlier drafts of this file and in agent transcripts. Reintroduce it when implementing the gore pass; until then the SDF chunk union is the production join.
