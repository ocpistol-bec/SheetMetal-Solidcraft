# SheetMetal-Solidcraft

Put all the sheet metal tools on one bar so you don't have to go between tabs.

# Sheet Metal Tools

A SolidCraft command plugin that adds four sheet metal tools to the **Sheet Metal** ribbon
(after **Configure**) and a marked flat-pattern DXF export:

| Entry | What it does |
|---|---|
| **Cut** | Cuts a sketched closed profile through the full thickness of the sheet body. The profile must be sketched on a sheet face; it may straddle the edge (notches) or lie fully inside (holes). |
| **Corner Round** | Rounds the outside corners of the sheet — the short through-thickness edges of the flat outline. Radius is a parameter. |
| **Corner Chamfer** | The same corners, chamfered at 45° to a setback distance. |
| **Mark** | Cuts a 0.0254 mm (0.001 in) deep recess — a laser-mark contour — of a sketched closed profile. The profile must lie strictly inside a sheet face. |
| **Export Marked DXF** | Exports the flat pattern as DXF and routes every marked contour to the DXF layer named **`3`** (green). All other geometry keeps the host's layers (`OUTLINE`, `BEND_*`, `CUT`, `POCKET_*`). |

Marks are remembered in the plugin's per-design storage, so **Export Marked DXF** can be run
later, after the design has been saved and re-opened (and even after parameters change: a mark
is re-matched to its pocket by contour shape, exact first, then up to rigid congruence).

## Install

```sh
solidcraft-cli plugin install sheet-metal-tools.zip
```

or copy the `sheet-metal-tools` folder into your plugins directory. The five ribbon buttons
appear after **Configure** on the **Sheet Metal** ribbon.

## Building

```sh
./build.sh        # builds the Wasm component and sheet-metal-tools.zip
```

Prerequisites: a Rust toolchain with the `wasm32-unknown-unknown` target, and
`wasm-tools` (path overridable via `WASM_TOOLS`), a recent SolidCraft `solidcraft-cli`.

Tests live in `sheet-metal-tools/tests/` (one JSON case per file, plus the generated fixture
designs `bracket.json` / `bracket-marked.sc`):

```sh
solidcraft-cli plugin check sheet-metal-tools
solidcraft-cli plugin test sheet-metal-tools --require-cases
```

## Layout

```
sheet-metal-tools/            the package (what installs)
  plugin.json                 manifest: 5 entries, commands, limits, file grant `exports`
  sheet-metal-tools.wasm      the component
  icons/                      5 ribbon icons
  tests/                      test cases + fixture designs (left out of the .zip)
sheet-metal-tools-src/        the Rust crate
  src/lib.rs                  wit_bindgen entry points (execute + dialog hooks)
  src/entries.rs              the five entries
  src/reads.rs                typed wrappers over the host commands the plugin may call
  src/geom.rs                 2D/3D helpers: resampling, contour similarity, point-in-poly
  src/corners.rs              outside-corner classification (exact host geometry only)
  src/dxf.rs                  DXF R20xx ASCII rewriter: routes mark contours to layer "3"
```

## How the tools stay sheet-metal-correct

Everything is decided from exact host queries — no heuristics on vertex coordinates:

- **Cut / Mark** find the sheet face the sketch lies on (the wide panel face coplanar with the
  sketch plane), cut inward from it, and (for Mark) verify the profile stays strictly inside
  the face material via the face's boundary loops and `inspect.classify_points`.
- **Corner Round / Chamfer** accept only edges that are true flat-outline corners: length ≈
  sheet thickness, each end on exactly one panel's two wide faces, the vertex meeting exactly
  three faces (a fold vertex meets the bend faces and is refused), the outline turning there,
  and a `classify_points` probe confirming the material sits inside the corner's wedge.
  Rejected picks name the reason (`corner 2 (edge 22): it is on a fold …`).
- **Export Marked DXF** re-exports through the host (`sheet.export_dxf`), samples each pocket
  entity, and moves an entity to layer `3` only when its whole sample cloud lies within 0.03
  file-units of a remembered mark contour and no other contour is closer.
