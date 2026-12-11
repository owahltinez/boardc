# boardc Architecture & Invariants

`boardc` is a headless native Rust PCB compiler built around `viahop` (in-memory, no Specctra DSN/SES round-trip), `clipper2-rust` (exact 2D polygon booleans/offsetting), and `gerber-types`/`gerber_parser` (native RS-274X + independent verification).

## 1. Canonical Units & Coordinate Frame
- **Internal unit**: `pub type Nm = i64` (nanometers). `1 mm = 1_000_000 nm`, `1 um = 1_000 nm`.
- **Canonical Board Frame**: Right-handed mathematical 2D plane: `+X` right, `+Y` UP, CCW rotation positive in degrees (`0..360`). This matches Gerber RS-274X, Excellon, and `viahop`.
- **Local Footprint Frame**: Authored as viewed from the TOP (`F.Cu`), right-handed `+X` right, `+Y` UP, CCW positive.
- **Top placement (`Side::Top`)** at `(cx, cy)` with `rot_deg`:
  - `x = cx + lx * cos(rot) - ly * sin(rot)`
  - `y = cy + lx * sin(rot) + ly * cos(rot)`
- **Bottom placement (`Side::Bottom`)** at `(cx, cy)` with `rot_deg`:
  - Physically flips the component across the local X-axis (`ly' = -ly`, keeping `lx' = lx`, matching KiCad's flip convention when mapped into Y-up), then rotates CCW by `rot_deg`:
    - `x = cx + lx * cos(rot) + ly * sin(rot)`
    - `y = cy + lx * sin(rot) - ly * cos(rot)`
  - Pad layer remaps `Top <-> Bottom` (`F.Cu <-> B.Cu`, `F.Mask <-> B.Mask`, `F.Paste <-> B.Paste`, `F.Silk <-> B.Silk`, `F.CrtYd <-> B.CrtYd`).
- **KiCad Boundary Transform (`src/kicad_io.rs` and `src/kicad_export.rs` ONLY)**:
  - KiCad uses Y-down `(x_k, y_k)` and CCW-on-screen rotation `rot_k`.
  - Mapping KiCad -> Board (Y-up): `(x_b, y_b) = (x_k, -y_k)`. Under `y_b = -y_k`, a KiCad CCW screen rotation `rot_k` maps directly to Board CCW rotation `rot_b = rot_k`.
  - Check on KiCad F.Cu: local `(lx_k, ly_k)` -> local board `(lx_b, ly_b) = (lx_k, -ly_k)`. KiCad rotates `(1, 0)` by `+90°` to `(0, -1)` (up on screen), which in Board Y-up is `(0, +1)` = `+90°` CCW.
  - Check on KiCad `.kicad_pcb` placed footprints on `B.Cu`: inside `.kicad_pcb`, KiCad already stores each pad's local `(at lx_k ly_k)` in its flipped state, whereas `.kicad_mod` library files store unflipped `F.Cu` local coordinates.

## 2. Module Map
- `src/ir.rs`, `src/spec.rs`, `src/footprints.rs`, `src/footprints_extra.rs`: Canonical data types (`Nm`, `Pt`, `BBoxNm`, `Side`, `LayerDef`, `Stackup` with `dielectric_nm`/`dielectric_er`/`dielectric_loss_tangent`, `PadDef` with `drill_nm`/`drill_size_nm`, `PadShape`, `FootprintDef`, `Placement`, `Keepout`, `PourSpec`, `FilledPour`, `Track`, `Via`, `NetDef`, `NetClass`, `DesignRules`, `Constraints`, `ImpedanceRule`, `DiffPairRule`, `BoardIr`), JSON/TOML `BoardSpec` serde model, and parametric IPC-7351 footprint generators (`0201`-`2512`, `SOIC`, `LQFP`, `BGA`, `QFN`, `SOT23`, single/multi-row `PinHeader`, `MountingHole`, `Fiducial`).
- `src/impedance.rs`: Zero-dependency analytical transmission-line solver (microstrip, embedded microstrip, symmetric/offset stripline, edge-coupled differential pairs, reference-plane resolution, and integer-bisection target-impedance width synthesis).
- `src/electrical.rs`: Zero-dependency IPC-2152 current-capacity (trace width and via/THT barrel ampacity with board-thickness, copper-weight, and thermal-plane proximity modifiers) and IPC-2221B Table 6-1 voltage clearance/creepage solvers.
- `src/geom.rs`, `src/shapes.rs`, `src/poly_index.rs`: Exact 2D geometry on `Nm` / `f64` (point/segment/capsule/polygon distances, transforms, polygon area, point-in-polygon, rounded-rect/oval polygon approximation, flat-grid polygon indexing, Clipper2 conversion helpers).
- `src/kicad_io.rs`, `src/kicad_import.rs`, `src/kicad_lib.rs`, `src/kicad_pcb.rs`, `src/kicad_net.rs`, `src/kicad_pro.rs`: Single-boundary KiCad project importer (`import_kicad_project` / `boardc import-kicad`) ingesting `.kicad_pcb`, `.kicad_pro`, `.net`/`.kicad_net`, and `.pretty`/`.kicad_mod` libraries into a standalone native `BoardSpec` (reusing `viahop::sexp`), keeping core `BoardSpec` lowering 100% KiCad-free and filesystem-free.
- `src/zones.rs`, `src/stitch.rs`, `src/teardrops.rs`: `clipper2-rust` 2D polygon copper pour filler (priority order, edge clearance, keepouts, other-net antipads, solid vs thermal reliefs, dead-island pruning, sliver pruning) + copper-graph island/choke/neck-width analyzer, configurable plane/perimeter via stitching (`ViaStitchSpec`) with choke avoidance, and DRC-clean pad/via copper teardrop fillets (`TeardropConfig` / `Teardrop`).
- `src/drc.rs`, `src/drc_teardrops.rs`, `src/drc_mask.rs`, `src/drc_mask_bridge.rs`, `src/drc_silk.rs`, `src/drc_impedance.rs`, `src/drc_electrical.rs`, `src/drc_voltage.rs`: Exact continuous DRC engine over full `BoardIr` (clearances, IPC-2221B `VoltageCtx` voltage clearance/creepage integrated into copper/drill DRC, IPC-2152 trace and via-transition current capacity, solder-mask-to-copper and minimum mask bridge/sliver `min_mask_bridge_nm` -> `SolderMaskBridge`, silkscreen-to-mask/edge/overlap and text/auto-refdes height/stroke (`silk_to_silk_nm` -> `SilkOverlap`, `min_silk_text_height_nm` -> `SilkTextHeight`, `min_silk_stroke_nm` -> `SilkStrokeWidth`), hole-to-hole, drill-to-copper, edge clearance, annular ring, keepouts, courtyards, opens across tracks+vias+filled pours, controlled impedance and reference-plane split crossings, electrical constraints) + spatial hotspot clusterer.
- `src/route.rs`, `src/route_spans.rs`, `src/route_diff.rs`, `src/route_diff_geom.rs`: Coupled multi-layer differential-pair router (45-degree mitered parallel trunks + symmetric paired vias), direct in-memory `BoardIr -> viahop::Board` bridge (zero DSN/SES serialization), `viahop::route_board` invocation, per-span-group phased routing and post-route blind/buried/stacked via synthesis (`rules.via_spans` / `net_classes.*.via_layers`), incremental `--reroute-nets` support, and route writeback into `BoardIr`.
- `src/preflight.rs`: Sub-second pre-routing feasibility gate combining courtyard/keepout/edge/cap-proximity/zone-choke checks with `viahop::run_preflight`.
- `src/place.rs`, `src/place_floorplan.rs`, `src/place_legalize.rs`, `src/place_vias.rs`: Wirelength-driven global floorplanner (force-directed + simulated annealing for `unplaced` / `--floorplan`), deterministic placement legalizer (courtyards, keepouts, edge clearance, opposite-side BGA shadow, `cap_proximity`), and power-via / thermal-array solver (supporting through-hole and blind/buried/microvia spans without sealing BGA rows or pinching pours).
- `src/pipeline.rs`: Staged compiler (`place -> power-via -> preflight -> route -> zones -> drc -> fab/svg`) with content-hash stage caching in `.boardc-cache/`.
- `src/fab.rs`, `src/fab_bom.rs`, `src/fab_cpl_check.rs`, `src/fab_zip.rs`, `src/fab_ipc356.rs`, `src/fab_ipc2581.rs`: Native RS-274X/Gerber X2 (`gerber-types`, including `V_Score.gbr`), Excellon drills (separate PTH, NPTH, and blind/buried span `.drl` files), configurable BOM/CPL CSV presets/templates (`jlcpcb`, `pcbway`, `macrofab`, `ipc`, `[fab]` custom columns), LCSC library CPL pose verification (`--cpl-check`), deterministic PKZIP 2.0 Gerber bundling (`--zip`), IPC-D-356A test netlist (`--ipc356`), IPC-2581B XML (`--ipc2581`), and optional 3D STEP export (`--step`).
- `src/panel.rs`, `src/panel_tabs.rs`: Deterministic manufacturing panelization (`boardc panel`) supporting V-score grids and `clipper2-rust` mouse-bite tab-routed arrays with rails, tooling holes, asymmetric fiducials, and full per-copy net/refdes/constraint isolation.
- `src/step.rs`, `src/step_brep.rs`, `src/step_writer.rs`: Zero-dependency ISO 10303-21 STEP AP214 3D B-Rep solid and assembly exporter (PCB substrate with cutouts and analytic circular/slotted drill holes, plus Top/Bottom component extrusions from `height_nm`).
- `src/svg.rs`, `src/schematic.rs`, `src/schematic_extract.rs`, `src/schematic_layout.rs`: Zero-dependency 2D SVG renderer for copper layers, board outline, pads/vias/pours, DRC hotspot overlays, and visual schematic SVGs (`SvgView::Schematic`) with subcircuit grouping, orthogonal local-net routing, and net flags.
- `src/kicad_export.rs`: Pure-file `.kicad_pcb` + `.kicad_pro` exporter (exposing `boardc export-kicad`).
- `src/verify.rs`: Independent pure-Rust verification engine: re-parses generated Gerbers via `gerber_parser` + Excellon parser, validates bounds, drills, polarity, and netlist connectivity/shorts with zero subprocesses.
- `src/main.rs`: CLI (`boardc build`, `preflight`, `place`, `route`, `tune`, `zones`, `stitch`, `teardrops`, `erc`, `drc`, `impedance`, `fab`, `step`, `svg`, `schematic`, `verify`, `import-kicad`, `export-kicad`, `dump-spec`, `skill`).

## 3. Verification Philosophy (No Bug-Compatibility)
- Never require exact polygon vertex parity with KiCad or emulate KiCad quirks, and never shell out to external EDA binaries.
- Permanent verification inspects the *emitted Gerber and Excellon files themselves* via an independent parser (`gerber_parser` + Excellon parser), checking netlist connectivity, shorts, bounds, drills, and bottom-side alignment.
- KiCad `.kicad_pcb` import and export are pure file conversions (`import-kicad` / `export-kicad`), keeping external tools strictly opt-in outside `boardc`.
