# boardc

Headless native Rust PCB compiler built around [`viahop`](https://github.com/owahltinez/viahop) (in-memory autorouting with zero Specctra DSN/SES round-trips), `clipper2-rust` (exact 2D polygon zone filling and choke analysis), and `gerber-types` / `gerber_parser` (native RS-274X Gerber, Excellon drill, BOM/CPL export, and independent Gerber-level verification).

## Install & Build

```bash
# Install from crates.io
cargo install boardc

# Install the embedded agent skill into ~/.agents/skills/boardc/SKILL.md
boardc skill install

# Or build from source
cargo build --release
cargo test --release
cargo clippy --all-targets -- -D warnings
```

Prebuilt CLI binaries are also available on [GitHub Releases](https://github.com/owahltinez/boardc/releases).

For coding agents, run `boardc skill install` (or read [SKILL.md](SKILL.md) directly).

## Architecture

- **Canonical Coordinates & Units**: Integer nanometers (`Nm = i64`, `1 mm = 1_000_000 nm`) in a right-handed 2D frame (`+X` right, `+Y` up, CCW rotation positive). Bottom-side placements flip across local `X` (`ly' = -ly`) before rotating CCW by `rot_deg` and remapping `Top <-> Bottom` layers. KiCad Y-down conversion is isolated strictly at the import (`src/kicad_io.rs`) and export (`src/kicad_export.rs`) file boundaries.
- **Core IR & Parametric Footprints** (`src/ir.rs`, `src/spec.rs`, `src/spec_serde.rs`, `src/spec_expand.rs`, `src/footprints.rs`, `src/footprints_extra.rs`, `src/geom.rs`, `src/shapes.rs`, `src/poly_index.rs`): Self-contained JSON/TOML `BoardSpec` and canonical `BoardIr` with zero external file references, IPC-7351 parametric footprints (`0201`/`0402`/`0603`/`0805`/`1206`/`1210`/`2010`/`2512`, `SOIC`, `LQFP`, `BGA`, `QFN`, `SOT23`, single/multi-row `PinHeader`, plated/unplated `MountingHole`, `Fiducial`) with IPC/JEDEC default `height_nm` (overridable per footprint or placement), slotted/oval pad drills (`drill_size_nm`), custom footprints with 3D `models`, `pin_names` aliases, `[nets]` shorthand pin arrays, reusable `[subcircuits.<Name>]` / `[[instances]]` blocks, and exact continuous 2D shape distance primitives with flat-grid polygon indexing.
- **Placement, Global Floorplanning & Power Vias** (`src/place.rs`, `src/place_floorplan.rs`, `src/place_floorplan_opt.rs`, `src/place_legalize.rs`, `src/place_vias.rs`): Deterministic wirelength-driven global floorplanner (for `unplaced = true` / omitted `pos` or `--floorplan`) + placement legalizer (courtyards, keepouts, edge clearance, BGA shadow rules, decoupling-capacitor proximity) and power-via / thermal-array solver supporting blind/buried/microvia spans without sealing BGA channels or pinching pours.
- **Zone Filler, Via Stitching, Teardrops & Choke Analysis** (`src/zones.rs`, `src/stitch.rs`, `src/teardrops.rs`): Priority-ordered Clipper2 copper pours with edge/keepout/antipad clearances (round and slotted drills), thermal reliefs, dead-island and sliver pruning, copper-graph split-pour and narrow-neck choke detection, automatic grid/staggered/perimeter via stitching (`[[via_stitching]]` / `boardc stitch`) with choke avoidance, and DRC-clean copper teardrops (`[teardrops]` / `boardc teardrops`).
- **Controlled Impedance Solver & Stackup Metadata** (`src/impedance.rs`, `src/ir.rs`, `src/fab_job.rs`): Per-dielectric `dielectric_er` and `dielectric_loss_tangent` round-tripped through KiCad `.kicad_pcb` (including multi-ply `addsublayer` series averaging) and emitted to `<name>-job.gbrjob`, plus a zero-dependency analytical solver for microstrip, embedded microstrip, symmetric/offset stripline, and edge-coupled differential pairs (forward `Z0`/`Zdiff`/`Zeven`/`Zodd`/delay and inverse `--target-ohm` width synthesis via `boardc impedance`).
- **Continuous DRC & Hotspot Clusterer** (`src/drc.rs`, `src/drc_teardrops.rs`, `src/drc_mask.rs`, `src/drc_mask_bridge.rs`, `src/drc_silk.rs`, `src/drc_impedance.rs`, `src/electrical.rs`, `src/drc_electrical.rs`, `src/drc_voltage.rs`): Continuous `Nm` DRC across clearances, IPC-2152 trace and via-transition current capacity (`max_current_ma`, `max_temp_rise_c` -> `current_capacity`, `via_current_capacity`), IPC-2221B voltage clearance/creepage (`voltage_v`, `min_voltage_v` -> `voltage_clearance`), optional solder-mask-to-copper clearance (`rules.mask_to_copper_nm` -> `solder_mask_to_copper`) and solder-mask bridge/sliver width (`rules.min_mask_bridge_nm` -> `solder_mask_bridge`), opt-in silkscreen rules (`rules.silk_to_mask_nm` -> `silk_over_copper`, `rules.silk_to_edge_nm` -> `silk_edge_clearance`, `rules.silk_to_silk_nm` -> `silk_overlap`, and text/auto-refdes `rules.min_silk_text_height_nm` -> `silk_text_height`, `rules.min_silk_stroke_nm` -> `silk_stroke_width`), Z-height mechanical clearance (`rules.max_top_height_nm`/`max_bottom_height_nm` and Z-bounded keepouts `kind = "height"` / `max_height_nm` -> `height_clearance`), dangling copper (`track_dangling`/`via_dangling`), hole-to-hole and drill-to-copper (round and slotted drills), edge clearance, annular ring, keepouts, courtyards, connectivity across tracks/vias/filled pours, controlled impedance (`impedance_mismatch`) and opt-in reference-plane split crossings (`plane_split_crossing`), and length/match/differential-pair (`diff_pair_skew`/`diff_pair_gap`)/via-count (`min_vias`/`max_vias`)/proximity/BGA-shadow constraints, grouped into spatial and shared-object hotspots.
- **In-Memory Routing, Length Tuning & Preflight** (`src/preflight.rs`, `src/route.rs`, `src/route_spans.rs`, `src/route_diff.rs`, `src/erc.rs`, `src/tune.rs`): Sub-second pre-routing feasibility gate (including native ERC for `pin_types` including `open_collector`/`open_drain`, `open_emitter`, `free`, KiCad `.net` `(libparts)`/`(pintype)` import, `[nets.<NAME>] power_driven`, and KiCad `unconnected-(...)` intentional no-connects), coupled multi-layer differential-pair router (45-degree mitered parallel trunks and symmetric paired vias), direct in-memory `BoardIr -> viahop::Board` bridge with outer-layer `mask_to_copper_nm` clearance, blind/buried/microvia span-phased autorouting and post-route via span synthesis (`rules.via_spans` / `net_classes.*.via_layers`), post-route dead-end stub pruning, incremental `--reroute-nets`, bounded `--repair-passes` hotspot auto-repair (geometric, pour-split `open_net`/`zone_choke`, `max_length`, and `max_vias` violations under strict `--timeout` budget reservation and per-pass capping), and automatic DRC-clean trombone meandering for `constraints.match_groups` and `constraints.diff_pairs` (`boardc tune` or `--no-tune` on `route`/`build`).
- **Staged Compiler Pipeline** (`src/pipeline.rs`): Content-hashed stage caching in `.boardc-cache/` (`place -> power-via -> preflight -> route -> zones -> drc -> fab/svg`).
- **Manufacturing & Visual Outputs** (`src/fab.rs`, `src/fab_bom.rs`, `src/fab_cpl_check.rs`, `src/fab_zip.rs`, `src/fab_ipc356.rs`, `src/fab_ipc2581.rs`, `src/panel.rs`, `src/step.rs`, `src/svg.rs`, `src/schematic.rs`): Native RS-274X/Gerber X2 copper, mask, paste, silkscreen (clipped to solder mask), `Edge.Cuts`, and `V.Score` (`V_Score.gbr`), metric Excellon PTH/NPTH (`G85` routed slots included) and blind/buried span drills, deterministic Gerber upload ZIP bundling (`--zip`), configurable BOM/CPL presets (`jlcpcb`, `pcbway`, `macrofab` with mil coordinates & mm component size, `ipc`) and `[fab]` custom templates, IPC-D-356A bare-board test netlists (`--ipc356`), single-file IPC-2581B XML packages (`--ipc2581`), V-score and mouse-bite tab-routed board panelization (`boardc panel`), native ISO 10303-21 STEP AP214 3D mechanical assemblies (`boardc step` and `boardc fab --step`), zero-dependency 2D SVGs with optional DRC hotspot overlays, and logical visual schematic SVGs (`boardc schematic` / `boardc svg --view schematic`).

## Verification Philosophy

`boardc` has zero external binary dependencies (it never shells out to `kicad-cli` or `gerbv`) and never chases KiCad bug-compatibility:

- **Native Fab Verification (`src/verify.rs`)**: Re-parses every emitted Gerber via `gerber_parser`, parses PTH/NPTH and blind/buried Excellon `.drl` files independently, verifies bounds and 1-to-1 drill counts/diameters/positions, and reconstructs copper islands per layer with full `%LPD*%` / `%LPC*%` polarity replay and PTH barrel connectivity to verify zero shorts and zero opens against the `BoardIr` netlist.
- **KiCad File Interop (`import-kicad` / `export-kicad`)**: Single-boundary project importer (`boardc import-kicad`) ingests a KiCad project directory or `.kicad_pcb`/`.kicad_pro`/`.net`/`.pretty`/`.kicad_mod` files into one standalone native `BoardSpec` TOML/JSON, and `boardc export-kicad` writes `.kicad_pcb` + `.kicad_pro` as pure files for external inspection.

## CLI Subcommands

```text
boardc build <INPUT> [--out-dir <DIR>] [--cache-dir .boardc-cache] [--no-cache] [--fail-on-preflight] [--floorplan] [--reroute-nets NET,...] [--repair-passes <N>] [--no-tune] [--json]
boardc preflight <INPUT> [--ignore NET,...] [--json]
boardc place <INPUT> [-o <OUT_BOARD_JSON>] [--power-vias] [--floorplan] [--floorplan-iters <N>] [--floorplan-seed <U64>] [--json]
boardc route <INPUT> [-o <OUT_BOARD_JSON>] [--reroute-nets NET,...] [--via-at-smd] [--no-tune] [--json]
boardc tune <INPUT> [-o <OUT_BOARD_JSON>] [--only NET,...] [--ignore NET,...] [--json]
boardc zones <INPUT> [-o <OUT_BOARD_JSON>] [--report <REPORT_JSON>]
boardc stitch <INPUT> [-o <OUT_BOARD_JSON>] [--net <NET>] [--mode grid|staggered|perimeter] [--pitch-mm <MM>] [--edge-offset-mm <MM>] [--clearance-mm <MM>] [--via-dia-mm <MM>] [--via-drill-mm <MM>] [--layers <L1,L2>] [--untented] [--no-refill] [--json]
boardc teardrops <INPUT> [-o <OUT_BOARD_JSON>] [--length-ratio <F>] [--width-ratio <F>] [--max-length-mm <MM>] [--max-width-mm <MM>] [--no-pads] [--no-vias] [--no-refill] [--json]
boardc erc <INPUT> [--json]
boardc drc <INPUT> [--json]
boardc impedance <INPUT> [--layer <LAYER>] [--ref-layer <L1,L2>] [--net <NET>|--class <CLASS>|--diff-pair <NAME>] [--width-nm <NM>|--width-mm <MM>] [--gap-nm <NM>|--gap-mm <MM>] [--target-ohm <OHM>] [--diff] [--json]
boardc fab <INPUT> -o <FAB_DIR> [--no-clip-silk] [--no-auto-refdes] [--auto-refdes rotate|upright|off] [--refdes-stroke-nm <NM>] [--bom-format jlcpcb|pcbway|macrofab|ipc] [--cpl-format jlcpcb|pcbway|macrofab|ipc] [--cpl-preset-offsets|--no-cpl-preset-offsets] [--cpl-check <FOOTPRINTS_JSON>] [--zip] [--ipc356] [--ipc2581] [--step] [--json]
boardc panel <INPUT> [-o <OUT_BOARD_JSON>] [--rows 2] [--cols 2] [--mode vscore|tabs] [--spacing-mm <MM>] [--rail-mm 5.0] [--rail-sides top-bottom|left-right|all|none] [--tab-width-mm 4.0] [--tabs-per-edge 2] [--mouse-bite-drill-mm 0.5] [--mouse-bite-pitch-mm 0.8] [--tooling-hole-mm 2.0] [--no-tooling-holes] [--no-fiducials] [--json]
boardc step <INPUT> -o <OUT_STEP> [--no-drills] [--vias] [--include-dnp] [--default-height-mm <MM>] [--json]
boardc svg <INPUT> -o <OUT_SVG_OR_DIR> [--view top|bottom|assembly-top|assembly-bottom|drill-map|schematic] [--layer <LAYER>] [--no-hotspots]
boardc schematic <INPUT> -o <OUT_SVG>
boardc verify <INPUT> --fab-dir <FAB_DIR> [--json]
boardc import-kicad <DIR_OR_FILE> [--pcb <PCB>] [--pro <PRO>] [--net <NET>] [--footprint-lib <PATH>]... [--size-mm <WxH>] [--format toml|json] [-o <OUT_SPEC>] [--json]
boardc export-kicad <INPUT> -o <OUT_KICAD_PCB> [--no-pro]
boardc dump-spec [-i <SPEC>] [--format toml|json] [-o <OUT>]
boardc skill <install|uninstall|show> [--to <DIR>]
```

## Native BoardSpec Format (TOML/JSON)

`boardc` subcommands operate exclusively on self-contained `.toml` or `.json` `BoardSpec` files and compiled `BoardIr` JSON (ingest KiCad projects once via `boardc import-kicad`). Use `boardc dump-spec --format toml` to generate a starter spec:

```toml
name = "example"
title = "Example Rev A1"
revision = "A1"
size_nm = [30000000, 20000000]

[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"

[[layers]]
name = "B.Cu"
kind = "plane"
side = "bottom"

[footprints.C_0402]
kind = "chip2_pin"
package = "0402"

[[placements]]
refdes = "C1"
footprint = "C_0402"
value = "100nF"
pos = { x = 10000000, y = 10000000 }
rot_deg = 90.0
side = "top"
# allow_edge_overhang = true # skip courtyard-to-edge DRC for edge-mating connectors (pads still checked)
pin_nets = { "1" = "VCC", "2" = "GND" }

[[pours]]
name = "GND_BOT"
net = "GND"
layer = "B.Cu"
# min_neck_nm = 250000 # optional advisory narrow-neck threshold (0 disables; default 2x pour min_width_nm / net track width)
outline = [
  { x = 0, y = 0 },
  { x = 30000000, y = 0 },
  { x = 30000000, y = 20000000 },
  { x = 0, y = 20000000 },
]

[[graphics]]
kind = "text"
layer = "F.SilkS"
text = "EXAMPLE\nREV A1"
pos = { x = 15000000, y = 17000000 }
height_nm = 650000
stroke_nm = 150000

[fab]
auto_refdes = "upright" # false / "off" suppresses auto refdes & pin-1 dots; "rotate" (default)
refdes_height_nm = 800000 # >= 100000 nm (0.10 mm), default 700000
refdes_stroke_nm = 150000 # >= 10000 nm (0.01 mm), default 120000
```
