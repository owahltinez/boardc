---
name: boardc
description:
  Headless native Rust PCB compiler for designing, placing, routing, zone-filling,
  checking DRC, exporting Gerbers/Excellon/BOM/CPL and SVGs, and verifying PCBs
  from TOML/JSON BoardSpec files or imported KiCad boards without a GUI. Use when
  compiling or iterating on PCB layouts, running preflight or DRC hotspot analysis,
  legalizing component placement or power vias, filling copper pours, rerouting
  specific nets, or generating and verifying manufacturing outputs.
license: MIT
---

# boardc

Headless PCB compiler (`place -> power-via -> preflight -> route -> zones -> drc -> fab/svg`) with `viahop` embedded in-process, Clipper2 zone filling, exact nanometer DRC, and independent Gerber/Excellon verification.

Use `boardc <subcommand> --help` for exhaustive flags and `boardc dump-spec --format toml` for a complete starter spec.

## Coordinate Frame & Units

Do not apply KiCad Y-down or millimeter assumptions when editing `BoardSpec` or `BoardIr`:

- All lengths and coordinates are integer nanometers (`Nm = i64`, `1 mm = 1_000_000 nm`, `1 um = 1_000 nm`).
- Coordinates are right-handed Y-up (`+X` right, `+Y` up) with counter-clockwise rotation positive in degrees (`0..360`).
- Bottom-side placements (`side = "bottom"`) flip across local `X` (`ly' = -ly`) before rotating CCW by `rot_deg` and remapping `F.* <-> B.*`.
- KiCad Y-down conversion happens automatically only at `import-kicad` and `export-kicad`.

## Agent Iteration Loop

1. **Create or import a board**:
   ```sh
   boardc dump-spec --format toml -o board.toml
   # Or import an entire KiCad project directory (or .kicad_pcb / .net / .kicad_pro + .pretty libs) once into a standalone BoardSpec:
   boardc import-kicad path/to/kicad_project/ -o board.toml
   ```
   Every other subcommand operates strictly on self-contained native `.toml`/`.json` `BoardSpec` files or compiled `BoardIr` JSON.

2. **Run sub-second preflight before routing**:
   ```sh
   boardc preflight board.toml --json
   ```
   Fix hard blockers (`layout_violations`, `zone_chokes`, `sealed_pads`, `blocked_nets`, `fixed_violations`, `erc_violations`) before spending time on routing.

3. **Compile with stage caching**:
   ```sh
   boardc build board.toml --out-dir out --fail-on-preflight --json
   ```
   Outputs go to `out/` (`<name>.board.json`, `out/fab/`, `out/svg/`). Unchanged stages reuse `.boardc-cache/`.
   - Mark movable components `locked = false` to let the legalizer resolve courtyard overlaps, BGA shadows, keepouts, and `cap_proximity` rules. Omit `pos` (or set `unplaced = true`) on `[[placements]]` for wirelength-driven global floorplanning from scratch, or pass `--floorplan` to `boardc place` / `boardc build` to re-floorplan all unlocked components.
   - Pass `--via-at-smd` for POFV via-in-pad fanout on dense BGAs and `--repair-passes <N>` to run bounded post-route hotspot auto-repair (geometric, pour-split `open_net`/`zone_choke`, `max_length`, and `max_vias` violations) with strict `--timeout` budget reservation and per-pass capping.

4. **Triage DRC hotspots and iterate narrowly**:
   - Read `drc.hotspots` from the `--json` report (grouped by shared root-cause item and spatial proximity) and inspect `out/svg/*_top.svg` / `*_bottom.svg` (hotspot overlays are enabled by default).
   - After fixing a constraint or net, reroute only affected nets while freezing the rest:
     ```sh
     boardc build board.toml --out-dir out --reroute-nets CLK,CS --reroute-pad-mm 4.0 --json
     ```

5. **Verify manufacturing files independently**:
   ```sh
   boardc verify out/board.board.json --fab-dir out/fab --json
   ```
   `verify` re-parses the emitted RS-274X Gerbers and Excellon drills (PTH, NPTH, and blind/buried spans), replays polarity, and checks zero opens/shorts against the netlist with zero external subprocesses. Use `boardc export-kicad out/board.board.json -o out/board.kicad_pcb` if you want a KiCad file for external inspection.

## Stage Commands

Run individual stages when debugging one pass in isolation:

```sh
boardc place board.toml -o placed.json --floorplan --power-vias --json
boardc route placed.json -o routed.json --ignore GND,VCC --threads 4 --json
boardc tune routed.json -o tuned.json --json
boardc zones tuned.json -o filled.json --report zones.json
boardc stitch filled.json -o stitched.json --net GND --mode perimeter --pitch-mm 2.5 --json
boardc teardrops stitched.json -o td.json --json
boardc erc board.toml --json
boardc drc filled.json --json
boardc impedance board.toml --layer F.Cu --target-ohm 50 --json
boardc fab filled.json -o fab_out --assembly --drill-map --drill-report --zip --ipc356 --ipc2581 --bom-format jlcpcb --cpl-format jlcpcb --step --json
boardc panel filled.json -o panel.json --rows 2 --cols 2 --mode vscore --rail-mm 5.0 --json
boardc step filled.json -o board.step --json
boardc svg filled.json -o preview_top.svg --view top
boardc svg filled.json -o assembly_top.svg --view assembly-top
boardc svg filled.json -o drill_map.svg --view drill-map
boardc svg filled.json -o schematic.svg --view schematic
boardc schematic board.toml -o schematic.svg
boardc svg filled.json -o preview_in1.svg --layer In1.Cu
```

## Spec Quick Reference

- Parametric footprints supported natively: `chip2_pin` (`0201`/`0402`/`0603`/`0805`/`1206`/`1210`/`2010`/`2512`), `soic` (SOIC/SOP/TSSOP/MSOP with optional `ep_width_nm`/`ep_height_nm`), `lqfp` (optional `ep_nm`), `qfn` (and `soic`/`lqfp` accept optional `ep_paste_grid = [cols, rows]` and `ep_paste_ratio`, defaulting to `[2, 2]` and `0.60` when segmented), `bga` (`ball_dia_nm` defaults pad diameter to `0.8x` ball clamped to `[120um, pitch - 100um]`; optional `pad_dia_nm` overrides verbatim, plus optional `mask_margin_nm`/`paste_margin_nm`), `sot23`, `pin_header` (single or multi-row via `rows` and optional `row_pitch_nm`), `mounting_hole` (plated THT via `pad_dia_nm` or unplated NPTH, optional `keepout_dia_nm`), `fiducial` (`pad_dia_nm`, `mask_dia_nm`), plus `custom` pads (including slotted/oval drills via `drill_size_nm = [w, h]` exported as Excellon `G85` slots)/courtyards/graphics/keepouts/3D `models`.
- Parametric footprint 0-deg orientations (local Y-up frame) & JLCPCB CPL offsets: JLCPCB 0-deg orientation is per LCSC C-number's library footprint, not per package family, so verify each LCSC part (or check via `boardc fab --cpl-check <footprints.json>`). `chip2_pin` has Pin 1 left `(-X, 0)`, Pin 2 right `(+X, 0)` (for polarized diodes/LEDs, match polarity by electrical function (cathode/anode), NOT by pad number; e.g. LCSC `C2286` has pad 1 = anode at `+X`, whereas `chip2_pin` Pin 1 is at `-X`); `sot23(3)` is horizontal with Pin 1 bottom-left `(-0.95, -1.10)`, Pin 2 bottom-right `(+0.95, -1.10)`, Pin 3 top-center `(0, +1.10)` (per-LCSC: `-BR` needs `+270 deg`, applied by opt-in `--cpl-preset-offsets` / `[fab] cpl_preset_offsets = true` on `jlcpcb`, but the same per-part caveat still applies even with `--cpl-preset-offsets`); `sot23(5)`/`sot23(6)` are horizontal with Pin 1 bottom-left `(-0.95, -1.10)`, pins `1..3` on `-Y` and `4..5`/`4..6` on `+Y` (per-LCSC: check library footprint suffix: `-BL` = `0 deg`, `-BR` = `+270 deg`); `soic` is vertical dual-row with Pin 1 top-left `(-X, +Y)`, pins `1..N/2` down `-Y` and `N/2+1..N` up `+Y` (per-LCSC: typically `+270 deg` for `-BL` or `0 deg` for `-TL`); `lqfp`/`qfn` are square quad CCW with Pin 1 top-left on the `-X` edge (`Left -> Bottom -> Right -> Top`; per-LCSC: typically `+270 deg` for `-BL` LQFP and `0`/`+90`/`+270 deg` for QFN); `bga` puts ball `A1` top-left `(-X, +Y)` with rows stepping `-Y` and cols `+X` (per-LCSC: `0` or `+270 deg`); `pin_header` puts THT Pin 1 at `(0, 0)` with rows stepping `+X` and pins `-Y`.
- Named pin aliases, shorthand nets & subcircuits: define `pin_names = { ALIAS = "1", VDD = ["A1", "B2"] }` on any footprint, write `[nets]` as shorthand arrays (`SWO = ["U1.PB5", "P1.SWO"]`), and author reusable `[subcircuits.<Name>]` blocks instantiated via `[[instances]]` (`subcircuit`, `prefix`, optional `refdes_map`, `ports`, `pos`, `rot_deg`, `side`) with recursive nesting, private net scoping, and constraint rewriting.
- KiCad project import (`boardc import-kicad`): run `boardc import-kicad <dir-or-file> [--pcb ...] [--pro ...] [--net ...] [--footprint-lib <dir-or-mod>]... [--size-mm WxH] -o board.toml` once at the boundary to ingest `.kicad_pcb`, `.kicad_pro`, `.net`/`.kicad_net` (including `(libparts)`/`(node ... (pintype ...))` electrical pin types, pin labels, MPN/LCSC, DNP/BOM flags), and `.pretty`/`.kicad_mod` libraries into a single self-contained `BoardSpec` TOML (or JSON via `--format json` / `-o board.json`). `BoardSpec` itself never reads external KiCad files.
- Edge-mating connectors: set `allow_edge_overhang = true` on `[[placements]]` to allow overhanging the outer `board.outline` perimeter (requiring nonzero courtyard overlap with `board.outline`, while still enforcing `ComponentToEdge` against interior `board.cutouts`, plus courtyard-to-courtyard overlap, keepouts, and copper pad and NPTH/THT drill `edge_clearance_nm`).
- Electrical pin types (`pin_types` on `[footprints.<NAME>]` or `[[placements]]`) & net flags: optional `in`, `out`, `bidir`, `tri`, `open_collector` (`open_drain` alias), `open_emitter`, `power_in`, `power_out`, `passive`, `free`, `nc` annotations checked by `boardc erc` and `boardc preflight` (single-pin nets, output/`power_out`/`open_collector`/`open_emitter` conflicts, undriven `in`/`power_in`, unconnected non-`nc` pins, connected `nc` pins). Set `[nets.<NAME>] power_driven = true` on rails fed through passives/connectors; KiCad `unconnected-(...)` nets are treated as intentional `nc`. Both `[nets.<NAME>]` and `[net_classes.<NAME>]` also support optional `max_current_ma`, `max_temp_rise_c` (default `10.0`), `voltage_v`, and `min_voltage_v`, checked by DRC via IPC-2152 trace/via current capacity (`current_capacity`, `via_current_capacity`) and IPC-2221B voltage clearance/creepage (`voltage_clearance`).
- Board metadata & graphics: optional top-level `title` and `revision` populate KiCad `(title_block ...)` and `<name>-job.gbrjob` `"Revision"`; `[[graphics]]` supports `line`, `rect`, `circle`, `poly`, and `text` (multi-line, rotated `rot_deg`, auto-mirrored on `B.*` layers across Gerber, SVG, and KiCad).
- Stackup (`[stackup]`): `thickness_nm`, `finish`, `pofv` (via plugging + filling + capping), `dielectric_nm`, `dielectric_er` (default `4.5`, scalar broadcast or per-gap), and `dielectric_loss_tangent` (default `0.02`, scalar broadcast or per-gap), emitted to `<name>-job.gbrjob` and round-tripped through KiCad `(general)`/`(setup (stackup ...))`. Scope POFV / via-in-pad selectively via optional `via_at_smd = true|false` on `[footprints.<NAME>]` or `[[placements]]` (precedence: placement > footprint > `rules.via_at_smd` / `--via-at-smd`). Query or synthesize widths via `boardc impedance <INPUT> [--layer <L>] [--ref-layer <L1,L2>] [--net|--class|--diff-pair] [--target-ohm <OHM>] [--diff] [--json]`.
- Fabrication silkscreen & assembly CSVs (`[fab]`): `auto_refdes` (`true`/`"rotate"` default, `"upright"` to avoid upside-down labels on both sides, or `false`/`"off"` to suppress auto-generated refdes and pin-1 dots in Gerber/SVG while keeping explicit silkscreen graphics), `refdes_height_nm` (default `700000`, must be `>= 100000`), and `refdes_stroke_nm` (default `120000`, must be `>= 10000`); `bom_preset`/`cpl_preset` (`jlcpcb`, `pcbway`, `macrofab` with `X-Loc`/`Y-Loc` in mils 2dp and `X-Size`/`Y-Size` in mils from footprint bbox, `ipc`), custom `[[fab.bom_columns]]`/`[[fab.cpl_columns]]` (`header`, `field`), `bom_include_dnp`/`cpl_include_dnp`, and opt-in `cpl_preset_offsets` (`false` default; applies default preset offsets such as `+270 deg` for `-BR` parametric `sot23(3)` under `jlcpcb`; verify per LCSC part); set per-footprint or per-placement `cpl_offset_nm` (local Y-up `{ x, y }`, placement overrides footprint) and per-placement `cpl_rotation_offset_deg` when a footprint's origin or orientation differs from the assembly house's library center; override via `boardc fab --no-auto-refdes`, `--auto-refdes <mode>`, `--refdes-stroke-nm <nm>`, `--bom-format <preset>`, `--cpl-format <preset>`, `--cpl-preset-offsets`/`--no-cpl-preset-offsets`, `--cpl-check <footprints.json>` (verifies emitted CPL poses against `{ "<LCSC>": { "<pad>": [x_mm, y_mm] } }` assembly-library 0-deg Y-up pad coordinates before writing outputs, where `<pad>` keys are board footprint pad names matched by electrical function, e.g. cathode/anode, when library pad numbers are inverted), `--zip` (deterministic Gerber+drill+`.gbrjob`+optional `.ipc` bundle), `--ipc356`, `--ipc2581`.
- Board panelization (`boardc panel`): tiles a routed `BoardIr` into a V-score (`--mode vscore`, rectangular boards, `V_Score.gbr` + dashed SVG overlay) or mouse-bite tab-routed (`--mode tabs`, `clipper2-rust` union supporting concave/L-shaped boards) panel with configurable `--rows`, `--cols`, `--spacing-mm`, `--rail-mm`, `--rail-sides`, tooling holes, asymmetric top/bottom fiducials, and isolated `P{idx}_` refdes / `P{idx}/` net namespaces.
- Constraints (`[constraints]`): `max_lengths`, `match_groups` (optional `from_refdes`/`to_refdes` (string or array) for per-target fly-by flight-length matching over routed copper paths, or omit for total net wirelength), `impedance` (single-ended `target_ohm`/`tolerance_pct` by `nets` and/or `net_class`, optional `layers`/`ref_layers`, and opt-in `check_ref_plane` for `impedance_mismatch`/`plane_split_crossing` DRC), `diff_pairs` (coupled multi-layer routing, intra-pair skew tuning via `max_skew_nm` with optional `from_refdes`/`to_refdes` (string or array) for pin-to-pin flight-length skew over routed copper paths instead of total net wirelength, optional `target_zdiff_ohm`/`zdiff_tolerance_pct`/`layers` scoping impedance and reference-plane checks/`ref_layers`/`check_ref_plane`, and `diff_pair_skew`/`diff_pair_gap`/`impedance_mismatch`/`plane_split_crossing` DRC with `width_nm`/`gap_nm` falling back to `NetClass.diff_pair_*`), `cap_proximity`, `min_vias`, `max_vias`, and `bga_shadows`.
- Mask-to-copper, mask bridge, silkscreen & dangling-copper DRC (`[rules]`): optional `mask_to_copper_nm` is enforced during both outer-layer routing and DRC (`solder_mask_to_copper`, imported/exported via `.kicad_pro` `solder_mask_to_copper_clearance`) and optional `min_mask_bridge_nm` checks minimum solder-mask web/sliver width (`solder_mask_bridge`, `.kicad_pro` `solder_mask_min_width`); optional `silk_to_mask_nm` (`silk_over_copper`), `silk_to_edge_nm` (`silk_edge_clearance`), and `silk_to_silk_nm` (`silk_overlap`) check silkscreen clearances across all silkscreen elements, while optional `min_silk_text_height_nm` (`silk_text_height`, `.kicad_pro` `min_text_height` when severity is `"error"`) and `min_silk_stroke_nm` (`silk_stroke_width`, `.kicad_pro` `min_text_thickness` when severity is `"error"`) check silkscreen text height and text stroke width natively across explicit silkscreen `text` graphics and auto-generated refdes; dead-end grid-snap stubs are pruned after routing and remaining dangling tracks/vias are reported as `track_dangling`/`via_dangling`.
- Keepout kinds: `all`, `track`, `via`, `copper` (pours only, allows tracks), `placement`, `height` (Z-bounded via `max_height_nm`, checked as `height_clearance` DRC and honored during `place`), or `custom` (`tracks`/`vias`/`copper`/`placement` booleans). Also set global side ceilings `rules.max_top_height_nm` / `rules.max_bottom_height_nm` and component `height_nm` on `[footprints.<NAME>]` or `[[placements]]` (export 3D assemblies via `boardc step` or `boardc fab --step`).
- Via stitching, teardrops & HDI via spans: configure `[[rules.via_spans]]` (`layers = ["F.Cu", "In1.Cu"]`, optional `via_dia_nm`/`via_drill_nm`/`microvia`) and optional per-class `net_classes.<NAME>.via_layers = ["F.Cu", "In1.Cu"]` for blind, buried, microvia, and stacked HDI via fanout/routing; configure `[[via_stitching]]` (`net`, `mode = "grid"|"staggered"|"perimeter"`, `pitch_nm`, optional `via_dia_nm`/`via_drill_nm`/`clearance_nm`/`edge_offset_nm`/`layers`/`region`, `tented`, `avoid_plane_chokes`) and `[teardrops]` (`enabled`, `pads`, `vias`, `length_ratio`, `width_ratio`, `max_length_nm`, `max_width_nm`), or invoke `boardc stitch` / `boardc teardrops` standalone.
- `boardc` embeds `viahop` statically; you do not need `viahop` installed separately unless you specifically need Specctra `.dsn`/`.ses` Freerouting compatibility.
