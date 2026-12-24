# The AI agent's tool set (MCP): catalogue and measured use cases

Status 2026-12-02. Design plus measurements, written before the assistant is built. Read it with
`docs/research/2026-11-24-ai-assistant-design.md` (the SolidCraft study and the first sketch of a
tool surface): this note keeps that study's transport, gate and undo model, replaces its §3 tool
list with a catalogue checked against today's code, and adds measured use cases where an agent
that iterates beats the automatic tools.

Everything here is a proposal. Nothing in this note is implemented except where it says "exists".

## 0. Summary

- **One MCP server, two fronts.** The same tool schema is served headless (a project folder, no
  window, no scanner) and bridged (a loopback control channel to the open app). The in-app chat
  uses the same server, so a model never has an ability the user lacks.
- **Tools are thin wrappers over one command layer.** The app has no command registry today; the
  `--auto` script steps in `apps/scancraft/src/dev.rs` are already a command vocabulary and are
  the seed for it. Add commands, not tools.
- **63 tools** in six safety classes: Inspect (12, read-only), Judge (7, read-only), Act (39,
  changing or file), Scanner (5, approval only), plus the driver's root shell and friends, which
  are never exposed.
- **Proposed 2026-12-15, not counted above:** section 2.5 lists the owner's requests as tool ideas
  (an AI alignment fallback, manual align tools, AI point placement with synthetic, undoable,
  measurement-excluded points, point cloud repair tools).
- **Measured use cases** (section 4, commit named per number): an agent loop that only reads tool
  output (no ground truth) fixed 2 of the 6 alignments the default gets wrong, but broke 2 that
  the default gets right and worsened 1 — a wall-only judge is unsafe without a fine-detail
  check. On the synthetic scenes it cuts the table with a margin that keeps 0.3–3.5 percentage
  points more of the part on 37 of 43 passes, declining a cut that would delete 80 % of one scan;
  on the real S2 scan the same 0.2 mm margin keeps 50 k flat table points, so the 0.5 mm default
  stands. It did not beat Make Solid's default cell size on three feature scenes, and its metric
  cannot see a lost opening. Reconstruct detail and hole selection remain candidates with
  experiments still to run (4.4–4.6).

## 1. Server shape

### 1.1 Two backends, one schema

```
(A) external agents: Claude Code, Codex, Cursor ...          (B) in-app Assistant panel
            MCP over stdio                                           ACP or OpenAI/Anthropic HTTP
                 │                                                          │
                 ▼                                                          ▼
      scancraft-cli mcp [--project DIR | --connect]  ◄── same tools ──►  scan craft app
                 │  headless: no driver, no window           bridge: loopback + token
                 ▼                                          ▼
      scancraft-project (load/save/rebuild)           apps/scancraft command queue (one job slot)
```

- **Headless** (`scancraft-cli mcp --project DIR`): opens a project folder or `.scancraft` /
  `.scancraftz` file, rebuilds passes without egui, and runs every Inspect/Judge/Act tool. There
  is **no driver and no `device.*`** in this mode. This is milestone 1: external agents get to
  judge and improve a saved project without any window.
- **Bridged** (`scancraft-cli mcp --connect`): a loopback HTTP/JSON queue drained by the running
  app each frame, one random per-launch token in a user-only file, token never in the agent's
  environment (SolidCraft's model, `docs/research/2026-11-24-ai-assistant-design.md` §1.4–1.6).
  Adds `ui.screenshot` and `device.*`.
- **In-app chat**: the panel starts an agent (ACP child) or runs the API tool loop itself, and
  hands it the same MCP server. Every tool request is gated in the app before the command layer
  sees it.

The tool call carries the tab it acts on (`tab` id from `project.inspect`) or is bound to the
chat's tab for the whole turn; a request already past the gate is refused when its turn or tab is
gone (SolidCraft's turn-validity rule).

### 1.2 The command layer this needs first

Today an "action" is a method on `ScanCraftApp` (`app_project.rs::align_auto`, `accept_poses`,
`refine_all`, `merge_passes`, `app.rs::run_tool(Tool)`), settings in `Settings`
(`apps/scancraft/src/app.rs:103`), and long work through `spawn_job` (`app.rs:2705`), which
**silently returns when it is busy** and whose `JobResult` has no request id. That is not enough
for a tool call that must know when *its* result is ready.

Minimum layer (effort S–M each, all in `apps/scancraft` unless noted):

| # | Piece | What it does |
| --- | --- | --- |
| 1 | `commands.rs`: `CommandSpec { id, stage, kind, params: JSON Schema, result: JSON Schema }` | Declared next to each command. `kind ∈ {Read, Preview, Change, File, Destructive, Scanner, Refused}`; the gate reads `kind`, it never guesses from parameter names. |
| 2 | `dispatch(app, id, params) -> Result<Value \| Pending(job_id), Error>` | Sets the matching `Settings` fields, calls the existing method, returns the existing `*_blocked()` reason as an error instead of doing nothing (`align_blocked` `app_project.rs:515`, `refine_blocked` `:1229`, `merge_blocked` `:1258`, `tool_blocked` `app.rs:2512`). |
| 3 | Job ids | `spawn_job` / `spawn_undoable` return an id in `JobResult`; a busy app answers `busy: <label>`; `pending` / `running` tools collect a result after a timeout. |
| 4 | One undo step per message | At turn start push one snapshot `"Assistant: <message>"` and suppress further pushes for the turn (`snapshot` callers `app.rs:2092`, `record_step` `:2133`). `History` keeps up to 200 steps / 2 GiB, and snapshots share layers, so one per turn is cheap (`model.rs:875-878`). |
| 5 | `scancraft-project` crate (M) | Move project load/save and pass rebuild out of `apps/scancraft/src/{project.rs,model.rs}` so the headless server can open a project. Today `app_pipeline.rs` in `scancraft-synth` proves the pipeline runs without egui but is a development crate. |
| 6 | `scancraft-inspect` crate (L) | Signed-offset comparison, sections, offset maps, CPU renderer (`align_ply.rs`'s `render`), worst-places ranking. Section 2.2. |
| 7 | `scancraft-mcp` (M) | JSON-RPC framing, tool dispatch, `PathScope`, `Headless`/`Remote` backends; port the framing from SolidCraft (`crates/mcp/src/server.rs`) with attribution. |

The `--auto` steps are the vocabulary to start from: `stage`, `select`, `align`, `alignall`,
`altnext`/`alt:<n>`, `wallthickness:<mm>`, `accept`, `refine`, `isolate`, `keep`, `merge`, `tool:<name>`, `toolapply`,
`planefind`, `planemargin:<mm>`, `planeisolate:<on|off>`, `removeplane`, `sor:<k>,<sigma>`,
`strays`, `voxel:<mm>`, `cropbox:…`, `fillholes`, `makesolid`, `save`, `export`, `undo`,
`history`, `open`, `import`, `addproject`, `autoorient`, `datumkind`, `scaletrue`. Each becomes a
`CommandSpec` with typed parameters; the steps keep working by calling the commands.

### 1.3 Safety classes

| Class | Rule | Tools |
| --- | --- | --- |
| **Read** | Run without asking; never counted as a change; compact JSON or an image. | every Inspect/Judge tool except `view.render` when it writes a file |
| **Change** | Run in *Auto-allow model edits*; undoable; listed in the turn summary; one undo step per message. | all Clean/Align/Merge/Mesh/Orient edits |
| **File** | **Ask**; path must be inside the server's file scope. | `project.save`, `project.open`, `project.new`, `export`, `import` |
| **Destructive** | **Ask**; removes captured data; `history.jump` backwards past the turn may discard up to 200 steps / 2 GiB (snapshots share layers). | `pass.delete`, `session.clear`, `history.jump` backwards past the turn |
| **Scanner** | Off unless Preferences → AI → "Let the assistant operate the scanner" is on; **Ask on every call, in every mode, never remembered**; clean stop when the turn ends. | `device.connect`, `device.preview.start`, `device.scan.start`, `device.scan.stop`, `device.set_parameter` |
| **Refused** | Not a command at all. | the driver's root shell (`system_cmd`, `download`), register writes, reboot, firmware, laser-plane calibration writes, `settings.*`, AI-pack download, raw recordings |

`device.*` acts only through the app's existing `Connection` and the driver lock; the headless
server has no driver and refuses it. `stop` is always allowed. `docs/HANDOFF.md` §3 applies to the
agent as to any client (one client at a time, never kill a streaming process, end streams via
`close_stream_all`, no mode change without the DSP-reload rules in `device.rs::start_stream`).

### 1.4 Checked against the week-old study

The claims of `docs/research/2026-11-24-ai-assistant-design.md` §3, re-checked on today's code:

| Claim | Today |
| --- | --- |
| No command layer; `spawn_job` is silent when busy; `JobResult` has no id | Still true; the `--auto` step list is the closest thing to a command vocabulary. |
| `History` keeps 8 full snapshots | Changed on 2026-11-25: up to 200 steps / 2 GiB, snapshots share layers (`model.rs:875-878`). One snapshot per turn is now cheap. |
| Auto Align must keep its top-N for `align.candidates` | Done: Auto Align already stores every placement in `JobResult::Aligned { placements }` and the card steps through them (`alignment::placements`, `show_placement`). |
| Mesh inspection needs a new crate | The pieces exist: `MeshMetrics::analyze`, `solid::topo::analyze`, `solid::cleanup::{self_intersections, folded_edges}`, `SolidReport` (holes, wall, vertex origins). "Mesh report" needs only a JSON wrapper. |
| `align.compare` must be written | Still the biggest missing Judge tool. `scancraft-align/src/overlap.rs` (`check_overlap`, `point_offsets`, `propose_correction`, added 2026-11-29) covers part of it (offsets per facing group) but not the same/opposite split and coverage bins. |
| `view.render`, sections, offset maps, worst places | Still missing as tools; the CPU renderer lives only in `examples/align_ply.rs`. |
| SAM 2 segmentation | New since the study (`Tool::AiSegment`, `scancraft-segment`); not in this catalogue's first milestone and not exposed to the assistant until the gate can treat its model download/consent as refused. |

## 2. Tool catalogue

Notation: `a?` optional, `=x` default, `[..]` list. Costs are typical wall seconds on the real
Revo project (3 passes, 1.2 M points) where measured; `–` means not measured yet (the wrapped
library call exists; the cost is that of the stage it runs). Every Act tool is one Change (one
undo step at turn level) unless marked.

### 2.1 Inspect — read-only, cheap

| Tool | Purpose | Input → output (compact) | Built on / missing | Cost |
| --- | --- | --- | --- | --- |
| `project.inspect` | What is open, which passes, where the stage is | `{}` → `{name, dirty, tab, stage, reference, passes:[{id,name,frames,points,visible,included,weight,align}], merged, cleaned, mesh, busy, undo:[labels]}` | app fields `ScanCraftApp` `app.rs:568`, `PassMeta` `project.rs:201`, `History` `model.rs:869` (needs `scancraft-project`) | ms |
| `pass.inspect` | One pass in detail | `{pass}` → `{points, bbox, centroid, principal_axes:[3], normals:{share_outward, median_deg}, frames, keyframes:[{id,rmse_mm,visibility_conflict,discarded}], isolation:{kept, share, fallback, unsure}, markers:{listed, on_surface}}` | `ScanPass`, `KeyframeInfo` `model.rs:242`, `isolation::ObjectMask`, `app_project.rs::markers_on_surface` `:142`; bbox/centroid/PCA/normal share from the cloud are new (S) | ms |
| `align.report` | The stored alignment of a pass | `{pass}` → `{method, quality:{overlap, rmse_mm, visibility_conflict, below_support, slide_mm, shell:{pairs,fraction,offset_mm,iqr_mm,piercing}}, verdict, score, agreement:{rotation_deg,offset_mm}, reverse_check, consistent, ambiguity:{ratio, rival:{…}}, doubt}` | `scancraft_align::quality::Quality` (`quality.rs:28-86`), `RobustAlignment` (`global.rs:240-277`), `PlacementDoubt` `project.rs` | ms |
| `align.compare` | Signed offsets of one pass over another, split by facing; the shell/plate check | `{source, target, transform?="current", bins?}` → `{same_facing:{share,median,iqr,p10,p90}, opposite_facing:{…}, coverage:{within_0.5,1,3,15_mm}, poke_through_share, crossing, below_support_share}` | **missing**; test-side Python now; `crates/scancraft-align` already computes the pieces (`quality::evaluate`, `cloud::Index`) | – (S–M) |
| `align.candidates` | The placements of the last Auto Align | `{pass}` → `[{kind: candidate\|alternative\|best, voxel_mm, reversed, score, verdict, quality, symmetry, marker_fit}]` | `RobustAlignment.candidates/alternatives/best` (`global.rs:240-251`), kept today as `JobResult::Aligned { placements }` (`app_project.rs:807-815`, `alignment::placements`); only needs exposing | ms |
| `align.diff` | How far two transforms are apart, on the pass's points | `{pass, a, b}` → `{rotation_deg, translation_mm, largest_mm}` | `rotation_angle`, `rms_displacement_on`, `displacement_on` (`scancraft-align/src/lib.rs:164-186`) | ms |
| `markers.list` | Revo's sticker map and what the meshers will cut | `{pass}` → `[{id, centre, normal, radius_mm, on_surface, site:{rms_mm, fill, fair}}]` | `scancraft_io::read_marker_framework`, `scancraft_mesh::solid::marker_sites`, `PrepareReport.marker_outcomes` | ms |
| `isolation.report` | What Isolate Object chose | `{pass}` → `{kept, share, fallback, unsure:{reason, margin}, support_plane, pieces}` | `scancraft_fusion::segment_object_checked`, `whole_by_default`; `isolation.rs::from_segmentation` | ms |
| `clean.holes` | The mesh's boundary loops with sizes | `{layer="mesh"}` → `[{id, perimeter_mm, area_mm2, centre, normal, through?}]` | `scancraft_mesh::holes::HoleFiller::find_holes`; "through" pairing is **missing** (S) | ms |
| `mesh.report` | Everything known about a mesh without truth | `{layer="mesh"}` → `{vertices, triangles, watertight, manifold, components, genus, boundary_loops:[…], non_manifold_edges, inconsistent_edges, self_intersections, folded_edges, volume_mm3, area_mm2, wall_median_mm, origins:{measured,marker,hole,completed}, to_data:{p50,p95,p99,share>0.2mm}}` | `MeshMetrics::analyze` (`metrics.rs:6-30`), `solid::topo::analyze`, `solid::cleanup::{self_intersections, folded_edges}`, `SolidReport` (`solid.rs:342-420`); `to_data` is new and cheap (S) | ms–s |
| `settings.describe` | Defaults, ranges, units of every parameter | `{}` → `{merge:{pitch_mm:{default,min,max}}, reconstruct:{cell_mm,detail,…}, solid:{cell_mm,…,keep_open}, clean:{…}, align:{…}}` | `Settings` (`app.rs:103`), `SurfaceConfig`, `SolidConfig`, `HoleFiller`; **missing** (S) but mechanical | ms |
| `history.list` | Undo steps, names, current position, memory | `{}` → `{steps:[{label, done}], current, memory_bytes, limit}` | `History` (`model.rs:869-966`) | ms |

### 2.2 Judge — read-only, makes the agent's decisions evidence-based

Already readable without ground truth: alignment overlap, RMSE, visibility conflict, the shell
(wall pairs / offset / IQR / piercing), slide, below-support, score, ambiguity and agreement;
mesh watertight/manifold/components/genus/boundary loops/defects/wall/vertex origins; isolation
kept share, fallback and "unsure". Missing and cheap to add: signed offsets split by facing and
coverage bins, mesh-to-data distance, local roughness, hole pairing, worst-place clustering, and
the render.

| Tool | Purpose | Input → output | Built on / missing | Cost |
| --- | --- | --- | --- | --- |
| `view.render` | A picture of a view with a fixed camera, plus the camera | `{layers:[{pass?\|merged\|cleaned\|mesh, transform?}], colour_by:"pass"\|"normal"\|"offset"\|"quality"\|"colour", view:"top"\|"front"\|"principal:1..3"\|"home"\|{orbit}, width?≤2048, height?, section?}` → PNG + `{camera, mm_per_px}` | CPU renderer in `crates/scancraft-align/examples/align_ply.rs` (`render`, ~544) — lift into `scancraft-inspect` (M); later an offscreen wgpu path of `scancraft-render` | 0.5–2 |
| `ui.screenshot` | The app window as the user sees it (bridged only) | `{}` → PNG | egui viewport screenshot behind `--auto shot:` (`dev.rs`) | 0.2 |
| `view.section` | A 1 mm slab through the model, layers coloured, gap statistics | `{plane\|axis+at, width_mm=1, layers}` → PNG + `{gaps:[{pair, median, iqr, crossings}]}` | **missing** (M) | – |
| `view.offset_map` | Source coloured by signed offset to a target | `{source, target, transform?, scale?}` → PNG + legend | `align_ply` offset map + `overlap::point_offsets` (`overlap.rs:401`); packaging missing (S) | – |
| `quality.worst_places` | Ranked worst regions (the review tool of `merge-and-ai.md` §6) | `{layer, metric:"offset"\|"roughness"\|"deviation", top=10}` → `[{index, centre, normal, value_mm, area_mm2, render?}]` | **missing** (M); needs a deviation field and a clustering pass, no truth | – |
| `compare.results` | Difference of two results of the same layer (two cells, two details, before/after) | `{a, b}` → `{p50,p95,p99_mm, share_over_0.1/0.5, changed_regions:[{centre, radius, max_mm, area_mm2}]}` | new; nearest-point index exists (`scancraft_align::cloud::Index`); region clustering missing (M) | s |
| `mesh.roughness` | High-frequency roughness and its scale | `{layer, radius_mm?}` → `{rms_normal_deg, rms_mm, dominant_wavelength_mm}` | new (S); `denoise.rs` has the pieces | s |

`view.render` is what makes the difference between "the agent reads numbers" and "the agent
looks": the measured experiments below run without it, so every number they report is a lower
bound on what a model with eyes would do.

### 2.3 Act — one undo step per message

| Tool | Parameters | Effect | Built on | Cost |
| --- | --- | --- | --- | --- |
| `project.new` | `{name, path?}` (File) | New tab/project | `app_tabs.rs` | ms |
| `project.open` | `{path}` (File) | Open folder / `.scancraft` / `.scancraftz`, lock prompt handled by the app | `app_project.rs::open_project` `:1694`, `storage.rs` | s |
| `project.save` | `{path?, as?:"folder"\|"bundle"}` (File) | Save; waits for the scan worker and raw recordings | `app_project.rs::save_project` `:1438` | s |
| `project.add` | `{path}` (File) | Add another project's passes | `app_project.rs::add_project` `:2204` | s |
| `import` | `{path, format?}` (File) | Import PLY/OBJ/STL + `.mkf` beside it | `imports.rs::read_scan`, `marker_framework_beside` | s |
| `pass.delete` | `{pass}` (Destructive) | Delete a pass | `app.rs::delete_pass` `:2444` | ms |
| `pass.set` | `{pass, included?, weight?, visible?}` | Include/weight/visibility for merge and Make Solid | `app_project.rs::set_included/set_weight` | ms |
| `pass.set_reference` | `{pass}` | Make it the reference; relabels only (`rebase_project`) | `app_project.rs::set_reference` `:630` | ms |
| `clean.plane_cut` | `{target, margin_mm=0.5, plane:"auto"\|"grid"\|{point,normal}, isolate=true}` | Delete below the plane, then Isolate Object on what stood on it | `plane_cut.rs::find_start`, `scancraft_fusion::{find_table, cut_deletes_its_body, segment_on_table_with_margin}`, `KnownTable::around` | 4–13 incl. isolation (real S1 4.2, S2 8.3, S3 13.4) |
| `clean.find_table` | `{target}` | Place the plane on the found table (skips the safety net) | `plane_cut.rs::find_start` | <1 |
| `clean.isolate` | `{target, mode:"auto"\|"click", point?, keep?}` | Keep the object / a clicked cluster | `isolation.rs::segment`, `scancraft_fusion::segment_object_checked` | 1.6–5.3 (real S1–S3) |
| `clean.keep_whole` | `{pass}` | Keep an "unsure" isolation whole | `isolation.rs::ObjectMask::keep_whole` | ms |
| `clean.outliers` | `{targets, k=12, sigma=3.0}` | Remove statistical outliers (Merge's rule) | `app_clean.rs`, `Tool::Outliers` | s |
| `clean.strays` | `{targets, laser_only=true}` | Remove laser-line strays behind the surface | `scancraft_mesh::prepare::drop_behind_strays`, `Tool::Strays` | s |
| `clean.crop` | `{targets, box:{min,max}}` | Crop to a box | `Tool::Crop` | s |
| `clean.downsample` | `{targets, voxel_mm}` | Voxel downsample | `Tool::Downsample` | s |
| `clean.reset` | `{passes?}` | Reset cleaning on the shown passes | `app.rs::reset_cleaning` `:2853` | ms |
| `clean.fill_holes` | `{holes:"all"\|"keep_largest"\|[ids], max_perimeter_mm?}` | Fill selected boundary loops | `scancraft_mesh::holes::HoleFiller::{fill, fill_indices}` (`holes.rs:123-199`) | s |
| `align.auto` | `{pass, options?:{both_directions, voxels, symmetry, seed}}` | Preview an alignment (does not change the project) | `app_project.rs::align_auto` `:788` → `scancraft_align::align_robust` | 3–21 (measured on synthetic pairs; real pairs a few to ~20) |
| `align.all` | `{reference?, whole_scene=false}` | Pose graph over all passes, previews | `app_project.rs::align_all` `:845` → `scancraft_align::align_all` (`graph.rs:249`) | ~60 (3 passes) |
| `align.refine` | `{passes?}` | Refine as a preview | `app_project.rs::refine_all` `:1205` | 5–20 |
| `align.accept` / `align.discard` | `{}` | Commit the preview / drop it | `accept_poses` `:955`, `discard_preview` `:1197` | s |
| `align.choose` | `{pass, placement:n}` | Show candidate/alternative n of the open proposal | `show_placement` `:1138`, `switch_align_all_placement` `:915` | ms |
| `align.pairs` | `{pass, pairs:[[xyz],[xyz]]…}` | Align from picked point pairs (Horn + fine) | `scancraft_align::align_point_pairs` (`pairs.rs:15`), `horn::fit_pairs` | s |
| `align.reset` | `{pass}` | Unplace a pass | `app_project.rs::reset_alignment` `:642` | ms |
| `merge.run` | `{targets?, pitch_mm=0.5, outliers:{k,sigma}?}` | Merge the placed passes | `app_project.rs::merge_passes` `:1272` → `scancraft_align::merge` | – (s) |
| `merge.discard` | `{}` | Drop the merged model | `app_project.rs::discard_merged` `:1344` | ms |
| `mesh.reconstruct` | `{targets?, cell_mm=0.7, detail=3.0, smooth_iterations=4, keep_edges=0.7, suppress_artefacts=true, remove_markers=true}` | Reconstruct surface | `app.rs::run_tool(Tool::Reconstruct)` `:3408`, `scancraft_mesh::{prepare_points, Mesher::reconstruct_with_stats, FeatureSmoother}` | – (seconds) |
| `mesh.smooth` | `{iterations, keep_edges}` | Smooth the mesh | `Tool::Smooth`, `FeatureSmoother` | s |
| `mesh.decimate` | `{target_percent}` | Decimate | `Tool::Decimate` | s |
| `mesh.make_solid` | `{cell_mm=0.4, remove_markers=true, close_tunnels=false, sharp_top=false, keep_open:[{centre,surface,normal,radius_mm}], anchor?}` | Closed solid; kept-open sites; tunnel surgery | `app.rs::make_solid` (`SolidJob::from_settings` `:241`, `project_ops::solid_points` `app_project.rs:163`), `scancraft_mesh::build_solid` | 30–41 |
| `orient.auto` | `{targets}` | Auto Orient proposal, accepted or rejected | `app_orient.rs`, `scancraft_align::auto_orient` (`orient.rs:379`) | s |
| `orient.datums` | `{planes:[…], axes:[…], origin?}` | 3-2-1 datum frame | `app_orient.rs`, `scancraft_align::datum_frame` (`datum.rs:137`) | s |
| `orient.scale` | `{pair measurements}` | Scale from measured lengths | `scancraft_align::scale_from_lengths` (`scale.rs:19`) | ms |
| `export` | `{format:"ply_cloud"\|"ply_mesh"\|"obj"\|"stl", path}` (File) | Write the chosen layer | `scancraft_io::{save_ply_binary, save_mesh_ply_binary, save_mesh_obj, save_mesh_stl_binary}` `app.rs:3594` | s |
| `undo` / `redo` | `{}` | Within the turn: run. Past the turn's first change: **Ask** (SolidCraft's rule). | `app.rs::undo/redo` `:2391` | ms |
| `history.jump` | `{step}` | Jump to a step; backwards past the turn: **Ask** | `history.jump` `model.rs:927`, `jump_to_step` `app.rs:2408` | ms |

Not exposed as commands (Refused): capture/raw-recording start, `SCANCRAFT_RECORD_DIR`, AI-pack
download/install, preferences, crash reports, and everything that reaches the driver's root shell.

### 2.5 Proposed 2026-12-15 (owner requests, not built)

Owner's words, shortened (`docs/open-issues.md` §4.14): *the AI should align the passes itself
when the built-in alignment fails; it should be able to place points where a cloud has gaps; the
user should have the same help by hand.* These are proposals; nothing here exists.

| Tool | Parameters | Effect | Safety class and rule |
| --- | --- | --- | --- |
| `align.fallback` | `{pass, budget?}` | A recipe, not a new algorithm: when `align.auto` returns Poor / unconfirmed / ambiguous, the agent looks (`view.render`, `view.section`, `align.compare`), proposes placements (`align.place`, `align.flip`, `align.wall_pair`, `align.pairs`), and checks each with `align.report` (overlap, wall thickness and spread, outline check, both directions, rivals). It ends with a preview the user accepts; it never accepts for them. | **Change**, one undo step per message. A placement the agent chose is stored as a `PlacementDoubt` (never Good) until the user accepts it. |
| `align.place` | `{pass, rotation:[x,y,z,w]\|euler, translation}` | Place a pass at a given pose (the manual tool of §4.14 item 3), preview first. | **Change**; refused on the reference pass. |
| `align.flip` | `{pass, axis:[x,y,z], point?, refine=true}` | Turn a pass by 180° about an axis, then refine (the request of `open-issues.md` §2.10). | **Change**. |
| `align.wall_pair` | `{pass, other, thickness_mm?:[min,max]}` | "These two passes are the two sides of a wall": run the thin-wall search (`scancraft_align::thin_wall`) with the user's thickness range, skipping the automatic gate; the result says "through a wall" with the measured thickness. | **Change**; the result is a guess (`PlacementDoubt`) when weak. |
| `points.add` | `{pass, points:[{position:[x,y,z], normal:[x,y,z]}], reason}` | Place points at given coordinates with normals to fill a gap. Each point carries a **synthetic** flag saved with the pass; they are drawn in their own colour. | **Change**, undoable. Synthetic points are **excluded from every measurement** (alignment quality, wall thickness, deviation, the mesh report) and from meshing **unless the user accepts them** (`points.accept_synthetic`, **Ask**); `points.remove_synthetic` removes them. A cap on the count per call and per pass. |
| `points.accept_synthetic` / `points.remove_synthetic` | `{pass, ids?}` | Take the synthetic points into the data / remove them. | accept: **Ask**; remove: **Change**. |
| `repair.*` (select, delete, move along normal, flatten to a fitted surface, fill a gap, mark keep / ignore) | per tool | The user's point cloud repair tools of §4.14 item 4, exposed to the agent as ordinary Clean tools. | **Change**, one undo step. |

The agent's alignment fallback depends on the Judge tools of section 2.2 (`align.compare`,
`view.render`): without them it can only read numbers, and section 4.1 measured that a wall-only
judge is unsafe without the fine-detail check. The thin-wall search of 2026-12-15 gives the
fallback a real candidate generator for the case it could not place before (two passes on the two
faces of a thin wall that share no surface).

### 2.4 Scanner — approval only

| Tool | Purpose | Input → output | Built on | Safety |
| --- | --- | --- | --- | --- |
| `device.status` | Is a scanner connected, model, firmware, mode, fps, tracking | `{}` → `{connected, model, firmware, mode, capturing, fps, tracking}` (no serial, IP or Wi-Fi) | `Connection`, `DeviceInfo` | Read |
| `device.connect` | Connect (discovered / IP / replay / mock) | `{how:"discovered"\|"ip"\|"replay"\|"mock", ip?, file?}` | `app.rs::connect_*` `:1128-1199` | Scanner (Ask every time) |
| `device.preview` | Start/stop the preview | `{on:bool}` | `start_preview` `:1220`, `stop_preview` `:1241` | Scanner; stop always allowed |
| `device.scan` | Start / continue / stop a pass | `{action:"start"\|"continue"\|"stop", pass?, config?:{light,tracking,object,accuracy}}` | `start_scan` `:1311`, `continue_scan` `:1318`, `stop_scan` `:1605`, `driver::start_stream` | Scanner; stop always allowed |
| `device.set_parameter` | Exposure/gain/etc. | `{param, value}` | `set_parameter` `:1632`, `DeviceParam` | Scanner (Ask) |

What an agent may never do: open its own connection (only through the app's `Connection`), start a
recording, change modes outside `device.rs::start_stream`, reboot, run the root shell, or keep a
capture running after its turn ends (the app stops it cleanly).

## 3. What the tools let an agent do that the UI does not

The verification agents of 2026-11-24 to 2026-11-30 worked with ad-hoc Python on PLY dumps
(renders along principal axes, signed offsets split by facing, wall statistics, poke-through,
sections, offset maps). `align.compare`, `view.section`, `view.offset_map` and `view.render` bring
that loop inside the app; `quality.worst_places` and `compare.results` add the ranking an agent
needs to decide where to spend its next iteration. Nothing here needs ground truth: every number
is measured from the project's own data.

## 4. Use cases with measured experiments

The loop in every experiment is `crates/scancraft-synth/examples/agent_sweep.rs` (re-measured at
`f8fbfd3`; the alignment policy did not change from `deacc54`; base `cb7d7af`). It may only see a
JSON object built from the library calls named in section 2 (no truth); the truth is applied
afterwards by the same example. The policies are deterministic stand-ins for a model: a model
would read the same fields and could do better (in particular with `view.render`), so these
numbers are lower bounds on the loop's value.

Run (synthetic scenes generated into `$HOME/synth`, real scans from `tools/testdata/fetch.sh`;
the unfiltered `align` runs every multi-pass scene, the `solid-cell` filter the three feature
scenes):

```bash
cargo build --release -p scancraft-synth --examples
$CARGO_TARGET_DIR/release/examples/agent_sweep solid-cell     $HOME/synth $HOME/eval/agent-solid 'flat_vents,perforated,thin_fins'
$CARGO_TARGET_DIR/release/examples/agent_sweep plane-cut      $HOME/synth $HOME/eval/agent-plane
$CARGO_TARGET_DIR/release/examples/agent_sweep align          $HOME/synth $HOME/eval/agent-align
$CARGO_TARGET_DIR/release/examples/agent_sweep plane-cut-real $HOME/eval/agent-plane-real \
    $HOME/testdata/revo-shell-v1/S{1,2,3}/raw_preview.ply
```

### 4.1 Align an ambiguous two-face plate — measured, a wall-only judge fails

**User's goal:** "I scanned a 3 mm plate from both faces; put the two passes together." Align Pass
today picks the result that ranks best. Across the 9 pass alignments of the 8 multi-pass synthetic
scenes, the default is wrong (a half turn) on 6: `box_edges`, `flat_vents`, `perforated_grille`,
`plate_screws_bosses_ribs` and both passes of `shell_three_pass`; it is right on
`flat_two_pass_offset`, `flat_two_pass_tilt` and `shell_two_pass`. Overlap dominates the ranking,
and the true pose scores 0.03–0.06 against the wrong placement's 0.24–0.55.

**Tools the agent calls:** `align.auto` (candidates + alternatives + ambiguity),
`align.report`/`align.compare` per candidate (Quality with the shell pairs: 1–6 mm
opposite-facing at a tight IQR), `markers.list`/marker agreement, `align.choose` to show one,
`align.accept`.

**Stopping rule:** the default; else the candidate whose two passes pair as the two faces of a
1–6 mm wall (≥1000 pairs, ≥50 % of the pass, IQR ≤0.3 mm, nothing piercing), the tightest IQR
among those; else at least four agreeing markers; else the default.

**Result** (cleaned passes; `agent_sweep align`; one tool call per candidate — 7 to 44 per pass,
0.1–0.6 s each with the symmetry search, 3–7 s per pass in total):

| Scene | App default: rot° / mm | Agent loop: rot° / mm | Oracle (truth picks): rot° / mm | Candidate trials |
| --- | --- | --- | --- | --- |
| `perforated_grille` | 180.00 / 66.51 | **0.04 / 0.35** | 0.04 / 0.35 | 35 |
| `plate_screws_bosses_ribs` | 180.00 / 73.01 | **0.05 / 0.04** | 0.05 / 0.04 | 37 |
| `flat_vents` | 180.00 / 79.94 | **180.00 / 133.10** (worse) | 0.25 / 0.74 | 37 |
| `box_edges` | 180.00 / 64.95 | 180.00 / 64.95 | 0.03 / 0.56 | 29 |
| `shell_three_pass` pass 2 | 180.00 / 131.17 | 180.00 / 131.17 | 0.71 / 1.75 | 7 |
| `shell_three_pass` pass 3 | 180.00 / 130.58 | 180.00 / 130.58 | 5.36 / 22.06 | 7 |
| `flat_two_pass_offset` | 0.02 / 0.19 | **180.00 / 59.27** (broke it) | 0.02 / 0.19 | 41 |
| `flat_two_pass_tilt` | 0.25 / 0.32 | **179.64 / 50.86** (broke it) | 0.26 / 0.19 | 44 |
| `shell_two_pass` | 0.46 / 1.25 | 0.46 / 1.25 | 0.46 / 1.25 | 7 |

The wall rule fixes the grille and the screw plate but **breaks the two flat two-pass scenes the
default gets right** and makes `flat_vents` worse: 2 fixed, 3 worse, 4 unchanged (9 pass
alignments). Net, the default is correct on 3 and the agent on 3 — different three; this is not a
gain. On the two flat two-pass scenes the true pose has no shell pairing (`shell: null`), while
the 180° flip maps the plate onto itself and pairs its faces tighter (IQR 0.084 / 0.086 mm), so
the rule prefers the flip. On `flat_vents` the wrong placement is a 180° turn about the plate
**normal**, which maps the plate onto itself: the wall survives, and its pairs are actually
*tighter* than the true pose's. The thresholds (1000 pairs, half the pass, IQR ≤0.3 mm) were set
after seeing the failing scenes and are stricter than the library's `Shell::is_wall` (IQR ≤
max(0.3·t, 0.6)); this is an in-sample result on 9 alignments, and the two broken two-pass scenes
are its false-positive control. `align.report` would have to expose the stricter rule. What
distinguishes the right from the wrong fit is the through-slot detail,
which no current tool reports on wall pairs (a `check_overlap` mode that measures along a pass's
own normals and a fine check inside wall pairs would; effort M). `box_edges` is a block seen from
two sides whose opposite faces are 30 mm apart, outside the shell range; the true pose is in the
list but nothing in the tool output separates it. `shell_three_pass` proposes a true pose only
off the shell geometry and every candidate looks like a wall.

**Where it picked worse than the default:** `flat_vents` and both flat two-pass scenes — a
stopping rule that trusts wall pairing alone is not safe; it needs the fine-detail check too, and
the false positives are the more serious half of the result (a loop that turns correct poses into
180° flips). This is exactly what a model looking at `view.render` could catch, and what the
benchmark task should test.

### 4.2 Make Solid's cell size — measured, no gain on three scenes

**Goal:** "a watertight solid that keeps the openings, without spending longer than needed."
Default cell 0.4 mm. The agent sweeps 0.4 → 0.5 → 0.6 → 0.8 mm and reads `mesh.report`
(watertight, components, genus, defects, origin shares, distance of the mesh to the measured
points) — never truth.

**Result** (3 scenes, cells 0.4 / 0.5 / 0.6 / 0.8, passes imported and isolated as Import does,
no Plane Cut, placed at their true poses; `agent_sweep solid-cell`):

| Scene | Default 0.4: lost / probes / RMS | Agent: cell, lost / probes / RMS | Oracle: cell, lost / probes / RMS | Builds / s |
| --- | --- | --- | --- | --- |
| `flat_vents` | 0 / 94/122 / 0.407 | 0.8, **1** / 99/122 / 0.052 | 0.5, 0 / 100/122 / 0.269 | 4 / 106 |
| `perforated_grille` | 0 / 221/283 / 0.516 | 0.8, 0 / 148/283 / 0.399 | 0.8, 0 / 148/283 / 0.399 | 4 / 38 |
| `thin_fins` | 0 / 16/20 / 0.749 | 0.5, 0 / 17/20 / 0.753 | 0.6, 0 / 14/20 / 0.737 | 4 / 17 |

(Times are from a run with another evaluation beside it on the 6-CPU sandbox: for scale, not a
benchmark.) The rule always takes the largest cell: the p99 distance it minimises *decreases* as
the cell grows (2.32 → 1.09 mm on `flat_vents`), so this policy is not a test of iterating. It
lost the 1.5 mm slot on `flat_vents` (a feature counts as lost when every probe fails; the
coarser mesh bridges the slot). The probes column shows what the lost count cannot: on
`perforated_grille` passed probes fall 221 → 148 of 283 at 0.8 mm with no feature fully lost, so
partial degradation at coarse cells is invisible. The oracle differs from the default on all
three scenes (0.5 / 0.8 / 0.6) with equal lost features and lower RMS, so the default is not shown
to be the right trade-off either — but RMS to the true surface is not a fidelity metric once a
feature is gone (the coarser mesh smooths noise). What is established: neither the available
metrics nor this policy can see a lost opening.

A useful direction is the opposite one, a *finer* cell on 0.1–0.3 mm relief, where the default is
too coarse; that needs the relief/roughness judge of section 2.2 and an opening check, not more
cell trials. The example accepts `AGENT_CELLS=0.4,0.5` to keep a sweep short.

### 4.3 Plane Cut margin — measured on synthetic flats; the real table says otherwise

**Goal:** "remove the table without cutting the part." Default margin 0.5 mm, automatic table.
The agent tries margins 0.2 / 0.5 / 1.0 with the found table and with the grid, plus "no cut", and
reads `clean.plane_cut`'s report: kept share, found table, isolation sure/fallback, the kept
pieces, and the share of deleted points that are body (a surface not parallel to the plane, more
than 3 mm below it). Rule: take the smallest margin among the cuts where a table was found, the
isolation is sure, one piece holds ≥90 % and at most 75 % of the pass is deleted; if no cut
qualifies, decline to cut (keeping the scan beats deleting the body).

Over all 43 passes of the 34 synthetic scenes (7 tool calls per pass — six cuts and the no-cut
option — about 1 s each), against the labels (part points kept, table points kept, strays kept):

| | Default (auto, 0.5 mm) | Agent loop | Oracle (truth picks) |
| --- | --- | --- | --- |
| Mean part kept | 0.9673 | **0.9952** | 0.9971 |
| Rows better / worse | — | **37 / 0** (6 equal) | 37 better |
| Worst pass | `ball_r15_marker_holes` 0.196 | 1.000 (declined to cut) | 1.000 |
| Table kept (max) | 0.0000 | 0.0010 | 0.0010 |
| Strays kept (max) | 1.000 | 1.000 | 1.000 |

The 30 cuts the agent applies are all the found table at 0.2 mm instead of 0.5 mm: it keeps
0–3.5 percentage points more of each part (mean 0.9) with the table still gone. The 13 passes it declines
to cut are the table-less ones (fused exports, the outside passes of the shell and two-pass
scenes); there not cutting is right.

The big save is `ball_r15_marker_holes` (a half sphere on its own 60 × 60 × 3 mm plate, a fused
export with no table): `find_table` takes the plate's top face for a table and the default cut
deletes 80 % of the points. The app's safety net misses it because it only counts body points
more than 3 mm below the plane and the plate is exactly 3 mm thick (`deep_body_share` 0.00). The
agent's 75 % guard fires and it declines to cut; the oracle (allowed the grid) also does not cut.
A real table covering more than 75 % of a scan would be misread by this guard, hence the render /
confirmation in the tool design (section 2.2): the numeric loop is a proxy, a model that sees the
cut would not need the threshold.

**Real scans** (`plane-cut-real` on `revo-shell-v1`; no labels, so decisions and cut geometry
only): S1 has no table — the grid default deletes 0.3 % and the loop declines to cut (correct).
S2 finds the table and the loop picks 0.2 mm, keeping 244 048 points against the default's
193 955 (deletes 64.3 % vs 71.6 %); S3 picks 0.2 mm too (381 305 vs 378 324 kept). But the band
between 0.2 and 0.5 mm above the cut — points the tighter margin keeps — holds 50 093 points on
S2, 90 % of them flat (normal within ~30° of the plane normal), and 2 981 points on S3 (69 %
flat). That is the noisy top layer of a real table, and neither the isolation nor the loop's view
sees it (same piece counts as the default). So the 0.2 mm gain is a property of the synthetic
flats (±0.02 mm) and does not transfer: the app's 0.5 mm default stands until a table-point judge
exists. S2 also sits only 3.4 points under the 75 % guard, which was tuned on this catalogue.

### 4.4 Reconstruct support radius for fine relief — candidate, not run

**Goal:** "keep the 0.1 mm stripe and the fine relief, without the noise." Default detail 3
(support radius in point spacings). The agent would sweep 2–5 and compare each result with
`compare.results` + `mesh.roughness`: a finer radius changes the mesh in *coherent elongated*
regions (relief) or in *scattered speckle* (noise). Stopping rule: the coarsest radius whose
changed regions against the finest are scattered, not coherent. `relief_fine` has the truth to
score afterwards. Not run: the coherence classifier is the missing piece (M), and it is the
`quality.worst_places`/`compare.results` work of section 2.2.

### 4.5 Which holes to fill — candidate, not run

**Goal:** "close the scan gaps, keep the screw holes and vents." `clean.holes` lists boundary
loops; through-holes appear as two matched loops with opposite normals (a bore), gaps as one.
Stopping rule: fill unmatched loops only. Built on `HoleFiller::find_holes` / `fill_indices`;
the pairing test is missing (S). The scenes with known openings are `flat_vents`,
`perforated_grille`, `plate_screws_bosses_ribs`, `cup_rim_partial`, `shell_two_pass`.

### 4.6 Isolation when it is "not sure" — candidate, not run

**Goal:** "keep my part, drop the table and clutter" when `isolation.report` says unsure. The
agent can re-run Plane Cut with a different margin/plane, try `clean.isolate` on the pieces that
stand on the cut, or `clean.keep_whole`. Stopping rule: the kept set is one piece standing on the
table and the isolation margin is comfortable. The `synth_isolation` check and the 2026-12-02
`cut_deletes_its_body` net already cover the automatic cases; the open question is whether
iteration handles the shapes both rules miss (reports: `2026-12-02-integration-review-fixes.md`
§4). Not run.

## 5. Recommendation

Ranked by measured gain and user value:

1. **Plane Cut's destructive decision (4.3).** The 75 % deletion guard is the measured win: it
   refuses the cut that deletes 80 % of a table-less fused export, a failure the app's own safety
   net misses, and it is cheap (6 cuts per pass, about a second each). The margin gain (37 of 43
   passes, mean 0.967 → 0.995) is synthetic-only: on real S2 the same 0.2 mm choice keeps 50 k
   flat table points, so the 0.5 mm default stands until a table-point judge exists. The guard
   itself needs a render or the user's confirmation for the >75 % case.
2. **Aligning an ambiguous pass (4.1)** — only with the fine-detail check. The wall rule alone
   fixes 2 of the 6 wrong alignments but breaks 2 correct ones and worsens 1 (2 fixed, 3 worse,
   4 unchanged on 9 pass alignments): not a gain today. With the fine check it is the merge
   workflow's main failure and needs only Inspector tools that are already half-built.
3. **Make Solid cell size (4.2).** No gain: the metric-driven policy always takes the largest cell
   and loses a slot. Keep it as a robustness/comfort tool (build time, simple parts) and re-run on
   `relief_fine`/`thin_fins` with a finer-cell direction and an opening check.
4. **Fill-holes selection (4.5) and Reconstruct detail (4.4).** The two candidates with a clear
   user story and a missing judge metric; both need `compare.results` / hole pairing (S–M).
5. **Isolation "not sure" (4.6).** Most valuable to the user, least certain to work by iteration.

**First milestone, split:** 1a is a read-only headless server over a saved project; 1b adds the
Act group and the align tools. 1a is the small step a model can already use.

**Milestone 1a (read-only headless server):**

- the `scancraft-project` crate (project load/save/rebuild without egui), a thin `scancraft-mcp`
  framing layer, and `align.compare` (S–M);
- tools: `project.inspect`, `pass.inspect`, `align.report`, `align.candidates`, `align.compare`,
  `markers.list`, `mesh.report`, `settings.describe`, `history.list`, `view.render`, `export`;
- the gate's Read and File classes only: nothing changes a project, so no undo rule is needed;
- a skill (`scancraft-aligning`) for the "try to refute it" reading of these tools, naming the
  `flat_vents`/two-pass trap.

**Milestone 1b (Act group):**

- commands 1–3 (job ids) and the `scancraft-inspect` crate with `view.section`,
  `view.offset_map`, `quality.worst_places` (section 1.2);
- tools: `clean.plane_cut`, `clean.isolate`, `align.auto`, `align.all`, `align.choose`,
  `align.accept`, `align.reset`, `undo`, `history.jump`; the Change and Destructive gate classes
  and one undo step per message; the fine-detail check inside wall pairs (prerequisite for 4.1).

The real-scan demo (4.1 on `revo-shell-v1`) can show the loop reaching the marker-consistent pose
and the 3.06 mm wall, not a truth-scored gain: the real scans have no independent pose truth.

**Missing pieces, effort:** `align.compare` (S–M), `compare.results` (M), `view.render` lifted
from `align_ply.rs` (M), `quality.worst_places` (M), hole pairing (S), `to_data` mesh metric (S),
`settings.describe` (S), `scancraft-project` (M), `scancraft-inspect` (L), `scancraft-mcp` (M),
command registry + job ids (L), gate + panel (M–L). This matches the design study's WP1–WP9.

## 6. Limits of the evidence

- The policies are deterministic; a real model reads prose and renders, so both its ceiling and
  its failure modes differ. A model that ignores the fine-detail trap would also choose the
  `flat_vents` half-turn; the skill must name it.
- The Plane Cut margin figures come from synthetic flats (±0.02 mm); the real S2 scan's band
  (50 093 points between 0.2 and 0.5 mm above the cut, 90 % flat) is why the 0.2 mm choice does
  not transfer. The 75 % guard was tuned on the same 43 passes it is scored on.
- Synthetic scenes are exact but clean in ways real scans are not (calibration, colour, motion).
  The published Revo scans have **no independent pose truth**: the marker fit is the same evidence
  the agent uses, so it cannot also be the oracle (`merge-and-ai.md` §3 says the older "verified"
  transforms are 1.05–1.15° / 2–2.5 mm off the marker fit). A real-scan demo can show the loop
  reaching the marker-consistent pose and the 3.06 mm wall, not a truth-scored gain.
- The experiments measure the *decision*, not the UX: tool cost, async behaviour, token size and
  how the chat presents a proposal are still to be built and felt.
- No scanner was touched. The `device.*` safety model is inherited from `docs/HANDOFF.md` §3 and
  the SolidCraft gate; it has not been exercised against hardware.
