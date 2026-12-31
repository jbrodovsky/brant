# Writing the Brant guide

The guide serves people trying a simulator, building a vehicle, extending a crate and teaching a course.
Keep one MkDocs Material site, with Learn, Guides, Reference and Concepts as its four tabs. Home introduces Brant
and links to four short reading paths. Publishing and redirects are outside this overhaul.

## Choose a page type

Give a page one purpose before writing it. Split substantial explanation or tables out of a tutorial rather than
making a reader stop halfway through an exercise. Link the pieces in both directions. Section introductions and
reading paths are short navigation pages, not a fifth kind of instructional content.

Use these headings in order. Subheadings inside Steps, Explanation or Entries may describe the actual subject.
Omit an empty Limits section only when there is no claim or procedure to qualify; never invent a limitation to fill it.

### Tutorial: Learn

```markdown
# A concrete outcome

What the reader will make, and how they will know it worked.

## Before you start
Required installation, files and prior tutorial.

## Steps
Numbered actions, executable examples and their output.

## Check the result
Expected output and a figure, with its meaning in words.

## Limits
What this exercise leaves out and what was only simulated.

## Next
One next tutorial; links to the relevant guide, concept and reference.
```

### How-to: Guides

```markdown
# Do one task

The task and when the reader needs it.

## Before you start
Required inputs and assumptions; link installation rather than repeat it.

## Steps
The command or code, then what it produces. Link option and configuration references.

## Check the result
How to tell success from a failed or incomplete result.

## Limits
Device, timing, data and simulation limits relevant to this task.

## Next
The next task and the reference for variations.
```

### Reference: Reference

```markdown
# Name of the interface or data

What this page covers and where it comes from.

## Entries
Consistent entries for names, types, units, defaults, required values and constraints.
Use topic subheadings for a large interface; keep an entry easy to look up.

## Limits
Coverage, compatibility and assumptions behind the entries or measurements.

## Related pages
A tutorial for learning it, a guide for using it and the source or API.
```

Generated pages use the equivalent sections supported by their renderer; fix the renderer instead of editing its output.
The Scoreboard is reference data: keep its provenance, methodology and credits alongside the results.

### Explanation: Concepts

```markdown
# Name the idea

The question this page answers and why it matters.

## Explanation
The model, reasoning and tradeoffs, using subject-specific subheadings where useful.
Link procedures rather than make the reader perform one here.

## Limits
Assumptions, failure modes and what the evidence establishes.

## Related pages
The tutorial, how-to and reference that use this idea.
```

## Voice and size

- Write directly: name the vehicle, measurement or part, and say what it does. Prefer familiar words to slogans.
- State the result first. Explain a number's unit and what it means before asking the reader to compare it.
- Use descriptive headings, one H1 per page, sentence case, and short paragraphs. Introduce a command before showing it.
- Aim for one sitting per tutorial and one task per how-to. Length alone does not justify splitting a coherent page.
- In instructions for an installed Brant, use `brant fly` and the other installed commands. A contributor running a Rust
  example may use Cargo: make that prerequisite explicit, and keep quoted source in compiled examples.
- Quote source with `--8<--` and the example's named start/end markers. When source or quoted output changes, rerun
  the example and update the page. Do not copy a second implementation into prose.
- Link shared explanations and generated tables rather than repeat them. Each page must still name its prerequisites.

## Status and limits

Keep the single prominent simulation-only, pre-release warning on Home. Do not add a badge to every page.
Each page states the limits of its own results in its Limits section. Preserve concrete existing limits when moving text.
Do not turn simulator results into claims about real hardware. Repeated runs on the same machine and a particular
emulated-target comparison have different scopes: describe the evidence with its actual scope.

## Figures and theme

The guide uses Brant's marks and the tokens in `docs/stylesheets/brand.css`; matching sibling sites is not a requirement.
Use the contrasting orange text tokens for text, not the decorative orange. Do not edit copied brand marks.

Examples draw deterministic SVGs through `crates/brant-examples/src/figure.rs` into `docs/figures/` when run with
`--figure`; `just figures` regenerates them. CLI-produced figures are currently copied as described in the justfile.
The animated landing figure is also a generated example asset (#161), with its regeneration command documented there.
Keep shared figure URLs stable during page moves. Moving a page usually changes its relative `../figures/` prefix.

Give each figure useful alt text: say what is plotted and the result a reader should notice. Put units on axes and explain
series without relying on colour alone. Preserve the aspect ratio, fit within the content column and check labels at phone
width. Do not shrink a dense chart until its text cannot be read; use a separate full-size link when needed.

Check light and dark themes using Material's selected scheme, not only the operating system preference. Embedded SVGs
must receive the intended theme or have a readable scheme-independent presentation. Animation must respect
`prefers-reduced-motion` with a readable static result; hiding movement must not hide the information. Give it a title
and description, keep keyboard focus visible on surrounding links, and avoid layout shifts while it loads.

## Generated references

Issues #152 and #153 introduce `just docs-gen` to refresh committed CLI Markdown, config Markdown and JSON schemas
under `docs/reference/`. Until those recipes land, they are planned commands, not an installation prerequisite.
Clap owns CLI option descriptions. Config structs and their schema metadata own keys, defaults, units and constraints.
Change those sources, regenerate, review the diff and commit the results together. Never hand-edit generated tables.
CI regenerates and checks for drift; the separate MkDocs build reads committed files without requiring Rust.

## Page map

This is the migration contract for #150–#160, based on the pages present when #149 was written.
Every existing Markdown page appears once below. A row names its main destination; the action column lists any additional
pages needed to separate types. Destination paths are relative to `docs/`. Once a migration lands, its old path is removed.
Do not create redirects. Update incoming Markdown links, anchors, snippets, rustdoc/README links and generator paths.

| Current path | Type / tab | Destination | Action |
|---|---|---|---|
| `concepts/failures.md` | Explanation / Concepts | `concepts/failures.md` | Move clock/driver implementation procedures to guides/extending/failures.md; retain failure semantics here. |
| `concepts/frames-and-units.md` | Explanation / Concepts | `concepts/frames-and-units.md` | Normalize to the skeleton; preserve examples and limits. |
| `concepts/parts.md` | Explanation / Concepts | `concepts/parts.md` | Normalize to the skeleton; preserve examples and limits. |
| `design.md` | Explanation / Concepts | `concepts/design.md` | Keep decision rationale and update all split-section anchors. |
| `diagrams/autopilot.md` | Tutorial / Learn | `learn/diagrams/autopilot.md` | Normalize to the skeleton; preserve examples and limits. |
| `diagrams/control.md` | Tutorial / Learn | `learn/diagrams/control.md` | Normalize to the skeleton; preserve examples and limits. |
| `diagrams/estimation.md` | Tutorial / Learn | `learn/diagrams/estimation.md` | Normalize to the skeleton; preserve examples and limits. |
| `diagrams/first-loop.md` | Tutorial / Learn | `learn/diagrams/first-loop.md` | Normalize to the skeleton; preserve examples and limits. |
| `diagrams/guidance.md` | Tutorial / Learn | `learn/diagrams/guidance.md` | Normalize to the skeleton; preserve examples and limits. |
| `diagrams/index.md` | Navigation / Learn | `learn/diagrams/index.md` | Ordered course overview; link first-loop and reference. |
| `diagrams/plants.md` | Tutorial / Learn | `learn/diagrams/plants.md` | Normalize to the skeleton; preserve examples and limits. |
| `diagrams/reference.md` | Reference / Reference | `reference/diagrams.md` | Keep declarations, blocks and compiler diagnostics as lookup entries. |
| `diagrams/sensors.md` | Tutorial / Learn | `learn/diagrams/sensors.md` | Normalize to the skeleton; preserve examples and limits. |
| `diagrams/whole-vehicle.md` | Tutorial / Learn | `learn/diagrams/whole-vehicle.md` | Normalize to the skeleton; preserve examples and limits. |
| `examples/index.md` | Navigation / Learn | `learn/examples.md` | Index compiled examples by tutorial; retain source and run links. |
| `extending/drivers.md` | How-to / Guides | `guides/extending/drivers.md` | Keep device-specific steps under subject subheadings; link failure semantics in Concepts. |
| New | How-to / Guides | `guides/extending/extensions.md` | How a program adds to simulated flights; the API itself is in rustdoc. |
| `extending/firmware.md` | How-to / Guides | `guides/extending/firmware.md` | Normalize to the skeleton; preserve examples and limits. |
| `extending/outside.md` | How-to / Guides | `guides/extending/outside.md` | Move message handling/source-ranking explanation to concepts/position-sources.md; retain configuration/send steps. |
| `extending/parts.md` | How-to / Guides | `guides/extending/parts.md` | Normalize to the skeleton; preserve examples and limits. |
| `extending/tags.md` | How-to / Guides | `guides/extending/tags.md` | Normalize to the skeleton; preserve examples and limits. |
| `flight/boats.md` | Tutorial / Learn | `learn/flight/boats.md` | Move loop/position-holding rationale to concepts/boats.md; keep mission exercise and its limits. |
| `flight/fixed-wing.md` | Tutorial / Learn | `learn/flight/fixed-wing.md` | Move Theory and control rationale to concepts/fixed-wing.md; keep worked exercise; settings link config reference where covered. |
| `flight/index.md` | Navigation / Learn | `learn/flight/index.md` | Overview and tutorial order; move settings lookup to reference/flight-settings.md where no config schema covers them. |
| `flight/many.md` | Tutorial / Learn | `learn/flight/many.md` | Normalize to the skeleton; preserve examples and limits. |
| `flight/missions.md` | Explanation / Concepts | `concepts/missions.md` | Explain lifecycle/failsafes; link executable mission tutorials rather than duplicate them. |
| `flight/multirotor.md` | Tutorial / Learn | `learn/flight/multirotor.md` | Move Theory and control rationale to concepts/multirotor.md; keep worked exercise; settings link config reference where covered. |
| `flight/paths.md` | Tutorial / Learn | `learn/flight/paths.md` | Move Theory and control rationale to concepts/paths.md; keep worked exercise; settings link config reference where covered. |
| `flight/wheels.md` | Tutorial / Learn | `learn/flight/wheels.md` | Move loop/position-holding rationale to concepts/wheels.md; keep mission exercise and its limits. |
| `getting-started.md` | Tutorial / Learn | `learn/getting-started.md` | Keep the first demo focused; link other tasks as next steps. |
| `index.md` | Landing / Home | `index.md` | Custom landing and four path cards (#151); keep status warning. |
| `rooms/cars.md` | Tutorial / Learn | `learn/rooms/cars.md` | Move How it works to concepts/car-paths.md; keep plan/follow exercise. |
| `rooms/course.md` | Tutorial / Learn | `learn/rooms/course.md` | Worked teaching exercise; teach path links here first. |
| `rooms/driving.md` | Tutorial / Learn | `learn/rooms/driving.md` | Move How it works to concepts/room-routing.md; keep goal-driving exercise. |
| `rooms/guard.md` | Tutorial / Learn | `learn/rooms/guard.md` | Normalize to the skeleton; preserve examples and limits. |
| `rooms/index.md` | Tutorial / Learn | `learn/rooms/index.md` | Introduce simulator and first exercise; put model assumptions in Limits. |
| `rooms/localize.md` | Tutorial / Learn | `learn/rooms/localize.md` | Normalize to the skeleton; preserve examples and limits. |
| `rooms/maps.md` | Tutorial / Learn | `learn/rooms/maps.md` | Normalize to the skeleton; preserve examples and limits. |
| (new) | Tutorial / Learn | `learn/rooms/saved-map.md` | Going on with a map on another day; why which views are kept is in concepts/mapping.md. |
| `rooms/slam.md` | Tutorial / Learn | `learn/rooms/slam.md` | Move loop-closure/local-frame explanation to concepts/mapping.md; retain API exercise. |
| `scoreboard.md` | Reference / Reference | `reference/scoreboard.md` | Update scoreboard generator/output paths and checks; preserve provenance and credits. |
| (new) | Reference / Reference | `reference/mapping-scoreboard.md` | Written by `just mapping-scoreboard`; preserve provenance and credits. |
| (new) | Reference / Reference | `reference/driving-scoreboard.md` | Written by `just driving-scoreboard`; preserve the settings of both programs. |
| `tool/budget.md` | How-to / Guides | `guides/cli/doctor.md` | Folded into the page of the command that does it now (#186). |
| `tool/convert.md` | How-to / Guides | `guides/cli/convert.md` | Keep task steps; replace option/default/key lists with generated reference links where covered. |
| `tool/diagram.md` | How-to / Guides | `guides/cli/diagram.md` | Keep task steps; replace option/default/key lists with generated reference links where covered. |
| `tool/doctor.md` | How-to / Guides | `guides/cli/doctor.md` | Keep task steps; replace option/default/key lists with generated reference links where covered. |
| `tool/drive.md` | How-to / Guides | `guides/cli/drive.md` | Keep task steps; replace option/default/key lists with generated reference links where covered. |
| `tool/fly.md` | How-to / Guides | `guides/cli/fly.md` | Split IMU mismatch, several IMUs and late GNSS into guides/cli/noisy-imu.md, multiple-imus.md and late-gnss.md; link generated options/config. |
| `tool/index.md` | Navigation / Guides | `guides/cli/index.md` | Introduce command tasks and link generated CLI reference. |
| `tool/outage.md` | How-to / Guides | `guides/cli/doctor.md` | Folded into the page of the command that does it now (#186). |
| `tool/plan.md` | How-to / Guides | `guides/cli/fly.md` | Folded into the page of the command that does it now (#186). |
| `tool/python.md` | How-to / Guides | `guides/cli/python.md` | Keep task steps; replace option/default/key lists with generated reference links where covered. |
| `tool/qgroundcontrol.md` | How-to / Guides | `guides/cli/qgroundcontrol.md` | Keep task steps; replace option/default/key lists with generated reference links where covered. |
| `tool/record.md` | How-to / Guides | `guides/vehicle/hardware.md` | Folded into the hardware guide, since `fly`, `drive` and `sail` record now (#186). |
| `tool/replay.md` | How-to / Guides | `guides/cli/doctor.md` | Folded into the page of the command that does it now (#186). |
| `tool/sail.md` | How-to / Guides | `guides/cli/sail.md` | Keep task steps; replace option/default/key lists with generated reference links where covered. |
| `tool/setup.md` | How-to / Guides | `guides/cli/setup.md` | Keep task steps; replace option/default/key lists with generated reference links where covered. |
| `tool/tags.md` | How-to / Guides | `guides/cli/fly.md` | Folded into the page of the command that does it now (#186). |
| `tool/view.md` | How-to / Guides | `guides/cli/view.md` | Keep task steps; replace option/default/key lists with generated reference links where covered. |
| `vehicle/builds.md` | How-to / Guides | `guides/vehicle/builds.md` | Normalize to the skeleton; preserve examples and limits. |
| `vehicle/index.md` | How-to / Guides | `guides/vehicle/index.md` | Normalize to the skeleton; preserve examples and limits. |

### New navigation and split pages

#150 adds `learn/index.md`, `guides/index.md`, `reference/index.md` and `concepts/index.md` as short introductions.
Initially their nav points at the existing pages; each section migration updates only the relevant paths.
#151 adds `learn/paths/try-it.md`, `build-a-vehicle.md`, `extend-the-crates.md` and `teach-a-course.md` as numbered
reading paths. They link real pages rather than repeat their instructions.

The explanation and how-to pages named in the table's action column follow their own skeletons. #154 owns flight
explanations and `reference/flight-settings.md`; #155 owns room explanations; #159 owns position-sources; #160 owns
the failure how-to split. #182 adds `guides/cli/navigation-frame.md`, a how-to that `fly`, `drive` and `sail` share. #186 adds `guides/vehicle/hardware.md`, a how-to for recording from real sensors. #267 adds `guides/extending/visual-odometry.md`, a how-to for poses from another program. #268 adds `guides/extending/lidar-odometry.md`, a how-to for the poses of a 3D lidar. Coordinate incoming links when two migration PRs touch the same concept.
#152/#153 own `reference/cli.md`, `reference/config-{fly,drive,sail,plan}.md` and their JSON schemas. The reference
index also links the public Rust API through the repository/API locations appropriate to this pre-release project.

### Non-page files

Keep `docs/assets/` (copied brand marks), `docs/figures/` (generated/copy-managed SVGs), `docs/stylesheets/`,
`docs/javascripts/` and `docs/requirements.txt` in place. They are build inputs or assets, not instructional pages.
New schemas under `docs/reference/` are downloadable reference assets; link them from their config pages.
`overrides/` holds the landing template outside `docs/`. No other assets need moving for this overhaul.

## Review a documentation change

Run `just user-guide` for a strict build and the source/example generator when changing quoted content. Before pushing,
run `just ci` as required by AGENTS.md and report any blocked check separately from a pass. Do not claim visual checks
from a successful Markdown build: inspect light, dark, phone width, navigation, contrast and reduced motion for visual changes.
#162 completes the link/anchor sweep after all migrations. Until then, each migration fixes links it breaks and keeps the
strict guide build passing. Keep the page map up to date when adding a destination or changing an agreed split.
