# Programs and figures for the guide

Run a program with `cargo run --release -p brant-examples --example <name>`. Add `-- --figure` to write its SVGs into
`docs/figures`. `just figures` regenerates all of them. Commit generated SVGs alongside their source changes; the guide
build reads the committed files and needs no Rust compiler.

## Landing flight (#161)

From the repository root:

```bash
cargo run --release -p brant-examples --example hero -- --figure
cargo test --release -p brant-examples --example hero
```

This runs `examples/demo/multirotor.toml` through `brant_cli::fly::run`, using the same mission, seed, sensors, estimator,
wind and controller as the existing home-page demo. Only the output folder changes, to `target/hero`. The example reads
that flight's truth log at one-second intervals, retaining its final point, and passes its measured outage summary to
`figure::HeroFlight`. It writes:

- `docs/figures/demo_hero-light.svg`
- `docs/figures/demo_hero-dark.svg`
- `docs/figures/demo_hero-light-static.svg`
- `docs/figures/demo_hero-dark-static.svg`

The printed peak navigation error rounds to **32 m**, for GNSS withheld from **100 to 130 s**. This is a three-dimensional
estimation error, not a measured sideways distance from the planned line. The test runs the flight and checks the rounded
number and outage settings. If a flight change breaks that contract, update the home-page claim, figure and test together.
The configuration's wind is 6.25 m/s (the home page rounds to 6 m/s); the arrow points towards south-east.

The figure shows the true ground track from above, a dotted planned line, a dashed orange outage stretch, the wind and
the waypoint's 60 s hover. Take-off and landing share the origin. The path is sampled at one-second intervals, so the
outage boundaries must remain whole seconds. The fixed map scale is 0.435 drawing units per metre, with the demo's
(800 m north, 300 m east) waypoint labelled. If the mission geometry changes, adjust the framing and labels too.

The five-second CSS animation plays once, preserving relative simulation time (including alignment and hover), then
leaves the completed figure. All animation declarations live inside `prefers-reduced-motion: no-preference`. Reduced
motion in a standalone SVG and non-animating image viewers therefore show the complete, labelled figure immediately.
For embedding, select the static variants with the parent page's media query, as below. They contain no animation rules.
There is no SMIL, JavaScript, network resource or external font. Both SVGs carry a title and description. The palettes use
the guide's Midnight, Alabaster, Titanium, and contrast-adjusted orange tokens.

This is a deterministic simulation on the same machine. It is not evidence of identical desktop and hardware arithmetic,
and it does not demonstrate a real flight.

### Embedding for the landing-page author (#151)

No landing-page or navigation changes are part of this figure. Use two `picture` elements, selected by the **site's**
palette rather than the OS colour preference. Within each, select the static image with the **page's** reduced-motion
media query. An external SVG image document does not reliably inherit that preference in every browser (observed in
Chromium with media emulation), so the SVG's own media query alone is insufficient for embedding.

For the custom Material landing template (#151), place this in its `.brant-demo` slot:

```html
<div class="demo-flight">
  <picture class="demo-flight-light">
    <source media="(prefers-reduced-motion: reduce)"
            srcset="{{ 'figures/demo_hero-light-static.svg' | url }}">
    <img src="{{ 'figures/demo_hero-light.svg' | url }}" width="800" height="500"
         alt="Simulation only: take-off, waypoint, 60 s hover, return and landing in wind. Dashed orange marks GNSS lost from 100 to 130 s; about 32 m peak navigation error.">
  </picture>
  <picture class="demo-flight-dark">
    <source media="(prefers-reduced-motion: reduce)"
            srcset="{{ 'figures/demo_hero-dark-static.svg' | url }}">
    <img src="{{ 'figures/demo_hero-dark.svg' | url }}" width="800" height="500"
         alt="Simulation only: take-off, waypoint, 60 s hover, return and landing in wind. Dashed orange marks GNSS lost from 100 to 130 s; about 32 m peak navigation error.">
  </picture>
</div>
```

```css
.demo-flight picture, .demo-flight img { display: block; width: 100%; height: auto; }
[data-md-color-scheme="default"] .demo-flight-dark,
[data-md-color-scheme="slate"] .demo-flight-light { display: none; }
```

For a Markdown page, use the same raw HTML (without the Jinja filter: `src="figures/demo_hero-light.svg"`, for example)
and include the scheme-selection CSS. Two ordinary Markdown image links with `#only-light` / `#only-dark` do not supply
the required static sources and should not be used for this animation.

Use `img`, not a CSS background, so the alt text is available to assistive technology. Preserve both the `source` media
query and the SVG's internal motion query. A live change of motion preference switches the `picture` to the appropriate
resource. The unselected palette is removed from layout and the accessibility tree with `display: none`. Keep “Simulation
only” visible in surrounding landing copy too. The SVG supplies that label itself, and it remains present at every frame.
The figure's natural ratio is 8:5; no fixed display width is required. At phone width, the surrounding alt text and copy
provide the full narrative even when the in-image labels are small.
