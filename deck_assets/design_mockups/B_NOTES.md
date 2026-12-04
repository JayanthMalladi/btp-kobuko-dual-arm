# Direction B — engineering-drawing look

## Files
- `B_title.html`
- `B_slide07.html`
- `B_slide10.html`

Self-contained HTML + inline CSS, exactly 1920x1080, `overflow: hidden`, no scrolling, no JS, no web fonts, no external assets.

## Fonts
- Body: `"IBM Plex Sans", "Segoe UI", Arial, sans-serif`
- Code / technical labels / drawing markings: `"IBM Plex Mono", Consolas, "Courier New", monospace`
  (IBM Plex Sans + Plex Mono are on the local machine; Segoe UI + Consolas are standard Windows fallbacks.)

## Colours
- Sheet background: `#f4f4f1`; page surround: `#cfcac2`.
- Primary ink: `#333333`; secondary: `#555555`; muted: `#777777`.
- Navy accent: `#1f4e79` (titles, "Worth building" header).
- Red accent: `#b2182b` ("Ruled out" header, crossed-out marks).
- Hairlines: 1px `rgba(51,51,51,0.30–0.40)`.

## Grid and spacing
- Sheet border inside a 2px outer border, with zone-letter markings along the top and left edges (A–J, 1–5), like an engineering drawing sheet.
- 4px spacing scale throughout.
- Slide padding: 36px inset for the sheet.
- Title block row: A–J zones and a sheet field in the drawing title block.
- Content layout: left column = equation box + data table; right column = two stacked 16:9 placeholder figures (FIG. A / FIG. B).
- Slide 10: two equal columns with a shared vertical rule; reference IDs B-01..03 / N-01..04.

## Type scale (px)
- H1: 54 on title, 34 on content
- Drawing title block labels: 11; values: 16
- Section headings: 24
- Body / table text: 15–18
- Equation: 36 (MathML `display: block`)
- Footer: 13

## Equation
- `p_max = sqrt(F E' / (pi L R'))` in native HTML MathML, labelled "Eq. 2.5".
- Source footer on slide 7: "Report § 3.2, Eq. 2.5, Table 3".

## Placeholders
- Video box: 16:9 outlined box labelled "FIG. A — Illustration of calculation".
- Chart box: 16:9 outlined box labelled "FIG. B — Torque limit by material and disc size".
- Logo: 72×52px outlined square labelled "logo" inside the title block.
- No frames from animations or videos; no gradient, glow, shadow, emoji, or uppercase tracked labels.

## Footers
- Content slides: thin bottom border, left = source, right = sheet number.
- Slide 7: "Source: report § 3.2, Eq. 2.5, Table 3".
- Slide 10: "Source: report § 4.2, Options Ruled Out".
