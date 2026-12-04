# Direction C — modern minimal grotesk with one accent

## Files
- `C_title.html`
- `C_slide07.html`
- `C_slide10.html`

Self-contained HTML + inline CSS, exactly 1920x1080, `overflow: hidden`, no scrolling, no JS, no web fonts, no external assets.

## Fonts
- `"IBM Plex Sans", "Segoe UI", Arial, sans-serif`
  (IBM Plex Sans is on the local machine; Segoe UI and Arial are standard Windows fallbacks.)
- Weights: 500 for titles and kickers; 400 for body.
- Uppercase track on kickers (`text-transform: uppercase`, `letter-spacing: 0.12em`) is used sparingly and only on short category labels, not on main titles.

## Colours
- Sheet: `#f6f5f4` (neutral warm); surround: `#cfcac2`.
- Primary ink: `#333333`; secondary: `#555555`; muted: `#777777`.
- One accent: navy `#1f4e79` (top rule, titles, "Worth building" header, kicker tint).
- Semantic red: `#b2182b` (limit line, ruled-out bullets).
- Hairlines: 1px `rgba(51,51,51,0.25–0.35)`.

## Grid and spacing
- 4px spacing scale throughout.
- Slide padding: 128px left/right; 48px top; 40px bottom.
- Strong 5px top rule in navy carries the accent and defines the layout edge.
- Content slides: kicker + H1; equation strip with hairline borders; two side-by-side 16:9 placeholders; data block with a 2px red left border; footer.
- Slide 10: two equal columns; column headers have accent colour borders.

## Type scale (px)
- H1: 64 (title), 38 (content)
- Kicker: 12 (`font-weight: 600`, `letter-spacing: 0.12em`, uppercase)
- Section heading: 20
- Body / table text: 15–18
- Equation: 40 (MathML `display: block`)
- Footer: 13

## Equation
- `p_max = sqrt(F E' / (pi L R'))` in native HTML MathML, labelled "Eq. (2.5)".
- Source footer on slide 7: "Source: report Sec. 3.2, Eq. 2.5 and Table 3".

## Placeholders
- Video box: 16:9 outlined box labelled "Illustration of calculation".
- Chart box: 16:9 outlined box labelled "Torque limit by material and disc size".
- Logo: 52px outlined square labelled "logo" at top right.
- No frames from animations or videos; no gradient, glow, shadow, emoji, or uppercase tracked labels.

## Footers
- Content slides: hairline top rule; left = short source label, right = slide number.
- Slide 7: "Source: report Sec. 3.2, Eq. 2.5 and Table 3".
- Slide 10: "Source: report Sec. 4.2, Options Ruled Out".
