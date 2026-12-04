# Direction A — classic academic serif (journal / thesis)

## Files
- `A_title.html` — title slide
- `A_slide07.html` — slide 7, RQ5: the printed cycloidal gear
- `A_slide10.html` — slide 10, what's ruled out, what's next

All files: self-contained HTML + inline CSS, exactly 1920x1080 with `overflow: hidden`, no scrolling, no JS, no web fonts, no external assets.

## Fonts
- Body and headings: `"Source Serif Pro", "Source Serif 4", Georgia, "Times New Roman", serif`
  (Source Serif is on the local machine; Georgia and Times New Roman are the Windows fallbacks, so the slide renders correctly at the venue even if Source Serif is missing.)
- Weights: 400 for everything; hierarchy from size and colour, not weight.
- Small caps (`font-variant: small-caps`) for the RQ kicker and placeholder tags; tabular figures for dates, numbers and slide footers.

## Colours
- Paper: `#f6f3ec` (warm off-white), page surround `#d8d5cd`.
- Ink: `#212121` (primary), `#555555` (secondary), `#777777` (muted).
- Accent: navy `#1f4e79` — titles and the "Worth building" column heading.
- Red `#b2182b` — used ONLY for fail / ruled-out / limit: the "Ruled out" heading, the limit line on slide 7, and the ruled-out bullets.
- Hairline rules: 1px `rgba(33,33,33,0.30–0.40)`.

## Grid and spacing
- Slide padding: 120px left/right, 88px top (title), 56px top / 40px bottom (content).
- 4px spacing scale throughout; section gaps 24–32px, footer gap 40px.
- Content slides: kicker + title row at top; equation panel (bordered box, 28px padding) below the title; two side-by-side 16:9 placeholder boxes (video "Illustration of calculation" + chart) filling the middle; three data lines above the footer.
- Slide 10: two equal columns, header with a hairline rule, items spaced evenly; red column = ruled out.

## Type scale (px)
- H1 title: 60 (title slide), 44 (content slides)
- Kicker / small-caps: 20
- Section heading: 28
- Body / data lines: 22–24
- Equation: 42 (MathML, `display: block`)
- Placeholder labels: 20; footer: 16

## Equation
- `p_max = sqrt(F E' / (pi L R'))` set in native HTML MathML (no external JS).
  Tagged "Eq. (2.5)" to match the report's numbering of the Hertz line-contact equation (report `build_report.py`, line 435), with the data lines below it.

## Placeholders
- Video box: 16:9 outlined box labelled "Illustration of calculation" (tag "video — 16:9 placeholder").
- Chart box: outlined box labelled "Torque limit by material and disc size" (tag "chart — 16:9 placeholder").
- Logo: 56px outlined square labelled "logo" at top right of content slides.
- No frames from animations or videos; no gradient, glow, shadow, emoji, or uppercase tracked labels.

## Footers
- Content slides: hairline top rule; left = short source label, right = slide number.
- Slide 7 source: "report Sec. 3.2, Eq. 2.5 and Table 3" (Results & Discussion = Ch. 3; Table 3 = "Strength of the printed shoulder reducer").
- Slide 10 source: "report Sec. 4.2, Options Ruled Out" (Conclusions and Future Work = Ch. 4).
