---
name: Drone Sorting Course Monitor
description: A clear course atlas for observed drone movement and measured flight telemetry.
colors:
  forest: "#183e32"
  ink: "#203c32"
  muted: "#586b60"
  paper: "#ffffff"
  canvas: "#f2f6ef"
  page: "#e7eee8"
  line: "#d6e0d8"
  panel-border: "#cbd8ce"
  trail: "#245dd8"
  drone: "#c84e20"
  dropoff: "#18795c"
  obstacle: "#bac9bd"
  obstacle-border: "#84978b"
  wall: "#526e5f"
  warning-bg: "#fff4df"
  warning-ink: "#754613"
  focus: "#d07c24"
typography:
  headline:
    fontFamily: '"Source Sans 3", "Segoe UI", ui-sans-serif, system-ui, sans-serif'
    fontSize: "1.25rem"
    fontWeight: 650
    lineHeight: 1.3
    letterSpacing: "-.025em"
  title:
    fontFamily: '"Source Sans 3", "Segoe UI", ui-sans-serif, system-ui, sans-serif'
    fontSize: ".9375rem"
    fontWeight: 650
  timer:
    fontFamily: '"Source Sans 3", "Segoe UI", ui-sans-serif, system-ui, sans-serif'
    fontSize: "2rem"
    fontWeight: 600
    lineHeight: 1.1
    letterSpacing: "-.025em"
  measurement:
    fontFamily: '"Source Sans 3", "Segoe UI", ui-sans-serif, system-ui, sans-serif'
    fontSize: "1.75rem"
    fontWeight: 600
    lineHeight: 1.2
    letterSpacing: "-.025em"
  body:
    fontFamily: '"Source Sans 3", "Segoe UI", ui-sans-serif, system-ui, sans-serif'
    fontSize: ".8125rem"
    fontWeight: 400
    lineHeight: 1.5
  label:
    fontFamily: '"Source Sans 3", "Segoe UI", ui-sans-serif, system-ui, sans-serif'
    fontSize: ".75rem"
    fontWeight: 400
  coordinate:
    fontFamily: 'ui-monospace, "Cascadia Code", monospace'
    fontSize: ".75rem"
    fontWeight: 400
    lineHeight: 1.6
rounded:
  panel: "12px"
  control: "6px"
  badge: "5px"
spacing:
  xs: "4px"
  sm: "8px"
  md: "12px"
  lg: "16px"
  xl: "20px"
  xxl: "24px"
  wide: "28px"
components:
  map-action:
    backgroundColor: "{colors.paper}"
    textColor: "{colors.ink}"
    rounded: "{rounded.control}"
    padding: "7px 11px"
  map-action-selected:
    backgroundColor: "{colors.forest}"
    textColor: "{colors.paper}"
    rounded: "{rounded.control}"
    padding: "7px 11px"
  header-action:
    backgroundColor: "transparent"
    textColor: "#e3eee6"
    rounded: "{rounded.control}"
    padding: "7px 11px"
  connection-badge:
    backgroundColor: "transparent"
    textColor: "#e4eee6"
    rounded: "{rounded.badge}"
    padding: "6px 10px"
  telemetry-panel:
    backgroundColor: "{colors.paper}"
    textColor: "{colors.ink}"
    rounded: "{rounded.panel}"
    padding: "20px"
  map-legend:
    backgroundColor: "{colors.paper}"
    textColor: "#4e6658"
    padding: "13px 16px"
---

# Design System: Drone Sorting Course Monitor

## Overview

**Creative North Star: "Course Atlas"**

This system describes the implemented dashboard in `ROS1/package/web/dashboard/` (paths are relative to the repository root). It does not govern the Unity interface or other project workflows. The reference implementation is the buildless HTML, CSS and SVG dashboard. Local Impeccable metadata is kept in the ignored `.impeccable/` directory.

The map carries the visual weight. A forest header anchors a pale mineral map and a compact white telemetry rail. Plain labels, tabular measurements and geometric markers support an operating screen that must remain readable during a demonstration.

**Key Characteristics:**

- Map-led composition with supporting telemetry.
- Forest and mineral greens with distinct movement and checkpoint colors.
- Flat bordered panels, compact controls and screen-sized map annotations.
- Self-hosted humanist sans typography with tabular numbers and explicit units.

## Colors

Muted greens establish the course; saturated accents identify observed movement and destinations.

### Primary

- **Deep Forest** (`forest`): header, selected view controls and structural emphasis.
- **Mineral Canvas** (`canvas`): map field and the stroke behind map labels.

### Secondary

- **Cobalt Trail** (`trail`): the observed path, isolated from course geometry by a white underlay.
- **Burnt Orange** (`drone`): drone marker and pickup diamond, distinguished by shape and labels.
- **Destination Green** (`dropoff`): dropoff square and dashed destination ring.

### Neutral

- **Dark Green Ink** (`ink`) and **Muted Green** (`muted`): primary and supporting text.
- **White Paper** (`paper`) and **Page Green** (`page`): panels and the surrounding page.
- **Divider** (`line`) and **Panel Border** (`panel-border`): internal and external separation.
- **Obstacle**, **Obstacle Border** and **Wall**: solid physical geometry. Overhead geometry uses hatching and a dashed outline.
- **Warning Background**, **Warning Ink** and **Focus Amber**: readable warnings and keyboard focus. Map-layout warnings use a slightly lighter amber field than telemetry warnings.

**The Semantic Map Rule.** Keep cobalt for the observed trail, orange for the drone and pickup, and destination green for dropoff. Pair these roles with visible labels and different shapes.

## Typography

**Body and Heading Font:** Source Sans 3, self-hosted as Latin and Latin Extended WOFF2 variable fonts (weights `200–900`, `font-display: swap`), with Segoe UI and system sans fallbacks. The same humanist family serves UI and map labels.

**Coordinate Font:** UI monospace with Cascadia Code and monospace fallbacks.

### Hierarchy

- **Headline:** map heading and flight status; mobile map heading steps down to `1.125rem`.
- **Title:** telemetry section heading. The header identity uses `1.125rem`, weight `650`.
- **Timer:** the largest rail value, with compact line height and right alignment.
- **Measurement:** prominent numeric values; increases to `2rem` on wide screens.
- **Body / Label:** controls, explanations, units and source age. Supporting notes range from `.6875rem` to `.8125rem` across breakpoints.
- **Coordinate:** wrapping X/Y/Z values. All interface numbers use tabular figures.

SVG warehouse headings use `22px` at weight `700`; checkpoint labels use `14px` at weight `650`. Map annotations retain screen size while geometry zooms.

## Layout

Desktop uses a fluid map and a fixed telemetry rail (`288px`), separated by a `16px` gap. The main area has `18px 24px 10px` padding and fills the viewport below the header and footer, with a `580px` minimum height. Telemetry scrolls independently when necessary. Internal groups use dividers rather than nested cards; metrics form two equal columns.

At `1600px` and above, the rail becomes `320px`, the gap becomes `20px`, and padding and type gain space. At `1100px` and below, map controls wrap and secondary header content is hidden. At `760px` and below, the layout becomes one column: a tall map (`82dvh`, minimum `650px`) precedes telemetry, and the footer wraps. The map hint hides while view controls remain available.

Keep equal horizontal and vertical map scale. Coordinates are metres: +X right, +Y up and Z altitude. Annotation sizes and the drone marker stay in screen pixels; course geometry and trail remain in map coordinates.

## Elevation & Depth

No box shadows are used. White panels, pale canvas, thin borders and internal divider lines establish depth. Label strokes and the trail's white underlay separate information from geometry; they are legibility treatments, not panel elevation.

**The Flat Separation Rule.** Separate dashboard groups through borders, spacing and surface tone.

## Shapes

Panels have gently rounded corners (`12px`); view controls and warnings use smaller corners (`6px`), and connection badges use `5px`. Borders are generally `1px`. Map symbols use deliberate geometry: a drone rotor outline, pickup diamond, dropoff square, solid obstacles and hatched overhead features.

## Components

### View controls

Compact outlined buttons use white paper, green ink, a `36px` minimum height and `7px 11px` padding. Hover shifts the background and border; a pressed toggle uses forest with white text. The header action uses a transparent forest-compatible treatment. SVG icons accompany labels; icon-only zoom controls retain accessible names.

Keyboard focus is a `3px` amber outline with `3px` offset on buttons and the map. Color transitions last `160ms` with `ease-out`; reduced-motion preference removes them. On wide screens, map controls grow to a `40px` minimum height.

### Connection badge

A small bordered badge combines text and a dot. Live state changes the dot to pale green; lost state changes text, border and dot to amber. Connection status and recorded-preview labelling must remain explicit.

### Map panel and legend

The heading and view controls sit above the flexible map; a wrapping legend sits below. The legend repeats the actual marker silhouettes and uses a line for observed travel. Map-layout warnings overlay the top of the canvas. The coordinate reference overlays the lower left of the desktop panel (`60px` from the bottom); on mobile it becomes a separate static row below the canvas, keeping map labels clear.

### Telemetry rail

One white bordered panel groups flight status, timing, two-column measurements, position and course observations. It uses `20px` padding, growing to `24px` on wide screens. Muted labels support stronger values; units remain separate and visible. Divider lines and spacing carry the grouping. Stale telemetry dims the drone and replaces unavailable derived values with dashes; amber messages explain observation limits.

## Do's and Don'ts

### Do:

- **Do** retain labelled, shape-distinct markers and the matching legend.
- **Do** preserve units, tabular numbers, source age and explicit missing-data states.
- **Do** keep the map dominant and telemetry grouped by thin dividers.
- **Do** preserve keyboard access, visible focus and reduced-motion behavior.

### Don't:

- **Don't** interchange trail, drone/pickup and dropoff colors.
- **Don't** add decorative shadows or illustrative rasters to these operating surfaces.
- **Don't** imply that view controls move the drone or that recorded data is live.
- **Don't** present incomplete observations or display geometry as verified physical success or clearance.
