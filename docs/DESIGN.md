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

<!-- impeccable:design-map -->
Name: Drone Sorting Course Monitor
Colors: forest #183e32, ink #203c32, muted #586b60, paper #ffffff, canvas #f2f6ef, page #e7eee8, line #d6e0d8, panel-border #cbd8ce, trail #245dd8, drone #c84e20, dropoff #18795c, obstacle #bac9bd, obstacle-border #84978b, wall #526e5f (+3 more in the frontmatter)
Fonts: Source Sans 3 (headline, title, timer, measurement, body, label); ui-monospace (coordinate)
Spacing: xs 4px, sm 8px, md 12px, lg 16px, xl 20px, xxl 24px, wide 28px
Radius: panel 12px, control 6px, badge 5px
North Star: "Course Atlas"
Rules:
- The Semantic Map Rule. Keep cobalt for the observed trail, orange for the drone and pickup, and destination green for dropoff.
- The Flat Separation Rule. Separate dashboard groups through borders, spacing and surface tone.
Don't:
- Don't interchange trail, drone/pickup and dropoff colors.
- Don't add decorative shadows or illustrative rasters to these operating surfaces.
- Don't imply that view controls move the drone or that recorded data is live.
- Don't present incomplete observations or display geometry as verified physical success or clearance.
Do:
- Do retain labelled, shape-distinct markers and the matching legend.
- Do preserve units, tabular numbers, source age and explicit missing-data states.
- Do keep the map dominant and telemetry grouped by thin dividers.
- Do preserve keyboard access, visible focus and reduced-motion behavior.

[Read the full design guide](.impeccable/design-full.md)
