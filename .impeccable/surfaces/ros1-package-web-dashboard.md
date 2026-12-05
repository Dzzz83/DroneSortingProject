---
version: 1
slug: "ros1-package-web-dashboard"
primary_target: "ROS1/package/web/dashboard"
related_targets: []
---

# Course monitor

Scope: `ROS1/package/web/dashboard/`. Mode: Operate. The audience is a project presenter and viewers who need to understand physical progress through the course. Preserve the existing data, coordinate frame, live/recorded distinction and all view controls.

## Direction contract

THESIS: A clear course atlas: the physical map leads, the measured flight remains legible, and telemetry supports rather than competes.

OWN-WORLD: Orienteering-map clarity: pale mineral green map, deep forest shell, cobalt observed trail, orange drone/pickup and emerald destination. Humanist system sans; tabular measurements; geometric, labelled map symbols. No illustrative decoration.

STORY: Read Warehouse A, the loading yard and Warehouse B; find pickup, drone and dropoff; follow the actual observed trail; inspect measured status and timing. Zoom, pan, fit and follow remain ordinary map actions.

FIRST VIEWPORT: A short forest header; map occupying the full remaining height and roughly three quarters of desktop width; 288px white telemetry rail. Map heading and compact controls sit above the canvas; legend below. Screen-sized warehouse callouts and checkpoint symbols remain readable during zoom. Mobile retains a tall map above telemetry.

FORM: Grounded candidate 3, orienteering map. Other considered systems: airport wayfinding, architectural exhibition boards, scientific atlases, transit maps, museum floor plans, assembly diagrams. seed:8a96ab1b6caeb4af. User delegated selection and implementation, so no direction-approval round. Code-led.

The six catalog alternatives were declined on audience identification and product clarity: split-flap (too time-centric), consumer cards (fragments map), slide rack (obscures spatial scale), yellow signs (competes with telemetry state), acetate manual (reading surface over spatial task), cassette card (no relevant spatial language). Their discipline raises are fixed column alignment, plain labels, rank through weight, decisive landmarks, clear section grouping and right-aligned durations, respectively.

Signature interaction: screen-sized checkpoint labels and a drone marker hold their visual weight while the real geometry and observed trail zoom together. Hover/focus and follow selection use one short color transition; reduced motion removes it.

FINISH: unreviewed and undocumented is unfinished; this build ends with the finish review, the verdict, DESIGN.md, and every shipping raster carrying its provenance
