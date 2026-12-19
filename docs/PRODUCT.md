# Drone Sorting Project

<!-- impeccable:product-schema 1 -->

## Platform

web

## Users

The project presenter and an audience viewing a Unity + ROS warehouse-delivery demonstration. The dashboard should make the course and drone progress understandable at a glance, including on a presentation screen.

## Product Purpose

Live Monitor shows physical position, the observed trail, flight measurements and package attachment during loaded navigation from Warehouse A to Warehouse B.

## Operating Context

[Live Monitor](operations.md#manual-dashboard-comparison) runs at `http://localhost:10002/` and `/live` with `dashboard:=true`. It works without PostgreSQL. The supported scene starts with a fixture-attached package. Arrival at the goal does not confirm delivery.

Developers use [Run Analysis and Diagnostics](operations.md#live-analysis-and-diagnostics) during tests. [History and Comparison](operations.md#offline-dashboard) run separately at `http://127.0.0.1:10003/history`. Preserve units and coverage when presenting results to teammates. Distinguish physical acceptance from the benchmark speed verdict. Keep live data, saved measurements and synthetic examples clearly labelled.

## Capabilities and Constraints

- Preserve the buildless HTML/CSS/JavaScript/SVG stack and existing map controls, keyboard access, telemetry, units, data-quality warnings and reconnection behavior.
- ROS coordinates are metres: X right, Y up, Z altitude. Equal map scale must be retained.
- ROS owns movement and planning; Unity owns physical execution, sensing and package mechanics. The dashboard has no control authority.
- The scene export is display geometry, never navigation input. Gaps and partial observations remain explicit.
- Display the selected planner (A*, D* Lite, heuristic or PPO). Show connection and flight state separately. Clear stale live values, retain a labelled terminal summary through disconnect and reset it on a new run.
- Keep the map at roughly three quarters of desktop width and stack the status panel below it on phones. Keep technical details in the Diagnostics disclosure. See the [design guide](DESIGN.md) for map colors and control conventions.

## Evidence on Hand

See [operations](operations.md#loaded-navigation) for supported behavior and [verification](verification.md) for recorded results and image provenance. Screenshots and recorded previews do not establish a new flight or performance outcome.

## Accessibility & Inclusion

Presentation-screen legibility, sufficient contrast, keyboard-operable controls and responsive layouts are required by this redesign brief. Do not rely on color alone to distinguish key map objects.

## Open Decisions

The user chose code-first builds and manual Impeccable checks. The full archived design guide describes the earlier course monitor. Use the [Live Monitor evidence](verification.md#checkpoint-9-live-monitor) for the current layout.
