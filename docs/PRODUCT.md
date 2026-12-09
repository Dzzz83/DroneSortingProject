# Drone Sorting Project

<!-- impeccable:product-schema 1 -->

## Platform

web

## Users

The project presenter and an audience viewing a Unity + ROS warehouse-delivery demonstration. The dashboard should make the course and drone progress understandable at a glance, including on a presentation screen.

## Product Purpose

A local, read-only course monitor showing physical drone position, observed trail and measured telemetry alongside the existing simulation.

## Operating Context

The supported live service runs on port 10002 with combined delivery or navigation-only workflows. Port 10003 was used for a temporary saved-flight preview during the redesign; that adapter is not part of the repository or the supported launch workflow. Recorded data must remain labelled as recorded.

## Capabilities and Constraints

- Preserve the buildless HTML/CSS/JavaScript/SVG stack and existing map controls, keyboard access, telemetry, units, data-quality warnings and reconnection behavior.
- ROS coordinates are metres: X right, Y up, Z altitude. Equal map scale must be retained.
- ROS owns movement and planning; Unity owns physical execution, sensing and package mechanics. The dashboard has no control authority.
- The scene export is display geometry, never navigation input. Gaps and partial observations remain explicit.
- Full delivery supports depth and heuristic avoidance. The monitor labels the selected mode; common metrics remain available without depth planner diagnostics. Saved multi-run comparison/export is not a supported feature.
- Scope: the course dashboard, with map visibility and readable warehouse, pickup and dropoff labels ahead of supporting telemetry.

## Evidence on Hand

See [operations](operations.md#live-course-dashboard) for supported behavior and [verification](verification.md) for recorded results and image provenance. Screenshots and recorded previews do not establish a new flight or performance outcome.

## Accessibility & Inclusion

Presentation-screen legibility, sufficient contrast, keyboard-operable controls and responsive layouts are required by this redesign brief. Do not rely on color alone to distinguish key map objects.

## Open Decisions

No standing branding or broader design-workflow preference was supplied. Visual direction for this dashboard was delegated to the implementing agent.
