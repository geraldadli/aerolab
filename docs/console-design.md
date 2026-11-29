# AeroLab shared ATC console

Checkpoint: 16 November 2026. All three public labs now share the dark brutalist ATC design.

- Aircraft Flight: `/flight.html` — trainer replay and design comparison.
- Airfoil Lab: `/airfoils.html` — three-section comparison, polar plots and measured-data overlays.
- Wing Fundamentals: `/` — schematic wind tunnel, wing controls, local notebook and model explanation.

`dist/console.css` provides the shared palette, typography, navigation, square controls, dark panels, notebook tables and dialogs. Load it after the original layout styles. Aircraft Flight loads `flight.css` after it for its simulation-specific layout. The canvas/SVG palettes live in `app.js`, `airfoils.js` and `flight-3d.js`.

Lime marks controls and selected options. Lift arrows are blue and drag arrows orange throughout. Airfoil identity colors are blue (E387), orange (SD7037) and green (Clark-Y), shared by curves, card geometry and legends. Amber marks guidance warnings and extrapolation policy regions. Colors identify different things in different panels; keep the visible text labels with them.

Physics, data, authentication and consent behavior are unchanged. Mobile layouts put the visualization first and allow horizontal navigation within the tab strip. The cloud airfoil data remain uncached; the local preview used an in-memory proxy to the existing public datasets.

Validation: 43 tests passed. Desktop and 390 px mobile layouts checked without page overflow. Wing sliders, baseline comparison, extrapolation warning, notebook/model views and save/settings dialogs checked. Airfoil selection, technical mode, plot selection, measured overlay, unsupported-condition guidance and pinned comparisons checked. Browser error logs were empty. Flight still loads its trainer comparison with the shared stylesheet.

Deployment uses `scripts/deploy-flight.cjs`, which now includes the shared stylesheet and both lab renderer scripts. It merges the live manifest and preserves all 17 cloud airfoil files; do not replace it with a full deploy from this incomplete local dataset checkout. Cache version is `aerolab-v11`.

Published screenshots: [Airfoil Lab](assets/airfoil-atc-console.jpg), [Wing Fundamentals](assets/wing-atc-console.jpg). These are actual UI captures; older story screenshots remain historical evidence of the previous design.

## Navigation and model-purpose checkpoint

The top navigation now has two workspaces: Aircraft Flight and Aerodynamics. Aerodynamics contains Airfoil Comparison and Wing Fundamentals. Only Wing Fundamentals shows its local Simulation / Experiments / Model & assumptions controls. Airfoil evidence remains in the scrollable page, with no top-level evidence tab. Existing page URLs, notebook data and cloud configuration are retained.

Airfoil Comparison evaluates named 2D sections using NeuralFoil predictions, with separate wind-tunnel observations. It reports section L/D and forces per metre of span, without finite-wing induced drag. Wing Fundamentals uses illustrative generic profiles and a simple finite-wing model to teach the effects of size, aspect ratio, airspeed and altitude; its flow animation is schematic. The two do not share a selected airfoil or form a validated design pipeline. Its efficiency is labelled Wing L/D · estimate. Neither view automatically optimizes L/D. The trainer optimizer still searches for shortest supported takeoff, not maximum L/D.

Navigation verification: local wing views switch independently of the selected Aerodynamics workspace; return to Simulation works; both aerodynamics tools fit a 390 px screen without page overflow; airfoil evidence remains accessible below; all 43 existing tests pass. Updated navigation screenshot: [Wing subtabs](assets/navigation-wing.jpg).
