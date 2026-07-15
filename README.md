# EngineSim: A Physics-First Internal Combustion Engine Simulator

**Scope:** 6-cylinder (Inline-6, V6, Flat-6) and 8-cylinder (V8 cross-plane, V8 flat-plane, Flat-8) four-stroke spark-ignition engines, simulated from bare block to full dyno pull using first-principles thermodynamics, gas dynamics, structural mechanics, and metallurgy. No arbitrary "gaming stats" — every output is derived from a physical model with real units.

This repository contains the complete engineering blueprint and development roadmap. The documents are ordered the way the simulator should be built: solver core first, then the short block, then the systems that feed and evacuate the cylinders, then the control layer, and finally the virtual dynamometer that exercises everything.

## Document Index

| # | Document | Contents |
|---|----------|----------|
| 0 | [System Architecture](docs/00-architecture.md) | Simulation core, crank-angle solver, module graph, data model, units, numerical methods |
| 1 | [Engine Architecture & Short Block Physics](docs/01-short-block.md) | Block geometry, layouts, firing orders, slider-crank kinematics, rotating mass/inertia, harmonic balance, materials & metallurgy |
| 2 | [Valvetrain & Cylinder Head Dynamics](docs/02-valvetrain.md) | Port flow / CFM modeling, chamber types, camshaft profile mathematics, VVT, valve float and spring surge |
| 3 | [Aspiration & Airflow](docs/03-aspiration.md) | Intake resonance tuning, ITBs, turbocharging (maps, spool, wastegates, twin configurations), supercharging |
| 4 | [Fuel, Ignition & ECU](docs/04-fuel-ignition-ecu.md) | Injector/fuel-system model, fuel chemistry, combustion (Wiebe), knock (Livengood–Wu), virtual standalone ECU |
| 5 | [Exhaust & Scavenging Acoustics](docs/05-exhaust.md) | Header wave dynamics, scavenging, collector design, EGT, thermal coatings and turbo interaction |
| 6 | [Dyno & Simulation Output](docs/06-dyno-and-failures.md) | Virtual dyno procedure, output metrics (HP/TQ/BSFC/VE/IAT), catastrophic failure physics |
| 7 | [Development Roadmap](docs/07-roadmap.md) | Milestone-by-milestone build order with validation gates |
| A | [Appendix A: Reference Data](docs/appendix-a-data-tables.md) | Material properties, fuel properties, firing-order tables, empirical model constants |

## Example Engine Definitions

Machine-readable engine builds demonstrating the full data model:

- [`examples/engine-i6-30l-twin-turbo.json`](examples/engine-i6-30l-twin-turbo.json) — 3.0 L inline-6, pent-roof DOHC, twin-scroll single turbo, E85
- [`examples/engine-v8-62l-crossplane-na.json`](examples/engine-v8-62l-crossplane-na.json) — 6.2 L cross-plane V8, wedge-head pushrod, naturally aspirated, pump gas

## Design Principles

1. **Crank-angle-resolved, not RPM-lookup.** The core loop integrates cylinder state (pressure, temperature, trapped mass, burned fraction) at sub-degree resolution. Torque curves *emerge* from the physics; they are never authored.
2. **Every part is a datasheet.** A camshaft is a lift table plus a mass and a stiffness; a turbo is a compressor map plus a wheel inertia; a rod is a geometry plus a material record with real fatigue data. Swapping parts changes inputs to the solver, never the equations.
3. **Failure is continuous physics, not a random roll.** Parts accumulate stress, temperature, and fatigue exactly as computed. Catastrophic failure triggers when a physical limit is crossed (yield stress, film thickness, melt temperature, knock intensity), and the trigger is auditable.
4. **Validated per subsystem.** Every milestone in the roadmap ends with a validation gate against published data (flow-bench sheets, compressor maps, dyno charts of known engines) before the next layer is added.
