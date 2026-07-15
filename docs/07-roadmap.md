# 7. Development Roadmap

The build order follows a strict rule: **each milestone produces a runnable, testable simulator with a validation gate against real-world data.** No milestone starts until the previous gate passes. Difficulty is characterized by what must be built and what can break — the risky items are called out per milestone.

The dependency spine:

```
M1 kernel → M2 motored engine → M3 quasi-steady breathing → M4 combustion+knock
   → M5 1D wave solver ⇒ (everything interesting) → M6 valvetrain dynamics
   → M7 thermal network → M8 turbo/supercharger → M9 ECU → M10 dyno cell & failures
   → M11 materials/wear depth → M12 content, calibration & UX
```

---

## M1 — Simulation Kernel & Data Model

**Build:** the two-clock scheduler (§0.1), StateBus with compile-time units, part-record schemas + versioning (§0.7), deterministic seeded PRNG infrastructure, DAQ/recording layer, RK4/implicit integrator library, save/replay format.
**Also now:** the golden-trace regression harness — every future milestone adds traces; CI fails on any bit-level drift without an approved tolerance bump. This harness is the project's real backbone.
**Gate:** synthetic module tests; determinism proof (1,000-cycle run replayed bit-identical); units layer rejects a hand-planted J-vs-kJ bug.
**Risk:** none technical; the temptation to skip the units layer and regression harness. Do not.

## M2 — Slider-Crank & Motored Engine

**Build:** geometry stack-up + assembly validator (§0.7, §1.2), V(θ)/kinematics for all seven layouts (§1.1), J_eff(θ), crank-speed integrator, basic FMEP (bearings+rings only), balance-order bookkeeping (§1.5).
**Gate (analytic):** motored p(θ) matches isentropic compression closed-form within 0.1%; balance module reproduces the textbook table in §1.5 for all layouts (I6 all-zero, flat-plane V8 secondary-only, etc.); firing-order gas-torque superposition spectrum matches published order content for cross- vs flat-plane.
**Risk:** low. This is the milestone that locks the layout/firing-order data structures everything else reads.

## M3 — Quasi-Steady Gas Exchange (deliberately temporary)

**Build:** valve C_d·A(θ) from flow tables (§2.1), compressible orifice flow (§0.3), cam lift synthesis Mode A/B (§2.2.1), plenum-as-0D-volume, simple fixed-burn Wiebe placeholder.
**Why bother before the 1D solver:** it de-risks the cylinder ODE stack and produces a *running engine* early — morale and integration value. VE will be wrong (no waves, flat curve) and this is expected and documented.
**Gate:** trapped mass at IVC vs GT-Power-style reference cases (±3%); reverse-flow handling verified against a published low-RPM big-cam case (VE dip present).
**Risk:** scope creep — resist tuning this stage to "look right"; the wave solver replaces its results wholesale.

## M4 — Combustion, Knock & Two-Zone Thermo

**Build:** full Wiebe parameterization from S_L/turbulence (§4.4), two-zone temperatures, Woschni (§4.5), NASA-polynomial gas properties, Livengood–Wu + Douaud–Eyzat knock (§4.6), CCV machinery, preignition model.
**Gate (the big one):** reproduce published pressure traces for 3 documented engines (a pent-roof 4v, a wedge 2v, one boosted case) within ±5% p_max and ±2° CA of peak-pressure location; knock-limited spark vs octane slope matches published octane-requirement data (~1°/2 ON); MBT timing found by internal sweep lands 12–18° BTDC peak-pressure-location for all chambers.
**Risk:** **highest-fidelity risk in the project.** The burn-duration correlation's chamber coefficients need careful calibration; budget for iteration against multiple published datasets. Everything downstream (knock, EGT, turbo energy) keys off this.

## M5 — 1D Unsteady Duct Solver (the crown jewel)

**Build:** Lax–Wendroff+TVD (or HLLC) cell solver with area change, wall friction/heat source terms (§0.4), junction models (constant-pressure + momentum correction), open-end/throttle/valve boundaries via method of characteristics, duct-graph compiler from intake/exhaust part records, SIMD/threading pass.
**Gate (multi-stage):**
1. Sod shock tube vs analytic (wave-capturing proof);
2. Organ-pipe resonance frequency ±1% incl. end correction;
3. Single-cylinder tuned-runner VE curve reproduces the classic Helmholtz hump within ±150 RPM of theory;
4. Full engine: I6 with tuned ITBs and long-tube headers shows VE > 105% at tune RPM; log-manifold cross-plane V8 vs 180° headers reproduces the documented midrange delta direction and magnitude (±30%);
5. Tailpipe audio spot-check: cross-plane vs flat-plane V8 renders are blind-identifiable by test listeners.
**Risk:** high engineering effort (the numerics must be second-order and stable at junctions under reverse flow); performance budget pressure. This milestone is why the architecture forbids quasi-steady shortcuts elsewhere — once it lands, docs 3 and 5 are mostly *content*, not code.

## M6 — Valvetrain Multi-Body Dynamics

**Build:** m_eff dynamics, float/loft/bounce (§2.4), 3-mass spring surge + fatigue, compliance chain (pushrod/rocker stiffness), hydraulic lifter state model, VVT phaser dynamics + cam switching, lash thermal model.
**Gate:** float RPM prediction vs published spring/mass test data (±150 RPM); beehive-vs-cylindrical spring surge margin difference reproduced; Ti retainer float-RPM delta ≈ +150–250 RPM emerges (never hard-coded); VVT sweep shifts VE hump as predicted by the M5 solver's fixed-phase family envelope.
**Risk:** moderate — numerically stiff contact events; use event-detection stepping around bounce.

## M7 — Thermal Network

**Build:** nodal graph compiler from build records (§0.6), implicit solver, oil/coolant loops with pumps/thermostat/radiator parts, clearance-vs-temperature engine (§1.7a), heat-soak dynamics, wall-temperature feedback into Woschni/knock/duct walls.
**Gate:** warm-up trace (oil/coolant time constants) vs instrumented reference engine within ±15%; piston crown temps at WOT within published band (270–330 °C gasoline NA); IAT heat-soak recovery between pulls matches intercooler test data shape.
**Risk:** graph bookkeeping more than physics; keep node granularity configurable.

## M8 — Forced Induction

**Build:** compressor/turbine map interpolation + extrapolation (§3.2.1–3.2.2), shaft ODE, surge/choke behaviors, wastegate/BOV/boost-solenoid parts, intercooler ε-NTU + soak, Roots/screw/centrifugal models + belt drive (§3.3), sequential/parallel/twin-scroll configurations.
**Gate:** steady operating points land on the real map lines (by construction) — validate *transients*: spool time to target boost vs published turbo test (±20%); twin-scroll vs open-housing spool delta direction+magnitude on the cross-plane V8; Roots vs centrifugal boost-curve shapes; header-wrap → measurable spool improvement (§5.4 chain) present.
**Risk:** map extrapolation below lowest speed line is the classic pitfall — use the zero-speed anchor method and validate spool-from-idle carefully.

## M9 — Virtual ECU & Fuel System

**Build:** sensor models with lag/noise, table engine + UI grid editing, fueling pipeline (VE-table → PW with deadtime/X-tau), closed loops (λ, knock retard, boost PID, idle), protection strategies, flex fuel, VE-learn autotune, fuel-system hardware (pump curves, rail dynamics, regulator).
**Gate:** end-to-end tuning session test: start from a deliberately-wrong VE table, run the documented tuning workflow, converge to true VE within 2% across visited cells; induced rail-sag scenario leans exactly per pump curve math; knock-retard loop recovers a borderline tune without failure.
**Risk:** low physics risk, high UX risk — this is the user's main interface; invest in the table editor and trace overlay early.

## M10 — Dyno Cell, Procedures & Failure Engine

**Build:** four brake models + control modes (§6.1), start/warm-up procedure with all gates (§6.2), DAQ + all graphs (§6.4), correction factors, the full failure-trigger table (§6.5) with cascade propagation, teardown/failure-analysis reporting (§6.6), wear accumulators.
**Gate:** golden-path acceptance test — build the two example engines (see `examples/`), run the full procedure, hit their target outputs (below); failure drills: scripted lean-out melts a piston with correct precursor sequence; overspeed throws a rod at the fatigue-predicted cycle count ±10%; every failure report names the true root cause.
**Risk:** cascade logic combinatorics — keep consequences as physics state changes (holed piston = big orifice + zero gas torque), never as scripted outcomes.

## M11 — Materials & Longevity Depth

**Build:** full S-N fatigue accounting with Miner sums everywhere flagged in docs 1/2/5, wear models (rings/bores/lobes/chains), bearing film Stribeck regime map, torsional chain + damper part records, NVH reporting, salvage/teardown economy hooks.
**Gate:** relative life ordering sanity panel (cast vs forged crank life ratio under identical abuse ≈ published fatigue-limit ratio); torsional critical RPM for a documented I6 within ±5%.

## M12 — Content, Calibration & Polish

**Build:** parts catalog population (blocks/cranks/rods/pistons/heads/cams/turbos/blowers/fuel systems for all seven layouts — every entry a real-datasheet-shaped record), the two showcase example engines refined into guided builds, build-assistant heuristics (runner/header length suggesters — UI sugar over the solver), audio pipeline polish, optimization batch runner (parameter sweeps across cam/runner/boost space), documentation.
**Gate:** blind validation — three engines built to match real published dyno charts (one NA I6, one NA cross-plane V8, one turbo V8); corrected power within ±5% and curve *shape* correlation R² > 0.98 without per-engine fudge factors. **This is the "most accurate ever" claim made falsifiable.**

---

## Cross-Cutting Workstreams (run continuously)

- **Validation library:** every published dataset used at any gate is archived with provenance in `/validation` (flow sheets, compressor maps, dyno charts, pressure traces).
- **Performance:** budget tracked per milestone (§0.8 target: real-time 8-cyl @ Δθ=0.25° on 4 cores); SIMD/threading debt paid at M5 and M8, not "later."
- **Numerical hygiene:** energy/mass conservation audits every milestone (cycle-integrated imbalance < 0.1%); the audit is a CI test.
- **Determinism:** replay-bit-exactness re-proven at every milestone (it *will* break when threading lands at M5 — plan the reduction-order fix then).

## Team-Shape Notes

Three specialist tracks map cleanly onto the milestone spine: (a) numerics/solver engineer (M1, M5, M7 kernels), (b) engine-systems physicist (M3, M4, M6, M8 models + all calibration gates), (c) systems/UX engineer (data model, ECU UI, dyno cell, DAQ/plots). The calibration role is the least compressible: gates M4, M5, M8 and M12 live or die on patient comparison against real data.

---

*Appendix: [Reference Data Tables](appendix-a-data-tables.md)*
