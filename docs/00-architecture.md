# 0. System Architecture

This document defines the simulation core: the numerical engine, the module graph, the data model, and the conventions every subsystem document builds on. Read this first — documents 1–6 define *models*; this document defines the *machine that runs them*.

---

## 0.1 What Kind of Simulator This Is

Engine simulation spans a fidelity spectrum:

| Tier | Method | Time step | Used by |
|------|--------|-----------|---------|
| 0D map-based | Torque = f(RPM, throttle) lookup | 10–100 ms | Arcade games |
| **0D/1D crank-angle-resolved** | **Filling-and-emptying + 1D gas dynamics in ducts** | **0.1–0.5° crank angle** | **GT-Power, Ricardo WAVE, AVL BOOST — and this simulator** |
| 3D CFD/FEA | Full Navier–Stokes in-cylinder | µs | OEM combustion R&D |

We target the middle tier: **zero-dimensional thermodynamics inside each cylinder** (pressure/temperature uniform within a zone, resolved per crank-angle step) coupled to **one-dimensional unsteady compressible gas dynamics in every duct** (runners, ports, primaries, collectors). This is the same architecture as the industry-standard tools OEMs use for performance development, and it is the minimum fidelity at which cam timing, runner length, header design, and turbo matching produce *emergent* — not scripted — effects on the torque curve.

### The two clocks

The simulator runs two coupled loops:

1. **Fast loop (crank-angle domain).** Advances at Δθ = 0.25° of crankshaft rotation (configurable 0.1–0.5°). At 8,000 RPM, 0.25° ≈ 5.2 µs. Everything that varies within a cycle lives here: cylinder pressure, valve lift, port wave dynamics, injection, spark, knock integral.
2. **Slow loop (thermal/mechanical domain).** Advances at Δt = 1–10 ms. Everything with a large time constant lives here: coolant and oil temperature, metal temperatures (piston crown, valve, liner, turbine housing), turbo shaft speed, dyno load control, fatigue accumulation.

The fast loop hands the slow loop cycle-averaged heat fluxes and torque; the slow loop hands the fast loop boundary temperatures and shaft speeds. This split is what makes an 8,000 RPM pull with wall-temperature feedback computable in real time on desktop hardware.

---

## 0.2 Module Graph

```
                         ┌────────────────────────────────────────────┐
                         │              SIMULATION KERNEL             │
                         │  crank-angle integrator · event scheduler  │
                         │  1D duct solver · thermal network solver   │
                         └───────┬────────────────────────────┬───────┘
                                 │ per-θ state                │ per-Δt state
        ┌────────────────────────┼────────────────────────────┼──────────────────────┐
        │                        │                            │                      │
┌───────▼───────┐    ┌───────────▼───────────┐   ┌────────────▼─────────┐  ┌─────────▼────────┐
│  SHORT BLOCK   │    │  GAS EXCHANGE          │   │  THERMAL NETWORK     │  │  DYNO / LOAD      │
│  (doc 1)       │    │  (docs 2, 3, 5)        │   │  (docs 1, 5, 6)      │  │  (doc 6)          │
│ slider-crank   │    │ valve flow · cam lift  │   │ coolant · oil ·      │  │ brake model ·     │
│ kinematics     │    │ intake ducts · exhaust │   │ metal masses ·       │  │ inertia · PID     │
│ gas torque     │    │ ducts · turbo/blower   │   │ intercooler          │  │ sweep control     │
│ friction (FMEP)│    │ boundary conditions    │   │                      │  │                   │
│ balance/NVH    │    └───────────┬───────────┘   └──────────────────────┘  └──────────────────┘
└───────┬───────┘                │
        │             ┌──────────▼──────────┐    ┌──────────────────────┐
        │             │  COMBUSTION          │    │  VIRTUAL ECU (doc 4) │
        └────────────▶│  (doc 4)             │◀───│ VE/AFR/spark tables  │
                      │ Wiebe burn · Woschni │    │ boost control · VVT  │
                      │ heat transfer · knock│    │ targets · protection │
                      └──────────┬──────────┘    └──────────────────────┘
                                 │
                      ┌──────────▼──────────┐
                      │  STRUCTURAL / FAILURE│
                      │  (docs 1, 6)         │
                      │ stress · fatigue ·   │
                      │ film thickness ·     │
                      │ failure triggers     │
                      └─────────────────────┘
```

Every module implements a common interface:

```
interface SimModule {
    configure(parts: PartSet, geometry: EngineGeometry): void
    // fast loop — called every Δθ
    stepCrankAngle(θ: rad, ω: rad/s, bus: StateBus): void
    // slow loop — called every Δt
    stepThermal(dt: s, bus: StateBus): void
    // continuous health check — may raise FailureEvent
    checkLimits(bus: StateBus): FailureEvent | null
}
```

The `StateBus` is a strongly-typed blackboard: modules publish physical quantities (SI units enforced at compile time via a units-of-measure type layer) and subscribe to what they need. No module calls another directly; this is what makes an engine with ITBs + individual runners interchangeable with a single-plenum twin-turbo V8 without touching solver code.

---

## 0.3 The Cylinder: Zero-Dimensional Thermodynamic Core

Each cylinder is an open thermodynamic system. State vector per cylinder:

- `m` — trapped gas mass (kg), split into air, fuel vapor, residual burned gas
- `T` — bulk gas temperature (K); during combustion, two zones (burned/unburned) — see §4.4
- `p` — pressure (Pa)
- `x_b` — mass fraction burned
- `V(θ)` — volume from slider-crank kinematics (doc 1)

Governing equation — First Law for an open system, differentiated with respect to crank angle:

```
dU/dθ = δQ_comb/dθ − δQ_wall/dθ − p·dV/dθ + Σ(h_i · dm_i/dθ)
```

Expanded with ideal-gas internal energy `U = m·c_v(T)·T` and solved for pressure each step:

```
dp/dθ = [ (γ−1)/V ] · [ dQ_comb/dθ − dQ_wall/dθ + Σ(h_i·dm_i/dθ) ] − γ·(p/V)·dV/dθ
```

where:

- `dQ_comb/dθ` — heat release from the Wiebe combustion model (doc 4, §4.4)
- `dQ_wall/dθ` — convective loss via Woschni correlation (doc 4, §4.5)
- `dm_i/dθ` — mass flux through intake valve, exhaust valve, injector, and blow-by, each with its enthalpy `h_i`
- `γ(T, composition)` — ratio of specific heats, evaluated from NASA 7-coefficient polynomials for air, fuel vapor, and combustion products (not a constant 1.4 — γ falls to ~1.25 at flame temperatures, and getting this wrong skews IMEP by >5%)

Gas properties: the working fluid is a three-component mixture (fresh air, fuel vapor, stoichiometric burned products). `c_p(T)`, `c_v(T)`, `h(T)` for each species come from NASA polynomial fits; the mixture is mass-weighted. Residual gas fraction is tracked cycle-to-cycle — it is the physical carrier of the cam-overlap and EGR-dilution effects on knock and idle stability.

### Valve mass flux

Flow through each valve is compressible orifice flow with an experimentally-derived discharge coefficient (doc 2 defines where `C_d(L/D)` comes from):

```
dm/dt = C_d·A_ref · (p_up/√(R·T_up)) · ψ(p_down/p_up)

ψ(r) = √( 2γ/(γ−1) · (r^(2/γ) − r^((γ+1)/γ)) )      subsonic
ψ_choked = √γ · (2/(γ+1))^((γ+1)/(2(γ−1)))            r ≤ r_crit = (2/(γ+1))^(γ/(γ−1))
```

Flow direction is resolved every step — reverse flow through the intake valve at low RPM with a long-duration cam is a real phenomenon (it is *the* mechanism behind "cammy" engines losing low-end torque) and must be captured, including the enthalpy and composition it carries back into the runner.

---

## 0.4 Ducts: One-Dimensional Unsteady Gas Dynamics

Every runner, port, primary tube, and collector is discretized into cells of length 10–25 mm. The solver integrates the 1D Euler equations with source terms:

```
∂U/∂t + ∂F(U)/∂x = S(U)

U = [ρ, ρu, ρE]ᵀ
F = [ρu, ρu² + p, u(ρE + p)]ᵀ
S = [0, −ρu|u|·f·(2/D) − ρu·(dA/dx)/A·u, −q_wall + friction work]ᵀ
```

- **Numerical scheme:** two-step Lax–Wendroff with a TVD flux limiter (or equivalently HLLC approximate Riemann solver — implementer's choice; both are proven in commercial engine codes). Must be second-order in space to hold wave steepness over 40+ cell runners; first-order schemes smear the pressure waves that intake/exhaust tuning depends on and will *silently destroy* the resonance physics in docs 3 and 5.
- **CFL condition:** Δt_duct ≤ CFL·Δx/(|u|+a), CFL ≈ 0.8. The duct solver sub-steps within each crank-angle step as needed.
- **Area changes** (tapered runners, megaphones, collectors) enter through `dA/dx`.
- **Junctions** (plenum-to-runner, 4-into-1 collectors, X-pipes, Y-merges): constant-pressure junction model with momentum correction coefficients per branch angle — this is the standard approach and is what makes an X-pipe behave differently from an H-pipe (doc 5).
- **Boundary conditions:** valve boundary (couples to cylinder via §0.3 orifice flow, using the method of characteristics to hand off wave states), open pipe end (atmospheric with end-correction length `ΔL = 0.6·r` for radiation impedance), throttle (variable-area orifice), turbomachine (map-based boundary, doc 3).
- **Wall interaction:** each cell has a wall temperature node (fed by the slow-loop thermal network) and exchanges heat via the Colburn analogy; friction factor from Swamee–Jain on surface roughness (cast iron port ε≈25 µm vs. extrude-honed ε≈3 µm — port surface finish is a real, simulated parameter).

**Why 1D and not quasi-steady:** runner tuning (doc 3), header scavenging (doc 5), and ITB throttle response are *wave* phenomena. A quasi-steady orifice chain cannot produce a VE curve with resonance humps at the correct RPM. The 1D solver is the single most important architectural commitment in this design.

---

## 0.5 Crankshaft Dynamics and the Speed Loop

The crankshaft is not a fixed-speed boundary condition. Angular acceleration is integrated from the torque balance:

```
J_eff(θ)·dω/dt = Σ_cyl T_gas,i(θ) − T_friction(θ, ω, T_oil) − T_accessory(ω) − T_load(ω)
```

- `T_gas,i(θ)` — instantaneous gas torque per cylinder from `p_cyl·A_piston·(dx/dθ)` via slider-crank geometry (doc 1)
- `J_eff(θ)` — effective inertia including the θ-dependent reciprocating contribution (doc 1, §1.4)
- `T_friction` — FMEP model resolved into components (doc 1, §1.6)
- `T_load` — dyno brake torque (doc 6)

Integrating speed rather than fixing it gives us, for free: realistic cranking/starting, idle stability (or instability with a big cam), inter-cycle speed fluctuation (what a real dyno's inertia smooths), rev-matching transients, and flywheel mass effects on transient dynos.

Torsional vibration of the crank itself (mode shapes, damper tuning) is modeled as a lumped 6–9 mass torsional chain in the slow loop, excited by the per-cylinder gas torque harmonics — see doc 1, §1.5.

---

## 0.6 Thermal Network (Slow Loop)

A lumped-capacitance nodal network, one graph per engine build, solved implicitly (backward Euler — the stiffness ratio between a 0.2 kg exhaust valve and 80 kg of block iron demands it):

Nodes (typical build ≈ 40–80 nodes): piston crown / ring land / skirt (per cylinder), liner top/mid/bottom, head deck, exhaust valve, intake valve, exhaust port wall, primary tube segments, turbine housing, compressor housing, intercooler core, coolant (per bank + radiator), oil (sump, main gallery, piston squirters), block bulk, ambient.

Edges: conduction (geometry/material k from doc 1 material records), convection (gas-side from Woschni cycle-averaged flux; coolant-side Dittus–Boelter; oil jet cooling per squirter flow), radiation (exhaust components only, ε≈0.7 bare steel, 0.35 ceramic-coated — doc 5).

This network is what makes: heat soak raise IAT between dyno pulls, header wrap raise turbine inlet energy, an aluminum block reach operating temp faster than iron, and a lean cylinder's piston crown walk up toward melting over consecutive seconds rather than instantly (doc 6 failure states).

---

## 0.7 Data Model

### Part records

Every installable component is a versioned, immutable datasheet. Assembly = a tree of part references + fitment parameters (deck clearance, gasket thickness, cam phase, etc.). Schema families:

```
EngineBlock      { layout, bore, boreSpacing, deckHeight, bankAngle, mainJournalDia,
                   material→MaterialRef, waterJacketVol, mainWebArea, linerType, maxSafeBore }
Crankshaft       { strokeNominal, plane (cross|flat|boxer), journalDias, counterweightConfig,
                   material→MaterialRef, massKg, J_crank, ovalityLimit, ...}
ConnectingRod    { centerLength, beamType (I|H), smallEndDia, bigEndDia, boltSpec,
                   massTotal, massReciprocatingFraction, material→MaterialRef, fatigueCurve }
Piston           { compressionHeight, domeVolume (±cc), skirtCoating, ringPack,
                   massG, pinOffset, crownThickness, material→MaterialRef }
CylinderHead     { chamberType, chamberVol, valveAngles, portFlowTable[lift→CFM@28"],
                   portGeometry (len, minCSA, taper), material→MaterialRef, maxSpringSeatLoad }
CamshaftLobe     { liftTable[θ→mm] @0.1° resolution, or SVAJ polynomial spec, baseCircle,
                   followerType (flat|roller), ...}   // doc 2 defines both authoring modes
Turbocharger     { compressorMap, turbineMap, J_shaft, A_R, wheelDias, trim,
                   bearingType (journal|BB), maxShaftSpeed, housingMass }
Injector         { staticFlow_cc_min@3bar, minPulseWidth, deadTimeTable[V→ms], sprayAngle }
Material         { ρ, E, σ_yield(T), σ_ultimate(T), fatigueSN_curve, k(T), c_p, α_thermal(T),
                   T_melt/T_solidus, hardness, frictionPairTable }
```

All quantities SI internally; imperial display (CFM @ 28" H₂O, duration @ 0.050", lb/hr injectors) handled at the presentation layer only — mixed units inside the solver is how real engine programs get wrecked.

### Assembly validation

Before simulation, a **static build validator** runs: piston-to-head clearance from deck height/gasket/dome geometry, piston-to-valve clearance swept through full cycle at the installed cam phase (3D swept-volume check at TDC overlap ±40°), rod bolt stretch spec vs. rod material, spring coil-bind vs. max lift, spring installed height vs. seat pressure, bore/stroke feasibility vs. block limits. A build that fails validation cannot be started — same as a real engine shop's blueprint sheet.

---

## 0.8 Numerical Integration Summary

| Domain | Method | Step | Rationale |
|--------|--------|------|-----------|
| Cylinder ODEs | RK4 in θ | 0.25° CA | Non-stiff within a step; RK4 gives 4th-order phase accuracy on the pressure trace |
| 1D ducts | Lax–Wendroff+TVD / HLLC | CFL-limited sub-steps | Wave-capturing, 2nd order |
| Crank speed | Semi-implicit Euler | per fast step | Coupled to J_eff(θ) |
| Turbo shaft | RK2 | 0.1 ms | Moderate stiffness (spool τ ~100 ms) |
| Thermal network | Backward Euler | 1–10 ms | Stiff (τ from 0.05 s to 500 s) |
| Torsional chain | Newmark-β | 0.05 ms during resonance sweep | Structural dynamics standard |
| Knock integral | Trapezoidal accumulation | per fast step | Livengood–Wu (doc 4) |

**Determinism requirement:** identical build + identical dyno script ⇒ bit-identical output. All stochastic elements (cycle-to-cycle combustion variability, §4.4) use a seeded PRNG stored with the run, so a failure at 7,400 RPM on pull #3 is exactly reproducible for debugging and for the user's post-mortem teardown report.

**Performance budget:** an 8-cylinder build with ~300 duct cells at Δθ=0.25° requires ≈ 2–4 M cell-updates per engine revolution. With SIMD over cells and one thread per bank/duct-group, real-time at 8,000 RPM is achievable on 4 modern cores; a 20 s dyno pull renders faster than real time or can run batch (many builds in parallel for optimization sweeps).

---

## 0.9 What Is Deliberately Simplified (and Why It's Safe)

Honest engineering means declaring the fidelity boundary:

1. **In-cylinder charge motion (swirl/tumble)** is not resolved in 3D; its effect enters through the Wiebe burn-duration correlation's charge-motion coefficient calibrated per chamber type (doc 4). Adequate because we predict performance, not emissions.
2. **Ring dynamics** (flutter, twist) reduced to a blow-by orifice model + friction term. Adequate below ~10,500 RPM where ring flutter is spring-pack-dominated; flagged as a limit.
3. **Crank torsion** is lumped-mass, not FE. Standard practice even at OEMs for damper selection.
4. **Fuel films/wall wetting** modeled with a single-τ X-tau transient fueling model rather than droplet tracking. Sufficient for dyno steady-state and ramped pulls.
5. **Combustion chemistry** is a two-zone burned/unburned model with equilibrium products, not detailed kinetics — except knock, which uses an induction-time integral fitted to real fuel ignition-delay data (doc 4). This is exactly the compromise commercial 1D codes make.

Each simplification is a named, versioned model that can be upgraded without touching the architecture.

---

*Next: [Document 1 — Engine Architecture & Short Block Physics](01-short-block.md)*
