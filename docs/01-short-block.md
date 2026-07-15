# 1. Engine Architecture & Short Block Physics

The short block is the geometric and inertial foundation: it defines the volume trace `V(θ)` every thermodynamic calculation runs against, the forces every structural limit is checked against, and the friction floor every horsepower number is net of.

---

## 1.1 Block Geometry & Layout Parameters

### Core dimensional parameters (per block record)

| Parameter | Symbol | Typical range (this scope) | Role in simulation |
|-----------|--------|---------------------------|--------------------|
| Bore | B | 79–108 mm | Piston area, valve size ceiling, knock path length |
| Stroke (crank-defined) | S = 2r | 66–102 mm | Displacement, mean piston speed, rod angularity |
| Deck height | H_deck | 200–260 mm (I6/V), 190–230 mm (flat) | Stack-up constraint: H_deck = S/2 + L_rod + h_comp + c_deck |
| Bore spacing | s_bore | 96–115 mm | Max overbore, head-gasket bridge width (failure input, doc 6), liner wall thickness |
| Bank angle | φ_bank | 0° (I6), 60/90° (V6), 90° (V8), 180° (flat) | Balance equations, packaging, exhaust routing |
| Bank stagger (V/flat) | — | 17–25 mm | Rod-pair offset on shared pins → rocking couple term |
| Main journal diameter | d_main | 56–70 mm | Bearing speed/load, friction term, crank stiffness |
| Water jacket volume | V_wj | 3–8 L | Thermal network capacitance |
| Cylinder liner | — | parent-bore / wet / dry sleeve | Bore distortion model, heat path, max power ceiling |

**Derived quantities:**

```
V_disp   = n_cyl · (π/4)·B²·S
CR       = (V_disp/n_cyl + V_clearance) / V_clearance
V_clearance = V_chamber + V_gasket + V_deck ± V_dome/dish + V_valve_reliefs + V_crevice
V_gasket = (π/4)·B_gasket²·t_gasket_compressed
V_deck   = (π/4)·B²·c_deck                       (piston-below-deck positive)
Mean piston speed:  c_m = 2·S·N/60   [m/s]
```

Mean piston speed is a primary durability index: ~20 m/s sustained for cast pistons, ~26–28 m/s for forged race hardware — the simulator does not hard-cap it, but ring/skirt friction, ring-seal degradation, and inertia loads all scale with it, so the physics enforces the limit organically.

**Bore/stroke ratio effects (all emergent, none scripted):**
- Oversquare (B/S > 1): bigger valve curtain area → head flow ceiling rises (doc 2); lower c_m for a given RPM → inertia limit moves up; longer flame travel → knock-limited timing at high load (doc 4).
- Undersquare: better surface/volume ratio at TDC → less wall heat loss, more torque per liter at low RPM, lower RPM ceiling.

### Layout definitions and firing orders

The crank phase table + firing order fully determine gas-torque superposition, intake/exhaust pulse spacing (docs 3/5), and balance state (§1.5). Defaults (user-editable — custom crank grinds are a supported build option):

| Layout | Bank angle | Crankpin arrangement | Even-fire interval | Default firing order | Notes |
|--------|-----------|----------------------|--------------------|--------------------|-------|
| **I6** | — | 6 pins @ 120°, mirror-symmetric (1&6, 2&5, 3&4 paired) | 120° | **1-5-3-6-2-4** | Fully self-balanced (§1.5) |
| **V6 @ 60°** | 60° | 6 pins, 60° splay per pair | 120° | **1-2-3-4-5-6** (odd bank 1-3-5, even 2-4-6) | Compact; needs pin offset for even fire |
| **V6 @ 90°** | 90° | 3 shared pins + 30° split-pin offset for even fire | 120° (split-pin) or 90/150° (odd-fire) | **1-6-5-4-3-2** | Both variants supported; odd-fire changes exhaust pulse spacing audibly and aerodynamically |
| **Flat-6** | 180° (boxer) | 6 pins @ 120°, opposed pairs on separate pins | 120° | **1-6-2-4-3-5** | Boxer (not 180° V): pistons mirror each other |
| **V8 cross-plane** | 90° | 4 shared pins @ 0/90/270/180° | 90° | **1-8-4-3-6-5-7-2** (GM numbering) / **1-3-7-2-6-5-4-8** (Ford) | Per-bank firing is irregular (L-R-L-L-R-L-R-R) → the burble, and the exhaust-pulse pairing problem (doc 5) |
| **V8 flat-plane** | 90° | 4 shared pins @ 0/180/180/0° | 90° | **1-5-3-7-4-8-2-6** | Per-bank alternation is perfectly regular → even 180° pulses per bank (doc 5 scavenging advantage), but secondary shake (§1.5) |
| **Flat-8** | 180° (boxer) | 8 pins, opposed pairs, 90° phasing | 90° | **1-5-4-8-3-7-2-6** | Racing configuration (e.g., 917-style); near-perfect balance |

Cylinder numbering conventions are stored per-layout with a bank/position map so firing order, wiring (doc 4), and header routing (doc 5) stay consistent.

---

## 1.2 Slider-Crank Kinematics (the geometric heart)

With crank radius `r = S/2`, rod center length `L`, rod ratio `n = L/r`, and optional piston pin offset `x_off`:

**Piston position** (from TDC, exact form):

```
s(θ) = r·(1 − cos θ) + L·(1 − √(1 − ((r·sin θ − x_off)/L)²))
```

**Velocity and acceleration** (series form, used for force decomposition into orders):

```
ṡ(θ) ≈ r·ω·( sin θ + (1/(2n))·sin 2θ )
s̈(θ) ≈ r·ω²·( cos θ + (1/n)·cos 2θ )        [primary + secondary terms]
```

The exact form drives `V(θ)` for thermodynamics; the series form drives the balance bookkeeping (§1.5), because "secondary imbalance" *is* the `cos 2θ / n` term.

**Cylinder volume:**

```
V(θ) = V_clearance + (π/4)·B² · s(θ)
```

**Instantaneous gas torque per cylinder** (published to the crank-speed integrator, §0.5):

```
T_gas(θ) = (p_cyl(θ) − p_crankcase) · (π/4)·B² · r·sin(θ + φ) / cos φ
where  sin φ = (r·sin θ − x_off)/L      (rod obliquity angle)
```

### Rod ratio (L/r) as a first-class tuning parameter

| Effect of **low** n (≈1.5–1.7, short rod) | Effect of **high** n (≈1.9–2.2, long rod) |
|---|---|
| Piston dwells less at TDC → slightly lower effective compression heating time | More TDC dwell → better combustion phasing tolerance, slightly more knock-prone at same CR |
| Higher peak rod angularity → higher piston side thrust `F_thrust = F_gas·tan φ` → more skirt friction & liner wear (FMEP term, §1.6) | Lower side thrust → measurably lower friction at high load |
| Faster piston motion away from TDC mid-stroke → intake valve sees stronger early suction (shifts VE curve down the RPM band slightly) | Peak piston velocity later → marginal top-end VE benefit |
| Higher secondary shaking force (∝ 1/n) | Lower secondary force |

The simulator does not encode these as bullet-point bonuses — every row above emerges from `s(θ)`, `φ(θ)`, and the friction/thermo models. Rod ratio also enters the **stack-up validator**: `L = H_deck − S/2 − h_comp − c_deck` must resolve against available rod part records.

---

## 1.3 Rotating Assembly

### Crankshaft

Part record carries: journal geometry, pin phase table (defines cross vs. flat plane), counterweight configuration (count, radius, mass, angular placement), material, total mass, polar inertia `J_crank`, and torsional stiffness per throw (computed from journal/web geometry via standard Ker Wilson formulas, or overridden by datasheet).

**Cross-plane vs. flat-plane V8 — what the simulator actually computes differently:**

| Property | Cross-plane | Flat-plane |
|----------|------------|-----------|
| Pin phases | 0°, 90°, 270°, 180° | 0°, 180°, 180°, 0° |
| Balance (§1.5) | Primary rotating couple → cancelled by **heavy** counterweights (often + external damper/flywheel weight on some builds) | No primary couple, but **secondary vertical shake** ∝ 2×RPM, uncancellable by crank weights |
| Counterweight mass consequence | J_crank typically 30–50% higher, crank mass +4–8 kg | Light crank → faster `dω/dt` per §0.5 (throttle response is an emergent output) |
| Per-bank exhaust pulses | Irregular (90-180-270-180° gaps) → poor 4-into-1 scavenging without crossover (doc 5) | Even 180° → textbook 4-into-1 scavenging |
| Torsional excitation | Dominant orders 2, 4 | Dominant orders 2, 4 with different phase content; lighter crank raises natural frequency |

### Connecting rods

**Mass splitting** — each rod's mass is decomposed by big-end/small-end CG measurement (stored in part record; default 2/3 : 1/3 if unmeasured):

```
m_rot,rod = m_rod · (a/L)      → lumped at crankpin      (a = CG distance from small end)
m_rec,rod = m_rod · (1 − a/L)  → lumped at piston pin
```

**Per-cylinder reciprocating and rotating masses:**

```
m_rec = m_piston + m_pin + m_rings + m_locks + m_rec,rod
m_rot = m_rec,rod_bigend + m_crankpin_web_equivalent (per throw)
```

**Rod loading — the two design cases the failure module (doc 6) watches every cycle:**

1. **Peak tension** at TDC exhaust→intake overlap (no gas cushion): `F_tension ≈ m_rec·r·ω²·(1 + 1/n)`. For an 800 g reciprocating mass, 44 mm crank radius, n=1.8, at 8,500 RPM: F ≈ 44 kN — this is the number that throws rods, and it scales with ω², which is why "excessive RPM" is the canonical failure (doc 6, §6.5).
2. **Peak compression** at ~10–20° ATDC firing: `F_comp ≈ p_max·(π/4)B² − m_rec·s̈`. Checked against Euler–Johnson buckling of the beam section (I-beam vs H-beam section properties in part record).

### Pistons

Part record: mass, **compression height** `h_comp` (pin centerline to crown — the stack-up variable), **dome (+cc) or dish (−cc) volume** (direct CR input), valve relief volumes, crown thickness (thermal/structural), ring land geometry, pin offset, skirt profile & coating, material.

Compression ratio resolves entirely from parts — there is no "CR slider":

```
CR = [ (π/4)B²S + V_chamber + V_gasket + V_deck − V_dome + V_reliefs + V_crevice ]
     / [ V_chamber + V_gasket + V_deck − V_dome + V_reliefs + V_crevice ]
```

---

## 1.4 Rotating Mass & Effective Inertia

Total effective inertia at the crank, used in the speed integrator (§0.5):

```
J_eff(θ) = J_crank + J_flywheel + J_damper + J_front_accessories·i²
         + Σ_cyl [ m_rot,i·r² + m_rec,i·r²·( sin θ_i + (1/(2n))·sin 2θ_i )² ]
```

The reciprocating term is θ-dependent — it fluctuates twice per revolution per cylinder. Consequences the simulator captures automatically:

- **Cranking:** starter torque vs. J_eff + compression torque determines whether a high-CR build with a small battery actually starts (doc 6 start procedure).
- **Flywheel selection:** light flywheel = faster dyno-observed transient response but rougher idle (speed fluctuation amplitude `Δω/ω ∝ T_gas,1st-harmonic / (J_eff·ω²)`).
- **Rev acceleration:** the flat-plane V8's lighter crank shows up directly in sweep-mode dyno pulls.

---

## 1.5 Harmonic Balance — Forces, Moments, and Orders

For each cylinder `i` at bank angle `φ_i`, axial position `z_i`, crank phase `δ_i`, the shaking force along its bore axis:

```
F_i(θ) = m_rec,i · r·ω² · [ cos(θ+δ_i) + (1/n)·cos 2(θ+δ_i) ]
         └── primary (order 1) ──┘   └── secondary (order 2) ──┘
```

The balance module projects every cylinder's primary and secondary vectors onto global X/Y, sums forces and moments about the crank mid-point, and reports **residual force and moment amplitude per order**. Counterweights add a rotating vector `m_cw·r_cw·ω²` at their phase. Results for the supported layouts (these are *verifications the test suite asserts*, not hard-coded outcomes):

| Layout | Primary force | Primary moment | Secondary force | Secondary moment | Mitigation modeled |
|--------|--------------|----------------|-----------------|------------------|--------------------|
| I6 | 0 | 0 | 0 | 0 | None needed — the I6's legendary smoothness is an *output* |
| V6 60° (even-fire) | 0 | nonzero | 0 | nonzero | Nose/tail counterweights; optional single balance shaft part |
| V6 90° split-pin | ~0 | nonzero | nonzero | nonzero | Balance shaft part record (adds friction + inertia, §1.6) |
| Flat-6 boxer | 0 | small couple (cylinder offset) | 0 | small couple | Usually acceptable; reported as NVH metric |
| V8 cross-plane | 0 (with CW) | rotating couple → cancelled by counterweights | 0 | 0 | Counterweight sizing solver (below) |
| V8 flat-plane | 0 | 0 | **2·m_rec·r·ω²/n per bank pair, vertical** | 0 | None possible at crank → reported as mount shake; limits practical m_rec |
| Flat-8 boxer | 0 | ~0 | 0 | ~0 | — |

**Counterweight sizing solver:** given a crank record with parametric counterweights, solve `m_cw·r_cw` for zero primary residual using the standard bob-weight formula — for a 90° V8: `bob = m_rot + overbalance%·m_rec` with overbalance 50% nominal (user-adjustable 46–52%, exactly like a real balance shop card). Under- or over-balancing shifts residual shake between vertical and horizontal — reproduced by the vector math, and it matters because residual shake feeds the bearing-load and NVH outputs.

**Torsional vibration (slow loop, §0.8):** the crank is a lumped chain (one inertia per throw + damper hub + flywheel), stiffness from throw geometry. Gas + inertia torque per cylinder is FFT-decomposed into orders 0.5–12; forced response of the chain is evaluated across the RPM sweep. Outputs: **critical speeds** (where order k crosses a mode), peak twist amplitude at the nose, and damper duty. An undamped I6 run hard through its 5th-order critical accumulates crank-nose fatigue (doc 6); the harmonic damper part record (elastomer or viscous; tuned Hz; dissipation limit) is not cosmetic.

---

## 1.6 Friction Model (FMEP)

Friction is computed as a sum of physically-attributed terms (modified Chen–Flynn structure, coefficients calibrated per component from the materials layer):

```
FMEP = C_bearings·(d_main, d_rod, µ_oil(T_oil), N)          — hydrodynamic journal term ∝ µ·N·d³
     + C_rings·(ring tension, count, B, c_m, coating)        — mixed lubrication, ∝ c_m and tangential load
     + C_skirt·(side thrust from §1.2, skirt coating, clearance)
     + C_valvetrain·(spring loads, follower type — doc 2 supplies)
     + C_pumps·(oil pump ∝ p_oil·Q_oil, water pump, balance shafts)
     + C_windage·(crank counterweight radius, oil aeration, pan/scraper part record, ρ_air·ω²)
```

Each term responds to real build choices: a roller cam cuts `C_valvetrain`; low-tension rings cut `C_rings` but raise blow-by (coupled — blow-by orifice area in the piston record scales inversely with ring tension); thicker oil raises bearing FMEP when cold (the slow loop's `T_oil` feeds `µ_oil(T)` via Vogel equation) — this is *why the dyno warm-up procedure in doc 6 exists*.

---

## 1.7 Materials & Metallurgy Simulation

Material records (full property tables in [Appendix A](appendix-a-data-tables.md)) drive four live models:

### a) Thermal expansion & running clearances

Every fitted pair (piston-to-bore, bearing crush, valve-to-guide, deck flatness) is re-evaluated in the slow loop from nodal temperatures:

```
clearance(T) = clearance_cold + B·[α_bore·(T_liner−T₀) − α_piston_eff·(T_piston−T₀)]
```

- Forged **2618** alloy (high-copper, α≈23×10⁻⁶/K, low silicon) needs ~0.10–0.15 mm cold clearance → simulated **cold piston slap** (NVH + skirt wear accumulation) until warm.
- Hypereutectic **cast** (α≈19×10⁻⁶/K) runs tight cold clearance but has ~half the elongation-to-failure → brittle crown failure mode under detonation (doc 6).
- **Aluminum block + iron liner** mismatch: liner crush/bore distortion vs. temperature affects ring seal (blow-by scaling) — a real reason all-out builds pick a sleeved or CGI block.

### b) Structural limits under load

Stress checks per fast-loop peak, per cycle, using temperature-corrected properties `σ_yield(T)`:

- Rod: axial ± bending (from obliquity) vs. σ_yield(T) and Euler–Johnson buckling.
- Piston crown: plate-bending estimate from p_max over unsupported crown span vs. σ_yield(T_crown) — a hot crown (lean AFR) loses strength quadratically, which is precisely the lean-melt failure path (doc 6).
- Crank pin fillet: nominal bending + torsion with fillet Kt≈2.2–3.0 (from journal/web geometry) vs. **S-N fatigue curve** — cycles accumulate via Miner's rule; a cast nodular-iron crank (σ_fatigue ≈ 260 MPa) vs. forged 4340 (≈ 550 MPa) vs. billet EN30B — the price/strength ladder is real data, not tiers.
- Head gasket: bridge-seal pressure margin = clamp load (bolt/stud spec, count, torque) minus p_max·area, with combustion-face temperature de-rating → doc 6 head-gasket failure trigger.
- Block main webs: cap-walk metric under peak bearing load; a billet aluminum block record carries higher `σ_yield` but lower stiffness (E=71 vs 110 GPa for CGI) → more bore distortion per unit load — trade-offs surface naturally.

### c) Friction pairs

`frictionPairTable` gives boundary/mixed friction coefficients per contact pair and coating: iron liner–moly ring µ_boundary≈0.10, Nikasil–chrome ring ≈0.06, DLC pin ≈0.04, babbit vs. tri-metal bearing scuff thresholds. These feed §1.6 and the wear accumulators.

### d) Thermal transport

`k(T)`, `c_p`, ρ populate the thermal network (§0.6). Aluminum's k≈150 W/m·K vs gray iron's ≈50 explains — in simulation, mechanically — why the aluminum block build tolerates ~1 point more compression ratio before knock at equal fuel (chamber walls run cooler → lower end-gas temperature → longer knock induction time, doc 4).

---

## 1.8 Short Block Module — Inputs/Outputs Summary

**Publishes to StateBus (fast loop):** `V(θ), dV/dθ, T_gas(θ)` per cylinder; side-thrust; instantaneous friction torque; J_eff(θ).
**Publishes (slow loop):** clearances, per-part stress peaks, fatigue accumulation, torsional mode response, balance residuals (NVH).
**Consumes:** `p_cyl` (combustion, doc 4), `T_oil/T_coolant/T_metal` (thermal net), ω (kernel).
**Failure hooks (doc 6):** rod tension/buckling, crank fatigue, piston crown stress/melt, bearing film thickness (`h_min` from Stribeck parameter vs. composite roughness), gasket seal margin.

---

*Next: [Document 2 — Valvetrain & Cylinder Head Dynamics](02-valvetrain.md)*
