# 2. Valvetrain & Cylinder Head Dynamics

The cylinder head sets the breathing ceiling; the camshaft decides where under that ceiling the engine actually operates. This module owns: steady-flow characterization of the head, the crank-angle valve lift trace, valvetrain structural dynamics (float, surge), and VVT actuation. It publishes effective flow area `C_d·A(θ)` per valve to the gas-exchange solver (§0.3–0.4) — VE is *never* stored as a table inside the physics; it is an emergent result that the ECU (doc 4) separately *estimates* with its own table, exactly like real life.

---

## 2.1 Cylinder Head Flow Model

### From flow bench to solver

A head part record carries a **flow table** — CFM vs. lift at 28" H₂O depression, intake and exhaust, exactly the datasheet a real head shop publishes:

```
lift (in):   0.050  0.100  0.150  0.200  0.250  0.300  0.350  0.400  0.450  0.500  0.550  0.600
intake CFM:    32     68    104    138    169    196    218    235    247    255    260    262
exhaust CFM:   28     55     82    106    126    142    154    163    169    173    176    177
```

The solver converts each point to a **dimensionless discharge coefficient** so it works at any pressure ratio, temperature, and gas composition (a raw CFM table is only valid at bench conditions):

```
C_d(L/D) = ṁ_bench(L) / ṁ_ideal(A_ref, Δp_bench)
A_ref    = (π/4)·d_valve²           (fixed reference-area convention)
```

At runtime the compressible orifice equation (§0.3) uses `C_d(L/D)·A_ref` with live upstream/downstream states — including reverse flow (separate C_d table for backflow direction, typically 10–20% worse; measured or estimated).

If no measured table exists, a **synthetic flow model** builds one from geometry:

```
C_d(L/D) piecewise regimes (Annand & Roe):
  low lift  (L/D < 0.10):  flow attached both seat faces — C_d ≈ 0.85–0.95, curtain-area-limited
  mid lift  (0.10–0.25):   separation from valve seat — C_d falls to 0.55–0.70
  high lift (L/D > 0.25):  free jet — port minimum CSA becomes the limit, C_d·A plateaus
plateau check:  ṁ_max ≈ ρ·A_port,min·u_max, with port Mach index Z = c_m·(B/d_valve)²/a
```

**Mach index rule the sim reproduces:** when mean port velocity exceeds Z ≈ 0.5–0.6, VE collapses regardless of cam — the classic "head is done at 6,800" wall. Porting (bigger `A_port,min`, better `C_d`) physically moves that wall.

### Port geometry parameters (per head record)

| Parameter | Effect in solver |
|-----------|------------------|
| Port length (valve seat→manifold face) | Adds to total runner acoustic length (doc 3 resonance) |
| Minimum CSA & taper profile | High-lift flow plateau; port velocity → charge inertia (ram effect) |
| Valve seat angles (3/5-angle, radiused) | Low-lift C_d modifier (+3–8% at L/D<0.1 for competition valve jobs) |
| Surface finish | Duct friction ε (§0.4); rough cast vs CNC vs extrude-honed |
| Valve stem diameter / undercut | Blockage subtraction from curtain area at low lift |
| Bore-to-valve shrouding margin | C_d de-rate when d_valve/B exceeds unshrouding limit (~0.52 intake, wedge chambers worst) |

### Combustion chamber families

Chamber choice sets valve-size ceiling, burn rate, and knock behavior — three numbers the chamber record supplies to docs 2/4:

| Chamber | Valve layout | Max Σ(d_valve)/B | Burn-rate coefficient (Wiebe Δθ_b modifier, doc 4) | Knock tendency | Typical builds in scope |
|---------|-------------|------------------|-----------------------------------------------------|----------------|--------------------------|
| **Wedge** | 2v inline, 12–23° cant | ~0.85 | baseline (moderate quench-driven turbulence) | Moderate — good quench pad, but long flame path across bore | Classic pushrod V8s |
| **Hemi** | 2v opposed ~58° included | ~1.05 (biggest valves possible) | slow laminar tendency, poor quench → needs dual plug or dome management | Higher — dome pistons put squish at zero and lengthen flame path | Big NA V8 torque builds |
| **Pent-roof** | 4v, 20–35° included | ~1.25 (4 valves) | fast — central plug, symmetric ~40 mm flame travel, tumble-driven turbulence | Lowest — short path, central ignition | Modern DOHC I6/V6/flat-6/flat-plane V8 |
| **Canted-valve semi-hemi** | 2v splayed | ~0.95 | between wedge and hemi | between | Race pushrod heads |

4-valve pent-roof gets ~30–40% more curtain area at equal lift than the best 2-valve — this single geometric fact, run through the flow model, is why the DOHC builds in this simulator rev; nothing is scripted.

---

## 2.2 Camshaft System (The Core Mod)

### 2.2.1 Lobe definition — two authoring modes

**Mode A — Spec-sheet lobes (user-friendly):** the user enters exactly what a cam card shows, and the system synthesizes a mathematically valid lobe:

| Input | Range (this scope) |
|-------|--------------------|
| Gross lift (with rocker ratio) | 8.0–16.5 mm (0.315–0.650") |
| Duration @ 0.050" tappet lift | 190–280° |
| Advertised duration (@ 0.006") | derived or entered |
| Lobe intensity (adv − @0.050) | 45–75° (aggressiveness proxy) |
| Lobe separation angle (LSA) | 100–118° |
| Intake centerline (installed) | 96–118° ATDC |
| Follower type | flat tappet / roller / finger / bucket |

Synthesis uses a constrained **polydyne polynomial** (5–7 term polynomial acceleration profile) that hits the lift/duration targets while respecting follower limits:

```
flat tappet:   max velocity limited by lobe geometry: v_max ≤ r_base·tan(edge) — physically
               cannot exceed ~0.0072 mm/deg per mm of tappet diameter (edge-riding limit)
roller:        velocity unconstrained, but acceleration limited by contact stress:
               σ_hertz = f(F_contact, roller radius, lobe radius of curvature) ≤ material limit
negative-radius check: lobe flank curvature must exceed follower radius (undercut = invalid part)
```

**Mode B — Direct lift tables (expert/aftermarket import):** θ→lift at 0.1° resolution, as published by cam grinders. The system differentiates numerically (Savitzky–Golay filtered) to get velocity/acceleration/jerk, and *validates* rather than synthesizes.

### 2.2.2 The four derived timing quantities and what they physically do

Given intake lobe centerline `IC`, exhaust centerline `EC` (both from LSA + installed phase):

```
LSA          = (IC + EC)/2                      [cam degrees]
overlap      = (Dur_int + Dur_exh)/2 − 2·LSA    [crank degrees, at the measuring lift]
IVC (ABDC)   = IC + Dur_int/2 − 180
EVO (BBDC)   = EC + Dur_exh/2 − 180
```

None of these have hard-coded performance effects — each acts through a specific physical pathway the solver already models:

| Quantity | Physical pathway in the solver | Emergent result |
|----------|-------------------------------|-----------------|
| **IVC** (intake closing) | Sets trapped mass & **dynamic compression ratio**: `DCR = (V(θ_IVC)+V_cl)/V_cl`. Late IVC → reverse pumping at low RPM (backflow through §0.3 orifice), but at high RPM the runner's inertia wave (doc 3) keeps filling past BDC | The entire character of a "big cam": soft below 3,500, alive above 5,500. DCR feeds knock (doc 4) directly |
| **EVO** (exhaust opening) | Trade: earlier EVO wastes expansion work (integrated p·dV shrinks) but reduces exhaust pumping loop; blowdown pulse energy → turbine enthalpy (doc 3) and scavenging wave timing (doc 5) | Turbo cams open EVO earlier; NA torque cams later |
| **Overlap** | Both valves' `C_d·A(θ)` nonzero simultaneously → the 1D solver routes flow per the *actual* instantaneous port pressures. With tuned headers pulling vacuum at the exhaust valve during overlap (doc 5): fresh-charge scavenging, residual purge → VE > 100%. With boost + open overlap: blow-through (E85 turbo trick — cooling the exhaust valve, feeding the turbine, but wasting fuel if port-injected). At idle: exhaust reversion → residual dilution → the lopey idle *emerges as combustion instability* (cycle-to-cycle variability model, doc 4) | Overlap is where cam, header, and turbo design intersect — the sim resolves it as gas dynamics, so all the folklore ("tight LSA for NA+headers, wide LSA for boost") reproduces itself |
| **LSA** | Pure bookkeeping of the above: tight LSA (104°) = more overlap for the same durations; wide (114°) = less | Torque-curve shape/peakiness follows from the wave mechanics |

### 2.2.3 From lobe to valve — the kinematic chain

```
valve lift L_v(θ) = [lobe lift(θ_cam) − lash_running] · RR_effective(θ)
θ_cam = θ_crank/2 + phase_installed + Δphase_VVT(t) + Δphase_chain_stretch
```

- **Rocker ratio** `RR` is a part parameter (1.5–1.9 typical); higher RR multiplies lift *and* valve-side velocity/acceleration → spring demands rise quadratically. For finger/rocker systems RR varies ±3–5% with angle across the lift event — modeled from pivot geometry.
- **Running lash** = cold lash − expansion stack (valve stem, pushrod, block/head growth from thermal network §0.6): a solid-lifter engine's lash physically tightens/loosens with temperature; hydraulic lifters get a lash-compensation state with a **pump-up/bleed-down model** (see float, §2.4).
- **Drive compliance:** timing chain/belt record has stiffness + wear-stretch state → phase error grows with mileage/abuse; gear drives have zero stretch but a windage/noise penalty. Cam phase error feeds *everything downstream*, which is why the sim exposes "degreeing the cam" as a build step with a dial-indicator minigame equivalent: installed centerline is a measured, settable quantity.

---

## 2.3 Variable Valve Timing & Lift

### Cam phasers (dual independent VVT)

Each cam's `phase_installed` gains a dynamic term commanded by the ECU (doc 4) and executed by a hydraulic phaser model:

```
Δphase(t):  first-order lag  τ = f(oil pressure, oil temp µ) ≈ 50–150 ms
            slew limit ≈ 100–300 °cam/s;  authority ±20–30 °cam
            locked below oil pressure threshold (cold start → locked at park position)
```

**How VVT alters the VE curve in real time — mechanism, not multiplier:** advancing the intake cam moves IVC earlier → at low RPM the cylinder traps what the (slow) piston delivered without pushing it back out → VE at 2,000 RPM rises; the same advance at 7,000 RPM closes the valve before the runner's ram wave arrives → top-end VE falls. Retard does the opposite. The ECU therefore schedules phase as a 2D map (RPM × load), and the *simulated engine's measured VE surface* with VVT active is the envelope of the family of fixed-phase VE curves — which is precisely what happens on a real engine dyno, and it emerges here from the 1D gas dynamics with zero special-casing.

Exhaust phasing additionally controls **internal EGR** (overlap-trapped residuals) → knock suppression at part load, combustion stability limit at idle — both routes already live in the combustion model (doc 4).

### Cam-profile switching (VTEC-style) and CPS

Two discrete lobe records per valve (low/high). Switch command swaps the active lift table with a hydraulic engagement delay (~1 combustion cycle) and a minimum-oil-pressure interlock. Failed engagement at high RPM (low oil pressure) = the follower stays on the low lobe → instant VE cliff, reproduced mechanically.

### Continuous variable lift (Valvetronic-style, optional milestone)

Lift-scaling intermediate lever: `L_v(θ) = s(t)·L_master(θ_stretched)`, with the intake throttled by the valve itself (part-load pumping-loss benefit emerges in the p-V loop). Scheduled for roadmap phase 7 — not core.

---

## 2.4 Valvetrain Dynamics: Float, Surge, and Hardware Limits

This is a genuine multi-body dynamics sub-model, run in the fast loop for each valve group. Reduced model: lumped **valve + retainer + keepers + (spring effective mass ≈ ⅓ coil mass) + follower share**, driven by the cam through the rocker, restrained by a nonlinear spring.

```
m_eff·ẍ_v = F_spring(x_v) + F_gas·A_valve_back − F_cam_contact − F_damping(ẋ_v)
m_eff = m_valve + m_retainer + m_locks + m_spring/3 + m_follower·(1/RR²) + m_pushrod_share
```

### Valve float — the physical criterion

The cam can only *push*. Contact force at the follower:

```
F_contact(θ) = [F_seat + k_spring·L_v(θ)]·(1/RR) − m_eff,camside·a_lobe(θ)·(stuff at cam side)
FLOAT when F_contact ≤ 0  over the deceleration ramp (near max lift and closing flank)
```

Practical float RPM emerges from: spring seat load + rate vs. `m_eff·a_valve,max·(RPM/RPM_ref)²`. Consequences the sim then plays out:

- **Loft:** valve follows a ballistic arc above the lobe → briefly *more* lift (real race phenomenon — some NASCAR cams intentionally loft), then
- **Bounce:** valve impacts seat above ~0.5 m/s seating velocity → contact stress spike → seat/valve-face damage accumulator, lash growth, C_d degradation at low lift
- **Kiss a piston:** if float/loft extends valve trajectory into the swept piston volume during overlap (checked against §0.7 piston-to-valve clearance sweep) → doc 6 catastrophic path
- **Hydraulic lifter pump-up:** during float the lifter's check valve refills at the wrong moment → holds the valve off its seat → compression loss next cycle. Reproduced by the lifter's internal plunger state model.

### Spring surge

The spring is not massless: its first natural frequency `f_n = (1/2)·√(k/m_active_coils)`... coil-wave resonance occurs when a strong cam-lift harmonic (orders 5–13 of cam frequency) lands on `f_n`. Model: 3-mass discretized spring; surge adds oscillating stress → fatigue via Goodman diagram + accumulated cycles → spring rate decay over run time (real springs lose seat pressure) → float RPM *drops as the engine ages*. Mitigations exist as parts: dual/triple springs with interference friction damping, beehive springs (variable pitch → smeared f_n, lighter retainer), flat-wire.

### Hardware records and their live parameters

| Part | Parameters | Physical role |
|------|-----------|---------------|
| Valve | head dia, stem dia, length, material (steel/Ti +34% mass reduction/ sodium-filled hollow: −g and stem k(T) boost), mass | m_eff, thermal path (exhaust valve node §0.6), seat impact |
| Spring | seat load @ installed height, rate, coil bind height, wire dia, f_n, fatigue curve | float, surge, seat pressure margin over boost back-pressure (boosted builds need seat load > p_boost·A_valve or the intake valve blows open — checked live) |
| Retainer | mass (steel 28 g / Ti 18 g / tool-steel 24 g) | direct m_eff reduction → float RPM ↑ ~150–250 RPM for Ti, emerges from the equation |
| Rocker/follower | RR, mass, stiffness, needle vs bushing (friction §1.6) | lift multiplication, compliance (effective lift loss at high load: `ΔL = F_contact/k_train` — a flexy stud-mount rocker measurably loses lift at 7,000 RPM) |
| Pushrod | dia, wall, length → EA and buckling f_n | pushrod deflection is the #1 compliance in pushrod V8s; thin pushrods cost real lift at high acceleration, modeled as series stiffness |
| Lifter | flat/roller, hydraulic/solid, mass, plunger model | friction, lash behavior, pump-up |

**Coil bind and mechanical checks** run in the assembly validator (§0.7): `installed height − gross lift ≥ bind height + 1.5 mm safety`, retainer-to-seal clearance, max spring seat load vs. head material limit (aluminum spring seats crack — head record carries `maxSpringSeatLoad`).

---

## 2.5 Module Interfaces

**Publishes (fast):** `C_d·A(θ)` intake/exhaust per cylinder (the gas-exchange module's boundary), valve position/velocity (float state), valvetrain friction torque, spring/valve stress increments.
**Publishes (slow):** lash drift, spring fatigue state, seat wear, phaser positions.
**Consumes:** cam phase commands + lift-mode from ECU (doc 4), oil pressure/temp (thermal net), port pressures (1D solver, for gas-back-force on valve heads — a boosted intake port physically helps the spring on opening and fights closing).
**Failure hooks:** valve-piston contact, spring breakage (fatigue), dropped valve (keeper overload at bounce), rocker/pushrod failure, cam lobe wipe (flat-tappet + high seat load + cold-start oil starvation — the classic).

---

*Next: [Document 3 — Aspiration & Airflow](03-aspiration.md)*
