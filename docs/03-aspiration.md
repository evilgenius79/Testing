# 3. Aspiration & Airflow Simulation

Everything upstream of the intake valve. The architectural rule from §0.4 applies throughout: **all intake tracts are 1D unsteady ducts** — resonance, ram effect, and throttle transients are solved, not scripted. Forced-induction machines are map-based boundary conditions coupled to shaft-dynamics ODEs.

---

## 3.1 Naturally Aspirated Intake Systems

### Topologies (all composable from duct + junction primitives)

```
[air filter]→[inlet tube]→[throttle]→[plenum]→[runners×n]→[ports]        single-plenum
[air filter]→[inlet tube]→[throttle]→[plenum L]↔[balance/comm. tube]↔[plenum R]   dual-plenum V
[filter]→[velocity stack + ITB + short runner] × n_cyl                    ITB
[dual-length runner valve]: long path / short path selected by flap       variable runner
```

### Runner tuning physics — how the "humps" happen

Two coupled mechanisms, both already native to the 1D solver:

**a) Wave (organ-pipe/Helmholtz) tuning.** The intake stroke launches an expansion wave up the runner; it reflects off the plenum (open end) as a compression wave. If that compression wave arrives back at the valve just before IVC, it supercharges the cylinder (VE 105–115% is routine for tuned NA engines). First-order design equation (used by the *build assistant UI* to suggest lengths — the solver itself needs no formula):

```
Chrysler ram theory:  L_tuned ≈ (a · θ_effective · 0.25) / (N · 6)      per reflection order k=1,2,3…
Helmholtz (plenum+runner as resonator):
  f_H = (a/2π)·√( A_runner / (L_eff·V_eff) ),  tuned when f_H ≈ (N/60)·(n_pulses effect)
  L_eff = L_runner + 0.6·r_runner (end correction, §0.4)
```

- **Long runners (400–500 mm total incl. port):** 1st-order tune lands at 3,000–4,500 RPM → the fat mid-range torque hump. Above the tune, wave arrives too late + friction/inertia losses → VE tapers.
- **Short runners (150–250 mm):** tune lands 6,000–8,500 RPM → top-end biased.
- **Variable geometry:** flap swap between the two → double-hump VE curve, exactly like production VIM systems; the flap is an area-change event in the duct graph with a transition transient the solver resolves.
- **Runner taper (2–4° included):** raises wave amplitude at the valve (area Doppler), small top-end gain — emerges from `dA/dx` terms.

**b) Inertial ram.** Column of air in the runner has momentum `ρ·A·L·u`; near IVC with the piston decelerating, that momentum continues packing the cylinder. This favors *smaller runner CSA* (higher u) at low RPM vs. *larger CSA* (lower friction, higher choke ceiling) at high RPM. CSA selection rule of thumb the assistant surfaces: target peak runner Mach ≈ 0.5 at the intended power peak (`A_runner ≈ V_cyl·N·VE/(120·a·0.5)`).

### Plenum volume

Plenum = a 0D volume node connecting throttle duct to runner mouths. Effects captured:

- **Small plenum (< 0.8× displacement):** strong inter-cylinder coupling — one cylinder's suction pulse robs its firing-order neighbor (worst for the cross-plane V8's uneven per-bank order); throttle response crisp (small volume to fill); Helmholtz frequency higher.
- **Large plenum (1.5–2.5× displacement):** steadier runner boundary → cleaner per-runner tuning, better peak power; measurable turbo/throttle lag (fill time `τ ≈ V_plenum/(ṁ/ρ)` appears in transients).
- **Dual-plane vs single-plane (pushrod V8 carb-style manifolds):** modeled as two 4-runner sub-plenums fed alternately by firing order (dual-plane = 90°-pair separation → strong low-RPM signal, restrictive up top; single-plane = all-8 common → top-end). Both are just different duct graphs.

### Individual Throttle Bodies (ITBs)

Each cylinder gets: velocity stack (radiused end-correction + loss coefficient), throttle plate (variable-area orifice with plate-angle→CD·A table, including the part-throttle plate-wake asymmetry), short runner, port. Physics consequences that emerge:

- No plenum → each runner's wave tuning is undamped by neighbors → **sharper, higher-amplitude resonance** (the ITB "cammy" VE character) and razor throttle response (runner fills in <1 pulse).
- No shared vacuum reservoir → wilder manifold-pressure signal per cylinder → idle/vacuum accessories issues (brake booster port on runner 6 sees pulsating vacuum — cosmetic here, but MAP-sensor placement for the ECU (doc 4) becomes a real tuning decision: per-runner MAP vs. TPS-based alpha-N load).
- Stack length is the primary tuning handle: swapping 30 mm→90 mm stacks moves the top-end tune down ~800 RPM on a 3.0 L I6 — a classic ITB dyno-day exercise the sim reproduces.

---

## 3.2 Turbocharging

### 3.2.1 Compressor model — real maps, properly interpolated

Compressor part record stores the manufacturer map as measured:

```
axes:  ṁ_corrected = ṁ·√(T_in/T_ref)/(p_in/p_ref)   vs   PR = p_out,total/p_in,total
data:  speed lines N_corr = N/√(T_in/T_ref)  (8–12 lines), efficiency islands η_c (0.55–0.80),
       surge line, choke line
```

Runtime evaluation: 2D interpolation on (ṁ_corr, N_corr) → PR and η_c, with physically-guided extrapolation below the lowest speed line (quadratic to zero-PR at zero-speed, standard practice — maps never cover spool-from-idle).

```
Compressor outlet temperature:   T_out = T_in·[1 + (PR^((γ−1)/γ) − 1)/η_c]
Compressor power draw:           Ẇ_c = ṁ·c_p·(T_out − T_in)
```

**Surge:** left of the surge line the solver applies the axial-momentum instability model — mass flow reversal oscillation at the Helmholtz frequency of the compressor+piping volume (4–20 Hz flutter). Surge events accumulate thrust-bearing damage (doc 6) and are *audible/visible* in the output traces. The classic trigger is throttle-lift at boost with no blow-off valve — the BOV part (cracking Δp, flow capacity, recirculated vs vented) is a bypass duct that prevents it.

**Choke:** right edge → η_c collapses; PR available falls off a cliff; an undersized compressor on a big engine finds this wall mid-pull, exactly as on a real dyno.

**Wheel size/trim scaling:** families of wheels are stored per physical map; trim (inducer²/exducer² × 100) and wheel diameter scale flow via corrected-flow similarity (`ṁ ∝ D²`, `N ∝ 1/D`) so the catalog can be dense without needing every measured map.

### 3.2.2 Turbine model and exhaust enthalpy — where spool actually comes from

Turbine record: A/R per housing option, wheel dia/trim/inertia contribution, twin-scroll vs open volute flag, and a turbine map (reduced flow `ṁ√T/p` vs expansion ratio, plus η_t vs blade-speed-ratio U/C₀ — peak η_t ≈ 0.65–0.74 at U/C₀ ≈ 0.7).

The **1D exhaust solver (doc 5) delivers the turbine's inlet state pulse-by-pulse** — this is critical and is what most simplified simulators fake. Each cylinder's blowdown event slams the turbine with a 0.3–0.8 bar, ~3 ms enthalpy spike; the turbine extracts:

```
Ẇ_t = ṁ_t·c_p,exh·T_in·η_t·[1 − (p_out/p_in)^((γ_e−1)/γ_e)]     evaluated per solver step
```

**Shaft dynamics (the spool ODE):**

```
J_shaft·dω_tc/dt = (Ẇ_t − Ẇ_c)/ω_tc − T_bearing(ω_tc, T_oil)
```

Spool time therefore *derives from*: exhaust gas enthalpy (EGT × mass flow — richer/later timing raises it, doc 4's anti-lag ignition retard literally works in this sim), turbine A/R (smaller housing → higher expansion ratio per pulse at low flow → faster spool, but higher back-pressure at top-end → pumping loss + residual contamination + knock feedback), wheel inertias (`J ∝ D⁵` — a 5 mm bigger turbine wheel visibly costs spool), journal vs ball bearing (T_bearing halves), and **twin-scroll pairing** (doc 5 assigns cylinders to scrolls by firing-order pulse separation; a properly paired cross-plane V8 twin-scroll keeps pulses 180° apart per scroll and spools like a smaller housing without the top-end penalty).

**Back-pressure feedback loop (fully closed in this sim):** turbine inlet pressure ↑ → exhaust stroke pumping work ↑, residual fraction ↑ → knock margin ↓ and VE ↓ → the "turbo cliff" of an undersized A/R at 7,000 RPM is an output, not a warning label.

### 3.2.3 Boost control

- **Wastegate (internal/external part records):** poppet with spring preload (cracking pressure), diaphragm area, and control pressure routing (boost-referenced, or ECU solenoid duty-cycle interposed — doc 4 closed-loop boost). Flow through the open gate bypasses the turbine map in the duct graph. Undersized internal gates physically leak boost creep at high flow (gate flow saturates → boost rises uncontrolled — a real failure of cheap setups, emerges from the flow balance).
- **Blow-off/diverter valve:** as above (surge protection).
- **Boost solenoid:** PWM duty → bleed orifice → effective gate reference pressure; the ECU's closed-loop PID (doc 4) commands it.

### 3.2.4 Charge cooling

Intercooler record: core type (bar-plate/tube-fin), core volume, frontal area, thickness, fin density → two live quantities:

```
effectiveness ε = (T_hot,in − T_hot,out)/(T_hot,in − T_cold,in)      ε-NTU method, 0.65–0.85 typical
pressure drop Δp = K·(ṁ/ρ)²                                          core + end-tank losses
heat-soak: core metal mass node in thermal network — back-to-back dyno pulls raise T_out (IAT trace shows it, doc 6)
```

Air-to-water variant adds a coolant loop + heat-exchanger + pump records (and an ice-tank option whose thermal mass depletes — drag-race staple, fully simulated by the network).

Charge density closes the loop: `ρ_manifold = p_man/(R·T_man)` → trapped mass → torque. **IAT** also feeds knock (doc 4): every 10 K of IAT ≈ 1° of knock-limited timing on pump gas — reproduced through the induction-time integral's temperature sensitivity, not a rule.

### 3.2.5 Multi-turbo configurations

| Configuration | Duct-graph realization | Emergent behavior |
|---------------|------------------------|-------------------|
| **Single** | all primaries → 1 turbine | baseline |
| **Parallel twin (V8/flat-8: one per bank)** | each bank's 4 primaries → its own turbo; compressors merge before (or after) separate intercoolers | Each turbo sees half the flow → smaller wheels → quicker spool than one big single; bank-to-bank imbalance is real (cross-plane V8's uneven bank pulses → slightly different spool per side → the solver shows momentary boost asymmetry) |
| **Sequential (small primary + large secondary)** | primary turbo always in circuit; secondary's turbine feed blocked by exhaust control valve until threshold, compressor path check-valved | Control logic in ECU: stage-2 engagement RPM/load, pre-spool bleed. The infamous "sequential stumble" during handover (secondary not pre-spooled → boost dip) reproduces if the control map is tuned badly — tuning it out is gameplay |
| **Twin-scroll single** | doc 5 pairs cylinders → two volutes on one wheel | as §3.2.2 |
| **Compound (roadmap stretch)** | high-pressure turbo feeds low-pressure compressor in series | diesel-style; supported by the graph but out of initial scope |

---

## 3.3 Supercharging

All superchargers are: a **flow device model** (map or displacement law) + a **parasitic torque draw** on the crank (§0.5's `T_accessory`) + a **heat adder**. Drive: pulley ratio `i` (the user's main lever), belt record (wrap, tension → slip limit — over-driven blowers on undersized belts slip, measurable as boost falling short of theory; belt slip is a real failure/limit path).

### Positive displacement — Roots and Twin-Screw

```
Ideal delivery:   V̇ = V_disp,blower · N_blower = V_disp,blower · N_engine · i
Actual:           ṁ = ρ_in·V̇·η_vol(Δp, N)         η_vol map: leakage ∝ Δp/N (rotor clearances)
```

- **Roots (backflow compression):** air is carried at inlet density and compressed by backflow at the outlet port → thermodynamically worst: `Ẇ = V̇·Δp / η_mech` with effective isentropic efficiency 45–60%. Discharge temp is high; boost is available **from idle** (flow ∝ RPM → near-flat boost line vs. a throttle-limited fill). Modern high-helix (TVS-style) rotors get η up to ~70% at moderate PR — rotor generation is a part parameter.
- **Twin-screw (internal compression):** built-in volume ratio `V_i` → internal PR = `V_i^γ`; efficiency 65–78% when internal PR matches demanded PR, with under/over-compression losses when mismatched (both computed). Cooler discharge than Roots at equal boost → less IAT knock penalty; slightly higher drive torque at low load (compression happens regardless — the classic screw-blower part-throttle economy penalty appears in BSFC output).
- **Both:** parasitic torque `T_drive = Ẇ_total/(ω_blower·η_mech·η_belt)` continuously subtracted from crank torque — a 2.9 L screw blower at 20 psi on a 6.2 L V8 draws 60–110 hp at redline, and the dyno chart shows *net* power, exactly like real life. Bypass valve part (part-throttle recirculation) kills most parasitic loss at cruise — its absence shows up in the BSFC map.

### Centrifugal

A compressor map device (same math as §3.2.1) driven by the crank through a step-up gearbox (internal ratio 3.4–5.4:1) and pulley:

```
N_impeller = N_engine · i_pulley · i_internal      →  boost ∝ ~N²  (square-law boost curve)
T_drive    = Ẇ_c/(ω·η_gearbox)
```

Square-law boost = soft low-end, strong top-end (the anti-Roots) — and it is *automatically* what the map produces at linearly-scaled impeller speed. Efficiency is turbo-like (70–78%) → discharge cooler than Roots; intercooling still modeled per §3.2.4.

### Blower knock interaction

Discharge temperature by type at 10 psi on a 30 °C day (all computed, listed here as expected validation values): Roots ≈ 90–110 °C, screw ≈ 70–85 °C, centrifugal (before IC) ≈ 65–80 °C. Feeding doc 4's knock integral, this ordering is why the sim will *demand* lower CR / more octane / intercooling from a Roots build before a centrifugal one at equal boost — no special-case rule involved.

---

## 3.4 Module Interfaces

**Publishes (fast):** duct states everywhere (p, T, u per cell), manifold pressure & IAT at sensor locations (ECU consumes *sensor* values, with sensor lag — MAP τ≈1 ms, IAT thermistor τ≈2–10 s, a real tuning nuisance), compressor/turbine shaft torques, boost-control actuator states.
**Publishes (slow):** turbo shaft speed, bearing/thermal states, intercooler core temps, belt slip state.
**Consumes:** valve boundary flows (doc 2), exhaust pulse states (doc 5), ECU actuator commands (throttle, wastegate duty, BOV, runner flaps, sequential staging), crank speed.
**Failure hooks (doc 6):** compressor surge damage, turbo overspeed (wheel burst at map ceiling ~+10%), turbine overtemp (doc 5 EGT), belt slip/failure, plenum/boost-pipe overpressure (couplers blow off at Δp × diameter limit — the cheapest "failure" and a classic).

---

*Next: [Document 4 — Fuel, Ignition & ECU](04-fuel-ignition-ecu.md)*
