# 6. The Dyno & Simulation Output

The virtual dyno cell is where the whole stack is exercised. Nothing here introduces new physics — it introduces **procedure, instrumentation, and consequences**. The engine on the stand is the same solver state that ran assembly validation; the dyno is just a controllable `T_load(ω)` plus a data-acquisition layer.

---

## 6.1 The Dyno Models

| Type | Load model | What it's for |
|------|-----------|----------------|
| **Water brake** | `T_load = K(valve_position)·ω²` — absorber fill sets K; huge torque capacity, no motoring | Classic engine-dyno pulls, steady-state cells |
| **Eddy current** | `T_load = f(excitation_current, ω)` with fast electrical control (τ≈20 ms) + rotor thermal limit accumulator | Step/sweep tests, precise speed holds |
| **AC regenerative** | 4-quadrant: can *motor* the engine (cranking, friction-teardown tests, motored compression traces — a real diagnostic the user can run) | Advanced test cell; also enables the "motoring FMEP measurement" experiment that separates friction from pumping losses |
| **Inertia dyno** | `T_load = J_drum·dω/dt` only | Chassis-style sweeps; shows why light flywheels "gain" power on inertia dynos only (an artifact the sim reproduces and the UI can explain) |

Control modes: **speed hold** (PID on ω → the standard step-sweep pull), **load hold** (steady-state mapping cell for ECU tuning), **sweep rate** (e.g. 300 RPM/s from 2,500 to redline), **transient script** (arbitrary profiles).

**Correction factors:** raw torque is measured at the simulated ambient (the cell has weather: `p_baro`, T, humidity — user-settable). Output reports both raw and corrected figures with the real formulas:

```
SAE J1349:  CF = 1.176·(99/p_dry)·√((T_amb+273)/298) − 0.176         (and STD/DIN variants)
```

so users learn why the same engine "makes more power" on a cold dry day — and why correction factors can't fix a heat-soaked intercooler (correction assumes NA induction; the sim shows the divergence on boosted builds, a famously misunderstood topic).

---

## 6.2 Step-by-Step: First Start and Warm-Up

The start procedure is a genuine simulation sequence, not a cutscene — each step can fail for physical reasons:

1. **Pre-flight (automatic):** assembly validator report (§0.7) must be green. Fluids selected (oil grade record: viscosity-temperature Vogel curve; coolant mix: c_p, boil point vs pressure cap).
2. **Prime:** oil pressure built by external primer or cranking with plugs out — the bearing model (§1.6/§1.7) tracks a **dry-start damage accumulator**; skipping prime on fresh assembly costs measurable bearing life. Fuel system primes; rail pressure trace visible.
3. **Crank:** starter motor part (torque vs RPM curve, battery voltage sag model) vs `J_eff` + compression torque (§1.4). A 14:1 CR build with a base starter *audibly struggles* (cranking RPM trace). ECU needs N crank teeth + cam sync before first injection/spark.
4. **Fire:** cold-start fueling (CLT enrichment + cranking PW tables — user-tuned; wrong = flooding, plug fouling state, or no-start). First fire on a fresh cam = the **flat-tappet break-in ritual**: 20 min at 2,000+ RPM with break-in oil (high-ZDDP record) or the lobe-wipe wear accumulator (§2.5) starts eating the cam — a deliberate homage to real engine-building pain.
5. **Warm-up:** thermal network (§0.6) runs its real transient — oil 20→90 °C over 8–15 min (faster with a cell heater part), coolant thermostat opening event, clearances (§1.7a) walking to spec, FMEP falling as µ_oil drops. **The dyno software gates full-load pulls on T_oil ≥ 80 °C** (overridable — pulling a cold engine is allowed, and the piston-slap/skirt-wear and cold-seizure risks are simulated, not scolded).
6. **Baseline checks:** idle stability metric (σ_RPM), fuel pressure, leak-down test available (motored per-cylinder pressure decay → ring seal state), plug-color report after a pull (reads the AFR history like a real plug chop).

## 6.3 The Full Pull

Standard sweep: hold 2,500 RPM at WOT against the brake → release at scripted ramp (default 300 RPM/s) → data to redline → throttle chop + controlled coast-down. During the pull, the fast loop runs everything documented in docs 1–5; the DAQ layer records at 100 Hz (channel list below) plus full crank-angle-resolved traces for any cylinder the user flags (virtual in-cylinder pressure transducer — the tool real developers dream of, free here).

```
Torque at the shaft:  T_brake(t) = mean over cycle of [Σ T_gas − T_friction − T_accessory] − J_eff·dω/dt
Power:                P = T_brake·ω;      reported hp/kW vs RPM after ramp-rate compensation
```

Ramp-rate compensation matters and is exposed: a 600 RPM/s sweep reads lower than 100 RPM/s by `J_eff·dω/dt·ω` — the sim reports both raw and inertia-corrected curves and lets the user discover why dyno numbers are negotiable.

---

## 6.4 Output Metrics & Graphs

All plots are live-rendered from DAQ channels; everything below is computed, none of it is authored:

| Channel/Graph | Source | Notes |
|---------------|--------|-------|
| **Horsepower & Torque vs RPM** | §6.3 | raw + SAE-corrected overlays; run-to-run compare with delta shading |
| **BSFC map** (g/kWh) | `ṁ_fuel/P` per steady cell → contour map over RPM×load | shows the island (best ≈ 235–260 g/kWh gasoline NA); per-fuel annotation (E85 ≈ ×1.55 by mass, §4.1) |
| **VE curve** (measured) | trapped-mass bookkeeping per cycle (§5.3) | the *true* VE — overlay against the user's ECU VE table = the tuning gap made visible |
| **IAT trace** | intake sensor node incl. heat-soak dynamics (§3.2.4) | back-to-back pulls show intercooler soak; ice-tank depletion visible |
| **AFR (commanded vs wideband)** | §4.7, with sensor transport lag | the primary tuning instrument |
| **EGT per runner** | §5.4 | lean-cylinder detection (distribution problems from plenum design show up here — a real diagnostic loop) |
| **Boost/wastegate duty/turbo shaft speed** | §3.2 | compressor-map operating-point trail overlay: watch the pull ride the efficiency islands, hit surge or choke visually |
| **Cylinder pressure & log-P/log-V** | fast loop | knock oscillation visible on trace; pumping loop area = pumping losses |
| **Knock counts/intensity per cylinder** | §4.6 | with ECU retard trace |
| **Friction/parasitic breakdown** | §1.6, §3.3 | stacked area vs RPM: bearings/rings/valvetrain/pumps/windage/blower drive |
| **Balance/NVH report** | §1.5 | residual shaking forces & torsional-mode margins vs RPM |
| **Scavenging report** | §5.3 | x_r, η_sc per RPM |
| **Health panel** | all accumulators | bearing life %, spring fatigue, ring seal, gasket margin, wear states — the teardown you don't need to do |

---

## 6.5 Failure States — Exact Physics Triggers

Design rules: (1) every failure is the crossing of a **continuously computed physical quantity** over a **material/part limit**, both visible to the user post-hoc; (2) failures have *precursors* in the DAQ traces (the user who reads their data can catch almost everything early); (3) consequences propagate mechanically (a thrown rod doesn't "end the run" — it vents the crankcase, kills that cylinder's contribution, sprays oil pressure to zero, and usually cascades).

### Catastrophic triggers (the canonical ones, exactly specified)

| Failure | Trigger condition (computed each cycle) | Precursors visible | Cascade |
|---------|------------------------------------------|--------------------|---------|
| **Thrown rod (overspeed)** | Rod tension `F = m_rec·r·ω²(1+1/n)` at TDC-overlap exceeds `σ_ultimate(T)·A_min` **or** rod-bolt stretch > yield spec **or** Miner fatigue sum ≥ 1.0 (§1.7b) | Fatigue accumulator on health panel; torsional-order crossing flagged; oil temp de-rating shown | Window in block (block material record decides: iron contains it more often than thin-wall aluminum → different salvage outcomes), oil pressure → 0, debris counter kills adjacent bearing surfaces |
| **Melted piston (lean/detonation)** | Crown node `T_crown` (§0.6, with ×3 heat-flux multiplier under heavy knock §4.6) reaches `T_solidus − 40 K` of piston alloy; **or** crown stress > σ_yield(T_crown) (plate model, §1.7b) | EGT runner spike, wideband lean excursion, knock counts, IAT climb — all *seconds* of warning | Hole in crown → compression loss + blow-by torching → oil contamination; often follows the **preignition runaway** loop (§4.6) in 5–15 cycles, exactly like the real disaster |
| **Head gasket (overboost/detonation)** | Cycle peak `p_max·A_bore` > clamp force share per bore − thermal distortion de-rate (§1.7b); knock pressure oscillation multiplies local bridge load ×(1+KI_intensity) | Rising blow-by channel, coolant temp creep, cylinder-to-cylinder p_max scatter | Combustion → cooling system: coolant overpressure blows cap → steam in bay; or cylinder-to-cylinder breach = two dead holes; milder form: seep = slow coolant loss + octane-killing steam in chamber |
| **Bearing seizure** | Minimum oil-film thickness `h_min` (short-bearing solution from load §1.3, µ_oil(T), clearance §1.7a) < composite surface roughness → metal contact heat spike → local T > babbit melt | Oil pressure sag at high RPM, oil temp trend, dry-start accumulator | Spun bearing → hammering rod knock (audible!) → rod bolt overload → see thrown rod |
| **Valve-to-piston contact** | Float/loft trajectory (§2.4) or wrong cam phase/stretched chain puts valve position inside swept piston volume during overlap | Float onset visible as high-RPM misfire scatter + seat-bounce noise | Bent valve (compression loss) or dropped head → destroys cylinder, cascades to rod/crank |
| **Turbo destruction** | Shaft speed > wheel burst limit (map ceiling +10%); **or** turbine inlet T > housing/wheel material limit for integrated time (creep integral); **or** surge-cycle count > thrust bearing limit | Shaft-speed trace vs ceiling line on compressor map overlay, EGT trace, surge flutter audible | Wheel frag → charge pipe shrapnel (ends run), oil line severed → fire risk flag; melted turbine droops η_t first (sluggish spool as a *symptom* before death) |
| **Hydrolock / mechanical overfill** | (rare path) injector stuck-open state or intercooler water ingestion → cylinder liquid volume > clearance volume at TDC | rail pressure anomaly, single-cylinder rich EGT | Instant rod buckling (Euler load exceeded at cranking speed even) |
| **Spring/valvetrain breakage** | Spring fatigue (Goodman + surge cycles §2.4) ≥ life; retainer/keeper load > spec at bounce | Spring pressure decay on health panel; float RPM dropping run-to-run | Dropped valve → see valve-to-piston |
| **Crank failure** | Fillet fatigue sum ≥ 1.0 (torsional resonance dwelling accelerates it ×10 — §1.5) | Torsional margin plot; damper duty warning | Broken crank = instant stop; flywheel-end failures flagged as danger event |

### Wear (non-catastrophic degradation, accrued per run)

Ring seal (blow-by ↑, compression ↓), bore wear (clearance ↑ → slap, oil consumption), cam lobe wear (flat tappet + oil ZDDP level), bearing material transfer, spring pressure decay, chain stretch (cam phase drift → the engine literally goes "out of tune" with abuse), gasket relaxation. All feed back into their governing physics — an abused engine dynos worse, and a teardown report itemizes why.

---

## 6.6 Reporting: the Post-Run Teardown

After any failure (or on demand), the sim produces a **failure-analysis report**: the trigger quantity's full time history against its limit, the three largest contributing factors (e.g., "knock intensity ×3 heat flux raised T_crown 210 K above clean-burn baseline; IAT was 61 °C after heat soak; VE cell 14×12 was 8% rich of true → actual λ 1.02 at peak torque"), and the DAQ excerpt around the event. This is the pedagogical payoff of physics-first design: **every failure is a lesson with receipts.**

---

*Next: [Document 7 — Development Roadmap](07-roadmap.md)*
