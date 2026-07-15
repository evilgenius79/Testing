# 4. Fuel, Ignition & Engine Management (ECU)

This document covers three tightly coupled layers: the **fuel hardware** (physical delivery), the **combustion model** (heat release + knock — the thermodynamic heart the whole simulator turns on), and the **virtual standalone ECU** (the user-facing control computer, deliberately modeled as a real aftermarket standalone with all its imperfections and workflow).

---

## 4.1 Fuel Delivery Hardware

### System graph

```
[tank] → [low-pressure pump(s)] → [filter] → [rail(s)] → [injectors ×n] → port or cylinder
                                     ↑
                          [regulator: static or manifold-referenced (1:1 rising rate)]
DI variant adds: [cam-driven HPFP] → [high-pressure rail 50–350 bar] with cam-lobe drive torque fed back to §1.6
```

### Pump and rail model

```
Pump curve:      Q_available(p_rail, V_battery)   — flow falls with pressure and voltage (real pump charts)
Rail pressure:   solved from supply vs demand; when Σ injector demand > Q_available → rail pressure sags
```

Rail sag is a first-class simulated phenomenon: an underfed pump at 25 psi of boost leans the top of the pull — the AFR trace shows it climbing, the knock module responds, the failure module finishes the story (doc 6). Fuel system sizing (pump LPH at pressure, line diameter losses, regulator reference) is real build work.

### Injectors

```
Static flow:     q_static [cc/min] at reference Δp (3 bar)
Actual flow:     q = q_static·√(Δp_actual/Δp_ref)         Δp = p_rail − p_manifold (port) or p_cyl (DI)
Dynamic flow:    m_inj = ρ_fuel·q·(PW − t_dead(V_batt))    dead time from datasheet table
Duty cycle:      DC = PW/(2·60/N·1000) → hard ceiling 85% (static injector = loss of control margin)
Min pulse:       below t_min + ~0.3 ms the injector is nonlinear → idle fueling scatter on oversized injectors
                 (why 2,200 cc injectors idle badly on pump gas — emerges from the nonlinear low-PW region)
```

Port injection adds the **X-tau wall-film model**: a fraction X of each pulse deposits on port walls, evaporating with time constant τ(T_port). Consequences: transient lean stumble on tip-in without accel enrichment (an ECU table the user must tune), cold-start enrichment demands, and the E85-specific film behavior (higher X, longer τ when cold).

### Fuel chemistry records

Full table in [Appendix A](appendix-a-data-tables.md). Key live properties:

| Fuel | Stoich AFR | ρ (kg/L) | LHV (MJ/kg) | h_vap (kJ/kg) | RON/MON | Sensitivity | Laminar flame speed factor |
|------|-----------|----------|-------------|----------------|---------|-------------|-----------------------------|
| Pump 91–93 AKI | 14.7 | 0.74 | 43.4 | 305 | 91–98 / 83–88 | 8–10 | 1.00 |
| Race 110 leaded | 14.7 | 0.72 | 43.0 | 305 | 110+/106 | ~5 | 0.98 |
| E85 | 9.8 | 0.78 | 29.2 | **810** | 105–108 / ~90 | high | 1.05 |
| Methanol | 6.45 | 0.79 | 20.1 | **1,100** | ~109 / ~89 | — | 1.10 |

Three mechanisms make fuel choice matter, all computed rather than asserted:

1. **Charge cooling:** evaporation absorbs `m_fuel·h_vap·x_evap_before_IVC` from the charge. E85's 810 kJ/kg at its 50% richer stoich mass ≈ **3–4× the charge cooling of gasoline** → IAT-equivalent drop of 15–25 K → denser trapped charge (small VE gain) *and* a large knock-integral benefit. Methanol doubles it again. DI evaporates more in-cylinder (bigger cooling effect on end-gas) vs port (some cooling lost to walls) — the injection-location parameter matters.
2. **Energy per unit air:** LHV/AFR_stoich is nearly flat across fuels (~2.9–3.1 MJ per kg air) — so peak power at equal airmass is similar, but **fuel volume flow** differs ×1.6 (E85) / ×2.3 (methanol) → injector/pump sizing pressure, and BSFC numbers that look "worse" on alcohol while efficiency is actually better (the output docs annotate BSFC per-fuel).
3. **Knock resistance:** RON/MON/sensitivity parameterize the knock induction-time correlation (§4.6).

---

## 4.2 Ignition System Hardware

```
Coil record:     stored energy (mJ), charge (dwell) time constant, max spark current, voltage rise rate
Spark event:     breakdown voltage demand V_bd ≈ f(p_cyl at spark, gap, mixture density)
                 → misfire if V_bd > coil capability (the "blow out the spark at 30 psi" phenomenon:
                   fix = smaller gap or higher-energy coil, both real part changes)
Dwell control:   ECU table (V_batt × RPM); over-dwell overheats coils (failure accumulator),
                 under-dwell at high RPM → weak spark → partial burns / misfire counter
Distributor vs coil-on-plug vs wasted spark: available architectures; distributor caps the max stable RPM
                 by phase scatter (±1.5° mechanical jitter — visible in the per-cylinder traces)
```

Misfire is a real state: an unfired cylinder pumps raw mixture into the exhaust (doc 5 EGT event when it lights off a hot turbine, plus the signature dyno-trace stumble).

---

## 4.3 What the Combustion Model Must Deliver

For each cylinder, each cycle: heat-release trace `dQ_c/dθ`, burned/unburned zone temperatures, knock state, and emissions-relevant temperature history (EGT source, doc 5). Approach: **two-zone quasi-dimensional Wiebe** — the industry compromise (§0.9) that runs real-time yet responds correctly to every tuning input.

## 4.4 Heat Release — Wiebe Function, Physically Parameterized

```
x_b(θ) = 1 − exp[ −a·( (θ−θ_SOC)/Δθ_b )^(m+1) ]        a = 6.908 (99.9% burn), m ≈ 2 (shape)
dQ_c/dθ = m_fuel·LHV·η_comb · dx_b/dθ
```

The realism lives in how `θ_SOC` (start of combustion) and `Δθ_b` (burn duration) are computed **every cycle**:

```
θ_SOC = θ_spark + Δθ_ignition_delay
Δθ_ignition_delay: flame-kernel period from laminar flame speed at spark-time conditions
     S_L = S_L0(fuel)·(T_u/T₀)^α·(p/p₀)^β·f_dilution(x_residual + x_EGR)     (Metghalchi–Keck form)
Δθ_b = C_chamber · (B/2) / (S_L·(1 + C_turb·u′/S_L)) · 6N        [converted to degrees]
     u′ (turbulence intensity) ∝ c_m scaled by chamber squish/tumble coefficient (head record, §2.1)
```

Every classic sensitivity now falls out mechanically:

- **AFR:** S_L peaks slightly rich (λ≈0.9); lean mixtures burn slower → later phasing, higher EGT, eventually partial burn → the lean-misfire limit is a real cliff.
- **Dilution:** residual fraction from overlap (doc 2) slows S_L → big-cam idle instability (see CCV below).
- **Chamber:** pent-roof's short flame path + tumble coefficient burns in ~22° at WOT; hemi 2v ≈ 30–35°; wedge between — knock-limited timing then differs by chamber, as it should.
- **RPM:** u′ scales with piston speed, so burn *duration in degrees* stays roughly constant — the physically correct behavior that makes fixed-timing engines work at all.

**Cycle-to-cycle variability (CCV):** `Δθ_ignition_delay` and `Δθ_b` receive seeded log-normal perturbations with σ scaled by dilution and mixture quality (σ_IMEP/IMEP: ~1.5% healthy WOT → 15%+ at big-cam idle). CCV is what makes the lopey idle *sound* — and it feeds knock statistics (§4.6): knock is a worst-cycle phenomenon, so the sim's knock margin is evaluated against the fast-burn tail, not the mean cycle.

## 4.5 Wall Heat Transfer — Woschni

```
h(θ) = 3.26·B^(−0.2)·p^0.8·T^(−0.55)·w^0.8        [W/m²K, SI: p in kPa]
w = C₁·c_m + C₂·(V_d·T_ref/(p_ref·V_ref))·(p − p_motored)     (combustion-induced velocity term)
dQ_wall/dθ = h·[A_head·(T−T_head) + A_piston·(T−T_piston) + A_liner(θ)·(T−T_liner)] / (6N)
```

Wall temperatures come from the thermal network (§0.6) — closing the loop that makes coolant temp, piston material, and even ceramic-coated crowns (ε and k modifiers in the piston record) affect knock and power. Two-zone split: after θ_SOC the burned zone (2,300–2,800 K, equilibrium composition) and unburned zone (compressed adiabatically + wall loss) are tracked separately — **T_unburned is the knock integral's input**, and the split is what makes the model quantitatively honest about end-gas state.

## 4.6 Knock — Livengood–Wu Induction-Time Integral

```
KI(θ) = ∫[θ_IVC→θ] dθ / (6N·τ_ind(p(θ), T_u(θ)))
τ_ind = C_f · p^(−n_p) · exp(B_f/T_u)        Arrhenius fit per fuel (Douaud–Eyzat form):
        C_f, n_p, B_f from ON:  τ ∝ (ON/100)^3.4 scaling, sensitivity adjusts B_f
KNOCK when KI ≥ 1.0 before flame consumes the end gas (x_b < x_b,end-gas at KI=1)
Knock intensity ∝ unburned mass fraction at autoignition × p_cyl → pressure oscillation amplitude (kPa)
```

**Inputs that move τ_ind — the entire tuning meta-game reduces to this integral:**

| Lever | Path into the integral |
|-------|------------------------|
| Spark advance | earlier pressure rise → higher p, T_u earlier → KI accumulates faster (the fundamental trade: MBT vs knock limit) |
| **Dynamic CR** (cam IVC, doc 2) | sets compression-start conditions → why big cams "tolerate more static CR" |
| Boost / IAT | p and T_u directly; intercooler and charge-cooling fuels act here |
| Octane | τ_ind coefficients |
| Coolant/wall temps, chamber type | T_u via wall heat, flame-path time via Δθ_b |
| EGR/residual/humidity | dilution raises effective B_f (slower chemistry) |
| Hot-spot preignition | separate model: surface temperature of exhaust valve/spark plug electrode vs fuel autoignition temperature → uncontrolled θ_SOC before spark. Runaway: preignition → hotter parts → earlier preignition → melted piston within ~10 cycles. This is the mechanized "detonation death spiral" (doc 6) |

Knock consequences are graded, not binary: light knock (KI marginal, low intensity) → accelerated ring-land fatigue accumulation + the ECU knock sensor hears it (§4.7); heavy knock → pressure-spike loads into the structural checks (§1.7b) and thermal-barrier scrubbing on the piston crown (heat flux multiplier ×3 during oscillation) → doc 6 failure paths.

---

## 4.7 The Virtual Standalone ECU

Modeled as a real aftermarket standalone (think MoTeC/Haltech/Link workflow): the user is given **sensors, actuators, and tables** — not sliders labeled "power."

### Sensor suite (all with realistic transfer functions, lag, and failure modes)

MAP (fast, per-plenum or per-runner for ITBs), TPS, CLT, IAT (slow thermistor — heat-soak artifacts are real), crank trigger (36-1 / 60-2 wheel; resolution limits timing precision at high RPM), cam sync, wideband O₂ per bank (τ ≈ 30–100 ms transport + sensor delay — the tuner must account for pipe transport time when reading the AFR trace), EGT per runner (optional), knock sensors ×2 (piezo, bandpass tuned to bore ring frequency `f ≈ 1,140/B[m]·0.5` Hz, with mechanical-noise floor rising with RPM — above ~7,500 RPM knock control goes deaf, exactly like real life), oil/fuel pressure.

### Core tables (user-editable grids, exactly as in real ECU software)

```
VE table          16×16   RPM × MAP        — the ECU's *model* of the engine's breathing.
                  Fuel PW = (VE·V_cyl·ρ_air(MAP,IAT)/AFR_target − wall-film corr) / q_inj → PW + deadtime
Target AFR (λ)    16×16   RPM × MAP        — commanded mixture
Spark advance     16×16   RPM × MAP        — base timing
Trim layers:      IAT retard, CLT enrich (warmup), per-cylinder trim (bank/cyl offsets),
                  accel enrichment (dTPS → X-tau compensation), knock retard strategy (below)
Boost control:    target boost vs RPM/gear + wastegate duty base + PID gains
VVT:              cam phase target maps (RPM × load) per cam
Idle:             target RPM, ignition-idle control band, idle air steps
Rev/boost/lean protection: fuel-cut RPM, overboost cut, lean-cut λ threshold + delay
Flex fuel:        ethanol-content sensor → table blending (the E85 build's key feature)
Launch/anti-lag (optional): retard + rich at limiter → turbine enthalpy (§3.2.2 hook)
```

**The tuning loop is the game loop:** the physics engine computes *true* airflow; the ECU computes fuel from *its* VE table. Mismatch = wrong AFR = the wideband shows it (with lag) = the user corrects the table (or runs the built-in VE-learn autotune, which replicates real autotune imperfections — it can only learn cells the dyno actually visits, and it learns λ-error, polluted by wall-film transients). A perfectly tuned VE table *is* a map of the engine's real volumetric efficiency — the user literally discovers the physics by tuning, which is the pedagogical heart of the simulator.

**Closed loops:**

- λ control: PI on wideband error, gated out during accel transients and WOT if configured open-loop.
- Knock control: per-cylinder retard steps (−2° per event, decay +0.5°/s), long-term octane learn scalar. The user hears retard as lost power on the dyno trace; chronic knock retard = the sign to add octane/intercooling/less boost.
- Boost: PID with gear/RPM gain scheduling; integrator windup and dome-pressure saturation are modeled (bad gains → boost oscillation the trace shows).

### Timing curve authoring

Users may run full 3D spark maps or the classic "distributor mode" (initial + mechanical curve slope + vacuum advance) for period-correct builds. MBT reference: the sim can run an internal "MBT probe" on the dyno (spark sweep at a steady point, doc 6) so users discover MBT and the knock limit empirically per cell — nothing is revealed for free.

---

## 4.8 Module Interfaces

**Publishes (fast):** dQ_c/dθ, zone temperatures, knock state/intensity per cylinder, injector/coil actuator states, misfire events.
**Publishes (slow):** ECU adaptive states (knock learn, λ trims), coil/injector thermal duty, wall-film mass.
**Consumes:** cylinder state (kernel), trapped composition (gas exchange), sensor-site physical values (all modules), user table edits (UI).
**Failure hooks (doc 6):** sustained lean at load, knock intensity threshold, preignition runaway, coil/injector overduty, fuel starvation (rail sag), oil dilution from chronic over-fuel (long-term accumulator).

---

*Next: [Document 5 — Exhaust & Scavenging Acoustics](05-exhaust.md)*
