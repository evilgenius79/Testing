# 5. Exhaust & Scavenging Acoustics

The exhaust side is where the 1D wave solver (§0.4) earns its keep twice: once for **scavenging** (extracting residuals and pulling fresh charge during overlap — worth 5–12% VE on a tuned NA build) and once as the **turbine's energy supply** (doc 3). It is also the dominant thermal subsystem — EGT drives turbine power, material survival, and the coating/wrap trade-offs.

---

## 5.1 The Blowdown Event — the wave source

At EVO (doc 2), cylinder pressure is 3–6 bar. The valve opening releases:

1. A **finite-amplitude compression wave** (the "pulse") down the primary — peak 0.3–0.8 bar over ambient, steepening as it travels (nonlinear wave physics the Lax–Wendroff/TVD scheme captures; this steepening is why long primaries "sharpen" pulses).
2. A slug of hot gas (mass transport, distinct from the wave — commonly confused; the solver keeps them separate because the wave moves at `u+a` ≈ 600–900 m/s while the gas moves at 60–150 m/s).

At every area discontinuity, reflections follow from the junction model: **open end / expansion (collector, megaphone) reflects a compression as a rarefaction (suction) wave back up the pipe; a closed end/contraction reflects same-sign.** Tuned-length header design = timing that returning rarefaction to arrive at the exhaust valve **during overlap** of the *same* cylinder (or a firing-order sibling sharing the collector).

First-order design equation (surfaced in the build assistant; solver needs nothing but geometry):

```
L_primary ≈ a_exh·(θ_EVO→TDC + overlap window)/(12·N_tune)     a_exh ≈ √(γRT) ≈ 550–650 m/s at 900°C
Primary diameter: target blowdown Mach ~0.5;  d ↑ → less pumping loss, weaker wave amplitude
                  (the "too-big primaries kill torque" effect = reduced rarefaction amplitude, computed)
Collector: merge angle & outlet area set reflection strength; secondary tuned length for 2nd-order effects
```

---

## 5.2 Header Architectures (all duct graphs; behavior is emergent)

| Design | Graph realization | Emergent behavior |
|--------|-------------------|-------------------|
| **Cast log manifold** | short stub per port → common log volume | Nearly zero wave tuning; inter-cylinder cross-talk (a neighbor's blowdown pulse arrives during your overlap → *reverse* scavenging, residual contamination — the measured reason logs lose 15–30 hp vs headers on an NA V8); minimal heat loss & lowest cost → still often correct for turbo builds (short path = enthalpy preservation) |
| **Shorty (block-hugger)** | 150–300 mm primaries → early collector | Weak, high-RPM-only tuning; packaging proxy |
| **Long-tube 4-into-1** (per V8 bank / I6 3+3 or 6-into-1) | equal 700–900 mm primaries → single collector | Strongest single deep rarefaction → big top-end VE gain, tuned band narrow. On a **flat-plane V8/each flat-8 bank**: perfect 180° pulse spacing per collector → textbook result. On a **cross-plane V8 bank**: pulse gaps of 90-180-270-180° → two pulses arrive nearly together, collector interference → the classic soggy midrange |
| **Tri-Y (4-2-1)** | pairs by firing order → 2 secondaries → final merge | Two tuning orders → broader, flatter torque; the standard fix priority for street builds |
| **180° headers** (cross-plane V8) | primaries cross the engine to pair opposite-bank cylinders at 180° spacing | Restores even collector spacing at great packaging cost — the legendary GT40-style solution; the sim's junction+length physics reproduces the ~15–25 hp midrange recovery and the flat-plane-like exhaust note (§5.5) |
| **Turbo manifold, divided** | pairs cylinders (by pulse separation) into twin-scroll volutes | doc 3: pulse separation preserved to the turbine → faster spool; the pairing solver auto-suggests groupings from the firing order table (§1.1) |

### Post-collector plumbing

- **X-pipe:** momentum-correcting 2×2 junction — each bank's pulse partially crosses over, halving effective pulse spacing seen downstream → smooths flow, extends scavenging bandwidth, raises the exhaust note frequency (the "exotic" V8 sound).
- **H-pipe:** simple pressure-balance tube — weaker coupling, keeps the burble, small low-RPM torque benefit from reduced bank back-pressure asymmetry.
- Both are just junction elements; their measured 5–15 hp differences on real dynos fall out of the pulse math.
- **Mufflers:** straight-through (perforated core + packing = frequency-dependent transmission loss, low flow loss) vs chambered (reactive reflections — affects tuning upstream!) vs turbo-style. Back-pressure enters the pumping loop directly; a choked exhaust on a boosted build also raises turbine outlet pressure → less expansion ratio → slower spool (all closed-loop in the graph).

## 5.3 Scavenging Bookkeeping

Per cycle, per cylinder, the gas-exchange integration yields the standard literature metrics (reported on the dyno screen, doc 6):

```
Residual fraction  x_r      = m_burned_retained/m_total_trapped
Scavenging eff.    η_sc     = m_fresh_trapped/(m_fresh_trapped + m_residual)
Trapping eff.      η_tr     = m_fresh_trapped/m_fresh_delivered   (<1 with overlap blow-through)
Charging eff. / VE           referenced to ambient (NA) or manifold (boosted) density — both reported
```

A tuned header's rarefaction during overlap raises η_sc toward 0.97+ and can pull VE past 100% NA; a log manifold at the wrong RPM drives x_r to 15–20% → dilution → slower burn + knock margin *improvement* but torque loss (all three consequences propagate automatically through docs 2/4).

---

## 5.4 Thermal Dynamics

### EGT — computed, not assumed

Port EGT is the enthalpy-weighted temperature of the exhaust flow at each station, from the cylinder's blowdown/displacement phases. Sensitivities the sim reproduces (validation targets):

| Input | EGT response |
|-------|--------------|
| AFR richening 12.5→11.5 | −60 to −90 °C (evaporative + lower flame temp) |
| Spark retard 5° | +40 to +70 °C (combustion finishes in the pipe — also the anti-lag mechanism) |
| Load/boost ↑ | monotonic ↑ (900–980 °C typical turbo gas limit) |
| E85 vs gasoline | −30 to −70 °C at equal λ ratio |
| Misfire | raw charge burns at turbine face → step spike (doc 6 turbine failure path) |

### Pipe wall thermal model & coatings

Each duct cell's wall node (§0.6) solves: gas-side convection in, conduction through wall, external convection + radiation out. Header treatment modifies the wall record:

| Treatment | Effect in model | Consequences |
|-----------|-----------------|--------------|
| Bare mild steel (t=2.5 mm) | k=50 W/mK wall, ε=0.7, high thermal mass | Baseline; slow warmup; underhood heat dump → IAT rise via engine-bay air node |
| Bare stainless (t=1.2 mm) | lower k=16, low mass | Keeps ~30–50 °C more gas temp |
| **Ceramic coated** | adds 0.4 mm k≈1.5 W/mK barrier layer, ε→0.35 | Gas-side temp retention ≈ +40–80 °C at turbine inlet |
| **Thermal wrap** | external insulation R + trapped-moisture corrosion accumulator on the pipe (long-term wall-thinning wear state — wrap's real downside) | Largest retention ≈ +80–120 °C; pipe metal runs hotter → fatigue life of thin stainless de-rated (σ_yield(T) from material record) |

**Why retention matters for turbo spool — the exact chain:** turbine power ∝ ṁ·c_p·T_in·η_t·(1−PR^-x). Keeping 100 °C (≈8% of absolute T) that would have radiated away raises available turbine work ~8% at constant flow → the spool ODE (§3.2.2) crosses boost threshold ~150–300 RPM sooner on a typical build. The simulator's wrap/coating parts produce exactly this, through the wall-node math — measurable in back-to-back virtual dyno pulls, which is the recommended user experiment.

For NA builds, retention has a *small* scavenging benefit (hotter gas → higher `a` → slightly earlier wave return; the solver shows the tuned RPM creeping up ~1–2%) — and a real underhood-IAT benefit chain: less radiated heat → cooler engine-bay air node → cooler filter inlet → denser charge.

---

## 5.5 Acoustic Output (the sound is a physics byproduct)

The open tailpipe end radiates the pressure history `p(t)` computed by the 1D solver — the exhaust *sound is free*: take the boundary cell's mass-flux signal, apply monopole radiation + distance filtering → audio stream. Firing-order character (cross-plane burble = per-bank irregular pulse train; flat-plane/I6 wail = even train at 3× or 4× rotation frequency; odd-fire 90° V6 syncopation) emerges with zero synthesis code. Mufflers' transmission-loss curves shape the spectrum. This is both a feature and a validation channel — experienced ears will instantly detect wrong pulse physics, making audio the cheapest acceptance test in the whole project.

---

## 5.6 Module Interfaces

**Publishes (fast):** exhaust duct states (turbine boundary conditions for doc 3), port suction/pressure at each exhaust valve during overlap (doc 2 gas exchange), tailpipe mass-flux (audio).
**Publishes (slow):** EGT at probe locations, wall/flange/turbine-housing temps, wrap corrosion & fatigue accumulators.
**Consumes:** valve boundary flow + cylinder blowdown state, turbine map flow demand, wall treatments from part records, ambient/bay air node.
**Failure hooks (doc 6):** turbine inlet overtemp, header cracking (thermal fatigue cycles on thin-wall + wrap), gasket/flange leaks (bolt relaxation accumulator → audible tick + lost wave amplitude — a *performance* fault, not just a sound), catalytic converter meltdown if present (misfire fuel dump).

---

*Next: [Document 6 — Dyno & Simulation Output](06-dyno-and-failures.md)*
