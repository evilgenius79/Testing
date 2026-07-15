# Appendix A — Reference Data Tables

Seed data for the material, fuel, and configuration records referenced throughout docs 0–7. Values are representative engineering data for initial calibration; the validation workstream (doc 7) replaces or confirms them against archived primary sources. All values SI unless noted.

---

## A.1 Block & Head Materials

| Property | Gray cast iron (Class 40) | CGI (GJV-450) | A356-T6 cast Al | A357/billet 6061-T6 Al | 356 head casting | A319 head |
|---|---|---|---|---|---|---|
| ρ (kg/m³) | 7,200 | 7,100 | 2,685 | 2,700 | 2,685 | 2,790 |
| E (GPa) | 110 | 145 | 72 | 69 | 72 | 74 |
| σ_yield 20 °C (MPa) | — (brittle, σ_ult 276) | 315 | 205 | 276 | 185 | 190 |
| σ_yield 250 °C retention | 0.9 | 0.9 | 0.55 | 0.50 | 0.55 | 0.60 |
| Fatigue limit (MPa, R=−1) | 100 | 160 | 70 | 96 | 62 | 70 |
| k (W/m·K) | 50 | 37 | 150 | 167 | 150 | 110 |
| α (µm/m·K) | 11 | 12 | 21.5 | 23.4 | 21.5 | 21.5 |
| c_p (J/kg·K) | 460 | 475 | 900 | 896 | 900 | 880 |
| Damping (rel.) | high | high | low | low | low | low |
| Sim notes | contains rod exits; slow warmup | race-block choice: stiff + light-ish | needs liners | sleeve required; best machinability | — | higher Cu: hot strength |

## A.2 Rotating Assembly Materials

| Property | Nodular iron crank (GGG-70) | Forged 4340 crank | Billet EN30B/300M | Cast rod (65-45-12) | Forged 4340 H-beam | Ti-6Al-4V rod | 2618-T61 piston | 4032-T6 piston | Hypereutectic cast |
|---|---|---|---|---|---|---|---|---|---|
| ρ (kg/m³) | 7,100 | 7,850 | 7,830 | 7,100 | 7,850 | 4,430 | 2,760 | 2,690 | 2,650 |
| σ_yield (MPa) | 420 | 860 | 1,590 | 310 | 860 | 880 | 372 (20°) / 90 (300 °C) | 315 / 110 | 250 / 85 |
| Fatigue limit (MPa) | 260 | 550 | 750 | 190 | 500 | 510 | 124 @300°C | 110 | 90 |
| Elongation (%) | 6 | 13 | 10 | 10 | 14 | 10 | 9 | 9 | <1 |
| α (µm/m·K) | 11.5 | 12.3 | 12 | 11.5 | 12.3 | 8.6 | 22.9 | 19.5 | 18.5 |
| T_solidus (°C) | — | — | — | — | — | — | 549 | 532 | 505 |
| Sim notes | OEM performance std | forged std | max-effort | budget failure-prone | aftermarket std | valvetrain-era exotica (rev gain via m_rec ↓) | loose cold clearance, slap | tight clearance, street | brittle under knock |

## A.3 Valvetrain Materials & Hardware Reference

| Item | Steel (21-4N valve / chromo retainer) | Ti valve / Ti retainer | Sodium-filled exhaust valve | Beehive spring (chrome-si) | Dual spring |
|---|---|---|---|---|---|
| Valve mass (35 mm intake, g) | 92 | 61 | — | — | — |
| Retainer mass (g) | 28 | 18 | — | 14 (small OD) | 28 |
| Stem heat path | baseline | −15% k | +60% effective k (Na convection) | — | — |
| Max seat temp (°C) | 760 | 590 (needs seat care) | 820 | — | — |
| Spring f_n (Hz) | — | — | — | 550–650 (smeared) | 380–450 |
| Seat load range (N) | — | — | — | 350–580 | 500–1,100 |

## A.4 Fuel Properties (full records)

| Property | Pump 93 AKI E10 | Race 110 (leaded) | E85 (summer) | Methanol | Race E98 |
|---|---|---|---|---|---|
| Stoich AFR (mass) | 14.1 | 14.7 | 9.8 | 6.45 | 9.0 |
| ρ @20 °C (kg/L) | 0.744 | 0.720 | 0.781 | 0.792 | 0.789 |
| LHV (MJ/kg) | 42.1 | 43.0 | 29.2 | 20.1 | 27.0 |
| h_vap (kJ/kg) | 350 | 305 | 810 | 1,100 | 900 |
| RON / MON | 97–98 / 88 | 110 / 106 | 106 / 90 | 109 / 89 | 108 / 90 |
| Laminar S_L0 @ stoich, 1 bar, 300 K (cm/s) | 36 | 35 | 39 | 42 | 40 |
| Energy per kg air (MJ) | 2.99 | 2.93 | 2.98 | 3.12 | 3.00 |
| Vapor pressure issue | winter/summer blends | low | cold-start limit < 0 °C | corrosion + invisible flame flags | — |
| Douaud–Eyzat (C_f, n_p, B_f) seed | (0.0187·(ON/100)^3.4, 1.7, 3,800) | same form | B_f +12% (sensitivity adj.) | B_f +15% | B_f +13% |

## A.5 Firing Orders & Crank Phasing (normative copies of §1.1)

| Layout | Crankpin phases (deg, front→rear) | Default firing order | Even-fire interval |
|---|---|---|---|
| I6 | 0, 120, 240, 240, 120, 0 | 1-5-3-6-2-4 | 120° |
| V6 60° | pin pairs split +60° | 1-2-3-4-5-6 | 120° |
| V6 90° split-pin | 0, 240, 120 (+30° splits) | 1-6-5-4-3-2 | 120° |
| V6 90° odd-fire | 0, 240, 120 shared pins | 1-6-5-4-3-2 | 90/150° alt |
| Flat-6 | 0, 120, 240 opposed pairs | 1-6-2-4-3-5 | 120° |
| V8 cross-plane | 0, 90, 270, 180 | 1-8-4-3-6-5-7-2 (GM) | 90° |
| V8 flat-plane | 0, 180, 180, 0 | 1-5-3-7-4-8-2-6 | 90° |
| Flat-8 | 0, 90, 270, 180 opposed | 1-5-4-8-3-7-2-6 | 90° |

## A.6 Empirical Model Constants (seed calibration)

| Model | Constant | Seed value | Source style |
|---|---|---|---|
| Wiebe | a, m | 6.908, 2.0 | Heywood |
| Burn duration | C_chamber: pent-roof / wedge / hemi / canted | 1.00 / 1.25 / 1.45 / 1.32 | calibrate at M4 |
| Turbulence | C_turb (u′ multiplier on S_L) | 1.8–2.4 by chamber | calibrate at M4 |
| Woschni | C₁ (gas exchange / compression / combustion) | 6.18 / 2.28 / 2.28 (+C₂ term 3.24e-3) | Woschni 1967 |
| Knock | Douaud–Eyzat exponents | n_p = 1.7, τ scaling (ON/100)^3.4 | D-E 1978 |
| Friction | Chen–Flynn (A, B·p_max, C·c_m, D·c_m²) seeds | 0.35 bar, 0.005, 0.09, 9e-4 | calibrate at M2/M10 |
| Duct | end correction | 0.6·r unflanged, 0.85·r flanged | acoustics std |
| Junction | momentum correction vs branch angle | table 0°:1.0 → 90°:0.35 | Benson |
| CCV | σ_delay base / dilution slope | 1.2% / +0.8% per % residual over 8% | calibrate at M4 |
| Charge cooling | evap fraction before IVC: port / DI | 0.35 / 0.85 | literature range |

## A.7 Representative Geometry Envelopes (validator bounds per layout)

| Layout | Bore (mm) | Stroke (mm) | Deck height (mm) | Bore spacing (mm) | Bank angle | Displacement window |
|---|---|---|---|---|---|---|
| I6 | 79–96 | 75–100 | 210–260 | 91–108 | — | 2.0–4.2 L |
| V6 60° | 81–98 | 66–90 | 200–235 | 96–112 | 60° | 2.5–4.0 L |
| V6 90° | 89–103 | 76–95 | 205–240 | 102–115 | 90° | 3.3–4.5 L |
| Flat-6 | 84–102 | 66–82 | 190–225 | 100–118 | 180° | 2.5–4.0 L |
| V8 (both cranks) | 86–108 | 80–102 | 205–260 | 98–115 | 90° | 4.0–7.5 L |
| Flat-8 | 80–95 | 60–78 | 190–220 | 95–110 | 180° | 3.0–5.0 L |

---

*Return to [README](../README.md)*
