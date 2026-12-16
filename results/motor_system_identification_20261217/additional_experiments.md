# Additional Experiments Assessment (`TASK 9`)

## 1. What Existing Datasets A & B Already Identify Cleanly

With `T1 + T2` (and validated on `SR_1000..SR_5`, `T3`, `T4`), the Hybrid Powered/Coast model (`M3`) achieves:
- **Independent validation (`T2`):** `NRMSE = 0.518%` (Left) and `0.497%` (Right), steady-state error `0.33%` / `0.31%`, time-to-8000-PPS error `+2 ms` / `+1 ms`.
- **External Slew Sweep (`SR_1000..SR_5`):** `NRMSE = 0.51% – 0.94%` across all 6 slew levels.
- **High-confidence parameters (`CI95 < 1%`):** $a, b, p, q, K_e, k_V, k_A$.

## 2. Remaining Physical Uncertainties & Whether New Tests Are Required

| Gap / Parameter | Cause in Current Data | Needed? | Recommended Test (if refining) |
|---|---|---|---|
| **Powered Coulomb $c$ & Feedforward $k_S$** | Unconstrained fit gives $c=0 \pm 15.4\text{ rad/s}^2$ ($\kappa(J)\approx 10546$) because `T1/T2` only excite one voltage level (`1000‰`); `T1/T2` Coast gives $q \approx 156\text{ rad/s}^2 \Rightarrow k_S \approx 0.224\text{ V}$. | **Optional (Recommended before precision low-speed control)** | **Test A (Steady-State Voltage Sweep: 50–1000‰)** & **Test E (Low-speed ramp)** to measure exact breakaway/deadzone & $c_{powered}$ without collinearity. |
| **Coast $(p, q)$ collinearity ($\rho = -0.993$)** | In `T1/T2`, 600 ms Coast stops at `~35 rad/s` before reaching `0`. | **Optional** | **Test C (Multi-speed coast-down: 2000, 4000, 6000, 8000 PPS, 1.5–2.0 s)** until full stop (`ω = 0`). |
| **Armature inductance $L$** | $\tau_e = L/R \ll T_s = 1\text{ ms}$ and no current sensor. | **Not recommended at 1 kHz** | Cannot be reliably identified without MHz-class current/terminal probing. |
| **On-floor load & gearbox efficiency $\eta$** | All runs had **wheels lifted off the floor** ($J_w$ has no robot translational inertia $M r^2/2$). | **Required in Phase 2** | **On-floor straight/loaded runs** (existing `1 Box Forward` / `MTEST` with chassis on maze floor) to identify effective on-floor inertia $J_{eff}$ and rolling friction. |
