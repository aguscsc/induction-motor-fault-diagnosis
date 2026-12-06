# Induction Motor Fault Diagnosis

**Early detection of stator inter-turn short circuits in squirrel-cage induction motors, using model-based residuals from current and voltage measurements alone.**

Undergraduate thesis project (*Memoria de Título*), Department of Electrical Engineering, Universidad de Concepción, Chile.

> **Status: in progress.** Modelling, observer design and simulation results are done and documented. Next comes noise and sensitivity studies, then experimental validation on a 1.1 kW test bench.

---

## The problem

Stator winding failures account for a large share of induction motor breakdowns, and many of them start as an **inter-turn short circuit (ITSC)**. Insulation between a few adjacent turns breaks down, a circulating current flows through the shorted loop, and the local heating spreads the damage until it becomes a phase-to-phase or phase-to-ground fault.

At the incipient stage the motor keeps running normally, so the fault goes unnoticed. If it can be caught then, maintenance can be planned instead of reacting to an unplanned stop of the whole production line.

The aim is a detector that is:

- **Non-invasive:** only stator voltages and currents, which drives and switchboards already measure. No encoder, search coils or torque sensor.
- **Online:** it runs continuously while the machine operates.
- **Robust:** it is not fooled by load changes, supply unbalance or the machine's own built-in asymmetry.

## Approach

Run a **model of the healthy machine** in parallel with the real one, feed it the same measured voltages, and compare its predicted stator current with the measured current. A healthy machine follows the model, so the residual stays near zero. A fault breaks the model and leaves a persistent signature in the residual.

```
          v_s (measured)                        i_s (measured)
   ───────────┬──────────────► [ real motor ] ─────────┬──────────►
              │                                        │
              │                                        ▼ (+)
              └──► [ healthy-machine observer ] ──► Σ ──► residual r = i_s − î_s
                         ▲                     (−)    │
                         └──── correction L·r ────────┘
```

### 1. Faulty machine model

The ITSC model of Tallam et al. (2002) is used in the αβ formulation of Şahin et al. (2020). It is then rewritten in terms of an *effective stator current* $\tilde{\mathbf{i}}_s = \mathbf{i}_s - \mathbf{e}_f i_f$. With this change of variable the faulty machine looks like a healthy machine plus one extra fault-current state:

$$
\dot{\tilde{\mathbf{x}}} = (\mathbf{A}_0 + \omega_r \mathbf{A}_1)\,\tilde{\mathbf{x}} + \mathbf{B}\,\mathbf{v}_s,
\qquad
\mathbf{i}_s = \mathbf{C}\,\tilde{\mathbf{x}} + \mathbf{e}_f\, i_f,
\qquad
\tilde{\mathbf{x}} = [\,\tilde i_{s\alpha}\;\tilde i_{s\beta}\;\psi_{r\alpha}\;\psi_{r\beta}\,]^T
$$

The fault severity is set by $\mu$, the fraction of shorted turns, and $R_f$, the fault resistance.

### 2. Validation against Simscape

The custom model was checked against MathWorks' *Induction Machine Squirrel Cage* block (Simscape Electrical) through start-up and a full-load step at t = 0.6 s. RMS errors were:

| Signal | RMS error | Signal scale |
|---|---|---|
| Phase current $i_{sa}$ | 2.0 × 10⁻³ A | ~3.5 A steady state, ~17 A at start-up |
| Rotor speed | 1.2 × 10⁻³ rpm | ~1430–1500 rpm |
| Torque $T_e$ | < 5 × 10⁻⁵ N·m | ~7.3 N·m rated |

<p align="center">
  <img src="simulations/MATLAB/induction_machine/results/validation_ia.png" width="70%" alt="Phase current: custom model (top), Simscape (middle) and their difference (bottom)">
</p>

### 3. Luenberger observer (speed measured)

This is a state observer built on the healthy model. Its gain is scheduled on speed, $\mathbf{L}(\omega_r) = \mathbf{L}_0 + \omega_r \mathbf{L}_1$, so the observer poles stay a fixed multiple of the plant poles at every speed. Because the gain is affine in speed, nothing has to be recomputed online. A PBH / rank test shows the system is observable for every $\omega_r$.

With **μ = 5 %, R_f = 1 Ω**, the residual jumps from numerical noise (~10⁻¹⁴ A) to a clear ~0.15 A oscillation at the supply frequency. The load step at t = 0.6 s barely changes it.

<table>
  <tr>
    <td align="center"><img src="simulations/MATLAB/induction_machine/results/healthy_luenberger_residual_wide.png" alt="Healthy machine residual, flat at zero"><br><sub>Healthy machine (μ = 0)</sub></td>
    <td align="center"><img src="simulations/MATLAB/induction_machine/results/fault5_luenberger_residual_wide.png" alt="Faulty machine residual, sustained oscillation"><br><sub>ITSC fault (μ = 5 %, R<sub>f</sub> = 1 Ω)</sub></td>
  </tr>
</table>

### 4. Adaptive observer (no speed sensor)

Measuring speed needs an encoder or resolver, which defeats the non-invasive goal. So the speed is **estimated inside the observer**, following the adaptive scheme of Kubota et al. (1993). A Lyapunov argument gives a PI adaptation law driven by the cross product of the current error and the estimated rotor flux:

$$
\hat\omega_r = K_p\,\varepsilon_\omega + K_i \int_0^t \varepsilon_\omega\,d\tau,
\qquad
\varepsilon_\omega = e_{i\alpha}\hat\psi_{r\beta} - e_{i\beta}\hat\psi_{r\alpha}
$$

The fault is still clearly visible. The healthy residual now shows short transients at start-up and at the load step, while the speed estimate converges, and then settles back to zero.

<table>
  <tr>
    <td align="center"><img src="simulations/MATLAB/induction_machine/results/healthy_adaptive_residual_abc.png" alt="Adaptive observer residual for the healthy machine, transients that decay to zero"><br><sub>Healthy: transients only</sub></td>
    <td align="center"><img src="simulations/MATLAB/induction_machine/results/fault5_adaptive_residual_ab.png" alt="Adaptive observer residual with fault, sustained oscillation"><br><sub>ITSC fault (μ = 5 %): persistent signature</sub></td>
  </tr>
</table>

## Findings so far, and what's still open

The results are encouraging, but the following points are still open:

- **Transients vs. faults.** The raw residual is not a decision variable on its own. It needs a windowed feature, such as the energy or fundamental amplitude of the residual, plus a threshold that tells start-up and load transients apart from a persistent fault.
- **The speed estimator absorbs part of the fault.** The residual is smaller in the adaptive scheme, because some of the fault signature leaks into $\hat\omega_r$. That leaked signal could become a second detection channel.
- **Incipient severity.** μ = 5 % with R_f = 1 Ω is an already-developed fault. A sweep over μ and R_f is needed to find the real detection limit.
- **Parameter sensitivity.** $R_s$ and $R_r$ drift with temperature and $L_m$ changes with saturation. All of these produce residuals even in a healthy machine, which is the classic weak point of model-based methods.
- **Real-world measurements.** Sensor noise, offsets, quantisation, sampling delay and inverter harmonics are not modelled yet. A steady-state Kalman gain, scheduled on speed and built from the sensor noise statistics, is already implemented in `motor.m` as the next step.

## Roadmap

- [x] ITSC fault model in αβ, implemented in Simulink
- [x] Validation against the Simscape Electrical reference model
- [x] Luenberger observer with speed-scheduled gain, plus observability analysis
- [x] Speed-sensorless adaptive observer
- [ ] Kalman-gain observer with injected sensor noise
- [ ] Residual features, a decision threshold and a severity sweep (μ, R_f)
- [ ] Comparison with negative-sequence and spectral (MCSA) baselines
- [ ] Parameter identification of the lab motor (no-load, locked-rotor and DC tests)
- [ ] Experimental validation on the 1.1 kW bench at the Motion Control Laboratory (LCM), UdeC

## Repository layout

```
├── docs/
│   └── thesis_progress_report_itsc_detection.pdf   full report (Spanish), with derivations and references
├── simulations/
│   ├── MATLAB/
│   │   ├── induction_machine/        main work
│   │   │   ├── motor.m               parameters, state-space matrices, observer and Kalman gains
│   │   │   ├── healthy_machine.slx   healthy machine, Simscape validation, Luenberger observer
│   │   │   ├── faulty_machine.slx    ITSC fault model + Luenberger observer
│   │   │   ├── faulty_machine_adaptive.slx   ITSC fault + speed-sensorless adaptive observer
│   │   │   └── results/              exported plots
│   │   └── demo/                     warm-up: Luenberger observer on a small DC motor
│   └── python/
│       └── broken_bar_sim.py         interactive visualisation of forward and backward rotating fields
├── diagrams/                         draw.io sources
└── pics/
```

## Running the simulations

Requirements: MATLAB and Simulink. Simscape Electrical is needed only for the validation comparison. The Control System Toolbox provides `lqe`, which computes the Kalman gain.

1. Open `simulations/MATLAB/induction_machine/` in MATLAB.
2. Open one of the `.slx` models. Each one runs `motor.m` automatically through its `InitFcn` callback.
3. To change the scenario, edit `motor.m`:
   - `mu`, `Rf`: fault severity (`mu = 0` is a healthy machine)
   - `k_abc`, `phi_abc`: supply unbalance
   - `t_load`, `TL_pu`: load step
   - `obs_gain`: `'poles'` (pole scaling) or `'kalman'`
4. Run the model and read the residuals off the scopes.

> The machine parameters in `motor.m` are representative values for a 1.1 kW, 4-pole, 380 V motor. They will be replaced with values identified on the lab machine.

The Python visualisation:

```bash
pip install -r simulations/python/requirements.txt
python simulations/python/broken_bar_sim.py
```

## Key references

1. R. M. Tallam, T. G. Habetler, R. G. Harley, "Transient model for induction machines with stator winding turn faults," *IEEE Trans. Ind. Appl.*, 38(3), 2002.
2. İ. Şahin, G. H. Bayazıt, O. Keysan, "A Simulink model for the induction machine with an inter-turn short circuit fault," *ICEM*, 2020.
3. C. H. De Angelo et al., "Online model-based stator-fault detection and identification in induction motors," *IEEE Trans. Ind. Electron.*, 56(11), 2009.
4. H. Kubota, K. Matsuse, T. Nakano, "DSP-based speed adaptive flux observer of induction motor," *IEEE Trans. Ind. Appl.*, 29(2), 1993.
5. R. Isermann, "Model-based fault-detection and diagnosis: status and applications," *Annual Reviews in Control*, 29(1), 2005.

The full reference list is in the [report](docs/thesis_progress_report_itsc_detection.pdf).

## Author

**Agustín Torres Bobadilla**, Electronics Engineering, Universidad de Concepción.
Supervisor: Prof. Carlos Madariaga.

Licensed under the [Apache License 2.0](LICENSE).
