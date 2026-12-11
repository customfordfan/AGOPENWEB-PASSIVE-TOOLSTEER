# Predictive Passive Implement Steering: Plan of Action

Based on *Predictive passive implement steering: plan of action* (Dec 6, 2026).

## Goal and Scope

Steer the tractor so the implement's working point stays on the target path, for any implement and everywhere AutoSteer steers, by looking at the path and the ground ahead and learning the machine on the job.

### Proposed Targets

| Where | Measure | Target |
|---|---|---|
| Simulator, 8° side hill, straight, 12 mph | Working-point error, 95th percentile | 5 cm or less |
| Simulator, terrace curve R 40 m, 8° side hill, 4% downhill, 12 mph | Working-point error, 95th percentile | 10 cm or less |
| Simulator, same curve | Worst error at curve entry and exit | 15 cm or less |
| Simulator, U-turn | Working point off the planned turn | 20 cm or less |
| Field, planting | Guess row to the previous pass | Within 2 in most of the time |
| Field | Tractor distance off its line | Never more than the set limit |

---

## Requirements

### Machines and Sensors
- **Any implement:** mounted rear 3-point or front (no joint), drawbar or semi-mounted (one joint), tow-between tank (two joints).
- **Receiver:** Required on implement for any implement with a joint. Mounted implements do not need one (working point from tractor pose + hitch measurements; if fitted, it is used).
- **Tractor:** RTK and roll correction (dual antenna or IMU) required.
- **Implement roll correction:** Strongly advised. Without a sensor, tractor's roll at the spot the implement is on is borrowed from a 50 m tractor track buffer; operator is warned of accuracy cost.
- **Receiver rate:** Any rate (10, 20, 50 Hz or more), timed by receivers' own inter-fix delta time $dt$.
- **Optional inputs:** Implement roll, pitch, yaw rate, wheel angle sensor, terrain map used automatically when present and healthy.

### Paths
- Works everywhere AutoSteer steers.
- AB lines, curves, recorded paths target the guidance line itself. Contour follows previous pass.

### Learning and Data
- Works out of the box on an undriven field from physics alone.
- Learns during work, kept per vehicle and tool pair (persisted per unique tractor + implement combination, so swapping tools or tractors never contaminates learned steering or slip characteristics).
- Tractor steering misses are never learned as implement slip.
- Learned model is bounded; falls back to physics where unsure.
- Elevation logged from tractor receiver only at ground level using roll and pitch.

### Safety
- Never cover up hardware failure. Lost implement fix (> 0.3 s), lost roll, or runaway error disengages AutoSteer with reason.
- Never falls back to Pure Pursuit / plain line guidance when implement steering fails.
- Existing boundary, obstacle, and fence guards remain active.

---

## Mathematical Model

### Kinematic Motion at Speed $v$ (Cariou et al. 2010)

$$\dot\theta = \eta \frac{v \tan\delta}{L}$$

$$\dot\psi = \frac{v_h}{b} \sin(\theta_h - \psi - \beta_I)$$

- $v_h, \theta_h$: velocity magnitude and direction of the hitch pin.
- $b$: pin-to-implement-axle length.
- $\eta$: steering slip ratio ($\eta = \frac{r_{measured}}{v \tan\delta_{measured} / L}$).
- $\beta_I$: implement sideslip angle.
- $\beta_R$: tractor rear axle sideslip angle.

### Slip from Physics

$$\beta_I \approx k_g \sin\gamma_{cross} + k_c v^2 \kappa + k_p \sin\gamma_{grade} \sin\gamma_{cross} + b_I$$

- $\gamma_{cross}$: cross slope angle (falling left or right).
- $\gamma_{grade}$: longitudinal grade angle (uphill / downhill).
- $\kappa$: path/turn curvature ($1/R$).
- $v$: ground speed.
- $b_I$: hidden soil bias / draft asymmetry.
- $\beta_R$ takes the identical form with tractor-specific coefficients ($k_{g,R}, k_{c,R}, k_{p,R}, b_R$).

---

## Build Phases

| # | Phase | Builds | Gate |
|---|---|---|---|
| **1** | **Clear the ground** *(Done)* | Remove move-the-line option; ground-level elevation logging with roll and pitch. | Tests pass; no trace of move-the-line; simulated side-hill elevation lands under wheels within 2 cm. |
| **2** | **Simulator that slides** *(Done)* | Every implement type sliding (tire and opener side force, gravity, downhill push, loose ground, hidden soil bias); receivers at 10, 20, 50 Hz; with and without implement roll; SW Iowa terrace field; 100x real-time standalone loop. | Simulated slip resembles recorded implement GPS logs and Cariou et al. (2010) dynamics; 45 unit/scenario tests pass; speed multiplier >= 100x. |
| **3** | **Ground ahead** *(Done)* | Terrain surface, tractor-track memory, live map check, borrowed roll. | Map slope within 1° of IMU on 90% of mapped field; borrowed-roll error matches simulator. |
| **4** | **Estimator** *(Next)* | Kalman filter, joint angles from receivers, steering slip. | Implement 1 s ahead within 3 cm on straights; $\eta$ within 5% in sand. |
| **5** | **MPC on lines** | Solver, cost, Pure Pursuit model, curvature and tractor-track preview. | Under 2 ms per solve; beats tractor-only guidance on implement error in every scenario and fix rate. |
| **6** | **Map preview & healing** | Map slopes in the prediction; auto-update/heal terrain grid when divergence is detected so future passes and field operations use the latest ground profile. | Beats Phase 5 on terraces; no worse with wrong map; newly cut terraces or ditches auto-update on subsequent passes. |
| **7** | **Learning on the job** | Online linear model, trust gate, scoring; persisted per unique tractor-implement pairing profile. | Closes most of gap to hidden truth in one simulated field; badly steering tractor leaves implement model unchanged; swapping rigs loads matching profile cleanly. |
| **8** | **Integration on lines** | Supervisor, every stop, setting, screen, full rig with real GPS cycle and implement port. | All simulator targets met; every stop triggered in a test. |
| **9** | **Everywhere else** | U-turns, way onto a pass, S beside fence, recorded paths, contour. | Turn targets met; existing guards still fire. |
| **10** | **Field trials** | Flat, side hill at 5 mph, planting speed, then turns and contour. | Matches simulator; no stop without a clear reason. |
| **11** | **Stronger learning** | Background sparse Gaussian process candidate. | Used only where it out-scores linear model. |
