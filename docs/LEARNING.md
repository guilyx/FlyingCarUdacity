# Learning notes: FlyingCarUdacity

Erwin's projects from Udacity's Flying Car Nanodegree (term 1): plan a path through a city of obstacles, fly a quadrotor with a cascaded controller, and estimate its state with an extended Kalman filter.
The simulator and the project skeletons come from Udacity (the C++ simulator was written by Fotokite). The code between the `BEGIN/END STUDENT CODE` markers is Erwin's.
After reading this you can explain the control cascade from position to motor thrusts, the EKF predict/update cycle, and grid A* with path pruning, and you will know three real bugs worth fixing.

## Concept map

```mermaid
flowchart LR
  subgraph Plan["Planning (Python)"]
    M["colliders.csv"] --> G["2.5D grid at flight altitude<br/>create_grid"]
    G --> A["A* + Euclidean heuristic"]
    A --> P["Collinearity pruning"]
  end
  subgraph Ctrl["Control (C++)"]
    LP["Lateral position PD + FF"] --> RP["Roll-pitch P"]
    AL["Altitude PID + FF"] --> RP
    RP --> BR["Body-rate P"]
    YW["Yaw P"] --> BR
    BR --> MX["Motor mixer"]
  end
  subgraph Est["Estimation (C++)"]
    IMU["IMU predict"] --> EKF["EKF state x, P"]
    GPS["GPS update"] --> EKF
    MAG["Mag update"] --> EKF
  end
  P -->|waypoints| LP
  EKF -->|"estPos, estVel, estAtt"| LP
```

- **Configuration-space grid**: obstacles inflated by a safety margin and sliced at the flight altitude, [`lib/planning_utils.py` L23-58](../lib/planning_utils.py#L23-L58).
- **A\* on the grid**: [`lib/planning_utils.py` L90-177](../lib/planning_utils.py#L90-L177). Heuristic at [L222](../lib/planning_utils.py#L222).
- **Path pruning** with a determinant collinearity test: [L180-219](../lib/planning_utils.py#L180-L219).
- **Other roadmaps**: medial axis, Voronoi and probabilistic roadmap in [`lib/`](../lib) and [`src/`](../src).
- **Cascaded controller**: `RunControl` chains altitude, lateral, roll-pitch, yaw, body-rate and the motor mixer, [`_QuadrotorEstimator/src/QuadControl.cpp` L301-319](../_QuadrotorEstimator/src/QuadControl.cpp#L301-L319). Gains: [`config/QuadControlParams.txt`](../_QuadrotorEstimator/config/QuadControlParams.txt).
- **EKF**: state `[x, y, z, vx, vy, vz, yaw]`, [`_QuadrotorEstimator/src/QuadEstimatorEKF.cpp`](../_QuadrotorEstimator/src/QuadEstimatorEKF.cpp). Noise: [`config/QuadEstimatorEKF.txt`](../_QuadrotorEstimator/config/QuadEstimatorEKF.txt).
- **Python controller** for the Unity simulator: [`lib/controller.py`](../lib/controller.py).

## The control cascade

```mermaid
flowchart LR
  T["Trajectory point<br/>pos, vel, acc FF"] --> L["LateralPositionControl<br/>kpPosXY, kpVelXY"]
  T --> Z["AltitudeControl<br/>kpPosZ, kpVelZ, KiPosZ"]
  L -->|"accel cmd"| R["RollPitchControl<br/>kpBank"]
  Z -->|"thrust"| R
  R -->|"p, q cmd"| B["BodyRateControl<br/>kpPQR"]
  Y["YawControl<br/>kpYaw"] -->|"r cmd"| B
  B -->|"moments"| M["GenerateMotorCommands"]
  Z -->|"thrust"| M
```

Outer loops are slow and inner loops fast. Each loop's output is the setpoint of the next one.

## Flashcards

<details>
<summary><b>Q:</b> Why cascade the controllers instead of one big controller from position to motors?</summary>

**A:** A quadrotor can only accelerate sideways by tilting, and it can only tilt by spinning its body.
So position error → desired acceleration → desired tilt → desired body rates → moments → motor thrusts, each loop with one simple gain set.
It works when every inner loop is clearly faster than the loop around it. The body-rate loop is the fastest (`kpPQR = 95, 95, 6` in the config).
</details>

<details>
<summary><b>Q:</b> What does feed-forward add, and where is it in this code?</summary>

**A:** The trajectory's own acceleration is added to the PD output, so the controller does not have to wait for an error before it accelerates.
Lateral: `accelCmd` starts from `accelCmdFF` and the PD terms are added to it. Altitude: `+ accelZCmd` inside `u_`.
Compare `config/traj/FigureEight.txt` with `FigureEightFF.txt`: same path, the second one carries the feed-forward terms.
</details>

<details>
<summary><b>Q:</b> How does <code>GenerateMotorCommands</code> turn thrust and moments into four motor forces?</summary>

**A:** It inverts the mixer of an X quad. With `l = L/√2` (arm projected on each axis): `A = Mx/l`, `B = My/l`, `C = −Mz/κ`, `D = F`, then each motor is ±A ±B ±C + D, over 4 ([L73-82](../_QuadrotorEstimator/src/QuadControl.cpp#L73-L82)).
Yaw comes from the drag torque difference between clockwise and counter-clockwise props, scaled by `κ` (drag/thrust ratio).
</details>

<details>
<summary><b>Q:</b> In <code>AltitudeControl</code>, why divide by <code>R(2,2)</code>?</summary>

**A:** `R(2,2)` is cos(roll)·cos(pitch), the share of thrust that points up when the body is tilted.
To get a given vertical acceleration while tilted you need more total thrust, hence `/ R(2,2)` ([L195](../_QuadrotorEstimator/src/QuadControl.cpp#L195)).
</details>

<details>
<summary><b>Q:</b> Two things in <code>AltitudeControl</code> look odd. What are they?</summary>

**A:** `u_` adds `+ velZ` (the measured vertical speed) next to the velocity term, and the result is clamped to `±maxAscentRate / dt`, a speed divided by a time step used as an acceleration limit ([L193-195](../_QuadrotorEstimator/src/QuadControl.cpp#L193-L195)).
The scenarios pass with the tuned gains, but neither term has a clear physical meaning. Open question: were they tuning workarounds?
</details>

<details>
<summary><b>Q:</b> Why does altitude get an integral term but lateral position doesn't?</summary>

**A:** In scenario 4 one quad is heavier than the controller thinks (`Mass = .8` for Quad1 in `04_Nonidealities.txt`, while the controller uses `Mass = 0.495`). A wrong mass gives a constant thrust error, so a PD controller settles off the target. `KiPosZ` removes that offset.
`integratedAltitudeError += errorPosZ * dt` is at [L191](../_QuadrotorEstimator/src/QuadControl.cpp#L191). Watch out for windup when the thrust saturates.
</details>

<details>
<summary><b>Q:</b> EKF in two lines: what happens in predict and in update?</summary>

**A:** **Predict:** push the state through the motion model with the IMU (`PredictState`), and grow the covariance `P ← G P Gᵀ + Q` with the Jacobian `G` ([L221-279](../_QuadrotorEstimator/src/QuadEstimatorEKF.cpp#L221-L279)).
**Update:** `K = P Hᵀ (H P Hᵀ + R)⁻¹`, `x ← x + K (z − h(x))`, `P ← (I − K H) P` ([L345-363](../_QuadrotorEstimator/src/QuadEstimatorEKF.cpp#L345-L363)).
</details>

<details>
<summary><b>Q:</b> Why "extended"? Where is the nonlinearity in this filter?</summary>

**A:** Velocity is predicted by rotating body-frame acceleration into the world frame, and that rotation depends on yaw, which is in the state.
The EKF linearises it: `gPrime(3..5, 6)` is ∂(velocity)/∂(yaw) = `RbgPrime · accel · dt`.
The GPS and magnetometer models are linear here (`H` picks states directly), so the update step is a plain Kalman update.
</details>

<details>
<summary><b>Q:</b> Spot the bug in <code>GetRbgPrime</code>.</summary>

**A:** Entry (0,1) is `-sinφ sinθ sinψ − cosθ cosψ` ([L210](../_QuadrotorEstimator/src/QuadEstimatorEKF.cpp#L210)). Differentiating the ZYX rotation matrix gives `−sinφ sinθ sinψ − cosφ cosψ`: roll, not pitch, in the second term.
Near hover both cosines are about 1, which is why the scenarios still pass. The comment in the skeleton suggests checking it with a numerical derivative.
</details>

<details>
<summary><b>Q:</b> Spot the bug in the Jacobian rows <code>gPrime(3..5, 6)</code>.</summary>

**A:** They use `accel.z − 9.81` ([L263-265](../_QuadrotorEstimator/src/QuadEstimatorEKF.cpp#L263-L265)). Gravity is subtracted in the **world** frame (`PredictState`), so it does not depend on yaw and has no place in ∂/∂yaw.
The correct term is `RbgPrime · accel`. Combined with the (0,1) bug, the covariance prediction is slightly off when the quad is tilted.
</details>

<details>
<summary><b>Q:</b> Why does the magnetometer update add or subtract 2π from <code>zFromX</code>?</summary>

**A:** Yaw wraps around. If the estimate is 179° and the magnetometer says −179°, the raw innovation is −358°. The filter would swing yaw the long way round.
Shifting the prediction by ±2π makes the innovation the short angle, 2° ([L323-335](../_QuadrotorEstimator/src/QuadEstimatorEKF.cpp#L323-L335)).
</details>

<details>
<summary><b>Q:</b> Roll and pitch are not in the EKF state. How are they estimated?</summary>

**A:** With a complementary filter in `UpdateFromIMU` ([L74-116](../_QuadrotorEstimator/src/QuadEstimatorEKF.cpp#L74-L116)): integrate the gyro (quaternion integration), then blend in the tilt seen by the accelerometer with weight `dt / (τ + dt)`, with `attitudeTau = 100`.
Gyro: smooth but drifts. Accelerometer: no drift but noisy. The blend keeps the good half of each.
</details>

<details>
<summary><b>Q:</b> Is this 3D planning? What would a receding-horizon planner add?</summary>

**A:** It is 2.5D. `create_grid` keeps every obstacle taller than the flight altitude plus margin, A* runs in 2D, and every waypoint gets the same `TARGET_ALTITUDE`.
The README lists receding horizon as "none": not implemented.
A receding-horizon planner would plan coarse and global first, then re-plan a short window around the vehicle at fine (3D voxel) resolution as it flies, absorbing new obstacles.
</details>

<details>
<summary><b>Q:</b> How does <code>prunePath</code> decide a waypoint can go?</summary>

**A:** Three points `(x, y, 1)` are collinear when the determinant of the 3×3 matrix they form is about 0 (`epsilon = 1e-5`).
If so, the middle point is dropped and the window stays in place ([L207-217](../lib/planning_utils.py#L207-L217)). This turns grid staircases into straight segments.
It edits the list it was given (`pruned_path = path` is an alias, not a copy).
</details>

<details>
<summary><b>Q:</b> <code>python src/grid_search.py</code> dies with <code>IndexError: index 921 is out of bounds for axis 0 with size 921</code>. Why?</summary>

**A:** In `valid_actions` the SOUTHWEST guard reads `x + 1 < n` instead of `x + 1 > n` ([L111](../lib/planning_utils.py#L111)).
So SOUTHWEST is dropped almost everywhere, and on the last row (`x == n`) the guard is false and `grid[x + 1, ...]` reads past the edge.
That is the traceback you get when running it on `data/colliders.csv` with numpy 1.18 (see "How this was checked" below).
</details>

<details>
<summary><b>Q:</b> Two more A* bugs: <code>visited = set(start)</code>, and marking visited on push. What do they do?</summary>

**A:** `set((25, 100))` is `{25, 100}`, two ints, not the start cell, so the start can be queued again ([L134](../lib/planning_utils.py#L134)).
Marking a node visited when it is first **pushed** freezes its first-found cost. A cheaper route found later is ignored, so the path can be suboptimal.
Textbook A*: keep the best `g` per node and close a node when it is **popped**.
</details>

<details>
<summary><b>Q:</b> Spot the typo in <code>lib/controller.py</code> that disables a safety clamp.</summary>

**A:** `thurst = 0.` ([L136](../lib/controller.py#L136)) assigns a new variable, so a negative thrust command is returned unclamped.
A linter (`flake8` F841, "assigned but never used") catches it.
</details>

<details>
<summary><b>Q:</b> Interview: what makes an A* heuristic admissible, and is the one here?</summary>

**A:** It must never overestimate the remaining cost. Then A* returns an optimal path (with the bookkeeping fixed).
Euclidean distance is admissible here: with straight steps of 1 and diagonal steps of √2, no path is shorter than the straight line.
Manhattan distance would **not** be admissible once diagonals are allowed.
</details>

<details>
<summary><b>Q:</b> Interview: how do you pick PD gains from a rise time and damping ratio?</summary>

**A:** For a double integrator (`ẍ = u`) with PD control, the closed loop is second order: `kp = ωₙ²`, `kd = 2ζωₙ`.
`better_pid_config` uses `ωₙ = 1 / (1.57 · t_rise)` ([L20-25](../lib/controller.py#L20-L25)).
Faster rise means a bigger `ωₙ`. ζ between 0.7 and 1 gives little or no overshoot.
</details>

## How this was checked

- Code and config read on `master`. No CI in this repo.
- `src/grid_search.py` was run with Python 3.8, numpy 1.18.5 and matplotlib 3.2.1 (newer numpy rejects `dtype='Float64'`). After about 13 s it fails with (paths trimmed):

  ```text
  File "lib/planning_utils.py", line 111, in valid_actions
      if x + 1 < n or y - 1 < 0 or grid[x + 1, y - 1] == 1:
  IndexError: index 921 is out of bounds for axis 0 with size 921
  ```

- The C++ simulator (GLUT window) and the Unity simulator were not run.

## Try it yourself

1. **Fix `valid_actions` and `visited`**, then make `grid_search.py` produce its plot.
   <details><summary>Hint</summary><code>x + 1 &gt; n</code>; <code>visited = {start}</code>. Better: keep a <code>g_cost</code> dict and skip a popped node whose cost is stale.</details>
2. **Check `GetRbgPrime` numerically**: compare it with `(R(ψ+h) − R(ψ−h)) / 2h` at a tilted attitude.
   <details><summary>Hint</summary>Use <code>h = 1e-4</code> and roll = 0.3, pitch = −0.2. Entry (0,1) will disagree until you swap <code>cosTheta</code> for <code>cosPhi</code>.</details>
3. **Clean up altitude control**: remove the `+ velZ` term, clamp the vertical **velocity** command to the ascent/descent rates, and retune scenario 4.
   <details><summary>Hint</summary>Velocity command = <code>kpPosZ · error + velZCmd</code>, constrained to <code>[−maxAscentRate, maxDescentRate]</code> (NED: up is negative), then a P loop on velocity.</details>
4. **Use the gap in pruning**: replace collinearity with a Bresenham line-of-sight check, so any two waypoints with free space between them get joined.
   <details><summary>Hint</summary>The <code>bresenham</code> package is already in <code>environment.yml</code>.</details>
5. **Receding horizon**: around the vehicle, build a small 3D voxel grid (say 40 m × 40 m × 10 m) and re-plan with 3D A* every few seconds toward the next global waypoint.
   <details><summary>Hint</summary>Voxelise <code>colliders.csv</code> boxes. Use 6 or 26 neighbours and a 3D Euclidean heuristic.</details>

## Go deeper

- P. Hart, N. Nilsson, B. Raphael, *A Formal Basis for the Heuristic Determination of Minimum Cost Paths*, IEEE Trans. SSC, 1968.
- S. LaValle, *Planning Algorithms*, Cambridge University Press, 2006, chapters 5 (sampling-based planning) and 6 (combinatorial planning). Free online.
- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005, chapter 3 (Kalman and extended Kalman filters).
- S. Tellex, A. Brown, S. Lupashin, *Estimation for Quadrotors*, 2018: the write-up behind this EKF project.
- R. Beard and T. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012, for cascaded autopilots.
- [Udacity Flying Car Nanodegree](https://www.udacity.com/course/flying-car-nanodegree--nd787), the course these projects come from.
