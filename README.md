# wip-mujoco-wbc

Planar wheeled inverted pendulum (WIP) from my master's thesis, simulated in MuJoCo, with the dynamics computed by Pinocchio (Python and C++), cross-checked against MuJoCo and hand-derived Lagrange equations, and balanced by a discrete-time LQR.

![LQR balance and push recovery](media/lqr_impulse.png)

[Video: LQR balance and 5 N·s push recovery](media/lqr_impulse.mp4)

## Model

One body (chassis) and one wheel (both wheels lumped) on flat ground. The motor applies a torque τ between body and wheel.

- MuJoCo / URDF coordinates: q = (x, θ, ψ), with x the wheel-axle position, θ the body pitch and ψ the wheel angle relative to the body (MuJoCo also has a vertical slide z so that the wheel can carry a normal contact force).
- Reduced coordinates under pure rolling: q_r = (φ, θ), with φ = ψ + θ the absolute wheel angle and x = rφ.

$$
q = T\,q_r, \qquad
T = \begin{bmatrix} r & 0 \\ 0 & 1 \\ 1 & -1 \end{bmatrix}, \qquad
M_r = T^\top M T, \quad h_r = T^\top h
$$

$$
M_r(q_r)\,\ddot q_r + h_r(q_r, \dot q_r) = S\,\tau, \qquad
S = \begin{bmatrix} 1 \\ -1 \end{bmatrix}
$$

$$
M_r = \begin{bmatrix}
(m_w + m_b)\,r^2 + I_w & m_b r l \cos\theta \\
m_b r l \cos\theta & m_b l^2 + I_b
\end{bmatrix}, \qquad
h_r = \begin{bmatrix}
-m_b r l \sin\theta\,\dot\theta^2 \\
-m_b g l \sin\theta
\end{bmatrix}
$$

| Symbol | Meaning | Value | Unit |
|---|---|---|---|
| r | wheel radius | 0.075 | m |
| m_b | body mass | 88.1 | kg |
| l | body CoM height above the wheel axle | 0.264 | m |
| I_b | body pitch inertia about its CoM | 1.364116 | kg·m² |
| m_w | wheel mass (two wheels lumped) | 2.42 | kg |
| I_w | wheel inertia about the axle | 1.046e-2 | kg·m² |
| g | gravity | 9.81 | m/s² |

The thesis value 7.504334 kg·m² is the pitch inertia about the wheel axle. Here it is converted to the CoM (I_b = 7.504334 − m_b l²), so that m_b l² + I_b gives back 7.504334 without counting the parallel-axis term twice.

## Verification

| Check | Result |
|---|---|
| M and h: Pinocchio vs MuJoCo (`mj_fullM`, `qfrc_bias`) | max error 3e-17 (M), 3e-14 (h) |
| M_r and h_r: Pinocchio (Python) vs Lagrange | max error 2e-15 (M_r), 1e-14 (h_r) |
| M_r and h_r: Pinocchio (C++, `crba`/`rnea`) vs Lagrange | max error < 1e-10, exit code 0 |
| Free fall (τ = 0, θ₀ = 0.02 rad) vs θ₀ cosh(λt) at t = 0.2 s | 0.29 % |
| A, B: analytic vs central finite differences | max error 2e-9 |
| Unstable pole of the open loop | λ = 11.764 s⁻¹ |

Test point for the dynamics: q_r = (0.4, 0.3), v_r = (1.0, −0.5).

## Control

- Linearization about the upright equilibrium, state x = (φ, φ̇, θ, θ̇).
- Zero-order hold with Ts = 2 ms (equal to the MuJoCo timestep, so the hold is exact).
- DLQR with Q = diag(1, 1, 100, 1), R = 0.1 → K = [−3.011, −4.423, −228.11, −36.00], spectral radius of A_d − B_d K = 0.99796.
- Control law τ = −K x, with τ limited to ±40 N·m by the actuator.
- Test: initial tilt θ₀ = 0.05 rad, recovered in about 1 s; push of 100 N for 0.05 s (5 N·s) on the body at t = 2 s, recovered with |θ| < 0.02 rad and τ ≈ 1.4 N·m.
- Wheel slip in the soft contact: about 1.5 mm offset in the first 50 ms, then constant.

## Run

Python (needs `mujoco`, `pin`, `matplotlib`, `imageio` and the `ccref` package from [control-core](https://github.com/francescolandolfo01-cmd/control-core) for ZOH and DLQR), from the repository root:

```bash
python3 scripts/compare.py      # Pinocchio vs MuJoCo vs Lagrange
python3 scripts/fall_test.py    # free fall vs linear solution
python3 scripts/linearize.py    # analytic vs finite-difference A, B
python3 scripts/lqr_sim.py      # DLQR balance, push, plot and video in media/
```

C++ check (needs Pinocchio, e.g. `sudo apt install ros-jazzy-pinocchio`), from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
cmake -S cpp -B build/cpp -DCMAKE_BUILD_TYPE=Release
cmake --build build/cpp
./build/cpp/wip_check
```

## Layout

```
models/   wip_planar.urdf (Pinocchio), wip_planar.xml (MuJoCo)
scripts/  Python checks, linearization and LQR simulation
cpp/      Pinocchio C++ check of the reduced dynamics
media/    plot and video of the LQR test
```
