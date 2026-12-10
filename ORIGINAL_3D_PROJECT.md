# Nonlinear Cart–Inverted Pendulum: 3D MATLAB Project

Run `pendulum_project` in MATLAB with this folder on the path. The simulation uses SI units and a black visual theme. The Replay button repeats the saved trajectory.

## Problem

Compare an uncontrolled cart–pendulum with angle PID stabilization from the same initial state: cart at rest, pendulum tilted 5 degrees from upright. Motion is planar; the objects and camera are three-dimensional. Camera follows the cart; use the position graph to judge displacement.

## Physical assumptions

The cart has mass 1 kg, bob 0.2 kg, and massless rod length 0.5 m. Gravity is 9.81 m/s² and cart viscous damping is 0.05 N s/m. Wheels are visual geometry. The ideal track is unbounded. Rendering is not a collision or multibody contact simulation.

## Model

Angle is measured clockwise from the upward vertical; positive force and cart displacement point right.

```math
\begin{bmatrix}M+m&mL\cos\theta\\\cos\theta&L\end{bmatrix}
\begin{bmatrix}\ddot x\\\ddot\theta\end{bmatrix}
=\begin{bmatrix}u-b\dot x+mL\sin\theta\dot\theta^2\\g\sin\theta\end{bmatrix}.
```

This nonlinear mass-matrix equation is solved inside `ode45` with relative tolerance 1e-8 and absolute tolerance 1e-10. Output spacing is 0.01 s; it is not a digital controller sample interval. The controller is continuous-time, with ideal angular-rate feedback.

## Controller

```math
u_{raw}=K_p\theta+K_d\dot\theta+K_i I,\quad \dot I=\theta,
\qquad u=\mathrm{clip}(u_{raw},-20,20).
```

Conditional integration freezes the integral when saturation and the error would push farther into saturation. Gains are Kp=30 N/rad, Kd=7 N s/rad, Ki=4 N/(rad s).

For the frictionless linear angle model, the PID characteristic polynomial is

```math
MLs^3+K_ds^2+[K_p-(M+m)g]s+K_i.
```

The Routh conditions are positive coefficients and `Kd*(Kp-(M+m)*g) > M*L*Ki`. These gains satisfy those conditions; nonlinear trajectories are then checked separately. Cart damping couples additional cart dynamics into the model.

## Outputs

- `outputs/simulation.mat`: parameters, time, states, forces.
- `outputs/comparison.mp4`: synchronized 3D comparison.
- `outputs/comparison.png`: final 3D scene and complete response curves.
- `outputs/force.png`: actuator force.

## Interpretation and limitations

Angle PID does not regulate cart position or guarantee that cart velocity becomes zero. A balanced pendulum may ride on a moving cart. This behavior is part of the demonstration. The experiment starts near upright; it does not implement swing-up. Force saturation is included, but sensor noise, motor electrical dynamics, rail collisions and derivative filtering are not yet modeled. Increasing initial tilt may cause failure.

## Development status

The first runnable milestone contains nonlinear open-loop/PID comparison, 3D rendering, replay, saved data and video. The broader planned academic package—interactive tuning, cascaded position control, disturbance sweeps, robustness tables, and a full experiment report—requires subsequent implementation and validation.
