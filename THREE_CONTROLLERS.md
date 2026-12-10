# No control, PD and PID

Run `pendulum_control_lab` for the interactive comparison; Play / Replay animates all three cases together and the slider selects time. Run `pendulum_control_lab(true)` to export the video.

This demo uses the original worked example: cart mass 1 kg, bob mass 0.2 kg, massless rod length 0.5 m, gravity 9.81 m/s². Every case starts at x=0, velocity=0, angle=0.05 rad and angular velocity=0. PID integral starts at zero. The plant uses the full nonlinear equations, without friction, rail limits, motor delay or collisions.

- No control: u=0.
- PD: u=19.772*theta + 4*omega.
- PID: u=19.772*theta + 4*omega + 1*integral(theta dt).

PID Ki=1 N/(rad s) is an illustrative addition to the same PD gains. Its ideal linear angle characteristic polynomial is 0.5*s³+4*s²+8*s+1. It satisfies the cubic Routh conditions. The integral can cause a small, slowly decaying angle undershoot, so PID need not settle faster than PD. Neither controller regulates cart position.

The first graph zooms into PD/PID angle response and includes the original linear PD formula. The no-control angle remains visible in its live readout and physical animation. The other graphs compare all three cases. Both scenes and traces use actual nonlinear state data. Wheels and rail geometry are visual only; a falling rod can pass through the ideal rail because contact is not modeled.

Validation checks the linear PD numerical response against the analytic formula, nonlinear PD final angle, PID final angle within 0.2 degrees at 6 seconds, and the linear PID Routh inequality. These checks do not establish hardware performance or imply that PID is better than PD.

Outputs: `outputs_comparison/pd_example.mat`, start/finish PNGs, and `three_controllers.mp4`.
