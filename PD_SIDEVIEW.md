# Fixed-camera PD demonstration

Run `pendulum_pd_sideview` for an interactive black-background 2D side view. Click Play / Replay, or drag the time slider. Run `pendulum_pd_sideview(true)` to also export the animation.

This version follows the worked PD example: M=1 kg, m=0.2 kg, L=0.5 m, g=9.81 m/s², Kp=19.772, Kd=4, initial angle=0.05 rad, and all initial velocities zero. There is no friction, integral term, or force saturation. The full nonlinear plant is simulated; the linear analytic angle response is shown for comparison.

Both scenes use identical fixed axes. Yellow dashed line marks the initial cart center; a dotted rectangle marks its starting footprint. Ground ticks are fixed every 0.25 m. The colored line below the track measures displacement from the start. Rotating wheel spokes and live position/velocity readouts make motion visible. Force arrows below the cart use a scale of 0.22 m per newton.

The pendulum can swing below the ideal track in the uncontrolled case: rail/body collision is not modeled. Track ticks are position references, not physical obstacles.

The angle-only PD balances the pendulum but leaves residual cart velocity. This is the expected behavior of the example, not a position-regulating controller.

Outputs are in `outputs_2d`: start/finish images, MP4, and MATLAB data. Checks verify the linear numerical response against 0.05(1+4t)exp(-4t), nonlinear angle convergence, and nonzero cart displacement.
