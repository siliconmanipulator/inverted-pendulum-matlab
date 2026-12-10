# Back-and-forth balancing

Run `pendulum_motion_lab` for interactive replay, or `pendulum_motion_lab(true)` to export the video in `outputs_motion`.

The reference video shows a PD-labelled cart changing direction while balancing. Its exact control law and parameters were not available; this model reproduces the requested qualitative behavior using explicit cart-position feedback, not a claimed copy of that video's controller.

Same ideal nonlinear cart–pendulum and initial state as the original example: M=1 kg, m=0.2 kg, L=0.5 m, theta=0.05 rad, x=v=omega=0. No friction, motor lag, limits, or contact physics.

## Two PD feedback pairs

The second case applies `u=Kp*theta+Kd*omega+Kx*x+Kv*v`. This is angle PD plus cart-position PD. With the current sign convention, positive gains on all four signals can stabilize the full linear plant; angle-only PD cannot regulate cart position.

The characteristic polynomial is:

    M*L*s^4 + (Kd-Kv*L)*s^3
    + (Kp-(M+m)*g-Kx*L)*s^2 + Kv*g*s + Kx*g

Coefficients are matched to the product `(s²+1.08s+1.44)(s²+7.2s+16)`, scaled by M*L. The slow pair is deliberately underdamped to show physically computed reversals before settling. Both cart displacement and pendulum angle evolve from the nonlinear equations; motion is not hand animated.

The third case adds `Ki*integral(x dt)`, Ki=0.05, to the same force law. This is position integral action, explicitly labelled in the UI, rather than an integral of angle. The corresponding fifth-order linear characteristic polynomial is checked for stable roots. There is no claim that adding the integral improves the transient.

Checks require the position-PD nonlinear cart to move in both directions, finish within 0.01 m of the target and below 0.01 m/s at 16 seconds, and finish within 0.1 degree of upright. Poles are checked before rendering. The no-control angle is unwrapped; the drawing uses sin/cos. Rail and wheel geometry are illustrative and non-colliding.
