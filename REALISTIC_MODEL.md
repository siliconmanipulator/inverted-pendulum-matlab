# Hardware-like demonstration

Run `pendulum_realistic` in MATLAB; click Play / Replay or drag the slider. Use `pendulum_realistic(true)` to export video. All values are illustrative, not identified from hardware.

Cart mass M=1 kg, tip mass m=0.2 kg, uniform rod mass mr=0.08 kg, length L=0.5 m. Define total translating mass A=M+m+mr, first moment h=mL+mrL/2, and pendulum inertia J=mL²+mrL²/3.

The coupled nonlinear equations are:

    A*xdd + h*cos(theta)*thetadd = F - friction + h*sin(theta)*omega²
    h*cos(theta)*xdd + J*thetadd = h*g*sin(theta) - cp*omega

Friction is `0.12*v + 0.06*tanh(v/0.02)` N, a smooth Coulomb approximation plus viscous drag, not a true sticking model. Pivot damping cp=0.003 N m s/rad.

Motor: `dF/dt = (clip(Kp*theta+Kd*omega,-8,8)-F)/0.025`. Thus force is limited to 8 N with a 25 ms first-order lag. Derivative feedback uses ideal angular velocity; there is no sensor noise or state estimation.

The baseline gains are computed from the frictionless instantaneous-motor linear model with natural frequency 4 rad/s and damping ratio 1. Let C=A*J/h-h; then Kp=A*g+16*C and Kd=8*C. Friction and motor lag are simulated afterward, so the ideal critically damped response is not guaranteed.

Red blocks mark a finite rail. The run terminates when the cart center reaches -0.31 m or +1.61 m, or when absolute tilt reaches 60 degrees. Playback holds the terminal scene and explicitly reports the reason. Graphs stop at the event. No collision, rebound or post-impact physics is claimed. This is a safety-stop model, not impact simulation.

The initial tilt is 5 degrees. The angle-only PD has no position loop: reaching the rail while nearly balanced is an expected limitation. The model includes finite rod inertia, motor dynamics, force limits and friction, but it is still a simplified simulation. Motor electrical dynamics, wheel inertia, backlash and flex are omitted.

Checks assert finite trajectories, motor force bounds and residuals of both coupled force balances below 1e-9. Data, snapshots and video are in outputs_realistic.
