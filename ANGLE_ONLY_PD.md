# Angle-only PD: balance without cart position regulation

## Model and controller

Cart mass M=1 kg, bob mass m=0.2 kg, massless rod L=0.5 m, g=9.81 m/s². Positive x, force u and upright-referenced tilt theta point right. Initial x=v=omega=0 and theta0=0.05 rad. No friction, actuator limits, motor lag or collision model is included.

The nonlinear plant used by ode45 is:

```math
(M+m)\ddot x+mL\cos\theta\ddot\theta-mL\sin\theta\dot\theta^2=u,
\qquad \ddot x\cos\theta+L\ddot\theta=g\sin\theta.
```

The small-angle equations used for design are:

```math
\ddot x=(u-mg\theta)/M,\qquad ML\ddot\theta=(M+m)g\theta-u.
```

The controller uses angle and angular velocity only:

```math
u=K_p\theta+K_d\dot\theta.
```

Substitution yields:

```math
ML\ddot\theta+K_d\dot\theta+[K_p-(M+m)g]\theta=0.
```

Matching to theta_dd+2*zeta*wn*theta_d+wn²*theta=0 gives Kp=(M+m)g+ML*wn² and Kd=2*zeta*wn*ML. Choosing zeta=1, wn=4 rad/s gives Kp=19.772 N/rad and Kd=4 N s/rad.

Thus theta_dd+8*theta_d+16*theta=0 and theta(t)=theta0*(1+4t)*exp(-4t). The angle poles are both -4. These are angle dynamics, not the complete system poles.

## Why the cart keeps moving

From the linear plant, x_dd+L*theta_dd=g*theta. Integrate once with v0=omega0=0:

```math
v(t)=g\int_0^t\theta(\tau)d\tau-L\dot\theta(t).
```

Writing a=4, integration gives:

```math
v(t)=\frac{g\theta_0}{a}[2-(at+2)e^{-at}]+L\theta_0a^2te^{-at},
```

```math
x(t)=\frac{g\theta_0}{a^2}[2at-3+(at+3)e^{-at}]+L\theta_0[1-(1+at)e^{-at}].
```

Therefore v(infinity)=2*g*theta0/a=0.24525 m/s. The asymptotic position is 0.24525*t-0.06696875 m, so it does not converge. At t=6 s the linear prediction is about 1.40453 m. The nonlinear simulation gives about 1.4064 m and 0.2456 m/s; the small discrepancy is expected from linearization.

For general stable angle-PD gains, zero initial velocities and initial angle theta0, integration of the closed-loop angle equation gives integral(theta dt)=Kd*theta0/[Kp-(M+m)g]. Hence the linear residual velocity is g*Kd*theta0/[Kp-(M+m)g]. This is specific to the stated initial conditions and frictionless model.

The full characteristic polynomial is s²*[ML*s²+Kd*s+Kp-(M+m)g]. The two zero poles correspond to unconstrained cart translation and drift. Angle stability does not imply full-state asymptotic stability. Some special initial conditions can leave zero residual velocity, but angle feedback alone does not guarantee a return to x=0.

## Run and read the demonstration

Run `pendulum_angle_only`, then click Play / Replay or drag the slider. Run `pendulum_angle_only(true)` to export the video. A fixed camera and yellow origin show actual cart displacement. The bottom graphs show angle convergence, displacement, and residual cart velocity. The dashed speed line is the linear 0.24525 m/s prediction. Forces remain available in the live readouts and saved data.

The nonlinear simulation uses ode45 with relative tolerance 1e-10 and absolute tolerance 1e-12. The 15 fps output grid is for visualization, not a digital control sample rate. Checks compare the independent linear ODE with the analytic angle formula, verify nonlinear angle convergence and nonzero displacement, and check residual speed within 0.001 m/s of the linear prediction.

The no-control rod can pass through the drawn rail because contact is not modeled. The rail is a visual position reference, not a physical travel constraint. This is an ideal model explaining the controller behavior, not a validated hardware model.
