# Cart-mounted inverted pendulum in MATLAB

## Problem

Balance a cart-mounted inverted pendulum that starts slightly tilted from upright. Compare **no control** with **angle-only PD control**, and observe both pendulum angle and cart motion.

The model uses a 1 kg cart, a 0.2 kg point mass and a 0.5 m massless rigid rod. Gravity is 9.81 m/s². The cart starts at rest at x = 0; the initial tilt is 0.05 rad (2.86°). The track and pivot are frictionless.

## MATLAB simulation video

![Animated preview: no control versus angle-only PD](outputs_angle_only/preview.gif)

[Watch or download the full MATLAB simulation (MP4)](outputs_angle_only/angle_only_pd.mp4)

The camera stays fixed. Ground markings show cart displacement. With PD, the angle settles while the cart keeps moving; angle feedback alone does not stop it at its starting position.

## Free-body diagram

![Cart and pendulum free-body diagrams](cart_pendulum_fbd.png)

The middle panel isolates the rod and bob together. H and V act at the pin P; mg acts at the bob. The cart receives the opposite reactions at P. Its weight Mg acts at C, and N1 and N2 support the wheels. Arrows define signed force directions.

Because the rod is massless, it transmits the pin force to the bob. In the ground-fixed frame:

Equation (1)

```math
u-H=M\ddot x.
```

For the bob:

```math
H=m\ddot x_b,\qquad V-mg=m\ddot y_b.
```

The force transmitted by the massless rod acts along it:

```math
H\cos\theta=V\sin\theta.
```

[Download the vector FBD](cart_pendulum_fbd.pdf). For the point-mass model and geometry, see [Green, sections 2 and 3](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html); symbols follow this project.

## Solution

Rightward cart motion, rightward force and clockwise tilt from the upward vertical are positive. Dots denote time derivatives. The derivation below uses radians and a small motion near upright.

### 1. A simple model for small angles

The following approximations apply near upright, when the angle and angular velocity are small. Angles must be in radians:

```math
\sin\theta\approx\theta,\qquad\cos\theta\approx1.
```

#### Horizontal acceleration of the bob

The bob's horizontal position is

```math
x_b=x+L\sin\theta\approx x+L\theta.
```

Differentiate twice:

```math
\ddot x_b\approx\ddot x+L\ddot\theta.
```

Horizontal force balance gives

Equation (2)

```math
H=m(\ddot x+L\ddot\theta).
```

#### Relating the rod force to the angle

For a small motion near upright, the vertical acceleration is negligible to first order. The upward rod-force component therefore approximately balances gravity:

```math
V\approx mg.
```

The rod force acts along the rod. Its horizontal and vertical components satisfy

```math
\frac HV=\tan\theta\approx\theta.
```

Therefore, in the linear model,

Equation (3)

```math
H=mg\theta.
```

This relation is a small-angle approximation, not an exact equation for a falling pendulum at a large angle.

### 2. Deriving the cart and pendulum equations

Substitute equation (3) into the cart equation (1):

```math
u-mg\theta=M\ddot x.
```

Hence,

Equation (4)

```math
\boxed{\ddot x=\frac{u-mg\theta}{M}}.
```

Now equate the two expressions for $H$ from equations (2) and (3):

```math
m(\ddot x+L\ddot\theta)=mg\theta.
```

Cancel $m$ and rearrange:

```math
L\ddot\theta=g\theta-\ddot x.
```

Insert equation (4):

```math
L\ddot\theta=g\theta-\frac{u-mg\theta}{M}.
```

Multiply by $M$:

```math
ML\ddot\theta=Mg\theta-u+mg\theta.
```

Combining the gravity terms gives

Equation (5)

```math
\boxed{ML\ddot\theta=(M+m)g\theta-u}.
```

The gravity term increases a positive tilt. A positive cart force contributes angular acceleration in the opposite direction.

Without control, $u=0$, so a positive tilt produces positive angular acceleration. The pendulum moves further away from upright.

### 3. Adding the PD controller

The control law is

```math
\boxed{u=K_p\theta+K_d\dot\theta}.
```

$K_p\theta$ responds to how far the pendulum has tilted. $K_d\dot\theta$ responds to how quickly it is rotating and provides damping when the gain is chosen correctly.

For the same positive angle:

- If the pendulum is falling further right, $\dot\theta>0$, the D term increases the rightward force.
- If it is returning toward upright, $\dot\theta<0$, the D term reduces that force.

Substitute the controller into equation (5):

```math
ML\ddot\theta=(M+m)g\theta-K_p\theta-K_d\dot\theta.
```

Move the terms to the left:

Equation (6)

```math
\boxed{ML\ddot\theta+K_d\dot\theta+
[K_p-(M+m)g]\theta=0}.
```

For the linear angle model to settle, we need

```math
K_p>(M+m)g,\qquad K_d>0.
```

### 4. Choosing the gains

A standard equation for a damped response is

```math
\ddot\theta+2\zeta\omega_n\dot\theta+\omega_n^2\theta=0.
```

$\omega_n$ sets the nominal response speed. $\zeta$ controls damping. We choose $\zeta=1$ for a critically damped angle response.

Divide equation (6) by $ML$ and match its coefficients with this standard equation:

```math
\boxed{K_p=(M+m)g+ML\omega_n^2},
```

```math
\boxed{K_d=2\zeta\omega_nML}.
```

Use the example values

```math
M=1\ \mathrm{kg},\quad m=0.2\ \mathrm{kg},\quad
L=0.5\ \mathrm m,\quad g=9.81\ \mathrm{m/s^2}.
```

Choose $\omega_n=4\ \mathrm{rad/s}$ and $\zeta=1$. Then

```math
K_p=1.2(9.81)+0.5(4^2)=19.772\ \mathrm{N/rad},
```

```math
K_d=2(1)(4)(0.5)=4\ \mathrm{N\,s/rad}.
```

The resulting controller is

```math
\boxed{u=19.772\theta+4\dot\theta}.
```

### 5. A numerical example

Suppose the pendulum starts at

```math
\theta(0)=0.05\ \mathrm{rad}\approx2.86^\circ,
\qquad\dot\theta(0)=0.
```

The cart also starts at rest at $x=0$.

The initial force is

```math
u(0)=19.772(0.05)+4(0)=0.9886\ \mathrm N.
```

The linear angle equation predicts

```math
\ddot\theta(0)
=\frac{11.772(0.05)-0.9886}{0.5}
=-0.8\ \mathrm{rad/s^2}.
```

The angular acceleration points toward upright. The cart initially accelerates to the right:

```math
\ddot x(0)=\frac{0.9886-0.2(9.81)(0.05)}1
=0.8905\ \mathrm{m/s^2}.
```

With these gains, equation (6) becomes

```math
\ddot\theta+8\dot\theta+16\theta=0.
```

For the stated initial conditions, the solution is

```math
\boxed{\theta(t)=0.05(1+4t)e^{-4t}}.
```

The exponential term decreases with time, bringing the angle toward zero.

| Time | Predicted angle |
|---|---:|
| 0 s | $2.86^\circ$ |
| 0.5 s | $1.16^\circ$ |
| 1 s | $0.262^\circ$ |
| 2 s | $0.00865^\circ$ |

These values come from the small-angle model.

### 6. Why the cart keeps moving

When the pendulum settles,

```math
\theta\to0,\qquad\dot\theta\to0,
```

so the PD command approaches zero. Equation (4) then gives $\ddot x\to0$.

Zero acceleration allows a constant velocity. The controller has already accelerated the cart, and there is no friction or cart-velocity feedback to stop it.

The remaining velocity follows from

```math
\ddot x+L\ddot\theta=g\theta.
```

Integrating once, with both initial velocities zero, gives

```math
\dot x(t)=g\int_0^t\theta(\tau)\,d\tau-L\dot\theta(t).
```

At long times, $\dot\theta\to0$. Integrating the angle response gives

```math
\int_0^\infty0.05(1+4t)e^{-4t}\,dt=0.025\ \mathrm{rad\,s}.
```

Therefore,

```math
\boxed{\dot x(\infty)=9.81(0.025)=0.24525\ \mathrm{m/s}}.
```

The pendulum becomes upright while the cart continues at about 24.5 cm/s. Other gains or initial conditions can produce direction changes, but angle-only PD does not guarantee a return to the starting position.


## Run in MATLAB

Open this repository folder in MATLAB and run:

```matlab
pendulum_angle_only
```

Use **Play / Replay** or the time slider. To regenerate the MP4:

```matlab
pendulum_angle_only(true)
```

The code solves the full nonlinear equations using `ode45`, while the gains above come from their small-angle approximation. The angle-only demo uses base MATLAB and was run with MATLAB R2025b.

At 6 s, the nonlinear simulation gives an angle close to zero, cart position **1.4064 m**, and cart speed **0.2456 m/s**. The small-angle prediction is **0.24525 m/s**.

## Project files

| File | Purpose |
|---|---|
| [ANGLE_ONLY_PD_SIMPLE.md](ANGLE_ONLY_PD_SIMPLE.md) | FBD derivation and numerical example |
| [ANGLE_ONLY_PD_COMPLETE.md](ANGLE_ONLY_PD_COMPLETE.md) | Full derivation and standalone MATLAB example |
| [pendulum_angle_only.m](pendulum_angle_only.m) | Main no-control versus angle-only PD simulation |
| [cart_pendulum_fbd.m](cart_pendulum_fbd.m) | Rebuild the FBD PNG and vector PDF |
| [pendulum_motion_lab.m](pendulum_motion_lab.m) | No control, angle-and-position PD, and added position integral feedback |
| [MOTION_DEMO.md](MOTION_DEMO.md) | Notes for the back-and-forth cart demonstration |
| [pendulum_control_lab.m](pendulum_control_lab.m) | No control, angle PD and angle PID comparison |
| [THREE_CONTROLLERS.md](THREE_CONTROLLERS.md) | Notes for the three-controller comparison |
| [pendulum_realistic.m](pendulum_realistic.m) | Rod mass, friction, motor lag and finite travel demonstration |
| [REALISTIC_MODEL.md](REALISTIC_MODEL.md) | Assumptions for that model |
| [pendulum_pd_sideview.m](pendulum_pd_sideview.m) | Earlier 2D PD demonstration |
| [pendulum_project.m](pendulum_project.m) | Original 3D PID demonstration |
| [ORIGINAL_3D_PROJECT.md](ORIGINAL_3D_PROJECT.md) | Original 3D model parameters and instructions |

Each demonstration writes to its own `outputs*` directory. Included videos, plots and MAT files are saved simulation results. The different demonstrations use different controller laws; the derivation on this page applies to `pendulum_angle_only.m`.
