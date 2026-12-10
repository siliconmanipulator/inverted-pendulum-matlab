# Angle-only PD control of an inverted pendulum

## 1. Problem

A pendulum stands upright on a moving cart. If it leans slightly to the right, we move the cart to help bring it upright again.

The controller uses the angle and angular velocity:

```math
u=K_p\theta+K_d\dot\theta.
```

The aim is to make the pendulum angle and angular velocity approach zero. Cart position and velocity are recorded as well.

## 2. System and symbols

We assume a rigid, massless rod with a point mass at its end. The cart moves horizontally, and there is no friction. The applied force acts directly on the cart.

| Symbol | Meaning |
|---|---|
| $M$ | Cart mass |
| $m$ | Pendulum mass |
| $L$ | Rod length |
| $x$ | Cart position |
| $\theta$ | Angle measured from the upward vertical |
| $u$ | Force applied to the cart |
| $g$ | Gravitational acceleration |

Rightward position, rightward force and rightward tilt are positive. The upright angle is $\theta=0$.

A single dot means velocity; two dots mean acceleration. For example, $\dot x$ is cart velocity, $\ddot x$ is cart acceleration, and $\ddot\theta$ is angular acceleration.

## 3. Free-body diagrams

![Cart and pendulum free-body diagrams](cart_pendulum_fbd.png)

The middle diagram isolates the whole pendulum: the massless rod and the bob. The cart applies $H$ to the right and $V$ upward at pivot $P$. Gravity $mg$ acts downward at the bob.

For this massless rod, the same force components are transmitted to the bob. Thus we can use $H$ and $V$ in the bob equations below. These are signed directions: a negative value means the actual force points the other way.

The right diagram isolates the cart. At the same pivot $P$, the pendulum applies $-H$ to the left and $-V$ downward. The cart weight $Mg$ acts at its centre of mass $C$. Horizontally, $u$ acts to the right and $H$ acts to the left. Newton's law gives

Equation (1)

```math
u-H=M\ddot x.
```

In words: rightward force minus leftward force equals cart mass times cart acceleration.

The cart's vertical forces balance. The wheels have upward support forces $N_1$ and $N_2$. Writing their total as $N=N_1+N_2$,

```math
N=Mg+V.
```

We do not need $N$ for the horizontal controller design. The pin is frictionless, so it applies no torque. The diagram shows real forces in a ground-fixed frame; acceleration belongs on the right side of $F=ma$.

[Vector PDF of the FBD](cart_pendulum_fbd.pdf). For the point-mass model and geometry, see [Green, sections 2 and 3](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html); the symbols here follow this document.

## 4. A simple model for small angles

The following approximations apply near upright, when the angle and angular velocity are small. Angles must be in radians:

```math
\sin\theta\approx\theta,\qquad\cos\theta\approx1.
```

### Horizontal acceleration of the bob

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

### Relating the rod force to the angle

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

## 5. Deriving the cart and pendulum equations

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

## 6. Adding the PD controller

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

## 7. Choosing the gains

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

## 8. A numerical example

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

## 9. Why the cart keeps moving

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

## 10. What MATLAB simulates

The animation uses the full nonlinear plant, so it can also show the uncontrolled pendulum falling to large angles. Its two equations are

```math
(M+m)\ddot x+mL\cos\theta\,\ddot\theta
-mL\sin\theta\,\dot\theta^2=u,
```

```math
\ddot x\cos\theta+L\ddot\theta=g\sin\theta.
```

The small-angle equations used above are approximations of these equations near upright.

At each solver step, MATLAB reads the angle and angular velocity, calculates

```matlab
force = 19.772*theta + 4*omega;
```

and solves the nonlinear equations for the accelerations. `ode45` integrates them to calculate the next state. The animation draws the cart and rod at those calculated positions.

At 6 seconds, the nonlinear simulation gives:

| Quantity | Result |
|---|---:|
| Pendulum angle | Approximately $0^\circ$ |
| Cart position | 1.4064 m |
| Cart velocity | 0.2456 m/s |

The simulated speed is close to the linear prediction of 0.24525 m/s. The small difference comes from using the nonlinear plant in the simulation.

![Angle-only PD simulation showing angle convergence and continuing cart motion](outputs_angle_only/finish.png)

To open the interactive demonstration, run this from the project folder in MATLAB:

```matlab
pendulum_angle_only
```

Click Play / Replay, or drag the time slider. The yellow origin line and fixed ground markings show how far the cart moves. The bottom-right plot shows that its velocity stays above zero.

[MATLAB code](pendulum_angle_only.m) | [Simulation video](outputs_angle_only/angle_only_pd.mp4)

This example explains angle balancing in an ideal system. Returning the cart to a target and stopping it requires cart position and velocity to be considered in the controller design.
