# Angle-only PD control of a cart-mounted inverted pendulum

## 1. Problem statement

A cart carries an inverted pendulum that starts slightly to the right of its upright position. A horizontal force applied to the cart must bring the pendulum back to vertical. The controller receives the pendulum angle and angular velocity:

```math
u=K_p\theta+K_d\dot\theta.
```

The required angle response is

```math
\theta(t)\to0,\qquad\dot\theta(t)\to0.
```

Cart position and velocity are absent from this feedback law. We will calculate their response as well, because a balanced pendulum can remain on a moving cart.

The worked example uses a critically damped linear angle design. The accompanying MATLAB simulation applies those gains to the full nonlinear plant.

## 2. Physical assumptions

The cart is rigid and moves along a horizontal track. The pendulum consists of a point mass on a rigid, massless rod. The pivot has no friction. We neglect cart friction, wheel inertia, air resistance and rod flexibility. The actuator applies the requested horizontal force immediately, without saturation or delay.

Motion is confined to a vertical plane. The model has no rail end stops or body collisions. The rail shown in the animation is a position reference; the equations allow the uncontrolled pendulum to swing through it.

These assumptions describe the ideal angle-only demonstration. They differ from the separate hardware-like demo, which includes rod mass, friction, motor lag and safety events.

## 3. Coordinates, symbols and initial conditions

We use a ground-fixed inertial frame. Horizontal displacement is positive to the right, and vertical displacement is positive upward. The pendulum angle is measured from the upward vertical and is positive for a rightward tilt.

| Symbol | Meaning | Unit |
|---|---|---|
| $M$ | Cart mass | kg |
| $m$ | Pendulum point mass | kg |
| $L$ | Distance from pivot to pendulum mass | m |
| $g$ | Gravitational acceleration | $\mathrm{m/s^2}$ |
| $x$ | Cart displacement | m |
| $\theta$ | Angle from upward vertical | rad |
| $u$ | Horizontal force applied to cart | N |
| $H$ | Horizontal component of rod force on bob | N |
| $V$ | Vertical component of rod force on bob | N |
| $N$ | Upward track reaction on cart | N |

An overdot denotes differentiation with respect to time:

```math
\dot x=\frac{dx}{dt},\quad\ddot x=\frac{d^2x}{dt^2},\qquad
\dot\theta=\frac{d\theta}{dt},\quad\ddot\theta=\frac{d^2\theta}{dt^2}.
```

The cart translates without rotating, so $\ddot\theta$ is the rod's angular acceleration relative to a fixed vertical direction. The upright position is $\theta=0$; the downward position is $\theta=\pi$.

The numerical values are

```math
M=1\ \mathrm{kg},\quad m=0.2\ \mathrm{kg},\quad
L=0.5\ \mathrm m,\quad g=9.81\ \mathrm{m/s^2}.
```

Both the uncontrolled and controlled cases start from

```math
x(0)=0,\quad\dot x(0)=0,\quad
\theta(0)=0.05\ \mathrm{rad},\quad\dot\theta(0)=0.
```

The initial angle is approximately $2.86^\circ$. All calculations use radians; degrees are used only for display.

## 4. Free-body diagrams

![System geometry and separate free-body diagrams of the bob and cart](cart_pendulum_fbd.png)

*Figure 1. The middle panel isolates the massless rod and bob together: H and V act at pivot P, while mg acts at the bob. The right panel places the opposite reactions at the cart pin, Mg at the cart centre of mass C, and wheel support forces at the contacts. Arrows define signed directions; their lengths are schematic.*

The massless rod transmits the pivot force to the bob, so the same H and V appear in the bob equations below. The total track reaction is N = N1 + N2. [Vector FBD](cart_pendulum_fbd.pdf). The point-mass model and geometry follow the conventions described in [Green, sections 2 and 3](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html), with symbols defined here.

### 4.1 Pendulum mass

The rod exerts force components $H$ to the right and $V$ upward on the bob. Gravity contributes $mg$ downward. Its net force vector is therefore

```math
\mathbf F_b=\begin{bmatrix}H\\V-mg\end{bmatrix}.
```

$H$ and $V$ are components of one rod force. The massless rod has no applied couple and carries forces at its two ends, so its force acts along the rod. If $R$ is the signed axial force,

```math
H=R\sin\theta,\qquad V=R\cos\theta.
```

It follows that

Equation (1)

```math
H\cos\theta-V\sin\theta=0.
```

The rod force has zero component perpendicular to the rod. A negative value of $H$, $V$ or $R$ means that the actual force is opposite to the chosen positive direction. The model permits both tension and compression in the rigid rod.

### 4.2 Cart

The cart receives the applied force $u$ to the right and the pendulum reaction $-H$ horizontally. Newton's second law gives

Equation (2)

```math
u-H=M\ddot x.
```

Vertically, the track supports the cart weight and the rod reaction:

Equation (3)

```math
N-Mg-V=0,\qquad N=Mg+V.
```

The cart has no vertical acceleration. Its normal reaction is generally different from $Mg$ because the pendulum also loads the cart. We do not need $N$ to calculate horizontal motion in this frictionless model.

## 5. Bob position, velocity and acceleration

Choose the pivot height as the vertical reference. The moving pivot is at $(x,0)$. Geometry gives the bob position:

Equation (4)

```math
x_b=x+L\sin\theta,\qquad y_b=L\cos\theta.
```

The horizontal position contains both cart translation and pendulum rotation. Differentiating once,

```math
\dot x_b=\dot x+L\cos\theta\,\dot\theta.
```

For the second derivative, apply the product rule:

```math
\frac{d}{dt}(\cos\theta\,\dot\theta)
=-\sin\theta\,\dot\theta^2+\cos\theta\,\ddot\theta.
```

Thus,

Equation (5)

```math
\ddot x_b=\ddot x+L\cos\theta\,\ddot\theta
-L\sin\theta\,\dot\theta^2.
```

For vertical motion,

```math
\dot y_b=-L\sin\theta\,\dot\theta,
```

Equation (6)

```math
\ddot y_b=-L\sin\theta\,\ddot\theta
-L\cos\theta\,\dot\theta^2.
```

The $\ddot\theta$ terms describe tangential acceleration from rotation. The $\dot\theta^2$ terms arise because the direction of the rotational velocity changes. Cart acceleration contributes separately through $\ddot x$.

## 6. Newton's equations for the bob

Horizontally, $H=m\ddot x_b$. Substituting equation (5),

Equation (7)

```math
H=m\left(\ddot x+L\cos\theta\,\ddot\theta
-L\sin\theta\,\dot\theta^2\right).
```

Vertically, $V-mg=m\ddot y_b$. Equation (6) gives

Equation (8)

```math
V-mg=-mL\sin\theta\,\ddot\theta
-mL\cos\theta\,\dot\theta^2.
```

Equations (2), (7) and (8), together with the rod-force direction in equation (1), contain the complete planar dynamics. We next eliminate the internal forces $H$ and $V$.

## 7. Nonlinear horizontal equation

Substitute equation (7) into the cart equation (2):

```math
u-m\left(\ddot x+L\cos\theta\,\ddot\theta
-L\sin\theta\,\dot\theta^2\right)=M\ddot x.
```

Expanding and collecting terms yields

Equation (9)

```math
(M+m)\ddot x+mL\cos\theta\,\ddot\theta
-mL\sin\theta\,\dot\theta^2=u.
```

The interaction force $H$ cancels because it is internal to the complete cart and pendulum system.

## 8. Nonlinear angular equation

Use the direction perpendicular to the rod and pointing toward increasing $\theta$. Its unit vector is

```math
\mathbf e_\theta=\begin{bmatrix}\cos\theta\\-\sin\theta\end{bmatrix}.
```

Project the bob's net force onto this direction:

```math
F_\theta=H\cos\theta-(V-mg)\sin\theta.
```

Equation (1) removes the rod force, leaving

Equation (10)

```math
F_\theta=mg\sin\theta.
```

Project the ground-frame acceleration onto the same direction:

```math
a_\theta=\ddot x_b\cos\theta-\ddot y_b\sin\theta.
```

Substituting equations (5) and (6),

```math
\begin{aligned}
a_\theta={}&\ddot x\cos\theta
+L\cos^2\theta\,\ddot\theta
-L\sin\theta\cos\theta\,\dot\theta^2\\
&+L\sin^2\theta\,\ddot\theta
+L\sin\theta\cos\theta\,\dot\theta^2.
\end{aligned}
```

The two $\dot\theta^2$ terms cancel. Since $\sin^2\theta+\cos^2\theta=1$,

```math
a_\theta=\ddot x\cos\theta+L\ddot\theta.
```

Applying $F_\theta=ma_\theta$ and cancelling $m$ gives

Equation (11)

```math
\ddot x\cos\theta+L\ddot\theta=g\sin\theta.
```

This projection uses acceleration measured in the ground-fixed frame. The $\ddot x\cos\theta$ term accounts for the moving pivot, so a separate pseudo force is unnecessary.

## 9. Complete nonlinear plant

The two equations of motion are

```math
(M+m)\ddot x+mL\cos\theta\,\ddot\theta
-mL\sin\theta\,\dot\theta^2=u,
```

```math
\ddot x\cos\theta+L\ddot\theta=g\sin\theta.
```

For numerical integration, write them as simultaneous equations for the accelerations:

Equation (12)

```math
\begin{bmatrix}
M+m&mL\cos\theta\\
\cos\theta&L
\end{bmatrix}
\begin{bmatrix}\ddot x\\\ddot\theta\end{bmatrix}
=
\begin{bmatrix}
u+mL\sin\theta\,\dot\theta^2\\
g\sin\theta
\end{bmatrix}.
```

The second row has been divided by $mL$ compared with the usual symmetric mechanical mass-matrix form. Both forms describe the same equations. For positive $M$ and $L$, the determinant of the coefficient matrix is

```math
L(M+m\sin^2\theta)>0.
```

The accelerations are therefore uniquely defined for every angle in this ideal model.

To obtain an explicit expression, solve equation (11) for $\ddot\theta$ and substitute into equation (9):

```math
(M+m)\ddot x+mg\sin\theta\cos\theta
-m\ddot x\cos^2\theta-mL\sin\theta\,\dot\theta^2=u.
```

Using $M+m-m\cos^2\theta=M+m\sin^2\theta$ gives

Equation (13)

```math
\ddot x=
\frac{u+mL\sin\theta\,\dot\theta^2-mg\sin\theta\cos\theta}
{M+m\sin^2\theta},
```

Equation (14)

```math
\ddot\theta=\frac{g\sin\theta-\ddot x\cos\theta}{L}.
```

## 10. Linearization about the upright equilibrium

The equilibrium used for design is $\theta=0$, with all velocities and the applied force zero. We linearize about small angle and angular-velocity perturbations:

```math
\sin\theta\approx\theta,\qquad\cos\theta\approx1.
```

The term $\sin\theta\,\dot\theta^2$ is higher order in these perturbations and is omitted. Equations (9) and (11) reduce to

Equation (15)

```math
(M+m)\ddot x+mL\ddot\theta=u,
```

Equation (16)

```math
\ddot x+L\ddot\theta=g\theta.
```

From equation (16), $L\ddot\theta=g\theta-\ddot x$. Substitution into equation (15) gives

```math
(M+m)\ddot x+m(g\theta-\ddot x)=u,
```

```math
M\ddot x+mg\theta=u.
```

Therefore,

Equation (17)

```math
\ddot x=\frac{u-mg\theta}{M}.
```

Substitute this result back into equation (16):

```math
L\ddot\theta=g\theta-\frac{u-mg\theta}{M}.
```

Multiplying by $M$ and collecting terms yields

Equation (18)

```math
ML\ddot\theta=(M+m)g\theta-u.
```

Equations (17) and (18) are the linear design model. Equalities in the following linear analysis refer to this approximation.

## 11. Uncontrolled upright motion

With $u=0$, equation (18) becomes

```math
\ddot\theta=\alpha^2\theta,\qquad
\alpha=\sqrt{\frac{(M+m)g}{ML}}.
```

Its general solution is

```math
\theta(t)=C_1e^{\alpha t}+C_2e^{-\alpha t}.
```

For an initial angle $\theta_0$ and zero initial angular velocity,

```math
\theta(t)=\theta_0\cosh(\alpha t).
```

The angle grows away from upright. Once it becomes large, the linear approximation no longer predicts the trajectory accurately. The no-control animation continues with the nonlinear equations.

## 12. Angle-only PD feedback and its sign

The desired angle is $\theta_{\mathrm{ref}}=0$. Define the error as measured angle minus reference:

```math
e=\theta-\theta_{\mathrm{ref}}=\theta.
```

The control law is

Equation (19)

```math
u=K_pe+K_d\dot e=K_p\theta+K_d\dot\theta.
```

A positive tilt produces a positive force contribution. Moving the pivot to the right can reduce a rightward tilt. Equation (18) confirms the sign: positive $u$ contributes negatively to $\ddot\theta$.

The derivative contribution depends on whether the pendulum is falling or returning. At a positive angle, positive angular velocity adds rightward force; negative angular velocity reduces it. Suitable derivative gain damps the angle response.

If the error were instead defined as reference minus measurement, $e_r=-\theta$, the same physical controller would be written $u=-K_pe_r-K_d\dot e_r$. The force sign must stay consistent with the plant and angle definitions.

For zero initial conditions, the plant transfer function follows from equation (18):

Equation (20)

```math
G_\theta(s)=\frac{\Theta(s)}{U(s)}
=-\frac{1}{MLs^2-(M+m)g}.
```

The PD transfer function for the error convention in equation (19) is $C(s)=K_p+K_ds$.

## 13. Closed-loop angle dynamics and gain conditions

Substitute the controller into equation (18):

```math
ML\ddot\theta=(M+m)g\theta-K_p\theta-K_d\dot\theta.
```

Moving all terms to the left gives

Equation (21)

```math
ML\ddot\theta+K_d\dot\theta+
[K_p-(M+m)g]\theta=0.
```

After division by $ML$,

Equation (22)

```math
\ddot\theta+\frac{K_d}{ML}\dot\theta+
\frac{K_p-(M+m)g}{ML}\theta=0.
```

A real second-order polynomial with a positive leading coefficient has both roots in the open left half-plane when the other two coefficients are positive. Thus the linear angle dynamics are asymptotically stable if and only if

Equation (23)

```math
K_d>0,\qquad K_p>(M+m)g.
```

The proportional gain must exceed the destabilizing gravity coefficient. Positive derivative gain then supplies damping. With proportional control alone and $K_p>(M+m)g$, the ideal angle model has imaginary poles and sustained oscillation.

## 14. Selecting gains from a desired second-order response

Use the standard form

```math
\ddot\theta+2\zeta\omega_n\dot\theta+\omega_n^2\theta=0,
```

where $\omega_n$ is the natural frequency and $\zeta$ is the damping ratio. Matching coefficients with equation (22) gives

Equation (24)

```math
K_d=2\zeta\omega_nML,\qquad
K_p=(M+m)g+ML\omega_n^2.
```

For the example, choose $\zeta=1$ and $\omega_n=4\ \mathrm{rad/s}$. These are design choices. Critical damping gives a nonoscillatory angle response for the stated initial conditions.

Since $ML=0.5$ and $(M+m)g=11.772$,

```math
K_p=11.772+0.5(4^2)=19.772\ \mathrm{N/rad},
```

```math
K_d=2(1)(4)(0.5)=4\ \mathrm{N\,s/rad}.
```

The implemented controller is

Equation (25)

```math
u=19.772\theta+4\dot\theta.
```

Larger frequency choices generally demand more force. The present ideal actuator has no force limit, so this example does not determine whether a particular motor can deliver the command.

## 15. Analytical angle response

Substituting the gains into equation (21),

```math
0.5\ddot\theta+4\dot\theta+8\theta=0,
```

or

Equation (26)

```math
\ddot\theta+8\dot\theta+16\theta=0.
```

The characteristic equation is $(s+4)^2=0$. A repeated pole gives

```math
\theta(t)=(A+Bt)e^{-4t}.
```

The initial angle sets $A=\theta_0=0.05$. Differentiation gives

```math
\dot\theta(t)=[B-4(A+Bt)]e^{-4t}.
```

Since $\dot\theta(0)=0$, $B=4A=0.2$. Hence

Equation (27)

```math
\theta(t)=0.05(1+4t)e^{-4t},
```

Equation (28)

```math
\dot\theta(t)=-0.8te^{-4t}.
```

Both approach zero. The angle predictions are approximately $2.86^\circ$ initially, $1.16^\circ$ at 0.5 s, $0.262^\circ$ at 1 s, and $0.00865^\circ$ at 2 s.

## 16. Force and initial acceleration

Substitute equations (27) and (28) into the PD law:

```math
u(t)=19.772[0.05(1+4t)e^{-4t}]+4[-0.8te^{-4t}].
```

This simplifies to

Equation (29)

```math
u(t)=(0.9886+0.7544t)e^{-4t}\ \mathrm N.
```

Initially $u(0)=0.9886\ \mathrm N$. As the angle settles, the command approaches zero.

The linear cart model predicts

```math
\ddot x(0)=\frac{0.9886-(0.2)(9.81)(0.05)}1
=0.8905\ \mathrm{m/s^2}.
```

The initial angular acceleration is

```math
\ddot\theta(0)=\frac{11.772(0.05)-0.9886}{0.5}
=-0.8\ \mathrm{rad/s^2}.
```

The cart starts accelerating right while the pendulum receives angular acceleration toward upright. A negative angular acceleration does not always mean a negative angular velocity; for other initial conditions it may first slow a rightward fall. The nonlinear initial accelerations differ slightly from these linear values.

## 17. Cart velocity: integration step by step

The linear kinematic-dynamic relation in equation (16) is

```math
\ddot x+L\ddot\theta=g\theta.
```

Integrate from 0 to $t$:

```math
\dot x(t)-\dot x(0)+L[\dot\theta(t)-\dot\theta(0)]
=g\int_0^t\theta(\tau)\,d\tau.
```

Both initial velocities are zero, so

Equation (30)

```math
\dot x(t)=g\int_0^t\theta(\tau)\,d\tau-L\dot\theta(t).
```

Write the critical response as $\theta(t)=\theta_0(1+at)e^{-at}$ with $a=4\ \mathrm{s^{-1}}$. The required integral is

```math
\int_0^t\theta(\tau)\,d\tau
=\theta_0\left[\int_0^t e^{-a\tau}\,d\tau
+a\int_0^t\tau e^{-a\tau}\,d\tau\right].
```

The first integral is $(1-e^{-at})/a$. Integration by parts gives

```math
\int_0^t\tau e^{-a\tau}\,d\tau
=\frac{1-(1+at)e^{-at}}{a^2}.
```

Combining the results,

```math
\int_0^t\theta(\tau)\,d\tau
=\frac{\theta_0}{a}[2-(at+2)e^{-at}].
```

Since $\dot\theta=-\theta_0a^2te^{-at}$, equation (30) becomes

Equation (31)

```math
\dot x(t)=\frac{g\theta_0}{a}[2-(at+2)e^{-at}]
+L\theta_0a^2te^{-at}.
```

The exponential terms vanish at long times. Therefore,

Equation (32)

```math
\dot x(\infty)=\frac{2g\theta_0}{a}
=\frac{2(9.81)(0.05)}4
=0.24525\ \mathrm{m/s}.
```

The cart retains this velocity even though the angle and force approach zero. With no friction and no horizontal force, Newton's law gives zero acceleration, which allows a constant nonzero velocity.

## 18. Cart position

Integrate equation (31) with $x(0)=0$. The two useful integrals are

```math
\int_0^t(a\tau+2)e^{-a\tau}\,d\tau
=\frac{3-(at+3)e^{-at}}a,
```

```math
\int_0^t\tau e^{-a\tau}\,d\tau
=\frac{1-(1+at)e^{-at}}{a^2}.
```

They give

Equation (33)

```math
x(t)=\frac{g\theta_0}{a^2}[2at-3+(at+3)e^{-at}]
+L\theta_0[1-(1+at)e^{-at}].
```

After the transient,

```math
x(t)\sim\frac{2g\theta_0}{a}t-\frac{3g\theta_0}{a^2}+L\theta_0.
```

Numerically,

Equation (34)

```math
x(t)\sim0.24525t-0.06696875\ \mathrm m.
```

The linear prediction at 6 s is about $1.40453\ \mathrm m$. The position does not converge to a finite target in this example.

## 19. Residual velocity for general stable angle-PD gains

The drift result is not limited to the critical-damping choice. Let

```math
k=K_p-(M+m)g>0.
```

Integrate the stable angle equation $ML\ddot\theta+K_d\dot\theta+k\theta=0$ from 0 to infinity:

```math
ML[\dot\theta(\infty)-\dot\theta(0)]
+K_d[\theta(\infty)-\theta(0)]
+k\int_0^\infty\theta\,dt=0.
```

With $\theta(\infty)=\dot\theta(\infty)=0$,

```math
\int_0^\infty\theta\,dt
=\frac{ML\dot\theta(0)+K_d\theta(0)}k.
```

The integrated cart relation then gives

Equation (35)

```math
\dot x(\infty)=\dot x(0)+L\dot\theta(0)
+g\frac{ML\dot\theta(0)+K_d\theta(0)}{K_p-(M+m)g}.
```

For the zero initial velocities used here,

```math
\dot x(\infty)=\frac{gK_d\theta_0}{K_p-(M+m)g}.
```

This equals 0.24525 m/s for the selected gains. Special initial conditions can yield zero residual velocity, but angle feedback alone does not guarantee either a stopped cart or a return to a chosen position.

## 20. Stability of the full cart-pendulum state

Define $X=[x,\dot x,\theta,\dot\theta]^T$. Substitution of the angle PD law into the linear plant gives

Equation (36)

```math
\dot X=
\begin{bmatrix}
0&1&0&0\\
0&0&(K_p-mg)/M&K_d/M\\
0&0&0&1\\
0&0&-k/(ML)&-K_d/(ML)
\end{bmatrix}X.
```

The matrix is block upper triangular. Its characteristic equation, apart from a positive constant factor, is

Equation (37)

```math
s^2[MLs^2+K_ds+K_p-(M+m)g]=0.
```

For the selected gains the poles are $0,0,-4,-4$. The angle poles decay, while the zero-pole cart block permits $x(t)=C_1+C_2t$ when the pendulum is exactly upright. Arbitrarily small initial cart velocity can therefore produce unbounded position drift.

The full origin is not asymptotically stable. Angle-only PD also gives no guarantee of full-state Lyapunov stability in this frictionless model. Position and velocity feedback are needed if the design objective includes returning to a specified cart position and stopping.

## 21. Nonlinear MATLAB implementation

The nonlinear simulation state is $z=[x,v,\theta,\omega]^T$, where $v=\dot x$ and $\omega=\dot\theta$. Each derivative evaluation calculates the control force, solves equation (12), and returns

```math
\dot z=[v,\ddot x,\omega,\ddot\theta]^T.
```

The following script can be saved as `angle_pd_minimal.m` and run in MATLAB. The local function is placed at the end of the script. The masses, gains and initial state match the animation.

```matlab
% Angle-only PD control of a nonlinear cart-pendulum.
M = 1;
m = 0.2;
L = 0.5;
g = 9.81;

Kp = 19.772;
Kd = 4;

initialState = [0; 0; 0.05; 0];
outputTimes = linspace(0, 6, 601);
options = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);

[t, z] = ode45( ...
    @(t,z) angle_pd_dynamics(t,z,M,m,L,g,Kp,Kd), ...
    outputTimes, initialState, options);

force = Kp*z(:,3) + Kd*z(:,4);
thetaLinear = 0.05*(1 + 4*t).*exp(-4*t);

figure('Color', 'k');
tiledlayout(2,2);
nexttile;
plot(t, rad2deg(z(:,3)), t, rad2deg(thetaLinear), '--');
xlabel('Time (s)'); ylabel('Angle (deg)'); grid on;
legend('Nonlinear PD', 'Linear formula');
nexttile;
plot(t, z(:,1));
xlabel('Time (s)'); ylabel('Cart position (m)'); grid on;
nexttile;
plot(t, z(:,2));
yline(0.24525, '--');
xlabel('Time (s)'); ylabel('Cart velocity (m/s)'); grid on;
nexttile;
plot(t, force);
xlabel('Time (s)'); ylabel('Force (N)'); grid on;

axesHandles = findall(gcf, 'Type', 'axes');
set(axesHandles, 'Color', 'k', 'XColor', 'w', 'YColor', 'w');
set(findall(gcf, 'Type', 'legend'), ...
    'Color', 'k', 'TextColor', 'w');

function dz = angle_pd_dynamics(~, z, M, m, L, g, Kp, Kd)

    velocity = z(2);
    theta    = z(3);
    omega    = z(4);

    % Angle-only PD controller
    force = Kp*theta + Kd*omega;

    % Coupled nonlinear equations
    massMatrix = [M+m, m*L*cos(theta);
                  cos(theta), L];

    rightHandSide = [
        force + m*L*sin(theta)*omega^2;
        g*sin(theta)
    ];

    acceleration = massMatrix \ rightHandSide;

    dz = [
        velocity;
        acceleration(1);
        omega;
        acceleration(2)
    ];
end
```

`ode45` chooses adaptive internal integration steps. `outputTimes` specifies where it returns the solution, rather than a digital controller update rate. The interactive demo returns 15 frames per second for animation while retaining a continuous-time control law.

## 22. Simulation results and checks

The full nonlinear simulation uses relative tolerance $10^{-10}$ and absolute tolerance $10^{-12}$. At 6 s:

| Quantity | Linear prediction | Nonlinear simulation |
|---|---:|---:|
| Pendulum angle | Approximately zero | Approximately $3\times10^{-9}$ deg |
| Cart position | 1.40453 m | 1.406403 m |
| Cart velocity | Approximately 0.245250 m/s | 0.245585 m/s |

The linear and nonlinear results are close for this small initial tilt. The formulas in sections 15 to 19 are exact solutions of the linear approximation, not exact nonlinear trajectories or hardware measurements.

The runnable demonstration checks the following conditions:

- The independently integrated linear angle equation agrees with equation (27) within $10^{-8}$ rad on the output grid.
- The nonlinear final angle is below $10^{-5}$ rad in magnitude.
- The cart has moved more than 0.5 m, confirming that the displayed translation is present in the state data.
- The nonlinear final speed is within 0.001 m/s of the linear drift prediction.

These checks cover this simulation run. They do not prove recovery from arbitrary angles or validate a physical motor and sensor system.

![Angle-only PD demonstration with fixed ground reference, angle response, displacement and velocity plots](outputs_angle_only/finish.png)

*Figure 2. At 6 s the controlled pendulum is upright, while the cart has moved 1.406 m and still travels at about 0.246 m/s. The dashed speed line is the linear drift prediction. The uncontrolled case uses the same initial state.*

## 23. Running the interactive demonstration

Add this directory to the MATLAB path and run:

```matlab
pendulum_angle_only
```

Click Play / Replay to animate both cases, or use the time slider. To export the video again, run:

```matlab
pendulum_angle_only(true)
```

The fixed camera, origin line, track markings and starting cart outline make displacement visible. The bottom plots show the controlled angle, both cart positions and both cart velocities. The force remains visible in the live readout and saved data.

The drawing places the pivot at a constant display height. This offset does not change the equations. Bob coordinates are calculated from $x+L\sin\theta$ and the displayed pivot height plus $L\cos\theta$. The cart follows the computed $x(t)$ directly. Wheel rotation is illustrative; wheel inertia is absent from the plant.

Files:

- [Interactive MATLAB code](pendulum_angle_only.m)
- [Simulation video](outputs_angle_only/angle_only_pd.mp4)
- [Simulation data and analytical predictions](outputs_angle_only/angle_only_data.mat)
- [Final comparison image](outputs_angle_only/finish.png)

## 24. Scope of the result

The selected angle-only PD controller balances a small initial tilt in the ideal plant. The cart then travels at nearly constant velocity because neither cart position nor velocity appears in the control law.

Other stable angle gains, particularly underdamped choices, can produce oscillatory angles and cart direction changes. Such motion does not establish that the cart will return to a target and stop. The separate angle-plus-position controller was designed for that additional objective.

A physical implementation would need an actuator model, sensor measurements, angular-rate estimation or filtering, and treatment of force and travel limits. Cart friction would also change the residual-velocity calculation. The 0.24525 m/s prediction applies to the stated frictionless linear model and initial conditions.
