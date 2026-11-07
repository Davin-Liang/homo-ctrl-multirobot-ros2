# Delay-Aware Body LTV-MPC Model

The state is `x=[px,py,theta,vx_body,vy_body,omega]` and the published input is a body-frame velocity command. The continuous plant is

```text
p_dot = R(theta) v_body
theta_dot = omega
nu_dot = -T^-1 nu + T^-1 u_delayed
```

The heading coupling column is `d(p_dot)/d(theta) = R(theta) J v_body`; this term is absent from the map-frame linear baseline. Velocity and heading have analytic ZOH updates. Map position uses fixed-order Gauss–Legendre quadrature, so the complete nonlinear step is not described as exact ZOH.

Discrete Jacobians are computed by complex-step differentiation and independently tested against central finite differences. Continuous Jacobians are analytic. Angles remain unwrapped inside the model and are wrapped only when forming errors.

## Delay indexing

At time `k`, the seven-element queue is `[u[k-7],...,u[k-1]]`. Its head acts on `[k,k+1)`. A new `u[k]` first acts on `[k+7,k+8)` and first changes `x[k+8]`. The augmented state `[x;history]` therefore has `6+7*3=27` entries. The physical plant owns a separate queue from either controller.

## LTV prediction and QP

The previous optimal sequence is shifted and rerolled through the nonlinear model from the measured augmented state. Linear deviations satisfy `delta_z[j+1]=Az[j] delta_z[j]+Bz[j] delta_u[j]`; absolute predictions are nominal plus deviation, retaining the affine linearization information.

The condensed QP uses state, terminal, body-command and body-command-slew costs. Body command amplitude is always constrained. Published-command-rate and predicted body-velocity-rate constraints are independently configurable; the Artstein-matched fixed-heading comparison disables both extra hard constraints, while dedicated constrained experiments enable them. Direct OSQP uses a fixed full sparsity pattern and warm starts. Queued commands can make early acceleration rows uncorrectable; these are diagnosed, and an unacceptable solve repeats the previous legal command.

The map baseline retains decoupled map velocity dynamics and transforms its native command to body coordinates for identical command constraints. A separate delayed first-order body actuator prediction imposes the same physical velocity-channel rate constraint without adding heading coupling to the baseline position model.

Observed map acceleration is `R(theta)(v_body_dot + omega J v_body)` and is not equivalent to the constrained body velocity-channel derivative.

Passing model tests and obtaining good numerical tracking do not constitute a strict closed-loop stability proof. The study also excludes wheel-speed constraints, torque dynamics, disturbances, state-estimation errors and Tube MPC.
