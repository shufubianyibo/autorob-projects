# Pendularm dynamics derivation

For link `i`, let `phi_i = sum(q_k, k=0..i)`. Its center of mass is

```text
r_i = sum(a_ik [cos(phi_k), sin(phi_k)], k=0..i)
a_ik = l_k (k<i), l_i/2 (k=i)
```

The translational Jacobian column for joint `j` is

```text
J_ij = sum(a_ik [-sin(phi_k), cos(phi_k)], k=j..i)
```

and its analytic derivative with respect to `q_c` is the sum of
`a_ik [-cos(phi_k), -sin(phi_k)]` over `k >= max(j,c)`. A uniform rod has
center-of-mass inertia `I_i=m_i*l_i^2/12`, while its angular velocity is the
sum of joint velocities through `i`. Therefore

```text
M_ab = sum_i(m_i J_ia dot J_ib + I_i [a<=i][b<=i])
G_a  = sum_i(m_i g J_ia.y)
H_a  = sum_b,c 0.5*(d_c M_ab + d_b M_ac - d_a M_bc) qdot_b qdot_c
```

`H` is the combined Coriolis/centrifugal vector. Gravity points along world
`-y`, so potential energy is `sum_i m_i*g*r_i.y` and `G` is its gradient.
Forward dynamics solves `M*qddot = tau-H-G` with partial-pivot Gaussian
elimination. The implementation uses SI units: radians, seconds, metres,
kilograms, newtons and newton-metres. The same general loops handle two and
three links; there are no independent-joint or link-count special cases.
