# Module 09 · Locomotion

## Objective

Make the simulated Go2 walk with a controller written here: a gait scheduler that says which feet are on the ground, a
Bezier curve that carries each lifted foot to its next foothold, the Raibert heuristic that chooses that foothold, and
module 08's ground-reaction-force (GRF) quadratic program on the feet that are down. The fundamental level builds and checks
the three pieces and uses them to stand and to lift one foot. The intermediate level walks (three feet always down) and
trots (diagonal pairs), and compares the forces the controller asks for with the forces MuJoCo's contact model produces. The
advanced level measures velocity tracking from −0.4 to 1.5 m/s forward, ±0.3 m/s sideways and ±1.5 rad/s in yaw, the base
height and attitude oscillation, the cost of transport with an energy budget, turning, and what each design choice does
when it is removed. Afterwards the reader can write a model-based trotting controller, predict from a one-line model where
the foot must land, and read the plots that tell a working gait from a broken one.

The picture to keep in mind: a trotting robot is a body that is thrown from one pair of legs to the other five times a
second. The scheduler is the metronome. The swing curve gets the free feet to the right place in time. The foothold rule
decides where "the right place" is. The stance QP pushes on the ground so that, averaged over a stride, the body goes where
the command says. Each of these can be checked on its own, and most of the failures below come from the places where they
meet: touchdown and lift-off.

## Prerequisites

[Module 04](../m04_kinematics/README.md) (`Leg`: foot forward kinematics and Jacobian in the base frame),
[module 05](../m05_dynamics/README.md) (`Tree.gravity_torque`, and `Tree.crba` for the swing-foot inertia), [module 07](../m07_control/README.md) (joint damping and
friction loss as torque disturbances, foot impedance), and [module 08](../m08_balance/README.md) (CoM, support polygon,
static margin, the GRF QP and its active-set solver, the PD wrench, the linear inverted pendulum and the capture point).
Maths: Bernstein polynomials (defined below), the hyperbolic functions, a scalar linear recurrence and its stability.

Tutorial: [chapter 7](../../docs/07-make-it-walk.md) runs CHAMP's trot on the Gazebo Go2 and measures commanded against
achieved speed; this module builds a trotting controller of the same kind (gait clock, Raibert footholds, swing curves,
stance forces) from first principles in MuJoCo.

## Theory

Notation: $m$ = 15.2064 kg total mass, of which 8.29 kg are the four legs (`fundamental.nominal.leg_mass_kg`),
$g$ = 9.81 m/s², world $z$ up. Legs $i$ = FL, FR, RL, RR. $p_i$ is the foot-sphere centre of leg $i$ (world), $f_i$ the
force the ground applies to it, $c$ the CoM, $h$ = 0.267 m its height at the nominal pose (`fundamental.nominal.h_com_m`).
Commands $(v_x, v_y, \omega_z)$ are in the heading frame: the base frame yawed, with roll and pitch removed.

### The gait scheduler

A gait is a clock shared by four legs. Leg $i$ has a phase

$$ \phi_i(t) = \left(\frac{t}{T} + o_i\right) \bmod 1, \qquad \text{stance} \iff \phi_i < \beta_i, $$

with period $T$, phase offset $o_i$ and duty factor $\beta_i$, the fraction of the cycle the foot is down. Stance lasts
$T_{st} = \beta T$ and swing $T_{sw} = (1-\beta) T$. Inside each phase the progress variables are
$s_{st} = \phi/\beta$ and $s_{sw} = (\phi - \beta)/(1 - \beta)$, both in $[0, 1)$; everything downstream (swing curve,
foothold) is written in $s$, so changing the period does not change any other code.

Leg $i$ lifts off when $\phi_i = \beta$, at cycle time $t_i/T = (\beta - o_i) \bmod 1$. That one line designs a gait:

| Gait | $T$ (s) | $\beta$ | $o$ (FL, FR, RL, RR) | lift-off times $t_i / T$ | feet down |
|---|---|---|---|---|---|
| stand | any | 1 | 0, 0, 0, 0 | never | 4 |
| walk | 1.2 | 0.75 | 0.5, 0, 0.75, 0.25 | 0.25, 0.75, 0, 0.5 | always 3 |
| trot | 0.4 | 0.5 | 0, 0.5, 0.5, 0 | 0.5, 0, 0, 0.5 | always 2 (FL+RR or FR+RL) |

Worked example (walk): the lift-off order is RL (0), FL (0.25), RR (0.5), FR (0.75), the lateral sequence where a hind
leg is followed by the front leg on the same side. Each swing window is $1 - \beta = 0.25$ of the cycle, and the four
windows tile the cycle without overlap, so exactly one foot is up at any time. With $\beta = 0.5$ and offsets that differ by
0.5 between FL and FR, the trot has the two diagonals exchanging the load in a single instant; there is no double-support
phase. That instant is where the trot is hardest to control, as the force traces below show.

### The swing foot as a Bezier curve

A Bezier curve of degree $n$ with control points $P_0, \dots, P_n$ is a weighted average of the points,

$$ B(s) = \sum_{k=0}^{n} b_{k,n}(s)\, P_k, \qquad b_{k,n}(s) = \binom{n}{k} s^k (1-s)^{n-k}, \qquad s \in [0, 1]. $$

The weights $b_{k,n}$ (Bernstein polynomials) are non-negative and sum to $(s + 1 - s)^n = 1$, so the curve stays inside the
convex hull of its control points: a foot curve whose control points are all above the ground never goes below it.
Differentiating one weight,

$$ \frac{d}{ds} b_{k,n} = \binom{n}{k}\left[k s^{k-1}(1-s)^{n-k} - (n-k) s^k (1-s)^{n-k-1}\right] = n\,\big(b_{k-1,n-1} - b_{k,n-1}\big), $$

because $\binom{n}{k}k = n\binom{n-1}{k-1}$ and $\binom{n}{k}(n-k) = n\binom{n-1}{k}$. Collecting terms by
$b_{k,n-1}$ gives the derivative as another Bezier curve, of degree $n-1$:

$$ B'(s) = n \sum_{k=0}^{n-1} b_{k,n-1}(s)\,(P_{k+1} - P_k), \qquad B'(0) = n (P_1 - P_0), \quad B''(0) = n(n-1)(P_2 - 2P_1 + P_0). $$

Repeating a control point therefore zeroes a derivative at that end: two equal points give zero velocity, three give zero
velocity and acceleration. The foot moves in time $t$, so its velocity is $\dot p = B'(s)/T_{sw}$ with
$s = (t - t_{lift})/T_{sw}$.

Horizontal motion. With $P = [p_0, p_0, p_0, p_f, p_f, p_f]$ (degree 5),

$$ B(s) = p_0 + (p_f - p_0)\,(b_{3,5} + b_{4,5} + b_{5,5}) = p_0 + (p_f - p_0)\,\big(10 s^3 - 15 s^4 + 6 s^5\big), $$

since $10s^3(1-s)^2 + 5s^4(1-s) + s^5 = 10s^3 - 15s^4 + 6s^5$. This polynomial is the smoothest rest-to-rest motion in a
precise sense. Flash and Hogan (1985, eq. (1)) take as cost the integrated squared jerk, $J[x] = \tfrac12\int_0^T
\dddot x^{\,2}\,dt$ (units m²/s⁵). Perturb the path by $\delta x$ with $\delta x$, $\delta\dot x$, $\delta\ddot x$ zero at
both ends (position, velocity and acceleration are fixed there) and integrate by parts three times; every boundary term
vanishes and

$$ \delta J = \int_0^T \dddot x\,\delta\dddot x\,dt = -\int_0^T x^{(6)}\,\delta x\,dt = 0 \ \ \forall\,\delta x
   \quad\Longrightarrow\quad x^{(6)} = 0, $$

so the optimum is a quintic. Write it as $x = p_0 + (p_f - p_0)\,\sigma(s)$, $s = t/T$. Zero position, velocity and
acceleration at $s = 0$ remove the constant, linear and quadratic terms, $\sigma = a s^3 + b s^4 + c s^5$, and the three
conditions at $s = 1$ give

$$ a + b + c = 1, \qquad 3a + 4b + 5c = 0, \qquad 6a + 12b + 20c = 0 \quad\Longrightarrow\quad (a, b, c) = (10, -15, 6), $$

Flash and Hogan's eq. (2), written there as $x_0 + (x_0 - x_f)(15\tau^4 - 6\tau^5 - 10\tau^3)$, the same polynomial. Three
repeated control points at each end are therefore not a design choice of their own: they are the minimum-jerk solution, the
profile `sim.min_jerk` already uses. Zero velocity and acceleration at lift-off and touchdown mean the foot neither kicks the
ground when it leaves nor scuffs it when it arrives. Its peak speed is at $s = 1/2$: $\tfrac{d}{ds}(10s^3-15s^4+6s^5) =
30 s^2 (1-s)^2 = 1.875$, so

$$ \max |\dot p_{xy}| = 1.875\,\frac{|p_f - p_0|}{T_{sw}}. $$

Vertical motion. With $P_z = [z_0, z_0, c, c, z_f, z_f]$, both ends have zero vertical speed and

$$ B_z(\tfrac12) = \frac{6(z_0 + z_f) + 20 c}{32}. $$

Setting this to $(z_0 + z_f)/2 + h_{sw}$ gives $c = (z_0 + z_f)/2 + 1.6\,h_{sw}$. For $z_0 = z_f = 0$ the curve simplifies to
$z(s) = 16 h_{sw} s^2 (1-s)^2$, with $z'(s) = 32 h_{sw} s (1-s)(1-2s)$.

Worked example, trot at 0.5 m/s ($T_{sw}$ = 0.2 s, $h_{sw}$ = 0.07 m): the foot is still on the ground for 0.2 s while the
body moves 0.1 m, then has 0.2 s to get 0.1 m ahead of the hip, so it travels $v T = 0.2$ m in the world. Its peak
horizontal speed is $1.875 \times 0.2 / 0.2 = 1.875$ m/s, 3.75 times the body speed; in general $1.875\,v/(1 - \beta)$. The
peak vertical speed is at $s = (3 - \sqrt3)/6 = 0.211$: $3.08\,h_{sw}/T_{sw} = 1.08$ m/s. At $s = 0.9$ the reference is
still descending at $32 \cdot 0.07 \cdot 0.9 \cdot 0.1 \cdot 0.8 / 0.2 = 0.81$ m/s and must stop in the last 20 ms, a
deceleration of about 40 m/s². A PD-tracked foot does not do that, which is why it arrives at the ground with speed (see
Failure analysis). The validation example ($p_0$ and $p_f$ 0.15 m apart, $z_0$ = 9 mm, $z_f$ = −10 mm) peaks at
$z$ = 69.75 mm at $s$ = 0.479, close to the design value 69.5 mm at $s$ = 0.5 because the ends differ in height
(`fundamental.example`).

### Where to put the foot: the inverted pendulum and Raibert's rule

Model the stance as a point mass on a massless leg, held at constant height $h$ (the linear inverted pendulum, LIP; Kajita
et al., 2001). Constant height means $f_z = m g$. The leg pushes along itself, from the foot $p$ to the mass at $x$, so
$f_x / f_z = (x - p)/h$, and

$$ m\ddot x = m g\,\frac{x - p}{h} \quad\Longrightarrow\quad \ddot x = \omega^2 (x - p), \qquad \omega = \sqrt{g/h}. $$

Units: $g/h$ is (m/s²)/m = 1/s², so $\omega$ is in rad/s. The solution from $(x_0, v_0)$ with the foot fixed at $p$ is

$$ x(t) - p = (x_0 - p)\cosh\omega t + \frac{v_0}{\omega}\sinh\omega t, \qquad
   v(t) = \omega(x_0 - p)\sinh\omega t + v_0\cosh\omega t. $$

Neutral point. A stance of length $T$ keeps the speed unchanged if the motion is symmetric about the foot, that is, if the
mass passes over the foot at half time: $x(T/2) = p$. From the solution,

$$ (x_0 - p)\cosh\tfrac{\omega T}{2} + \frac{v_0}{\omega}\sinh\tfrac{\omega T}{2} = 0
   \quad\Longrightarrow\quad p - x_0 = n\,v_0, \qquad n = \frac{\tanh(\omega T/2)}{\omega}. $$

Check: with $x_0 - p = -n v_0$, $v(T) = v_0\left[\cosh\omega T - \tanh\tfrac{\omega T}{2}\sinh\omega T\right]$, and since
$\tanh\tfrac{a}{2} = (\cosh a - 1)/\sinh a$ the bracket is exactly 1. Expanding, $n = T/2 - \omega^2 T^3/24 + \dots$: Raibert's
rule "put the foot half a stance stroke ahead of the hip", $p - x_0 = v T/2$ (Raibert, 1986), is the first-order term.

Velocity feedback. Put the foot at $p - x_0 = n v_0 + K (v_0 - v_d)$. Then

$$ v(T) = v_0 - K\omega\sinh(\omega T)\,(v_0 - v_d) \quad\Longrightarrow\quad
   e_{k+1} = \big(1 - K\omega\sinh\omega T\big)\,e_k, \qquad e = v - v_d. $$

The speed error after one step is a fixed multiple of the error before it. One step removes it entirely (deadbeat) for
$K^\* = 1/(\omega\sinh\omega T)$, and the recurrence is stable for $0 < K < 2K^\*$. Beyond $2K^\*$ every step over-corrects
by more than the previous error.

Worked example with this robot (`fundamental.lip`): $h$ = 0.267 m, $\omega$ = 6.06 rad/s, trot stance $T$ = 0.2 s.
$\omega T$ = 1.21, $n$ = 0.0893 s, so Raibert's $T/2$ = 0.1 s puts the foot 12.0% further ahead than the exact neutral
point. $K^\*$ = 0.108 s. The usual gain $k = \sqrt{h/g} = 1/\omega$ = 0.165 s gives a factor $1 - \sinh\omega T = -0.53$:
the error changes sign every step and shrinks by half. The stable range ends at $2K^\*$ = 0.215 s; three times the usual
gain (0.495 s, the "k x 3" ablation) gives a factor of −3.6 in this model.

Turning. Walking on a circle needs a centripetal acceleration $a = \omega_z \hat z \times v$. In the LIP the
acceleration comes from the foot being off the CoM, $\ddot x = \omega^2(x - p)$, so the foot must sit at
$p - x = -a/\omega^2 = -(h/g)\,\omega_z \hat z \times v$, which is $(h/g)\,\omega_z\,(v_y, -v_x)$: outward of the turn, so
the leg pushes the body inward. At 0.4 m/s and 0.5 rad/s that is $0.0272 \times 0.2$ = 5.4 mm, small next to a 0.1 m
stride. The foothold used here (`raibert_foothold`) is

$$ p_f = p_{hip}(t_{td}) + \tfrac12 T_{st} v_d + k (v - v_d) + \tfrac{h}{g}\,\omega_z (v_y, -v_x), $$

with the hip position predicted at touchdown, $p_{hip}(t_{td}) = p_b + v\,t_{rem} + R_z(\psi + \omega_z t_{rem})\, r_i$,
where $r_i$ is the nominal foot offset of leg $i$ in the base frame and $t_{rem}$ the swing time left.

The LIP assumes a massless leg, a fixed foot during the whole stance and no other control of the body. On the Go2 none
holds: the legs are 54% of the mass, two feet share the stance, and the stance QP below controls the body force directly.
The ablations show what that changes.

### Stance: from a body wrench to joint torques

The stance legs use module 08's controller restricted to the feet that are down. The desired motion is the command
integrated in time, $p_d \leftarrow p_d + v_d\,\Delta t$, $\psi_d \leftarrow \psi_d + \omega_z\,\Delta t$, and a PD law on
the whole body gives the wrench about the CoM:

$$ F = m\big[K_p (p_d - p) + K_d (v_d - v) + g e_z\big], \qquad M = I\big[K_R \log(R_d R^\top) + K_\omega (\omega_d - \omega)\big]. $$

$K_p = \omega_n^2$ and $K_d = 2\zeta\omega_n$ per axis, with $\omega_n$ = (6, 6, 12) rad/s for $(x, y, z)$ and 15 rad/s for
attitude, $\zeta$ = 1. $I$ is the locked whole-body inertia about the CoM at the nominal pose (module 08,
`composite_inertia`), rotated into the world. The QP finds stance forces $f$ that produce this wrench as closely as the
friction pyramid ($|f_x|, |f_y| \le 0.8/\sqrt2\,f_z$), the normal-force bounds and the joint-torque limits allow:

$$ \min_f\ \|A f - w\|_S^2 + \alpha \|f\|^2 \quad \text{s.t.}\quad f \in \text{friction pyramid}, \quad |g_j + b\dot q - J^\top f| \le \tau_{max}, $$

with $A = \begin{bmatrix} I & \cdots & I \\ [p_1 - c]_\times & \cdots & [p_n - c]_\times\end{bmatrix}$ over the stance feet
and $S = \mathrm{diag}(1, 1, 1, 20, 20, 10)$. The torques are

$$ \tau_{stance} = g_j(q) - J_i^\top f_i + b\,\dot q, \qquad \tau_{swing} = g_j(q) + J_i^\top\big[K_{sw}(p_{ref} - p_i) + D_{sw}(\dot p_{ref} - \dot p_i)\big] + b\,\dot q. $$

$J_i = R\,J_i^{base}$ is module 04's foot Jacobian rotated into the world (3 × 3, one leg), $g_j$ the gravity torque of the
leg links from module 05, and $b\,\dot q$ cancels the MJCF joint damping $b$ = 2 N m s/rad. The stance line is the virtual
work balance of a static leg: the motors must hold up their own links ($g_j$) and push the ground with $-f_i$, and a foot
force $-f_i$ maps to joint torques through $J_i^\top$. It leaves out the leg's own inertia ($M_{leg}\ddot q$), which is
small while the foot is still but not at touchdown.

What two feet cannot do. In a trot stance the contacts are two points $p_1, p_2$. Take the line through them, direction
$u = (p_2 - p_1)/|p_2 - p_1|$. The moment of a contact force $f_k$ about that line is $u \cdot ((p_k - p_1) \times f_k)$,
and since $p_k - p_1$ is parallel to $u$ for both feet, the scalar triple product is zero. Whatever forces the QP picks, two
point feet produce no moment about their own diagonal: the body is an inverted pendulum about that line for the whole
stance, and only gravity, the swing legs and the next touchdown act on it. With the nominal pose (`fundamental.nominal`)
the CoM is 0.55 mm from the FL–RR line, so gravity applies $m g \times 0.55$ mm = 0.082 N m about it, against an inertia of 0.280 kg m²
about that axis. The MJCF feet are not points (`condim` 6 adds rolling friction of 0.01 m), and the advanced level measures
what the point-foot version does.

The same geometry limits the forward force a trot stance can deliver. The picture: push a table forward by its two legs on
one diagonal. The push acts at the floor, $h$ below the CoM, so it also tips the body about the diagonal, and two point feet
cannot resist that tipping. The QP sees the moment error it would cause and pushes less. To size the effect, put the feet at
$r_k = \rho_k - h\,e_z$ from the CoM, with $\rho_k$ horizontal and, for now, the CoM on the foot line ($\rho_k \parallel u$).
The moment about the axis $u$ through the CoM is

$$ u\cdot M = \sum_k u\cdot(\rho_k \times f_k) - h\sum_k u\cdot(e_z \times f_k)
   = 0 - h\,F\cdot(u \times e_z) = h\,(u_x F_y - u_y F_x) \equiv g^\top F_h, \qquad g = h\,(-u_y,\ u_x), $$

using $u\cdot(a \times b) = b\cdot(u \times a)$. It depends only on the net horizontal force $F_h$. The vertical forces can
still match $F_z$ and the two other moment components, so the weighted least squares reduces to $F_h$ alone, with the
moment weight $s$ = 20 of $S$:

$$ \min_{F_h}\ \|F_h - F_{h,d}\|^2 + s\,(g^\top F_h - M_{u,d})^2 \quad\Longrightarrow\quad
   (I + s\,g g^\top)\,F_h = F_{h,d} + s\,g\,M_{u,d}. $$

With no moment requested ($M_{u,d}$ = 0), Sherman-Morrison, $(I + s\,g g^\top)^{-1} = I - s\,g g^\top/(1 + s|g|^2)$, and
$|g| = h$:

$$ \frac{F_x}{F_{x,d}} = 1 - \frac{s\,h^2 u_y^2}{1 + s\,h^2}, \qquad \frac{F_y}{F_{x,d}} = \frac{s\,h^2 u_x u_y}{1 + s\,h^2}. $$

Units: $S$ weighs N² against (N m)², so $s$ carries m⁻² and $s h^2$ is a pure number. Worked example at the nominal pose
(`advanced.diagonal_qp_check`): $h$ = 0.267 m, $u$ = (−0.806, ∓0.592) for FL–RR and FR–RL, $s h^2$ = 1.43, so
$F_x/F_{x,d}$ = 1 − 1.43 × 0.350 / 2.43 = 0.794. Module 08's QP on those two feet, asked for the 30.8 N the trot asks for at
0.6 m/s, returns 0.790 of it (24.3 N), and a sideways force of ±8.8 N that alternates with the diagonal; on four feet it
returns 0.999. Putting the CoM exactly on the foot line and setting $\alpha$ = 0 gives 0.7941, the closed form to four digits; the CoM on
the line alone gives 0.7934 and $\alpha$ = 0 alone 0.7907 (`ratio_com_on_line`, `ratio_alpha_0`), so the 0.55 mm offset
accounts for most of the 0.004 gap and the regularisation for the rest. A beginner's reading: on two feet, a weight $s$ = 20 on attitude means "give up a fifth of the
forward push rather than tip". An expert's: the ratio is a property of the cost, not of the robot, and a QP that plans over
the next stances (Di Carlo et al., 2018) can let the body tip during one stance and recover in the next.

Anti-windup. The position term is an integral controller in disguise: $p_d - p = \int (v_d - v)\,dt$, so
$m K_p (p_d - p)$ is an integral of the velocity error. That is what lets it cancel a steady disturbance. Suppose the
robot trots at the commanded speed ($v = v_d$, $\dot v = 0$ on average over a stride) while something it does not model
pulls backwards with a steady force $F_{drag}$. The velocity term is then zero on average and the position term alone must
supply the force:

$$ m\,\omega_{n,x}^2\, e_{ss} = F_{x} \quad\Longrightarrow\quad e_{ss} = \frac{F_x}{m\,\omega_{n,x}^2}, \qquad
   \Big[\frac{\text{N}}{\text{kg}\cdot\text{s}^{-2}} = \text{m}\Big]. $$

The disturbance leaves a steady position error, not a steady speed error. The trouble starts when no attainable force
cancels the disturbance (a torque limit, a wall, a slope steeper than the friction cone): $e$ then grows without bound, the
stored command $m K_p e$ grows with it, and when the obstacle clears that stored force throws the body forward. The
controller therefore clips each horizontal component of $e$ to $e_{max}$ and moves $p_d$ back by the clipped amount,
$p_d \leftarrow p + \mathrm{clip}(p_d - p)$, so the target can never run more than $e_{max}$ ahead.

The clip has a price that is easy to miss: it is also the largest steady force the position term can ask for,
$m\,\omega_{n,x}^2\,e_{max}$ = 15.21 × 36 × 0.05 = 27.4 N. Worked example from the windup trial (`advanced.windup`,
clip removed): at 0.6 m/s the steady error is 56.9 mm, a position force of 15.21 × 36 × 0.0569 = 31.2 N, already more than
27.4 N, so with the default 5 cm clip the robot cannot hold 0.6 m/s and slows to 0.586 m/s, where the drag is smaller. The
measured effect of each setting is in Failure analysis. A clip that grows with the command, $e_{max} + e_v |v_d|$, keeps
the protection at high speed and removes the limit where the drag is moderate (`Locomotion(e_max_v=...)`).

### Swing-leg bandwidth: choosing $K_{sw}$ and $D_{sw}$

A swing foot is a small mass on a spring and a damper, pulled along a moving reference. The mass is not the mass of the
foot: it is the leg's joint-space inertia as seen at the foot. The leg's joint-space dynamics with the base held still are
$M_{leg}\ddot q + h = \tau$, and the swing law is
$\tau = g_j + J^\top F + b\dot q$, where $g_j$ cancels gravity and $b\dot q$ cancels the joint damping. The foot acceleration
is $\ddot p = J\ddot q + \dot J\dot q$, so, ignoring the velocity-product terms,

$$ \ddot p = J M_{leg}^{-1} J^\top F \quad\Longrightarrow\quad \Lambda\,\ddot p = F, \qquad \Lambda = \big(J M_{leg}^{-1} J^\top\big)^{-1}. $$

$\Lambda$ (kg) is the inertia the foot shows to a force applied at it, the operational-space inertia. Khatib and Burdick
(1986) write the end-effector dynamics as $\Lambda(x)\ddot x + \mu + p = F$ (eq. (1)) and relate $\Lambda$ to the joint-space
inertia by $A(q) = J^\top \Lambda J$ for a non-redundant arm (eq. (3)). The Go2 leg is non-redundant (three joints, three
foot coordinates, $J$ square and invertible away from singularities), so eq. (3) inverts to
$\Lambda = J^{-\top} M_{leg} J^{-1} = (J M_{leg}^{-1} J^\top)^{-1}$, the expression above; the form with $M_{leg}^{-1}$ is
the one to compute, because it needs no $J^{-1}$ and stays finite when the leg is near full extension. Along a unit
direction $n$, a force $F = F_n n$ gives $n^\top\ddot p = (n^\top\Lambda^{-1}n)\,F_n$, so the mass seen along $n$ is
$m_n = 1/(n^\top \Lambda^{-1} n)$. With $e = p_{ref} - p$ and $F = K_{sw} e + D_{sw}\dot e$ the error obeys

$$ m\,\ddot e + D_{sw}\,\dot e + K_{sw}\,e = m\,\ddot p_{ref}, \qquad \omega_{sw} = \sqrt{K_{sw}/m}, \qquad
   \zeta = \frac{D_{sw}}{2\sqrt{K_{sw}\, m}}. $$

Two consequences follow. The error decays with the time constant $1/(\zeta\omega_{sw})$. The reference acceleration acts
as a forcing term: there is no feed-forward of $\Lambda\ddot p_{ref}$ in this controller, so a reference that brakes hard
leaves the foot behind and then lets it overshoot.

Worked example (`fundamental.swing_bandwidth`, FR at the standing pose): module 05's CRBA gives the leg block of $M$
(equal to `mj_fullM` to 3.8e-16), module 04 gives $J$, and $\Lambda$ has eigenvalues 0.27, 0.45 and 0.90 kg. The vertical
mass is $m_z$ = 0.536 kg; without the rotor inertia (MJCF `armature` 0.01 kg m² per joint) it would be 0.196 kg. The armature
is 61% of the knee's diagonal entry (0.0163 kg m²), so it nearly triples the mass the swing PD has to move. A rigid-body estimate without it
predicts a foot 2.7 times lighter, and gains chosen for a bandwidth on that estimate come out 2.7 times too soft.

| $K_{sw}$ (N/m), $D_{sw}$ (N s/m) | $\omega_{sw}$ (rad/s) | $\zeta$ | $1/(\zeta\omega_{sw})$ (ms) |
|---|---|---|---|
| 500, 12 (first prototype) | 30.5 | 0.37 | 89 |
| 1000, 20 (default) | 43.2 | 0.43 | 54 |
| 2000, 28 (tested below) | 61.1 | 0.43 | 38 |

Compare these with the reference. From the Bezier section, at $s$ = 0.9 the foot reference still descends at 0.81 m/s and
must stop in the last 20 ms. Its vertical acceleration at touchdown is $z''(1)/T_{sw}^2 = 32 h_{sw}/T_{sw}^2$ = 56 m/s²,
and that acceleration, if held, would sustain an error of $m a/K_{sw}$ = 0.536 × 56 / 1000 = 30 mm, larger than the 19 mm between
the touchdown aim and the resting height. Every gain in the table has a time constant 1.9 to 4.5 times longer than the 20 ms
braking window, so none of them can follow the braking: the foot arrives at speed. A 1-DOF simulation of this error
equation (same gains, 4 ms zero-order hold, ground ignored) predicts the vertical speed when the sphere first reaches the
floor (centre at 22 mm): 1.79 m/s for the soft gains aimed at 0, 1.66 m/s for the default aimed at −10 mm, 1.19 m/s for the
stiff gains aimed at +9 mm (`fundamental.swing_bandwidth.gains`).

The design rule that follows: to track a braking window $T_b$ you need $1/(\zeta\omega_{sw}) \lesssim T_b$, that is
$K_{sw} \gtrsim m/(\zeta T_b)^2$. For $T_b$ = 20 ms and $\zeta$ = 0.7 that is 0.536/(0.014)² = 2.7 kN/m with
$D_{sw}$ = 2 × 0.7 × √(2700 × 0.536) = 53 N s/m. That is stiff enough that a 4 ms control period starts to matter
($\omega_{sw}\Delta t$ = 0.28) and that friction loss and a foot that brushes a step will be fought hard. The cheaper fix is
feed-forward: add $\Lambda\ddot p_{ref}$ to $F$ and the forcing term disappears, so the gains only have to reject errors.
I did not implement it here; it is the first change I would make to this controller.

Expert notes. Two different numbers both get called "the effective mass", and on this leg they differ by a third.
$m_n = 1/(n^\top\Lambda^{-1}n)$ is the mass a force along $n$ meets when the foot is free to move in the other directions:
0.536 kg vertically. Khatib and Burdick's eq. (20), $m_u = u^\top\Lambda u$, is the mass when the foot is constrained to
move only along $u$, the other directions held by whatever force it takes: $\Lambda_{zz}$ = 0.710 kg here
(`fundamental.swing_bandwidth.stand.Lambda`). Always $1/(n^\top\Lambda^{-1}n) \le n^\top\Lambda n$, with equality only when
$n$ is an eigenvector of $\Lambda$. A swing PD with the same gain on all three axes holds $x$ and $y$ partly, so the true vertical
response sits between the two, and with $K_{sw}I$ and $D_{sw}I$ the error equation $\Lambda\ddot e + D_{sw}\dot e +
K_{sw}e = \Lambda\ddot p_{ref}$ splits exactly along the eigenvectors of $\Lambda$, one mode per eigenvalue (0.27, 0.45 and
0.90 kg: $\omega$ from 33 to 60.5 rad/s at the default gains). The 1-DOF model is the first-order version of that picture; it
is good enough to rank gains, and the timing comparison in Failure analysis shows how far it goes. $\Lambda$ changes along
the swing: 7 cm higher the vertical mass is 0.431 kg. With the base free the foot is
a little lighter still, because a push on the foot also moves the base. The derivation drops $\dot J\dot q$ and the Coriolis
terms, which grow with swing speed. Real legs add gearbox backlash and a torque bandwidth of their own. On hardware the touchdown speed
computed here is also what the foot and the IMU feel at every step, so it reaches the state estimator (module 11) as well
as the force tracking.

### Cost of transport

The dimensionless cost of transport (Gabrielli and von Kármán, 1950) is energy per unit weight and distance,

$$ \mathrm{CoT} = \frac{E}{m g\, d}, \qquad E = \int \max\Big(\sum_j \tau_j \dot q_j,\ 0\Big)\,dt. $$

$E$ counts the positive mechanical work of all joints together (one joint may feed another; no motor heat, no electronics).
In MuJoCo's semi-implicit Euler step $q_{k+1} = q_k + \Delta t\,\dot q_{k+1}$, so the work done by a torque held over the step
is $\tau_k \cdot \dot q_{k+1}\,\Delta t$, not $\tau_k \cdot \dot q_k\,\Delta t$ (which is what MuJoCo's
`actuator_force · actuator_velocity` gives). The two differ by 0.94% over the 0.5 m/s trot
(`intermediate.work_end_vs_start_velocity_rel`). The same integral of $b\,\dot q^2$ is the energy the joint damping
dissipates, which turns out to be most of $E$.

Which instant is right can be tested with the energy balance of the discrete step. Write the step as
$M(v_{k+1} - v_k) = \Delta t\,F$, where $F$ collects every generalised force held over the step (motors, gravity, Coriolis,
contacts and friction loss, and the joint damping, which MuJoCo's `Euler` integrator applies implicitly as $-b\,v_{k+1}$).
With $\Delta v = v_{k+1} - v_k$ and $M$ taken constant over one step,

$$ \tfrac12 v_{k+1}^\top M v_{k+1} - \tfrac12 v_k^\top M v_k = v_{k+1}^\top M \Delta v - \tfrac12 \Delta v^\top M \Delta v
   = \Delta t\, F\cdot v_{k+1} - \tfrac12 \Delta v^\top M \Delta v . $$

Gravity's term $\Delta t\,F_g\cdot v_{k+1}$ is minus the potential-energy change (the positions advance with $v_{k+1}$), and
the Coriolis forces do no work. Summed over the steps:

$$ \underbrace{\sum \Delta t\,\tau\cdot\dot q_{k+1}}_{\text{motor work}} = \Delta E + \underbrace{\sum \Delta t\, b\,\dot q_{k+1}^2}_{\text{damping}}
   - \underbrace{\sum \Delta t\, f_c\cdot v_{k+1}}_{\text{contacts, friction loss}} + \underbrace{\sum \tfrac12 \Delta v^\top M \Delta v}_{\text{Euler dissipation}} + r. $$

`energy_budget` (validate.py) evaluates every term from MuJoCo's state (`qfrc_constraint`, `mj_fullM`, `energy`) over 6 s
of the 0.5 m/s trot (`intermediate.energy_budget`): motor work 1714.3 J, damping 1555.4 J, contacts and friction loss
138.5 J, Euler dissipation 21.0 J, $\Delta E$ = −0.04 J. The residual is $r$ = −0.59 J, 0.034% of the work. The same balance
with $\tau\cdot\dot q_k$ leaves −16.8 J (0.99%). The CoT integral is the one that closes the books; the cheaper "power
equals MuJoCo's" check in the validation table cannot tell the two apart (see its row). The Euler dissipation, 1.2% of the
work, is energy the integrator itself removes, mostly at touchdowns where $\Delta v$ is large. Each step contributes $O(\Delta t^2)$ and there are $1/\Delta t$ steps per
second, so it is first order in the step (from the form; I did not vary the step), and a reader comparing CoT across simulators should expect differences of that size.

## Implementation

| Function (locomotion.py) | Equation / role |
|---|---|
| `Gait.phase`, `Gait.state`, `gaits()` | $\phi_i$, stance mask, $s_{st}$, $s_{sw}$; the three gaits of the table |
| `bezier`, `bezier_derivative` | $B(s)$ and $B'(s)$ by the Bernstein sum; checked against `scipy.interpolate.BPoly` |
| `swing_points`, `swing_ref` | degree-5 control points, $p_{ref}$ and $\dot p_{ref} = B'(s)/T_{sw}$ |
| `lip_stance`, `lip_neutral_offset`, `lip_deadbeat_gain` | closed-form LIP stance, $n$, $K^\*$; checked against `scipy.integrate.solve_ivp` |
| `raibert_foothold` | $p_f$ above |
| `Locomotion.__call__` | command integration with anti-windup (clip $e_{max} + e_v\|v_d\|$), PD wrench, schedule, swing PD, stance QP (`balance.solve_grf`) |
| `Locomotion.feet` | foot position, world Jacobian and velocity from module 04's `Leg` |

Design choices and why:

- Contact comes from the schedule, not from a sensor. It is the simplest thing that works and it isolates the controller
  from a contact estimator; the cost is visible in the force traces (a foot the schedule calls "stance" may still be in the
  air) and is measured as `contact_agreement`.
- The base state (position, velocity, orientation) is read from the simulator. This is a controller module; module 11
  replaces this with an estimate, and every number here is an upper bound on what an estimated state allows.
- 250 Hz control (`CTRL_DT` = 4 ms) for every run. Against 500 Hz on the 0.5 m/s trot the speed differs by 0.26 mm/s
  (`intermediate.rate_250_vs_500_speed_diff_mps`). The 500 Hz run took 2.51 times as long in wall time in the latest run,
  at load average 36 (`intermediate.rate_wall_ratio_500_over_250`, `rate_load_average`); earlier runs of the same script
  recorded 1.5 at load 52 and 2.24, so treat the wall-time ratio as load-dependent, not as a property of the controller.
  A quick sanity check: the physics step is 2 ms in both runs and only the controller runs twice as often, so the ratio
  cannot exceed 2 on an idle machine; 2.51 means the load changed between the two runs.
- The swing target is recomputed every tick (the Raibert term uses the current velocity) and the Bezier curve is rebuilt
  from the stored lift-off point, so a late change of target bends the curve instead of jumping the reference.
- Touchdown is aimed 10 mm into the floor (`z_td` = −0.01 m, sphere centre; the resting centre sits at +9 mm, module 03).
  The reason is in the touchdown sweep below: aiming at the resting height leaves the foot short of the ground when the
  schedule switches to stance.
- Swing gains $K_{sw}$ = 1000 N/m, $D_{sw}$ = 20 N s/m: $\omega_{sw}$ = 43 rad/s and $\zeta$ = 0.43 on the 0.536 kg vertical foot
  mass (Theory, swing-leg bandwidth). The first prototype's 500 and 12 have a 89 ms time constant and landed late every step
  (the "soft swing" rows of the touchdown tables). The bandwidth estimate says even the default is too slow for the 20 ms
  braking window, and the stiffer 2000, 28 is the best variant measured for mid-stance force (Failure analysis).
- `b dq` cancels the MJCF joint damping. It is the right thing for force tracking and the wrong thing for attitude and
  energy; see the ablations.

Tuning order that worked, and that I would use again: (1) stand gait only, check that commanded and measured foot forces
agree to a newton (module 08); (2) one foot lift with a CoM shift, slow, to check the swing loop alone; (3) trot in place,
look at a single foot's commanded and measured normal force over three cycles before looking at anything else; (4) trot at
low speed; (5) raise speed until a criterion breaks, and find which force or torque limit is active when it does.

Sign and frame conventions that cost time: MuJoCo's `qvel[3:6]` is the base angular velocity in the body frame
(`w_world = R @ qvel[3:6]`), the commands are in the heading frame (yaw only), and `sim.foot_forces` returns the force on the
foot, so a standing foot has positive $f_z$. Velocity metrics are taken in the heading frame: in a turn the world-frame
$v_x$ means nothing.

## Experiment

```bash
DISPLAY=:0 MUJOCO_GL=glfw .venv-modules/bin/python modules/m09_locomotion/validate.py   # 377 s in my run, see below
OMP_NUM_THREADS=1 .venv-modules/bin/python -m pytest -q modules/m09_locomotion          # 10 tests, 40 s, see below
.venv-modules/bin/python modules/m09_locomotion/validate.py --marginal   # no-clip windup trial only, adds the QP's marginal gain (Failure analysis)
```

Every trial: `place_on_ground`, 0.5 s under the stand gait, then the gait starts at $t$ = 0 with its cycle aligned to that
instant. Commands are rate-limited to 1 m/s² and 2 rad/s². No randomness: the simulation is deterministic and the only
random numbers are the 1000 Bezier test curves (seed 0). The latest run took 377 s (`wall_time_s`) at a load average of
35 at the start and 23 at the end (`load_average_*`, 1-minute values); an earlier run took 973 s, about 10 minutes of it
waiting for the shared render lock. Rerunning gave the same numbers to the last digit for every check; only wall times
change.

The tests must run in under 60 s on one core (MODULE_SPEC). Single-threaded, they took 39.7 s wall and 40.2 s CPU at a
load average of 24 to 25; with the default BLAS threads 39.6 s at load 25 to 28. An independent run of the earlier version
took 61.4 s at load 35, so the budget was gone under load. Three changes bought the margin without touching a threshold:
the scheduler check samples the gait on a time vector instead of 400000 Python calls (3.9 s to 0.1 s, identical results),
the walk test measures 2.4 s (two walk cycles) instead of 5 s, and the lateral test uses 2.0 s levels measured over the last
1.2 s. I also tried a 3 s arc in the turn test; the radius fitted over 1 s of arc missed by 13% (fail), because 0.5 rad of
arc carrying the 5 Hz step oscillation does not pin the centre, so that test keeps its 4 s arc. Under heavier load the
time still grows; quote it with the load.

| Level | Trial | Measured |
|---|---|---|
| fundamental | scheduler on 200000 samples over 10 walk and 30 trot cycles; 1000 random Bezier curves; LIP map for 3 initial states | duty, pairs, feet down; curve and derivative against scipy; LIP against `solve_ivp` |
| fundamental | swing-foot inertia $\Lambda$ of FR from module 05's CRBA and module 04's $J$ (standing and 7 cm higher); 1-DOF PD model of the swing for three gain pairs | $m_z$, $\omega_{sw}$, $\zeta$, predicted contact timing and speed |
| fundamental | stand 2 s; lift FL: CoM shifted 6 cm toward the centroid of the other three feet over 1 s, 1.5 s swing to an 8 cm apex, shift back | height and tilt; apex, tripod margin, foot force while up |
| intermediate | walk at 0.15 m/s for 7 s; trot in place 4 s; trot at 0.5 m/s for 8 s (also at 500 Hz for 5 s) | speed, height, roll, pitch, commanded vs MuJoCo forces, scheduled vs measured contact, energy budget of the 0.5 m/s trot |
| advanced | trot staircases, 2.5 s per level, mean over the last 1.5 s: $v_x$ = 0.2 to 1.5 m/s; $v_x$ = −0.2, −0.4; $v_y$ = ±0.2, ±0.3; $\omega_z$ = ±0.5, ±1.0, ±1.5 | tracking, oscillation, CoT, energy budget, torque saturation |
| advanced | 90° turn at 0.8 rad/s, then an arc at 0.4 m/s and 0.5 rad/s for 8 s | final yaw, fitted radius against $v/\omega_z$ |
| advanced | ablations at 0.8 m/s, 5 s each; touchdown variants in place and at 0.5 m/s, 3.5 s each (measured over the last 2.5 s); point feet (`condim` 3) in place and at 0.6 m/s | speed, roll, force errors, CoT; contact agreement and contact timing |
| advanced | windup trial: forward staircase 0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.5, back to 0.4 m/s (2.5 s per level), with the default 5 cm clip, without a clip, and with a clip of 5 cm + 0.05 s × $\|v_d\|$ | speed, mean, max and slope of $\|p_d - p\|$ per level; forces per level; at 0.6 m/s every stance QP of the window re-solved with parts of the wrench removed (`qp_force_budget`) |
| advanced | module 08's QP on the nominal-pose feet, one diagonal and four feet, asked for the forward force measured at 0.6 m/s (`diagonal_qp_check`) | delivered forward force against the closed form of Theory |
| exploration | added after the pre-registered run, no check attached: two more touchdown variants (aim 0 with the force-cap ramp, and a ramp over 30% of stance), and the 8 s trot at 0.5 m/s with the ramp (`intermediate.trot_ramp_0.15`) | the three touchdown criteria |

## Validation

| Level | Check | Measured | Acceptance | Result | `results.json` key |
|---|---|---|---|---|---|
| fundamental | scheduled duty against β, max over legs and gaits, 200000 samples | 1.50e-05 | < 1.00e-04 | pass | `gait_duty_err_max` |
| fundamental | trot samples where FL ≠ RR, FR ≠ RL or FL = FR | 0 | <= 0 | pass | `trot_pair_violations` |
| fundamental | walk, fewest feet scheduled down | 3 | >= 3 | pass | `walk_min_feet_down` |
| fundamental | Bezier curve against `scipy.interpolate.BPoly`, 1000 curves, max | 8.88e-16 m | < 1.00e-12 m | pass | `bezier_vs_scipy_max_m` |
| fundamental | B'(s) against `BPoly.derivative()`, max | 5.33e-15 m | < 1.00e-10 m | pass | `bezier_deriv_vs_scipy_max` |
| fundamental | horizontal swing against `sim.min_jerk`, max | 2.78e-16 m | < 1.00e-12 m | pass | `swing_xy_vs_minjerk_max_m` |
| fundamental | swing speed at lift-off and touchdown, max | 0 m/s | < 1.00e-12 m/s | pass | `swing_end_speed_max_mps` |
| fundamental | curve at s = 1/2 against the apex formula | 1.39e-17 m | < 1.00e-12 m | pass | `swing_apex_err_m` |
| fundamental | closed-form LIP stance against `solve_ivp` (rtol 1e-12), max | 9.94e-14 m, m/s | < 1.00e-08 m, m/s | pass | `lip_closed_vs_ivp_max_m` |
| fundamental | speed change over a stance with the foot at the exact neutral point | 2.78e-17 m/s | < 1.00e-12 m/s | pass | `lip_neutral_speed_change_max` |
| fundamental | speed error after one stance with the deadbeat gain | 5.55e-17 m/s | < 1.00e-12 m/s | pass | `lip_deadbeat_residual_max` |
| fundamental | stand gait, mean base height against target, 1.5 s | 4.97e-05 m | < 0.005 m | pass | `stand_height_err_m` |
| fundamental | stand gait, max tilt | 0.0109 ° | < 0.5 ° | pass | `stand_tilt_max_deg` |
| fundamental | lifted FL, peak height against the swing apex | 9.99e-04 m | < 0.01 m | pass | `lift_height_err_m` |
| fundamental | one-foot lift, max tilt | 1.04 ° | < 3 ° | pass | `lift_tilt_max_deg` |
| fundamental | one-foot lift, min CoM margin in the tripod (module 08 `margin`) | 0.0322 m | > 0.02 m | pass | `lift_margin_min_m` |
| fundamental | lifted FL, max measured force, middle 80% of the swing | 0.22 N | < 1 N | pass | `lift_swing_force_max_N` |
| intermediate | walk 0.15 m/s, |mean speed − command| / command | 0.00123 | < 0.1 | pass | `walk_speed_err_rel` |
| intermediate | walk, fraction of ticks with ≥ 3 feet loaded (MuJoCo fz > 1 N) | 0.809 | > 0.9 | missed | `walk_three_down_frac` |
| intermediate | trot in place 4 s, horizontal drift | 0.0064 m | < 0.05 m | pass | `trot_place_drift_m` |
| intermediate | trot in place, base height std | 0.00123 m | < 0.005 m | pass | `trot_place_height_std_m` |
| intermediate | trot in place, max of roll and pitch std | 0.249 ° | < 1 ° | pass | `trot_place_tilt_std_deg` |
| intermediate | trot 0.5 m/s, |mean speed − command|, 6 s | 3.79e-04 m/s | < 0.05 m/s | pass | `trot_speed_err_mps` |
| intermediate | trot 0.5 m/s, fz commanded against MuJoCo, middle half of stance, RMS | 8.57 N | < 5 N | missed | `trot_force_mid_rms_N` |
| intermediate | trot 0.5 m/s, fz commanded against MuJoCo, whole stance, RMS | 13.2 N | < 15 N | pass | `trot_force_all_rms_N` |
| intermediate | trot 0.5 m/s, scheduled = measured contact, fraction of foot-ticks | 0.89 | > 0.9 | missed | `trot_contact_agreement` |
| intermediate | trot 0.5 m/s, mean speed at 250 Hz against 500 Hz | 2.59e-04 m/s | < 0.02 m/s | pass | `rate_250_vs_500_speed_diff_mps` |
| advanced | $v_x$ ∈ {−0.4 … 0.8}: max of error − (0.05 + 0.1 |v|) | -0.0679 m/s | <= 0 m/s | pass | `sweep_vx_max_excess_upto_0.8_mps` |
| advanced | $v_y$ ∈ {±0.2, ±0.3}: max of error − band | -0.0281 m/s | <= 0 m/s | pass | `sweep_vy_max_excess_mps` |
| advanced | $\omega_z$ ∈ {±0.5, ±1, ±1.5}: max error | 0.00961 rad/s | < 0.1 rad/s | pass | `sweep_wz_max_err_radps` |
| advanced | trot 0.6 m/s, base height peak-to-peak | 0.00483 m | < 0.02 m | pass | `osc_height_ptp_0.6_m` |
| advanced | trot 0.6 m/s, roll peak-to-peak | 7.06 ° | < 8 ° | pass | `osc_roll_ptp_0.6_deg` |
| advanced | trot 0.6 m/s, pitch peak-to-peak | 0.577 ° | < 3 ° | pass | `osc_pitch_ptp_0.6_deg` |
| advanced | Σ τ q̇_k against `actuator_force · actuator_velocity`, every step, max rel. A bookkeeping check only: `actuator_force` is the clipped `ctrl` and `actuator_velocity` is $\dot q_k$ (gear 1), so it holds by construction and does not test the $\tau\cdot\dot q_{k+1}$ integral of the CoT; the energy budget (Theory, cost of transport) does, residual 0.034% (`intermediate.energy_budget`, no threshold set before the run) | 0 | < 1.00e-09 | pass | `power_own_vs_mujoco_max_rel` |
| advanced | cost of transport at 0.6 m/s (positive joint work) | 3.7 | < 2 | missed | `cot_0.6` |
| advanced | 90° turn in place, final yaw error | 0.0337 ° | < 5 ° | pass | `turn90_final_err_deg` |
| advanced | arc 0.4 m/s, 0.5 rad/s: fitted radius against 0.8 m | 0.0158 | < 0.1 | pass | `arc_radius_err_rel` |
| advanced | fx RMS error, b = 0 over b = 2, at 0.8 m/s | 3.27 | > 2 | pass | `ablation_damping_force_ratio` |
| advanced | no position term: 0.8 m/s − mean speed | 0.161 m/s | > 0.05 m/s | pass | `ablation_velocity_only_shortfall_mps` |

Figures:

![Block diagram of one control tick](figures/block_diagram.png)

*One 4 ms tick. The scheduler's stance mask goes to the GRF QP (which feet may push) and to the legs (which follow the
swing law); the swing progress $s_{sw}$ drives the foothold and the Bezier reference. The body PD does not see the mask: it
asks for one wrench whatever the feet are doing. Both leg laws add $b\dot q$, which cancels the MJCF joint damping; the
ablations show that this one term sets most of the roll and the energy. The state comes back from the simulator (module 11
replaces it with an estimate).*

![Gait diagram: scheduled stance (amber) against MuJoCo contact (grey) for the walk and the trot](figures/gait_diagram.png)

*Two cycles of each gait: the walk at 0.15 m/s (`walk_trial`) and the trot in place (`trot_place_trial`, not the 0.5 m/s
run). Amber: what the scheduler says. Grey: when MuJoCo's normal force on that foot exceeds 1 N (simulator ground truth,
grey as in every figure of this module). In the trot the grey bars start before and end after the amber ones: early touchdown (the foot is aimed into the floor) and
late lift-off (the foot rests 13 mm into the soft floor and the swing curve needs 24 ms to lift it that far). In the walk one stance foot loses
contact in the middle of its stance: FL drops out while RR swings, FR while RL swings (Failure analysis).*

![Swing curve, its velocities and the LIP step-to-step factor](figures/swing_and_lip.png)

*Left: the degree-5 swing curve and its control polygon (the convex-hull property keeps the curve inside it). Middle: the
horizontal speed peaks at mid swing, the vertical speed passes through zero at the apex. Right: the LIP velocity-error
factor per step against the foothold gain, with the deadbeat gain, $\sqrt{h/g}$ and the stability limit.*

![Velocity tracking](figures/velocity_tracking.png)

*Left: forward staircase, commanded (amber) and MuJoCo's base speed (grey); the shaded windows are the averages plotted on
the right. Middle and right: achieved against commanded (grey: simulator measurement), with the acceptance band. A healthy
trace oscillates at the step frequency, 5 Hz (two stances per 0.4 s cycle), centred on the command. From 0.6 m/s the centre
sits below the command: the 5 cm position clip has saturated against the swing-foot drag (Failure analysis). Without the
clip the same staircase reaches 0.601 m/s at 0.6 and 0.799 m/s at 0.8 (`advanced.windup`).*

![Oscillation and cost of transport against speed](figures/oscillation_cot.png)

*Peak-to-peak height and attitude, and the cost of transport, against achieved speed. Roll grows almost linearly with
speed (7.06° at 0.6 m/s, `osc_roll_ptp_0.6_deg`) while pitch stays below 1.4° (0.58° at 0.6 m/s): the diagonal roll mode is the one the trot
excites. In the right panel the dashed curve (work into joint damping) sits just under the solid one at every speed, so
the cost of transport is set by the MJCF damping, not by the gait (3.70 at 0.6 m/s, `cot_0.6`). A controller that wastes
work on the gait itself would open a gap between the two curves.*

![Commanded and MuJoCo normal force of one foot in the trot in place, two touchdown settings, and the 0.5 m/s trade-off](figures/force_tracking.png)

*Left and middle: FR normal force over three cycles of the trot in place (`touchdown_sweep`), commanded (amber) and
MuJoCo's (grey). The titles give the RMS and the peak over the whole 2.5 s window; the plotted 1.2 s holds peaks up to
258 N. Right: the 0.5 m/s touchdown variants in the plane of two of the three touchdown criteria (dots: aim and gain
variants; open squares: force-cap ramp). Moving the touchdown aim walks along the grey line from "contact agrees, force
does not" to the reverse, and no aim reaches the shaded pass region. The ramp moves off that line: the default aim with
the cap ramped over 15% of stance (arrow) lands inside the region, at 14.7 N and 0.905. The third criterion, the
mid-stance RMS, is not on this plot; that variant still misses it (8.5 N against 5 N).*

![Ablations at 0.8 m/s](figures/ablations.png)

*One design choice removed per row, at 0.8 m/s (`advanced.ablations`). Read the roll and force columns together. $b$ is the
gain of the controller's $b\dot q$ term, which cancels the MJCF joint damping, so b = 0 leaves that damping in the legs. It
cuts the roll from 8.98° to 0.88° but raises the forward-force error from 6.1 to 20.1 N, so the passive joint damping is the
only damping the diagonal roll mode has. Tripling the Raibert gain (k × 3, past the LIP stability limit) more than doubles
the roll (22.9°); removing the position term costs 0.11 m/s of speed.*

![Lifting one foot: foot height, tripod margin, CoM path](figures/lift_one_foot.png)

*Left: FL foot height against the commanded apex (grey against dashed amber; the apex is reached to 1.0 mm,
`lift_height_err_m`) and the static margin of the tripod (green, right axis), with a minimum of 32.2 mm
(`lift_margin_min_m`). Right: the CoM's ground track moves into the tripod before the foot lifts. A broken shift shows up as a
margin that touches zero at lift-off: without the shift it would be −2.8 mm (`lift_margin_unshifted_m`).*

![Turning in place and on an arc](figures/turning.png)

*Left: the base path on the arc and the circle fitted to it, radius 0.787 m against the commanded 0.8 m
(`arc_radius_m`, 1.6% error). Right: integrated command and MuJoCo yaw lie on top of each other through the 90° turn in
place (final error 0.034°, `turn90_final_err_deg`) and the arc. A heading drift would show as the two curves separating
with time.*

Videos (amber discs: Raibert targets of the swing feet; green discs: stance feet; amber arrow: commanded velocity; grey
arrow: MuJoCo's base velocity):

[![Trot at 0.5 m/s](media/trot.png)](media/trot.mp4) [trot at 0.5 m/s, 8 s](media/trot.mp4)

[![Turn in place and arc](media/turn.png)](media/turn.mp4) [90° turn in place, then an arc of radius 0.8 m](media/turn.mp4)

[![Walk](media/walk.png)](media/walk.mp4) [walk (duty 0.75) at 0.15 m/s](media/walk.mp4)

[![Lift one foot](media/lift_one_foot.png)](media/lift_one_foot.mp4) [CoM shift and one-foot lift](media/lift_one_foot.mp4)

## Failure analysis

35 of 39 pre-registered checks pass. The four misses are below, each with the measurement that explains it, with one
limit that passes its check but caps the robot (the speed shortfall above 0.6 m/s), followed by the experiments that taught
me the most and the mistakes I made on the way.

### Missed: the forces at touchdown are not the forces the QP asked for

`trot_force_mid_rms_N` is 8.57 N against 5 N and `trot_force_all_rms_N` 13.2 N (passes, < 15 N), measured on the 8 s trot
at 0.5 m/s (`intermediate.trot_forces`); the peak measured force in that run is 149 N against at most 92 N commanded. The
force figure shows the mechanism on the trot in place (`touchdown_sweep`, FR), where it is easier to see. In the middle
panel, the default configuration: at the scheduled touchdown the QP asks for 58 N, MuJoCo produces a double peak of up to
125 N within about 10 ms, the force then dips to about 40 N and rings for roughly 60 ms (read off the figure) before
settling within a few newtons of the command. Mid stance is clean; the ringing reaches into the middle half of the stance,
and that is what the criterion catches.

My first controller was much worse, and the left panel shows it (trot in place, swing gains 500 N/m and 12 N s/m,
touchdown aimed at the floor). The foot was still 31 mm up (sphere centre, mean over the touchdowns) when the schedule
switched to stance, and MuJoCo's contact started 5 ms after the schedule. The stance law $\tau = g_j - J^\top f$ then applied
89 N worth of torque to a leg with nothing under it; the calf accelerated downward and hit the floor at up to 279 N, fz RMS
45.4 N (`advanced.touchdown["0.0 m/s"]`). The swing-leg bandwidth section predicts this: with a 89 ms time constant the
foot cannot follow a reference that brakes in 20 ms.

Touchdown variants, 3.5 s each, measured over the last 2.5 s. "Contact lead" is the mean time by which MuJoCo's contact
(fz > 1 N) precedes the scheduled touchdown on FR; positive is early. It is quantised to the 4 ms control tick.

| Variant | in place: fz RMS stance / mid (N) | in place: peak (N) | in place: contact lead (ms) | 0.5 m/s: fz RMS stance / mid (N) | 0.5 m/s: contact agreement | 0.5 m/s: contact lead (ms) | 0.5 m/s: mean fz on "swing" feet (N) |
|---|---|---|---|---|---|---|---|
| soft swing (500, 12), aim at 0 | 45.4 / 15.1 | 279 | −5.1 | 40.4 / 14.1 | 0.962 | −1.1 | 2.1 |
| aim at +9 mm (resting height) | 29.4 / 10.6 | 191 | 6.9 | 21.5 / 8.7 | 0.926 | 14.9 | 5.9 |
| aim at 0 | 24.6 / 9.1 | 176 | 10.9 | 17.2 / 8.7 | 0.907 | 18.9 | 9.0 |
| aim at −10 mm (default) | 18.3 / 8.4 | 144 | 18.9 | 14.2 / 8.7 | 0.893 | 22.9 | 12.1 |
| aim at −20 mm | 14.1 / 7.8 | 139 | 22.9 | 12.8 / 8.7 | 0.876 | 26.9 | 15.1 |
| −10 mm, fz cap ramped over 15% of stance | 18.4 / 7.7 | 125 | 18.9 | 14.7 / 8.5 | 0.905 | 22.9 | 11.6 |
| stiff swing (2000, 28), aim at +9 mm | 12.9 / 6.2 | 130 | 18.9 | 12.4 / 5.1 | 0.892 | 26.9 | 8.5 |
| aim at 0, fz cap ramped over 15% (added later) | 23.5 / 8.4 | 119 | 14.9 | 17.2 / 8.4 | 0.920 | 18.9 | 8.3 |
| −10 mm, fz cap ramped over 30% (added later) | 19.7 / 7.4 | 126 | 18.9 | 16.0 / 7.2 | 0.910 | 22.9 | 11.3 |

Source: `advanced.touchdown["0.0 m/s"]` and `advanced.touchdown["0.5 m/s"]`. The last two rows were added after the
pre-registered run, once the ramp row turned out to sit inside the pass region of the force figure; they carry no check. The 0.5 m/s default row differs a little
from the headline numbers (0.893 against 0.890, 14.2 against 13.2 N) because the run is shorter (2.5 s window against 6 s).

What the table says, read at 0.5 m/s, where the criteria are set:

- The touchdown aim trades two criteria against each other. Moving it from −10 to +9 mm raises the contact agreement from
  0.893 to 0.926, which passes the 0.90 threshold, and raises the whole-stance force RMS from 14.2 to 21.5 N, which fails
  the 15 N threshold. Aiming lower does the reverse. The right panel of the force figure plots this line; no aim reaches
  the region where both pass.
- The mid-stance RMS, the criterion that is missed, does not depend on the aim at all at 0.5 m/s: 8.7 N for every aim
  from +9 to −20 mm. It depends on the swing gains. The stiff swing, whose time constant is 38 ms instead of 54 ms, gives
  5.1 N (the best of all variants, still above 5 N) and 12.4 N over the whole stance; its contact agreement, 0.892, misses.
- The force-cap ramp breaks that trade. The ramp limits $f_z$ to $f_{z,max}\min(s_{st}, 1 - s_{st})/0.15$ near touchdown
  and lift-off (never below 5% of the cap), so the QP stops asking a foot that may not be down yet for its full share. At
  the default aim it raises the contact agreement from 0.893 to 0.905, which passes, and moves the whole-stance RMS from
  14.2 to 14.7 N, which still passes, for 0.010 m/s of speed (0.4891 against 0.4990 m/s). It is the only variant inside the
  pass region of the force figure. On the full 8 s trial that the checks use (`intermediate.trot_ramp_0.15`, window 2 to
  8 s) it gives 0.905 agreement, 13.6 N whole stance, 8.40 N mid stance and 0.490 m/s, against 0.890, 13.2 N, 8.57 N and
  0.4996 m/s for the default: two of the three touchdown criteria pass instead of one. So the touchdown misses are not a
  single-parameter trade along the aim; the aim and the ramp act on different things (where the foot is when the schedule
  switches, and how much load the QP puts on it in that instant).
- The ramp does not fix the mid-stance RMS (8.5 N), and pushing it further costs speed and force tracking: over 30% of the
  stance it gives 0.910 agreement but 16.0 N whole-stance RMS (fails) and 0.455 m/s; with the aim at 0 it gives 0.920 but
  17.2 N. Both rows were added after the run to see whether the ramp alone could pass everything; it cannot. In place the
  ramp lowers the peak (144 to 125 N) and leaves the whole-stance RMS where it was (18.3 against 18.4 N).

I kept the defaults and the thresholds as they were set before the run; picking the variant that passes after seeing these
numbers would tune the controller on its own test. What the ramp at 15% would change, from the 8 s trial: `trot_contact_agreement` would pass, `trot_force_all_rms_N` and
`trot_speed_err_mps` would still pass, and `trot_force_mid_rms_N` would still miss. I did not rerun the sweeps, the walk or
the ablations with the ramp as the default, so the count over all 39 checks with the ramp is not measured.
The mid-stance miss is real: with a clock-driven contact switch and no feed-forward in the swing, this controller cannot
meet all three touchdown criteria at 0.5 m/s with any setting tried, and the stiff swing, the best for mid stance at 5.1 N,
misses the agreement instead.
What would fix it, untested here: feed-forward $\Lambda\ddot p_{ref}$ in the swing law (Theory), switching to stance on
measured contact instead of on the clock (a contact estimate, modules 06 and 11), including the leg's inertia in the stance
torque, or giving the trot a short double-support phase (duty above 0.5) so the load changes legs over tens of
milliseconds instead of one tick.

The 1-DOF bandwidth model of Theory gets the order of the contact timing right and its size wrong. Predicted lead
(`fundamental.swing_bandwidth.gains`, time at which the sphere centre first reaches 22 mm) against measured lead:

| Gains, aim | predicted lead (ms) | measured, in place (ms) | measured, 0.5 m/s (ms) |
|---|---|---|---|
| 500, 12, aim 0 | 12.8 | −5.1 | −1.1 |
| 1000, 20, aim +9 mm | 21.6 | 6.9 | 14.9 |
| 1000, 20, aim 0 | 27.4 | 10.9 | 18.9 |
| 1000, 20, aim −10 mm | 33.0 | 18.9 | 22.9 |
| 2000, 28, aim +9 mm | 25.2 | 18.9 | 26.9 |

The model orders the variants almost right and gets the size of the aim's effect roughly right. Per step of the aim it
predicts 5.8 ms for +9 → 0 mm and 5.6 ms for 0 → −10 mm, that is 6.4 and 5.6 ms per 10 mm; measured, the same steps move
the contact by 4.0 and 8.0 ms in place and by 4.0 and 4.0 ms at 0.5 m/s. In place it is 6 to 18 ms too early, and most for
the softest gains. My suspect, not isolated: the
model starts the foot on the reference at lift-off, while the real foot is still loaded for the first tenth of the swing
(`swing_loaded_by_decile[0]` = 1.0 in `intermediate.trot_forces`), so it starts late with an error that a softer PD takes
longer to remove. The lesson I take from it: a one-line bandwidth estimate is good for choosing the order of magnitude of
a gain and for ranking options; the timing itself has to be measured.

### Missed: scheduled and measured contact agree on only 89% of foot-ticks

`trot_contact_agreement` is 0.890 against 0.90. `swing_loaded_by_decile` (`intermediate.trot_forces`) splits the swing
into tenths: the foot carries load in 100% of the first tenth, 20% of the ninth and 100% of the last. The last two are the
touchdown aim above, and the 0.5 m/s touchdown table shows the trade: aiming at +9 mm passes this criterion (0.926) and
fails the whole-stance force criterion (21.5 N). The force-cap ramp passes both (0.905 and 14.7 N, previous section); it is
not the default because it was not the controller registered before the run. The first is late lift-off, and the swing curve predicts it: the foot rests
13 mm into the soft floor (module 03), and $z(s) = 16 h_{sw} s^2 (1-s)^2$ with $h_{sw}$ = 0.07 m only reaches 13 mm at
$s$ = 0.122, 24 ms into a 0.2 s swing, before any tracking lag. At 0.8 m/s and above the foot is also loaded in 60 to 80%
of the second tenth: the trailing foot is dragged forward on the ground. That drag shows up in the force budget of the
speed sweep (`advanced.sweep_vx[*].forces`):

| Command (m/s) | net fx commanded by the QP (N) | fx measured on stance feet (N) | fx measured on "swing" feet (N) | measured net (N) |
|---|---|---|---|---|
| 0.2 | 12.2 | 5.7 | −5.7 | 0.0 |
| 0.6 | 15.3 | 10.1 | −10.0 | 0.1 |
| 1.0 | 19.5 | 13.2 | −13.2 | 0.0 |
| 1.5 | 27.7 | 14.6 | −15.8 | −1.2 |

In steady trotting the net horizontal force is zero, as it must be. The forward force the PD asks for exists to overcome
feet that the schedule calls swing but that are still on the floor, and the stance feet deliver 47 to 68% of what the QP
commands (5.7/12.2 = 0.47 at 0.2 m/s, 10.1/15.3 = 0.66, 13.2/19.5 = 0.68, 14.6/27.7 = 0.53 at 1.5 m/s).

### Limit: the speed shortfall above 0.6 m/s is the position clip

The forward speed falls short from 0.6 m/s on (0.586 at 0.6, 0.751 at 0.8, 0.902 at 1.0, 1.236 at 1.5 m/s, the first level
outside the band; `advanced.sweep_vx`), and the position error sits on its 5 cm clip for 97 to 100% of the window
(`pos_clamp_frac`). The chain, with the anti-windup derivation of Theory: the swing-foot drag needs a steady forward force;
only the position term can supply it; the force it can ask for is capped at $m\omega_{n,x}^2 e_{max}$ = 27.4 N; at 0.6 m/s
the drag needs a little more than the cap allows, so the robot slows until the drag matches what 5 cm can buy. The cause is
the clip saturating against the drag, not the drag alone. The windup trial (`advanced.windup`) separates the two:

| Command (m/s) | 5 cm clip (default): speed / mean $\|p_d - p\|$ | no clip: speed / mean error / error slope | 5 cm + 0.05 s × $\|v_d\|$: speed / mean error |
|---|---|---|---|
| 0.2 | 0.200 / 30.6 mm | 0.200 / 30.6 mm / 0.1 mm/s | 0.200 / 30.6 mm |
| 0.4 | 0.401 / 43.6 mm | 0.401 / 43.6 mm / −0.8 mm/s | 0.401 / 43.6 mm |
| 0.6 | 0.586 / 50.2 mm | 0.601 / 56.9 mm / −0.9 mm/s | 0.601 / 56.9 mm |
| 0.8 | 0.751 / 50.3 mm | 0.799 / 73.5 mm / 0.3 mm/s | 0.799 / 73.5 mm |
| 1.0 | 0.902 / 50.5 mm | 0.994 / 110.5 mm / 2.5 mm/s | 0.981 / 100.2 mm |
| 1.2 | 1.046 / 50.5 mm | 1.186 / 178.2 mm / 15.8 mm/s | 1.125 / 110.3 mm |
| 1.5 | 1.236 / 50.7 mm | 1.433 / 366.2 mm / 64.2 mm/s | 1.310 / 125.4 mm |
| back to 0.4 | 0.399 / 37.3 mm | 0.481 / 68.0 mm / −60.5 mm/s | 0.411 / 41.2 mm |

Up to 0.8 m/s the error without the clip is steady (slope below 1 mm/s), 5.7 cm at 0.6 and 7.3 cm at 0.8 m/s, and the
speed is on the command; the drag needs an error a little above 5 cm and the clip forbids it. Windup appears only above
1.0 m/s: at 1.5 m/s the unclipped error grows by 64 mm/s, 17.7% of the joint-ticks are at a torque limit, and roll reaches
33.8° peak to peak. On the step back down to 0.4 m/s the stored error made the robot run at 0.481 m/s, 20% fast, while
the target caught up. The speed-scaled clip keeps the first and avoids the second: on the command up to 0.8 m/s, inside the
band at every level up to 1.5 m/s, error steady at every level, and 0.411 m/s on the step back. The same comparison at
0.8 m/s is in the ablation figure (rows "e_max = inf" and "e_max = 5 cm + 0.05 s |v|": 0.800 m/s against 0.753 m/s).
Speed is not free: at 0.8 m/s the roll peak-to-peak rises from 8.98° to 10.6° and the CoT from 3.92 to 4.02
(`advanced.ablations`); my reading is that the faster trot pumps the diagonal roll mode harder, as the speed sweep shows. I left the default clip at
5 cm so that the pre-registered numbers stay those of the controller that was registered; for a robot that must reach
0.8 m/s I would ship the speed-scaled clip.
The windup trial was added later, so that the anti-windup text is backed by a run.

The stance QP halves the forward force the PD asks for, and the stance feet receive about a third of it (10.3 of 30.8 N);
the windup trial stores each step of that loss. At 0.6 m/s without the clip (`advanced.windup["e_max = inf (no clip)"][2]`) the position
term asks for 31.0 N along the heading (`pos_term_fx_N`, $m\,\omega_{n,x}^2$ times the mean forward error) and the whole
wrench for 30.8 N (`qp_budget.asked_Fx_N`; the velocity term is −0.2 N because the robot runs about 1 mm/s fast). The stance
QP commands 15.4 N (`forces.net_fx_cmd_N`), and the stance feet deliver 10.3 N in MuJoCo (`forces.stance_fx_meas_N`);
the feet the schedule calls swing take −10.2 N, which is the drag. To find where the QP's half goes, `qp_force_budget`
re-solves each of the 375 stance QPs of the window with one part of the request removed at a time:

| Step (order matters) | net fx from the QP (N) | lost in this step (N) |
|---|---|---|
| asked by the PD wrench | 30.8 | |
| nominal-pose feet, no moment or lateral request (the closed form of Theory) | 24.4 | 6.5 |
| the feet where they actually are (CoM on average 24.5 mm off the stance line, against 0.55 mm at the nominal pose) | 21.2 | 3.1 |
| plus the lateral force request | 19.9 | 1.3 |
| plus the attitude moment request (mean pitch request +1.95 N m), which is the QP as run | 15.4 | 4.6 |

Source: `qp_budget` (`nominal_feet_N`, `moment_lateral_zero_N`, `moment_zero_N`, `qp_N`, `line_offset_m`,
`asked_My_Nm`). Re-solving without the torque-limit rows gives the same 15.4 N (`friction_only_N`), so no joint limit is
involved at this speed. The first step is the two-foot geometry of Theory and accounts for a fifth: the separate check
`advanced.diagonal_qp_check` puts module 08's QP on the nominal FL–RR feet and gets 24.3 of 30.8 N (0.790), against 0.794
from the closed form and 0.999 on four feet. The rest is the stance itself. When the feet sit 24.5 mm off the line through
the CoM, the vertical forces that carry the weight also make a moment about that line, and the only lever left to cancel
it is the horizontal force, so the QP trades forward force for it (my reading of the 3.1 N step; I did not split it
further). The attitude controller asks for a mean nose-down pitch moment of 1.95 N m, and through the same coupling
($g^\top F_h = M_{u,d}$) that request also costs forward force. With the default 5 cm clip the picture is the same at a
lower level: the position term is capped at 27.4 N, the velocity term adds 2.6 N because the robot runs 14 mm/s slow, and
the QP commands 15.3 N (`advanced.windup["e_max = 5 cm (default)"][2]`).

The average ratio (15.4 of 30.8 N) is not what one more newton of request buys. The QP is affine in the request while
no inequality is active, $f_x(F_x) = k\,F_x - f_0$, so the average ratio $f_x / F_x = k - f_0 / F_x$ is below the slope $k$.
I measured the slope with `.venv-modules/bin/python modules/m09_locomotion/validate.py --marginal`: it reruns the no-clip windup trial
(10.0 to 10.5 s here), requires every recorded non-timing `qp_budget` key to come out equal (all 16 did, to the last
digit), re-solves each of the 375 stance QPs with $F_x$ raised by 3 N, and adds the result to `qp_budget` if it is not there
yet (a rerun that finds the keys leaves `results.json` unchanged):

$$
k = \frac{\overline{f_x}(F_x + 3\ \text{N}) - \overline{f_x}(F_x)}{3\ \text{N}} = \frac{17.76 - 15.35}{3} = 0.800,
\qquad f_0 = k\,F_x - f_x = 0.800 \times 30.82 - 15.35 = 9.31\ \text{N}
$$

(`qp_budget.marginal_N_per_N`, `qp_budget.fixed_offset_N`). With the moment request removed the slope is 0.807
(`marginal_moment_zero_N_per_N`), and both sit at the two-foot closed form of Theory, 0.794
(`diagonal_qp_check["FL-RR"].ratio_closed_form`). So the steps of the table above other than the first are a fixed offset of
about 9.3 N that does not scale with the request: the CoM 24.5 mm off the stance line and the 1.95 N m pitch request.

What I take from it: in a trot the stance QP, not the PD gain, sets how much forward force reaches the ground, and half
the request is lost before contact physics is involved. Raising $K_p$ or the clip buys about 0.8 N per newton asked. Of the
15.5 N lost, the 9.3 N offset is 60 % and the slope below 1 the other 6.2 N ($0.200 \times 30.82$), so weighting attitude less ($s$ in $S$), keeping the CoM on the stance line, or
planning the moment over several stances would buy it back directly.

### Missed: in the walk a front foot unloads in mid stance

`walk_three_down_frac` is 0.81 against 0.90. Per leg (`intermediate.walk_forces.stance_unloaded_frac_per_leg`): FL is
unloaded in 13.4% of its scheduled stance, FR in 13.9%, the hind feet never. The gait diagram shows when: FL loses contact
while RR swings and FR while RL swings. With RR up the support is FL, FR, RL, and at the nominal pose the CoM is 0.55 mm
from the FR–RL diagonal (`fundamental.nominal.diagonals`). The static load on the foot opposite that edge (module 08,
`static_forces`) is proportional to the CoM's distance from it, so FL carries almost nothing and the smallest disturbance
lifts it. The walk still tracks its speed (0.1498 m/s for 0.15, `walk_speed_err_rel` 0.0012). The fix is the one the
one-foot lift uses: move the CoM into each support triangle before the swing. The lift moved the tripod margin from
−2.8 mm to +32 mm with a 6 cm shift (`lift_margin_unshifted_m`, `lift_margin_min_m`). I did not add this to the walk.

### Missed: the cost of transport is the joint damping

`cot_0.6` is 3.70 against 2.0. The energy budget answers it. Over the 6 s of the 0.5 m/s trot the joints do 1714 J of
positive work (286 W); the joint damping $b\dot q^2$ dissipates 1555 J of it (90.7%), and the mechanical energy of the
robot changes by −0.04 J (`intermediate.trot_metrics`). The damping share is 90 to 91% at every speed of the sweep. Without
it the CoT would be 0.34 at 0.6 m/s (computed from `work_pos − damping_loss`). The 2 N m s/rad is the Menagerie model's
value and I have not checked it against the Go2 hardware; this CoT is a property of the model, not a prediction for the
robot. The metric also leaves out motor copper loss, which on real hardware grows with $\tau^2$ and is not zero when
standing still.

The ablations show that the controller makes this worse. At 0.8 m/s (`advanced.ablations`):

| `b` (N m s/rad) | speed (m/s) | roll p-p (°) | fx error RMS (N) | damping loss (W) | CoT |
|---|---|---|---|---|---|
| 2 on all joints (default) | 0.753 | 8.98 | 6.1 | 400 | 3.92 |
| 1 on all joints | 0.746 | 2.94 | 15.4 | 160 | 1.58 |
| 2 on hips only | 0.707 | 1.00 | 20.1 | 120 | 1.28 |
| 0 | 0.713 | 0.88 | 20.1 | 119 | 1.25 |

Cancelling the thigh and knee damping makes the commanded forces come true (6.1 against 20.1 N) and also lets the body
roll ten times as much, and the larger joint speeds triple the energy the damping takes. My reading (an inference I have not
isolated further): the roll about the stance diagonal is the one motion the stance QP cannot act on, because two point
feet produce no moment about the line through them (Theory), so passive damping in the legs is the only damping that
mode has. Removing it with $b\dot q$ removes the damping. I kept $b$ = 2 as the default because the module's premise is that
the stance feet apply the QP's forces; a controller for hardware would keep the passive damping and put the error into the
force model instead.

### Experiments that changed my mind

Foot placement is not what regulates speed here. At 0.8 m/s, removing the velocity feedback ($k$ = 0) gave 0.774 m/s and
6.0° roll, slightly better than the default 0.753 m/s and 9.0°. Removing the half-stroke term (feet land under the hip)
gave 0.800 m/s, the best of all variants. In Raibert's hopper the leg is a passive spring and the foothold is the only way to
change the horizontal force; here the stance QP sets the horizontal force directly, and the footholds mainly decide where
in the leg's workspace the stance happens (stance foot from −0.25 to +0.28 m relative to the base by default, −0.33 to
+0.21 m without the stroke term). Tripling the gain to 0.495 s, past the LIP stability limit 0.215 s, did not diverge
(0.693 m/s) but rolled the body 22.9° peak to peak: the LIP's instability turns into a roll oscillation because the QP keeps
the speed.

Turning the position term off (velocity feedback only) left 0.639 m/s of the 0.8 commanded: the swing-foot drag is a
steady force, and only the integral of the velocity error, which is what $K_p (p_d - p)$ is, removes a steady error.

Point feet did not roll more. I expected the rolling friction of the MJCF feet (`condim` 6, 0.01 m) to be what holds the
trot diagonal, and replaced it with point contacts (`condim` 3). In place the roll peak-to-peak went from 0.74° to 0.49°;
at 0.6 m/s from 6.79° to 5.90°, and the speed from 0.586 to 0.600 m/s (`advanced.contact_model`). The prediction was wrong
because there is little to hold: the CoM is 0.55 mm from each diagonal at this pose, so gravity's moment about it is
0.082 N m, which over a 0.2 s stance tilts the body by $\tfrac12 (0.082/0.280)(0.2)^2$ = 5.8 mrad = 0.33° if nothing
resists. The rolling friction acts mostly as a drag.

Control rate is not the bottleneck: 500 Hz against 250 Hz changed the speed by 0.26 mm/s, the fz RMS from 13.2 to 10.9 N and
the damping loss from 259 to 256 W.

### Mistakes I made, so you do not repeat them

- My first apex check compared the foot's rise from lift-off with $h_{sw}$ and reported a 1.06 cm error. The curve's apex
  is $h_{sw}$ above the mean of the two end heights, and the touchdown end is 10 mm lower than the lift-off end; against
  the right reference the error is 1.0 mm.
- The first one-foot lift used a 4 cm CoM shift and the trot's touchdown aim (−10 mm). It left 1.8 cm of margin and tilted
  3.3°: the slow foot reached the floor before the end of its swing and pushed the body over. A 6 cm shift and aiming at
  the resting height (+9 mm) gave 3.2 cm and 1.04°. Aim below the floor for fast swings that lag, at the floor for slow
  ones that do not.
- My first power check compared $\tau_k \cdot \dot q_{k+1}$ with MuJoCo's `actuator_force · actuator_velocity`, which uses
  $\dot q_k$, and found a 5.15 relative mismatch: a timing error in the check, not in the physics. Compared at the same
  instant they agree exactly (`power_own_vs_mujoco_max_rel` 0), but only because they are the same product; the energy
  budget is the check that tests the work integral.
- An earlier version of this README said that without anti-windup the target ran 0.115 m ahead at 0.6 m/s and kept
  growing. No recorded run backed it, and an independent check could not reproduce it. The windup trial now measures it:
  at 0.6 m/s the unclipped error is 56.9 mm and steady; windup starts above 1.0 m/s (64 mm/s growth at 1.5 m/s, 20% speed
  overshoot on the step back to 0.4 m/s). The same clip that prevents windup was what limited the speed from 0.6 m/s on.
  Clip the error and move the target, and then check whether the clip is protecting you or limiting you: a steady error
  sitting on the clip means limiting, a growing error without the clip means windup.

- The force figure's right panel left out one row of the touchdown table, the ramp, and its caption said that no variant
  reached the pass region. The missing point was the one inside it. A review caught it; the panel now plots every row it
  claims to summarise. Draw a summary plot from the same dictionary as the table, not from a hand-picked list of labels.
- I quoted 31 N asked, 15.4 N commanded, 10.3 N delivered and a one-off 79% QP check from an interactive session, and none
  of it was in `results.json`. Storing it (`qp_budget`, `diagonal_qp_check`) and re-solving the logged QPs showed that the
  two-foot geometry I had blamed explains a fifth of the loss; the stance geometry and the attitude request explain most of
  the rest. Numbers from a notebook are hypotheses until the experiment script writes them.

### Reading a run quickly

- Average the measured normal forces over whole strides: they must sum to $mg$ = 149.2 N. If the commanded sum is lower,
  impacts are carrying the difference, and the base sits higher by $\Delta z = \Delta F/(m\,\omega_{n,z}^2)$. Here the trot
  in place holds 9.2 mm above target, which means the QP asks for $15.21 \times 144 \times 0.0092$ = 20 N less than the
  weight; the touchdown impulses supply it.
- Plot one foot's commanded and measured $f_z$ over three cycles before any other plot. Spikes at touchdown mean late
  contact; load at the start of swing means late lift-off; load at the end of swing means the foot is aimed too low.
- Watch `pos_clamp_frac`. When it reaches 1, the controller has run out of position authority: the speed is then set by
  $m\omega_n^2 e_{max}$ against the drag, not by the robot. Rerun the level without the clip; a steady error means raise or
  speed-scale $e_{max}$, a growing one means something saturates (`tau_sat_frac`) and the clip is doing its job.
- Close the energy books before quoting a CoT: motor work = $\Delta E$ + damping + contact and friction loss + Euler
  dissipation, to a fraction of a percent here. A residual of about 1% that changes sign when you shift the velocity
  index by one step is the $\dot q_k$ versus $\dot q_{k+1}$ mistake.
- When a swing gain does not behave as expected, compute $\Lambda$ with the rotor inertia included before changing the
  gain: on the Go2 the armature nearly triples the vertical foot mass.
- Roll oscillation that grows with speed while pitch stays below 1.5° (oscillation figure) is the diagonal mode, not a
  tuning error in the attitude PD.
- If the stance QP commands less forward force than the PD wrench asks for, compute the two-foot ratio
  $1 - s h^2 u_y^2/(1 + s h^2)$ before suspecting the solver: 0.79 here. Then re-solve a logged QP with the moment request
  zeroed; the difference is what attitude control costs in forward force.

### What this leaves for the rest of the robot

The state here comes from the simulator. On the robot it comes from an estimator that fuses the IMU with leg kinematics,
and leg odometry assumes that a foot in stance does not move. The 11% of foot-ticks where schedule and contact disagree
are where that assumption fails: a foot the controller calls swing that is still dragging on the floor, or a stance foot
not yet down. A contact estimate is needed by both the controller (to switch on touchdown) and the estimator (to choose
which feet to trust), and the measured late lift-off and early touchdown give its required timing accuracy: about 20 ms.
The tracking band measured here ($\pm(0.05 + 0.1|v|)$ m/s up to 0.8 m/s, yaw rate within 0.01 rad/s) is what a planner can
assume when it sends velocity commands. The footholds are unconstrained, which is only right on flat ground; with an
elevation map (module 12) the Raibert target becomes the centre of a search over safe cells. A model-predictive controller
(Di Carlo et al., 2018) plans the stance forces over the coming steps instead of reacting to the current error, which is
where the instantaneous diagonal exchange measured above would be handled.

## References

Where I could not open the primary text in this task, the entry says so instead of giving a section number from memory.

- M. H. Raibert, *Legged Robots That Balance*, MIT Press, 1986. Ch. 2, "Hopping on one leg in the plane" (p. 29 on):
  forward speed by foot placement, the neutral point at half the stance stroke plus a velocity-error term, which
  `raibert_foothold` uses. Ch. 4, "Biped and quadruped running" (p. 83 on): the trot as diagonal pairs acting as one
  virtual leg. Chapter titles and first pages from the publisher's contents listing; I did not have the book's text.
- S. Kajita, F. Kanehiro, K. Kaneko, K. Yokoi, H. Hirukawa, "The 3D linear inverted pendulum mode: a simple modeling for a
  biped walking pattern generation", IROS, 2001, pp. 239-246 (origin of the model; text not opened here). The same authors
  restate it in S. Kajita et al., "Biped walking pattern generation by using preview control of zero-moment point", ICRA,
  2003, section 2.1: eqs. (2) and (3) for a sloped constraint plane, eq. (4) for a horizontal one,
  $\ddot x = (g/z_c)\,x + \tau_y/(m z_c)$, and, after substituting the ZMP (eq. (5)), $\ddot x = (g/z_c)(x - p_x)$. With a point foot the ZMP is the foot, which gives $\ddot x = \omega^2(x - p)$ of Theory.
- J. Pratt, J. Carff, S. Drakunov, A. Goswami, "Capture point: a step toward humanoid push recovery", Humanoids, 2006 (the
  same pendulum, solved for the foothold that stops the robot; used through module 08; section not checked here).
- T. Flash and N. Hogan, "The coordination of arm movements: an experimentally confirmed mathematical model", *Journal of
  Neuroscience*, 5(7), 1985, pp. 1688-1703. Section "The mathematical model", p. 1689: eq. (1), the cost
  $C = \tfrac12\int_0^{t_f}(\dddot x^2 + \dddot y^2)\,dt$; eq. (2), the rest-to-rest solution
  $x(t) = x_0 + (x_0 - x_f)(15\tau^4 - 6\tau^5 - 10\tau^3)$, $\tau = t/t_f$; the derivation is in Appendix A. Read in a
  scanned copy whose label for eq. (2) is partly illegible; it is the only equation between eq. (1) and eq. (3). Used in
  the Bezier section, which repeats the derivation.
- O. Khatib and J. Burdick, "Motion and force control of robot manipulators", ICRA, 1986, pp. 1381-1386. Section 2,
  "Operational space formulation": eq. (1), $\Lambda(x)\ddot x + \mu(x, \dot x) + p(x) = F$ with $\Lambda$ the
  kinetic energy matrix; eq. (3), $A(q) = J^\top(q)\Lambda(x)J(q)$ for a non-redundant arm. Section 5, "Force control
  compensator": eq. (20), the effective mass $m_u = u^\top\Lambda u$ along a constrained direction. Used in the swing-leg bandwidth section. The journal
  version, O. Khatib, "A unified approach for motion and force control of robot manipulators: the operational space
  formulation", *IEEE Journal of Robotics and Automation*, 3(1), 1987, pp. 43-53, develops the same formulation; I could
  not open its text, so no equation numbers from it.
- G. Bledt, M. J. Powell, B. Katz, J. Di Carlo, P. M. Wensing, S. Kim, "MIT Cheetah 3: Design and control of a robust,
  dynamic quadruped robot", IROS, 2018: the subsections on the balance controller (force control by a PD wrench and an
  optimal distribution of ground forces), swing-leg control (Cartesian PD on the foot) and leg contact detection, which
  together are the structure of this controller. Subsection titles seen in a search excerpt of the MIT copy; the server
  refused the full text in this task, so no section numbers.
- J. Di Carlo, P. M. Wensing, B. Katz, G. Bledt, S. Kim, "Dynamic locomotion in the MIT Cheetah 3 through convex
  model-predictive control", IROS, 2018 (what replaces the PD wrench when the stance forces are planned over a horizon;
  summary in `research/papers.md`; section not checked here).
- M. Focchi, A. del Prete, I. Havoutis, R. Featherstone, D. G. Caldwell, C. Semini, "High-slope terrain locomotion for
  torque-controlled quadruped robots", *Autonomous Robots*, 41, 2017 (GRF distribution by QP, through module 08; section
  not checked here).
- G. Gabrielli and T. von Kármán, "What price speed? Specific power required for propulsion of vehicles", *Mechanical
  Engineering*, 72, 1950 (the dimensionless cost of transport, specific power per weight and speed).
- J. Nocedal and S. J. Wright, *Numerical Optimization*, 2nd ed., Springer, 2006, algorithm 16.3 (the active-set QP solver,
  through module 08).
- E. Todorov, T. Erez, Y. Tassa, "MuJoCo: A physics engine for model-based control", IROS, 2012. MuJoCo documentation,
  Computation chapter: "Soft contact model" (why contacts penetrate, the 13 mm resting depth), "General framework →
  Numerical integration → Integrators" (`Euler`: semi-implicit with implicit joint damping, the reason the damping loss is
  $b\dot q_{k+1}^2$), "Constraint model → Friction loss" and "Constraint model → Contact → condim, Friction cones" (the
  `condim` 6 feet and the point-foot variant). MuJoCo Menagerie `unitree_go2` model (joint damping 2 N m s/rad, armature
  0.01 kg m², friction loss 0.2 N m, foot friction 0.8, rolling friction 0.01 m).
