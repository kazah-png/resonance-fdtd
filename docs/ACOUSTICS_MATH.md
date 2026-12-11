# Acoustics & numerical mathematics

This document derives the discretisations, stability bounds and verification
method used by RESONANCE-FDTD.

Notation: $h$ is the isotropic grid spacing (metres), $\Delta t$ the internal
time step, $u_{i,j}^n \approx u(ih,jh,n\Delta t)$.  The plate and the string run
at the audio rate (optionally oversampled); the room may run at a decimated
rate as long as its CFL bound is respected.

---

## 1. Damped stiff plate

The continuous model is the Kirchhoff-Love plate with membrane tension and two
loss mechanisms:

$$
u_{tt} = c^2\nabla^2u - \kappa^2\nabla^4u
       - 2\sigma_0u_t + 2\sigma_1\partial_t\nabla^2u + F.
$$

* $c$ — membrane wave speed (m/s),
* $\kappa$ — bending stiffness parameter (m²/s); $\kappa^2\nabla^4u$ is the
  restoring bending force,
* $\sigma_0$ — global decay (1/s), tied to $T_{60}$ by
  $\sigma_0 = 3\ln 10 / T_{60} = 6.907755 / T_{60}$,
* $\sigma_1$ — frequency-dependent loss (m²/s): high spatial wavenumbers decay
  faster because the damping rate is $2\sigma_1 k^2$.

### 1.1 Five-point Laplacian

$$
(\nabla^2u)_{i,j} \approx
\frac{u_{i+1,j}+u_{i-1,j}+u_{i,j+1}+u_{i,j-1}-4u_{i,j}}{h^2}
= \nabla^2u + \frac{h^2}{12}\left(\partial_x^4u+\partial_y^4u\right)+O(h^4).
$$

Its Fourier symbol on the grid is

$$
\lambda_L(a,b) = -\frac{4}{h^2}\left(\sin^2\frac a2+\sin^2\frac b2\right),
\qquad \lambda_L\in\left[-\frac{8}{h^2},0\right].
$$

### 1.2 Thirteen-point biharmonic stencil

The standard 13-point $\nabla^4$ stencil is

$$
(\nabla^4u)_{i,j} \approx \frac{1}{h^4}\Big(
20u_{i,j}
-8\big(u_{i\pm1,j}+u_{i,j\pm1}\big)
+2\big(u_{i\pm1,j\pm1}\big)
+\big(u_{i\pm2,j}+u_{i,j\pm2}\big)\Big).
$$

The coefficients sum to zero, so constants are in the null space (rigid-body
translation).  A Taylor expansion gives $\nabla^4u + O(h^2)$; the stencil is the
tensor-product discretisation of $(\partial_x^2+\partial_y^2)^2$.

Its Fourier symbol is

$$
S(a,b)=20-16(\cos a+\cos b)+8\cos a\cos b+2\cos 2a+2\cos 2b,
\qquad S\in[0,64],
$$

so $\lambda_B\in[0,64/h^4]$, with the maximum at the $(a,b)=(\pi,\pi)$ corner.

### 1.3 Time integration

With $k=\Delta t$, the explicit scheme is

$$
u^{n+1}= (2-2\sigma_0k)u^n -(1-2\sigma_0k)u^{n-1}
 + k^2c^2L u^n - k^2\kappa^2B u^n
 + 2\sigma_1k\left(Lu^n-Lu^{n-1}\right) + k^2F^n .
$$

The $\sigma_1$ term is a backward difference of the Laplacian; it is dissipative
and energy-stable when the CFL bound below holds.  The Laplacian of the previous
step is kept in a second grid and swapped every step.

---

## 2. CFL / von Neumann stability

For a Fourier mode with $l=-\lambda_L\ge0$ and $b=\lambda_B\ge0$ the scheme is

$$
u^{n+1}=A u^n - B u^{n-1},
$$

$$
A = 2-k^2(c^2l+\kappa^2b)-2\sigma_0k-2\sigma_1kl,\qquad
B = 1-2\sigma_0k-2\sigma_1kl .
$$

The roots lie in the closed unit disc iff $B\le1$ and $|A|\le1+B$.  The first
gives $\sigma_0,\sigma_1\ge0$ and the lower bound $B\ge-1$:

$$
\sigma_0k+\frac{8\sigma_1k}{h^2}\le1 .
$$

The second gives

$$
k^2(c^2l+\kappa^2b)+4\sigma_0k+4\sigma_1kl\le4 .
$$

Substituting the worst-case eigenvalues $l=8/h^2$, $b=64/h^4$:

$$
\frac{8c^2k^2}{h^2}+\frac{64\kappa^2k^2}{h^4}+\frac{32\sigma_1k}{h^2}
\le 4(1-\sigma_0k).
$$

Let $A_0=c^2k^2+4\sigma_1k$ and $B_0=4(1-\sigma_0k)$.  Writing $x=h^2$, the
positive root of $B_0x^2-8A_0x-64\kappa^2k^2=0$ is

$$
x=\frac{4\left(A_0+\sqrt{A_0^2+4B_0\kappa^2k^2}\right)}{B_0}.
$$

Therefore

$$
\boxed{\;h_{\min}=
\sqrt{\frac{4\left(A_0+\sqrt{A_0^2+4B_0\kappa^2k^2}\right)}{B_0}}\;}
$$

with the damping bound $h^2\ge 8\sigma_1k/(1-\sigma_0k)$ applied as well.

> **Note on the task brief.**  The closed form quoted in the prompt divides the
> root by two inside the square root.  That expression is smaller than the exact
> von-Neumann root by a factor $\sqrt2$ in $h$ and admits unstable time steps.
> The implementation uses the exact root above; `test_cfl_stability` verifies
> $|A|\le1+B$ numerically for several material sets, and the long runs confirm it.

### 2.1 Practical safety margins

The periodic/interior bound assumes an infinite grid.  The boundary ghosts add
extra eigenvalues:

* simply supported and clamped: $1.02\,h_{\min}$,
* free edges: $1.12\,h_{\min}$.

`Plate2D::configure` coarsens the requested grid automatically until the margin
is met (and reports `coarsened=true`).  Typical margins in the demo: gong
$h=0.0124$ vs $h_{\min}=0.0110$ (1.13×), soundboard 1.2×.

> The explicit scheme is expensive for very stiff plates: $h_{\min}$ grows like
> $\sqrt{4\kappa\Delta t}$, so a stiffer gong forces a coarser grid at a fixed
> audio rate.  This is the fundamental trade-off of explicit audio-rate FDTD.

---

## 3. Boundary conditions

### 3.1 Clamped

$u=0$ on the edge and zero normal slope.  The implementation fixes two boundary
rows/columns to zero and uses mirror ghosts for the next interior node.  This is
the standard second-order clamped approximation.

### 3.2 Simply supported

$u=0$ and $\nabla^2u=0$ on the edge.  The boundary row is held at zero and the
ghost is odd: $u_{-1}=-u_1$, $u_{-2}=-u_2$.

### 3.3 Free edge

The natural Kirchhoff conditions (with zero Poisson ratio) are zero bending
moment and zero effective shear:

$$
\partial_n^2u=0,\qquad \partial_n^3u=0 .
$$

Second-order central differences at the edge node give

$$
u_{-1}=2u_0-u_1,
$$

$$
u_{-2}=u_2-4u_1+4u_0 .
$$

The same formulas are applied along the other axis; corners are obtained by
applying both one-dimensional extrapolations (tensor product).  This makes
rigid-body translation and rotation exact null modes.

The extrapolated 13-point biharmonic stencil still has a weakly growing
corner-localised mode (it does not encode the full Kirchhoff corner condition
$\,\partial_x\partial_y u=0$).  RESONANCE-FDTD therefore applies a thin lossy
mounting rim (2–3 nodes, $5\times10^{-4}$ velocity loss per step) and a small
corner pad (3–5 nodes, $5\times10^{-2}$).  This is a physical mounting loss; it
removes the spurious mode without touching the interior.  The long-run test
runs 1,000,000 samples to verify it.

---

## 4. Nonlinear Kirchhoff-Carrier string

$$
u_{tt}=\left(c_0^2+\frac{EA}{2\rho L}\int_0^L u_x^2\,dx\right)u_{xx}
-\kappa_s^2u_{xxxx}-2\sigma_0u_t+F .
$$

Define the dimensionless stretching measure

$$
I=\int_0^L u_x^2\,dx \approx \sum_i
\left(\frac{u_{i+1}-u_{i-1}}{2h}\right)^2h ,
$$

and use $c_{\rm eff}^2=c_0^2(1+\beta I)$ with $\beta$ the nonlinearity
parameter.  In the engine $\beta$ is clamped to $[0,1.35]$ to guarantee the CFL
bound at the worst case.

The string update is the same leapfrog form as the plate, with the 3-point
Laplacian and 5-point $u_{xxxx}$ stencil.  Fixed ends need the two ghost nodes
outside the string; they are treated as zero.

The stiff-string CFL bound is

$$
k^2\left(\frac{4c_{\rm eff}^2}{h^2}+\frac{16\kappa_s^2}{h^4}\right)\le4
\quad\Longrightarrow\quad
h_{\min}^2=\frac{c^2k^2+\sqrt{c^4k^4+16\kappa_s^2k^2}}{2}.
$$

Excitations:

* **pluck** — triangular initial displacement, zero velocity;
* **strike** — raised-cosine velocity impulse over five nodes;
* **bow** — smooth Stribeck friction
  $\mu(v_{\rm rel})=0.38\tanh(v_{\rm rel}/0.04)+0.12\tanh(v_{\rm rel}/0.5)$,
  with $v_{\rm rel}=v_{\rm bow}-v_{\rm string}$.  At low relative velocity the
  string sticks; at high velocity it slides, producing self-oscillation.

The bridge velocity drives the soundboard:
`board.add_force(x_bridge, y_bridge, bridge_velocity * coupling)`.

---

## 5. 3D room

$$
p_{tt}=c^2\nabla^2p-2\sigma_0p_t,\qquad
\nabla^2p\approx\frac{1}{h^2}\Big(\sum_{\pm x,\pm y,\pm z}p-6p\Big).
$$

The CFL bound is

$$
c\,k\sqrt3\le h .
$$

The room may run every $N$ audio frames; the engine chooses the largest
$N$ satisfying the bound and reports it (`decimation`).  In the default patch
$h=0.06$ m, $c=343$ m/s and $N=2$ give a Courant number of 0.413.

Wall impedance is implemented with a ghost layer.  For each face cell the
boundary pressure is low-pass filtered,

$$
\ell \leftarrow \ell+\alpha(p_{\rm edge}-\ell),\qquad
p_{\rm ghost}=R\,\ell ,
$$

with reflection $R\in[0,1)$ and $\alpha=1-\text{hf\_absorption}$.  This makes the
reflection frequency dependent: highs are absorbed more strongly.  The source is
a Gaussian-weighted $3\times3\times3$ injection (plate velocity → pressure) on
the soundboard plane.

---

## 6. Binaural pickup

Woodworth's spherical-head model gives the far-ear extra path

$$
\Delta t=\frac{a}{c}\left(\theta+\sin\theta\right),
$$

with head radius $a=0.0875$ m and azimuth $\theta\in[0,\pi/2]$.  The engine
implements a fractional delay line (linear interpolation), a contralateral
one-pole head-shadow low-pass whose cutoff falls from 11 kHz to 2.5 kHz, an ILD
of up to −6 dB, and a fixed 3.2 kHz pinna resonance (+2.5 dB).  Delays and gains
are smoothed over ~250 samples when the azimuth changes.

---

## 7. Modal verification method

A point microphone measures a sum of modes; degenerate pairs $(m,n)$ and
$(n,m)$ beat and bias naive peak picking.  The test therefore projects the
evolving field onto each analytical mode shape:

$$
q_{mn}(t)=\frac{\sum_{i,j}u_{ij}(t)\sin(m\pi i/(N_x-1))\sin(n\pi j/(N_y-1))}
{\sum_{i,j}\sin^2(m\pi i/(N_x-1))\sin^2(n\pi j/(N_y-1))}.
$$

Each $q_{mn}$ is a clean decaying sinusoid.  A 16,384-point Hann-windowed FFT
plus logarithmic parabolic interpolation gives the measured frequency.  For a
$65\times65$ grid at 48 kHz the bin spacing is 2.93 Hz, and the interpolation
recovers the peak to a small fraction of a bin.

The 5-point scheme's numerical dispersion is

$$
\omega_{\rm num}=\frac2k\arcsin\!\left(
\frac{ck}{h}\sqrt{\sin^2\frac{k_xh}{2}+\sin^2\frac{k_yh}{2}}\right),
$$

which predicts, for the (1,1) mode of the 65×65 test,
$f_{\rm num}=141.409$ Hz against the continuum 141.421 Hz.  The measured
141.455 Hz is within 0.024 %.  At 447 Hz the measured error is 0.119 %, still
far below the 0.5 % requirement.

---

## 8. Discrete energy

For diagnostics the plate energy is evaluated as

$$
E=\frac{h^2}{2}\sum_{i,j}\left[
v_{ij}^2+c^2\left((\partial_xu)^2+(\partial_yu)^2\right)
+\kappa^2(\nabla^2u)^2\right],
\qquad v_{ij}=\frac{u_{ij}^n-u_{ij}^{n-1}}{\Delta t}.
$$

The long-run tests sample this every 5,000 steps and check for NaN/Inf and
monotone decay.  The string and room use analogous quadratic energies.

---

## 9. Polyphonic voice pools

The polyphonic instrument uses four octave pools with four voices each:

| pool | range (MIDI) | range (Hz) | string length | nodes | cell |
|------|--------------|------------|---------------|-------|------|
| 0 | 33–45 | 55–110 | 0.650 m | 129 | 5.08 mm |
| 1 | 45–57 | 110–220 | 0.325 m | 65 | 5.08 mm |
| 2 | 57–69 | 220–440 | 0.1625 m | 33 | 5.08 mm |
| 3 | 69–81 | 440–880 | 0.08125 m | 17 | 5.08 mm |

All pools share the same physical cell size and a reference wave speed
$c_0=143$ m/s at the top note of the pool.  A note $f$ is tuned by setting
$c_0=2Lf$ within the pool; because $c_0$ only decreases away from the pool top,
the CFL bound computed for the top note remains valid.  The geometry is
allocated once at start-up; note-on never resizes a buffer.

Voice allocation scans the pool's four voices, preferring a released voice with
the smallest residual amplitude, then the oldest voice.  Note-off applies a
velocity damper,

$$
u^{n+1}\leftarrow u^n+\left(u^{n+1}-u^n\right)d,\qquad d=0.9994,
$$

which removes the note in a few tens of milliseconds while the tail keeps
exciting the shared soundboard through the bridge velocity.  Each voice also
has its own Woodworth binaural panner (azimuth derived from the note), and the
soundboard is sampled at two points plus a two-microphone room pair, so a chord
produces a decorrelated stereo field rather than a single centred source.
