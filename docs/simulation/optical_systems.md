# Optical Systems

Photonics and precision-optics plants under
`include/tether/simulation/systems/optical/`. See
[Simulation](../Simulation.md) for the engine math.

These plants share a common motif: a slow disturbance (atmospheric
turbulence, laser noise, seismic ground motion) passes through a
second-order plant (deformable mirror, steering mirror, cavity
length), and a wavefront-sensor / error-signal readout closes an
estimation loop.

## FastSteeringMirror — `FastSteeringMirror.hpp`

States `[θx, ωx, h_x, θy, ωy, h_y]` — two decoupled tip/tilt axes
with a hysteresis state each; inputs $(u_x, u_y)$ mirror commands:

$$\ddot\theta_x = \omega_n^2\big(a_g(u_x - g_h h_x) - \theta_x\big) - 2\zeta\omega_n\dot\theta_x + k_{ax}(\theta_y - \theta_x) + j_x(t)$$
$$\dot h_x = (\theta_x - h_x)/\tau_h$$

where $j_x(t)$ is a two-tone sinusoidal jitter disturbance and $h_x$
is the hysteresis lag state (first-order lag of $\theta_x$ feeding
back into the drive). Same structure on $y$ with cross-coupling sign
flipped.

## OpticalTweezersTrap — `OpticalTweezersTrap.hpp`

States `[x, y, z]` — overdamped particle in a Gaussian trap;
inputs $(u_x, u_y, u_z)$ trap-center offsets:

$$\gamma\dot{\mathbf r} = -k_{xy}\mathbf r_{xy}\big(1 - \beta|\mathbf r_{xy}|^2\big) - k_c\,\mathbf r_{xy}^{\perp} - k_z z(1 - \tfrac{\beta}{2}z^2)\hat z + \mathbf b(t) + \mathbf u$$

$\gamma$ = Stokes drag, cubic softening $\beta$, cross-coupling
$k_c$ (optical torque), scattering bias along $z$, and a synthetic
Brownian-like multi-tone noise $\mathbf b(t)$.

## PoundDreverHallLock — `PoundDreverHallLock.hpp`

States `[detuning, piezo, piezo_rate, thermal, error_filtered]` —
laser-cavity lock loop; input voltage to the piezo:

$$\dot{\delta} = (-\delta + \text{thermal} + \text{acoustic} + \text{laser} - g_p\,\text{piezo})/\tau_\delta$$
$$\ddot{\text{piezo}} = \omega_p^2(V - \text{piezo}) - 2\zeta_p\omega_p\dot{\text{piezo}}$$
$$\dot{\text{thermal}} = (-\text{thermal} + g_T\sin(0.8t))/\tau_T$$

The PDH error signal is the normalized-dispersion curve
$e = \nu\,e^{-\nu^2}$ with $\nu = \delta/\Delta\nu_{FWHM}$, low-passed
into `error_filtered`.

## AdaptiveOpticsTelescope — `AdaptiveOpticsTelescope.hpp`

States `[φ₁, φ₂, dm₁, dṁ₁, dm₂, dṁ₂, wfs₁, wfs₂]` — two atmospheric
phase screens, two deformable-mirror actuators, two wavefront-sensor
channels; inputs $(u_1, u_2)$ DM commands:

$$\dot\phi_i = -\phi_i/\tau_{atm} \pm \kappa_{atm}\phi_j + \text{turb}_i(t)$$
$$\ddot{dm}_i = \omega_{dm}^2\big((u_i - dm_i) + k_{dm}(u_j - dm_j)\big) - 2\zeta_{dm}\omega_{dm}\dot{dm}_i$$
$$\dot{wfs}_i = (\phi_i - \text{infl}_{self}dm_i - \text{infl}_{cross}dm_j - wfs_i)/\tau_{wfs}$$

Turbulence is a sum of two sinusoids per screen (frozen-flow
approximation of Kolmogorov layers); the WFS integrates the
*residual* phase after DM influence.

## ActiveSeismicIsolationBench — `ActiveSeismicIsolationBench.hpp`

States `[x_i, v_i]` for $i=1,2,3$ — three-stage seismic isolation
stack; inputs $(f_1, f_2, f_3)$ actuator forces:

$$\ddot x_1 = \big[-k_1(x_1 - g(t)) - c_1(v_1 - \dot g(t)) - k_{12}(x_1{-}x_2) - c_{12}(v_1{-}v_2) + f_1\big]/m_1$$
$$\ddot x_2 = \big[k_{12}(x_1{-}x_2) + c_{12}(v_1{-}v_2) - k_{23}(x_2{-}x_3) - c_{23}(v_2{-}v_3) + f_2\big]/m_2$$
$$\ddot x_3 = \big[k_{23}(x_2{-}x_3) + c_{23}(v_2{-}v_3) + f_3\big]/m_3$$

Ground motion $g(t)$ is a two-tone sinusoid; stage 1 sits on it,
stages 2–3 float. The triple-isolation benchmark for active
seismic/vibration control.

## When to use which

- **Fast steering / jitter rejection** → `FastSteeringMirror`.
- **Overdamped trap / optical manipulation** → `OpticalTweezersTrap`.
- **Cavity locking / precision metrology** → `PoundDreverHallLock`.
- **AO loop design** → `AdaptiveOpticsTelescope`.
- **Multi-stage isolation** → `ActiveSeismicIsolationBench`.

## Caveats

- Turbulence/laser/seismic "noise" is *deterministic multi-tone
  sinusoids*, not stochastic — good for repeatable tests, but do not
  confuse with real Kolmogorov or seismic spectra.
- `PoundDreverHallLock` is a phasor-domain reduced model — the error
  signal shape $\nu e^{-\nu^2}$ is the PDH curve, not a full cavity
  field simulation.
- `AdaptiveOpticsTelescope` uses a two-layer frozen-flow turbulence
  approximation; real AO needs frozen-flow + servo-lag + WFS noise
  models.
- `OpticalTweezersTrap` includes a scattering bias and synthetic
  Brownian noise — parameters are scaled, not SI-strict.
