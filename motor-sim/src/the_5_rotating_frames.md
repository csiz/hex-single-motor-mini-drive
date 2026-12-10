
Situation Overview

This model describes open-loop voltage probing of a three-phase motor in the 2D stationary Clarke frame \((x, y)\). A drive voltage vector of magnitude \(V_{\text{drive}}\) and instantaneous angle \(\theta_v[k]\) rotates at a fixed electrical angular speed \(\omega _{\text{drive}}\) (with \(\omega_{\text{open}} = \omega_{\text{drive}}\) in radians per PWM cycle) while the rotor is stationary (\(\omega = 0\), so back-EMF is zero).
In steady state, the stator voltage balance comprises the resistive drop (\(R\)), base inductance (\(L\)), rotor saliency inductance (\(L_{\text{sal}}\)), and a rotor-biased magnetic saturation/hysteresis harmonic (\(R_{\text{hyst}}\)). Because rotor saliency distorts the circular current path into an ellipse, the current differential magnitude \(\Vert{}\Delta\mathbf{i}\Vert{}\) oscillates at \(2\omega_{\text{drive}}\) (180° out of phase with \(\Vert{}\mathbf{i}\Vert{}\)), modulating the saliency voltage into secondary feedback harmonics.

The 5 Reference Frames

1. Stationary Frame \((x, y)\): Fixed to the stator. All raw measured currents, discrete current differentials (\(\Delta\mathbf{i}[k] = \mathbf{i}[k] - \mathbf{i}[k-1]\)), and applied drive voltages originate here.
2. \(+\omega _{\text{drive}}\) Frame (\(+\theta _{v}\)): Rotates forward with the drive voltage vector. Freezes the primary fundamental current (\(I_{+}\)) and the secondary saliency feedback current (\(I_{+,\text{rip}}\)) into DC values to calibrate \(R\) and \(L\).
3. \(-\omega _{\text{drive}}\) Frame (\(-\theta _{v}\)): Counter-rotates at \(-\omega _{\text{drive}}\). Freezes the primary backward-rotating saliency current (\(I_{-}\)) into a DC value to calibrate \(L_{\text{sal}}\) and the rotor saliency angle \(\theta _{\text{sal}}\).
4. \(+2\omega_{\text{drive}}\) Frame (\(+2\theta_v\)): Rotates forward at twice the driving speed. Freezes the rotor-position-dependent hysteresis/saturation harmonic (\(I_{\text{hyst}}\)) into a DC value to calibrate \(R_{\text{hyst}}\) and \(\theta _{\text{hyst}}\).
5. \(-3\omega_{\text{drive}}\) Frame (\(-3\theta_v\)): Counter-rotates at three times the driving speed. Freezes the third-harmonic current ripple (\(I_{-3}\)) caused by the \(2\omega_{\text{drive}}\) oscillation of \(\Vert{}\Delta\mathbf{i}\Vert{}\) interacting with the saliency axis.

Complete Steady-State Equations

Using the linear discrete-derivative approximation (\(\Vert{}\Delta\mathbf{i}\Vert{} \approx \omega_{\text{drive}}\Vert{}\mathbf{i}\Vert{}\)) and conversion constants \(k_{L}\) (current_diff_to_voltage_units) and \(k_{H}\) (hysteresis_conversion), define the base impedance magnitude \(Z_{n}\) and inductive phase lag \(\delta _{n}\) at harmonic order \(n \in \{1, 2, 3\}\):
\(Z_{n}=\sqrt{R^{2}+(n\,\omega _{\text{drive}}\,L\,k_{L})^{2}},\qquad \delta _{n}=\>\mathrm{atan2}\>(n\,\omega _{\text{drive}}\,L\,k_{L},\;R)\)

Complete Steady-State Current in \((x, y)\)

\(\begin{aligned}\left[\begin{matrix}i_{x}[k]\\ i_{y}[k]\end{matrix}\right]&=I_{+}\left[\begin{matrix}\cos (\theta _{v}+\phi _{+})\\ \sin (\theta _{v}+\phi _{+})\end{matrix}\right]+I_{+,\text{rip}}\left[\begin{matrix}\cos (\theta _{v}+\phi _{+,\text{rip}})\\ \sin (\theta _{v}+\phi _{+,\text{rip}})\end{matrix}\right]\\ &\quad +I_{-}\left[\begin{matrix}\cos (-\theta _{v}+\phi _{-})\\ \sin (-\theta _{v}+\phi _{-})\end{matrix}\right]+I_{-3}\left[\begin{matrix}\cos (-3\theta _{v}+\phi _{-3})\\ \sin (-3\theta _{v}+\phi _{-3})\end{matrix}\right]\\ &\quad +I_{\text{hyst}}\left[\begin{matrix}\cos (2\theta _{v}+\phi _{\text{hyst}})\\ \sin (2\theta _{v}+\phi _{\text{hyst}})\end{matrix}\right]\end{aligned}\)

Summary of Magnitudes and Phase Angles

• Primary Fundamental (\(+\theta _{v}\) Frame):
\(I_{+}=\frac{V_{\text{drive}}}{Z_{1}},\qquad \phi _{+}=-\delta _{1}\)
• Primary Saliency (\(-\theta _{v}\) Frame):
\(I_{-}=\frac{\omega _{\text{drive}}\,L_{\text{sal}}\,k_{L}\,I_{+}}{Z_{1}},\qquad \phi _{-}=\theta _{\text{sal}}+\delta _{1}\)
• Fundamental Saliency Feedback (\(+\theta _{v}\) Frame):
\(I_{+,\text{rip}}=\frac{\omega _{\text{drive}}\,L_{\text{sal}}\,k_{L}\,I_{-}}{2\,Z_{1}},\qquad \phi _{+,\text{rip}}=\pi -3\delta _{1}\)
• Third-Harmonic Saliency Ripple (\(-3\theta_v\) Frame):
\(I_{-3}=\frac{\omega _{\text{drive}}\,L_{\text{sal}}\,k_{L}\,I_{-}}{2\,Z_{3}},\qquad \phi _{-3}=2\theta _{\text{sal}}+2\delta _{1}+\delta _{3}-\pi \)
• Hysteresis / Saturation Harmonic (\(+2\theta_v\) Frame):
\(I_{\text{hyst}}=\frac{R_{\text{hyst}}\,\omega _{\text{drive}}\,k_{H}\,k_{L}\,I_{+}^{2}}{Z_{2}},\qquad \phi _{\text{hyst}}=\pi -\theta _{\text{hyst}}-3\omega _{\text{drive}}-\delta _{2}\)
