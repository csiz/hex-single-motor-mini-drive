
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


-----------------





Situation Overview & Shared Definitions

This model describes steady-state open-loop voltage probing of a three-phase, P-pole-pair motor (P = 7) in the 2D stationary Clarke frame (x, y). A drive voltage vector of magnitude \(V_{\text{drive}}\) and instantaneous angle \(\theta_v[k]\) rotates at a fixed electrical angular speed \(\omega _{\text{drive}}\) (in radians per PWM cycle). Define harmonic impedance magnitude \(Z_{n}\) and inductive phase lag \(\delta _{n}\) at harmonic order \(n \in \{1, 2, 3\}\):
\(Z_{n}=\sqrt{R^{2}+(n\,\omega _{\text{drive}}\,L\,k_{L})^{2}},\qquad \delta _{n}=\mathrm{atan2}\!\left(n\,\omega _{\text{drive}}\,L\,k_{L},\;R\right)\)
• Mode A (Static Rotor + Static Bias + Spinning Probe): Rotor is locked (\(\omega_e = 0\)). A static DC voltage \(V_{\text{DC}}\) at angle 0 is superimposed on the rotating drive voltage \(V_{\text{drive}}\) at \(\theta_v[k]\). Because the rotor is stationary, saliency produces an elliptical current path with a \(-3\theta_v\) ripple whose mirror image leaks into \(+1\theta_v\) magnified by Z₃/Z₁. Similarly, the DC current bias shifts the circular current off-centre, creating a \(+3\theta_v\) hysteresis sideband whose mirror image leaks into \(+1\theta_v\) magnified by Z₃/Z₁.
• Mode B (Rotating Rotor + Zero DC + Synchronous Probe): Rotor spins synchronously (\(\omega_e = \omega_{\text{drive}}\), \(\omega_{\text{mech}} = \frac{1}{7}\omega_{\text{drive}}\)) at a fixed electrical offset \(\theta_e[k] = \theta_v[k] - \beta\), generating back-EMF \(V_{\text{bemf}} = \omega_{\text{drive}}\,\lambda_m\,k_E\). Saliency rotational voltage merges into \(+\theta _{v}\), hysteresis shifts to \(+3\theta_v\), and minor \(2\omega_{\text{mech}}\) (\(\frac{2}{7}\omega_{\text{drive}}\)) obliquity sidebands are demodulated and subtracted so they do not contaminate the primary DC averages.

The Tracked Reference Frames


Primary Calibrated Frames

1. 0 Static Frame (0 Hz): Fixed to the stator. Freezes the DC bias current (\(I_{\text{DC}}\)) in Mode A to measure R independently of inductance.
2. \(+1\omega_{\text{drive}}\) Frame (\(+\theta _{v}\), equal to \(+1\omega_{\text{rotor}}\) in Mode B): Rotates forward with the drive voltage. Freezes the primary fundamental current (I₊), the magnified saliency feedback leak (\(I_{+,\text{rip}}\)), and the magnified hysteresis cross-term leak (\(I_{\text{hyst},+1}\)) in Mode A, or the synchronous back-EMF/saliency fundamental (\(I_{+,\text{rot}}\)) in Mode B.
3. \(-1\omega_{\text{drive}}\) Frame (\(-\theta _{v}\), equal to \(-1\omega_{\text{rotor}}\) in Mode B): Counter-rotates at \(-\omega _{\text{drive}}\). Freezes the primary backward saliency current (I₋) in Mode A, and captures any residual physical rotor obliquity saliency (\(I_{\text{obliq},-1}\)) in Mode B.
4. \(+2\omega_{\text{drive}}\) Frame (\(+2\theta_v\)): Rotates forward at \(2\omega_{\text{drive}}\). Freezes the amplified stationary-rotor hysteresis harmonic (\(I_{\text{hyst},+2}\)) in Mode A.
5. \(-3\omega_{\text{drive}}\) Frame (\(-3\theta_v\)): Counter-rotates at \(-3\omega_{\text{drive}}\). Freezes the third-harmonic saliency ripple (I₋₃) in Mode A, which shares its driving mechanism with the Z₃/Z₁-magnified \(I_{+,\text{rip}}\) leak in \(+\theta _{v}\).
6. \(+3\omega_{\text{drive}}\) Frame (\(+3\theta_v\), equal to \(+3\omega_{\text{rotor}}\) in Mode B): Rotates forward at \(+3\omega_{\text{drive}}\). Freezes the DC-bias hysteresis upper sideband (\(I_{\text{hyst},+3,\text{A}}\)) in Mode A (whose Z₃/Z₁-magnified mirror image is \(I_{\text{hyst},+1}\)), and freezes the rotor-locked hysteresis harmonic (\(I_{\text{hyst},+3,\text{B}}\)) in Mode B.

Minor Obliquity Compensation Frames (Mode B Only)

7. \(+\left(3 - \frac{2}{7}\right)\omega_{\text{drive}}\) Frame (\(+\frac{19}{7}\theta_v\)): Tracks the \(2\omega_{\text{mech}}\) rotor-obliquity modulation of the \(+3\omega_{\text{rotor}}\) hysteresis harmonic so it can be subtracted cleanly from the \(+3\theta_v\) DC average.
8. \(\left(-1 + \frac{2}{7}\right)\omega_{\text{drive}}\) or \(+\left(1 + \frac{2}{7}\right)\omega_{\text{drive}}\) Frame (\(-\frac{5}{7}\theta_v\) or \(+\frac{9}{7}\theta_v\)): Tracks the \(2\omega_{\text{mech}}\) rotor-obliquity saliency modulation so it can be subtracted cleanly from the \(-\theta _{v}\) and \(+\theta _{v}\) DC averages.

Part 1: Polar Steady-State Equations (Magnitudes & Angles)


Mode A: Static Rotor (\(\omega_e = 0\)) + Static Bias + Spinning Probe

\(\begin{aligned}\left[\begin{matrix}i_{x}[k]\\ i_{y}[k]\end{matrix}\right]_{\text{A}}&=\left[\begin{matrix}I_{\text{DC}}\\ 0\end{matrix}\right]+I_{+}\left[\begin{matrix}\cos (\theta _{v}+\phi _{+})\\ \sin (\theta _{v}+\phi _{+})\end{matrix}\right]+I_{+,\text{rip}}\left[\begin{matrix}\cos (\theta _{v}+\phi _{+,\text{rip}})\\ \sin (\theta _{v}+\phi _{+,\text{rip}})\end{matrix}\right]+I_{\text{hyst},+1}\left[\begin{matrix}\cos (\theta _{v}+\phi _{\text{hyst},+1})\\ \sin (\theta _{v}+\phi _{\text{hyst},+1})\end{matrix}\right]\\ &\quad +I_{-}\left[\begin{matrix}\cos (-\theta _{v}+\phi _{-})\\ \sin (-\theta _{v}+\phi _{-})\end{matrix}\right]+I_{\text{hyst},+2}\left[\begin{matrix}\cos (2\theta _{v}+\phi _{\text{hyst},+2})\\ \sin (2\theta _{v}+\phi _{\text{hyst},+2})\end{matrix}\right]\\ &\quad +I_{-3}\left[\begin{matrix}\cos (-3\theta _{v}+\phi _{-3})\\ \sin (-3\theta _{v}+\phi _{-3})\end{matrix}\right]+I_{\text{hyst},+3,\text{A}}\left[\begin{matrix}\cos (3\theta _{v}+\phi _{\text{hyst},+3,\text{A}})\\ \sin (3\theta _{v}+\phi _{\text{hyst},+3,\text{A}})\end{matrix}\right]\end{aligned}\)
• Static Bias (0 Hz Frame):
\(I_{\text{DC}}=\frac{V_{\text{DC}}}{R},\qquad \phi _{\text{DC}}=0\)
• Primary Fundamental (\(+\theta _{v}\) Frame):
\(I_{+}=\frac{V_{\text{drive}}}{Z_{1}},\qquad \phi _{+}=-\delta _{1}\)
• Primary Saliency (\(-\theta _{v}\) Frame):
\(I_{-}=\frac{\omega _{\text{drive}}\,L_{\text{sal}}\,k_{L}\,I_{+}}{Z_{1}},\qquad \phi _{-}=\theta _{\text{sal}}+\delta _{1}\)
• Third-Harmonic Saliency Ripple (\(-3\theta_v\) Frame) & Its Z₃/Z₁-Magnified Mirror Leak (\(+\theta _{v}\) Frame):
\(I_{-3}=\frac{\omega _{\text{drive}}\,L_{\text{sal}}\,k_{L}\,I_{-}}{2\,Z_{3}},\qquad \phi _{-3}=2\theta _{\text{sal}}+2\delta _{1}+\delta _{3}-\pi \)
\(I_{+,\text{rip}}=\frac{\omega _{\text{drive}}\,L_{\text{sal}}\,k_{L}\,I_{-}}{2\,Z_{1}}=\left(\frac{Z_{3}}{Z_{1}}\right)I_{-3},\qquad \phi _{+,\text{rip}}=\pi -3\delta _{1}\)
• Amplified Hysteresis (\(+2\theta_v\) Frame):
\(I_{\text{hyst},+2}=\frac{R_{\text{hyst}}\,\omega _{\text{drive}}\,k_{H}\,k_{L}\,(I_{+}^{2}+I_{\text{DC}}^{2})}{Z_{2}},\qquad \phi _{\text{hyst},+2}=\pi -\theta _{\text{hyst}}-3\omega _{\text{drive}}-\delta _{2}\)
• Hysteresis Upper Sideband (\(+3\theta_v\) Frame) & Its Z₃/Z₁-Magnified Mirror Leak (\(+\theta _{v}\) Frame):
\(I_{\text{hyst},+3,\text{A}}=\frac{R_{\text{hyst}}\,\omega _{\text{drive}}\,k_{H}\,k_{L}\,I_{\text{DC}}\,I_{+}}{Z_{3}},\qquad \phi _{\text{hyst},+3,\text{A}}=\pi -\theta _{\text{hyst}}-3\omega _{\text{drive}}-\delta _{1}-\delta _{3}\)
\(I_{\text{hyst},+1}=\frac{R_{\text{hyst}}\,\omega _{\text{drive}}\,k_{H}\,k_{L}\,I_{\text{DC}}\,I_{+}}{Z_{1}}=\left(\frac{Z_{3}}{Z_{1}}\right)I_{\text{hyst},+3,\text{A}},\qquad \phi _{\text{hyst},+1}=\pi -\theta _{\text{hyst}}-3\omega _{\text{drive}}\)
(Note: Both \(I_{+,\text{rip}}\) and \(I_{\text{hyst},+1}\) are magnified by \(\frac{Z_3}{Z_1} > 1\) relative to their \(-3\theta_v\) and \(+3\theta_v\) twin sidebands because the \(+\theta _{v}\) fundamental frame sees the lower first-harmonic impedance Z₁ instead of Z₃.)

Mode B: Rotating Rotor (\(\omega_e = \omega_{\text{drive}}\)) + Zero DC + Synchronous Probe

After subtracting the minor \(\frac{19}{7}\theta_v\) and \(-\frac{5}{7}\theta_v\) (or \(+\frac{9}{7}\theta_v\)) obliquity ripples:
\(\begin{aligned}\left[\begin{matrix}i_{x}[k]\\ i_{y}[k]\end{matrix}\right]_{\text{B}}&=I_{+,\text{rot}}\left[\begin{matrix}\cos (\theta _{v}+\phi _{+,\text{rot}})\\ \sin (\theta _{v}+\phi _{+,\text{rot}})\end{matrix}\right]+I_{\text{obliq},-1}\left[\begin{matrix}\cos (-\theta _{v}+\phi _{\text{obliq},-1})\\ \sin (-\theta _{v}+\phi _{\text{obliq},-1})\end{matrix}\right]+I_{\text{hyst},+3,\text{B}}\left[\begin{matrix}\cos (3\theta _{v}+\phi _{\text{hyst},+3,\text{B}})\\ \sin (3\theta _{v}+\phi _{\text{hyst},+3,\text{B}})\end{matrix}\right]\end{aligned}\)
• Synchronous Fundamental (\(+\theta_v / +1\omega_{\text{rotor}}\) Frame):
\(I_{+,\text{rot}}=\sqrt{I_{d_{r}}^{2}+I_{q_{r}}^{2}},\qquad \phi _{+,\text{rot}}=\mathrm{atan2}(I_{q_{r}},I_{d_{r}})-\beta \)
• Obliquity Saliency Residual (\(-\theta_v / -1\omega_{\text{rotor}}\) Frame):
\(I_{\text{obliq},-1}\approx 0\quad (\text{small\ empirical\ residual\ due\ to\ physical\ rotor\ obliquity;\ }I_{-}=0\text{\ ideally})\)
• Rotor-Locked Hysteresis (\(+3\theta_v / +3\omega_{\text{rotor}}\) Frame):
\(I_{\text{hyst},+3,\text{B}}=\frac{R_{\text{hyst}}\,\omega _{\text{drive}}\,k_{H}\,k_{L}\,I_{+,\text{rot}}^{2}}{Z_{3}},\qquad \phi _{\text{hyst},+3,\text{B}}=\pi -\theta _{\text{hyst},0}-\beta -3\omega _{\text{drive}}-\delta _{3}\)

Part 2: Cartesian \((I_d, I_q)\) Formulation & Parameter Derivation

Staying in rotating Cartesian \((I_d, I_q)\) coordinates avoids CORDIC atan2/hypot quantization loss on small harmonic vectors and allows linear cycle-averaging before solving algebraically. For any tracked frame angle \(\theta_{\text{frame}}[k]\), compute its DC vector via:
\(\left[\begin{matrix}I_{d,\text{frame}}\\ I_{q,\text{frame}}\end{matrix}\right]=\mathrm{mean}\!\left(\left[\begin{matrix}\cos \theta _{\text{frame}}&\sin \theta _{\text{frame}}\\ -\sin \theta _{\text{frame}}&\cos \theta _{\text{frame}}\end{matrix}\right]\left[\begin{matrix}i_{x}[k]\\ i_{y}[k]\end{matrix}\right]\right)\)

1. Clean the \(+\theta _{v}\) Fundamental Vector in Mode A

In Mode A, the raw DC measurement \(\mathbf{I}_{\text{raw},+1} = [I_{d,+1,\text{raw}},\; I_{q,+1,\text{raw}}]^T\) contains the true fundamental \(\mathbf{I}_{+1}\) plus the two Z₃/Z₁-magnified mirror leaks (\(\mathbf{I}_{+,\text{rip}}\) and \(\mathbf{I}_{\text{hyst},+1}\)). Using the measured \(-3\theta_v\) and \(+3\theta_v\) Cartesian vectors, reconstruct and subtract both leaks before solving for R and L:
• Reconstruct Saliency Mirror Leak \(\mathbf{I}_{+,\text{rip}}\):
In Mode A, \(\phi_{+,\text{rip}} + \phi_{-3} = 2\theta_{\text{sal}} - \delta_1 + \delta_3 = 2\phi_- - 3\delta_1 + \delta_3\). Rotating the conjugate of \([I_{d,-3},\; I_{q,-3}]^T\) by (2φ₋ - 3δ₁ + δ₃) and scaling by \(\frac{Z_{3}}{Z_{1}}\) yields \(\mathbf{I}_{+,\text{rip}}\).
• Reconstruct Hysteresis Mirror Leak \(\mathbf{I}_{\text{hyst},+1}\):
Because \(\phi_{\text{hyst},+1} - \phi_{\text{hyst},+3,\text{A}} = \delta_1 + \delta_3\), rotate \([I_{d,+3},\; I_{q,+3}]^T\) forward by (δ₁ + δ₃) and scale by \(\frac{Z_{3}}{Z_{1}}\):
\(\left[\begin{matrix}I_{d,\text{hyst},+1}\\ I_{q,\text{hyst},+1}\end{matrix}\right]=\frac{Z_{3}}{Z_{1}}\left[\begin{matrix}\cos (\delta _{1}+\delta _{3})&-\sin (\delta _{1}+\delta _{3})\\ \sin (\delta _{1}+\delta _{3})&\cos (\delta _{1}+\delta _{3})\end{matrix}\right]\left[\begin{matrix}I_{d,+3}\\ I_{q,+3}\end{matrix}\right]\)
• Clean Fundamental Vector:
\(\left[\begin{matrix}I_{d,+1}\\ I_{q,+1}\end{matrix}\right]=\left[\begin{matrix}I_{d,+1,\text{raw}}\\ I_{q,+1,\text{raw}}\end{matrix}\right]-\left[\begin{matrix}I_{d,\text{rip}}\\ I_{q,\text{rip}}\end{matrix}\right]-\left[\begin{matrix}I_{d,\text{hyst},+1}\\ I_{q,\text{hyst},+1}\end{matrix}\right]\)
(Note: Because Z₁ and Z₃ depend mildly on R and L, run one initial pass with raw \(\mathbf{I}_{\text{raw},+1}\) to estimate R, L, compute Z₃/Z₁ and δ₁, δ₃, subtract the leaks, and recompute R, L in a second pass.)

2. Derive R, L, \(L_{\text{sal}}\), \(\theta _{\text{sal}}\), and \(R_{\text{hyst}}\) from Mode A

• Stator Resistance (R) & Base Inductance (L):
\(R_{\text{DC}}=\frac{V_{\text{DC}}}{I_{x,\text{DC}}},\qquad R_{\text{AC}}=\frac{V_{\text{drive}}\,I_{d,+1}}{I_{d,+1}^{2}+I_{q,+1}^{2}},\qquad L=\frac{-V_{\text{drive}}\,I_{q,+1}}{\omega _{\text{drive}}\,k_{L}\,(I_{d,+1}^{2}+I_{q,+1}^{2})}\)
• Saliency Inductance (\(L_{\text{sal}}\)) & Saliency Angle (\(\theta _{\text{sal}}\)):
\(L_{\text{sal}}=\frac{V_{\text{drive}}\sqrt{I_{d,-1}^{2}+I_{q,-1}^{2}}}{\omega _{\text{drive}}\,k_{L}\,(I_{d,+1}^{2}+I_{q,+1}^{2})}\)
\(\left[\begin{matrix}I_{d,\text{sal}}\\ I_{q,\text{sal}}\end{matrix}\right]=\frac{1}{\sqrt{I_{d,+1}^{2}+I_{q,+1}^{2}}}\left[\begin{matrix}I_{d,+1}&-I_{q,+1}\\ I_{q,+1}&I_{d,+1}\end{matrix}\right]\left[\begin{matrix}I_{d,-1}\\ I_{q,-1}\end{matrix}\right]\implies \theta _{\text{sal}}=\mathrm{atan2}(I_{q,\text{sal}},\;I_{d,\text{sal}})\)
• Hysteresis Parameter (\(R_{\text{hyst}}\)) from \(+2\theta_v\) (or \(+3\theta_v\)):
\(R_{\text{hyst}}=\frac{Z_{2}\sqrt{I_{d,+2}^{2}+I_{q,+2}^{2}}}{\omega _{\text{drive}}\,k_{H}\,k_{L}\,\big(I_{d,+1}^{2}+I_{q,+1}^{2}+I_{x,\text{DC}}^{2}\big)}=\frac{Z_{3}\sqrt{I_{d,+3}^{2}+I_{q,+3}^{2}}}{\omega _{\text{drive}}\,k_{H}\,k_{L}\,I_{x,\text{DC}}\sqrt{I_{d,+1}^{2}+I_{q,+1}^{2}}}\)

3. Derive \(L_{q}\), \(V_{\text{bemf}}\), and Verify \(R_{\text{hyst}}\) from Mode B

Project the cleaned Mode B \(+1\omega_{\text{rotor}}\) fundamental current onto the rotor's Cartesian \((d_r, q_r)\) frame (\(\theta_e = \theta_v - \beta\), with \(v_{d_r} = -V_{\text{drive}}\sin\beta\) and \(v_{q_r} = V_{\text{drive}}\cos\beta\)):
• Verify \(L_q = L + L_{\text{sal}}\) from the Rotor \(d_{r}\)-Axis (Zero Back-EMF):
\(L_{q}=\frac{R\,I_{d_{r}}-v_{d_{r}}}{\omega _{\text{drive}}\,k_{L}\,I_{q_{r}}}\)
• Extract Back-EMF (\(V_{\text{bemf}}\) & \(\lambda _{m}k_{E}\)) from the Rotor \(q_{r}\)-Axis:
\(V_{\text{bemf}}=v_{q_{r}}-R\,I_{q_{r}}-\omega _{\text{drive}}\,(L-L_{\text{sal}})\,k_{L}\,I_{d_{r}},\qquad \lambda _{m}k_{E}=\frac{V_{\text{bemf}}}{\omega _{\text{drive}}}\)
• Cross-Check \(R_{\text{hyst}}\) from Mode B (\(+3\omega_{\text{rotor}}\) Frame, After Subtracting \(\frac{19}{7}\theta_v\) Obliquity):
\(R_{\text{hyst}}=\frac{Z_{3}\sqrt{I_{d,+3,\text{B}}^{2}+I_{q,+3,\text{B}}^{2}}}{\omega _{\text{drive}}\,k_{H}\,k_{L}\,\big(I_{d_{r}}^{2}+I_{q_{r}}^{2}\big)}\)
Would you like to write out the exact Cartesian rotation identity for reconstructing \(\mathbf{I}_{+,\text{rip}}\) from \([I_{d,-3}, I_{q,-3}]\) and \([I_{d,-1}, I_{q,-1}]\) without any intermediate atan2 calls?
