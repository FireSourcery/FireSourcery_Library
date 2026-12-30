---
type: design
---

# Kv convention

    Ke_mech = 60 / (2π · Kv)                     [V·s/rad mech]
    ψ_f     = Ke_mech / (P · M)                  [Wb, phase peak]
    ψ_pu    = ω_base_rpm / (M · Kv · V_base)     60/(2π·P) cancels

- M = 2: Kv observed at bus voltage, phase-peak BEMF = V/2 at Kv · V. Used by `*_of_kv`. ψ_pu = 0.5 at Kv · V_base.
- M = √3: line-to-line rating. `psi_pu_of_ke`. `kv_of_kv_ll` gives the M = 2 Kv, Kv_LL · √3/2.

    Kt_FOC = (3/2) · P · ψ_f = 45 / (π · Kv · M)     [Nm/A, peak iq, P cancels]
    Kt_rms = √2 · Kt_FOC                             [Nm/A_rms]

60 / (2π · Kv) is Ke_mech, not Kt: at M = 2 it is 4/3 of Kt_FOC and 0.94 of Kt_rms.

Vendor bases to internal phase peak: Kv_phase = √3 · Kv_LL_pk, Kv_pk = Kv_rms / √2.

ψ_pu > 1.0 when rpm_max / (Kv · M) > V_base (field-weakening region). ψ_pu < 1.0 when the motor reaches its mechanical limit before voltage saturation.

## Kv from a Run

    Kv = rpm / (2 · √(Vd² + Vq²))

At no load, with Id near 0 and the voltage below the circle, the phase voltage is the back-EMF, apart from Rs · Iq.
A nameplate's rated rpm / rated volts is not Kv: the rated point is under load, at a voltage the maker chose.
