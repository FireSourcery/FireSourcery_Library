"""
The flicker leak: noise on the sampled Id, Iq makes the Iq PI's saturation flag drop out on some speed ticks, and a
dropped tick integrates as if unheld. Over the fw scenario's pinned stretch (2.0 to 3.49 s, before the field-weakening
step), per noise level and form: the share of speed ticks that read the flag set, and the rise of request - Iq.
A1 and A2 also with the proposal's other saturation signal, the bound less a margin (2 % of the circle, inside field
weakening's 5 %).

Draws SpeedWindupFlicker.png and prints the table.
"""
import speed_windup as m

NOISE_A = (0.0, 0.5, 1.0, 2.0, 4.0)     # rms on each sampled current
# (form, saturation-signal margin as a fraction of the circle, label suffix, line style)
ENTRIES = [("A1", 0.0, "", "-"), ("A2", 0.0, "", "-"), ("B", 0.0, "", "-"), ("A1+B", 0.0, "", "-"), ("A1i", 0.0, "", "-"),
           ("A1", 0.02, ", margin 2 %", "--"), ("A2", 0.02, ", margin 2 %", "--")]
T0, T1 = 2.0, 3.49

def window(r, key):
    return [v for t, v in zip(r["t"], r[key]) if T0 <= t <= T1]

def leak(r):
    g = [a - b for a, b in zip(window(r, "req_a"), window(r, "iq_a"))]
    pinned = window(r, "pinned")
    return sum(1 for p in pinned if p > 0) / len(pinned), (g[-1] - g[0]) / (T1 - T0), g[-1]

if __name__ == "__main__":
    results = {(f, mg, s): leak(m.simulate("fw", f, noise_amps=s, seed=3, margin=mg)) for f, mg, _, _ in ENTRIES for s in NOISE_A}
    unheld = leak(m.simulate("fw", "none"))
    print("Flicker leak, fw pinned stretch %.2f-%.2f s, J = %.3f" % (T0, T1, m.J))
    print("as built, no noise: request - Iq rises %.1f A/s to %.1f A (the motoring limit stops it)" % (unheld[1], unheld[2]))
    print("  %-6s %7s %8s | %10s %12s %12s" % ("form", "margin", "noise A", "flag set", "rise A/s", "gap at end A"))
    for f, mg, _, _ in ENTRIES:
        for s in NOISE_A:
            share, rise, end = results[(f, mg, s)]
            print("  %-6s %6.0f%% %8.1f | %9.0f %% %12.2f %12.1f" % (f, 100.0 * mg, s, 100.0 * share, rise, end))

    import matplotlib.pyplot as plt
    fig, (ax_share, ax_rise) = plt.subplots(1, 2, figsize=(11, 4.2))
    for f, mg, suffix, style in ENTRIES:
        ax_share.plot(NOISE_A, [100.0 * results[(f, mg, s)][0] for s in NOISE_A], marker="o", linestyle=style, color=m.FORM_COLORS[f], label=m.FORM_LABELS[f] + suffix)
        ax_rise.plot(NOISE_A, [results[(f, mg, s)][1] for s in NOISE_A], marker="o", linestyle=style, color=m.FORM_COLORS[f], label=m.FORM_LABELS[f] + suffix)
    ax_share.set_xlabel("noise on sampled Id, Iq [A rms]"); ax_share.set_ylabel("speed ticks reading the flag set [%]")
    ax_rise.set_xlabel("noise on sampled Id, Iq [A rms]"); ax_rise.set_ylabel("rise of request − Iq while pinned [A/s]")
    ax_rise.axhline(0, color="#555", linewidth=0.6)
    ax_rise.set_title("as built, for scale: %.0f A/s" % unheld[1], fontsize=9)
    for ax in (ax_share, ax_rise): ax.grid(alpha=0.3)
    ax_share.legend(fontsize=8)
    fig.suptitle("Flicker leak while the Iq PI is pinned (fw scenario, %.2f–%.2f s)" % (T0, T1), fontsize=11)
    fig.tight_layout()
    fig.savefig(__file__.replace("speed_windup_flicker.py", "SpeedWindupFlicker.png"), dpi=120)
    plt.show()
