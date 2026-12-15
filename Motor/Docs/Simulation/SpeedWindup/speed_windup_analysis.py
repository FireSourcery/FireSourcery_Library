"""
The checks behind SpeedWindup.png, per scenario and form, and how they move with the inertia.

    fw      request - Iq just before the field-weakening step (the windup the form leaves), the speed's overshoot
            past the request after the step, and the time from the step until the speed stays within 1 % of it
    row4    the largest request - Iq, the time the speed spends more than 20 rpm above the request, the speed at the end
    flips   changes of the Iq PI's saturation flag as the speed tick reads it, per second, no noise

The inertia sets the current that is accelerating the motor when the Iq PI pins: the request still holds it then,
and only A1 (once the error turns) and A1i clear it.
"""
import speed_windup as m

J_SWEEP = (0.004, m.J, 0.04)

def gap(r): return [a - b for a, b in zip(r["req_a"], r["iq_a"])]

def flips_per_s(r):
    return sum(1 for a, b in zip(r["pinned"], r["pinned"][1:]) if a != b) / r["t"][-1]

def metrics_fw(r, sc):
    t_step, req = sc["id_steps"][0][0], sc["speed_rpm"]
    i_step = next(i for i, t in enumerate(r["t"]) if t >= t_step)
    held = gap(r)[i_step - 1]
    over = max(r["rpm"][i_step:]) - req
    outside = [r["t"][i] for i in range(i_step, len(r["t"])) if abs(r["rpm"][i] - req) > 0.01 * req]
    settle = (outside[-1] - t_step) if outside else 0.0
    settled = abs(r["rpm"][-1] - req) <= 0.01 * req
    return held, over, settle, settled

def metrics_row4(r, sc):
    req = sc["speed_rpm"]
    above = sum(1 for x in r["rpm"] if x > req + 20.0) / m.SPEED_FREQ
    return max(gap(r)), above, r["rpm"][-1]

def run(j):
    m.J = j
    rows = []
    for f in m.FORMS:
        fw = m.simulate("fw", f)
        r4 = m.simulate("row4", f)
        rows.append((f, metrics_fw(fw, m.SCENARIOS["fw"]), metrics_row4(r4, m.SCENARIOS["row4"]), flips_per_s(fw), flips_per_s(r4)))
    return rows

if __name__ == "__main__":
    j_fit = m.J
    print("Speed PI at the voltage circle. Example hub motor, 48.5 V, circle 0.54 of the bus, speed PI Kp 0.1 Ki 2.0, ramp 2700 rpm/s")
    print("fw: request %.0f rpm, Id step %.0f A at %.1f s.  row4: request %.0f rpm, top speed at the circle ~3695 rpm" %
          (m.SCENARIOS["fw"]["speed_rpm"], m.SCENARIOS["fw"]["id_steps"][0][1], m.SCENARIOS["fw"]["id_steps"][0][0], m.SCENARIOS["row4"]["speed_rpm"]))
    for j in J_SWEEP:
        print()
        print("J = %.3f kg m^2%s" % (j, "  (fitted to row 4)" if j == j_fit else ""))
        print("  %-5s | %-36s | %-32s | %s" % ("", "fw: held gap  overshoot  settle", "row4: max gap  above  end rpm", "flips/s fw row4"))
        for f, (held, over, settle, settled), (gmax, above, end), ffw, fr4 in run(j):
            settle_s = ("%5.2f s" % settle) if settled else (">%4.2f s" % settle)
            print("  %-5s | %8.1f A %8.0f rpm  %s | %8.1f A %6.2f s %8.0f | %6.1f %6.1f" % (f, held, over, settle_s, gmax, above, end, ffw, fr4))
    m.J = j_fit
