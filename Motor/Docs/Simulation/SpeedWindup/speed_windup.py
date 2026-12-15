"""
Speed loop windup at the voltage circle: the cascade as built, and the three holds of
.claude/proposals/SpeedLoopAntiWindup.md (in Kelly_KMC), mirroring the C functions.

    pid_proc_pi, pid_set_output_limits, pid_capture_output_limits, pid_saturation_sign, pid_capture_output_hold
                         Math/PID/PID.c, PID.h (the sliding clamp, Docs/Decisions/0004)
    pid_proc_pi_hold     form A2, the proposal's PID_ProcPIHold: CalcPI skips the increment toward the pinned side
    ramp_next            Math/Ramp/Ramp.c
    foc_proc_i_feedback  Motor/Motor/Math/FOC.h FOC_ProcIFeedback_Base
    speed_tick           Motor/Motor/Motor.h _Motor_ApplyILimits, Motor_CaptureSpeedHold (form A1i), Motor_ProcSpeedControlOf
    plant_step           a dq PMSM with viscous and Coulomb friction, float SI, ideal inverter

Forms:
    none    as built
    A1      band hold: PID_CaptureOutputLimits caps the speed PI's band at its present output on the pinned side
    A2      integrator hold: the speed PI's integral does not move toward the pinned side
    B       reference fallback: while the ramp leads the speed toward the pinned side, the ramp's output resets to the speed
    A1+B    both, as the proposal's fourth option
    A1i     A1 with the cap lowered to the measured Iq, so the request cannot stay above what the loop delivers: the form built,
            Motor_CaptureSpeedHold (2026-12-15)

Units: the controller in fract16 per unit (32768 = 1.0) as the firmware holds it, the plant in SI.
Rates: control and current loop 10 kHz (MOTOR_CONTROL_FREQ), speed loop 1 kHz, plant 4 substeps per control cycle.

Example motor: a 2.2 kW hub motor on a 48.5 V bench supply. Its top speed at the circle, about 3700 rpm, is from the
bench; R, L and pole pairs are not recorded, so they are assumed values that give that top speed, and the inertia is
fitted to row 4. The inertia sets the current that is accelerating the motor when the Iq PI pins, which no hold but A1i
removes: speed_windup_analysis.py sweeps it.
"""
import math
import random

# ---------------------------------------------------------------------------
# Per unit, as the debug configuration sets it: V and I calibration bases, speed base = V base x Kv
# ---------------------------------------------------------------------------
FRACT16 = 32768
V_BASE = 94.0           # V
I_BASE = 625.0          # A
KV_RPM = 76.0           # rpm/V, 100 % throttle at 48 V asks for 3648 rpm
SPEED_BASE_RPM = V_BASE * KV_RPM

def pu_of_amps(a): return int(round(a / I_BASE * FRACT16))
def pu_of_volts(v): return int(round(v / V_BASE * FRACT16))
def pu_of_rpm(rpm): return int(round(rpm / SPEED_BASE_RPM * FRACT16))
def amps_of_pu(x): return x * I_BASE / FRACT16
def rpm_of_pu(x): return x * SPEED_BASE_RPM / FRACT16

# ---------------------------------------------------------------------------
# Example motor and supply
# ---------------------------------------------------------------------------
POLE_PAIRS = 5
RS = 0.040              # ohm
LD = 120e-6             # H
LQ = 120e-6
LAMBDA = 0.01338        # Wb, the no-load circle at 48.5 V lands near 3700 rpm
J = 0.016               # kg m^2, fitted: as built, row 4's settle leaves the request 74 A above Iq (the log: 72 A)
B_VISCOUS = 0.00155     # N m s, 6 A of friction current at 3700 rpm
T_COULOMB = 0.05        # N m
V_BUS = 48.5

V_CIRCLE_PER_V_BUS = 0.54   # FOC_V_CIRCLE_PER_V_BUS
V_SVPWM_PER_V_BUS = 1.0 / math.sqrt(3.0)

# ---------------------------------------------------------------------------
# Controller configuration, KMC_Default.c
# ---------------------------------------------------------------------------
CONTROL_FREQ = 10000
SPEED_FREQ = 1000
SUBSTEPS = 4
SPEED_KP, SPEED_KI = 0.1, 2.0
I_KP, I_KI = 1.0, 100.0
I_LIMIT_MOTORING = 200.0    # A
I_LIMIT_GENERATING = 20.0   # A
SPEED_RAMP_RPM_PER_S = 2700.0
TORQUE_RAMP_A_PER_S = 800.0

# ---------------------------------------------------------------------------
# PID, Math/PID/PID.c. Gains as Q15 integers: the fract16e mantissa and shift collapse to one scale here
# ---------------------------------------------------------------------------
def math_clamp(x, lo, hi): return lo if x < lo else (hi if x > hi else x)
def math_sign(x): return (x > 0) - (x < 0)

class Pid:
    def __init__(self, kp, ki, freq):
        self.kp_q15 = int(round(kp * FRACT16))
        self.ki_per_tick_q15 = ki * FRACT16 / freq    # increment into the Q15 accumulator per unit error, fractional as fract16e keeps it
        self.integral_accum = 0                       # << 15
        self.output_min = -32768
        self.output_max = 32767
        self.output = 0

    def integral(self): return self.integral_accum >> 15

def calc_pi(pid, error, hold=0):
    """ CalcPI, the sliding clamp. hold != 0 (form A2): the increment is skipped when it moves toward the held side """
    proportional = (pid.kp_q15 * error) >> 15
    integral_min = math_clamp(pid.output_min - proportional, pid.output_min, pid.output_max) << 15
    integral_max = math_clamp(pid.output_max - proportional, pid.output_min, pid.output_max) << 15
    increment = int(pid.ki_per_tick_q15 * error)
    if (hold != 0) and (math_sign(error) == hold): increment = 0
    pid.integral_accum = math_clamp(pid.integral_accum + increment, integral_min, integral_max)
    return proportional + (pid.integral_accum >> 15)

def pid_proc_pi(pid, feedback, setpoint):
    pid.output = math_clamp(calc_pi(pid, setpoint - feedback), pid.output_min, pid.output_max)
    return pid.output

def pid_proc_pi_hold(pid, feedback, setpoint, hold):
    pid.output = math_clamp(calc_pi(pid, setpoint - feedback, hold), pid.output_min, pid.output_max)
    return pid.output

def pid_capture_output_limits(pid, lo, hi):
    if hi >= lo: pid.output_min, pid.output_max = lo, hi

def pid_set_output_limits(pid, lo, hi):
    if hi >= lo:
        pid.output_min, pid.output_max = lo, hi
        pid.integral_accum = math_clamp(pid.integral_accum, lo << 15, hi << 15)

def pid_saturation_sign(pid):
    return 1 if pid.output == pid.output_max else (-1 if pid.output == pid.output_min else 0)

def pid_capture_output_hold(pid, side, realized):
    """ PID_CaptureOutputHold: on side, the band stops at the lower of the present output and realized (A1i; A1 passes the output itself) """
    if side > 0: pid_capture_output_limits(pid, pid.output_min, math_clamp(min(pid.output, realized), pid.output_min, pid.output_max))
    elif side < 0: pid_capture_output_limits(pid, math_clamp(max(pid.output, realized), pid.output_min, pid.output_max), pid.output_max)

def pid_saturation_sign_margin(pid, margin):
    """ The proposal's other saturation signal: within margin of the bound. margin 0 is PID_SaturationSign """
    return 1 if pid.output >= pid.output_max - margin else (-1 if pid.output <= pid.output_min + margin else 0)

# ---------------------------------------------------------------------------
# Ramp, Math/Ramp/Ramp.c ramp_next. Float accumulator for the sub-LSB rate
# ---------------------------------------------------------------------------
class Ramp:
    def __init__(self, rate_per_tick):
        self.rate = rate_per_tick
        self.output = 0.0
        self.lo, self.hi = -32768, 32767

    def proc_next_of(self, target):
        target = math_clamp(target, self.lo, self.hi)
        self.output += math_clamp(target - self.output, -self.rate, self.rate)
        return int(self.output)

# ---------------------------------------------------------------------------
# FOC, Motor/Motor/Math/FOC.h FOC_ProcIFeedback_Base: Vd first within the circle, then Vq within what Vd leaves, intersected with VLimit
# ---------------------------------------------------------------------------
def foc_proc_i_feedback(pid_id, pid_iq, v_circle, v_limit, id_meas, iq_meas, id_req, iq_req):
    pid_capture_output_limits(pid_id, -v_circle, v_circle)
    vd = pid_proc_pi(pid_id, id_meas, id_req)
    vq_circle = int(math.sqrt(max(v_circle * v_circle - vd * vd, 0)))
    pid_capture_output_limits(pid_iq, max(-vq_circle, -v_limit), min(vq_circle, v_limit))
    vq = pid_proc_pi(pid_iq, iq_meas, iq_req)
    return vd, vq

# ---------------------------------------------------------------------------
# Plant: dq PMSM, amplitude-invariant frame, Euler substeps
# ---------------------------------------------------------------------------
class Plant:
    def __init__(self):
        self.id = 0.0
        self.iq = 0.0
        self.w_mech = 0.0   # rad/s

    def rpm(self): return self.w_mech * 60.0 / (2.0 * math.pi)

    def step(self, vd, vq, dt):
        we = self.w_mech * POLE_PAIRS
        did = (vd - RS * self.id + we * LQ * self.iq) / LD
        diq = (vq - RS * self.iq - we * (LD * self.id + LAMBDA)) / LQ
        torque = 1.5 * POLE_PAIRS * (LAMBDA * self.iq + (LD - LQ) * self.id * self.iq)
        friction = B_VISCOUS * self.w_mech + T_COULOMB * math_sign(self.w_mech)
        self.id += did * dt
        self.iq += diq * dt
        self.w_mech += (torque - friction) / J * dt

# ---------------------------------------------------------------------------
# Scenarios. Times in s. id_steps: (t, Id request in A), the field-weakening step at IfwLimit (50 A)
# ---------------------------------------------------------------------------
SCENARIOS = {
    # The small motor's field-weakening log: a request above the circle's speed for about 2 s, then field weakening frees voltage
    "fw":   { "title": "Request above the circle, then a field-weakening step", "speed_rpm": 4253.0, "t_end": 9.0, "id_steps": [(3.5, -50.0)] },
    # The hub motor's row 4: 100 % throttle, 3647 rpm, just under the circle's no-load speed
    "row4": { "title": "Request just under the circle's speed", "speed_rpm": 3647.0, "t_end": 8.0, "id_steps": [] },
}
FORMS = ["none", "A1", "A2", "B", "A1+B", "A1i"]

def simulate(scenario, form, noise_amps=0.0, seed=1, log_every=10, margin=0.0):
    """ Returns a dict of lists, one row per speed tick (log_every control cycles). margin: the saturation signal's, a fraction of the circle """
    sc = SCENARIOS[scenario] if isinstance(scenario, str) else scenario
    rng = random.Random(seed)
    plant = Plant()
    pid_speed = Pid(SPEED_KP, SPEED_KI, SPEED_FREQ)
    pid_id = Pid(I_KP, I_KI, CONTROL_FREQ)
    pid_iq = Pid(I_KP, I_KI, CONTROL_FREQ)
    speed_ramp = Ramp(pu_of_rpm(SPEED_RAMP_RPM_PER_S) / SPEED_FREQ)
    torque_ramp = Ramp(pu_of_amps(TORQUE_RAMP_A_PER_S) / CONTROL_FREQ)

    v_circle = pu_of_volts(V_CIRCLE_PER_V_BUS * V_BUS)
    v_limit = pu_of_volts(V_SVPWM_PER_V_BUS * V_BUS)
    margin_pu = int(margin * v_circle)
    parts = set(form.split("+"))   # a combined form, e.g. A1+B
    i_lo, i_hi = -pu_of_amps(I_LIMIT_GENERATING), pu_of_amps(I_LIMIT_MOTORING)
    speed_target = pu_of_rpm(sc["speed_rpm"])
    dt = 1.0 / (CONTROL_FREQ * SUBSTEPS)
    n = int(sc["t_end"] * CONTROL_FREQ)
    ticks_per_speed = CONTROL_FREQ // SPEED_FREQ

    log = {k: [] for k in ("t", "rpm", "ramp_rpm", "req_a", "iq_a", "id_a", "vq", "vq_max", "pinned", "integral_a")}
    id_req = 0
    iq_req = 0
    iq_meas = 0
    pinned = 0
    for k in range(n):
        t = k / CONTROL_FREQ
        for (t_step, amps) in sc["id_steps"]:
            if t >= t_step: id_req = pu_of_amps(amps)

        if k % ticks_per_speed == 0:
            speed = pu_of_rpm(plant.rpm())
            # _Motor_ApplyILimits: the persistent band, every tick
            pid_set_output_limits(pid_speed, i_lo, i_hi)
            torque_ramp.lo, torque_ramp.hi = i_lo, i_hi
            pinned = pid_saturation_sign_margin(pid_iq, margin_pu)    # the Iq PI's last cycle
            if "A1i" in parts: pid_capture_output_hold(pid_speed, pinned, iq_meas)          # Motor_CaptureSpeedHold, as built
            elif "A1" in parts: pid_capture_output_hold(pid_speed, pinned, pid_speed.output)
            if "B" in parts:
                if (pinned != 0) and (math_sign(speed_ramp.output - speed) == pinned): speed_ramp.output = float(speed)
            setpoint = speed_ramp.proc_next_of(speed_target)
            if "A2" in parts: iq_target = pid_proc_pi_hold(pid_speed, speed, setpoint, pinned)
            else: iq_target = pid_proc_pi(pid_speed, speed, setpoint)

        iq_req = torque_ramp.proc_next_of(iq_target)
        id_meas = pu_of_amps(plant.id + rng.gauss(0.0, noise_amps)) if noise_amps else pu_of_amps(plant.id)
        iq_meas = pu_of_amps(plant.iq + rng.gauss(0.0, noise_amps)) if noise_amps else pu_of_amps(plant.iq)
        vd, vq = foc_proc_i_feedback(pid_id, pid_iq, v_circle, v_limit, id_meas, iq_meas, id_req, iq_req)
        vd_v, vq_v = vd * V_BASE / FRACT16, vq * V_BASE / FRACT16
        for _ in range(SUBSTEPS): plant.step(vd_v, vq_v, dt)

        if k % log_every == 0:
            log["t"].append(t)
            log["rpm"].append(plant.rpm())
            log["ramp_rpm"].append(rpm_of_pu(speed_ramp.output))
            log["req_a"].append(amps_of_pu(pid_speed.output))
            log["iq_a"].append(plant.iq)
            log["id_a"].append(plant.id)
            log["vq"].append(vq)
            log["vq_max"].append(pid_iq.output_max)
            log["pinned"].append(pinned)    # as the last speed tick read it
            log["integral_a"].append(amps_of_pu(pid_speed.integral()))
    return log

# ---------------------------------------------------------------------------
# Figure: per scenario, speed against the ramp, and the speed PI's request against Iq, one line per form
# ---------------------------------------------------------------------------
FORM_COLORS = {"none": "#c0392b", "A1": "#2e86c1", "A2": "#27ae60", "B": "#8e44ad", "A1+B": "#17202a", "A1i": "#e67e22"}
FORM_LABELS = {"none": "as built", "A1": "A1 band hold", "A2": "A2 integrator hold", "B": "B reference fallback", "A1+B": "A1 + B", "A1i": "A1i, hold at Iq (built)"}

if __name__ == "__main__":
    import matplotlib.pyplot as plt
    runs = {(s, f): simulate(s, f) for s in SCENARIOS for f in FORMS}
    fig, axes = plt.subplots(2, len(SCENARIOS), figsize=(13, 7.5), sharex="col")
    for col, s in enumerate(SCENARIOS):
        ax_speed, ax_req = axes[0][col], axes[1][col]
        ax_speed.axhline(SCENARIOS[s]["speed_rpm"], color="#555", linewidth=0.8, linestyle=":", label="request")
        for f in FORMS:
            r = runs[(s, f)]
            ax_speed.plot(r["t"], r["rpm"], color=FORM_COLORS[f], linewidth=1.2, label=FORM_LABELS[f])
            ax_req.plot(r["t"], [a - b for a, b in zip(r["req_a"], r["iq_a"])], color=FORM_COLORS[f], linewidth=1.2, label=FORM_LABELS[f])
        for (t_step, amps) in SCENARIOS[s]["id_steps"]:
            for ax in (ax_speed, ax_req): ax.axvline(t_step, color="#999", linewidth=0.8, linestyle="--")
            ax_speed.annotate(f"Id step {amps:.0f} A", (t_step, ax_speed.get_ylim()[0]), xytext=(4, 6), textcoords="offset points", fontsize=8, color="#555")
        ax_speed.set_title(SCENARIOS[s]["title"], fontsize=10)
        ax_speed.set_ylabel("speed [rpm]")
        ax_req.set_ylabel("speed PI request − Iq [A]")
        ax_req.set_xlabel("t [s]")
        ax_req.axhline(0, color="#555", linewidth=0.6)
        ax_speed.grid(alpha=0.3); ax_req.grid(alpha=0.3)
    axes[0][0].legend(fontsize=8, loc="lower right")
    fig.suptitle("Speed PI at the voltage circle: as built and the holds (example hub motor, 48.5 V, circle 0.54 of the bus, J fitted to row 4)", fontsize=11)
    fig.tight_layout()
    fig.savefig(__file__.replace("speed_windup.py", "SpeedWindup.png"), dpi=120)
    plt.show()
