# SVPWM Math

| Concept | Equation | In `svpwm_math.h` |
|---|---|---|
| [Zero Sequence](#zero-sequence) | $v_0 = k(v_{max} - 1) + (1 - k)\,v_{min}$ | `svpwm_clamp()`, `svpwm_midclamp()`, `svpwm_midclamp_transform()` |
| [Ceiling](#ceiling) | $v_0 = \mathrm{clamp}\left(v_{max} - D,\ \tfrac{v_{max} + v_{min} - 1}{2},\ v_{min}\right)$ | `svpwm_midclamp_ceiling()` |
| [Highest Duty](#highest-duty) | $P = k + (1 - k)\sqrt{3}\,r$ | `svpwm_midclamp_duty_peak()`, `svpwm_midclamp_radius()`, `svpwm_midclamp_ceiling_radius()`, `SVPWM_MIDCLAMP_*` |
| [Window](#window) | $P = 1 - w$ | `SVPWM_DUTY_PEAK_OF_WINDOW`, `SVPWM_*_RADIUS_OF_WINDOW` |
| [Normalization](#normalization) | $v = v_{phase} / V_{bus}$ | `svpwm_norm_vbus_inv()`, `svpwm_norm_vbus()`, `svpwm_vphase_pu()` |
| [Constant Expressions](#constant-expressions) | | `SVPWM_*`, `_SVPWM_FRACT16_OF` |

## Terms

| Symbol | Code | Is | Range |
|---|---|---|---|
| $v_a, v_b, v_c$ | `vA`, `vB`, `vC` | Phase voltage over $V_{bus}$ | $[-1/\sqrt{3},\ 1/\sqrt{3}]$, the linear range |
| $v_{max}, v_{min}$ | `vMax`, `vMin` | Highest and lowest of the three | |
| $s$ | | $v_{max} - v_{min}$, the largest line-to-line voltage at this instant | $[0, 1]$ |
| $r$ | `radius` | $\lvert v \rvert / V_{bus}$, the phase voltage amplitude | $[0,\ 1/\sqrt{3}]$ |
| $v_0$ | `vZero` | Zero sequence, subtracted from every phase | |
| $d$ | | Duty, $v - v_0$: the high side's share of the period | $[0, 1]$ |
| $k$ | `k` | Null time at O111, all high; $1 - k$ at O000, all low | $[0, 1]$ |
| $P$ | `dutyPeak` | Highest duty over a cycle | $[\tfrac{1}{2}, 1]$ |
| $D$ | `dutyCeiling` | Ceiling on the highest duty | |
| $w$ | `Window / Period` | Low-side window: the low side's share of the period | |

## Zero Sequence

| Quantity | Equation |
|---|---|
| Zero sequence | $v_0 = k(v_{max} - 1) + (1 - k)\,v_{min}$ |
| Duty | $d = v - v_0$ |
| Lowest duty | $k(1 - s)$ |
| Highest duty | $s + k(1 - s)$ |
| Its low-side window | $(1 - k)(1 - s)$, the shortest of the three |

| $k$ | Placement | $v_0$ |
|---|---|---|
| $0$ | Bottom clamp | $v_{min}$ |
| $\tfrac{1}{2}$ | Midclamp | $\tfrac{v_{max} + v_{min} - 1}{2}$ |
| $1$ | Top clamp | $v_{max} - 1$ |

#### The zero sequence shifts every duty equally, so the line-to-line voltages are the same for any $k$.
Only the null time moves: toward O111 as $k$ rises, toward O000 as it falls.

## Ceiling

| Quantity | Equation |
|---|---|
| $k$ for $P = D$ | $\tfrac{D - s}{1 - s}$, held to $[0, \tfrac{1}{2}]$ |
| $v_0$ | $\mathrm{clamp}\left(v_{max} - D,\ \tfrac{v_{max} + v_{min} - 1}{2},\ v_{min}\right)$ |

| While | $v_0$ | Placement |
|---|---|---|
| Midclamp's $P \le D$ | $\tfrac{v_{max} + v_{min} - 1}{2}$ | Midclamp |
| Midclamp's $P > D$, $s \le D$ | $v_{max} - D$ | $P = D$ |
| $s > D$ | $v_{min}$ | Bottom clamp |

#### $v_0$ is linear in $k$, so clamping $v_0$ holds $k$ without the division.

| $D$ | Over $r$ |
|---|---|
| $\sqrt{3}/2$ | Midclamp below $0.423$; $P = D$ over the whole cycle from $0.488$; bottom clamp at each line-to-line peak from $0.5$, over the whole cycle at $1/\sqrt{3}$ |
| `FRACT16_MAX` | Midclamp across the linear range |

## Highest Duty

| Placement | $P$ at $r$ | Largest $r$ for $P$ |
|---|---|---|
| General, $k$ | $k + (1 - k)\sqrt{3}\,r$ | $\tfrac{P - k}{(1 - k)\sqrt{3}}$ |
| Midclamp, $k = \tfrac{1}{2}$ | $\tfrac{1}{2} + \tfrac{\sqrt{3}}{2}\,r$ | $\tfrac{2P - 1}{\sqrt{3}}$ |
| Bottom clamp, $k = 0$ | $\sqrt{3}\,r$ | $P / \sqrt{3}$ |
| Ceiling $D$ | Midclamp's, held to $D$; $\sqrt{3}\,r$ once that passes $D$ | Midclamp's for $P < D$; $P / \sqrt{3}$ for $P \ge D$ |

#### The highest duty peaks at each line-to-line peak, where $s = \sqrt{3}\,r$.
Each row is $s + k(1 - s)$ at that $s$; the last column solves it for $r$.

## Window

| Quantity | Equation |
|---|---|
| Highest duty | $P = 1 - w$ |
| Largest $r$, general $k$ | $\tfrac{1 - w / (1 - k)}{\sqrt{3}}$ |
| Midclamp | $\tfrac{1 - 2w}{\sqrt{3}}$ |
| Bottom clamp | $\tfrac{1 - w}{\sqrt{3}}$ |
| Ceiling $D$ | Bottom clamp's while $D \le 1 - w$, which $D = \sqrt{3}/2$ meets for $w \le 0.134$; midclamp's past it |

#### A low-side window $w$ leaves a highest duty of $1 - w$.
[ModulationLimit.md](../../Docs/Design/ModulationLimit.md) explains why the window matters to current sensing.

## Implementation

`svpwm_clamp()` at $k$ = 16384 matches `svpwm_midclamp()` within 1 LSB.

### Normalization

| Function | Computes | Per call |
|---|---|---|
| `svpwm_norm_vbus_inv(vBusInv_pu, v)` | $v \cdot \mathtt{vBusInv\_pu} / 2^{15}$, with $\mathtt{vBusInv\_pu} \cdot \mathtt{vBus\_pu} = 2^{30}$ | Multiply |
| `svpwm_norm_vbus(vBus_pu, v)` | $v / V_{bus}$ | Divide |
| `svpwm_vphase_pu(vBus_pu, v)` | $v \cdot V_{bus}$ | Multiply |

### Constant Expressions

| Form | For | Rounds |
|---|---|---|
| Macro, `SVPWM_*` | `FOC_V_CIRCLE_PER_V_BUS`, initializers, `static_assert` | Down |
| Function, `svpwm_*` | Run time; same fract16 values | Down |
| `SVPWM_CLAMP_RADIUS_OF_WINDOW` | Constants only: floating point, through `FRACT16()` | Down |
| `_SVPWM_FRACT16_OF(x)` | The macros' own $\sqrt{3}/2$ and $1/\sqrt{3}$ | Nearest |

#### Every form rounds the radius down, so the window is kept.

#### The macros round their own constants because `FRACT16_SQRT3_DIV_2` and `FRACT16_1_DIV_SQRT3` are objects, which GCC folds only in initializers.
An object passed as an argument keeps its comparison to run time at -O0.

## Shelved

### C23 Constant

Sat after `_SVPWM_1_DIV_SQRT3`, as the C23 form of the macro constant. It does not compile: a `constexpr` integer needs an integer constant expression, and GCC 15.2 does not take the rounded float for one.

```c
constexpr int32_t SVPWM_SQRT3_DIV_2 = _SVPWM_FRACT16_OF(0.86602540378443865);
```

### Midclamp from Phase Voltages

Sat at the end of the file. `Phase_WriteSvpwm()` in [Phase_Svpwm.h](../Phase/Phase_Svpwm.h) normalizes for every placement, and this covers midclamp only.

```c
static inline struct svpwm_abc svpwm_midclamp_vbus(uint32_t vBusInv_pu, fract16_t vA, fract16_t vB, fract16_t vC)
{
    return svpwm_midclamp(svpwm_norm_vbus_inv(vBusInv_pu, vA), svpwm_norm_vbus_inv(vBusInv_pu, vB), svpwm_norm_vbus_inv(vBusInv_pu, vC));
}
```
