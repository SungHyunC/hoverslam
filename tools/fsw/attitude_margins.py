#!/usr/bin/env python3
"""Stability margins of the fsw attitude loop with the gimbal-trim observer.

Prints the margins table of docs/fsw/README.md ("Gimbal trim"). Requires numpy.

Per gimbal axis, normalised by the authority fsw assumes (a0 = r_z T / I = 1; T and I cancel
out of the PD and of the angle-bias observer, so this holds at every thrust and mass):

  plant      theta'' = k g,  servo g' = (u_d - g) / tau,  u_d = u delayed `delay` cycles
  observer   r = w - w_hat;  w_hat += (u_prev + b_hat + l1 r) dt;  b_hat += l2 r dt
  control    delta = -b_hat - (kp (theta - b_hat) + kd w)   (b_hat updated first, as in fsw)

k is the real authority over fsw's (inertia -20 % -> 1.25). The plant is ZOH-exact at the
100 Hz cycle; the observer is fsw's forward-Euler update. The loop is broken at the gimbal
command: the plant and the observer (u_prev) both see the broken-loop input. The phase margin
is the smallest over all gain crossings; the gain margin is the smallest positive one over
all -180 deg crossings.

  python3 tools/fsw/attitude_margins.py
"""
import cmath
import math

import numpy as np

DT = 0.01  # [s] fsw cycle
KP, KD = 6.0, 4.5  # fsw/config/fsw.toml [attitude]


def expm(m):
    """Matrix exponential by scaling and squaring (the matrices here are small and benign)."""
    n = max(0, int(math.ceil(math.log2(max(np.linalg.norm(m, 1), 1e-12)))) + 4)
    a = m / (2**n)
    out = np.eye(m.shape[0])
    term = np.eye(m.shape[0])
    for i in range(1, 20):
        term = term @ a / i
        out = out + term
    for _ in range(n):
        out = out @ out
    return out


def loop(k, tau, wo, delay):
    """Discrete state space (A, B, C) from the broken-loop command u[k] to fsw's delta[k]."""
    # Continuous plant x = [g, theta, w], input u_d.
    ac = np.array([[-1 / tau, 0, 0], [0, 0, 1], [k, 0, 0]], dtype=float)
    bc = np.array([[1 / tau], [0], [0]], dtype=float)
    big = np.zeros((4, 4))
    big[:3, :3] = ac
    big[:3, 3:] = bc
    e = expm(big * DT)
    ad, bd = e[:3, :3], e[:3, 3:]
    l1, l2 = 2 * wo, wo * wo
    # State: plant (3), w_hat, b_hat, delay line u[k-1] .. u[k-delay].
    n = 3 + 2 + delay
    a = np.zeros((n, n))
    b = np.zeros((n, 1))
    a[:3, :3] = ad
    a[:3, 4 + delay : 5 + delay] = bd  # the plant sees u[k-delay]
    iw, ib, iu1 = 3, 4, 5
    a[iw, 2] += l1 * DT
    a[iw, iw] += 1 - l1 * DT
    a[iw, ib] += DT
    a[iw, iu1] += DT  # the observer sees u[k-1]
    a[ib, 2] += l2 * DT
    a[ib, iw] += -l2 * DT
    a[ib, ib] += 1
    b[iu1, 0] = 1
    for j in range(1, delay):
        a[iu1 + j, iu1 + j - 1] = 1
    c = np.zeros((1, n))
    c[0, 1] = -KP
    c[0, 2] = -KD
    c += (KP - 1) * a[ib]  # delta uses b_hat[k+1]
    return a, b, c


def margins(k, tau, wo, delay):
    """(phase margin deg, gain margin dB) of L = -delta/u."""
    a, b, c = loop(k, tau, wo, delay)
    n = a.shape[0]
    freqs = np.logspace(-2, math.log10(math.pi / DT * 0.999), 20000)
    resp = np.array(
        [-(c @ np.linalg.solve(cmath.exp(1j * w * DT) * np.eye(n) - a, b))[0, 0] for w in freqs]
    )
    mag = np.abs(resp)
    pms, gms = [], []
    for i in range(1, len(freqs)):
        if (mag[i - 1] - 1) * (mag[i] - 1) <= 0 and mag[i - 1] != mag[i]:
            pms.append(180.0 - abs(math.degrees(cmath.phase(resp[i]))))
        if resp[i].real < 0 and np.sign(resp[i - 1].imag) != np.sign(resp[i].imag):
            gms.append(-20 * math.log10(mag[i]))
    return min(pms), min(g for g in gms if g > 0)


CASES = [
    ("Nominal", 1.0, 0.02, 1),
    ("Gimbal authority −20 % (inertia +25 %)", 0.8, 0.02, 1),
    ("Authority +25 % (inertia −20 %)", 1.25, 0.02, 1),
    ("Inertia −20 %, gimbal 3× slower", 1.25, 0.06, 1),
    ("Same + one extra cycle of delay", 1.25, 0.06, 2),
]

if __name__ == "__main__":
    print("| Plant vs fsw's model | PD only: phase / gain margin "
          "| With the trim (ω_o = 1 rad/s) | ω_o = 2 rad/s |")
    print("|---|---|---|---|")
    for name, k, tau, d in CASES:
        cells = [f"{pm:.1f}° / {gm:.1f} dB" for pm, gm in (margins(k, tau, wo, d)
                                                           for wo in (0.0, 1.0, 2.0))]
        print(f"| {name} | " + " | ".join(cells) + " |")
