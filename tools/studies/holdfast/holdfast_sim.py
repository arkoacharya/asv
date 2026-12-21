"""Hold-Fast study: how still can a ~30 kg OmniX boat hold in wind chop?

1-DOF (surge or sway) model, irregular waves (JONSWAP, Tp 1.5 s), drag on the
velocity relative to the water, a steady push, a delayed + lagged + saturated
thruster (10 % weaker than the controller believes), noisy 50 Hz sensors.
Five controllers:
  A mean-lock DP: wave-filtered PID + low-frequency disturbance observer (C-008 idea)
  E stiffer mean-lock (about 2x the bandwidth of A)
  B brute lock: stiff PD on raw measurements ("fight every wave")
  C A + wave-force feed-forward predicted ahead by the actuator delay (AR model on the
    boat's own disturbance estimate, gated by its own recent prediction error)
  D oracle: A + perfect knowledge of the future wave force (upper bound)
All numbers GUESS until T-401 (system ID) and Q-001 (venue waves).
Results and reading: README.md here (from the Project doc claude/mission-mastery-brainstorm.md,
section 8.1).
"""
import math
import numpy as np

G = 9.81
M_RIGID, M_ADDED = 30.0, 6.0
M = M_RIGID + M_ADDED
D_LIN, D_QUAD = 12.0, 25.0
HULL_LEN = 1.2
TAU_MAX, SLEW = 130.0, 800.0           # N, N/s
DELAY, LAG = 0.10, 0.08                # s: RC override + ESC + prop spin-up
DT, CTRL_DT = 0.005, 0.02
THRUST_MODEL_ERR = 1.10                # our thrust map is 10 % optimistic


def jonswap(hs, tp, n=40, seed=0):
    rng = np.random.default_rng(seed)
    wp = 2 * math.pi / tp
    w = np.linspace(0.5 * wp, 3.0 * wp, n)
    dw = w[1] - w[0]
    sig = np.where(w <= wp, 0.07, 0.09)
    gam = 3.3 ** np.exp(-((w - wp) ** 2) / (2 * sig**2 * wp**2))
    s = (w ** -5) * np.exp(-1.25 * (wp / w) ** 4) * gam
    m0 = np.sum(s) * dw
    s *= (hs / 4) ** 2 / m0                 # scale to the wanted Hs
    a = np.sqrt(2 * s * dw)
    k = w**2 / G
    x = k * HULL_LEN / 2
    avg = np.where(x > 1e-6, np.sin(x) / x, 1.0)   # force averaged over the hull length
    phase = rng.uniform(0, 2 * math.pi, n)
    return w, a, avg, phase


def water(t, wv):
    w, a, avg, ph = wv
    c = np.cos(w * t + ph)
    s = np.sin(w * t + ph)
    u = np.sum(a * w * c * avg)
    du = -np.sum(a * w * w * s * avg)
    return u, du


def ext_force(t, xd, wv):
    u, du = water(t, wv)
    rel = u - xd
    f_wave = M * du + D_LIN * rel + D_QUAD * abs(rel) * rel
    f_mean = 15.0 + 5.0 * math.sin(0.05 * t)
    return f_wave + f_mean


class LowPass2:
    """Critically damped 2nd-order low pass, discrete (bilinear-ish, small dt)."""
    def __init__(self, wc, dt):
        self.wc, self.dt, self.y, self.yd = wc, dt, None, 0.0

    def step(self, x):
        if self.y is None:
            self.y = x
        ydd = self.wc**2 * (x - self.y) - 2 * self.wc * self.yd
        self.yd += ydd * self.dt
        self.y += self.yd * self.dt
        return self.y


class ARPredictor:
    def __init__(self, p=20, hist=500):
        self.p, self.hist, self.buf, self.coef = p, hist, [], None

    def push(self, v):
        self.buf.append(v)
        if len(self.buf) > self.hist:
            self.buf.pop(0)

    def fit(self):
        y = np.array(self.buf)
        if len(y) < self.p * 4:
            return
        X = np.column_stack([y[self.p - i - 1:len(y) - i - 1] for i in range(self.p)])
        lam = 1e-3 * np.trace(X.T @ X) / self.p
        self.coef = np.linalg.solve(X.T @ X + lam * np.eye(self.p), X.T @ y[self.p:])

    def predict(self, k):
        if self.coef is None or len(self.buf) < self.p:
            return self.buf[-1] if self.buf else 0.0
        h = list(self.buf[-self.p:])
        for _ in range(k):
            h.append(float(np.dot(self.coef, h[::-1][:self.p])))
        return h[-1]


def run(mode, hs, seed=1, t_end=180.0, t_skip=30.0):
    rng = np.random.default_rng(seed + 100)
    wv = jonswap(hs, 1.5, seed=seed)
    x, xd, xdd = 0.0, 0.0, 0.0
    n_delay = int(round(DELAY / DT))
    pipe = [0.0] * n_delay
    tau_act, tau_cmd = 0.0, 0.0
    tau_hist = []                                  # commands, for the observer
    # controller state
    if mode == "B":
        wn = 3.0
        kp, kd, ki = M * wn**2, 2 * 0.9 * wn * M - D_LIN, 0.0
    else:
        wn = 1.2 if mode == "E" else 0.7
        kp, kd, ki = M * wn**2, 2 * 0.9 * wn * M - D_LIN, M * wn**2 * wn / 10
    lp_x, lp_v = LowPass2(2.0 if mode == "E" else 1.2, CTRL_DT), LowPass2(2.0 if mode == "E" else 1.2, CTRL_DT)
    lp_hf = LowPass2(25.0, CTRL_DT)
    k_filt = 4
    lp_d = LowPass2(0.3, CTRL_DT)
    integ = 0.0
    ar = ARPredictor()
    preds, sig_hist, err_hist, confs = [], [], [], []
    k_ahead = int(round((DELAY + LAG) / CTRL_DT))
    log = []
    steps_per_ctrl = int(round(CTRL_DT / DT))
    t = 0.0
    i = 0
    last_fit = 0.0
    while t < t_end:
        if i % steps_per_ctrl == 0:
            xm = x + rng.normal(0, 0.02)
            vm = xd + rng.normal(0, 0.03)
            am = xdd + rng.normal(0, 0.05)
            # disturbance observer: total external force = M a - applied thrust
            tau_applied_est = (tau_hist[-k_ahead] if len(tau_hist) > k_ahead else 0.0)
            d_hat = M * am - tau_applied_est
            d_lf = lp_d.step(d_hat)
            if mode == "B":
                e, ev = xm, vm
                tau = -kp * e - kd * ev
            else:
                e, ev = lp_x.step(xm), lp_v.step(vm)
                if abs(tau_cmd) < TAU_MAX * 0.95:
                    integ += e * CTRL_DT
                tau = -kp * e - kd * ev - ki * integ - d_lf
                if mode == "C":
                    ar.push(lp_hf.step(d_hat) - d_lf)
                    if t - last_fit >= 1.0:
                        ar.fit()
                        last_fit = t
                    p_now = ar.predict(k_ahead + k_filt)
                    preds.append((t + (k_ahead + k_filt) * CTRL_DT, p_now))
                    sig_hist.append((t, ar.buf[-1]))
                    while preds and preds[0][0] <= t:
                        tp, pv = preds.pop(0)
                        err_hist.append((pv - ar.buf[-1], ar.buf[-1]))
                        if len(err_hist) > 250:
                            err_hist.pop(0)
                    if len(err_hist) > 100:
                        e2 = np.mean([a * a for a, _ in err_hist])
                        s2 = np.mean([b * b for _, b in err_hist]) + 1e-9
                        conf = max(0.0, min(1.0, 1.0 - e2 / s2))
                    else:
                        conf = 0.0
                    confs.append(conf)
                    tau += -conf * max(-TAU_MAX, min(TAU_MAX, p_now))
                elif mode == "D":
                    fut = ext_force(t + DELAY + LAG, 0.0, wv) - (15.0 + 5.0 * math.sin(0.05 * (t + DELAY + LAG)))
                    tau += -fut
            tau_cmd = max(-TAU_MAX, min(TAU_MAX, tau))    # what we believe we command
            tau_hist.append(tau_cmd)
        # actuator: delay -> lag -> slew -> saturation (real thrust 10 % below model)
        pipe.append(tau_cmd / THRUST_MODEL_ERR)
        delayed = pipe.pop(0)
        target = tau_act + (delayed - tau_act) * DT / LAG
        target = max(tau_act - SLEW * DT, min(tau_act + SLEW * DT, target))
        tau_act = max(-TAU_MAX, min(TAU_MAX, target))
        f = ext_force(t, xd, wv) + tau_act
        xdd = f / M
        xd += xdd * DT
        x += xd * DT
        if t >= t_skip and i % steps_per_ctrl == 0:
            log.append((x, tau_act, abs(tau_act) >= TAU_MAX * 0.98))
        t += DT
        i += 1
    a = np.array(log)
    xs = a[:, 0]
    win = int(10 / CTRL_DT)
    mov = np.convolve(xs, np.ones(win) / win, mode="same")
    band = (xs - mov)[win:-win]
    return dict(rms=float(np.sqrt(np.mean(xs**2))), mean=float(np.mean(xs)),
                wave=float(np.sqrt(np.mean(band**2))),
                p95=float(np.percentile(np.abs(xs), 95)),
                thrust_rms=float(np.sqrt(np.mean(a[:, 1] ** 2))),
                sat=float(np.mean(a[:, 2]) * 100),
                conf=float(np.mean(confs)) if confs else 0.0)


def free_drift_amp(hs, seed=1):
    """Wave-band position amplitude of a boat that just follows the water (no control, no push)."""
    wv = jonswap(hs, 1.5, seed=seed)
    w, a, avg, ph = wv
    ts = np.arange(30, 180, 0.02)
    xs = np.array([np.sum(a * np.sin(w * t + ph) * avg) for t in ts])
    return float(np.sqrt(np.mean(xs**2))), float(np.percentile(np.abs(xs), 95))


if __name__ == "__main__":
    print("Hs   free-ride rms/p95 (m) | mode: total rms, wave-band rms, p95 |x|, |mean|, thrust rms, saturated")
    for hs in (0.10, 0.30, 0.50):
        fr = free_drift_amp(hs)
        print(f"{hs:.2f}  free ride {fr[0]:.3f}/{fr[1]:.3f}")
        for mode in "AEBCD":
            rs = [run(mode, hs, seed=s) for s in (1, 2, 3)]
            med = {k: float(np.median([r[k] for r in rs])) for k in rs[0]}
            print(f"      {mode}: rms {med['rms']:.3f}  wave {med['wave']:.3f}  p95 {med['p95']:.3f}  |mean| {abs(med['mean']):.3f}"
                  f"  thrust {med['thrust_rms']:5.1f} N  sat {med['sat']:4.1f} %  conf {med['conf']:.2f}")
