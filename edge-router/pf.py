"""Particle filter for room positioning from Channel Sounding ranges.

One tag, four corner anchors, ranges arriving one at a time (a slow tour:
one anchor every ~6 s; later a fast mode: every anchor several times a
second). The filter is the same for both, only the clock differs.

State per particle: position (x, y), velocity (vx, vy) and a motion mode,
PARKED or MOVING. A parked particle barely diffuses, so a tag that sits
still keeps a tight cloud through long gaps; a moving one carries its
velocity (constant velocity with random acceleration), which is what
interpolates between sparse readings. Particles switch mode at random, and
the readings decide which mode survives resampling.

Measurement model (P11 parked at a known spot, 2026-11-05, testdata/):
multipath only ever reads LONG, more often the farther the anchor. So the
likelihood of a residual r = measured - true is a mixture: a Gaussian core
plus an exponential tail on the positive side whose weight grows with
distance. The tail is what absorbs the +2-3 m readings from the 8-10 m
anchors without a separate outlier gate; the core's width is what makes the
3 m anchor sharp. A floor keeps a wild reading from killing every particle.

Pure Python on purpose - the edge router is a Pi Zero without numpy. 500
particles x one range: ~5 ms on a laptop, ~80 ms on the Zero; fine at one
reading per few seconds, batch per anchor per second once the fast mode
exists.
"""
import math
import random

PARKED, MOVING = 0, 1

# Motion
P_START_MOVING_PER_S = 0.02   # a parked tag may start at any time
P_STOP_PER_S = 0.15           # a moving one may stop
PARKED_DIFFUSION = 0.03       # m / sqrt(s)
MOVING_ACCEL = 0.4            # m/s / sqrt(s): random acceleration
MOVING_DIFFUSION = 0.05       # m / sqrt(s)
V_TAU_S = 4.0                 # velocity forgets itself over this long
V_MAX = 2.5                   # m/s, walking pace with margin
PARKED_ON = 0.6               # parked weight above this: show the parked cloud...
PARKED_OFF = 0.4              # ...below this: the moving one (hysteresis between)

# Measurement: residual = measured - true slant, metres
CORE_SIGMA_A = 0.25           # Gaussian core sd = A + B * d
CORE_SIGMA_B = 0.04
TAIL_P_A = 0.10               # tail weight = clip(A + B * (d - 3), 0.1, 0.8)
TAIL_P_B = 0.08
TAIL_SCALE = 2.0              # exponential tail mean, metres
LIK_FLOOR = 0.10              # per metre: a reading can be garbage from anywhere (the
                              # 3 m anchor's +4 m reads); lower, and one such read drags
                              # a parked cloud a metre toward wherever it points


def tail_weight(d):
    return max(0.1, min(0.8, TAIL_P_A + TAIL_P_B * (d - 3.0)))


def core_sigma(d):
    return CORE_SIGMA_A + CORE_SIGMA_B * max(0.0, d)


def range_lik(r, d):
    """Likelihood density of residual r for a reading of (true) distance d."""
    s = core_sigma(d)
    p = tail_weight(d)
    core = math.exp(-0.5 * (r / s) ** 2) / (s * 2.5066282746)
    tail = math.exp(-r / TAIL_SCALE) / TAIL_SCALE if r > 0 else 0.0
    return (1.0 - p) * core + p * tail + LIK_FLOOR


def _wmedian(pairs, tot):
    """Weighted median of [(value, weight)], weights summing to tot."""
    pairs.sort()
    acc = 0.0
    for v, w in pairs:
        acc += w
        if acc >= tot / 2:
            return v
    return pairs[-1][0] if pairs else 0.0


def sample_residual(d, rng):
    """Draw one residual from the same model - for simulation."""
    if rng.random() < tail_weight(d):
        return rng.expovariate(1.0 / TAIL_SCALE)
    return rng.gauss(0.0, core_sigma(d))


class ParticleFilter:
    def __init__(self, w, h, dz=0.0, n=500, seed=None):
        self.w, self.h, self.dz = w, h, dz
        self.n = n
        self.rng = random.Random(seed)
        self.t = None
        self.x = [self.rng.uniform(0, w) for _ in range(n)]
        self.y = [self.rng.uniform(0, h) for _ in range(n)]
        self.vx = [0.0] * n
        self.vy = [0.0] * n
        self.mode = [PARKED if i % 2 == 0 else MOVING for i in range(n)]
        self.wt = [1.0 / n] * n
        self.pick = PARKED
        self.updates = 0
        self.seeded = False

    def seed_around(self, x, y, sd, keep=0.2):
        """Restart the cloud around a known fix: most particles Gaussian
        about (x, y), a share `keep` left spread over the room in case the
        fix is the one that is wrong. Used when the solver's first fix
        arrives before the cloud has converged, and when the two disagree
        for too long (the tag was carried somewhere while unheard)."""
        rng = self.rng
        n = self.n
        for i in range(n):
            if i < n * keep:
                self.x[i] = rng.uniform(0, self.w)
                self.y[i] = rng.uniform(0, self.h)
            else:
                self.x[i] = min(max(rng.gauss(x, sd), 0.0), self.w)
                self.y[i] = min(max(rng.gauss(y, sd), 0.0), self.h)
            self.vx[i] = self.vy[i] = 0.0
            self.mode[i] = PARKED if i % 2 == 0 else MOVING
        self.wt = [1.0 / n] * n
        self.pick = PARKED
        self.seeded = True

    # ── time ────────────────────────────────────────────────────────────
    def predict(self, now):
        """Move every particle forward to `now`."""
        if self.t is None:
            self.t = now
            return
        dt = now - self.t
        self.t = now
        if dt <= 0:
            return
        dt = min(dt, 60.0)   # a longer gap than this is a restart, not a walk
        rng = self.rng
        sq = math.sqrt(dt)
        p_go = 1.0 - math.exp(-P_START_MOVING_PER_S * dt)
        p_stop = 1.0 - math.exp(-P_STOP_PER_S * dt)
        decay = math.exp(-dt / V_TAU_S)
        a_sd = MOVING_ACCEL * sq
        w, h = self.w, self.h
        x, y, vx, vy, mode = self.x, self.y, self.vx, self.vy, self.mode
        for i in range(self.n):
            m = mode[i]
            if m == PARKED:
                if rng.random() < p_go:
                    m = mode[i] = MOVING
                    vx[i] = rng.gauss(0, 0.5)
                    vy[i] = rng.gauss(0, 0.5)
            elif rng.random() < p_stop:
                m = mode[i] = PARKED
                vx[i] = vy[i] = 0.0
            if m == PARKED:
                nx = x[i] + rng.gauss(0, PARKED_DIFFUSION * sq)
                ny = y[i] + rng.gauss(0, PARKED_DIFFUSION * sq)
            else:
                ux = vx[i] * decay + rng.gauss(0, a_sd)
                uy = vy[i] * decay + rng.gauss(0, a_sd)
                sp = math.hypot(ux, uy)
                if sp > V_MAX:
                    ux *= V_MAX / sp
                    uy *= V_MAX / sp
                vx[i], vy[i] = ux, uy
                nx = x[i] + ux * dt + rng.gauss(0, MOVING_DIFFUSION * sq)
                ny = y[i] + uy * dt + rng.gauss(0, MOVING_DIFFUSION * sq)
            # Walls: reflect, and a bounce kills the velocity component.
            if nx < 0:
                nx = -nx
                vx[i] = -vx[i]
            elif nx > w:
                nx = 2 * w - nx
                vx[i] = -vx[i]
            if ny < 0:
                ny = -ny
                vy[i] = -vy[i]
            elif ny > h:
                ny = 2 * h - ny
                vy[i] = -vy[i]
            x[i] = min(max(nx, 0.0), w)
            y[i] = min(max(ny, 0.0), h)

    # ── measurement ─────────────────────────────────────────────────────
    def update(self, ax, ay, d):
        """One (corrected) slant range d to the anchor at (ax, ay)."""
        dz2 = self.dz * self.dz
        x, y, wt = self.x, self.y, self.wt
        tot = 0.0
        for i in range(self.n):
            tr = math.sqrt((x[i] - ax) ** 2 + (y[i] - ay) ** 2 + dz2)
            l = range_lik(d - tr, tr)
            wt[i] *= l
            tot += wt[i]
        if tot <= 0:
            wt[:] = [1.0 / self.n] * self.n
            return
        inv = 1.0 / tot
        ess = 0.0
        for i in range(self.n):
            wt[i] *= inv
            ess += wt[i] * wt[i]
        self.updates += 1
        if 1.0 / ess < self.n / 2:
            self._resample()

    def _resample(self):
        n = self.n
        rng = self.rng
        u = rng.random() / n
        x, y, vx, vy, mode, wt = self.x, self.y, self.vx, self.vy, self.mode, self.wt
        nx, ny, nvx, nvy, nm = [], [], [], [], []
        c = wt[0]
        j = 0
        for _ in range(n):
            while u > c and j < n - 1:
                j += 1
                c += wt[j]
            nx.append(x[j]); ny.append(y[j]); nvx.append(vx[j]); nvy.append(vy[j]); nm.append(mode[j])
            u += 1.0 / n
        self.x, self.y, self.vx, self.vy, self.mode = nx, ny, nvx, nvy, nm
        self.wt = [1.0 / n] * n

    # ── readout ─────────────────────────────────────────────────────────
    def estimate(self):
        """Position, spread and velocity of the winning motion mode: the
        parked particles' weighted mean while they hold the majority, else
        the moving ones'. (The overall mean would sit between a tight parked
        core and the moving halo around it and drift with every reading.)"""
        x, y, vx, vy, wt, mode = self.x, self.y, self.vx, self.vy, self.wt, self.mode
        parked = 0.0
        for i in range(self.n):
            if mode[i] == PARKED:
                parked += wt[i]
        # Hysteresis: one reading tipping the balance must not flip the
        # shown position between the two clouds and back.
        if parked >= PARKED_ON:
            self.pick = PARKED
        elif parked <= PARKED_OFF:
            self.pick = MOVING
        pick = self.pick
        tot = parked if pick == PARKED else 1.0 - parked
        if tot <= 0:
            tot = 1.0
        idx = [i for i in range(self.n) if mode[i] == pick]
        mvx = sum(wt[i] * vx[i] for i in idx) / tot
        mvy = sum(wt[i] * vy[i] for i in idx) / tot
        # Per-axis weighted median rather than the mean: a garbage reading
        # hands some weight to a far-off fringe of the cloud, and the mean
        # follows it while the median does not.
        mx = _wmedian([(x[i], wt[i]) for i in idx], tot)
        my = _wmedian([(y[i], wt[i]) for i in idx], tot)
        var = sum(wt[i] * ((x[i] - mx) ** 2 + (y[i] - my) ** 2) for i in idx)
        return {"x": mx, "y": my, "sd": math.sqrt(var / tot), "vx": mvx, "vy": mvy,
                "parked": parked, "n": self.updates}


# ── Display smoothing ───────────────────────────────────────────────────────
KF_ACCEL = 0.1            # m/s^2 process noise: how freely the velocity may change
KF_MEAS_FLOOR = 0.6       # a fix is never trusted closer than this (m): the dot glides, no hop
KF_V_TAU_S = 3.0          # velocity decays over this between fixes (no drift off-screen)
KF_LOOKAHEAD_S = 2.0      # dead-reckon at most this far past the last fix


class Kalman2D:
    """Constant-velocity Kalman filter on the SHOWN positions, for the
    screen. The positioning pipeline produces a fix per range, at the range
    cadence; a dot that jumps to each one looks like what it is. This runs
    on top: each fix is a measurement with its own uncertainty, and
    `at(now)` gives the smooth, time-interpolated position any client can
    draw at any frame rate. Never fed back into the estimate."""

    def __init__(self, w, h):
        self.w, self.h = w, h
        self.t = None
        self.x = [0.0, 0.0, 0.0, 0.0]          # x, y, vx, vy
        self.P = None

    def _predict(self, dt):
        """Advance a copy of (x, P) by dt; returns (x, P)."""
        dt = max(0.0, dt)
        k = math.exp(-dt / KF_V_TAU_S)
        x = self.x
        vx, vy = x[2] * k, x[3] * k
        # position moves by the velocity's integral over the decay
        s = KF_V_TAU_S * (1.0 - k)
        nx = [x[0] + x[2] * s, x[1] + x[3] * s, vx, vy]
        F = [[1, 0, s, 0], [0, 1, 0, s], [0, 0, k, 0], [0, 0, 0, k]]
        q = KF_ACCEL ** 2
        dt2, dt3, dt4 = dt * dt, dt ** 3, dt ** 4
        Q = [[dt4 / 4 * q, 0, dt3 / 2 * q, 0], [0, dt4 / 4 * q, 0, dt3 / 2 * q],
             [dt3 / 2 * q, 0, dt2 * q, 0], [0, dt3 / 2 * q, 0, dt2 * q]]
        P = _mat_add(_mat_mul(_mat_mul(F, self.P), _transpose(F)), Q)
        return nx, P

    def update(self, now, mx, my, sd):
        """One shown fix (mx, my) with standard deviation sd at time now."""
        r = max(sd, KF_MEAS_FLOOR) ** 2
        if self.t is None:
            self.t = now
            self.x = [mx, my, 0.0, 0.0]
            self.P = [[r, 0, 0, 0], [0, r, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]]
            return
        x, P = self._predict(now - self.t)
        self.t = now
        # H picks position; S = H P H' + R; K = P H' S^-1 (2x2 per axis)
        for axis in (0, 1):
            s = P[axis][axis] + r
            kx = [P[i][axis] / s for i in range(4)]
            innov = (mx if axis == 0 else my) - x[axis]
            x = [x[i] + kx[i] * innov for i in range(4)]
            P = [[P[i][j] - kx[i] * P[axis][j] for j in range(4)] for i in range(4)]
        self.x, self.P = x, P

    def at(self, now):
        """Smooth position at `now` (clamped to the room, a short look-ahead)."""
        if self.t is None:
            return None
        x, _ = self._predict(min(max(now - self.t, 0.0), KF_LOOKAHEAD_S))
        return (min(max(x[0], 0.0), self.w), min(max(x[1], 0.0), self.h),
                x[2], x[3])


def _mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _mat_add(A, B):
    return [[A[i][j] + B[i][j] for j in range(4)] for i in range(4)]


def _transpose(A):
    return [[A[j][i] for j in range(4)] for i in range(4)]
