"""Time a sampled teaching trajectory without changing its geometric path."""
import math

import numpy as np

try:
    from .repository import segment_intersects_zone
except ImportError:
    from repository import segment_intersects_zone


class TeachingPath:
    # Maximum change per second of the path rate (1 = full joint speed).
    ACCEL = 2.0

    def __init__(self, joints, tcp, joint_speed, minimum_duration=0.0, fractions=None):
        self.q = np.asarray(joints)
        self.xyz = np.asarray(tcp)
        count = len(self.q) - 1
        # Use a common parameter for all seven joints; a speed change must
        # retime the same geometry, never independently clip its coordinates.
        fractions = np.linspace(0, 1, count+1) if fractions is None else np.asarray(fractions)
        slopes = np.abs(np.diff(self.q, axis=0)) / joint_speed / np.diff(fractions)[:, None]
        self.s = fractions * max(float(slopes.max()), minimum_duration, 1e-8)
        self.ds = np.diff(self.s)
        self.end = self.s[-1]
        self.position = self.rate = self.clock = 0.0

    def segment(self, s):
        return min(len(self.s) - 2, max(0, int(np.searchsorted(self.s, s, side="right") - 1)))

    def joints_at(self, s):
        i = self.segment(s)
        return self.q[i] + ((s - self.s[i]) / self.ds[i]) * (self.q[i+1] - self.q[i])

    def retime(self, scale, envelopes):
        """Forward/backward speed pass: start braking *before* a slower span."""
        i = self.segment(self.position)
        knots = np.r_[self.position, self.s[i+1:]]
        if len(knots) == 2:
            knots = np.insert(knots, 1, (knots[0] + knots[1]) / 2)
        ds = np.diff(knots)
        span_caps = []
        for s in knots[:-1]:
            j = self.segment(s)
            a, b = self.xyz[j:j+2]
            cap = 1.0
            for zone in envelopes:
                if segment_intersects_zone(a, b, zone):
                    # Small margin for curvature between sampled tool poses.
                    cap = min(cap, 0.99 * zone["envelope"]["speed_mps"] * self.ds[j]
                              / max(np.linalg.norm(b - a), 1e-12))
            span_caps.append(cap)
        safety = np.minimum(np.r_[span_caps[0], span_caps], np.r_[span_caps, span_caps[-1]])
        rates = np.minimum(scale, safety)
        # A lower setting takes effect through a ramp; a protection limit
        # takes precedence even if newly activated around a moving tool.
        rates = np.minimum(safety, np.maximum(rates, np.sqrt(np.maximum(
            0.0, self.rate**2 - 2*self.ACCEL*(knots - knots[0])))))
        rates[0] = min(self.rate, safety[0])
        rates[-1] = 0.0
        for j in range(len(ds)-1, -1, -1):
            rates[j] = min(rates[j], math.sqrt(rates[j+1]**2 + 2*self.ACCEL*ds[j]))
        for j, distance in enumerate(ds):
            rates[j+1] = min(rates[j+1], math.sqrt(rates[j]**2 + 2*self.ACCEL*distance))
        durations = 2*ds / (rates[:-1] + rates[1:])
        self.knots, self.rates = knots, rates
        self.times = np.r_[0.0, np.cumsum(durations)]
        self.accels = np.diff(rates) / durations
        self.clock = 0.0

    def sample(self, clock):
        if clock >= self.times[-1]:
            return self.end, 0.0
        j = int(np.searchsorted(self.times, clock, side="right") - 1)
        dt = clock - self.times[j]
        rate = self.rates[j] + self.accels[j]*dt
        return min(self.knots[j+1], self.knots[j] + dt*(self.rates[j]+rate)/2), rate
