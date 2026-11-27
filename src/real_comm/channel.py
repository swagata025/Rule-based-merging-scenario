import math
import random
import heapq


class RealisticChannel:
    """
    V2X channel with:
      - per-link Gilbert-Elliott burst loss, defined in SECONDS (not steps)
      - distance-dependent loss (logistic PDR roll-off)
      - density-dependent loss (collisions / hidden terminals)
      - base latency + heavy-tailed (log-normal) delay, clipped
      - load-dependent queueing delay
      - optional in-order delivery per link

    Drop-in usage:  ch.send(msg, now, src=..., dst=..., distance=..., n_neighbors=...)
    ch.receive(now) works as before. ch.step() is no longer needed (kept as no-op).
    """

    # Rough literature-based presets (tune/cite against your own source).
    PRESETS = {
        # ---- link-specific presets (values supplied by Gemini; VERIFY before citing) ----
        "dsrc_v2v": dict(base_delay=0.003, delay_median=0.002, delay_sigma=0.60, delay_max=0.050,
                         d50=300.0, d_width=55.0, mean_good_s=6.0, mean_bad_s=0.30, p_bad=0.90,
                         p_good=0.01, coll_per_neighbor=0.0035, coll_max=0.35),
        "dsrc_v2i": dict(base_delay=0.003, delay_median=0.0015, delay_sigma=0.50, delay_max=0.050,
                         d50=500.0, d_width=75.0, mean_good_s=10.0, mean_bad_s=0.20, p_bad=0.90,
                         p_good=0.005, coll_per_neighbor=0.0025, coll_max=0.25),
        "cv2x_v2v": dict(base_delay=0.010, delay_median=0.005, delay_sigma=0.40, delay_max=0.020,
                         d50=450.0, d_width=65.0, mean_good_s=8.0, mean_bad_s=0.30, p_bad=0.90,
                         p_good=0.005, coll_per_neighbor=0.0020, coll_max=0.25),
        "cv2x_v2i": dict(base_delay=0.010, delay_median=0.005, delay_sigma=0.40, delay_max=0.020,
                         d50=600.0, d_width=85.0, mean_good_s=12.0, mean_bad_s=0.20, p_bad=0.90,
                         p_good=0.002, coll_per_neighbor=0.0015, coll_max=0.20),
        "cellular_v2i": dict(base_delay=0.025, delay_median=0.012, delay_sigma=0.75, delay_max=0.200,
                             d50=1e9, d_width=1.0, mean_good_s=20.0, mean_bad_s=0.50, p_bad=0.85,
                             p_good=0.002, coll_per_neighbor=0.0005, coll_max=0.10),
        # ---- earlier generic presets (kept for backward compatibility) ----
        # ITS-G5 / DSRC one-hop broadcast
        "dsrc": dict(base_delay=0.003, delay_median=0.002, delay_sigma=0.6,
                     delay_max=0.050, d50=350.0, d_width=60.0,
                     mean_good_s=8.0, mean_bad_s=0.4, p_bad=0.95, p_good=0.01,
                     coll_per_neighbor=0.004, coll_max=0.35),
        # C-V2X PC5 sidelink (mode 4)
        "cv2x": dict(base_delay=0.012, delay_median=0.004, delay_sigma=0.5,
                     delay_max=0.060, d50=450.0, d_width=80.0,
                     mean_good_s=10.0, mean_bad_s=0.4, p_bad=0.95, p_good=0.01,
                     coll_per_neighbor=0.003, coll_max=0.30),
        # Cellular Uu to edge server (V2I / I2V)
        "cellular": dict(base_delay=0.035, delay_median=0.015, delay_sigma=0.8,
                         delay_max=0.300, d50=1e9, d_width=1.0,
                         mean_good_s=20.0, mean_bad_s=0.8, p_bad=0.9, p_good=0.005,
                         coll_per_neighbor=0.0005, coll_max=0.10),
    }

    def __init__(
        self,
        preset="dsrc",
        seed=None,
        loss_scale=1.0,      # multiplies ALL loss sources -> sweep knob for "loss"
        delay_scale=1.0,     # multiplies base_delay -> sweep knob for "delay"
        jitter_scale=1.0,    # multiplies the random delay part -> sweep knob for "jitter"
        in_order=False,      # True: a link never delivers a later packet before an earlier one
        loss_components=("burst", "distance", "collision"),   # which loss sources are active
        **overrides,
    ):
        p = dict(self.PRESETS[preset])
        p.update(overrides)
        self.p = p
        self.loss_scale = loss_scale
        self.delay_scale = delay_scale
        self.jitter_scale = jitter_scale
        self.in_order = in_order
        self.loss_components = tuple(loss_components)

        self.rng = random.Random(seed)
        self.queue = []
        self._n = 0
        self._links = {}        # (src, dst) -> [is_bad, state_until]
        self._last_t = {}       # (src, dst) -> last scheduled delivery time

        self.sent = 0
        self.dropped = 0
        self.bursts = 0
        self.lat_sum = 0.0
        self.delivered = 0

    # ---- loss components -------------------------------------------------
    def _link_bad(self, key, now):
        """Lazily advance this link's two-state Markov chain to time `now`."""
        p = self.p
        st = self._links.get(key)
        if st is None:
            # start in stationary distribution
            pi_bad = p["mean_bad_s"] / (p["mean_good_s"] + p["mean_bad_s"])
            bad = self.rng.random() < pi_bad
            mean = p["mean_bad_s"] if bad else p["mean_good_s"]
            st = [bad, now + self.rng.expovariate(1.0 / mean)]
            self._links[key] = st
        while now >= st[1]:
            st[0] = not st[0]
            if st[0]:
                self.bursts += 1
            mean = p["mean_bad_s"] if st[0] else p["mean_good_s"]
            st[1] += self.rng.expovariate(1.0 / mean)
        return st[0]

    def _p_distance(self, d):
        if d is None:
            return 0.0
        p = self.p
        x = max(-50.0, min(50.0, (d - p["d50"]) / p["d_width"]))
        return 0.9 / (1.0 + math.exp(-x))

    def _p_collision(self, n_neighbors):
        if not n_neighbors:
            return 0.0
        p = self.p
        return min(p["coll_max"], p["coll_per_neighbor"] * n_neighbors)

    def drop_probability(self, key, now, distance=None, n_neighbors=0):
        p = self.p
        c = self.loss_components
        p_keep = 1.0
        if "burst" in c:                      # Gilbert-Elliott state loss (burst + background)
            p_state = p["p_bad"] if self._link_bad(key, now) else p["p_good"]
            p_keep *= 1 - p_state
        if "distance" in c:
            p_keep *= 1 - self._p_distance(distance)
        if "collision" in c:
            p_keep *= 1 - self._p_collision(n_neighbors)
        return min(1.0, (1 - p_keep) * self.loss_scale)

    # ---- delay -----------------------------------------------------------
    def _delay(self, n_neighbors):
        p = self.p
        tail = self.rng.lognormvariate(math.log(p["delay_median"]), p["delay_sigma"])
        tail = min(tail * self.jitter_scale, p["delay_max"])
        # simple load-dependent queueing term (mean grows with neighbours)
        queue = (self.jitter_scale * self.rng.expovariate(1.0 / (0.0002 * (1 + n_neighbors)))
                 if n_neighbors else 0.0)
        return p["base_delay"] * self.delay_scale + tail + queue

    # ---- API -------------------------------------------------------------
    def step(self):
        pass  # time-based now; kept for backward compatibility

    def send(self, msg, now, src=0, dst=0, distance=None, n_neighbors=0):
        self.sent += 1
        key = (src, dst)
        if self.rng.random() < self.drop_probability(key, now, distance, n_neighbors):
            self.dropped += 1
            return
        t = now + self._delay(n_neighbors)
        if self.in_order:
            t = max(t, self._last_t.get(key, 0.0))
            self._last_t[key] = t
        self.lat_sum += t - now
        self.delivered += 1
        self._n += 1
        heapq.heappush(self.queue, (t, self._n, msg))

    def receive(self, now):
        out = []
        while self.queue and self.queue[0][0] <= now + 1e-9:
            out.append(heapq.heappop(self.queue)[2])
        return out

    # ---- reporting -------------------------------------------------------
    @property
    def effective_loss(self):
        return self.dropped / self.sent if self.sent else 0.0

    @property
    def mean_latency(self):
        return self.lat_sum / self.delivered if self.delivered else 0.0