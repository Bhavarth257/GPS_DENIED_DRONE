"""Radio link model: how good is the link at a position, and which messages get through. All constants are in comms.yaml.
   python3 comms.py building.json map.png      draws the link quality on every floor"""
import collections, os, sys
import numpy as np, yaml
HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = yaml.safe_load(open(HERE + "/comms.yaml"))

class Link:
    """Signal between a position and the antenna: distance loss + a fixed loss per wall and floor on the straight line between them."""
    def __init__(self, building, cfg=CONFIG):
        self.c = cfg; self.antenna = np.array(building["antenna"], float); w = cfg["walls"]; group = []
        for b in building["boxes"]:
            k = b["kind"]; group.append({"wall": "outer_wall" if b["mat"] == "outer_wall" else "wall", "glass": "glass", "slab": "floor", "stair": "stair"}.get(k))
        keep = [i for i, g in enumerate(group) if g]; self.lo = np.array([building["boxes"][i]["lo"] for i in keep]); self.hi = np.array([building["boxes"][i]["hi"] for i in keep]); self.kinds = ["wall", "outer_wall", "glass", "floor", "stair"]; self.kind = np.array([self.kinds.index(group[i]) for i in keep]); self.db = np.array([w[k + "_db"] for k in self.kinds])

    def crossings(self, p):
        """How many walls, outer walls, glass panes, floors and stairs lie between p and the antenna."""
        p = np.asarray(p, float); d = self.antenna - p; d = np.where(np.abs(d) < 1e-9, 1e-9, d); t0, t1 = (self.lo - p) / d, (self.hi - p) / d; a, b = np.minimum(t0, t1).max(1), np.maximum(t0, t1).min(1); hit = (a < b) & (b > 0) & (a < 1); n = np.zeros(len(self.kinds), int); gap = .03 / np.linalg.norm(d)
        for k in np.unique(self.kind[hit]):                    # pieces that touch each other are one wall
            end = -1.0
            for s, e in sorted(zip(a[hit & (self.kind == k)], b[hit & (self.kind == k)])):
                n[k] += s > end + gap; end = max(end, e)
        return n

    def at(self, p):
        r, l = self.c["radio"], self.c["link"]; n = self.crossings(p); dist = max(1.0, float(np.linalg.norm(self.antenna - p)))
        snr = r["send_power_dbm"] + r["antenna_gain_dbi"] - r["loss_at_1m_db"] - 10 * r["distance_exponent"] * np.log10(dist) - float(n @ self.db) - r["noise_dbm"]
        loss = 1 / (1 + np.exp(np.clip((snr - l["half_loss_snr_db"]) / l["loss_slope_db"], -50, 50))); mbps = min(l["max_mbps"], l["efficiency"] * l["bandwidth_mhz"] * np.log2(1 + 10 ** (snr / 10)))
        return dict(snr_db=float(snr), quality=float(np.clip((snr - l["quality_zero_snr_db"]) / (l["quality_full_snr_db"] - l["quality_zero_snr_db"]), 0, 1)), packet_loss=float(loss), mbps=float(mbps), distance=dist, crossed=dict(zip(self.kinds, n.tolist())))

class Channel:
    """Queues in order of importance, sent through a link of changing quality. Lost link = nothing goes through."""
    def __init__(self, cfg=CONFIG, seed=0):
        self.c = cfg; self.q = [collections.deque() for _ in cfg["queue"]]; self.names = [q["name"] for q in cfg["queue"]]; self.rng = np.random.default_rng(seed); self.connected = True; self.since = None; self.t = None; self.credit = 0.0; self.stats = {n: dict(sent=0, delivered=0, dropped=0) for n in self.names}
    def put(self, name, data, t):
        i = self.names.index(name); self.q[i].append([t, data, max(1, -(-len(data) // self.c["packet_bytes"]))]); self.stats[name]["sent"] += 1; room = self.c["queue"][i]["max_mb"] * 1e6
        while sum(len(m[1]) for m in self.q[i]) > room: self.q[i].popleft(); self.stats[name]["dropped"] += 1
    def step(self, t, state):
        """Advance to time t with this link state. Returns the messages that arrived: (name, data, time it was put in)."""
        l = self.c["link"]; dt = 0.0 if self.t is None else max(0.0, min(.5, t - self.t)); self.t = t; crossing = state["quality"] < l["lost_below_quality"] if self.connected else state["quality"] > l["back_above_quality"]
        if not crossing: self.since = None
        elif self.since is None: self.since = t
        if self.since is not None and t - self.since >= (l["lost_after_s"] if self.connected else l["back_after_s"]): self.connected = not self.connected; self.since = None
        for i, q in enumerate(self.c["queue"]):
            while self.q[i] and t - self.q[i][0][0] > q["keep_s"]: self.q[i].popleft(); self.stats[q["name"]]["dropped"] += 1
        out = []
        if not self.connected: self.credit = 0.0; return out
        size = self.c["packet_bytes"] * 8; self.credit = min(self.credit, size) + state["mbps"] * 1e6 * dt
        for i, q in enumerate(self.c["queue"]):
            while self.q[i] and self.credit >= size:
                m = self.q[i][0]; n = min(m[2], int(self.credit // size)); self.credit -= n * size; ok = int((self.rng.random(n) > state["packet_loss"]).sum())
                if q["resend"]: m[2] -= ok
                elif ok < n: self.q[i].popleft(); self.stats[q["name"]]["dropped"] += 1; continue      # one missing packet spoils the message
                else: m[2] -= n
                if m[2] <= 0: self.q[i].popleft(); out.append((q["name"], m[1], m[0])); self.stats[q["name"]]["delivered"] += 1
        return out

def coverage(d, step=.5):
    """Link quality over the rooms of every floor at flight height: list of (x, y, quality)."""
    link = Link(d); out = []
    for k, z in enumerate(d["levels"]):
        P = [(x, y) for c in d["cells"] if c["floor"] == k for x in np.arange(c["rect"][0] + .3, c["rect"][2] - .2, step) for y in np.arange(c["rect"][1] + .3, c["rect"][3] - .2, step)]; out.append(np.array([(*p, link.at(np.array([*p, z + 1.25]))["quality"]) for p in P]))
    return out

if __name__ == "__main__":
    import json, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    d = json.load(open(sys.argv[1])); C = coverage(d, .35); fig, ax = plt.subplots(1, len(C), figsize=(4.2 * len(C), 3.6))
    for k, a in enumerate(ax):
        s = a.scatter(C[k][:, 0], C[k][:, 1], c=C[k][:, 2], s=7, cmap="RdYlGn", vmin=0, vmax=1, marker="s"); a.set_aspect("equal"); a.set_title(f"floor {k}: link on {np.mean(C[k][:, 2] >= CONFIG['link']['lost_below_quality']) * 100:.0f}%", fontsize=10)
        for b in d["boxes"]:
            if b["kind"] == "wall" and b["floor"] == k and b["lo"][2] < d["levels"][k] + .5: a.add_patch(plt.Rectangle(b["lo"][:2], b["hi"][0] - b["lo"][0], b["hi"][1] - b["lo"][1], color="#222"))
    fig.colorbar(s, ax=ax, label="link quality", shrink=.8); fig.savefig(sys.argv[2], dpi=80, bbox_inches="tight")
