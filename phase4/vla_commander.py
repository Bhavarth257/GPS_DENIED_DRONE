"""The commander with the VLA as pilot: "search floor 0" is flown by the trained model instead of the planned route.
   python3 vla_commander.py ../building/worlds/val_00.json [--speed 0.8] [--minutes 22] [--home]

Needs vla_server.py running, and the same programs as every flight. The command center starts it in place of commander.py:
   COMMANDER=../phase4/vla_commander.py python3 gcs/server.py          (in phase3/)
Everything else stays with commander.py: taking off, hold, land, teleop, the battery rule and the flight home (--home: the VLA flies home too).

The VLA sees what the recorder saved for its training, made by the same code (demo_recorder.py): camera, map picture, state, and the
operator's words. It gets no floor plan. It answers with 5 simulated seconds of speeds (forward, left, up, turn), 10 a second. The
drone flies them while the next answer is being worked out. An answer is late (0.5-3 simulated s), and by then the drone is somewhere else and
turned differently. So each answer is first made into a path in the building, starting where the picture was taken, and the drone follows
that path by the clock (flying the speeds as they come, with 2.5 s delay, made a pretend drone spiral 45 m away). If a path runs out, the drone holds its place.

What stands between the VLA and PX4: a speed limit, the safety filter (live LiDAR), and a height band above the floor (wider in stairwells).
A search ends when the drone is back at the start mark and stands still, or: after --minutes, when it does not move for 40 s, when the server is silent.
Each flight is written to runs/vla/: path, true path (for scoring only), how often the filter stepped in, how long the answers took."""
import argparse, json, math, os, sys, threading, time
from types import SimpleNamespace
import numpy as np, rclpy
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [HERE, f"{HERE}/../phase3", f"{HERE}/../building"]
import cv2
from sensor_msgs.msg import Image
from std_msgs.msg import String
from commander import Commander, wrap
from demo_recorder import FPS, FRONT, KP, V_MAX, W_MAX, Recorder
import vla_server as VS
from map_marks import Marks

EVERY, FADE = 1.0, 0.3                       # ask again when the plan is this old; slide over to a new plan in this time (simulated seconds)
LOW, HIGH, LEAD = 1.15, 2.0, 0.3             # height band above the floor (the expert flies at 1.25; chair backs reach 0.94); how far the height target may run ahead of the drone (m)
DONE_M, AWAY_M, DONE_S, STUCK_S, SILENT_S = 0.7, 2.0, 4.0, 40.0, 90.0      # SILENT_S: real seconds


def observe(map_, s, rgb):
    """The two pictures and the state, exactly as demo_recorder.py records them and to_lerobot.py passes them on. map_: from VLACommander.picture()."""
    p = s["pos"]; front = cv2.resize(rgb, FRONT, interpolation=cv2.INTER_AREA)
    return front, map_, [p[0], p[1], p[2], math.sin(s["heading"]), math.cos(s["heading"]), s["floor"], s["battery"] / 100]


class Plan:
    """The VLA's answers as paths in the building: where the drone should be at a moment t, how fast and facing where. A new answer takes over smoothly."""
    def __init__(self): self.old = self.new = None; self.since = 0.0

    def put(self, s, actions, now, vmax):
        """s: position and heading when the picture was taken. actions: forward, left, up, turn, FPS a second."""
        a = np.array(actions, float); a[:, :2] *= np.minimum(1.0, vmax / np.maximum(np.hypot(a[:, 0], a[:, 1]), 1e-9))[:, None]
        a[:, 2] = a[:, 2].clip(-V_MAX / 2, V_MAX / 2); a[:, 3] = a[:, 3].clip(-W_MAX, W_MAX); add = lambda x: np.concatenate([np.zeros((1, *x.shape[1:])), np.cumsum(x, 0)[:-1]]) / FPS
        h = s["heading"] + add(a[:, 3]); v = np.column_stack([np.cos(h) * a[:, 0] - np.sin(h) * a[:, 1], np.sin(h) * a[:, 0] + np.cos(h) * a[:, 1], a[:, 2]])
        self.old, self.new, self.since = self.new, (s["t"], np.column_stack([np.array(s["pos"]) + add(v), v, h, a[:, 3]])), now       # x y z, speeds, heading, turn

    @staticmethod
    def pick(c, t):
        if not c or not 0 <= (i := int((t - c[0]) * FPS)) < len(c[1]): return None
        r = c[1][i].copy(); dt = t - c[0] - i / FPS; r[:3] += r[3:6] * dt; r[6] += r[7] * dt; return r

    def at(self, t):
        a, b = self.pick(self.old, t), self.pick(self.new, t); w = (t - self.since) / FADE
        if a is None or b is None or w >= 1: return b
        a[6] = b[6] + wrap(a[6] - b[6]); return (1 - w) * a + w * b

    def age(self, t): return t - self.new[0] if self.new else float("inf")


class VLACommander(Commander):
    def __init__(self, building, speed=0.8, minutes=22, home=False):
        self.vmax, self.minutes, self.vla_home, self.said = speed, minutes, home, None
        self.img, self.view = None, SimpleNamespace(maps={}, ep=dict(path=[]))
        self.marks = Marks(); self.marked = os.environ.get("VLA_MARKS", "1") != "0"             # VLA_MARKS=0: for a model trained without map_marks.py (the pilot of 2026-12-23)
        super().__init__(building)
        self.node.create_subscription(Image, "/camera/color/image_raw", lambda m: setattr(self, "img", m), 2)
        self.node.create_subscription(String, "/drone/map_delta", lambda m: Recorder.on_map(self.view, m), 10)
        self.event("info", "The VLA flies searches" + (" and the way home." if home else "; the way home is flown by the commander."))

    def event(self, kind, text):
        if kind == "command": self.said = text[2:]                               # the operator's words: the VLA reads them as they are
        elif kind == "warning": self.said = None                                 # the battery rule flies home by itself, never with the VLA
        super().event(kind, text)

    def start(self, action, arg):
        if self.said is None or not (action == "search" or action == "home" and self.vla_home and self.armed()): return super().start(action, arg)
        if self.local is None: return self.event("reply", "No position yet: is the stack running?")
        if self.gen: self.gen.close()
        self.plan = None; self.gen = self.vla(self.said, action); self.event("reply", f"The VLA flies: '{self.said}'")

    def picture(self, s):
        """The map picture for the VLA (RGB). Called for every frame in order, because the marks grow with every frame."""
        crop = Recorder.map_crop(self.view, s)[:, :, ::-1].copy()                 # drawn as BGR for the video file; the model sees RGB
        return self.marks.add(crop, [*s["pos"], math.sin(s["heading"]), math.cos(s["heading"]), s["floor"]]) if self.marked else crop

    # ---------- asking the model (own thread: an answer takes longer than a flying step) ----------
    def asker(self, job):
        try:
            conn = VS.connect()
            while job.on:
                if self.img is None or job.s is None or job.plan.age(self.now()) < EVERY: time.sleep(.01); continue
                s, m = dict(job.s), self.img; rgb = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
                actions, took = VS.ask(conn, *observe(s["map"], s, rgb), job.text)
                if not np.isfinite(actions).all(): raise RuntimeError("the VLA answered with numbers that are not finite")
                job.plan.put(s, actions, self.now(), self.vmax); job.heard = time.time(); job.took.append(took); job.late.append(self.now() - s["t"])
            conn.close()
        except Exception as e: job.error = f"{type(e).__name__}: {e}"

    def in_stairwell(self):
        x, y = self.local[:2]; return any(q["x0"] - .5 < x < q["x1"] + .5 and q["y0"] - .5 < y < q["y1"] + .5 for q in self.d["stairs"])

    def height(self, z):
        """Keep the height target inside the band above this floor. In a stairwell the floor under the drone is a slope: only the building's top and bottom count."""
        lo, hi = (self.levels[0], self.levels[-1]) if self.in_stairwell() else (self.level(), self.level())
        return float(np.clip(np.clip(z, self.local[2] - LEAD, self.local[2] + LEAD), lo + LOW, hi + HIGH))

    # ---------- flying ----------
    def takeoff(self):
        if not self.armed(): self.marks = Marks()                                # the marks last from take-off to landing, also over a hold
        yield from super().takeoff()

    def vla(self, text, action):
        if not self.armed(): yield from self.takeoff()
        self.mode = "vla"; self.mission = f"VLA: '{text}'"; self.view.ep["path"] = []; t0 = self.now()
        job = SimpleNamespace(on=True, text=text, s=None, plan=Plan(), heard=time.time(), took=[], late=[], error=None)
        threading.Thread(target=self.asker, args=(job,), daemon=True).start(); self.event("vla", f"The VLA is flying: '{text}'.")
        log, truth, pushed, outcome = [], [], [], "stopped"; frame = -1.0; here = self.local.copy(); self.yaw = self.heading()
        away, still, moved = action == "home", None, (self.now(), self.local.copy(), self.heading())
        try:
            while True:
                t, p = self.now(), self.local
                if t - frame >= 1 / FPS - 1e-3:                                  # what the recorder would note down now
                    frame = t; self.view.ep["path"].append((p[0], p[1], self.floor())); log.append([round(t, 2), *(round(float(v), 3) for v in p), self.floor()])
                    now = dict(t=t, pos=[float(v) for v in p], heading=self.heading(), floor=self.floor(), battery=self.battery); now["map"] = self.picture(now); job.s = now; truth.append([round(float(v), 3) for v in self.truth[-1][:4]])
                if job.error: raise RuntimeError(job.error)
                if time.time() - job.heard > SILENT_S: raise RuntimeError(f"no answer from the VLA for {SILENT_S:.0f} s")
                if t - t0 > self.minutes * 60: raise RuntimeError(f"the VLA was not done after {self.minutes:g} simulated minutes")
                a = job.plan.at(t)
                if a is None: yield here, (0, 0, 0), None, (0, 0, 0); continue           # no plan (yet), or it ran out: stay here
                want = a[3:5] + KP * (a[:2] - p[:2]); want *= min(1.0, self.vmax / max(np.hypot(*want), 1e-9))       # along the path, and back onto it
                z = self.height(a[2]); _, v, _, _ = self.safe_step(want, z); pushed.append(float(np.hypot(v[0] - want[0], v[1] - want[1])))
                here = np.array([p[0], p[1], z]); h = self.heading()
                yield here, v, a[6], (0, 0, 0)                                   # target = where it is, plus a speed: PX4 flies the speed

                p = self.local; off = np.hypot(*(p[:2] - self.home[:2])); away |= off > AWAY_M or self.floor() != 0
                quiet = away and off < DONE_M and self.floor() == 0 and np.hypot(*a[3:5]) < 0.15 and abs(a[7]) < 0.15; still = (still or t) if quiet else None
                if still and t - still > DONE_S: outcome = "finished"; break
                if np.linalg.norm(p - moved[1]) > 0.4 or abs(wrap(h - moved[2])) > 0.8: moved = (t, p.copy(), h)
                elif t - moved[0] > STUCK_S: raise RuntimeError(f"the VLA has not moved the drone for {STUCK_S:.0f} s")
        except RuntimeError as e: outcome = str(e); raise
        finally:
            job.on = False; self.save(text, action, outcome, t0, job, log, truth, pushed)
        self.mission = ""
        if action == "home": yield from self.land()
        else: self.event("done", "Finished searching (VLA). Back at the start mark, holding. Say 'land' or give a new command."); yield from self.hold()

    def save(self, text, action, outcome, t0, job, log, truth, pushed):
        q = np.array(pushed or [0.0]); late = np.array(job.late or [0.0]); os.makedirs(f"{HERE}/runs/vla", exist_ok=True)
        r = dict(building=self.name, task=text, command=action, outcome=outcome, seconds=round(self.now() - t0, 1), battery=round(self.battery, 1), answers=len(job.late),
                 answer_s=round(float(np.median(job.took or [0])), 2), answer_late_sim_s=round(float(np.median(late)), 2), answer_late_worst_sim_s=round(float(late.max()), 2),
                 filter_changed_share=round(float((q > .05).mean()), 3), filter_changed_mean=round(float(q.mean()), 3), speed_limit=self.vmax, path=log, truth=truth)
        f = f"{HERE}/runs/vla/{self.name}_{time.strftime('%m%d_%H%M%S')}.json"; json.dump(r, open(f, "w"))
        print(f"VLA flight: {outcome}; {r['seconds']:.0f} simulated s, {r['answers']} answers of {r['answer_s']} s, filter changed {100 * r['filter_changed_share']:.0f}% of the steps -> {f}", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("building"); ap.add_argument("--speed", type=float, default=0.8, help="speed limit for the VLA, m/s")
    ap.add_argument("--minutes", type=float, default=22, help="simulated minutes before a search is called off"); ap.add_argument("--home", action="store_true", help="the VLA also flies 'go home'")
    a = ap.parse_args(); c = VLACommander(a.building, a.speed, a.minutes, a.home)
    try: c.run()
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): rclpy.shutdown()
        c.spin.join(3)
