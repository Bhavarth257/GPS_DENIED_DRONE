"""The trained VLA as a small local service: pictures + state + command text in, the next 5 seconds of flight out.
   ~/lerobot_env/bin/python vla_server.py MODEL_FOLDER [--device auto|cpu|cuda] [--threads 6]      (the pretrained_model folder from Kaggle)
   python3 vla_server.py --fake                                                                    no model: hovers and turns slowly, to test the rest

Why a separate program: LeRobot needs Python 3.12, ROS 2 Humble needs 3.10. vla_commander.py and check_vla.py ask it with ask() below,
over a connection that stays on this computer (127.0.0.1). Messages are plain bytes, nothing is unpickled.
--device auto: the GPU when it has room beside the simulator, otherwise the processor."""
import argparse, json, time
from multiprocessing.connection import Client, Listener
import numpy as np

ADDRESS, NEED_MB = ("127.0.0.1", 8765), 1200             # free GPU memory needed for the GPU to be chosen (measured: the model takes 1100 MB)


def connect(): return Client(ADDRESS)


def ask(conn, front, map_, state, task, timeout=120):
    """front, map_: RGB pictures (height, width, 3), uint8. Returns the actions (steps x [forward, left, up, turn]) and the seconds the model took."""
    conn.send_bytes(json.dumps(dict(front=front.shape, map=map_.shape, state=[float(v) for v in state], task=task)).encode())
    conn.send_bytes(np.ascontiguousarray(front, np.uint8).tobytes()); conn.send_bytes(np.ascontiguousarray(map_, np.uint8).tobytes())
    if not conn.poll(timeout): raise TimeoutError(f"the VLA server did not answer within {timeout} s")
    head = json.loads(conn.recv_bytes())
    if "error" in head: raise RuntimeError("VLA server: " + head["error"])
    return np.frombuffer(conn.recv_bytes(), np.float32).reshape(head["shape"]), head["seconds"]


class Fake:
    def __call__(self, front, map_, state, task): a = np.zeros((50, 4), np.float32); a[:, 3] = 0.3; return a


class Model:
    def __init__(self, folder, device, threads):
        import torch
        from lerobot.policies.factory import make_pre_post_processors
        from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
        self.torch = torch; torch.set_num_threads(threads)
        if device == "auto":
            free = torch.cuda.mem_get_info()[0] / 1e6 if torch.cuda.is_available() else 0; device = "cuda" if free > NEED_MB else "cpu"
            print(f"free GPU memory {free:.0f} MB -> {device}", flush=True)
        self.device = device; from lerobot.configs.policies import PreTrainedConfig
        cfg = PreTrainedConfig.from_pretrained(folder); cfg.device = "cpu"
        self.policy = SmolVLAPolicy.from_pretrained(folder, config=cfg).eval()   # on the processor first: loading straight to the GPU needs 1.8 GB for a moment and keeps it
        self.policy.model.vlm_with_expert.vlm.lm_head = None                     # writes words, never used here
        self.policy.config.device = device
        self.policy.to(device) if device == "cuda" else self.policy.float()      # the processor is slow in bf16
        self.pre, self.post = make_pre_post_processors(self.policy.config, pretrained_path=folder, preprocessor_overrides={"device_processor": {"device": device}})
        print(f"model on {device}: {sum(p.numel() for p in self.policy.parameters()) / 1e6:.0f} M numbers", flush=True)

    def __call__(self, front, map_, state, task):
        t = self.torch; pic = lambda a: t.from_numpy(a.copy()).permute(2, 0, 1).float() / 255
        batch = self.pre({"observation.images.front": pic(front), "observation.images.map": pic(map_), "observation.state": t.tensor(state, dtype=t.float32), "task": task})
        self.policy.reset()
        with t.inference_mode(): out = self.policy.predict_action_chunk(batch)
        return self.post(out)[0].float().cpu().numpy()


def serve(model):
    with Listener(ADDRESS) as door:
        print(f"ready on {ADDRESS[0]}:{ADDRESS[1]}", flush=True)
        while True:
            with door.accept() as c:
                print("connected", flush=True); times = []
                while True:
                    try: h = json.loads(c.recv_bytes()); front, map_ = (np.frombuffer(c.recv_bytes(), np.uint8).reshape(h[k]) for k in ("front", "map"))
                    except (EOFError, ConnectionResetError): break
                    t = time.time()
                    try: a = np.ascontiguousarray(model(front, map_, h["state"], h["task"]), np.float32); head = dict(shape=a.shape, seconds=round(time.time() - t, 3))
                    except Exception as e: a, head = None, dict(error=f"{type(e).__name__}: {e}"); print(head["error"], flush=True)
                    try:
                        c.send_bytes(json.dumps(head).encode())
                        if a is not None: c.send_bytes(a.tobytes())
                    except (BrokenPipeError, ConnectionResetError): break
                    times.append(time.time() - t)
                    if len(times) % 20 == 1: print(f"{len(times)} answers, {np.median(times[-20:]):.2f} s each: '{h['task']}'", flush=True)
                print("disconnected", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("model", nargs="?"); ap.add_argument("--fake", action="store_true")
    ap.add_argument("--device", default="auto", choices=["auto", "cpu", "cuda"]); ap.add_argument("--threads", type=int, default=6); a = ap.parse_args()
    if not a.fake and not a.model: ap.error("give the model folder, or --fake")
    try: serve(Fake() if a.fake else Model(a.model, a.device, a.threads))
    except KeyboardInterrupt: pass
