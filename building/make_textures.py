"""Simple surface pictures (tiles, carpet, wood...), made with numpy.   python3 make_textures.py"""
import os
import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter as blur

HERE = os.path.dirname(os.path.abspath(__file__))
def textures():
    d = HERE + "/textures"
    os.makedirs(d, exist_ok=True); g = np.random.default_rng(0); n = 512; y, x = np.mgrid[:n, :n]; noise = lambda s: (lambda a: a / a.std())(blur(g.normal(size=(n, n)), s, mode="wrap"))
    out = {}; t = 230 + 4 * noise(3) + 3 * noise(30); t[(x % 256 < 5) | (y % 256 < 5)] = 150; out["tiles"] = t
    out["carpet"] = 190 + 14 * noise(.7) + 8 * noise(6); p = 200 + 10 * noise((1, 40)); p += np.repeat(g.normal(0, 14, 4), 128)[:, None]; p[y % 128 < 3] = 90; out["planks"] = p
    out["concrete"] = 195 + 7 * noise(1) + 9 * noise(25); out["plaster"] = 238 + 2 * noise(1) + 3 * noise(40); out["grain"] = 205 + 14 * noise((1.5, 50)); c = 200 + 10 * noise((1.5, 40)); c[(y % 85 < 4) | (x < 30) | (x > n - 30)] -= 55; out["crate"] = c
    for k, v in out.items(): Image.fromarray(np.clip(v, 0, 255).astype(np.uint8)).convert("RGB").save(f"{d}/{k}.png")

if __name__ == "__main__": textures()
