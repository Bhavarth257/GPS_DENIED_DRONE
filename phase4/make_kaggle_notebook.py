# Writes kaggle_train_smolvla.ipynb (edit the cells here, not in the notebook):  python3 make_kaggle_notebook.py kaggle_train_smolvla.ipynb
import json, sys
cells = []
md = lambda s: cells.append(dict(cell_type="markdown", metadata={}, source=s.strip("\n").splitlines(True)))
code = lambda s: cells.append(dict(cell_type="code", metadata={}, execution_count=None, outputs=[], source=s.strip("\n").splitlines(True)))

md("""
# SmolVLA fine-tuning for the indoor search drone (Kaggle)

Made by `phase4/kaggle_train_smolvla.ipynb` in the indoor_drone repo. Trains `lerobot/smolvla_base` on our demonstrations
(the LeRobot dataset made by `phase4/to_lerobot.py`, uploaded as a private Kaggle dataset).

**Before running:** right panel → *Session options*: **Accelerator: GPU T4 x2**, **Internet: On**. *Add Input* → your dataset.

- First time: keep `STEPS = 200` (a test: ~6 min after the install). It shows memory and speed (T4, batch 32: 1.8 s/step, 8.9 GB).
- Real training: set `STEPS` (15000) and use **Save Version → Save & Run All (Commit)** so it runs with the browser closed.
  Checkpoints land in `/kaggle/working/outputs/` (the notebook's output).
- Continue a stopped run: add the previous version's output as an input and set `RESUME_FROM` (cell 1).
""")
code("""
# 1. Settings
STEPS      = 200          # 200 = test run (7.5 min); 15000 = real run (about 9.5 h at the measured 2.25 s/step; a session ends at 12 h, so not 20000)
BATCH      = 32           # T4: 8.9 GB at 32. Lower it if 'CUDA out of memory'
SAVE_EVERY = max(100, STEPS // 5)   # each checkpoint is about 2.5 GB (fp32), five = 12.5 GB; Kaggle keeps at most 20 GB of output
JOB        = "smolvla_indoor"
RESUME_FROM = ""          # e.g. "/kaggle/input/<previous-version-output>/outputs/smolvla_indoor" to continue a run
OUT = f"/kaggle/working/outputs/{JOB}"
""")
code("""
# 2. The GPU and its driver
!nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv
!python --version
""")
code("""
# 3. Install Python 3.12 + LeRobot (about 5 minutes). LeRobot needs Python 3.12; Kaggle's own Python may be older, so we make
#    a separate environment in /tmp (not in /kaggle/working, so it is not saved as output). --python names it: VIRTUAL_ENV=... did not work on Kaggle.
#    PyTorch's default build needs NVIDIA driver 580+; with an older driver we take the CUDA 12.8 build.
import subprocess
drv = int(subprocess.check_output(["nvidia-smi", "--query-gpu=driver_version", "--format=csv,noheader"]).decode().split(".")[0])
print("driver", drv)
!pip install -q uv
!uv venv -q --clear --python 3.12 /tmp/env
if drv < 580:
    !uv pip install --python /tmp/env/bin/python torch torchvision --index-url https://download.pytorch.org/whl/cu128 2>&1 | tail -3
!uv pip install --python /tmp/env/bin/python 'lerobot[smolvla,dataset,training]' 2>&1 | tail -5
# The T4 has no fast bf16: smolvla_base loads its VLM in bf16, which ran at 9.3 s/step (batch 32). In fp32 + fp16 mixed precision: 1.8 s/step.
!sed -i 's/torch_dtype="bfloat16"/torch_dtype="float32"/' /tmp/env/lib/python3.12/site-packages/lerobot/policies/smolvla/smolvlm_with_expert.py
!which ffmpeg || (apt-get -qq update && apt-get -qq install -y ffmpeg)
!/tmp/env/bin/python -c "import torch, lerobot; print('torch', torch.__version__, 'cuda ok:', torch.cuda.is_available(), torch.cuda.get_device_name(0))"
""")
code("""
# 4. Find the dataset among the inputs (the folder with meta/info.json) and copy it somewhere writable
import glob, json, os, shutil
find = lambda root: [os.path.dirname(os.path.dirname(p)) for p in glob.glob(f"{root}/**/meta/info.json", recursive=True)]
found = find("/kaggle/input")
if not found:                          # uploaded as a zip that Kaggle did not unpack: unpack it ourselves
    for z in glob.glob("/kaggle/input/**/*.zip", recursive=True): shutil.unpack_archive(z, "/tmp/unzipped")
    found = find("/tmp/unzipped")
assert found, "No LeRobot dataset in /kaggle/input: 'Add Input' and pick the indoor_search dataset"
SRC = found[0]; DS = "/tmp/indoor_search"
shutil.rmtree(DS, ignore_errors=True); shutil.copytree(SRC, DS)
info = json.load(open(f"{DS}/meta/info.json"))
print(SRC, "->", DS); print("episodes", info["total_episodes"], "frames", info["total_frames"], "fps", info["fps"])
print({k: v["shape"] for k, v in info["features"].items()})
""")
code("""
# 5. Train. The log prints every 50 steps: loss (should fall), step_s (seconds per step), mem_gb (GPU memory).
RENAME = '{"observation.images.front": "observation.images.camera1", "observation.images.map": "observation.images.camera2"}'
if RESUME_FROM:                       # continue: copy the old run here, then resume from its last checkpoint
    shutil.rmtree(OUT, ignore_errors=True); shutil.copytree(RESUME_FROM, OUT)
    last = sorted(glob.glob(f"{OUT}/checkpoints/[0-9]*"))[-1]
    !/tmp/env/bin/lerobot-train --config_path={last}/pretrained_model/train_config.json --resume=true \\
        --dataset.root={DS} --steps={STEPS} --save_freq={SAVE_EVERY} --output_dir={OUT}
else:
    shutil.rmtree(OUT, ignore_errors=True)
    !/tmp/env/bin/lerobot-train --policy.path=lerobot/smolvla_base \\
        --dataset.repo_id=local/indoor_search --dataset.root={DS} --rename_map='{RENAME}' \\
        --policy.push_to_hub=false --policy.device=cuda --accelerator.mixed_precision=fp16 --batch_size={BATCH} --steps={STEPS} \\
        --save_freq={SAVE_EVERY} --log_freq=50 --num_workers=4 --trackio.enable=false \\
        --output_dir={OUT} --job_name={JOB}
""")
code("""
# 6. What was saved. Keep the last two checkpoints only (each ~2.5 GB, the output limit is 20 GB).
cks = sorted(glob.glob(f"{OUT}/checkpoints/[0-9]*"))
for c in cks[:-2]: shutil.rmtree(c)
!du -sh {OUT}/checkpoints/* 2>/dev/null
print("The trained model is in", OUT + "/checkpoints/last/pretrained_model (download it from the Output tab, or attach this version's output to the next notebook)")
""")
nb = dict(cells=cells, metadata=dict(kernelspec=dict(display_name="Python 3", language="python", name="python3"),
          language_info=dict(name="python"), kaggle=dict(accelerator="nvidiaTeslaT4", isInternetEnabled=True, isGpuEnabled=True)),
          nbformat=4, nbformat_minor=5)
json.dump(nb, open(sys.argv[1], "w"), indent=1); print("written", sys.argv[1], len(cells), "cells")
