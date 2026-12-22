"""Old FAST-LIO2 settings against new ones, building by building. Made by try_lio_settings.sh; can be run again on its own.
   Usage: python3 compare_lio.py imu val_00 val_01 ...
   Every number is a distance from the simulator's true position, in metres; smaller is better. "old -> new" in each column."""
import json, os, sys
D = os.path.dirname(os.path.abspath(__file__)); tag, names = sys.argv[1], sys.argv[2:]
load = lambda f: json.load(open(f"{D}/runs/{f}"))
print(f"old = fastlio_x500.yaml, new = '{tag}' settings.  Metres from the true position, old -> new.\n")
print(f"{'':8}|{'FAST-LIO2 alone':^43}|{'full chain (what PX4 gets)':^41}")
print(f"{'building':8}|{'mean':^13}{'worst side':^15}{'worst height':^15}|{'worst side':^14}{'side at end':^14}{'worst floor':^13}")
for n in names:
    try: a, b, ra, rb = load(f"{n}_lio_score.json"), load(f"{n}_{tag}_lio_score.json"), load(f"{n}_replay.json"), load(f"{n}_{tag}_replay.json")
    except FileNotFoundError as e: print(f"{n:8}| missing {os.path.basename(e.filename)}"); continue
    c = lambda x, y, w=13: f"{x:.2f} -> {y:.2f}".center(w)
    print(f"{n:8}|{c(a['mean'], b['mean'])}{c(a['side'], b['side'], 15)}{c(a['height'], b['height'], 15)}|{c(ra['side_with'], rb['side_with'], 14)}"
          f"{c(ra['end_with'], rb['end_with'], 14)}{c(max(ra['ate_with']), max(rb['ate_with']))}" + ("   FAST-LIO2 fell behind!" if b["gap"] > 0.5 else ""))
print("\nworst floor = the floor with the biggest average error (the plan's gate is 0.3 m on every floor).")
