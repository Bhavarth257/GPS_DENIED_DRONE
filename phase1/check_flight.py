"""Compare the drone's TRUE path (from Isaac) with the waypoints it was told to fly."""
import csv, os, re
d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
T = [tuple(float(v) for v in r) for r in list(csv.reader(open(d + "/truth.csv")))[1:]]
z0 = T[0][4]   # body height when standing on its legs; PX4 measures height from here
wps = [tuple(map(float, m)) for m in re.findall(r"reached north=(\S+) east=(\S+) up=(\S+)", open(d + "/fly.log").read())]
i, worst = 0, 0
for n, e, u in wps:
    dist = [((r[2]-e)**2 + (r[3]-n)**2 + (r[4]-z0-u)**2) ** .5 for r in T[i:]]
    # first local minimum under 0.6 m keeps the waypoints in order
    k = next((j for j in range(len(dist)) if dist[j] < .6 and (j+1 == len(dist) or dist[j+1] >= dist[j])), None)
    if k is None: print(f"MISSED n={n:.2f} e={e:.2f}; closest {min(dist):.2f} m"); worst = 99; break
    i += k; worst = max(worst, dist[k]); print(f"waypoint n={n:.2f} e={e:.2f} up={u}: true distance {dist[k]:.2f} m at sim {T[i][1]:.1f}s")
print(f"max true height above start {max(r[4] for r in T)-z0:.2f} m, final {T[-1][4]-z0:.2f} m, speed x{T[-1][1]/T[-1][0]:.2f} real time, sim {T[-1][1]:.0f}s")
print("PASS" if len(wps) == 5 and worst < .6 and abs(T[-1][4]-z0) < .1 else "FAIL")
