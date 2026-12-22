"""PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test_comms.py   (the setting avoids a clash with ROS plugins)"""
import copy, json, os
import numpy as np
import comms
D = json.load(open(os.path.dirname(os.path.abspath(__file__)) + "/worlds/phase1_test.json")); L = comms.Link(D)
GOOD = dict(quality=1.0, packet_loss=0.0, mbps=10.0); BAD = dict(quality=0.0, packet_loss=1.0, mbps=0.1)

def test_outside_is_clear(): s = L.at(np.array([-3, 6.2, 1.25])); assert sum(s["crossed"].values()) == 0 and s["quality"] == 1
def test_corridor_through_open_door(): s = L.at(np.array([1.0, 5.7, 1.25])); assert s["crossed"]["wall"] == 0 and s["crossed"]["floor"] == 0
def test_upstairs_counts_one_floor():
    for x in (5.0, 12.0): assert L.at(np.array([x, 6.2, 4.4]))["crossed"]["floor"] == 1
def test_wall_pieces_count_once():       # straight through the west wall, right above the lintel joint
    n = L.crossings([4.0, 12.0, 1.25]); assert n[1] == 1
def test_deeper_is_worse(): q = [L.at(np.array([x, 2.0, 1.25]))["snr_db"] for x in (1, 7, 14)]; assert q[0] > q[1] > q[2]
def test_five_floors_lose_the_link():
    d = json.load(open(os.path.dirname(os.path.abspath(__file__)) + "/worlds/train_00.json")); s = comms.Link(d).at(np.array([20, 7, d["levels"][4] + 1.25])); assert s["crossed"]["floor"] >= 3 and s["quality"] == 0
def test_order_of_importance():
    c = comms.Channel(); c.step(0, GOOD)
    for n in ("video", "map_delta", "status", "person_report"): c.put(n, b"x" * 1400, 0)
    assert [m[0] for m in c.step(.1, GOOD)] == ["person_report", "status", "map_delta", "video"]
def test_reports_survive_loss_video_does_not():
    c = comms.Channel(); s = dict(GOOD, packet_loss=.3); got = []
    for i in range(500):
        if i < 100: c.put("person_report", b"r" * 5000, i * .1); c.put("video", b"v" * 14000, i * .1)
        got += c.step(i * .1, s)
    assert sum(g[0] == "person_report" for g in got) == 100 and sum(g[0] == "video" for g in got) < 20
def test_speed_limit():
    cfg = copy.deepcopy(comms.CONFIG); [q.update(keep_s=float("inf"), max_mb=200) for q in cfg["queue"] if q["name"] == "map_delta"]   # measure speed only: keep everything
    c = comms.Channel(cfg); c.step(0, GOOD); [c.put("map_delta", b"m" * 140000, 0) for _ in range(100)]; n = sum(len(c.step(i * .02, GOOD)) for i in range(1, 251)); assert abs(n * 140000 * 8 / 5 / 10e6 - 1) < .05
def test_lost_after_two_seconds_and_back():
    c = comms.Channel(); hist = []
    for i in range(100): c.step(i * .1, BAD if 10 <= i < 50 else GOOD); hist.append(c.connected)
    assert hist[29] and not hist[31] and not hist[59] and hist[61]
def test_short_dip_is_ignored():
    c = comms.Channel(); assert all((c.step(i * .1, BAD if 10 <= i < 25 else GOOD), c.connected)[1] for i in range(60))
def test_report_waits_for_the_link():
    c = comms.Channel(); got = []
    for i in range(100):
        if i == 40: c.put("person_report", b"found", 4.0); c.put("video", b"v", 4.0)
        got += [(m[0], i) for m in c.step(i * .1, BAD if i < 70 else GOOD)]
    assert [g[0] for g in got] == ["person_report"] and got[0][1] >= 80
