"""Offline geometry tests: parameters, KiCad -> chassis transform, clearance math. No network."""
import copy
import json
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "onshape"))
sys.path.insert(0, os.path.join(HERE, ".."))
import params  # noqa: E402
import check_fit  # noqa: E402

P = params.P
D = params.derived()
MC = P["min_clear"]


# ---------- 2-D helpers (plan view, mm) ----------

def rect(x0, x1, y0, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def oriented(ox, oy, ang, n0, n1, t0, t1):
    """Rectangle n in [n0, n1], t in [t0, t1] in a frame at (ox, oy) rotated by ang."""
    c, s = math.cos(ang), math.sin(ang)
    return [(ox + n * c - t * s, oy + n * s + t * c) for n, t in ((n0, t0), (n1, t0), (n1, t1), (n0, t1))]


def seg_dist(p, q, a, b):
    def pt_seg(p, a, b):
        ax, ay = b[0] - a[0], b[1] - a[1]
        L = ax * ax + ay * ay
        u = 0 if L == 0 else max(0, min(1, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L))
        return math.hypot(p[0] - a[0] - u * ax, p[1] - a[1] - u * ay)
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    if cross(p, q, a) * cross(p, q, b) < 0 and cross(a, b, p) * cross(a, b, q) < 0:
        return 0.0
    return min(pt_seg(p, a, b), pt_seg(q, a, b), pt_seg(a, p, q), pt_seg(b, p, q))


def inside(pt, poly):
    s = [((b[0] - a[0]) * (pt[1] - a[1]) - (b[1] - a[1]) * (pt[0] - a[0])) for a, b in zip(poly, poly[1:] + poly[:1])]
    return all(x >= 0 for x in s) or all(x <= 0 for x in s)


def poly_dist(A, B):
    """Minimum distance between two convex polygons (0 if they overlap)."""
    if any(inside(p, B) for p in A) or any(inside(p, A) for p in B):
        return 0.0
    return min(seg_dist(p, q, a, b) for p, q in zip(A, A[1:] + A[:1]) for a, b in zip(B, B[1:] + B[:1]))


def wheel_rects():
    r, y0 = P["wheel_d"] / 2, D["wheel_in_y"]
    return {k: rect(sx * P["wheelbase"] / 2 - r, sx * P["wheelbase"] / 2 + r,
                    min(sy * y0, sy * (y0 + P["wheel_w"])), max(sy * y0, sy * (y0 + P["wheel_w"])))
            for k, sx, sy in (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1))}


def deck_rect():
    return rect(-P["deck_l"] / 2, P["deck_l"] / 2, -P["deck_w"] / 2, P["deck_w"] / 2)


def bracket_footprints():
    out = {}
    for name, (ox, oy), a in params.sonar_frames():
        out[name] = oriented(ox, oy, a, -P["foot_d"], 0, -P["plate_w"] / 2, P["plate_w"] / 2)
    return out


# ---------- parameter sanity ----------

def test_every_parameter_documented_with_unit():
    for n, (v, unit, desc) in params.VARS.items():
        assert unit in ("mm", "deg"), n
        assert isinstance(v, float), n
        assert len(desc) > 10, f"{n} needs a description/source"


def test_positive_except_positions():
    signed = {"bat_x", "lead_x", "pcb_cx", "pcb_cy", "imu_x"}  # positions may be <= 0
    for n, (v, _, _) in params.VARS.items():
        if n not in signed:
            assert v > 0, n


def test_sim_consistency():
    assert P["track"] == pytest.approx(130.0)          # sim/run.cpp kTrack
    assert P["deck_l"] == pytest.approx(200.0)         # sim/world.h body length
    assert P["sr_angle"] == pytest.approx(30.0) and P["beam_half"] == pytest.approx(15.0)


def test_facing_motors_clear():
    # front and rear motors on one side point their cans at each other
    gap = 2 * D["motor_inner_x"]
    assert gap >= MC, gap


def test_motor_bolts_and_hub():
    nut_corner_r = 6.35 / 2                             # M3 hex nut, 5.5 A/F
    assert D["holes_z"][0] + nut_corner_r <= 0 - 0.0, "upper motor nut would hit the deck underside"
    assert P["hub_gap"] - 1.65 >= MC - 1e-9             # ISO 7380 M3 button head between gearbox and wheel
    assert P["shaft_len"] - P["hub_gap"] >= 4.0         # shaft engagement in the hub


def test_ground_clearance():
    lowest = min(D["holes_z"][1] - P["mount_below"], -P["bat_h"], -P["bay_h"], D["shaft_z"] - P["can_h"] / 2)
    assert lowest - D["ground_z"] >= 15.0


def test_battery_fits_between_motor_mounts():
    nut_t = 2.4
    assert D["bay_y"][1] + MC <= D["gb_in_y"] - P["mount_t"] - nut_t
    assert D["bay_x"][0] >= -P["deck_l"] / 2


def test_sonar_plate_above_wheels():
    wheel_top = D["shaft_z"] + P["wheel_d"] / 2
    assert P["sr_z"] - P["plate_h"] / 2 - wheel_top >= MC


# ---------- KiCad -> chassis transform ----------

def test_transform_known_points():
    b = {"width": 80.0, "height": 60.0}
    assert params.kicad_to_chassis(40, 30, b) == pytest.approx((P["pcb_cx"], P["pcb_cy"]))   # centre -> centre
    assert params.kicad_to_chassis(40, 60, b) == pytest.approx((P["pcb_cx"] + 30, P["pcb_cy"]))  # top edge -> front
    assert params.kicad_to_chassis(80, 30, b) == pytest.approx((P["pcb_cx"], P["pcb_cy"] - 40))  # right edge -> -Y


def test_transform_is_rigid_no_mirror():
    b = {"width": 80.0, "height": 60.0}
    o = params.kicad_to_chassis(0, 0, b)
    ex = params.kicad_to_chassis(1, 0, b)
    ey = params.kicad_to_chassis(0, 1, b)
    ux, uy = (ex[0] - o[0], ex[1] - o[1]), (ey[0] - o[0], ey[1] - o[1])
    assert math.hypot(*ux) == pytest.approx(1) and math.hypot(*uy) == pytest.approx(1)
    assert ux[0] * uy[1] - ux[1] * uy[0] == pytest.approx(1)  # det +1: rotation, not a reflection


def test_standoffs_from_mount_holes():
    mh = params.load_holes()
    so = params.standoffs(mh)
    assert [s["ref"] for s in so] == [h["ref"] for h in mh["holes"]]
    k = [s["kicad"] for s in so]
    c = [s["chassis"] for s in so]
    for i in range(len(k)):
        for j in range(i + 1, len(k)):
            assert math.dist(k[i], k[j]) == pytest.approx(math.dist(c[i], c[j]))
    # all standoffs on the deck, clear of its edge by the boss radius + min clearance
    for x, y in c:
        assert abs(x) + P["so_d"] / 2 + MC <= P["deck_l"] / 2
        assert abs(y) + P["so_d"] / 2 + MC <= P["deck_w"] / 2


# ---------- 2-D clearance math on the parameter set ----------

def test_wheel_to_deck_plan():
    # wheels rise above the deck top (Z overlap), so the plan gap is the real clearance
    assert D["shaft_z"] + P["wheel_d"] / 2 > 0
    d = min(poly_dist(w, deck_rect()) for w in wheel_rects().values())
    assert d >= MC
    assert d == pytest.approx(D["wheel_in_y"] - P["deck_w"] / 2)


def test_wheel_to_battery_bay_plan():
    bay = rect(*D["bay_x"], *D["bay_y"])
    assert min(poly_dist(w, bay) for w in wheel_rects().values()) >= MC


def test_pcb_to_brackets_plan():
    pcb = rect(*D["pcb_x"], *D["pcb_y"])
    for name, fp in bracket_footprints().items():
        assert poly_dist(pcb, fp) >= MC, name


def test_pcb_to_battery_bay_vertical():
    assert D["pcb_z"] - 0.0 >= MC  # bay hangs below Z = 0, the board sits on the standoffs above the deck


def test_imu_pad_clear_of_pcb_and_slots():
    pad = rect(P["imu_x"] - P["imu_l"] / 2, P["imu_x"] + P["imu_l"] / 2, -P["imu_w"] / 2, P["imu_w"] / 2)
    assert poly_dist(pad, rect(*D["pcb_x"], *D["pcb_y"])) >= MC
    for sy in (1, -1):
        slot = rect(-P["wire_l"] / 2, P["wire_l"] / 2, sy * P["wire_y"] - P["wire_w"] / 2, sy * P["wire_y"] + P["wire_w"] / 2)
        assert poly_dist(pad, slot) >= MC


def test_brackets_clear_of_each_other():
    fp = bracket_footprints()
    assert poly_dist(fp["left"], fp["front"]) >= MC
    assert poly_dist(fp["right"], fp["front"]) >= MC


def _dist_to_wheel(p, cx, y0, y1, cz, r):
    """Distance from point p to a solid cylinder with axis along Y."""
    dr = max(0.0, math.hypot(p[0] - cx, p[2] - cz) - r)
    dy = max(0.0, y0 - p[1], p[1] - y1)
    return math.hypot(dr, dy)


def test_beam_cones_miss_wheels_sampled():
    """Sample each +-15 deg x 0.3 m frustum surface and check every wheel stays >= min_clear away."""
    half, L = math.radians(P["beam_half"]), P["beam_len"]
    r0 = P["sr_td"] / 2
    wheels = []
    for sx in (1, -1):
        for sy in (1, -1):
            y0, y1 = sorted((sy * D["wheel_in_y"], sy * (D["wheel_in_y"] + P["wheel_w"])))
            wheels.append((sx * P["wheelbase"] / 2, y0, y1, D["shaft_z"], P["wheel_d"] / 2))
    worst = 1e9
    for t in params.transducers():
        f, a = t["face"], t["axis"]
        u = (-a[1], a[0], 0.0)          # horizontal normal to the axis
        v = (0.0, 0.0, 1.0)
        for i in range(0, 301, 2):
            d = L * i / 300
            r = r0 + d * math.tan(half)
            for k in range(36):
                th = 2 * math.pi * k / 36
                p = [f[j] + a[j] * d + r * (math.cos(th) * u[j] + math.sin(th) * v[j]) for j in range(3)]
                worst = min(worst, min(_dist_to_wheel(p, *w) for w in wheels))
    assert worst >= MC, worst


# ---------- the offline checker itself ----------

REPORT = os.path.join(HERE, "..", "chassis-report.json")


@pytest.fixture
def report():
    if not os.path.exists(REPORT):
        pytest.skip("no live report yet")
    return json.load(open(REPORT))


def test_saved_report_passes(report):
    assert check_fit.validate(report) == []


def test_validator_catches_moved_standoff(report):
    r = copy.deepcopy(report)
    r["standoffs"][0]["built_xy"][0] += 0.06
    assert any("standoff" in f for f in check_fit.validate(r))


def test_validator_catches_hash_and_clearance_and_feature(report):
    r = copy.deepcopy(report)
    r["mount_holes_sha256"] = "0" * 64
    r["clearances"]["wheel_to_deck"]["min_mm"] = 1.9
    r["features"][0]["status"] = "ERROR"
    f = " | ".join(check_fit.validate(r))
    assert "sha256" in f and "wheel_to_deck" in f and "not OK" in f


def test_validator_catches_stale_parameters(report, monkeypatch):
    monkeypatch.setitem(params.VARS, "track", (140.0, "mm", "changed without a live rerun"))
    assert any("track" in f for f in check_fit.validate(report))
