"""Chassis fit and clearance check.

    python3 mechanical/check_fit.py          offline (default): re-validate mechanical/chassis-report.json
    python3 mechanical/check_fit.py --live   measure the Onshape Part Studio and write the report, then validate

Live mode changes nothing in Onshape. It measures the regenerated geometry with one FeatureScript evaluation:
every solid's box and volume, the minimum 3-D distance for every pair of solids, the standoff bore axes, and
the HC-SR04 transducer faces as built. From each face it builds a temporary +-15 deg x 0.3 m beam cone (it only
exists inside the evaluation) and measures it against every other solid.
Offline mode needs no network: IDs present, every feature OK, the mount_holes.json hash matches, standoffs
match the KiCad holes within 0.05 mm, every clearance >= min_clear, and the report's variables match params.py.
"""
import datetime
import hashlib
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "onshape"))
import params  # noqa: E402

REPORT = os.path.join(HERE, "chassis-report.json")
TOL_STANDOFF = 0.05  # mm

PRINTED = re.compile(r"^(Deck|Motor mount \w+|Battery bay|Sonar bracket \w+|PCB standoff \w+|IMU pad)$")


def designed_contact(a, b):
    """Pairs that touch (or sit closer than min_clear) by design: joined, bolted or held parts."""
    a, b = sorted((a, b))
    if "Deck" in (a, b) and (PRINTED.match(a) and PRINTED.match(b) or "REF battery 2x18650" in (a, b)):
        return True  # printed features joined to the deck; holder strapped against its underside
    m = re.match(r"Motor mount (\w+)", a)
    if m and b == f"REF motor {m.group(1)}":
        return True  # motor bolted to its mount
    if (a, b) == ("Battery bay", "REF battery 2x18650"):
        return True  # 0.5 mm fit gap per side
    if a.startswith("PCB standoff") and b == "REF PCB envelope":
        return True  # board screwed to the standoffs
    return False


GEO = r'''function(context is Context, queries is map) {
  var bodies = evaluateQuery(context, qBodyType(qEverything(EntityType.BODY), BodyType.SOLID));
  var names = [];
  var out = {"bodies": [], "pairs": [], "standoffs": [], "transducers": [], "cones": []};
  for (var b in bodies) {
    const n = getProperty(context, {"entity": b, "propertyType": PropertyType.NAME});
    names = append(names, n);
    const bb = evBox3d(context, {"topology": b, "tight": true});
    out.bodies = append(out.bodies, {"name": n, "volume_mm3": evVolume(context, {"entities": b}) / millimeter^3,
      "min": [bb.minCorner[0] / millimeter, bb.minCorner[1] / millimeter, bb.minCorner[2] / millimeter],
      "max": [bb.maxCorner[0] / millimeter, bb.maxCorner[1] / millimeter, bb.maxCorner[2] / millimeter]});
  }
  for (var i = 0; i < size(bodies); i += 1)
    for (var j = i + 1; j < size(bodies); j += 1)
      out.pairs = append(out.pairs, [names[i], names[j], evDistance(context, {"side0": bodies[i], "side1": bodies[j]}).distance / millimeter]);
  const bore = getVariable(context, "so_hole") / 2;
  const td = getVariable(context, "sr_td") / 2;
  for (var i = 0; i < size(bodies); i += 1) {
    if (match(names[i], "PCB standoff.*").hasMatch) {
      for (var f in evaluateQuery(context, qGeometry(qOwnedByBody(bodies[i], EntityType.FACE), GeometryType.CYLINDER))) {
        const s = evSurfaceDefinition(context, {"face": f});
        if (abs(s.radius - bore) < 1e-6 * millimeter)
          out.standoffs = append(out.standoffs, {"name": names[i], "x": s.coordSystem.origin[0] / millimeter, "y": s.coordSystem.origin[1] / millimeter,
            "axis_z": s.coordSystem.zAxis[2], "top_z": evBox3d(context, {"topology": bodies[i], "tight": true}).maxCorner[2] / millimeter});
      }
    }
    if (match(names[i], "REF sonar.*").hasMatch) {
      for (var f in evaluateQuery(context, qGeometry(qOwnedByBody(bodies[i], EntityType.FACE), GeometryType.PLANE))) {
        if (abs(evArea(context, {"entities": f}) - PI * td * td) < 1e-3 * millimeter^2) {
          const pl = evPlane(context, {"face": f});
          const c = evApproximateCentroid(context, {"entities": f});
          out.transducers = append(out.transducers, {"module": names[i], "body": i, "face": [c[0] / millimeter, c[1] / millimeter, c[2] / millimeter],
            "axis": [pl.normal[0], pl.normal[1], pl.normal[2]], "c": c, "n": pl.normal});
        }
      }
    }
  }
  const L = getVariable(context, "beam_len");
  const r1 = td + L * tan(getVariable(context, "beam_half"));
  for (var k = 0; k < size(out.transducers); k += 1) {
    const t = out.transducers[k];
    const cid = makeId("beam" ~ k);
    fCone(context, cid, {"bottomCenter": t.c, "topCenter": t.c + t.n * L, "bottomRadius": td, "topRadius": r1});
    const cone = qCreatedBy(cid, EntityType.BODY);
    var d = [];
    for (var i = 0; i < size(bodies); i += 1)
      if (i != t.body)
        d = append(d, [names[i], evDistance(context, {"side0": cone, "side1": bodies[i]}).distance / millimeter]);
    out.cones = append(out.cones, {"module": t.module, "face": t.face, "axis": t.axis, "distances": d, "end_radius_mm": r1 / millimeter});
    opDeleteBodies(context, makeId("del" ~ k), {"entities": cone});
  }
  for (var k = 0; k < size(out.transducers); k += 1) {
    out.transducers[k] = {"module": out.transducers[k].module, "face": out.transducers[k].face, "axis": out.transducers[k].axis};
  }
  return out;
}'''


def sha256(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def group_min(pairs, pred):
    """Smallest distance over pairs with pred(a, b) true (either order) -> {min_mm, pair}."""
    best = None
    for a, b, d in pairs:
        if pred(a, b) or pred(b, a):
            if best is None or d < best["min_mm"]:
                best = {"min_mm": d, "pair": [a, b]}
    return best


def live():
    from client import Onshape
    from chassis import feature_status, fs_eval, STATE
    c = Onshape()
    st = json.load(open(STATE))
    feats = feature_status(c, st)
    g, notices = fs_eval(c, st, GEO)
    if not isinstance(g, dict):
        raise SystemExit(f"FeatureScript evaluation failed: {notices}")
    base = f"/partstudios/d/{st['did']}/w/{st['wid']}/e/{st['ps']}"
    vs = {v["name"]: v["expression"] for v in c.get(f"/variables/d/{st['did']}/w/{st['wid']}/e/{st['ps']}/variables")[0]["variables"]}
    bbox = c.get(base + "/boundingboxes")
    mh = params.load_holes()
    pairs = g["pairs"]
    is_wheel = lambda n: n.startswith("REF wheel")
    is_bracket = lambda n: n.startswith("Sonar bracket")
    clear = {
        "wheel_to_deck": group_min(pairs, lambda a, b: is_wheel(a) and b == "Deck"),
        "wheel_to_battery_bay": group_min(pairs, lambda a, b: is_wheel(a) and b == "Battery bay"),
        "wheel_to_any_printed_part": group_min(pairs, lambda a, b: is_wheel(a) and PRINTED.match(b)),
        "wheel_to_sonar_bracket": group_min(pairs, lambda a, b: is_wheel(a) and is_bracket(b)),
        "pcb_to_sonar_brackets": group_min(pairs, lambda a, b: a == "REF PCB envelope" and is_bracket(b)),
        "pcb_to_battery_bay": group_min(pairs, lambda a, b: a == "REF PCB envelope" and b == "Battery bay"),
        "pcb_to_imu_pad": group_min(pairs, lambda a, b: a == "REF PCB envelope" and b == "IMU pad"),
        "motor_to_battery_bay": group_min(pairs, lambda a, b: a.startswith("REF motor") and b == "Battery bay"),
        "sonar_to_sonar": group_min(pairs, lambda a, b: a.startswith("REF sonar") and b.startswith("REF sonar")),
        "all_pairs_not_designed_to_touch": group_min(pairs, lambda a, b: not designed_contact(a, b)),
    }
    cones = []
    for k in g["cones"]:
        d = k["distances"]
        w = min((x for x in d if is_wheel(x[0])), key=lambda x: x[1])
        o = min((x for x in d if not is_wheel(x[0])), key=lambda x: x[1])
        cones.append({"module": k["module"], "face_mm": k["face"], "axis": k["axis"],
                      "min_to_wheels_mm": w[1], "nearest_wheel": w[0], "min_to_chassis_and_parts_mm": o[1],
                      "nearest_other": o[0], "end_radius_mm": k["end_radius_mm"]})
    clear["beam_cone_to_wheels"] = min(({"min_mm": k["min_to_wheels_mm"], "pair": [k["module"], k["nearest_wheel"]]} for k in cones), key=lambda x: x["min_mm"])
    clear["beam_cone_to_chassis_and_parts"] = min(({"min_mm": k["min_to_chassis_and_parts_mm"], "pair": [k["module"], k["nearest_other"]]} for k in cones), key=lambda x: x["min_mm"])
    b = {x["name"]: x for x in g["bodies"]}
    ground_z = min(x["min"][2] for n, x in b.items() if is_wheel(n))
    lowest = min((x["min"][2], n) for n, x in b.items() if not is_wheel(n))
    rep = {
        "generated_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "document": {"did": st["did"], "wid": st["wid"], "ps": st["ps"], "fs": st["fs"],
                     "url": f"https://cad.onshape.com/documents/{st['did']}/w/{st['wid']}/e/{st['ps']}"},
        "mount_holes_sha256": sha256(params.MOUNT_HOLES),
        "frame": "X forward, Y left, Z up; origin = deck centre in plan, Z = 0 on the deck underside; mm",
        "features": [{"name": f["name"], "type": f["type"], "status": f["status"]} for f in feats],
        "variables": vs,
        "part_studio_bbox_mm": {k: round(bbox[k] * 1000, 4) for k in ("lowX", "lowY", "lowZ", "highX", "highY", "highZ")},
        "bodies": g["bodies"],
        "standoffs": sorted([{"ref": s["name"].split()[-1], "built_xy": [s["x"], s["y"]], "top_z": s["top_z"],
                              "axis_vertical": abs(abs(s["axis_z"]) - 1) < 1e-9} for s in g["standoffs"]], key=lambda s: s["ref"]),
        "transducers": g["transducers"],
        "beam_cones": cones,
        "clearances": clear,
        "min_clear_mm": params.P["min_clear"],
        "ground_clearance_mm": lowest[0] - ground_z, "lowest_part": lowest[1],
        "overall_mm": {"length": max(x["max"][0] for x in b.values()) - min(x["min"][0] for x in b.values()),
                       "width": max(x["max"][1] for x in b.values()) - min(x["min"][1] for x in b.values()),
                       "height_above_ground": max(x["max"][2] for x in b.values()) - ground_z},
        "pairs_measured": len(pairs),
    }
    rep = json.loads(json.dumps(rep), parse_float=lambda x: round(float(x), 4))  # drop last-bit FP noise
    json.dump(rep, open(REPORT, "w"), indent=1)
    print(f"wrote {os.path.relpath(REPORT)}: {len(g['bodies'])} solids, {len(pairs)} pairs, {len(cones)} beam cones")


def expected_var(v, unit):
    return f"{v} {unit}"


def validate(rep):
    """Return a list of failures (empty = pass). Pure function of the report and the repo files."""
    fails = []
    doc = rep.get("document", {})
    for k in ("did", "wid", "ps", "fs"):
        if not re.fullmatch(r"[0-9a-f]{24}", str(doc.get(k, ""))):
            fails.append(f"document id {k} missing or malformed")
    feats = rep.get("features", [])
    if not feats:
        fails.append("no features in report")
    bad = [f["name"] for f in feats if f.get("status") != "OK"]
    if bad:
        fails.append(f"features not OK: {bad}")
    types = {f["type"] for f in feats}
    for t in ("roverDeck", "roverMotorMounts", "roverBatteryBay", "roverSonarBrackets", "roverPcbStandoffs",
              "roverImuPad", "roverWiringSlots", "roverReference"):
        if t not in types:
            fails.append(f"feature {t} missing")
    if rep.get("mount_holes_sha256") != sha256(params.MOUNT_HOLES):
        fails.append("hardware/out/mount_holes.json changed since the live run (sha256 mismatch): rerun chassis.py and --live")
    # the report must come from the current parameter set
    vs = rep.get("variables", {})
    for n, (v, unit, _) in params.VARS.items():
        got = vs.get(n)
        m = re.fullmatch(r"\s*([-\d.]+)\s*(mm|deg)\s*", got or "")
        if not m or abs(float(m.group(1)) - v) > 1e-9 or m.group(2) != unit:
            fails.append(f"variable {n}: report has {got!r}, params.py has {v} {unit}")
    # standoffs vs KiCad holes
    want = {s["ref"]: s for s in params.standoffs()}
    got = {s["ref"]: s for s in rep.get("standoffs", [])}
    if set(want) != set(got):
        fails.append(f"standoff refs {sorted(got)} != KiCad holes {sorted(want)}")
    for ref in sorted(set(want) & set(got)):
        (ex, ey), (bx, by) = want[ref]["chassis"], got[ref]["built_xy"]
        err = math.hypot(bx - ex, by - ey)
        if err > TOL_STANDOFF:
            fails.append(f"standoff {ref} at ({bx:.3f}, {by:.3f}), KiCad hole maps to ({ex:.3f}, {ey:.3f}): {err:.3f} mm > {TOL_STANDOFF}")
        if not got[ref].get("axis_vertical"):
            fails.append(f"standoff {ref} bore not vertical")
        top = params.P["deck_t"] + params.P["so_h"]
        if abs(got[ref].get("top_z", -1) - top) > TOL_STANDOFF:
            fails.append(f"standoff {ref} top at Z {got[ref].get('top_z')}, expected {top}")
    # clearances
    mc = params.P["min_clear"]
    clear = rep.get("clearances", {})
    need = ("wheel_to_deck", "wheel_to_battery_bay", "pcb_to_sonar_brackets", "pcb_to_battery_bay",
            "beam_cone_to_wheels", "beam_cone_to_chassis_and_parts", "all_pairs_not_designed_to_touch")
    for k in need:
        if not clear.get(k):
            fails.append(f"clearance {k} missing")
    for k, v in clear.items():
        if v and v["min_mm"] < mc:
            fails.append(f"clearance {k} = {v['min_mm']:.3f} mm < {mc} ({v['pair'][0]} / {v['pair'][1]})")
    if len(rep.get("beam_cones", [])) != 6:
        fails.append(f"expected 6 beam cones (3 modules x 2 transducers), got {len(rep.get('beam_cones', []))}")
    # transducers as built vs params.transducers(): catches a frame or sign error between rover.fs and params.py
    exp = params.transducers()
    for t in rep.get("transducers", []):
        near = min(exp, key=lambda e: math.dist(e["face"], t["face"]))
        if math.dist(near["face"], t["face"]) > TOL_STANDOFF or math.dist(near["axis"], t["axis"]) > 1e-3:
            fails.append(f"transducer {t['module']} at {t['face']} does not match params.transducers()")
    return fails


def main():
    if "--live" in sys.argv:
        live()
    if not os.path.exists(REPORT):
        raise SystemExit(f"{os.path.relpath(REPORT)} missing: run python3 mechanical/onshape/chassis.py, then --live")
    rep = json.load(open(REPORT))
    fails = validate(rep)
    for k, v in rep.get("clearances", {}).items():
        if v:
            print(f"  {k:34s} {v['min_mm']:8.2f} mm  ({v['pair'][0]} / {v['pair'][1]})")
    print(f"  standoffs: {[(s['ref'], s['built_xy']) for s in rep.get('standoffs', [])]}")
    print("PASS" if not fails else "FAIL:\n  " + "\n  ".join(fails))
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
