"""Build (or rebuild) the rover chassis in Onshape through the REST API.

    python3 mechanical/onshape/chassis.py           reuse the document in doc.json (create it if missing), rebuild
    python3 mechanical/onshape/chassis.py --new     always create a new document

Idempotent: each run uploads rover.fs into the Feature Studio, deletes every Part Studio feature, then adds
the variables (from params.py and hardware/out/mount_holes.json) and the custom features again. Exits 1 if any
feature fails to regenerate. Writes mechanical/chassis-iso.png. doc.json holds IDs only, never keys.
"""
import base64
import io
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from client import Onshape  # noqa: E402
import params  # noqa: E402

STATE = os.path.join(HERE, "doc.json")
PNG = os.path.join(HERE, "..", "chassis-iso.png")

# (featureType in rover.fs, feature name in the Part Studio), in build order
FEATURES = [
    ("roverDeck", "Deck plate"),
    ("roverMotorMounts", "Motor mounts x4"),
    ("roverBatteryBay", "Battery bay walls + strap slots"),
    ("roverSonarBrackets", "Sonar brackets -30/0/+30 deg"),
    ("roverPcbStandoffs", "PCB standoffs (mount_holes.json)"),
    ("roverImuPad", "MPU-6050 pad"),
    ("roverWiringSlots", "Wiring slots"),
    ("roverReference", "Reference parts (wheels, motors, battery, PCB, sonars)"),
]


def P_str(pid, v):
    return {"btType": "BTMParameterString-149", "parameterId": pid, "value": v}


def P_enum(pid, enum, v):
    return {"btType": "BTMParameterEnum-145", "parameterId": pid, "enumName": enum, "value": v}


def P_qty(pid, expr):
    return {"btType": "BTMParameterQuantity-147", "parameterId": pid, "expression": expr, "isInteger": False}


def variable(name, expr, kind, desc):
    val = {"LENGTH": "lengthValue", "ANGLE": "angleValue", "ANY": "anyValue"}[kind]
    return {"btType": "BTMFeature-134", "featureType": "assignVariable", "name": f"#{name}", "suppressed": False,
            "parameters": [P_enum("mode", "VariableMode", "ASSIGNED"), P_enum("variableType", "VariableType", kind),
                           P_str("name", name), P_qty(val, expr), P_str("description", desc[:250])]}


def variables(mh):
    out = []
    for n, (v, unit, desc) in params.VARS.items():
        out.append(variable(n, f"{v} {unit}", "ANGLE" if unit == "deg" else "LENGTH", desc))
    b = mh["board"]
    out += [variable("pcb_bw", f"{b['width']} mm", "LENGTH", "PCB width, KiCad X [mount_holes.json]"),
            variable("pcb_bh", f"{b['height']} mm", "LENGTH", "PCB height, KiCad Y [mount_holes.json]"),
            variable("pcb_t", f"{b['thickness']} mm", "LENGTH", "PCB thickness [mount_holes.json]"),
            variable("pcb_holes", json.dumps([[h["ref"], h["x"], h["y"]] for h in mh["holes"]]), "ANY",
                     "[ref, x, y] KiCad frame, mm [mount_holes.json]")]
    return out


def new_doc(c):
    d = c.post("/documents", {"name": "Autonomous rover chassis (4WD, ESP32)", "isPublic": False,
                              "description": "Parametric chassis built through the Onshape REST API from mechanical/onshape/chassis.py"})
    did, wid = d["id"], d["defaultWorkspace"]["id"]
    ps = [e for e in c.get(f"/documents/d/{did}/w/{wid}/elements") if e["elementType"] == "PARTSTUDIO"][0]["id"]
    fs = c.post(f"/featurestudios/d/{did}/w/{wid}", {"name": "Rover features"})["id"]
    return {"did": did, "wid": wid, "ps": ps, "fs": fs}


def fs_eval(c, st, script):
    r = c.post(f"/partstudios/d/{st['did']}/w/{st['wid']}/e/{st['ps']}/featurescript", {"script": script})
    return unwrap(r.get("result")), r.get("notices")


def unwrap(v):
    """BTFSValue JSON -> python."""
    if isinstance(v, dict):
        t = v.get("btType", "")
        if t.endswith("BTFSValueArray"):
            return [unwrap(x) for x in v["value"]]
        if t.endswith("BTFSValueMap"):
            return {unwrap(e["key"]): unwrap(e["value"]) for e in v["value"]}
        if "value" in v:
            return v["value"]
    return v


def feature_status(c, st):
    fx = c.get(f"/partstudios/d/{st['did']}/w/{st['wid']}/e/{st['ps']}/features")
    states = fx["featureStates"]
    return [{"id": f["featureId"], "name": f["name"], "type": f["featureType"],
             "status": states.get(f["featureId"], {}).get("featureStatus", "MISSING")} for f in fx["features"]]


def upload_fs(c, st):
    base = f"/featurestudios/d/{st['did']}/w/{st['wid']}/e/{st['fs']}"
    cur = c.get(base)
    src = open(os.path.join(HERE, "rover.fs")).read()
    r = c.post(base, {"contents": src, "serializationVersion": cur["serializationVersion"],
                      "sourceMicroversion": cur["sourceMicroversion"], "rejectMicroversionSkew": False})
    errs = [n for n in (r.get("notices") or []) if n.get("level") == "ERROR"]
    if errs:
        raise SystemExit(f"rover.fs does not compile: {json.dumps(errs)[:3000]}")
    els = c.get(f"/documents/d/{st['did']}/w/{st['wid']}/elements", params={"elementId": st["fs"]})
    mv = [e for e in els if e["id"] == st["fs"]][0]["microversionId"]
    return f"e{st['fs']}::m{mv}"


def render(c, st, path):
    from PIL import Image
    import numpy as np
    r = c.get(f"/partstudios/d/{st['did']}/w/{st['wid']}/e/{st['ps']}/shadedviews",
              params={"viewMatrix": "isometric", "outputWidth": 1600, "outputHeight": 1200, "pixelSize": 0,
                      "edges": "show", "useAntiAliasing": "true", "includeSurfaces": "false"})
    im = Image.open(io.BytesIO(base64.b64decode(r["images"][0]))).convert("RGBA")
    bg = Image.new("RGBA", im.size, "white")
    bg.alpha_composite(im)
    bg.convert("RGB").save(path)
    a = np.asarray(bg.convert("L")).astype(int)
    frac = float((a < 235).mean())
    if not 0.03 < frac < 0.9:
        raise SystemExit(f"render looks blank (non-white fraction {frac:.3f})")
    return frac


def main():
    c = Onshape()
    st = None if "--new" in sys.argv or not os.path.exists(STATE) else json.load(open(STATE))
    if st is None:
        st = new_doc(c)
        json.dump(st, open(STATE, "w"), indent=1)
    print("document", st["did"])
    ns = upload_fs(c, st)
    base = f"/partstudios/d/{st['did']}/w/{st['wid']}/e/{st['ps']}"
    old = c.get(base + "/features")["features"]
    for f in reversed(old):  # last first, so nothing is left referencing a deleted feature
        c.delete(f"{base}/features/featureid/{f['featureId']}")
    print(f"deleted {len(old)} old features")
    mh = params.load_holes()
    for v in variables(mh):
        r = c.post(base + "/features", {"feature": v})
        if r["featureState"]["featureStatus"] != "OK":
            raise SystemExit(f"variable {v['name']} failed: {r['featureState']}")
    st["F"] = {}
    for ftype, name in FEATURES:
        r = c.post(base + "/features", {"feature": {"btType": "BTMFeature-134", "featureType": ftype, "name": name,
                                                    "namespace": ns, "parameters": [], "suppressed": False}})
        fid, status = r["feature"]["featureId"], r["featureState"]["featureStatus"]
        st["F"][ftype] = fid
        print(f"  {status:5} {name}")
        if status != "OK":
            err, _ = fs_eval(c, st, 'function(context is Context, queries is map) { return [getFeatureError(context, makeId("%s")), '
                                    'getFeatureWarning(context, makeId("%s"))]; }' % (fid, fid))
            json.dump(st, open(STATE, "w"), indent=1)
            raise SystemExit(f"feature {name} failed: {err}")
    json.dump(st, open(STATE, "w"), indent=1)
    bad = [f for f in feature_status(c, st) if f["status"] != "OK"]
    if bad:
        raise SystemExit(f"features not OK after regeneration: {bad}")
    frac = render(c, st, PNG)
    print(f"all features OK; wrote mechanical/chassis-iso.png (geometry fraction {frac:.2f})")


if __name__ == "__main__":
    main()
