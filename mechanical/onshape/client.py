"""Minimal Onshape REST client (same pattern as ../autonomous-drone).

Keys come only from ONSHAPE_ACCESS_KEY / ONSHAPE_SECRET_KEY in the environment (injected from Vault).
They are never printed, logged or written to disk.
"""
import os
import shutil
import subprocess
import time

import requests

BASE = "https://cad.onshape.com/api/v10"


def _keys():
    a, s = os.environ.get("ONSHAPE_ACCESS_KEY"), os.environ.get("ONSHAPE_SECRET_KEY")
    if (not a or not s) and shutil.which("vault"):  # fallback only if a vault CLI exists
        get = lambda f: subprocess.run(["vault", "kv", "get", f"-field={f}", "secret/onshape"],
                                       capture_output=True, text=True).stdout.strip()
        a, s = a or get("ONSHAPE_ACCESS_KEY"), s or get("ONSHAPE_SECRET_KEY")
    if not a or not s:
        raise SystemExit("ONSHAPE_ACCESS_KEY / ONSHAPE_SECRET_KEY are not set (they come from Vault); "
                         "live Onshape steps cannot run. Offline check: python3 mechanical/check_fit.py")
    return a, s


class Onshape:
    def __init__(self):
        self.s = requests.Session()
        self.s.auth = _keys()
        self.s.headers.update({"Accept": "application/json;charset=UTF-8; qs=0.09"})

    def req(self, method, path, body=None, params=None, raw=False):
        for attempt in range(6):
            r = self.s.request(method, BASE + path, json=body, params=params, timeout=300)
            if r.status_code == 429:  # rate limited: back off
                time.sleep(int(r.headers.get("Retry-After", 2 ** attempt)))
                continue
            break
        if r.status_code >= 400:
            raise RuntimeError(f"{method} {path} -> {r.status_code}: {r.text[:2000]}")
        if raw:
            return r
        return r.json() if r.text else None

    def get(self, p, **k):
        return self.req("GET", p, **k)

    def post(self, p, b=None, **k):
        return self.req("POST", p, b, **k)

    def delete(self, p, **k):
        return self.req("DELETE", p, **k)
