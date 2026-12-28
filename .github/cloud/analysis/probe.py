"""Summarise a carry-only route_trace.jsonl: python3 -I probe.py TRACE"""
import json
import math
import sys

rows = [json.loads(line) for line in open(sys.argv[1])]
carry = [r for r in rows if r["carried"]]
print("rows", len(rows), "carried", len(carry), "t", carry[0]["t"], carry[-1]["t"])
print("keys", sorted({k for r in rows for k in r}))

last_joint, last_scan_t = None, None
print("  t      x     y    yaw  | map_err navErr | map_odom-truth  cov_xx cov_yy  age | odom step | |effort| |wheel| | joints")
for i, r in enumerate(carry):
    hot = r.get("relocalize")
    if i % 10 and not hot:
        continue
    m = r.get("map_odom")
    o = r.get("odom")
    joints = r.get("joints", {})
    print("%6.2f %5.2f %5.2f %5.2f | %6.3f %6.3f | %s | %s | %6.2f %6.1f | %s%s" % (
        r["t"], r["xy"][0], r["xy"][1], r["yaw"], r.get("map_error", -1), r.get("error", -1),
        "%6.3f %6.3f %7.4f %7.4f %5.2f" % (
            m[0] - r["xy"][0], m[1] - r["xy"][1], m[3], m[4], r["t"] - m[6]) if m else "-",
        "%6.3f %6.3f %5.2f" % (o[0], o[1], r["t"] - o[3]) if o else "-",
        sum(abs(v) for v in r.get("motor_effort", [])),
        sum(abs(v) for v in r.get("motor_speed", [])[-4:]),
        " ".join("%s=%.2f" % (k[:8], v) for k, v in sorted(joints.items()) if "head" in k),
        " RELOC %s" % [[round(v, 2) for v in c[:2]] for c in hot] if hot else ""))
