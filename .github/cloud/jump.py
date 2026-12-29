import json
import math
import sys

rows = [json.loads(line) for line in open(sys.argv[1])]
lo, hi, step = float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4])
prev = None
n = 0
for r in rows:
    if not lo <= r["t"] <= hi:
        continue
    e = r.get("estimate", [math.nan, math.nan])
    d = (0, 0)
    de = (0, 0)
    if prev:
        d = (r["xy"][0] - prev["xy"][0], r["xy"][1] - prev["xy"][1])
        pe = prev.get("estimate", e)
        de = (e[0] - pe[0], e[1] - pe[1])
    if n % step == 0:
        print("%7.2f c%d xy %6.3f %6.3f yaw %6.3f v %4.2f | est %6.3f %6.3f | off %6.3f %6.3f | dtruth %6.3f %6.3f dest %6.3f %6.3f" % (
            r["t"], r["carried"], r["xy"][0], r["xy"][1], r["yaw"], r["speed"], e[0], e[1],
            e[0] - r["xy"][0], e[1] - r["xy"][1], d[0], d[1], de[0], de[1]))
    n += 1
    prev = r
