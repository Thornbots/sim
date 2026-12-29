"""Print head yaw error and map error through the carry: python3 -I heading.py TRACE"""
import json
import math
import sys

rows = [json.loads(line) for line in open(sys.argv[1])]
start = next(i for i, r in enumerate(rows) if r["carried"])
print("     t     x     y  carried  chassis_deg  head_err_deg  map_err  nav_err")
for r in rows[max(0, start - 40)::10]:
    print("%6.2f %5.2f %5.2f  %7s  %11.2f  %12.2f  %7.3f  %7.3f" % (
        r["t"], r["xy"][0], r["xy"][1], r["carried"], math.degrees(r["yaw"]),
        math.degrees(r.get("head_yaw_error", math.nan)),
        r.get("map_error", math.nan), r.get("error", math.nan)))
