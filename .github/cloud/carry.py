import json
import sys

for path in sys.argv[1:]:
    rows = [json.loads(line) for line in open(path)]
    rows = [r for r in rows if r["phase"] == "between-games"]
    out = []
    for lo, hi in ((0.5, 2.0), (2.0, 3.0), (3.0, 3.5), (3.5, 4.0), (4.0, 4.5), (4.5, 5.25)):
        sel = [r.get("map_error", 0) for r in rows if r["carried"] and lo <= abs(r["xy"][0]) < hi
               and abs(r["xy"][1] + 0.55) < 0.01] if lo >= 2.5 else [
            r.get("map_error", 0) for r in rows if r["carried"] and lo <= abs(r["xy"][0]) < hi]
        out.append("%g-%g: %.3f" % (lo, hi, max(sel, default=-1)))
    print(path.split("/")[-2], " | ".join(out), "| whole phase %.3f" % max(r.get("map_error", 0) for r in rows))
