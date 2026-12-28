import json
import sys

rows = [json.loads(line) for line in open(sys.argv[1])]
phases = []
for r in rows:
    if not phases or phases[-1][0] != r["phase"]:
        phases.append((r["phase"], []))
    phases[-1][1].append(r)
for name, p in phases:
    free = [r for r in p if not r["carried"]] or p
    print("%-22s t %.1f-%.1f min_clear %.3f max_err %.3f max_map %.3f end xy %.2f %.2f goal %d" % (
        name, p[0]["t"], p[-1]["t"], min(r["clearance"] for r in free),
        max(r.get("error", 0) for r in p), max(r.get("map_error", 0) for r in p),
        p[-1]["xy"][0], p[-1]["xy"][1], p[-1]["goal"]))

for label, test in (("first clearance<0.01", lambda r: not r["carried"] and r["clearance"] < 0.01),
                    ("first error>0.2", lambda r: r.get("error", 0) > 0.2),
                    ("first map_error>0.3", lambda r: r.get("map_error", 0) > 0.3)):
    hit = next((r for r in rows if test(r)), None)
    if hit:
        print(label, hit["phase"], hit["t"], [round(v, 2) for v in hit["xy"]],
              "goal", hit["goal"], "carried", hit["carried"])

print("-- samples around game2 and between-games")
for r in rows:
    if r["phase"] in ("between-games", "game2-advance") and int(round(r["t"] * 20)) % 60 == 0:
        print(r["phase"], round(r["t"], 1), r["goal"], [round(v, 2) for v in r["xy"]],
              r.get("estimate") and [round(v, 2) for v in r["estimate"]],
              "map %.2f" % r.get("map_error", -1), "car", int(r["carried"]))
