import json
import sys

for path in sys.argv[1:]:
    rows = [json.loads(line) for line in open(path)]
    rows = [r for r in rows if r["phase"] == "game1-advance"]
    print("==", path)
    t0 = rows[0]["t"]
    travelled, last = 0.0, rows[0]["xy"]
    for i, r in enumerate(rows):
        travelled += ((r["xy"][0] - last[0]) ** 2 + (r["xy"][1] - last[1]) ** 2) ** 0.5
        last = r["xy"]
        if i % 5 == 0 and r["t"] - t0 < 10:
            print("t %5.2f goal %2d xy %6.2f %6.2f v %4.2f yaw %7.3f s %5.2f" % (
                r["t"] - t0, r["goal"], r["xy"][0], r["xy"][1], r["speed"], r["yaw"], travelled))
