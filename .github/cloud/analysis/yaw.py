import json
import sys

for path in sys.argv[1:]:
    print(path)
    rows = [json.loads(line) for line in open(path)]
    rows = [r for r in rows if r["phase"] == "game1-advance"]
    for r in rows[8:34]:
        print("%.2f yaw %.3f v %.2f y %.3f x %.4f" % (
            r["t"], r["yaw"], r["speed"], r["xy"][1], r["xy"][0]))
