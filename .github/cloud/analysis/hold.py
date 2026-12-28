import json
import sys

for path in sys.argv[1:]:
    rows = [json.loads(line) for line in open(path)]
    rows = [r for r in rows if r["phase"] == "between-games" and not r["carried"]]
    carried_end = 0
    for i in range(1, len(rows)):
        if rows[i]["t"] - rows[i - 1]["t"] > 0.5:
            carried_end = i
    after = rows[carried_end:]
    home = (5.25 if after[0]["xy"][0] > 0 else -5.25, -3.0)
    worst = max(((r["xy"][0] - home[0]) ** 2 + (r["xy"][1] - home[1]) ** 2) ** 0.5 for r in after)
    print(path, len(after), "rows, max from home %.4f m, final %.4f %.4f" % (
        worst, after[-1]["xy"][0], after[-1]["xy"][1]))
