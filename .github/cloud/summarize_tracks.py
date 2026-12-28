"""Tracker coverage and false tracks per match recording. usage: tracks.py <run dir>"""
import json,math,sys,glob,collections
for f in sorted(glob.glob(sys.argv[1]+'/match-*/tracks.jsonl')):
    rows=[json.loads(l) for l in open(f)]
    rows=[r for r in rows if r['t']>=12 and r.get('self') and r['truth']]
    if not rows: print(f.split('/')[-2],'no rows'); continue
    near=collections.Counter(); hit=collections.Counter(); err=[]; n=false=0; where=collections.Counter()
    for r in rows:
        s=r['self']
        for name,p in r['truth'].items():
            if math.dist(p[:2],s[:2])<=8:
                near[name]+=1
                d=min((math.dist(p[:2],k[1:3]) for k in r['tracks'] if k[6]>=3),default=9)
                if d<.6: hit[name]+=1; err.append(d)
        for k in r['tracks']:
            if k[6]<3: continue
            n+=1
            if min(math.dist(p[:2],k[1:3]) for p in r['truth'].values())>=.6: false+=1; where[(round(k[1]),round(k[2]))]+=1
    err.sort()
    print(f.split('/')[-2],'coverage within 8 m',{k:f'{hit[k]/near[k]:.2f}' for k in sorted(near)},'median err %.2f'%(err[len(err)//2] if err else -1),f'false {false}/{n}',where.most_common(3))
