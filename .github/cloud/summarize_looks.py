"""Detection times with looks off and on. usage: summarize_looks.py <dir of looks-*/>"""
import json,glob,statistics as st,sys
A={}
for f in sorted(glob.glob(sys.argv[1]+'/looks-*/looks.jsonl')):
    R=[json.loads(l) for l in open(f)]; print(f.split('/')[-2],len(R),'rtf %.2f-%.2f'%(min(r['rtf'] for r in R),max(r['rtf'] for r in R)),'max yaw offset at start %.2f'%max(abs(r['idle_yaw_offset']) for r in R))
    for r in R: A.setdefault((r['looks'],round(r['bearing_deg'])),[]).append(r)
B=sorted({b for _,b in A})
for b in B:
    for l in ('false','true'):
        q=A.get((l,b),[]); print(b,'on ' if l=='true' else 'off','range',q and q[0]['range_m'],'det',[None if r['first_detection_s'] is None else round(r['first_detection_s'],1) for r in q],'state',[None if r['first_state_s'] is None else round(r['first_state_s'],1) for r in q],'tracks',[len(r['tracks'] or []) for r in q])
for l in ('false','true'):
    q=[r for (x,_),v in A.items() if x==l for r in v]; d=[20 if r['first_detection_s'] is None else r['first_detection_s'] for r in q]
    print('looks',l,'n',len(q),'found',sum(r['first_detection_s'] is not None for r in q),'median(20 s cap) %.1f mean %.1f'%(st.median(d),st.mean(d)))
