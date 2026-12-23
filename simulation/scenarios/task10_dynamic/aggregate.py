"""Pool unique timestamped position errors and reception ages across runs."""
import json

from score import DATA_DIR, Score, LABELS, metric

patterns = dict(crossing='crossing-[123].json',
                occlusion='occlusion-alt[123].json', reentry='reentry-[123].json')
combined={}
for scene,pattern in patterns.items():
    reports=[]
    for path in sorted(DATA_DIR.glob(pattern)):
        run=json.loads(path.read_text())
        if run['complete']:
            a=Score(run)
            reports.append([a.identity(label)[1] for label in LABELS])
    result={}
    for index,n in enumerate(LABELS):
        all_rows=[r for run in reports for r in run[index]]
        delays=[r['receipt']-r['t'] for r in all_rows if r['receipt']>=r['t']]
        result[n]=dict(
            position_m=metric([r['error'] for r in all_rows]),
            delay_ms=metric(delays,1000),
            switches=sum(sum(a['id']!=b['id'] for a,b in zip(run[index],run[index][1:]))
                         for run in reports),
            misses=sum(r['error']>.60 for r in all_rows),
            possible_wrong_owner=sum(r['wrong_owner'] for r in all_rows),
            coasting=sum(r['state']=='COASTING' for r in all_rows),
            fused=sum(r['source']=='fused' for r in all_rows))
    combined[scene]=dict(completed_runs=len(reports),results=result)
print(json.dumps(combined,indent=2))
