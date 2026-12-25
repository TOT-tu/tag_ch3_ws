from pilot import *
from hashlib import sha256
import zipfile

def report():
    dest=base/'derived'
    dest.mkdir(exist_ok=True)
    results={}
    for p in sorted(RUNS.glob('*/receipt.json')):
        rec=read(p)
        if rec['state']!='RECORDED':continue
        label=rec['request']['episode_id']
        info,align=analyze(p.parent)
        folder=dest/label
        folder.mkdir(exist_ok=True)
        for name,data in [('alignment',align),('metrics',info)]:
            (folder/(name+'.json')).write_text(json.dumps(data,allow_nan=False,indent=2))
        results[label]=dict(metrics=info,receipt=rec)
    (dest/'report.json').write_text(json.dumps(results,indent=2,allow_nan=False))
    return results

if __name__=='__main__':
    for k,r in report().items():
        rec=r['receipt']
        print(k,rec['endpoint'],rec['roi'],rec['return_attempts'],rec['wall_s'],rec['registration']['status'])
        print(r['metrics'])
