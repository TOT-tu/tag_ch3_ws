from report import *
data=report()
require(len(data)==4,'SLOTS')
for key,r in data.items():
    rec=r['receipt']
    e=RUNS/str(rec['request']['run_id'])/'episode'
    params=read(e/'controller.json')
    require(params['actual']==params['expected'],'PARAM')
    m=r['metrics']
    require(not m['missing_feedback'] and not m['missing_execution'] and not m['stamp_reverse'],'SAMPLES')
    g=m['gid']
    require(g['coverage']==g['attribution']==1 and not g['extra'] and not g['sequence_holes'],'COMMAND')
    if rec['request']['controller']=='M3':
        t=np.loadtxt(e/'cycles.csv',delimiter=',')
        epoch=[]
        for uid,a,b in spans(rows(e/'nav_diagnostic/navigate_status.jsonl')):
            s=t[(t[:,0]>a+.06)&(t[:,0]<b-.06)]
            require(len(s)>0 and (not epoch or s[0,6]>epoch[-1]['last']),'HISTORY')
            epoch.append(dict(uid=uid,first=s[0,6],last=s[-1,6],commands=s[0,4]))
        m.update(epochs=epoch,progress_cycles=len(t),stuck=int(t[:,7].sum()))
    print(key,m['total']['m'],m['total']['s'])
batch.write(base/'derived/verified.json',data)
batch.write(Path('verified.json'),data)
print(pack(base/'derived',base/'derived.zip'))
