import re,json,numpy as np
from pathlib import Path
for p in sorted(Path('drive').glob('CH3*')):
 a=np.loadtxt(p/'cycles.csv',delimiter=',')
 resets=a[1:,0][np.diff(a[:,4])<0]
 commands=[json.loads(l) for l in open(p/'command_source.log') if l.startswith('{')]
 sim=np.array([x['sim_ns']*1e-9 for x in commands])
 wall=np.array([x['source_timestamp']*1e-9 for x in commands])
 paths=np.array([float(x) for x in re.findall(r'\[([0-9]+\.\d+)\] \[controller_server\]: Passing new path', (p/'benchmark.log').read_text())])
 delta=np.abs(np.interp(paths,wall,sim)[:,None]-resets)
 print(p.name,'path/reset pairs within 150ms',sum(delta.min(1)<=.15),len(paths),'median dt',np.median(delta.min(1)),'max',delta.min(1).max())
 print('steps',len(a),'longest step',np.diff(a[:,0]).max(),'flags',json.load(open(p/'cleanup.json'))['failed'])
 if 'T6' in p.name:
  print('example',a[145:151])
 if 'T3' in p.name:
  tf=[json.loads(l) for l in open(p/'tf.jsonl')]
  print('door at',[(v['sim_ns']/1e9,v['map_base']) for v in tf if abs(v['map_base'][1]-2)<=.06])
