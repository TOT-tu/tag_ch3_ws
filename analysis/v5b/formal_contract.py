import csv
import json
from pathlib import Path

D = Path(__file__).resolve().parent
DOC = D.parents[1]/'docs/chapter2'
IMAGE = 'sha256:8a4fb7bc31bc7ea81893e34e5d979acd02bf8f220ed95f17c56500242c2a1e59'


def read(path):
    return json.loads(path.read_bytes())


def require(condition, reason):
    if not condition:
        raise ValueError(reason)



CONFIG = read(D/'methods.json')
METHODS = CONFIG['methods']


def limits(r):
    return CONFIG['scenes'][r['scene']]


def request(i,k=1):
    require(1<=i<=72 and 1<=k<=3,'BOUNDS')
    b,pos=divmod(i-1,4)
    scene,local=divmod(b,9)
    rep,start=divmod(local,3)
    seq=('1243','2314','3421','4132')[(local+scene*2)%4]
    g=int(seq[pos])
    slot=352000+i
    return dict(block=f'{"BC"[scene]}{start}-R{rep+1}',scene=('bookstore','corridor')[scene],
        start='SC'[scene]+str(start),order=str(pos+1),seed=20265501+b,
        method='O12' if g<=2 else 'JDA',controller='M0' if g%2 else 'M3',
        group='G'+str(g),status='CH3_V5B_FORMAL',slot=slot,run_id=slot+100*(k-1),
        episode_id=f'CH3_V5B_G{g}_{slot}'+(f'_P{k}' if k>1 else ''))

def plan():
    return [request(i) for i in range(1,73)]

def retry(r):
    return request(r['slot']-352000,2+(r['run_id']-r['slot'])//100)

def validate_request(r):
    require(r==request(r['slot']-352000,1+(r['run_id']-r['slot'])//100),'NOT_AUTHORIZED')
    cfg=read(D.parent/'e2/config'/f"{r['scene']}_multistart_starts.json")
    require(cfg['benchmark_image_id']==IMAGE and r['start'] in cfg['starts'],'IMAGE_OR_START')
    return cfg
