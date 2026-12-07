from collections import Counter,defaultdict
import hashlib,json,math,sys
from pathlib import Path
from pymavlink import DFReader

for name in sys.argv[1:]:
    path=Path(name)
    log=DFReader.DFReader_binary(str(path))
    count=Counter()
    params={}
    messages=[]
    src=defaultdict(Counter)
    core=defaultdict(Counter)
    maxima=defaultdict(dict)
    visibility=defaultdict(Counter)
    for msg in iter(log.recv_msg,None):
        kind=msg.get_type()
        count[kind]+=1
        if kind=='PARM' and str(msg.Name).startswith(('EK3_SRC','VISO','GPS_TYPE','AHRS_EKF_TYPE','GPS1_TYPE')):
            params[str(msg.Name)]=msg.Value
        elif kind=='MSG':
            messages.append({'TimeUS':msg.TimeUS,'Message':msg.Message})
        elif kind in ('VISP','VISV'):
            visibility[kind][str(getattr(msg,'Ign',None))]+=1
            t=getattr(msg,'TimeUS',None)
            if t is not None:
                maxima[kind]['last_us']=t
        elif kind in ('XKF1','XKF3','XKF4','XKFS','XKV1'):
            key=f'{kind}:{getattr(msg,"C",None)}'
            core[key]['samples']+=1
            for field in {'XKF3':('IPN','IPE','IVN','IVE'), 'XKF4':('SV','SP','SH'), 'XKV1':('V04','V05','V07','V08')}.get(kind,()):
                value=getattr(msg,field,None)
                if isinstance(value,(int,float)) and math.isfinite(value):
                    maxima[key][field]=max(abs(value),maxima[key].get(field,0))
            for field in {'XKF4':('FS','TS','SS','PI'),'XKFS':('SS',)}.get(kind,()):
                src[f'{key}:{field}'][str(getattr(msg,field,None))]+=1
    print(json.dumps(dict(path=str(path),bytes=path.stat().st_size,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),counts=count,params=params,messages=messages,core=core,field_counts=src,maxima=maxima,vis_ignored=visibility)),flush=True)
