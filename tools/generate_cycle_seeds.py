"""Create 8817 SIM Choreo seeds from rest-to-rest quintic segments."""
from pathlib import Path
import copy
import json
import math

root = Path('src/main/deploy/choreo/8817')

def numeric(obj):
    if isinstance(obj, dict):
        if 'exp' in obj:
            return obj['val']
        return {k: numeric(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [numeric(v) for v in obj]
    return obj

def profile(name, points, cues, vmax):
    doc = json.loads((root/'AutoFirstDrive.traj').read_text())
    doc['name'] = name
    params = doc['params']
    template = params['waypoints'][0]
    params['waypoints'] = []
    params['constraints'] = [
        dict(enabled=True, data=dict(type='StopPoint', props={}), **{'from': i, 'to': None})
        for i in range(len(points))]
    for kind, value, unit in [('MaxVelocity', vmax, 'm/s'), ('MaxAcceleration', 5, 'm/s^2')]:
        params['constraints'].append({'from':'first', 'to':'last', 'enabled':True,
            'data':{'type':kind, 'props':{'max':dict(exp=f'{value} {unit}', val=value)}}})
    sample_dt = .04
    params['targetDt'] = dict(exp='0.04 s', val=sample_dt)
    data = doc['trajectory']
    data.update(samples=[], waypoints=[], splits=[0], config=numeric(json.loads((root/'8817.chor').read_text())['config']))
    tick = 0
    for i,(x,y,h,n) in enumerate(points):
        w = copy.deepcopy(template)
        for k,v in [('x',x), ('y',y), ('heading',h)]:
            w[k] = dict(exp=str(v)+(' deg' if k=='heading' else ' m'),val=math.radians(v) if k=='heading' else v)
        w.update(intervals=n or 10, split=False, fixHeading=True, fixTranslation=True)
        params['waypoints'].append(w)
        data['waypoints'].append(round(tick*sample_dt,4))
        if not n:
            break
        nx,ny,nh,_ = points[i+1]
        for j in range(n+int(i==len(points)-2)):
            u = j/n
            duration = n*sample_dt
            sample = dict(t=round((tick+j)*sample_dt,4),fx=[0]*4,fy=[0]*4)
            for start,end,keys in [(x,nx,('x','vx','ax')), (y,ny,('y','vy','ay')),
                                   (math.radians(h),math.radians(nh),('heading','omega','alpha'))]:
                d = end-start
                values = (start+d*u**3*(10-15*u+6*u*u), d*30*u*u*(1-u)**2/duration,
                          d*60*u*(1-u)*(1-2*u)/duration**2)
                for key,value in zip(keys,values):
                    sample[key] = round(value,9)
            assert math.hypot(sample['vx'],sample['vy']) <= vmax
            assert math.hypot(sample['ax'],sample['ay']) <= 5
            data['samples'].append(sample)
        tick += n
    doc['events'] = [{'name':label, 'from':dict(target=i,targetTimestamp=data['waypoints'][i],
                     offset=dict(exp='0 s', val=0)), 'event':None} for label,i in cues]
    doc['snapshot'] = numeric(params)
    print(name,data['waypoints'])
    (root/(name+'.traj')).write_text(json.dumps(doc,indent=2)+'\n')

profile('CycleDepot', [(3.30,5.96,180,41), (1.105,5.74,180,22), (.955,6.085,180,22),
                       (.795,5.73,180,21), (.655,6.065,180,18), (.64,5.73,180,43), (3.10,5.50,136,0)], [('IntakeOn',0),('IntakeOff',5)], 3)
profile('CycleNeutral', [(3.10,5.50,136,57), (6.69,5.50,0,57), (8.32,5.50,0,65),
                         (3.10,5.50,136,0)], [('IntakeOn',1),('IntakeOff',2)], 4)
