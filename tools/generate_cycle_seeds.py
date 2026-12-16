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

def profile(name, points, cues, vmax, velocities=None, offsets=None):
    velocities = velocities or {}
    doc = json.loads((root/'AutoFirstDrive.traj').read_text())
    doc['name'] = name
    params = doc['params']
    template = params['waypoints'][0]
    params['waypoints'] = []
    params['constraints'] = [
        dict(enabled=True, data=dict(type='StopPoint', props={}), **{'from': i, 'to': None})
        for i in range(len(points)) if i not in velocities]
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
            for axis,(start,end,keys) in enumerate([(x,nx,('x','vx','ax')), (y,ny,('y','vy','ay')),
                                   (math.radians(h),math.radians(nh),('heading','omega','alpha'))]):
                # Quintic Hermite, zero endpoint accelerations. Carry speed through the trench.
                a = velocities.get(i, (0,0,0))[axis] * duration
                b = velocities.get(i+1, (0,0,0))[axis] * duration
                d = end-start
                c3, c4, c5 = 10*d-6*a-4*b, -15*d+8*a+7*b, 6*d-3*a-3*b
                values = (start+a*u+c3*u**3+c4*u**4+c5*u**5,
                          (a+3*c3*u**2+4*c4*u**3+5*c5*u**4)/duration,
                          (6*c3*u+12*c4*u**2+20*c5*u**3)/duration**2)
                for key,value in zip(keys,values):
                    sample[key] = round(value,9)
            assert math.hypot(sample['vx'],sample['vy']) <= vmax
            assert math.hypot(sample['ax'],sample['ay']) <= 5, (name,i,sample)
            data['samples'].append(sample)
        tick += n
    doc['events'] = [{'name':label, 'from':dict(target=i,targetTimestamp=data['waypoints'][i],
                     offset=dict(exp='0 s', val=0)), 'event':None} for label,i in cues]
    for event in doc['events']:
        if event['name'] in (offsets or {}):
            seconds = offsets[event['name']]
            event['from']['offset'] = dict(exp=f'{seconds} s', val=seconds)
    doc['snapshot'] = numeric(params)
    print(name,data['waypoints'])
    (root/(name+'.traj')).write_text(json.dumps(doc,indent=2)+'\n')

if __name__ == '__main__':
    import sys
    if sys.argv[1:] == ['--trench']:
        # Blue coordinates. Return facing away from the hub for the rear drum.
        score = (3.10, 5.50, 136)
        profile('TrenchFirst', [(3.48,7.30,0,32), (5.50,7.30,0,35),
                (7.04,5.82,-32,49), (8.12,4.66,-36,61), (*score,0)],
                [('IntakeOn',1),('IntakeOff',3)], 4.2, {1:(2.35,0,0), 2:(.62,-.54,0)}, {'IntakeOff':.40})
        profile('TrenchSecond', [(*score,38), (3.48,7.30,0,26), (5.50,7.30,0,34),
                (7.08,6.08,-10,54), (8.51,5.65,14,63), (*score,0)],
                [('IntakeOn',2),('IntakeOff',4)], 4.3, {1:(1.0,0,0), 2:(2.35,0,0), 3:(.72,-.23,0)}, {'IntakeOff':.40})
    elif len(sys.argv) == 1:
        profile('CycleDepot', [(3.30,5.96,180,41), (1.105,5.74,180,22), (.955,6.085,180,22),
                               (.795,5.73,180,21), (.655,6.065,180,18), (.64,5.73,180,43), (3.10,5.50,136,0)], [('IntakeOn',0),('IntakeOff',5)], 3)
        profile('CycleNeutral', [(3.10,5.50,136,57), (6.79,5.50,-20,78), (8.35,4.69,-18,65),
                                 (3.10,5.50,136,0)], [('IntakeOn',1),('IntakeOff',2)], 4, offsets={'IntakeOn':-.28, 'IntakeOff':.40})
    else:
        raise SystemExit('usage: generate_cycle_seeds.py [--trench]')
