"""Offline-only Task10 scoring from Gazebo truth and the recorded ROS stream."""
import itertools
import json
import math
import os
from pathlib import Path
import sys

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

DATA_DIR = Path(os.environ.get("TASK10_DATA_DIR", Path.home()/"Documents/Codex/task10")).expanduser()
LABELS = ('R3','R4')
GATE = .60
BOARD_CENTER_Z = .32


def transform_chain(station, target):
    poses = {'world': (Rotation.identity(), np.zeros(3))}
    for parent, child, coordinates in station['tf']:
        r, t = poses[parent]
        poses[child] = r*Rotation.from_euler('xyz',coordinates[3:]), t+r.apply(coordinates[:3])
    return poses[target]


def metric(values, scale=1):
    a = np.asarray(values)*scale
    if len(a)==0:
        return {'n':0}
    return dict(n=len(a), rmse=float(np.sqrt(np.mean(a*a))), maximum=float(np.max(a)),
                p50=float(np.percentile(a,50)), p95=float(np.percentile(a,95)))


class Score:
    def __init__(self, run):
        self.run = run
        self.start = run['start']
        self.truth = {n:np.asarray(sorted(run['truth'][n])) for n in LABELS}
        station = json.loads((DATA_DIR/'station.json').read_text())
        self.optical = transform_chain(station, 'camera_optical_frame')
        self.lidar = transform_chain(station, 'lidar_link')
        self.k = np.asarray(station['K_opencv'])
        self.d = np.asarray(station['D_plumb_bob'])
        self.h,self.w = station['image_size_hw']
        layout = json.loads((DATA_DIR/'layout.json').read_text())
        pose = list(map(float,layout['world_from_field']['pose_world'].split()))
        self.field_r = Rotation.from_euler('xyz',pose[3:]).inv()
        self.field_t = np.asarray(pose[:3])

    def world(self, name, t):
        truth = self.truth[name]
        t = np.clip(t, truth[0,0], truth[-1,0])
        return np.array([np.interp(t, truth[:,0],truth[:,k]) for k in (1,2,3)])

    def field(self, name, t):
        return self.field_r.apply(self.world(name,t)-self.field_t)[:2]

    def fovs(self, name, time):
        w = self.world(name,time)
        w[2] = BOARD_CENTER_Z
        r,t = self.optical
        optical = r.inv().apply(w-t)
        u,v = cv2.projectPoints(optical[None,:], np.zeros(3), np.zeros(3), self.k,self.d)[0][0,0]
        r,t = self.lidar
        v_l = r.inv().apply(w-t)
        angle = math.atan2(math.hypot(v_l[1],v_l[2]),v_l[0])
        return (optical[2]>0 and 0<=u<self.w and 0<=v<self.h,
                angle<= math.radians(35.2))

    def shadow(self, name, time):
        if self.run['scene']!='occlusion':
            return False
        w = self.world(name,time)
        _,origin = self.lidar
        panel_x, center, half_width = self.run.get('panel',[8.72,4.06,.285])
        y=origin[1]+(w[1]-origin[1])*(panel_x-origin[0])/(w[0]-origin[0])
        return abs(y-center)<=half_width

    def window(self, time):
        return self.start+2<=time<self.start+12.9 and all(
            truth[0,0]<=time<=truth[-1,0] for truth in self.truth.values())

    def identity(self, name):
        output=[]
        visible_ticks=0
        visible_matched=0
        missed_identity=0
        seen=set()
        for row in self.run['selected']:
            if row['frame'] != 'field' or not self.window(row['t']):
                continue
            visible = all(self.fovs(name,row['t'])) and not self.shadow(name,row['t'])
            visible_ticks += visible
            items=[i for i in row['items'] if i['valid'] and i['label']==name]
            good = any(math.dist((i['x'], i['y']),self.field(name,i['t']))<=GATE for i in items)
            visible_matched += visible and good
            missed_identity += bool(visible and not items)
            for i in items:
                key=(name,i['t'])
                if key in seen or not self.window(i['t']):
                    continue
                seen.add(key)
                error=math.dist((i['x'],i['y']),self.field(name,i['t']))
                other=next(n for n in LABELS if n!=name)
                other_error=math.dist((i['x'],i['y']),self.field(other,i['t']))
                output.append(dict(**i,receipt=row['rx'],error=error,
                                   wrong_owner=other_error<=GATE and other_error+0.1<error))
        ids=[o['id'] for o in output]
        delay=[o['receipt']-o['t'] for o in output]
        camera=[row for row in self.run['camera'] if self.window(row['t'])
                and self.fovs(name,row['t'])[0] and not self.shadow(name,row['t'])]
        return dict(
            visible_camera_frames=len(camera), camera_detections=sum(name in row['labels'] for row in camera),
            visible_selected_ticks=visible_ticks, selected_matched_ticks=visible_matched,
            selected_ticks_missing_identity=missed_identity, unique_outputs=len(output),
            position_m=metric([o['error'] for o in output]),
            within_gate=sum(o['error']<=GATE for o in output),
            identity_switches=sum(a!=b for a,b in zip(ids,ids[1:])), ids=sorted(set(ids)),
            possible_wrong_owner=sum(o['wrong_owner'] for o in output),
            simulated_delay_ms=metric([t for t in delay if t>=0],1000),
            excluded_negative_delays=sum(t<0 for t in delay),
            fused_count=sum(o['source']=='fused' for o in output),
            predicted_count=sum(o['state']=='COASTING' for o in output)),output

    def radar(self):
        matched={label:[] for label in LABELS}
        evaluated=0
        for row in self.run['tracks']:
            t=row['t']
            if not self.window(t):
                continue
            evaluated+=1
            options=[]
            valid=[x for x in row['items'] if x['state'] not in ('LOST','TENTATIVE')]
            for name in LABELS:
                gt=self.field(name,t)
                options.append([(None,0.0)]+[(x,error) for x in valid
                    if (error:=math.dist((x['x'],x['y']),gt))<=GATE])
            pair=min((choice for choice in itertools.product(*options)
                      if not all(x[0] for x in choice) or choice[0][0]['id']!=choice[1][0]['id']),
                      key=lambda p:(sum(x[0] is None for x in p),sum(x[1] for x in p)))
            for name,(item,error) in zip(LABELS,pair):
                if item:
                    matched[name].append(dict(t=t,error=error,**item))
        report={}
        for name,rows in matched.items():
            ids=[r['id'] for r in rows]
            report[name]=dict(evaluated=evaluated, matches=len(rows),ids=sorted(set(ids)),
                              switches=sum(a!=b for a,b in zip(ids,ids[1:])),
                              measurement_updates=sum(r['misses']==0 for r in rows),
                              position_m=metric([r['error'] for r in rows]))
        return report,matched

    def recovery(self, radar, selected):
        scene=self.run['scene']
        if scene=='crossing':
            sweep=[t for t in self.truth['R3'][:,0] if self.window(t)]
            return dict(min_separation_m=min(math.dist(self.field('R3',t),self.field('R4',t)) for t in sweep))
        sweep=[t for t in self.truth['R3'][:,0] if self.window(t)]
        def hidden(t):
            return self.shadow('R3',t) if scene=='occlusion' else not all(self.fovs('R3',t))
        span=[t for t in sweep if hidden(t)]
        if not span:
            return {'event_observed':False}
        clear=next((t for t in sweep if t>span[-1] and not hidden(t)), None)
        if clear is None:
            return {'event_observed':True,'reentry_observed':False}
        out=dict(event_observed=True,geometric_hidden_s=float(clear-span[0]),
                 exit_relative_s=float(clear-self.start))
        post_camera = [row for row in self.run['camera'] if row['t']>=clear]
        found = [row['t']-clear for row in post_camera if 'R3' in row['labels']]
        out['camera_r3_post_exit'] = sum('R3' in row['labels'] for row in post_camera)
        out['camera_frames_post_exit'] = len(post_camera)
        out['first_camera_detection_s'] = min(found,default=None)
        if scene == 'reentry':
            outside_both = [t for t in sweep if not any(self.fovs('R3',t))]
            out['outside_both_fovs_s'] = float(outside_both[-1]-outside_both[0]) if outside_both else 0.0
        for channel, rows, eligible in (
                ('radar',radar,lambda r:r['misses']==0),
                ('selected',selected,lambda r:r['error']<=GATE and not r['wrong_owner'] and
                 r['identity_t']>=clear)):
            previous=[r for r in rows if r['t']<span[0] and
                      (r.get('error',0)<=GATE)]
            after=[r for r in rows if r['t']>=clear and eligible(r)]
            b=previous[-1] if previous else None
            a=after[0] if after else None
            result=dict(before_id=b['id'] if b else None, after_id=a['id'] if a else None,
                        same_id=(a['id']==b['id']) if a is not None and b is not None else None,
                        fresh_sensor_recovery_s=float(a['t']-clear) if a else None)
            if channel=='selected':
                result['received_recovery_s']=float(a['receipt']-clear) if a else None
            out[channel]=result
        return out

def summarize(path):
    data=json.loads(path.read_text())
    if not data.get('complete'):
        return {'file':path.name,'complete':False}
    a=Score(data)
    identities={}
    details={}
    for name in LABELS:
        identities[name],details[name]=a.identity(name)
    radar,matched=a.radar()
    return dict(file=path.name,complete=True,scene=data['scene'],selected=identities,
                radar=radar,recovery=a.recovery(matched['R3'],details['R3']))

def main():
    files=[Path(arg) for arg in sys.argv[1:]] or sorted([*DATA_DIR.glob('*-[123].json'), *DATA_DIR.glob('occlusion-alt[123].json')])
    print(json.dumps([summarize(p) for p in files],indent=2))

if __name__=='__main__':
    main()
