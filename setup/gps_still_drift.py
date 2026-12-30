#!/usr/bin/env python3
"""Measure how far the FCU position drifts while the drone stands still.

Usage (needs rosbag, so run inside the ROS container):
    python3 setup/gps_still_drift.py setup/flight_runs/fcu_odom_mapping_*.bag

A window counts as standing still when, over the whole window, yaw changes
< 1 deg, roll and pitch < 0.7 deg and height < 0.5 m (/mavros/local_position/odom).
For 10, 30 and 60 s windows (one every 5 s, so they overlap) it prints one JSON
line per bag: horizontal displacement of the odometry and of the raw GPS fix,
satellite count and the GPS-reported horizontal accuracy. Report:
docs/reports/flight/GPS_DRIFT_ANALYSIS_20261229.md
"""
import json
import math
import sys

import numpy as np
import rosbag


def eul(q):
    r=math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y))
    p=math.asin(max(-1,min(1,2*(q.w*q.y-q.z*q.x))))
    y=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    return [math.degrees(v) for v in (r,p,y)]
out={}
for path in sys.argv[1:]:
    b=rosbag.Bag(path); t0=b.get_start_time()
    od=[];fx=[];sat=[];st=[]
    for top,m,t in b.read_messages(topics=['/mavros/local_position/odom','/mavros/global_position/raw/fix','/mavros/global_position/raw/satellites','/mavros/state']):
        if top.endswith('odom'):
            p=m.pose.pose.position; od.append([t.to_sec()-t0,p.x,p.y,p.z]+eul(m.pose.pose.orientation))
        elif top.endswith('fix'):
            fx.append([t.to_sec()-t0,m.latitude,m.longitude,m.status.status,math.sqrt(max(m.position_covariance[0],0))])
        elif top.endswith('satellites'): sat.append(m.data)
        else: st.append([t.to_sec()-t0,int(m.armed)])
    od=np.array(od); fx=np.array(fx)
    if len(od)<10 or len(fx)<10:
        print(path.split('/')[-1],'SKIP odom=%d fix=%d'%(len(od),len(fx)),flush=True); continue
    # raw fix to local metres
    lat0=fx[0,1]; R=6371000
    fxy=np.c_[fx[:,0],np.radians(fx[:,2]-fx[0,2])*R*math.cos(math.radians(lat0)),np.radians(fx[:,1]-lat0)*R]
    t=od[:,0]; res={'dur':float(t[-1]),'sats':[int(np.min(sat)),float(np.median(sat))] if sat else None,
        'eph_med':float(np.median(fx[:,4])),'fixstat':sorted(set(int(s) for s in fx[:,3])),
        'armed_s':0.0,'still':{}}
    st=np.array(st) if st else np.zeros((0,2))
    for W in (10,30,60):
        d=[];draw=[];starts=[]
        s=t[0]
        while s+W<=t[-1]:
            i0,i1=np.searchsorted(t,[s,s+W])
            seg=od[i0:i1]
            if len(seg)>W*5:
                yr=np.ptp(np.unwrap(np.radians(seg[:,6])));
                if math.degrees(yr)<1.0 and np.ptp(seg[:,4])<0.7 and np.ptp(seg[:,5])<0.7 and np.ptp(seg[:,3])<0.5:
                    d.append(float(np.hypot(seg[-1,1]-seg[0,1],seg[-1,2]-seg[0,2]))); starts.append(float(s))
                    j0,j1=np.searchsorted(fxy[:,0],[s,s+W]); g=fxy[j0:j1]
                    if len(g)>2: draw.append(float(np.hypot(g[-1,1]-g[0,1],g[-1,2]-g[0,2])))
            s+=5
        res['still'][W]={'n':len(d),'med':float(np.median(d)) if d else None,'p90':float(np.percentile(d,90)) if d else None,'max':float(max(d)) if d else None,
                          'raw_med':float(np.median(draw)) if draw else None,'raw_max':float(max(draw)) if draw else None,'span':[min(starts),max(starts)] if starts else None}
    out[path.split('/')[-1]]=res
    print(path.split('/')[-1], json.dumps(res), flush=True)
