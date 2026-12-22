"""Prepare the Step 1 causal grid for roll_replay. EPS-to-road is provisional."""
import argparse
import math
from pathlib import Path

import numpy as np
import pandas as pd
import yaml


def header(config):
    return [config['MASS'],config['GRAVITY'],config['MODEL_H'],config['MODEL_I_XX'],
            config['MODEL_L_F'],config['MODEL_L_R'],config['MODEL_C_ALPHA_F'],
            config.get('MODEL_C_ALPHA_R',config['MODEL_C_ALPHA_F']),0.3,
            config['SAFETY_MAX_SPEED_MPS'],math.radians(config['SAFETY_MAX_ROLL_DEG']),config['MAX_STEER']]


def inputs(g, radius, direct_eps=True):
    d = pd.DataFrame(dict(theta=-np.deg2rad(g.imu_roll), p=-g.imu_gyro_x,
                          vx=g.rear_data*(math.tau/60)*radius, r=g.imu_gyro_z,
                          delta=np.deg2rad(g.eps_eps_actual_angle),
                          previous=np.deg2rad(g.cmd_eps_motor_target_angle),
                          ref=g.state_theta_cmd))
    available = (g.imu_fresh20 & g.eps_fresh20 & g.rear_fresh20 & g.state_fresh20 & g.cmd_fresh20
                 & g.cmd_rear_motor_enable.eq(1) & g.cmd_rw_motor_enable.eq(0)
                 & g.cmd_eps_motor_enable.eq(1) & g.eps_eps_enable.eq(1)
                 & np.isfinite(d).all(axis=1))
    # The bag grid can repeat the same EPS frame. A valid rate needs two distinct source stamps.
    stamp = g.eps_stamp_ns.to_numpy(dtype=np.int64)
    ready = False
    last = -1
    flags = []
    for use, t in zip(available, stamp):
        if not use:
            ready, last = False, -1
        elif t != last:
            ready = last >= 0 and 0 < t-last <= 20000000
            last = t
        flags.append(ready)
    return d.assign(available=available,ready=flags)


def write_stream(d, params, stream):
    print(*params,file=stream)
    for i,row in enumerate(d.itertuples()):
        if row.available:
            extra = (row.query_ns,row.imu_ns) if "imu_ns" in d else ()
            print(i,1,row.theta,row.p,row.vx,row.r,row.delta,row.previous,int(row.ready),
                  *([row.ref,0.0]*16), *extra, file=stream)
        else:
            print(i,0,file=stream)


if __name__=='__main__':
    import sys
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('grid',type=Path)
    parser.add_argument('vehicle_yaml',type=Path)
    parser.add_argument('--direct-eps',action='store_true',help='accepted for compatibility; EPS is always direct')
    parser.add_argument('--tcn',action='store_true',help='include source timing for the zero-vy TCN')
    args=parser.parse_args()
    cfg=yaml.safe_load(args.vehicle_yaml.read_text())
    grid=pd.read_csv(args.grid)
    data=inputs(grid,cfg['WHEEL_RADIUS']).assign(ref=cfg['TARGET_THETA'])
    if args.tcn:
        data=data.assign(query_ns=grid.query_ns,imu_ns=grid.imu_stamp_ns)
    write_stream(data,header(cfg),sys.stdout)
