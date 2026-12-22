#!/usr/bin/env python3
"""Independent nonlinear-equilibrium / finite-difference Euler MPC reference.

Never starts ROS or sends commands. The old reduced-MIMO comparison is archived
with the earlier experiment; it is not an oracle for the new reference model.
"""
import argparse
import json
import subprocess
from pathlib import Path

import numpy as np
from scipy.optimize import brentq


def run(driver, rows):
    text = '\n'.join(' '.join(map(str, row)) for row in rows) + '\n'
    result = subprocess.run([driver, '--stream'], input=text, text=True,
                            capture_output=True, check=True)
    data = np.loadtxt(result.stdout.splitlines(), ndmin=2)
    assert len(data) == len(rows) and np.all(data[:, 0] == 1)
    return data


def nonlinear_reference(row):
    _, theta, p, ref, dt, n, m, qt, qp, r_weight, _, limit, u, vy, yaw = row
    n, m = int(n), int(m)
    mass, height, inertia, cf, cr, lf, lr = 151., .3467, 18.5, -3151., -3151., .6985, .66403

    def acceleration(angle, steer):
        if vy == 0 and yaw == 0:
            alpha_f, alpha_r = steer, 0.
        else:
            assert u > 0
            alpha_f = steer - (vy + lf*yaw)/u
            alpha_r = -(vy - lr*yaw)/u
        return height/inertia*(mass*9.81*angle + cf*alpha_f*np.cos(steer) + cr*alpha_r)

    # All random cases use the normal +/-40deg monotone branch. C++ separately
    # tests wider mechanical bounds / turning points and infeasible references.
    steer_ref = brentq(lambda d: acceleration(ref, d), -limit, limit, xtol=1e-14)
    center = np.array([ref, 0.])

    def euler_step(x, steer):
        return x + dt*np.array([x[1], acceleration(x[0], steer)])

    # Numerical derivatives of the NONLINEAR Euler map; no C++ Jacobian formula.
    eps = 2e-6
    ad = np.column_stack([(euler_step(center + eps*basis, steer_ref) -
                           euler_step(center - eps*basis, steer_ref))/(2*eps)
                          for basis in np.eye(2)])
    bd = (euler_step(center, steer_ref+eps)-euler_step(center, steer_ref-eps))/(2*eps)

    def rollout(x, decisions):
        states = []
        for k in range(n):
            x = ad @ x + bd*decisions[min(k, m-1)]
            states.extend(x)
        return np.array(states)

    free = rollout(np.array([theta-ref, p]), np.zeros(m))
    gamma = np.column_stack([rollout(np.zeros(2), v) for v in np.eye(m)])
    q = np.tile([qt, qp], n)
    h = gamma.T @ (q[:, None]*gamma) + (r_weight+1e-6)*np.eye(m)
    f = gamma.T @ (q*free)
    return steer_ref + np.linalg.solve(h, -f)[0], steer_ref


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('driver')
    parser.add_argument('--bag')
    parser.add_argument('--q-p', type=float, default=12000.)
    parser.add_argument('--r', type=float, default=5000.)
    parser.add_argument('--reference', type=float, default=-.0174)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    rng = np.random.default_rng(69)
    max_error = 0.
    max_equilibrium_error = 0.
    for n, m in [(1, 1), (9, 1), (9, 9), (15, 4), (20, 7)]:
        for dt in [.005, .01, .019]:
            # Vary known motion each sample to exercise changing equilibria.
            rows = [[int(k == 0), rng.normal(0, .03), rng.normal(0, .15), -.0174,
                     dt, n, m, 500000., args.q_p, args.r, .5, .698132,
                     1.+rng.random(), rng.normal(0, .015), rng.normal(0, .02)]
                    for k in range(6)]
            result = run(args.driver, rows)
            filtered = 0.
            for k, row in enumerate(rows):
                raw, equilibrium = nonlinear_reference(row)
                clipped = np.clip(raw, -row[11], row[11])
                filtered = clipped if k == 0 else row[10]*clipped + (1-row[10])*filtered
                max_error = max(max_error, abs(raw-result[k, 2]), abs(filtered-result[k, 1]))
                max_equilibrium_error = max(max_equilibrium_error, abs(equilibrium-result[k, 7]))
            assert np.max(np.abs(result[:, 2]-result[:, 7]-result[:, 4:6].sum(axis=1))) < 1e-10
    assert max_error < 1e-7, max_error
    assert max_equilibrium_error < 1e-10, max_equilibrium_error

    # At vy=r=0 the ratios cancel algebraically: u=0 must be well-defined and
    # steering must not change when only the longitudinal measurement changes.
    zeros = [[int(k == 0), .01*np.sin(k), .02*np.cos(k), -.0174, .01,
              15, 4, 500000., args.q_p, args.r, .5, .698132, 0., 0., 0.] for k in range(30)]
    base = run(args.driver, zeros)
    for speed in [.3, 2.]:
        changed = [row[:12] + [speed, 0., 0.] for row in zeros]
        alternative = run(args.driver, changed)
        assert np.array_equal(base[:, :6], alternative[:, :6])
        assert np.array_equal(base[:, 7], alternative[:, 7])
    summary = {'weights': {'Q_THETA': 500000., 'Q_P': args.q_p, 'R': args.r},
               'nonlinear_euler_reference_cases': 90, 'zero_lateral_speed_independence_checks': 60,
               'max_reference_error_rad': max_error, 'max_equilibrium_error_rad': max_equilibrium_error}
    if args.bag:
        assert args.out is not None
        args.out.mkdir(parents=True, exist_ok=True)
        samples = np.loadtxt(args.bag)
        assert samples.shape[1] == 14
        dt = np.r_[.01, np.diff(samples[:, 0])]
        assert np.all((dt > 0) & (dt <= .1))
        summary['bag'] = {}
        for label, p in [('baseline_minus_gx', -samples[:, 7]),
                         ('diagnostic_minus_gy', -samples[:, 8])]:
            rows = [[int(k == 0), s[1], p[k], args.reference, dt[k],
                     15, 4, 500000., args.q_p, args.r, .5, .698132, s[3], 0., 0.]
                    for k, s in enumerate(samples)]
            data = run(args.driver, rows)
            out = np.column_stack((samples[:, 0], samples[:, 1], p,
                                   samples[:, 11], data[:, 1:]))
            np.savetxt(args.out / (label+'.csv'), out, delimiter=',', comments='',
                       header='t,theta_rad,p_rad_s,recorded_command_deg,command_rad,'
                              'raw_rad,clipped_rad,theta_part_rad,p_part_rad,core_us,delta_reference_rad')
            i = int(np.argmin(abs(samples[:, 0]-5.379466)))
            summary['bag'][label] = {
                'reference_rad': args.reference,
                'frames': len(samples), 'max_abs_command_deg': np.rad2deg(abs(data[:, 1])).max(),
                'raw_over_limit_frames': int(np.sum(abs(data[:, 2]) > .698132)),
                'sample_t': samples[i, 0], 'sample_theta_deg': np.rad2deg(samples[i, 1]),
                'sample_command_deg': np.rad2deg(data[i, 1]),
                'sample_delta_reference_deg': np.rad2deg(data[i, 7]),
                'core_us_p50_p99_max': np.percentile(data[:, 6], [50, 99, 100]).tolist(),
            }
    if args.out:
        args.out.mkdir(parents=True, exist_ok=True)
        (args.out/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
