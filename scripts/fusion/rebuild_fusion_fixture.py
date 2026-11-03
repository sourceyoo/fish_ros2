"""Rebuild the two fusion fixtures from the original ROS telemetry columns."""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.integrate import cumulative_trapezoid
from scipy.optimize import minimize_scalar
from scipy.signal import savgol_filter
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
G = 9.80665
CAL = ['P0_cal', 'P1_cal', 'P2_cal']
RAW = ['P0_raw', 'P1_raw', 'P2_raw']
MAIN = ['AX', 'AY', 'AZ', 'GX', 'GY', 'GZ']
MPU = ['MPU_' + key for key in MAIN]
POSE = ['Yaw', 'Pitch', 'Roll']
COLUMNS = ['Time(s)', 'M4', 'RPM', 'Hydro_Seq'] + CAL + RAW + MAIN + MPU + POSE


def live(t, values, epoch, limit):
    breaks = np.r_[True, np.any(values[1:] != values[:-1], axis=1)
                  | (np.diff(t) <= 0) | (np.diff(t) > .2) | (np.diff(epoch) != 0)]
    first = np.flatnonzero(breaks)
    last = np.r_[first[1:] - 1, len(t) - 1]
    return np.isfinite(values).all(axis=1) & ((t[last] - t[first])[np.cumsum(breaks) - 1] <= limit)


def spectral_seed(t, y):
    dt = np.median(np.diff(t))
    grid = np.arange(t[0], t[-1] + dt * .1, dt)
    y = np.interp(grid, t, y)
    grid -= grid[0]
    linear = np.column_stack([np.ones(len(grid)), grid])
    residual = y - linear @ np.linalg.lstsq(linear, y, rcond=None)[0]
    nfft = 2 ** int(np.ceil(np.log2(len(residual) * 8)))
    freq = np.fft.rfftfreq(nfft, dt)
    power = np.abs(np.fft.rfft(residual * np.hanning(len(residual)), n=nfft)) ** 2
    keep = (freq >= .8) & (freq <= min(15, .4 / dt))
    return float(freq[keep][np.argmax(power[keep])])


def yaw_fit(t, frame, start, end, mpu_live, pose_ok):
    steady = (t >= start + .25) & (t <= end - .15)
    seed_rows = (t >= start + .2) & (t <= end) & np.isfinite(frame.MPU_GY)
    seed = spectral_seed(t[seed_rows], frame.MPU_GY.to_numpy()[seed_rows])

    def design(elapsed, frequency):
        phase = 2 * np.pi * frequency * elapsed
        return np.column_stack([np.ones(len(elapsed)), elapsed - elapsed.mean(), np.sin(phase), np.cos(phase)])

    select = steady & mpu_live & np.isfinite(frame.MPU_GY)
    t_fit = t[select] - start
    y = frame.MPU_GY.to_numpy()[select]
    def loss(frequency):
        x = design(t_fit, frequency)
        residual = y - x @ np.linalg.lstsq(x, y, rcond=None)[0]
        return float(residual @ residual)

    f = float(minimize_scalar(loss, bounds=(max(.5, seed-.25), seed+.25),
                              method='bounded', options={'xatol': 1e-7}).x)
    select = steady & pose_ok
    x = design(t[select] - start, f)
    y = frame.GY.to_numpy()[select]
    c = np.linalg.lstsq(x, y, rcond=None)[0]
    omega = float(np.deg2rad(np.hypot(c[2], c[3])))
    phase0 = float(-np.arctan2(c[2], c[3]))
    return f, omega, phase0


def pressure_groups(t, fresh, pressure_ok, dense, epoch, inside):
    fresh_rows = np.flatnonzero(fresh & inside)
    keep = np.flatnonzero(dense[fresh_rows] & pressure_ok[fresh_rows])
    rows = fresh_rows[keep]
    prefix = np.r_[0, np.cumsum(~dense)]
    splits = np.flatnonzero((np.diff(keep) > 1) | (np.diff(t[rows]) <= 0)
                            | (np.diff(t[rows]) > .151) | (np.diff(epoch[rows]) != 0)
                            | (prefix[rows[1:] + 1] > prefix[rows[:-1]])) + 1
    return [group for group in np.split(rows, splits) if len(group)]


def imu_curve(t, frame, ok, epoch, event, meta):
    start, duration = event['start_s'], event['duration_s']
    elapsed = np.round(t - start, 6)
    epoch_at_start = epoch[np.flatnonzero(t == start)[0]]
    keep = ok & (epoch == epoch_at_start)
    next_on = elapsed[keep & (elapsed > duration + .08) & (frame.M4.to_numpy() > 1000)]
    stop = min(duration + 1.0, next_on.min() - .01 if len(next_on) else np.inf)
    idx = np.flatnonzero(keep & (elapsed >= -.52) & (elapsed <= stop))
    splits = np.flatnonzero((np.diff(idx) != 1) | (np.diff(elapsed[idx]) <= 0)
                            | (np.diff(elapsed[idx]) > .022)) + 1
    block = next(p for p in np.split(idx, splits)
                 if len(p) and elapsed[p[0]] <= -.20 and elapsed[p[-1]] >= duration - .04)
    t_grid = np.arange(int(np.ceil(elapsed[block[0]]*100 - 1e-7)),
                       int(np.floor(elapsed[block[-1]]*100 + 1e-7)) + 1) / 100

    def interp(values):
        return np.column_stack([np.interp(t_grid, elapsed[block], x[block]) for x in values.T])

    raw_accel = frame[['MPU_AZ','MPU_AX','MPU_AY']].to_numpy() * [-1, -1, 1]
    acc = interp(Rotation.from_matrix(meta['mpu_to_xiao_flu']).apply(raw_accel) * G)
    angles = interp(np.rad2deg(np.unwrap(np.deg2rad(frame[POSE].to_numpy()), axis=0)))
    rot = Rotation.from_euler('ZYX', angles, degrees=True)
    pre = (t_grid >= -.45) & (t_grid <= -.10)
    initial = Rotation.from_euler('ZYX', np.median(angles[pre], axis=0), degrees=True)
    heading = initial.apply([1., 0., 0.])
    heading[2] = 0
    heading /= np.linalg.norm(heading)
    on = t_grid >= 0
    body = acc - G * rot.as_matrix()[:, 2, :]
    body -= np.median(body[pre], axis=0)
    velocity = cumulative_trapezoid(rot.apply(body)[on], t_grid[on], axis=0, initial=0.)
    wmid = (rot[:-1].inv() * rot[1:]).as_rotvec() / .01
    w = np.vstack([wmid[0], (wmid[:-1] + wmid[1:]) / 2, wmid[-1]])
    offset = savgol_filter(rot.apply(np.cross(w, meta['mpu_to_xiao_position_flu_m'])), 11, 2, axis=0)[on]
    velocity += offset - offset[0]
    return np.column_stack([t_grid[on], velocity @ heading]).tolist()


def rebuild(frame, event, meta, reference):
    t = frame['Time(s)'].to_numpy()
    start, end = event['start_s'], event['last_on_s']
    epoch = np.r_[0, np.cumsum((np.diff(t) <= 0) | (np.diff(t) > .5))]
    drive_epoch = epoch[np.flatnonzero(t == start)[0]]
    same = epoch == drive_epoch
    main_live = live(t, frame[MAIN].to_numpy(), epoch, .15)
    mpu_live = live(t, frame[MPU].to_numpy(), epoch, .15)
    pose_ok = main_live & live(t, frame[POSE].to_numpy(), epoch, .20)
    rpm,m4,seq = (frame[k].to_numpy() for k in ['RPM','M4','Hydro_Seq'])
    fresh = np.isfinite(seq) & np.r_[True, (seq[1:] != seq[:-1]) | (np.diff(epoch) != 0)]
    p = frame[CAL].to_numpy()
    raw = frame[RAW].to_numpy()
    good_pressure = np.all(np.abs(raw-p-meta['air_offset_mbar']) <= .021, axis=1)
    good_pressure &= np.isfinite(p).all(axis=1) & np.isfinite(raw).all(axis=1)
    pre = same & fresh & good_pressure & (t >= start-1.) & (t < start) & (m4 <= 1000) & (rpm == 0)
    offset = np.median(p[pre], axis=0)
    roll,pitch = (np.deg2rad(frame[k].to_numpy()) for k in ['Roll','Pitch'])
    up = np.column_stack([-np.sin(pitch),np.sin(roll)*np.cos(pitch),np.cos(roll)*np.cos(pitch)])
    hydro = -997. * G / 100 * (up @ np.array(meta['pressure_sensor_delta_flu_m']))
    zeroed = p - offset
    d0 = zeroed[:,0] - zeroed[:,1:].mean(axis=1) - (hydro - np.median(hydro[pre]))
    inside = same & (t >= start) & (t <= end)
    dense = pose_ok & (m4 > 1000) & (rpm > 0) & np.isfinite(d0)
    wet = (p.min(axis=1) > 2) & (p[:,1:].mean(axis=1) > 3)
    groups = pressure_groups(t, fresh, good_pressure & wet, dense, epoch, inside)
    f,omega,phase0 = yaw_fit(t, frame, start, end, mpu_live, pose_ok)
    phase = 2*np.pi*f*(t-start) + phase0
    x0 = np.full(len(t), omega**2)
    enabled = reference['pressure_mode'] == 'mean_plus_phase'
    x1 = x0*np.cos(2*phase) if enabled else np.zeros(len(t))
    x2 = x0*np.sin(2*phase) if enabled else np.zeros(len(t))
    result = dict(reference)
    result['pressure_groups'] = {
        str(i): np.column_stack([t[g]-start,d0[g],x0[g],x1[g],x2[g]]).tolist()
        for i,g in enumerate(groups)
    }
    result['yaw_fit'] = {'frequency_hz':f,'omega_rad_s':omega,'phase0_rad':phase0}
    result['yaw_phase_rad_by_group'] = {str(i):phase[g].tolist() for i,g in enumerate(groups)}
    result['imu_curve'] = imu_curve(t,frame,pose_ok & mpu_live,epoch,event,meta)
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--raw-csv', type=Path, help='Original full fish_log_20261020_180826.csv')
    cli.add_argument('--out', type=Path, default=ROOT/'rebuilt_fusion_fixture.json')
    args = cli.parse_args()
    meta = json.loads((ROOT/'rebuild_metadata.json').read_text(encoding='utf-8'))
    expected = json.loads((ROOT/'fusion_replay_fixture.json').read_text(encoding='utf-8'))
    full = pd.read_csv(args.raw_csv,usecols=COLUMNS,low_memory=False) if args.raw_csv else None
    result = dict(expected)
    result['cases'] = []
    for event,ref in zip(meta['events'],expected['cases']):
        assert event['event_id'] == ref['event_id']
        frame = full if full is not None else pd.read_csv(ROOT/event['raw_excerpt'],usecols=COLUMNS)
        bounds = event['excerpt_bounds_s']
        frame = frame[frame['Time(s)'].between(*bounds)].copy()
        out = rebuild(frame,event,meta,ref)
        np.testing.assert_allclose(out['imu_curve'],ref['imu_curve'],atol=1e-9,rtol=0.)
        if out['pressure_groups'].keys() != ref['pressure_groups'].keys():
            raise ValueError(f"{event['event_id']} pressure groups differ")
        for key,value in ref['pressure_groups'].items():
            np.testing.assert_allclose(out['pressure_groups'][key],value,atol=1e-8,rtol=0.)
        print('PASS',out['event_id'],out['yaw_fit'])
        result['cases'].append(out)
    args.out.write_text(json.dumps(result,separators=(',', ':'))+'\n',encoding='utf-8')


if __name__ == '__main__':
    main()
