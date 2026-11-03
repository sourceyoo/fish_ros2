"""speed_fusion_rt.py — 실시간 노드(speed_fusion_node)의 파이썬 거울 (2026-11-04).

오프라인 분석(rebuild_fusion_fixture.py + verify_fusion_replay.py)을 **샘플이 도착하는 순서대로
처리하는 인과(causal) 알고리즘**으로 다시 쓴 것이다. C++ 노드는 이 파일을 한 줄씩 옮긴 것이어야
하고, 두 구현의 차이는 이 파일 ↔ fixture 비교(1e-6)와 노드 CSV ↔ 이 파일 비교로 잡는다.

오프라인과 같게 둔 것
  - 구동별 센서별 영점 3개: RUN 시작 전 1 s 의 P*_cal 중앙값 (추력 0·RPM 0 인 샘플만)
  - D0 = z0 − (z1+z2)/2 − (hydro − hydro_pre), hydro = −ρg/100·(up·Δ)
  - v_imu: 10 ms 격자 보간, body = R_align·a − g·up, 시작 전 −0.45~−0.10 s 중앙값 바이어스,
    사다리꼴 적분, 레버암 속도항(ω×r, Savitzky–Golay 11/2), 출발 수평 전진 방향 투영
  - 1 s 창의 구간선형 정확 적분, 부호 보존 RMS, τ 0.25 s 상보 융합, p<0 건너뜀
  - RUN 이 끝나도 IMU 격자는 1 s 더 이어 간다 (오프라인 stop = duration + 1.0)
오프라인과 다른 것 (실시간이라 어쩔 수 없는 것)
  - Ω: 구동 전체 사인 피팅 대신 **RUN+0.25 s 부터 지금까지의 GY 분산** → Ω² = 2·var.
    --fixture-yaw 를 주면 fixture 의 Ω·φ 를 그대로 써서 융합 단계만 1e-6 으로 대조한다.
  - 위상항: 기본 끔. 실시간 φ 추정은 미검증.
  - 레버암 SG 필터가 중심형이라 v_imu 격자는 6점(60 ms) 늦게 확정된다 → 압력 샘플의 융합은
    IMU 격자가 그 시각까지 확정된 뒤에 돈다 (출력 지연 ≈ 60 ms).
  - 오프라인의 '값이 150/200 ms 이상 안 바뀐 행 제거'(live) 는 생략 — 그 발췌엔 해당 행이 없다.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
G = 9.80665
RHO = 997.0
PRESS_FACTOR = 200.0 / (RHO * 1.9)       # v = sign(D)·sqrt(PRESS_FACTOR·|D|)
SG11 = np.array([267 - 15 * i * i for i in range(-5, 6)], float) / 1287.0   # Savitzky–Golay 11점 2차


# ── 회전 ─────────────────────────────────────────────────────────────────────
def rot_zyx(yaw, pitch, roll):
    """scipy Rotation.from_euler('ZYX', [yaw, pitch, roll]) 와 같은 행렬 (몸체→월드). 라디안."""
    cy, sy, cp, sp, cr, sr = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rotvec_from_matrix(m):
    """scipy Rotation.from_matrix(m).as_rotvec() 과 같은 값 (쿼터니언 경유, 작은 각 급수 포함)."""
    d = np.array([m[0, 0], m[1, 1], m[2, 2]])
    q = np.empty(4)
    if d.sum() > 0:
        q[3] = 1 + d.sum(); q[0] = m[2, 1] - m[1, 2]; q[1] = m[0, 2] - m[2, 0]; q[2] = m[1, 0] - m[0, 1]
    else:
        i = int(np.argmax(d)); j = (i + 1) % 3; k = (j + 1) % 3
        q[i] = 1 - d.sum() + 2 * m[i, i]; q[j] = m[j, i] + m[i, j]; q[k] = m[k, i] + m[i, k]; q[3] = m[k, j] - m[j, k]
    q /= np.linalg.norm(q)
    if q[3] < 0: q = -q
    n = np.linalg.norm(q[:3]); angle = 2 * math.atan2(n, q[3])
    scale = 2 + angle ** 2 / 12 + 7 * angle ** 4 / 2880 if angle <= 1e-3 else angle / math.sin(angle / 2)
    return scale * q[:3]


# ── 1 s 창 적분 (verify_fusion_replay.window_integrals 와 동일) ────────────────
def window_integrals(ts, vs, end, width=1.0):
    start = end - width
    if start < ts[0] - 1e-8 or end > ts[-1] + 1e-8:
        raise ValueError("incomplete window")
    signed, square = [], []
    for k in range(len(ts) - 1):
        left, right, a, b = ts[k], ts[k + 1], vs[k], vs[k + 1]
        lo, hi = max(start, left), min(end, right)
        if hi <= lo: continue
        slope = (b - a) / (right - left)
        x = a + slope * (lo - left); y = a + slope * (hi - left)
        signed.append((hi - lo) * (x + y) / 2.0)
        square.append((hi - lo) * (x * x + x * y + y * y) / 3.0)
    return math.fsum(signed), math.fsum(square)


def sign(v): return (v > 0.0) - (v < 0.0)


class SpeedFusionRT:
    """구동(AUTO WAIT→RUN)의 인과 융합기. 샘플을 시간순으로 feed 한다. 구동이 바뀌면 자동 초기화."""

    def __init__(self, meta, coeff, tau=0.25, nominal_dt=0.05, phase=None, omega_fixed=None,
                 omega_skip_s=0.25, group_gap_s=0.151, epilogue_s=1.0):
        self.R_align = np.array(meta['mpu_to_xiao_flu'])
        self.r_lever = np.array(meta['mpu_to_xiao_position_flu_m'])
        self.delta = np.array(meta['pressure_sensor_delta_flu_m'])
        self.coeff = list(coeff); self.tau = tau; self.nominal_dt = nominal_dt
        self.phase = phase                 # None | (f_hz, phi0) — fixture 재현용
        self.omega_fixed = omega_fixed     # None | Ω² 고정 (fixture 재현용)
        self.omega_skip = omega_skip_s; self.group_gap = group_gap_s; self.epilogue = epilogue_s
        self.state = 0
        self.pre_press = []                # (t, p0, p1, p2, hydro) — WAIT/IDLE 중 추력 0·RPM 0 샘플
        self.att_buf = []                  # (t, yaw, pitch, roll) 라디안, 연속(unwrap)
        self.acc_buf = []                  # (t, ax, ay, az) 몸체 FLU, m/s²
        self.prev_unwrapped = None
        self.out = []
        self._reset_run()

    def _reset_run(self):
        self.t0 = None; self.t_end = None
        self.zero = None; self.hydro_pre = None; self.heading = None; self.bias = None
        self.grid_t = []; self.grid_R = []; self.grid_body = []
        self.next_k = None; self.kz = None
        self.vel = []; self.off0 = None; self.offset_raw = []; self.vimu = []
        self.gy2 = []; self.group = []; self.pending = []
        self.corr = 0.0; self.prev_t = None; self.dense_break = False

    # ── 입력 ──
    def hydro_of(self, pitch, roll):
        up = np.array([-math.sin(pitch), math.sin(roll) * math.cos(pitch), math.cos(roll) * math.cos(pitch)])
        return -RHO * G / 100.0 * float(up @ self.delta)

    def feed_attitude(self, t, yaw_deg, pitch_deg, roll_deg):
        a = np.radians([yaw_deg, pitch_deg, roll_deg])
        if self.prev_unwrapped is not None:           # np.unwrap 과 같은 연속화
            a = self.prev_unwrapped + (a - self.prev_unwrapped + math.pi) % (2 * math.pi) - math.pi
        self.prev_unwrapped = a
        self.att_buf.append((t, a[0], a[1], a[2])); self._trim(self.att_buf, t)
        self._tick(t)

    def feed_mpu(self, t, ax_chip, ay_chip, az_chip):
        body = self.R_align @ (np.array([-az_chip, -ax_chip, ay_chip]) * G)   # 칩→FLU (−z,−x,+y)
        self.acc_buf.append((t, body[0], body[1], body[2])); self._trim(self.acc_buf, t)
        self._tick(t)

    def feed_gy(self, t, gy_deg_s):
        if self.state == 2 and self.omega_fixed is None and t >= self.t0 + self.omega_skip:
            self.gy2.append(math.radians(gy_deg_s))

    def feed_dense_flag(self, dense):
        """압력 샘플 사이에 '밀집' 조건(RUN·자세 유효·추력·RPM>0)이 한 번이라도 깨지면 그룹을 끊는다."""
        if self.state == 2 and not dense: self.dense_break = True

    def feed_state(self, t, state):
        if state == 2 and self.state != 2:
            self._start_run(t)
        elif state != 2 and self.state == 2:
            self.t_end = t                              # RUN 끝 — 격자는 epilogue 만큼 더 간다
        self.state = state

    def feed_pressure(self, t, p0, p1, p2, pitch_deg, roll_deg, thrust_on, rpm_on):
        hydro = self.hydro_of(math.radians(pitch_deg), math.radians(roll_deg))
        if self.state != 2:
            if not thrust_on and not rpm_on and all(math.isfinite(x) for x in (p0, p1, p2)):
                self.pre_press.append((t, p0, p1, p2, hydro))
                self.pre_press = [x for x in self.pre_press if t - x[0] <= 1.5]
            return
        if self.zero is None: return
        wet = min(p0, p1, p2) > 2 and (p1 + p2) / 2 > 3
        att_fresh = bool(self.att_buf) and (t - self.att_buf[-1][0]) < 0.2
        dense = thrust_on and rpm_on and att_fresh
        if not (wet and dense) or not all(math.isfinite(x) for x in (p0, p1, p2)):
            self.dense_break = True; return
        z = np.array([p0, p1, p2]) - self.zero
        d0 = z[0] - (z[1] + z[2]) / 2 - (hydro - self.hydro_pre)
        om2 = self.omega2()
        if om2 is None: self.dense_break = True; return     # Ω 준비 전 — 압력 보정 못 함
        D = d0 + self.coeff[0] * om2
        if self.phase is not None:
            ph = 2 * math.pi * self.phase[0] * (t - self.t0) + self.phase[1]
            D += self.coeff[1] * om2 * math.cos(2 * ph) + self.coeff[2] * om2 * math.sin(2 * ph)
        if self.group and (t - self.group[-1][0] > self.group_gap or self.dense_break):
            self.group = []
        self.dense_break = False
        self.group.append((t, D))
        self.pending.append(t)
        self._tick(t)

    # ── 내부 ──
    @staticmethod
    def _trim(buf, t, keep=0.8):
        while len(buf) > 2 and t - buf[0][0] > keep: buf.pop(0)

    def omega2(self):
        if self.omega_fixed is not None: return self.omega_fixed
        if len(self.gy2) < 2: return None
        g = np.array(self.gy2); return 2.0 * float(np.mean(g * g) - np.mean(g) ** 2)

    def _start_run(self, t):
        self._reset_run()
        self.t0 = t
        pre = [x for x in self.pre_press if t - 1.0 <= x[0] < t]
        if len(pre) < 3 or len(self.att_buf) < 10 or len(self.acc_buf) < 10:
            return                                      # 영점/IMU 재료 부족 → 이 구동은 NaN
        arr = np.array(pre)
        self.zero = np.median(arr[:, 1:4], axis=0); self.hydro_pre = float(np.median(arr[:, 4]))
        first = max(self.att_buf[0][0], self.acc_buf[0][0]) - t
        self.next_k = int(math.ceil(max(first, -0.52) * 100 - 1e-7))

    def _tick(self, t):
        if self.t0 is None: return
        if self.t_end is not None and t > self.t_end + self.epilogue:
            self._reset_run(); return
        if self.zero is not None:
            self._advance_grid(); self._drain_pending()

    @staticmethod
    def _interp(buf, t):
        """buf 의 (t, v...) 를 t 에서 선형보간. 양쪽 샘플이 있어야 값을 준다."""
        if len(buf) < 2 or buf[-1][0] < t or buf[0][0] > t: return None
        lo, hi = 0, len(buf) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if buf[mid][0] <= t: lo = mid
            else: hi = mid
        a, b = buf[lo], buf[hi]
        if b[0] == a[0]: return np.array(a[1:])
        w = (t - a[0]) / (b[0] - a[0])
        return np.array(a[1:]) + w * (np.array(b[1:]) - np.array(a[1:]))

    def _advance_grid(self):
        while True:
            tk = self.t0 + self.next_k / 100.0
            att = self._interp(self.att_buf, tk); acc = self._interp(self.acc_buf, tk)
            if att is None or acc is None: break
            R = rot_zyx(att[0], att[1], att[2])
            self.grid_t.append(self.next_k / 100.0); self.grid_R.append(R)
            self.grid_body.append(acc - G * R[2, :])
            if self.kz is None and self.next_k >= 0: self.kz = len(self.grid_t) - 1
            self.next_k += 1
            self._finalize_grid()

    def _finalize_grid(self):
        n = len(self.grid_t)
        if self.heading is None:
            # 시작 전 −0.45~−0.10 s 가 모두 들어왔을 때 바이어스·전진 방향 확정
            if self.grid_t[-1] < -0.10 - 1e-9: return
            pre = [i for i, tg in enumerate(self.grid_t) if -0.45 - 1e-9 <= tg <= -0.10 + 1e-9]
            if not pre: return
            self.bias = np.median(np.array([self.grid_body[i] for i in pre]), axis=0)
            angs = np.array([self._interp(self.att_buf, self.t0 + self.grid_t[i]) for i in pre])
            R0 = rot_zyx(*np.median(angs, axis=0))
            h = R0 @ np.array([1.0, 0.0, 0.0]); h[2] = 0; self.heading = h / np.linalg.norm(h)
        if self.kz is None: return
        # 레버암 항 L_j = R_j (w_j × r), w_j = (wmid[j−1]+wmid[j])/2, wmid[j] = rotvec(R_j^T R_{j+1})/0.01.
        # 중심형 SG(±5) 에 w_{k+5} 가 필요하므로 R_{k+6} 가 있어야 격자 k 가 확정된다.
        while True:
            k = self.kz + len(self.vimu)
            if k + 6 >= n: break
            while len(self.offset_raw) < k + 6:
                self.offset_raw.append(self._lever_L(len(self.offset_raw)))
            off = self._sg_edge(k) if k - 5 < 0 else sum(SG11[i + 5] * self.offset_raw[k + i] for i in range(-5, 6))
            if k == self.kz:
                self.vel.append(np.zeros(3)); self.off0 = off
            else:
                a0 = self.grid_R[k - 1] @ (self.grid_body[k - 1] - self.bias)
                a1 = self.grid_R[k] @ (self.grid_body[k] - self.bias)
                self.vel.append(self.vel[-1] + 0.01 * (a0 + a1) / 2)
            v = self.vel[-1] + (off - self.off0)
            self.vimu.append(float(v @ self.heading))

    def _wmid(self, j):
        return rotvec_from_matrix(self.grid_R[j].T @ self.grid_R[j + 1]) / 0.01

    def _lever_L(self, j):
        w = self._wmid(0) if j == 0 else (self._wmid(j - 1) + self._wmid(j)) / 2
        return self.grid_R[j] @ np.cross(w, self.r_lever)

    def _sg_edge(self, k):
        x = np.arange(11, dtype=float); y = np.array(self.offset_raw[:11])
        A = np.column_stack([np.ones(11), x, x * x]); c = np.linalg.lstsq(A, y, rcond=None)[0]
        return c[0] + c[1] * k + c[2] * k * k

    def _drain_pending(self):
        """IMU 격자가 확정된 시각까지의 압력 샘플에 대해 융합 한 번씩."""
        if self.kz is None or not self.vimu: return
        ts = [self.grid_t[self.kz + i] for i in range(len(self.vimu))]
        while self.pending:
            t = self.pending[0]; te = t - self.t0
            if ts[-1] + 1e-9 < te: break
            self.pending.pop(0)
            g_t = [x[0] - self.t0 for x in self.group]; g_D = [x[1] for x in self.group]
            if te - g_t[0] < 1.0 - 1e-8 or te < 1.0 - 1e-8: continue
            I, Q = window_integrals(ts, self.vimu, te); imu = sign(I) * math.sqrt(max(0.0, Q))
            Id, _ = window_integrals(g_t, g_D, te); d = Id
            p = sign(d) * math.sqrt(PRESS_FACTOR * abs(d))
            dt = self.nominal_dt if self.prev_t is None else min(2 * self.nominal_dt, max(0.0, te - self.prev_t))
            if p >= 0: self.corr += (-math.expm1(-dt / self.tau)) * (p - imu - self.corr)
            self.prev_t = te
            self.out.append((te, imu, p, imu + self.corr, d, self.omega2()))


# ── 로그 발췌 CSV 를 토픽 스트림처럼 흘려 넣는 하네스 ─────────────────────────
def run_excerpt(path, start, end, fus):
    rows = list(csv.DictReader(open(path)))
    f = lambda r, k: float(r[k])
    prev_seq = None
    for r in rows:
        t = f(r, 'Time(s)')
        state = 2 if start - 1e-9 <= t <= end + 1e-9 else (1 if t < start else 0)
        if state != fus.state: fus.feed_state(start if state == 2 else t, state)
        fus.feed_attitude(t, f(r, 'Yaw'), f(r, 'Pitch'), f(r, 'Roll'))
        fus.feed_mpu(t, f(r, 'MPU_AX'), f(r, 'MPU_AY'), f(r, 'MPU_AZ'))
        fus.feed_gy(t, f(r, 'GY'))
        thrust_on = f(r, 'M4') > 1000; rpm_on = f(r, 'RPM') > 0
        fus.feed_dense_flag(thrust_on and rpm_on)
        seq = r['Hydro_Seq']
        if seq != prev_seq:
            prev_seq = seq
            fus.feed_pressure(t, f(r, 'P0_cal'), f(r, 'P1_cal'), f(r, 'P2_cal'), f(r, 'Pitch'), f(r, 'Roll'), thrust_on, rpm_on)
    return fus.out


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--fixture-yaw', action='store_true', help='fixture 의 Ω·φ 를 그대로 사용 (융합 단계 대조용)')
    cli.add_argument('--out', type=Path, default=ROOT / 'candidate_rt.csv')
    a = cli.parse_args()
    meta = json.loads((ROOT / 'rebuild_metadata.json').read_text())
    fx = json.loads((ROOT / 'fusion_replay_fixture.json').read_text())
    rebuilt = ROOT / 'rebuilt_fusion_fixture.json'
    yaw = {c['event_id']: c.get('yaw_fit') for c in json.loads(rebuilt.read_text())['cases']} if rebuilt.exists() else {}
    with a.out.open('w', newline='') as fo:
        w = csv.writer(fo); w.writerow(['event_id', 'time_after_command_s', 'mpu', 'pressure_heldout', 'fused', 'D_mean', 'omega2'])
        for ev, case in zip(meta['events'], fx['cases']):
            om = ph = None
            if a.fixture_yaw:
                om = case['pressure_groups']['0'][0][2]
                if case['pressure_mode'] == 'mean_plus_phase':
                    yf = yaw.get(ev['event_id'])
                    if yf is None: raise SystemExit('rebuilt_fusion_fixture.json 이 필요합니다 (rebuild_fusion_fixture.py 먼저)')
                    ph = (yf['frequency_hz'], yf['phase0_rad'])
            fus = SpeedFusionRT(meta, fx['pressure_coefficients'], omega_fixed=om, phase=ph)
            out = run_excerpt(ROOT / ev['raw_excerpt'], ev['start_s'], ev['last_on_s'], fus)
            for te, imu, p, fused, d, om2 in out:
                w.writerow([ev['event_id'], repr(te), repr(imu), repr(p), repr(fused), repr(d), repr(om2)])
            ref = {round(r[0], 6): r for r in case['reference']}
            err = [(abs(imu - ref[round(te, 6)][2]), abs(p - ref[round(te, 6)][3]), abs(fused - ref[round(te, 6)][4]))
                   for te, imu, p, fused, *_ in out if round(te, 6) in ref]
            miss = len(ref) - len(err)
            e = np.array(err) if err else np.full((1, 3), np.nan)
            print(f"{ev['event_id']}: 출력 {len(out)}점 (기준 {len(ref)}, 누락 {miss})  최대오차 imu {e[:,0].max():.2e}  pressure {e[:,1].max():.2e}  fused {e[:,2].max():.2e}")


if __name__ == '__main__':
    main()
