#!/usr/bin/env python3
"""replay_excerpt_to_node.py — 발췌 CSV 를 토픽으로 실시간 재생해 speed_fusion_node 를 검증 (2026-11-04).

하드웨어 없이 돈다. 서비스가 꺼져 있을 때:
    ros2 run fish_robot_pkg speed_fusion_node &
    python3 replay_excerpt_to_node.py --event L09_E023 --out node_E023.csv
그 뒤 node_*.csv 를 speed_fusion_rt.py 의 인과 출력(candidate_rt.csv)과 비교한다.

노드는 도착 시각(now)을 쓰므로 재생 지터(수 ms)만큼 거울과 달라진다 — 1e-6 이 아니라
~1e-2 m/s 수준이 기대값이다. 수식이 같은지 보는 검사이지 비트 일치 검사가 아니다.
"""
import argparse
import csv
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Float32MultiArray, UInt16MultiArray
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import Imu

ROOT = Path(__file__).resolve().parent


class Replayer(Node):
    def __init__(self, rows, start, end, out_path):
        super().__init__('fusion_replayer')
        self.rows, self.start, self.end, self.out_path = rows, start, end, out_path
        self.p_state = self.create_publisher(Int32, '/auto/state', 10)
        self.p_att = self.create_publisher(Vector3, '/filtered/attitude', 10)
        self.p_mpu = self.create_publisher(Float32MultiArray, '/raw/imu_mpu9250', 10)
        self.p_imu = self.create_publisher(Imu, '/raw/imu_6dof', 10)
        self.p_press = self.create_publisher(Float32MultiArray, '/sensor/pressure_calibrated', 10)
        self.p_rpm = self.create_publisher(Int32, '/sensor/tail_rpm', 10)
        self.p_motor = self.create_publisher(UInt16MultiArray, '/motor/output', 10)
        self.got = []
        self.create_subscription(Float32MultiArray, '/filtered/speed_fused', self.on_fused, 50)

    def on_fused(self, m):
        self.got.append(list(m.data))

    def run(self):
        # 디스커버리: 노드가 모든 토픽을 구독할 때까지 기다린다 (안 기다리면 WAIT 창 샘플을 놓친다)
        pubs = [self.p_state, self.p_att, self.p_mpu, self.p_imu, self.p_press, self.p_rpm, self.p_motor]
        deadline = time.monotonic() + 10.0
        while any(p.get_subscription_count() == 0 for p in pubs) and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if any(p.get_subscription_count() == 0 for p in pubs):
            self.get_logger().warn('구독자 없는 토픽이 있다 — speed_fusion_node 가 떠 있나?')
        time.sleep(0.5)
        f = lambda r, k: float(r[k])
        t_first = f(self.rows[0], 'Time(s)'); wall0 = time.monotonic()
        prev_seq = None; prev_state = None; prev_rpm = None
        for r in self.rows:
            t = f(r, 'Time(s)')
            while time.monotonic() - wall0 < t - t_first: time.sleep(0.0005)
            state = 2 if self.start - 1e-9 <= t <= self.end + 1e-9 else (1 if t < self.start else 0)
            if state != prev_state:
                prev_state = state
            self.p_state.publish(Int32(data=100 * 1 + state))      # 시나리오 1(straight) + 상태
            m4 = int(f(r, 'M4')); mo = UInt16MultiArray(); mo.data = [1500, 1500, 1500, m4]; self.p_motor.publish(mo)
            rpm = int(f(r, 'RPM'))
            if rpm != prev_rpm: self.p_rpm.publish(Int32(data=rpm)); prev_rpm = rpm
            seq = r['Hydro_Seq']
            if seq != prev_seq:
                prev_seq = seq
                pm = Float32MultiArray(); pm.data = [f(r, 'P0_cal'), f(r, 'P1_cal'), f(r, 'P2_cal')]; self.p_press.publish(pm)
            self.p_att.publish(Vector3(x=f(r, 'Roll') + (5000.0 if state else 0.0), y=f(r, 'Pitch'), z=f(r, 'Yaw')))
            mm = Float32MultiArray(); mm.data = [f(r, 'MPU_AX'), f(r, 'MPU_AY'), f(r, 'MPU_AZ'), f(r, 'MPU_GX'), f(r, 'MPU_GY'), f(r, 'MPU_GZ'), 30.0]; self.p_mpu.publish(mm)
            im = Imu(); im.angular_velocity.x = f(r, 'GX'); im.angular_velocity.y = f(r, 'GY'); im.angular_velocity.z = f(r, 'GZ'); self.p_imu.publish(im)
            rclpy.spin_once(self, timeout_sec=0)
        t_stop = time.monotonic() + 1.5
        while time.monotonic() < t_stop: rclpy.spin_once(self, timeout_sec=0.05)
        with open(self.out_path, 'w', newline='') as fo:
            w = csv.writer(fo); w.writerow(['t', 'v_imu', 'v_press', 'v_fused', 'd_mean', 'omega2', 'state', 'v_imu_inst'])
            for g in self.got: w.writerow(g)
        n3 = sum(1 for g in self.got if g[6] == 3)
        print(f"수신 {len(self.got)}개 메시지, 융합 출력(state 3) {n3}개 → {self.out_path}")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--event', default='L09_E023')
    cli.add_argument('--out', type=Path, default=None)
    a = cli.parse_args()
    meta = json.loads((ROOT / 'rebuild_metadata.json').read_text())
    ev = next(e for e in meta['events'] if e['event_id'] == a.event)
    rows = list(csv.DictReader(open(ROOT / ev['raw_excerpt'])))
    rclpy.init()
    node = Replayer(rows, ev['start_s'], ev['last_on_s'], a.out or ROOT / f'node_{a.event}.csv')
    node.run()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
