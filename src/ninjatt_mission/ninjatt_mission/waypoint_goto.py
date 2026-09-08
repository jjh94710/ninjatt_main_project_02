"""기록한 waypoint 로 실제 주행시켜 보는 도구 (대화형).

    python3 waypoint_goto.py          # 패키지 빌드 없이 단독 실행 가능

waypoint_recorder 로 찍은 좌표가 쓸만한지는 공분산이 아니라
"Nav2 가 실제로 그 자리에 서는가" 로 판단하는 것이 직접적이다.
이 도구는 이동을 시키고 도착 후 오차를 재서 기록한다.

  목표점 정밀도(T-003, 3 cm 이내)와 반복 성공률(T-002) 시험 기록이
  자동으로 CSV 에 쌓인다.

명령
    <이름>            그 waypoint 로 이동. 도착 후 오차 출력
    tour              전체를 이름 번호 순으로 순회 (fe_1 -> fe_2 -> ...)
    tour <n1> <n2>    지정한 것만 순서대로
    list              waypoint 목록
    stats             지금까지의 오차 통계 (시험기록서용)
    q                 종료
"""

from __future__ import annotations

import csv
import math
import os
import threading
import time
from datetime import datetime

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

CSV_HEADER = ['time', 'name', 'result', 'elapsed_s',
              'goal_x', 'goal_y', 'goal_yaw_deg',
              'reached_x', 'reached_y', 'reached_yaw_deg',
              'pos_err_m', 'yaw_err_deg']


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def natural_key(name: str):
    """이름 안의 숫자를 숫자로 보고 정렬한다.

    문자열 정렬이면 fe_10 이 fe_2 보다 앞에 온다. 사람이 매긴 번호 순서
    (fe_1, fe_2, ... fe_10) 를 그대로 따르려면 숫자를 분리해야 한다.
    """
    parts = []
    num = ''
    for ch in name:
        if ch.isdigit():
            num += ch
        else:
            if num:
                parts.append((1, int(num), ''))
                num = ''
            parts.append((0, 0, ch))
    if num:
        parts.append((1, int(num), ''))
    return parts


def angle_diff(a: float, b: float) -> float:
    """두 각도의 차이를 -pi ~ pi 로 정규화."""
    d = a - b
    while d > math.pi:
        d -= 2.0 * math.pi
    while d < -math.pi:
        d += 2.0 * math.pi
    return d


class WaypointGoto(Node):

    def __init__(self) -> None:
        super().__init__('waypoint_goto')
        self.declare_parameter('waypoints_file',
                               os.path.expanduser('~/ninjatt_waypoints.yaml'))
        self.declare_parameter('result_csv',
                               os.path.expanduser('~/ninjatt_goto_results.csv'))
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('timeout_s', 120.0)
        self.declare_parameter('settle_s', 1.5)   # 도착 후 흔들림이 멎을 시간

        g = self.get_parameter
        self._path = str(g('waypoints_file').value)
        self._csv = str(g('result_csv').value)
        self._map_frame = str(g('map_frame').value)
        self._base_frame = str(g('base_frame').value)
        self._timeout = float(g('timeout_s').value)
        self._settle = float(g('settle_s').value)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self._waypoints: dict[str, dict] = {}
        self._order: list[str] = []
        self._results: list[dict] = []
        self._load()

        if not os.path.exists(self._csv):
            with open(self._csv, 'w', encoding='utf-8-sig', newline='') as f:
                csv.writer(f).writerow(CSV_HEADER)

    def _load(self) -> None:
        import yaml
        if not os.path.exists(self._path):
            print('waypoint 파일 없음: %s' % self._path)
            return
        data = yaml.safe_load(open(self._path, encoding='utf-8')) or {}
        for item in (data.get('waypoints') or []):
            name = str(item['name'])
            self._waypoints[name] = {
                'x': float(item['x']), 'y': float(item['y']),
                'yaw': float(item.get('yaw', 0.0)),
                'description': str(item.get('description', ''))}
            self._order.append(name)
        print('waypoint %d 개 불러옴: %s' % (len(self._order), self._path))

    def current_pose(self):
        try:
            tf = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, Time(),
                timeout=Duration(seconds=0.5))
        except Exception:  # noqa: BLE001
            return None
        t = tf.transform.translation
        r = tf.transform.rotation
        return t.x, t.y, quat_to_yaw(r.x, r.y, r.z, r.w)

    # ------------------------------------------------------------------ 주행
    def goto(self, name: str) -> bool:
        wp = self._waypoints.get(name)
        if wp is None:
            print('  없는 waypoint: %s   (list 로 확인)' % name)
            return False

        if not self._nav.wait_for_server(timeout_sec=5.0):
            print('  navigate_to_pose 서버 없음. Nav2 가 떠 있는지 확인할 것.')
            return False

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self._map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = wp['x']
        goal.pose.pose.position.y = wp['y']
        goal.pose.pose.orientation.z = math.sin(wp['yaw'] / 2.0)
        goal.pose.pose.orientation.w = math.cos(wp['yaw'] / 2.0)

        print('  %s 로 이동 중... (x=%.3f y=%.3f yaw=%.1f도)'
              % (name, wp['x'], wp['y'], math.degrees(wp['yaw'])))

        start = time.time()
        send_future = self._nav.send_goal_async(goal)
        handle = self._wait(send_future, 5.0)
        if handle is None or not handle.accepted:
            print('  goal 이 거부됐다.')
            self._record(name, wp, 'REJECTED', time.time() - start, None)
            return False

        result_future = handle.get_result_async()
        try:
            while not result_future.done():
                if time.time() - start > self._timeout:
                    handle.cancel_goal_async()
                    print('  타임아웃 (%.0f 초)' % self._timeout)
                    self._record(name, wp, 'TIMEOUT', time.time() - start, None)
                    return False
                time.sleep(0.1)
        except KeyboardInterrupt:
            handle.cancel_goal_async()
            print('\n  취소됨')
            self._record(name, wp, 'CANCELLED', time.time() - start, None)
            return False

        elapsed = time.time() - start
        status = result_future.result().status
        if status != 4:      # 4 = STATUS_SUCCEEDED
            print('  실패 (status=%d)' % status)
            self._record(name, wp, 'FAILED', elapsed, None)
            return False

        time.sleep(self._settle)     # 흔들림이 멎어야 오차 측정이 정확하다
        reached = self.current_pose()
        self._record(name, wp, 'SUCCEEDED', elapsed, reached)
        return True

    def _wait(self, future, timeout_s: float):
        start = time.time()
        while not future.done():
            if time.time() - start > timeout_s:
                return None
            time.sleep(0.05)
        return future.result()

    def _record(self, name, wp, result, elapsed, reached) -> None:
        row = {
            'time': datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
            'name': name, 'result': result, 'elapsed_s': round(elapsed, 1),
            'goal_x': round(wp['x'], 4), 'goal_y': round(wp['y'], 4),
            'goal_yaw_deg': round(math.degrees(wp['yaw']), 2),
            'reached_x': '', 'reached_y': '', 'reached_yaw_deg': '',
            'pos_err_m': '', 'yaw_err_deg': '',
        }
        if reached is not None:
            pos_err = math.hypot(reached[0] - wp['x'], reached[1] - wp['y'])
            yaw_err = math.degrees(abs(angle_diff(reached[2], wp['yaw'])))
            row.update({
                'reached_x': round(reached[0], 4),
                'reached_y': round(reached[1], 4),
                'reached_yaw_deg': round(math.degrees(reached[2]), 2),
                'pos_err_m': round(pos_err, 4),
                'yaw_err_deg': round(yaw_err, 2)})
            mark = 'OK' if pos_err <= 0.03 else ('양호' if pos_err <= 0.10 else '큼')
            print('  도착 %.1f초   위치오차 %.3f m (%s)   방향오차 %.1f도'
                  % (elapsed, pos_err, mark, yaw_err))
            if pos_err > 0.03:
                print('        T-003 기준 3 cm 초과. xy_goal_tolerance 튜닝 대상.')
        else:
            print('  결과: %s' % result)

        self._results.append(row)
        with open(self._csv, 'a', encoding='utf-8-sig', newline='') as f:
            csv.DictWriter(f, CSV_HEADER).writerow(row)

    # ------------------------------------------------------------------ 출력
    def show(self) -> None:
        if not self._order:
            print('  waypoint 없음')
            return
        print('  %-14s %8s %8s %9s  %s' % ('name', 'x', 'y', 'yaw(deg)', 'description'))
        for n in sorted(self._order, key=natural_key):
            w = self._waypoints[n]
            print('  %-14s %8.3f %8.3f %9.1f  %s'
                  % (n, w['x'], w['y'], math.degrees(w['yaw']), w['description']))

    def stats(self) -> None:
        """지점별 성공률과 오차 통계. 그대로 시험기록서에 쓴다."""
        if not self._results:
            print('  아직 주행 기록이 없다.')
            return

        by_name: dict[str, list] = {}
        for r in self._results:
            by_name.setdefault(r['name'], []).append(r)

        print('  %-14s %5s %6s %9s %9s %9s' %
              ('name', '시도', '성공', '평균오차', '최대오차', '평균시간'))
        for name in sorted(by_name):
            rows = by_name[name]
            ok = [r for r in rows if r['result'] == 'SUCCEEDED']
            errs = [r['pos_err_m'] for r in ok if r['pos_err_m'] != '']
            avg = sum(errs) / len(errs) if errs else 0.0
            mx = max(errs) if errs else 0.0
            avg_t = sum(r['elapsed_s'] for r in ok) / len(ok) if ok else 0.0
            print('  %-14s %5d %6s %8.3fm %8.3fm %8.1fs'
                  % (name, len(rows), '%d/%d' % (len(ok), len(rows)), avg, mx, avg_t))

        all_ok = [r for r in self._results if r['result'] == 'SUCCEEDED']
        all_err = [r['pos_err_m'] for r in all_ok if r['pos_err_m'] != '']
        print('  ----')
        print('  전체 %d 회 중 성공 %d 회 (%.0f%%)'
              % (len(self._results), len(all_ok),
                 100.0 * len(all_ok) / max(1, len(self._results))))
        if all_err:
            within = sum(1 for e in all_err if e <= 0.03)
            print('  3 cm 이내 도달: %d/%d (%.0f%%)   <- T-003 기준'
                  % (within, len(all_err), 100.0 * within / len(all_err)))
        print('  CSV: %s' % self._csv)

    def tour(self, names) -> None:
        # 인자가 없으면 이름에 매긴 번호 순서로 돈다 (fe_1 -> fe_2 -> fe_3 ...).
        # 기록한 순서가 아니라 사람이 매긴 순서가 의도한 순찰 순서다.
        seq = names or sorted(self._order, key=natural_key)
        unknown = [n for n in seq if n not in self._waypoints]
        if unknown:
            print('  없는 waypoint: %s   (list 로 확인)' % ', '.join(unknown))
            return
        print('  순회 시작: %s' % ' -> '.join(seq))
        for i, n in enumerate(seq, 1):
            print('  [%d/%d] %s' % (i, len(seq), n))
            if not self.goto(n):
                print('  중단하려면 Ctrl+C, 계속하려면 그대로 두세요.')
        print('  순회 완료')


HELP = """
명령:
  <이름>            그 waypoint 로 이동. 도착 후 오차를 재서 기록
  tour              전체를 이름 번호 순으로 순회 (fe_1 -> fe_2 -> ...)
  tour <n1> <n2>    지정한 것만 순서대로 (예: tour fe_1 fe_2 fe_3)
  list              waypoint 목록
  stats             오차 통계 (T-002 / T-003 시험기록서용)
  h                 도움말
  q                 종료
"""


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WaypointGoto()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    time.sleep(1.0)

    print(HELP)
    try:
        while rclpy.ok():
            pose = node.current_pose()
            prompt = ('[x=%.2f y=%.2f] > ' % (pose[0], pose[1])
                      if pose else '[TF 없음] > ')
            try:
                line = input(prompt).strip()
            except (EOFError, KeyboardInterrupt):
                break
            if not line:
                continue

            parts = line.split()
            cmd = parts[0]
            if cmd in ('q', 'quit', 'exit'):
                break
            if cmd in ('h', 'help', '?'):
                print(HELP)
            elif cmd == 'list':
                node.show()
            elif cmd == 'stats':
                node.stats()
            elif cmd == 'tour':
                node.tour(parts[1:])
            else:
                node.goto(cmd)
    finally:
        node.stats()
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
