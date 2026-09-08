"""Waypoint 기록 도구 (대화형).

    ros2 run ninjatt_mission waypoint_recorder

로봇을 원하는 자리에 직접 세운 뒤 이름을 입력하면 그 순간의 실제 pose 를 기록한다.
RViz 로 목표점을 클릭하는 것과 다른 점:
  * 로봇이 실제로 정렬되는 자세를 그대로 저장한다 (점검 자세 = 판정 정확도)
  * 쿼터니언 -> yaw 변환을 사람이 하지 않는다
  * localization 공분산을 참고용으로 같이 보여준다 (기록을 막지는 않는다)

명령
    <이름>            현재 pose 를 그 이름으로 기록 (같은 이름이면 덮어쓰기)
    <이름> <설명>     설명까지 함께 기록
    teach <점검ID>    현재 자리에서 소화기 기준 좌표 티칭 (point_teacher 필요)
    list              지금까지 기록한 목록
    cov               localization 공분산 현황 + 실측 기반 권장 임계값
    del <이름>        삭제
    q                 종료

기록할 때마다 파일에 즉시 저장된다. 중간에 죽어도 잃지 않는다.
"""

from __future__ import annotations

import math
import os
import threading
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

HEADER = """# 명명된 Waypoint 정의 (필수 요건: 20개 이상)
# waypoint_recorder 로 로봇 실제 pose 를 기록한 파일이다. 손으로 고치지 말 것.
#   ros2 run ninjatt_mission waypoint_recorder
"""


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class WaypointRecorder(Node):

    def __init__(self) -> None:
        super().__init__('waypoint_recorder')
        self.declare_parameter('output_path', os.path.expanduser('~/ninjatt_waypoints.yaml'))
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('cov_warn_xy', 0.05)      # m^2. 이보다 크면 위치 불안정
        self.declare_parameter('cov_warn_yaw', 0.05)     # rad^2
        # 기본은 끔. localization 이 나쁘다고 기록을 막지 않는다.
        # 일단 찍어보고 Nav2 가 그 자리로 잘 돌아가는지로 판단하는 편이 빠르다.
        # 나중에 확인이 필요하면 -p cov_gate:=true 로 켠다.
        self.declare_parameter('cov_gate', False)

        g = self.get_parameter
        self._path = str(g('output_path').value)
        self._map_frame = str(g('map_frame').value)
        self._base_frame = str(g('base_frame').value)
        self._cov_xy_warn = float(g('cov_warn_xy').value)
        self._cov_yaw_warn = float(g('cov_warn_yaw').value)
        self._cov_gate = bool(g('cov_gate').value)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._cov_xy = None
        self._cov_yaw = None
        self._cov_xy_max = 0.0
        self._cov_yaw_max = 0.0
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)

        # 배터리가 떨어지면 라이다 회전이 불안정해지고 AMCL 이 흔들린다.
        # 공분산과 전압을 같이 보면 원인이 배터리인지 바로 갈린다.
        self._voltage = None
        try:
            from limo_msgs.msg import LimoStatus
            self.create_subscription(LimoStatus, '/limo_status', self._on_status, 10)
        except ImportError:
            pass    # limo_msgs 없는 환경에서는 전압 표시만 빠진다

        self._waypoints: dict[str, dict] = {}
        self._order: list[str] = []
        self._load_existing()

    # ------------------------------------------------------------------ 상태
    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        # covariance 는 6x6 행렬을 한 줄로 편 36개 배열이다 (x y z roll pitch yaw).
        # 대각선만 의미가 있다: [0]=x분산, [7]=y분산, [35]=yaw분산
        self._cov_xy = max(msg.pose.covariance[0], msg.pose.covariance[7])
        self._cov_yaw = msg.pose.covariance[35]
        # 세션 최대값을 기억한다. 임계값을 실측으로 정할 때 이게 근거가 된다.
        self._cov_xy_max = max(self._cov_xy_max, self._cov_xy)
        self._cov_yaw_max = max(self._cov_yaw_max, self._cov_yaw)

    def _on_status(self, msg) -> None:
        self._voltage = float(msg.battery_voltage)

    def current_pose(self):
        """map -> base_link 최신 TF. (x, y, yaw) 또는 None."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, Time(),
                timeout=Duration(seconds=0.5))
        except Exception:  # noqa: BLE001
            return None
        t = tf.transform.translation
        r = tf.transform.rotation
        return t.x, t.y, quat_to_yaw(r.x, r.y, r.z, r.w)

    def localization_quality(self) -> str:
        if self._cov_xy is None:
            return 'amcl 미수신'
        if self._cov_xy > self._cov_xy_warn or self._cov_yaw > self._cov_yaw_warn:
            return '불안정 (cov_xy=%.3f cov_yaw=%.3f)' % (self._cov_xy, self._cov_yaw)
        return 'ok'

    def set_warn(self, value: float) -> None:
        """경고 임계값을 실행 중에 바꾼다.

        기본값 0.05 는 추측값이라 현장과 안 맞을 수 있다. 매번 경고가 뜨면
        경고가 소음이 되어 오히려 위험하다 (진짜 나빠졌을 때 못 알아챈다).
        현장 실측값에 맞춰 올려두고, 그 위로 튀는 순간만 잡는 것이 맞다.
        """
        self._cov_xy_warn = value
        print('  cov_warn_xy = %.3f (std %.2f m) 로 변경' % (value, math.sqrt(value)))
        if math.sqrt(value) > 0.15:
            print('  참고: 이 값이면 위치추정 오차 %.2f m 까지 정상으로 본다.'
                  % math.sqrt(value))
            print('        판정 허용오차 0.30 m 와 비교하면 여유가 거의 없다.')

    def reset_cov(self) -> None:
        """최대값 기록을 지운다.

        초기 위치를 찍은 직후에는 파티클이 넓게 퍼져 있어 공분산이 크다.
        그 수렴 과정의 값이 최대값에 남으면 구간 측정이 오염된다.
        AMCL 이 수렴한 뒤 이걸 눌러 0 으로 만들고, 그때부터 한 구간을 주행하면
        그 구간만의 최대값이 깨끗하게 잡힌다.
        """
        self._cov_xy_max = self._cov_xy or 0.0
        self._cov_yaw_max = self._cov_yaw or 0.0
        print('  최대값 초기화. 지금부터 주행한 구간의 최대값만 잡힌다.')
        print('  (현재값 cov_xy=%.4f cov_yaw=%.4f 부터 시작)'
              % (self._cov_xy_max, self._cov_yaw_max))

    def show_cov(self) -> None:
        """공분산 현황과 실측 기반 권장 임계값을 출력한다.

        분산(m^2)은 감이 안 오므로 표준편차(m)로 환산해서 같이 보여준다.
        std 0.22 m 는 "로봇이 자기 위치를 +-22 cm 안에서만 안다"는 뜻이고,
        판정 허용오차가 0.30 m 이므로 그 대부분을 위치추정 오차가 먹는다는 뜻이다.
        """
        if self._cov_xy is None:
            print('  /amcl_pose 미수신. AMCL 이 떠 있는지 확인할 것.')
            return

        print('  현재  cov_xy=%.4f (std %.3f m)   cov_yaw=%.4f (std %.1f 도)'
              % (self._cov_xy, math.sqrt(self._cov_xy),
                 self._cov_yaw, math.degrees(math.sqrt(self._cov_yaw))))
        print('  최대  cov_xy=%.4f (std %.3f m)   cov_yaw=%.4f (std %.1f 도)'
              % (self._cov_xy_max, math.sqrt(self._cov_xy_max),
                 self._cov_yaw_max, math.degrees(math.sqrt(self._cov_yaw_max))))
        print('        (프로그램 시작 후 관측된 최대값. 긴 복도를 왕복한 뒤 볼 것)')
        if self._voltage is not None:
            # 전압이 떨어지면 라이다 회전이 불안정해져 스캔 기하가 틀어지고
            # AMCL 이 흔들린다. 공분산이 나쁠 때 이 값을 같이 봐야 원인이 갈린다.
            print('  배터리  %.1f V' % self._voltage)

        # 정상 구간의 최대값보다 조금 위에 임계값을 잡아야
        # 평소에는 통과하고 진짜 흔들릴 때만 걸린다.
        suggest_xy = round(self._cov_xy_max * 1.5, 3)
        suggest_yaw = round(self._cov_yaw_max * 1.5, 3)
        print('  권장  max_cov_xy: %.3f   max_cov_yaw: %.3f  (관측 최대 x 1.5)'
              % (suggest_xy, suggest_yaw))
        if math.sqrt(self._cov_xy_max) > 0.15:
            print('  경고: 위치추정 std 가 %.2f m 다. 판정 허용오차 0.30 m 의 절반을 넘는다.'
                  % math.sqrt(self._cov_xy_max))
            print('        점검지점을 문틀/코너 근처로 옮기거나 AMCL 파라미터를 손봐야 한다.')

    # ------------------------------------------------------------------ 파일
    def _load_existing(self) -> None:
        if not os.path.exists(self._path):
            return
        try:
            import yaml
            data = yaml.safe_load(open(self._path, encoding='utf-8')) or {}
            for item in (data.get('waypoints') or []):
                name = str(item['name'])
                self._waypoints[name] = {
                    'name': name, 'x': float(item['x']), 'y': float(item['y']),
                    'yaw': float(item.get('yaw', 0.0)),
                    'description': str(item.get('description', ''))}
                self._order.append(name)
            print('기존 파일에서 %d 개 불러옴: %s' % (len(self._order), self._path))
        except Exception as exc:  # noqa: BLE001
            print('기존 파일 읽기 실패 (무시하고 새로 시작): %s' % exc)

    def save(self) -> None:
        with open(self._path, 'w', encoding='utf-8') as f:
            f.write(HEADER)
            f.write('\nwaypoints:\n')
            for name in self._order:
                w = self._waypoints[name]
                f.write('  - {name: "%s", x: %.4f, y: %.4f, yaw: %.4f, description: "%s"}\n'
                        % (w['name'], w['x'], w['y'], w['yaw'], w['description']))

    # ------------------------------------------------------------------ 명령
    def record(self, name: str, description: str = '', force: bool = False) -> bool:
        pose = self.current_pose()
        if pose is None:
            print('  TF(%s -> %s) 를 받지 못했다. Nav2/AMCL 이 떠 있는지 확인할 것.'
                  % (self._map_frame, self._base_frame))
            return False

        quality = self.localization_quality()
        if self._cov_gate and quality != 'ok' and not force:
            print('  경고: localization %s' % quality)
            if self._cov_xy is None:
                # AMCL 은 로봇이 update_min_d 만큼 움직여야 갱신하고 발행한다.
                # 정지 상태로 켜면 /amcl_pose 가 한 번도 안 온다.
                print('  AMCL 은 로봇이 움직여야 위치를 발행한다.')
                print('  로봇을 30 cm 정도 앞뒤로 움직이면 cov 값이 뜬다.')
            print('  무시하고 기록: "!%s"   경고 임계값 조정: "warn <값>"' % name)
            if getattr(self, '_last_warned', '') != name:
                self._last_warned = name
                return False
            print('  (경고를 무시하고 기록한다)')
        self._last_warned = ''

        x, y, yaw = pose
        replaced = name in self._waypoints
        self._waypoints[name] = {'name': name, 'x': x, 'y': y, 'yaw': yaw,
                                 'description': description}
        if not replaced:
            self._order.append(name)
        self.save()

        print('  %s %s  x=%.3f y=%.3f yaw=%.3f rad (%.1f deg)'
              % ('덮어씀' if replaced else '기록', name, x, y, yaw, math.degrees(yaw)))
        print('  저장 %d 개 -> %s' % (len(self._order), self._path))
        return True

    def delete(self, name: str) -> None:
        if name not in self._waypoints:
            print('  없는 이름: %s' % name)
            return
        del self._waypoints[name]
        self._order.remove(name)
        self.save()
        print('  삭제: %s (남은 %d 개)' % (name, len(self._order)))

    def show(self) -> None:
        if not self._order:
            print('  아직 없음')
            return
        print('  %-16s %8s %8s %8s  %s' % ('name', 'x', 'y', 'yaw(deg)', 'description'))
        for name in self._order:
            w = self._waypoints[name]
            print('  %-16s %8.3f %8.3f %8.1f  %s'
                  % (w['name'], w['x'], w['y'], math.degrees(w['yaw']), w['description']))
        print('  총 %d 개 (필수 요건 20개 이상)' % len(self._order))

    def teach(self, point_id: str) -> None:
        """현재 자리에서 소화기 기준 좌표 티칭 (point_teacher 노드 필요).

        이 파일은 패키지 빌드 없이 `python3 waypoint_recorder.py` 로도 돌아간다.
        그 경우 ninjatt_interfaces 가 없으므로 teach 만 비활성화되고
        waypoint 기록 기능은 정상 동작한다.
        """
        try:
            from ninjatt_interfaces.srv import TeachPoint
        except ImportError:
            print('  ninjatt_interfaces 가 없다. teach 는 쓸 수 없다.')
            print('  (waypoint 기록은 그대로 사용 가능하다)')
            print('  teach 까지 쓰려면 ninjatt_interfaces / ninjatt_mission 을 빌드할 것.')
            return

        cli = self.create_client(TeachPoint, '/ninjatt/teach_point')
        if not cli.wait_for_service(timeout_sec=3.0):
            print('  point_teacher 가 없다. 아래로 먼저 띄울 것:')
            print('    ros2 launch ninjatt_mission mission.launch.py enable_teacher:=true')
            return

        req = TeachPoint.Request()
        req.point_id = point_id
        req.observe_duration_s = 5.0
        req.append_to_file = True
        print('  5초간 관측 중...')
        fut = cli.call_async(req)
        start = time.time()
        while not fut.done() and time.time() - start < 15.0:
            time.sleep(0.05)
        if not fut.done():
            print('  응답 없음 (타임아웃)')
            return
        res = fut.result()
        print('  %s' % res.message)
        if res.success:
            print('  -> %s 에 추가됨' % res.output_path)


HELP = """
명령:
  <이름> [설명]      현재 로봇 pose 를 기록 (예: FE01_STAND 1층 현관 소화기)
  teach <점검ID>     현재 자리에서 소화기 기준 좌표 티칭 (예: teach FE-01)
  list               기록 목록
  cov                localization 공분산 현황 + 권장 임계값
  cov reset          공분산 최대값 초기화 (구간 측정 시작)
  del <이름>         삭제
  h                  이 도움말
  q                  종료
"""


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WaypointRecorder()

    # TF/AMCL 콜백이 돌아야 하므로 spin 은 별도 스레드에서.
    # rclpy.spin() 을 직접 스레드에 넣으면 종료할 때 스레드가 아직 노드를 쓰는 중에
    # destroy_node() 가 불려 "terminate called without an active exception" 으로 죽는다.
    # executor 를 쥐고 있어야 종료 전에 spin 을 멈추고 join 할 수 있다.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    time.sleep(1.0)     # TF 버퍼가 채워질 시간

    print(HELP)
    try:
        while rclpy.ok():
            pose = node.current_pose()
            quality = node.localization_quality()
            if pose is None:
                prompt = '[TF 없음] > '
            else:
                # 공분산을 항상 보여준다. 복도를 왕복하는 동안 이 숫자가 어디까지
                # 올라가는지가 곧 max_cov_xy 임계값의 근거가 된다.
                if node._cov_xy is None:
                    cov_txt = 'cov ?'
                else:
                    cov_txt = 'cov %.3f(%.2fm)' % (node._cov_xy, math.sqrt(node._cov_xy))
                    if node._cov_gate:
                        cov_txt += ' ok' if quality == 'ok' else ' 불안정'
                batt = '' if node._voltage is None else (' | %.1fV' % node._voltage)
                prompt = ('[x=%.2f y=%.2f yaw=%.0f도 | %s%s] > '
                          % (pose[0], pose[1], math.degrees(pose[2]), cov_txt, batt))

            try:
                line = input(prompt).strip()
            except (EOFError, KeyboardInterrupt):
                break
            if not line:
                continue

            parts = line.split(maxsplit=1)
            cmd = parts[0]
            rest = parts[1] if len(parts) > 1 else ''

            if cmd in ('q', 'quit', 'exit'):
                break
            if cmd in ('h', 'help', '?'):
                print(HELP)
            elif cmd == 'list':
                node.show()
            elif cmd == 'cov':
                if rest.strip() == 'reset':
                    node.reset_cov()
                else:
                    node.show_cov()
            elif cmd == 'del':
                if rest:
                    node.delete(rest.strip())
                else:
                    print('  사용법: del <이름>')
            elif cmd == 'teach':
                if rest:
                    node.teach(rest.strip())
                else:
                    print('  사용법: teach <점검ID>   예: teach FE-01')
            elif cmd == 'warn':
                try:
                    node.set_warn(float(rest.strip()))
                except ValueError:
                    print('  사용법: warn <cov_xy 임계값>   예: warn 0.2')
            elif cmd.startswith('!'):
                # 경고를 건너뛰고 즉시 기록. 현장 값이 임계값보다 높은 상태로
                # 계속 작업할 때 두 번씩 치는 수고를 없앤다.
                node.record(cmd[1:], rest, force=True)
            else:
                node.record(cmd, rest)

    finally:
        node.save()
        print('\n저장 완료: %s (%d 개)' % (node._path, len(node._order)))
        if node._order:
            print('PC 로 가져가려면 (PC 쪽 터미널에서):')
            print('  scp %s@%s:%s .'
                  % (os.environ.get('USER', 'wego'),
                     os.uname().nodename if hasattr(os, 'uname') else 'robot',
                     node._path))

        # 순서가 중요하다: spin 을 먼저 멈추고 스레드를 걷어낸 뒤에 노드를 파괴한다.
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
