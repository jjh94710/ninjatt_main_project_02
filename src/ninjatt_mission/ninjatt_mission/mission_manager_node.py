"""Mission Manager - 순찰 상태 머신 (Patrol Action Server).

상태 흐름
  IDLE -> PATROL_START -> [NAV_TO_POINT -> ALIGN -> OBSERVE/JUDGE -> LOG_RESULT] xN
       -> RECHECK(이상/불확실 지점 재방문) -> RETURN_HOME -> REPORT -> IDLE

설계 원칙
  * 한 지점이 실패해도 순찰은 멈추지 않는다. SKIPPED 로 기록하고 다음 지점으로 간다.
  * Cancel 요청 시 Nav2 goal 을 취소하고 즉시 정지한다. (필수 시험 T-013)
  * 실제 판정은 inspector 노드(InspectPoint 액션)가 한다. 여기서는 순서/예외만 관리한다.

TODO(팀): 아래 항목은 실제 로봇/현장 튜닝이 필요하다.
  - nav_timeout_s : 지점 간 최대 거리 기준으로 실측 후 조정
  - align_settle_s: 도착 후 흔들림이 멎는 시간 실측 (depth 노이즈에 직결)
  - LOCALIZATION_LOST 감지: /amcl_pose covariance 임계값 감시 추가
"""

from __future__ import annotations

import time
from datetime import datetime

import rclpy
from builtin_interfaces.msg import Duration as DurationMsg
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Empty

from ninjatt_interfaces.action import InspectPoint, Patrol
from ninjatt_interfaces.msg import ExtinguisherStatus, MissionState

from ninjatt_mission.point_registry import load_registry
from ninjatt_mission.report_writer import status_to_dict, write_report

ABNORMAL = (ExtinguisherStatus.STATUS_DISPLACED,
            ExtinguisherStatus.STATUS_MISSING,
            ExtinguisherStatus.STATUS_BLOCKED)


class MissionManager(Node):

    def __init__(self) -> None:
        super().__init__('mission_manager')
        self._cb = ReentrantCallbackGroup()

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('inspection_points_file', '')
        self.declare_parameter('trajectories_file', '')
        self.declare_parameter('report_dir', '~/ninjatt_reports')
        self.declare_parameter('nav_timeout_s', 90.0)
        self.declare_parameter('nav_retry_count', 3)
        self.declare_parameter('align_settle_s', 1.0)
        self.declare_parameter('home_waypoint', 'WP_HOME')
        self.declare_parameter('stuck_backup_m', 0.30)        # 0 이하면 후진 안 함
        self.declare_parameter('stuck_backup_speed', 0.10)
        self.declare_parameter('stuck_backup_max', 2)          # 한 지점당 최대 횟수
        self.declare_parameter('relocalize_nomotion_count', 4)  # 0 이면 재정렬 안 함

        g = self.get_parameter
        self._report_dir = str(g('report_dir').value)
        self._nav_timeout = float(g('nav_timeout_s').value)
        self._nav_retry = int(g('nav_retry_count').value)
        self._settle = float(g('align_settle_s').value)
        self._home = str(g('home_waypoint').value)
        self._backup_m = float(g('stuck_backup_m').value)
        self._backup_speed = abs(float(g('stuck_backup_speed').value))
        self._backup_max = int(g('stuck_backup_max').value)
        self._nomotion_count = max(0, int(g('relocalize_nomotion_count').value))

        self._registry = load_registry(str(g('waypoints_file').value),
                                       str(g('inspection_points_file').value),
                                       str(g('trajectories_file').value))
        for err in self._registry.validate():
            self.get_logger().warn('[config] %s' % err)

        self._state_pub = self.create_publisher(MissionState, '/ninjatt/mission_state', 10)
        self._say_pub = self.create_publisher(String, '/ninjatt/audio/play', 10)

        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose',
                                 callback_group=self._cb)
        self._inspect = ActionClient(self, InspectPoint, 'inspect_point',
                                     callback_group=self._cb)
        # Nav2 behavior_server 의 BackUp 동작 (nav2_params.yaml behavior_plugins 에 backup 포함)
        self._backup = ActionClient(self, BackUp, 'backup', callback_group=self._cb)
        # 후진 전후 재정렬용 (AMCL nomotion update, costmap 초기화)
        self._nomotion = self.create_client(Empty, 'request_nomotion_update',
                                            callback_group=self._cb)
        self._clear_local = self.create_client(
            ClearEntireCostmap, 'local_costmap/clear_entirely_local_costmap',
            callback_group=self._cb)
        self._clear_global = self.create_client(
            ClearEntireCostmap, 'global_costmap/clear_entirely_global_costmap',
            callback_group=self._cb)

        self._server = ActionServer(
            self, Patrol, 'patrol',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=self._cb)

        self._nav_goal_handle = None
        self._state = MissionState.IDLE
        self.create_timer(1.0, self._publish_state)
        self.get_logger().info('mission_manager 준비 완료')

    # -------------------------------------------------------------- 상태
    def _set_state(self, state: int, detail: str = '') -> None:
        self._state = state
        self._detail = detail
        self._publish_state()

    def _publish_state(self) -> None:
        msg = MissionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = self._state
        msg.state_name = {
            MissionState.IDLE: 'IDLE', MissionState.PATROL_START: 'PATROL_START',
            MissionState.NAV_TO_POINT: 'NAV_TO_POINT', MissionState.ALIGN: 'ALIGN',
            MissionState.OBSERVE: 'OBSERVE', MissionState.JUDGE: 'JUDGE',
            MissionState.LOG_RESULT: 'LOG_RESULT', MissionState.RECHECK: 'RECHECK',
            MissionState.RETURN_HOME: 'RETURN_HOME', MissionState.REPORT: 'REPORT',
            MissionState.NAV_FAILED: 'NAV_FAILED', MissionState.CANCELLED: 'CANCELLED',
        }.get(self._state, 'UNKNOWN')
        msg.trajectory_name = getattr(self, '_traj_name', '')
        msg.current_point_id = getattr(self, '_current_point', '')
        msg.point_index = getattr(self, '_index', 0)
        msg.point_total = getattr(self, '_total', 0)
        msg.progress_percent = getattr(self, '_progress', 0)
        msg.detail = getattr(self, '_detail', '')
        self._state_pub.publish(msg)

    def _say(self, key: str) -> None:
        self._say_pub.publish(String(data=key))

    # ------------------------------------------------------------ 저수준
    def _spin_future(self, future, timeout_s: float):
        start = time.time()
        while not future.done():
            if time.time() - start > timeout_s:
                return None
            time.sleep(0.05)
        return future.result()

    def _goto(self, wp_name: str, goal_handle) -> bool:
        """waypoint 로 이동. 성공 True / 실패·취소 False."""
        wp = self._registry.waypoint(wp_name)
        if wp is None:
            self.get_logger().error('waypoint 미정의: %s' % wp_name)
            return False

        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = wp.x
        pose.pose.position.y = wp.y
        qx, qy, qz, qw = wp.quaternion()
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        if not self._nav.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('navigate_to_pose 서버 없음 (Nav2 미기동?)')
            return False

        backups_left = self._backup_max if self._backup_m > 0.0 else 0
        attempt = 1
        while attempt <= self._nav_retry:
            self._set_state(MissionState.NAV_TO_POINT,
                            '%s (%d/%d)' % (wp_name, attempt, self._nav_retry))
            pose.header.stamp = self.get_clock().now().to_msg()
            outcome = self._nav_once(pose, wp_name, goal_handle,
                                     watch_stuck=backups_left > 0)

            if outcome == 'ok':
                return True
            if outcome == 'cancel':
                return False
            if outcome == 'stuck':
                # 막혀서 스스로 끊은 것은 재시도 횟수로 치지 않는다 (backups_left 로 제한)
                backups_left -= 1
                self.get_logger().warn(
                    '%s 로 가는 중 막힘 (Nav2 복구 시작) - %.2f m 후진 후 다시 출발'
                    % (wp_name, self._backup_m))
                self._back_off(goal_handle)
                if goal_handle.is_cancel_requested:
                    return False
                continue
            if outcome == 'timeout':
                # 복구 없이 제한 시간을 다 쓴 것도 위치가 틀어져 헛돈 경우였다
                # (2026-09-14 fe_3, 후진 뒤 184 초). 재시도 전에 위치부터 다시 맞춘다.
                self._relocalize(goal_handle)
                if goal_handle.is_cancel_requested:
                    return False

            self._set_state(MissionState.NAV_FAILED, wp_name)
            time.sleep(1.0)
            attempt += 1

        return False

    def _nav_once(self, pose: PoseStamped, wp_name: str, goal_handle,
                  watch_stuck: bool) -> str:
        """NavigateToPose 한 번. 반환: 'ok' / 'fail' / 'stuck' / 'timeout' / 'cancel'.

        watch_stuck 이면 Nav2 feedback 의 number_of_recoveries 를 본다.
        Nav2 는 컨트롤러·플래너가 진행을 포기했을 때만 spin/wait/backup 복구를 시작하므로
        이 값이 0 에서 올라가는 순간을 '지나갈 수 없는 상황' 으로 본다.
        Nav2 기본 복구 순서는 spin -> wait -> backup(0.05 m/s) 이라 후진까지 너무 오래 걸려
        미션 제한 시간을 먼저 넘긴다. 그래서 첫 복구 시점에 끊고 미션이 직접 후진시킨다.
        """
        recoveries = [0]

        def on_feedback(msg) -> None:
            recoveries[0] = int(msg.feedback.number_of_recoveries)

        goal = NavigateToPose.Goal()
        goal.pose = pose
        handle = self._spin_future(
            self._nav.send_goal_async(goal, feedback_callback=on_feedback), 5.0)
        if handle is None or not handle.accepted:
            self.get_logger().warn('Nav2 goal 거부: %s' % wp_name)
            return 'fail'

        self._nav_goal_handle = handle
        result_future = handle.get_result_async()
        start = time.time()
        try:
            while not result_future.done():
                if goal_handle.is_cancel_requested:
                    handle.cancel_goal_async()
                    return 'cancel'
                if watch_stuck and recoveries[0] > 0:
                    handle.cancel_goal_async()
                    self._spin_future(result_future, 3.0)   # 컨트롤러가 손을 뗄 때까지
                    return 'stuck'
                if time.time() - start > self._nav_timeout:
                    self.get_logger().warn('Nav2 타임아웃: %s' % wp_name)
                    handle.cancel_goal_async()
                    self._spin_future(result_future, 3.0)   # 멈춘 뒤에 재정렬해야 한다
                    return 'timeout'
                time.sleep(0.1)
        finally:
            self._nav_goal_handle = None

        status = result_future.result().status
        if status == 4:      # STATUS_SUCCEEDED
            return 'ok'
        self.get_logger().warn('Nav2 실패 status=%d (%s)' % (status, wp_name))
        return 'fail'

    def _inspect_point(self, point_id: str, goal_handle):
        """InspectPoint 액션 호출. 결과 ExtinguisherStatus 또는 None."""
        if not self._inspect.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('inspect_point 서버 없음')
            return None

        goal = InspectPoint.Goal()
        goal.point_id = point_id
        goal.observe_duration_s = 0.0        # config 값 사용
        goal.save_image_on_abnormal = True

        send_future = self._inspect.send_goal_async(goal)
        handle = self._spin_future(send_future, 5.0)
        if handle is None or not handle.accepted:
            return None

        result_future = handle.get_result_async()
        start = time.time()
        while not result_future.done():
            if goal_handle.is_cancel_requested:
                handle.cancel_goal_async()
                return None
            if time.time() - start > 30.0:
                handle.cancel_goal_async()
                return None
            time.sleep(0.05)

        return result_future.result().result.result

    def _back_off(self, goal_handle) -> None:
        """막혔을 때 짧게 후진해 경로를 다시 잡을 공간을 만든다.

        앞이 소화기·물체로 막히고 옆이 벽이면 제자리 회전으로도 빠져나오지 못해
        Nav2 타임아웃이 났다 (2026-09-14 fe_1 -> fe_3). _nav_once 가 막힘을 감지하면 호출된다.

        실패해도 순찰은 계속한다. 이어지는 _nav_once 가 같은 지점으로 다시 출발한다.

        막힘의 상당수는 실제 장애물이 아니라 AMCL 위치가 틀어져 벽 스캔이 복도 안쪽 칸에
        찍힌 가짜 장애물이었다 (2026-09-14 fe_3, WP_HOME. /odometry/filtered 30 Hz 정상,
        스왑 0 이라 TF 지연은 아님). 그래서 후진 앞뒤로 재정렬을 붙인다.
        """
        if self._backup_m <= 0.0 or self._backup_speed <= 0.0:
            return
        # BackUp 은 local costmap 으로 충돌을 검사한다. 뒤에 가짜 장애물이 있으면 바로 멈추므로 먼저 지운다.
        self._call(self._clear_local, ClearEntireCostmap.Request())
        self._run_backup(goal_handle)
        if goal_handle.is_cancel_requested:
            return
        self._relocalize(goal_handle)

    def _run_backup(self, goal_handle) -> None:
        if not self._backup.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('backup 서버 없음 - 후진 생략')
            return

        allowance = self._backup_m / self._backup_speed * 3.0 + 2.0
        goal = BackUp.Goal()
        goal.target.x = self._backup_m            # 거리 (behavior 가 뒤로 이만큼 간다)
        goal.speed = self._backup_speed
        goal.time_allowance = DurationMsg(sec=int(allowance))

        self._set_state(MissionState.NAV_TO_POINT, 'backup %.2f m' % self._backup_m)
        handle = self._spin_future(self._backup.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            self.get_logger().warn('backup goal 거부 - 후진 생략')
            return

        result_future = handle.get_result_async()
        start = time.time()
        while not result_future.done():
            if goal_handle.is_cancel_requested:
                handle.cancel_goal_async()
                return
            if time.time() - start > allowance + 2.0:
                handle.cancel_goal_async()
                self.get_logger().warn('backup 시간 초과 - 그대로 출발')
                return
            time.sleep(0.05)

        status = result_future.result().status
        if status != 4:      # STATUS_SUCCEEDED
            # 뒤에 장애물이 있으면 behavior 가 스스로 멈추고 실패를 돌려준다
            self.get_logger().warn('backup 실패 status=%d - 그대로 출발' % status)

    def _relocalize(self, goal_handle) -> None:
        """멈춘 상태에서 AMCL 을 스캔으로 다시 맞추고, 틀린 위치로 찍힌 장애물을 지운다.

        AMCL 은 update_min_d/update_min_a 만큼 움직여야 갱신하므로 정지 중에는 위치가 그대로다.
        request_nomotion_update 는 움직임 없이 다음 스캔으로 필터를 갱신시킨다.
        움직임 노이즈 없이 반복하면 파티클이 좁혀져 틀린 위치를 과신할 수 있어 몇 번만 부른다.
        """
        if self._nomotion_count <= 0:
            return
        self._set_state(MissionState.NAV_TO_POINT, 'relocalize')
        self.get_logger().info('재정렬: nomotion update %d 회 + costmap 초기화' % self._nomotion_count)
        for _ in range(self._nomotion_count):
            if goal_handle.is_cancel_requested:
                return
            if not self._call(self._nomotion, Empty.Request()):
                break
            time.sleep(0.4)      # /scan ~6 Hz. 호출마다 스캔이 한 번은 들어오게
        # 보정 전 위치로 찍힌 장애물을 지운다. 다음 스캔부터 보정된 위치로 다시 채워진다.
        self._call(self._clear_local, ClearEntireCostmap.Request())
        self._call(self._clear_global, ClearEntireCostmap.Request())

    def _call(self, client, request, timeout_s: float = 2.0) -> bool:
        if not client.wait_for_service(timeout_sec=timeout_s):
            self.get_logger().warn('%s 서비스 없음 - 생략' % client.srv_name)
            return False
        return self._spin_future(client.call_async(request), timeout_s) is not None

    @staticmethod
    def _skipped(point_id: str, name: str) -> ExtinguisherStatus:
        st = ExtinguisherStatus()
        st.point_id = point_id
        st.point_name = name
        st.status = ExtinguisherStatus.STATUS_SKIPPED
        st.status_name = 'SKIPPED'
        st.note = 'Nav2 도달 실패로 점검하지 못함'
        return st

    # -------------------------------------------------------------- 순찰
    def _execute(self, goal_handle):
        req = goal_handle.request
        self._traj_name = req.trajectory_name
        sequence = self._registry.trajectory(req.trajectory_name)

        result = Patrol.Result()
        if not sequence:
            result.success = False
            result.message = '정의되지 않은 trajectory: %s' % req.trajectory_name
            goal_handle.abort()
            return result

        started_at = datetime.now()
        t0 = time.time()
        self._set_state(MissionState.PATROL_START, req.trajectory_name)
        self._say('patrol_start')

        statuses = []
        recheck_ids = []
        self._total = len(sequence)
        feedback = Patrol.Feedback()

        for i, wp_name in enumerate(sequence):
            if goal_handle.is_cancel_requested:
                return self._on_cancel(goal_handle, result, statuses,
                                       started_at, t0, req.trajectory_name)

            self._index = i + 1
            self._progress = int(100 * (i + 1) / max(1, len(sequence)))
            point = self._registry.point_at(wp_name)
            self._current_point = point.point_id if point else ''

            feedback.current_point_id = self._current_point
            feedback.point_index = self._index
            feedback.point_total = self._total
            feedback.progress_percent = self._progress
            feedback.state_name = 'NAV_TO_POINT'
            goal_handle.publish_feedback(feedback)

            if not self._goto(wp_name, goal_handle):
                if goal_handle.is_cancel_requested:
                    return self._on_cancel(goal_handle, result, statuses,
                                           started_at, t0, req.trajectory_name)
                if point is not None:
                    statuses.append(self._skipped(point.point_id, point.name))
                    self._say('nav_failed')
                continue

            if point is None:          # 단순 경유점
                continue

            self._set_state(MissionState.ALIGN, point.point_id)
            time.sleep(self._settle)   # 흔들림이 멎어야 depth 가 안정된다

            self._set_state(MissionState.OBSERVE, point.point_id)
            st = self._inspect_point(point.point_id, goal_handle)
            if st is None:
                if goal_handle.is_cancel_requested:
                    return self._on_cancel(goal_handle, result, statuses,
                                           started_at, t0, req.trajectory_name)
                st = self._skipped(point.point_id, point.name)

            self._set_state(MissionState.LOG_RESULT, st.status_name)
            statuses.append(st)

            if st.status in ABNORMAL:
                self._say('alert_abnormal')
                self.get_logger().warn('이상 감지 [%s] %s' % (st.point_id, st.note))
            elif st.status == ExtinguisherStatus.STATUS_UNCERTAIN:
                recheck_ids.append(point.point_id)

        # ------------------------------------------------------ 재점검
        if req.recheck_abnormal and recheck_ids and not goal_handle.is_cancel_requested:
            self._set_state(MissionState.RECHECK, '%d 지점' % len(recheck_ids))
            self._say('recheck_start')
            for pid in recheck_ids:
                point = self._registry.points.get(pid)
                if point is None or goal_handle.is_cancel_requested:
                    continue
                if not self._goto(point.waypoint, goal_handle):
                    continue
                time.sleep(self._settle)
                st = self._inspect_point(pid, goal_handle)
                if st is None:
                    continue
                # 재점검 결과로 기존 결과를 교체한다
                statuses = [s for s in statuses if s.point_id != pid]
                st.note = '[재점검] ' + st.note
                statuses.append(st)

        # ------------------------------------------------------ 복귀/보고
        self._set_state(MissionState.RETURN_HOME, self._home)
        home_t0 = time.time()
        if self._goto(self._home, goal_handle):
            self.get_logger().info('복귀 완료: %s (%.1f 초)' % (self._home, time.time() - home_t0))
        elif goal_handle.is_cancel_requested:
            self.get_logger().warn('복귀 중 취소 요청: %s (%.1f 초)'
                                   % (self._home, time.time() - home_t0))
        else:
            self.get_logger().warn('복귀 실패: %s (%.1f 초) - 현재 위치에서 리포트를 남긴다'
                                   % (self._home, time.time() - home_t0))

        self._set_state(MissionState.REPORT)
        paths = self._write(statuses, req.trajectory_name, started_at, t0)
        self._say('patrol_done')

        result.report = self._build_report(statuses, req.trajectory_name, started_at, t0)
        result.success = True
        result.message = '순찰 완료. 리포트: %s' % paths.get('html', '')
        self._set_state(MissionState.IDLE)
        goal_handle.succeed()
        return result

    def _on_cancel(self, goal_handle, result, statuses, started_at, t0, traj):
        self._set_state(MissionState.CANCELLED)
        self._say('cancelled')
        self._write(statuses, traj + '_cancelled', started_at, t0)
        result.report = self._build_report(statuses, traj, started_at, t0)
        result.success = False
        result.message = '사용자 취소로 안전 정지'
        goal_handle.canceled()
        self._set_state(MissionState.IDLE)
        return result

    def _write(self, statuses, traj, started_at, t0):
        try:
            return write_report([status_to_dict(s) for s in statuses], traj,
                                started_at.strftime('%Y-%m-%d %H:%M:%S'),
                                datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
                                time.time() - t0, self._report_dir)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error('리포트 저장 실패: %s' % exc)
            return {}

    def _build_report(self, statuses, traj, started_at, t0):
        from ninjatt_interfaces.msg import InspectionReport
        rep = InspectionReport()
        rep.header.stamp = self.get_clock().now().to_msg()
        rep.trajectory_name = traj
        rep.results = list(statuses)
        rep.total_count = len(statuses)
        rep.ok_count = sum(1 for s in statuses
                           if s.status == ExtinguisherStatus.STATUS_OK)
        rep.skipped_count = sum(1 for s in statuses
                                if s.status == ExtinguisherStatus.STATUS_SKIPPED)
        rep.abnormal_count = rep.total_count - rep.ok_count - rep.skipped_count
        rep.duration_s = float(time.time() - t0)
        return rep


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
