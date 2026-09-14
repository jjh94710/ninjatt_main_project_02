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
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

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
        self.declare_parameter('depart_backup_m', 0.30)       # 0 이하면 후진 안 함
        self.declare_parameter('depart_backup_speed', 0.10)

        g = self.get_parameter
        self._report_dir = str(g('report_dir').value)
        self._nav_timeout = float(g('nav_timeout_s').value)
        self._nav_retry = int(g('nav_retry_count').value)
        self._settle = float(g('align_settle_s').value)
        self._home = str(g('home_waypoint').value)
        self._backup_m = float(g('depart_backup_m').value)
        self._backup_speed = abs(float(g('depart_backup_speed').value))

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

        for attempt in range(1, self._nav_retry + 1):
            self._set_state(MissionState.NAV_TO_POINT,
                            '%s (%d/%d)' % (wp_name, attempt, self._nav_retry))
            goal = NavigateToPose.Goal()
            goal.pose = pose

            send_future = self._nav.send_goal_async(goal)
            handle = self._spin_future(send_future, 5.0)
            if handle is None or not handle.accepted:
                self.get_logger().warn('Nav2 goal 거부: %s' % wp_name)
                continue

            self._nav_goal_handle = handle
            result_future = handle.get_result_async()
            start = time.time()
            while not result_future.done():
                if goal_handle.is_cancel_requested:
                    handle.cancel_goal_async()
                    self._nav_goal_handle = None
                    return False
                if time.time() - start > self._nav_timeout:
                    self.get_logger().warn('Nav2 타임아웃: %s' % wp_name)
                    handle.cancel_goal_async()
                    break
                time.sleep(0.1)

            self._nav_goal_handle = None
            if result_future.done():
                status = result_future.result().status
                if status == 4:      # STATUS_SUCCEEDED
                    return True
                self.get_logger().warn('Nav2 실패 status=%d (%s)' % (status, wp_name))

            self._set_state(MissionState.NAV_FAILED, wp_name)
            time.sleep(1.0)

        return False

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
        """점검 자세에서 떠나기 전에 짧게 후진해 회전할 공간을 만든다.

        점검 자세는 항상 소화기를 1 m 앞에서 바라보고, 다음 목표는 대개 등 뒤에 있다.
        라이다가 소화기·받침대를 장애물로 잡아 앞이 막히고 뒤·옆이 벽이면
        제자리 회전으로도 빠져나오지 못해 Nav2 타임아웃이 났다 (2026-09-14 fe_1 -> fe_3).
        Nav2 기본 복구에도 후진이 있지만 실패가 쌓인 뒤 0.05 m/s 로 느리게 돌아
        미션 제한 시간을 먼저 넘긴다. 그래서 출발 전에 미리 뺀다.

        실패해도 순찰은 계속한다. 이어지는 _goto 가 원래 방식대로 시도한다.
        """
        if self._backup_m <= 0.0 or self._backup_speed <= 0.0:
            return
        if not self._backup.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('backup 서버 없음 - 출발 전 후진 생략')
            return

        allowance = self._backup_m / self._backup_speed * 3.0 + 2.0
        goal = BackUp.Goal()
        goal.target.x = self._backup_m            # 거리 (behavior 가 뒤로 이만큼 간다)
        goal.speed = self._backup_speed
        goal.time_allowance = DurationMsg(sec=int(allowance))

        self._set_state(MissionState.NAV_TO_POINT, 'backup %.2f m' % self._backup_m)
        handle = self._spin_future(self._backup.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            self.get_logger().warn('backup goal 거부 - 출발 전 후진 생략')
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

            self._back_off(goal_handle)     # 소화기 앞에서 빠져나와 다음 지점으로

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
                self._back_off(goal_handle)

        # ------------------------------------------------------ 복귀/보고
        self._set_state(MissionState.RETURN_HOME, self._home)
        self._goto(self._home, goal_handle)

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
