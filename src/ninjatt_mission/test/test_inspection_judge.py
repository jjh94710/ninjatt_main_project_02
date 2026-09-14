"""판정 로직 단위시험 - 로봇/ROS 없이 PC 에서 실행 가능.

    cd ~/ninjatt_ws/src/ninjatt_mission && python3 -m pytest test -v

시험기록서(T-010)의 근거 자료로 그대로 쓸 수 있다.
"""
import pytest


from ninjatt_mission.inspection_judge import (
    STATUS_BLOCKED, STATUS_DISPLACED, STATUS_MISSING, STATUS_OK, STATUS_UNCERTAIN,
    JudgeParams, Sample, judge_point, teach_position,
)

EXPECTED = (3.40, 0.85, 0.20)
PARAMS = JudgeParams()


def frames(n, class_name='fire_extinguisher', x=3.40, y=0.85, conf=0.9,
           has_position=True):
    return [Sample(class_name=class_name, confidence=conf, has_position=has_position,
                   x=x, y=y, z=0.2, frame_index=i) for i in range(n)]


def test_ok_when_at_expected_position():
    r = judge_point(frames(10), EXPECTED, frame_count=10, tolerance_m=0.30)
    assert r.status == STATUS_OK
    assert r.offset_m < 0.05
    assert r.detect_count == 10


def test_ok_within_tolerance():
    # 기준에서 0.20 m -> 허용 0.30 m 이내이므로 정상
    r = judge_point(frames(10, x=3.60), EXPECTED, frame_count=10, tolerance_m=0.30)
    assert r.status == STATUS_OK
    assert 0.19 < r.offset_m < 0.21


def test_displaced_beyond_tolerance():
    # 기준에서 0.80 m 이동 -> 이탈
    r = judge_point(frames(10, x=4.20), EXPECTED, frame_count=10, tolerance_m=0.30)
    assert r.status == STATUS_DISPLACED
    assert 0.79 < r.offset_m < 0.81


def test_missing_when_not_detected():
    r = judge_point([], EXPECTED, frame_count=10)
    assert r.status == STATUS_MISSING


def test_missing_with_stand_evidence():
    # 거치대만 보이고 소화기가 없다 -> MISSING 확정 근거
    samples = frames(10, class_name='extinguisher_stand')
    r = judge_point(samples, EXPECTED, frame_count=10)
    assert r.status == STATUS_MISSING
    assert '거치대' in r.note


def test_far_away_detection_is_not_our_extinguisher():
    # 5 m 밖의 다른 소화기가 잡혀도 이 지점의 것으로 오인하지 않는다
    samples = frames(10, x=8.40)
    r = judge_point(samples, EXPECTED, frame_count=10)
    assert r.status == STATUS_MISSING


def test_blocked_by_obstacle():
    samples = frames(10) + frames(10, class_name='obstacle_box', x=3.45, y=0.90)
    r = judge_point(samples, EXPECTED, frame_count=10)
    assert r.status == STATUS_BLOCKED


def test_uncertain_when_depth_invalid():
    samples = frames(10, has_position=False)
    r = judge_point(samples, EXPECTED, frame_count=10)
    assert r.status == STATUS_UNCERTAIN
    assert 'depth' in r.note


def test_uncertain_when_too_few_frames():
    r = judge_point(frames(3), EXPECTED, frame_count=3)
    assert r.status == STATUS_UNCERTAIN


def test_low_confidence_is_ignored():
    r = judge_point(frames(10, conf=0.20), EXPECTED, frame_count=10)
    assert r.status == STATUS_MISSING


def test_single_outlier_does_not_move_median():
    # 9 프레임 정상 + 1 프레임 튄 값 -> 중앙값이 흔들리지 않아야 한다
    samples = frames(9) + [Sample('fire_extinguisher', 0.9, True, 3.40, 2.50, 0.2, 9)]
    r = judge_point(samples, EXPECTED, frame_count=10, tolerance_m=0.30)
    assert r.status == STATUS_OK


def test_minority_detection_is_missing():
    # 10 프레임 중 3 프레임만 검출 -> 과반 미달
    samples = frames(3)
    r = judge_point(samples, EXPECTED, frame_count=10)
    assert r.status == STATUS_MISSING


def test_teach_position_returns_median_and_stddev():
    pos, stddev, count = teach_position(frames(20))
    assert count == 20
    assert abs(pos[0] - 3.40) < 1e-6
    assert stddev < 1e-6


def test_teach_position_reports_spread():
    samples = [Sample('fire_extinguisher', 0.9, True, 3.40 + 0.1 * (i % 2), 0.85, 0.2, i)
               for i in range(10)]
    pos, stddev, count = teach_position(samples)
    assert count == 10
    assert stddev > 0.04     # 산포가 크면 재티칭 신호


# ---------------------------------------------------------------- localization 게이트

from ninjatt_mission.inspection_judge import (  # noqa: E402
    apply_localization_gate, localization_ok,
)


def test_localization_ok_within_threshold():
    assert localization_ok(0.02, 0.03, 0.05, 0.06)


def test_localization_not_ok_when_xy_high():
    assert not localization_ok(0.12, 0.01, 0.05, 0.06)


def test_localization_not_ok_when_yaw_high():
    assert not localization_ok(0.01, 0.20, 0.05, 0.06)


def test_localization_ok_when_amcl_not_received():
    # 공분산 미수신이면 판단하지 않는다 (게이트가 시스템을 막아서는 안 된다)
    assert localization_ok(None, None, 0.05, 0.06)


def test_gate_holds_displaced_when_localization_bad():
    # 긴 복도에서 AMCL 이 밀려 멀쩡한 소화기가 DISPLACED 로 나온 경우
    r = judge_point(frames(10, x=4.20), EXPECTED, frame_count=10, tolerance_m=0.30)
    assert r.status == STATUS_DISPLACED

    gated = apply_localization_gate(r, cov_xy=0.30, cov_yaw=0.01)
    assert gated.status == STATUS_UNCERTAIN
    assert 'DISPLACED' in gated.note        # 원래 판정을 기록에 남긴다
    assert gated.offset_m > 0.7             # 측정값은 지우지 않는다


def test_gate_passes_when_localization_good():
    r = judge_point(frames(10, x=4.20), EXPECTED, frame_count=10, tolerance_m=0.30)
    gated = apply_localization_gate(r, cov_xy=0.01, cov_yaw=0.01)
    assert gated.status == STATUS_DISPLACED


def test_gate_also_holds_ok_verdict():
    # localization 을 믿을 수 없으면 OK 도 믿을 수 없다 (오차가 상쇄됐을 수 있다)
    r = judge_point(frames(10), EXPECTED, frame_count=10, tolerance_m=0.30)
    assert r.status == STATUS_OK
    assert apply_localization_gate(r, cov_xy=0.30, cov_yaw=0.01).status == STATUS_UNCERTAIN


def test_gate_does_not_overwrite_existing_uncertain_reason():
    r = judge_point(frames(10, has_position=False), EXPECTED, frame_count=10)
    assert r.status == STATUS_UNCERTAIN
    gated = apply_localization_gate(r, cov_xy=0.30, cov_yaw=0.01)
    assert gated.status == STATUS_UNCERTAIN
    assert 'depth' in gated.note            # 원래 사유가 유지된다


def test_gate_can_be_disabled():
    r = judge_point(frames(10, x=4.20), EXPECTED, frame_count=10, tolerance_m=0.30)
    gated = apply_localization_gate(r, cov_xy=9.9, cov_yaw=9.9, enabled=False)
    assert gated.status == STATUS_DISPLACED


def test_gate_skipped_when_no_amcl():
    r = judge_point(frames(10, x=4.20), EXPECTED, frame_count=10, tolerance_m=0.30)
    gated = apply_localization_gate(r, cov_xy=None, cov_yaw=None)
    assert gated.status == STATUS_DISPLACED


# ------------------------------------------------- yaml 로딩 회귀시험
# "waypoints:" 키만 있고 항목이 없는 파일에서 .get('waypoints', []) 가
# 기본값이 아니라 None 을 돌려주어 TypeError 로 죽던 버그.

import os  # noqa: E402
import tempfile  # noqa: E402

from ninjatt_mission.point_registry import load_registry  # noqa: E402


def _write(tmpdir, name, text):
    path = os.path.join(tmpdir, name)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    return path


def test_load_registry_handles_empty_sections():
    with tempfile.TemporaryDirectory() as d:
        wp = _write(d, 'waypoints.yaml', '# 주석만 있고 항목 없음\n\nwaypoints:\n')
        ip = _write(d, 'points.yaml', 'inspection_points:\n')
        tr = _write(d, 'traj.yaml', 'trajectories:\n')
        reg = load_registry(wp, ip, tr)
        assert reg.waypoints == {}
        assert reg.points == {}
        assert reg.trajectories == {}


def test_load_registry_handles_completely_empty_file():
    with tempfile.TemporaryDirectory() as d:
        wp = _write(d, 'waypoints.yaml', '')
        ip = _write(d, 'points.yaml', '')
        tr = _write(d, 'traj.yaml', '')
        reg = load_registry(wp, ip, tr)
        assert reg.waypoints == {}


def test_load_registry_reads_normal_file():
    with tempfile.TemporaryDirectory() as d:
        wp = _write(d, 'waypoints.yaml',
                    'waypoints:\n  - {name: "A", x: 1.0, y: 2.0, yaw: 0.5}\n')
        ip = _write(d, 'points.yaml', 'inspection_points:\n')
        tr = _write(d, 'traj.yaml', 'trajectories:\n  t1:\n    sequence: [A]\n')
        reg = load_registry(wp, ip, tr)
        assert reg.waypoints['A'].x == 1.0
        assert reg.trajectory('t1') == ['A']


def test_load_registry_keeps_untaught_point_empty():
    """expected_object: null 이 (0,0,0) 으로 채워지면 전부 MISSING 으로 판정된다."""
    with tempfile.TemporaryDirectory() as d:
        wp = _write(d, 'waypoints.yaml',
                    'waypoints:\n  - {name: "A", x: 1.0, y: 2.0, yaw: 0.5}\n'
                    '  - {name: "B", x: 3.0, y: 4.0, yaw: 0.0}\n')
        ip = _write(d, 'points.yaml',
                    'inspection_points:\n'
                    '  - {id: "p1", waypoint: "A", expected_object: null, enabled: false}\n'
                    '  - {id: "p2", waypoint: "B", enabled: true}\n'
                    '  - {id: "p3", waypoint: "B", expected_object: {x: 1.0, y: 2.0, z: 0.1}}\n')
        tr = _write(d, 'traj.yaml', 'trajectories:\n')
        reg = load_registry(wp, ip, tr)

        assert reg.points['p1'].expected is None
        assert not reg.points['p1'].has_reference()
        assert reg.points['p2'].expected is None
        assert reg.points['p3'].expected == (1.0, 2.0, 0.1)
        assert reg.points['p3'].has_reference()

        assert reg.point_at('A') is None            # 비활성 -> 경유만
        errors = reg.validate()
        assert any('p1' in e and '지나간다' in e for e in errors)
        assert any('p2' in e and 'enabled 인데' in e for e in errors)
        assert not any('p3' in e for e in errors)


# ------------------------------------------------- 표지판 기준 상대측정

from ninjatt_mission.inspection_judge import (  # noqa: E402
    horizontal_offset, judge_relative, teach_relative,
)


def cam(class_name, cx, cz, cy=0.0, conf=0.9, frame=0):
    """카메라 프레임 좌표를 가진 샘플. optical frame: x=오른쪽 y=아래 z=정면."""
    return Sample(class_name=class_name, confidence=conf, has_position=True,
                  frame_index=frame, cx=cx, cy=cy, cz=cz)


def scene(n, ext_cx, sign_cx=0.0, depth=1.5):
    """n 프레임 동안 소화기와 표지판이 함께 보이는 장면."""
    out = []
    for i in range(n):
        out.append(cam('fire_extinguisher', ext_cx, depth, cy=0.30, frame=i))
        out.append(cam('extinguisher_sign', sign_cx, depth, cy=-0.90, frame=i))
    return out


def test_horizontal_offset_ignores_height():
    # 세로 차이가 커도 수평 거리만 잰다
    a = cam('fire_extinguisher', 0.0, 1.5, cy=0.30)
    b = cam('extinguisher_sign', 0.0, 1.5, cy=-0.90)
    assert horizontal_offset(a, b) == pytest.approx(0.0)


def test_relative_ok_when_below_sign():
    # 소화기가 표지판 바로 아래 -> 수평 0, 기준 0 -> 정상
    r = judge_relative(scene(10, ext_cx=0.0), expected_offset_m=0.0,
                       frame_count=10, tolerance_m=0.30)
    assert r.status == STATUS_OK


def test_relative_displaced_when_moved_sideways():
    # 옆으로 0.8 m -> 기준 0 에서 0.8 m 벗어남
    r = judge_relative(scene(10, ext_cx=0.8), expected_offset_m=0.0,
                       frame_count=10, tolerance_m=0.30)
    assert r.status == STATUS_DISPLACED
    assert r.offset_m == pytest.approx(0.8, abs=0.01)


def test_relative_ok_when_expected_offset_is_nonzero():
    # 원래 표지판에서 0.5 m 옆에 있는 지점이면 0.5 가 정상이다
    r = judge_relative(scene(10, ext_cx=0.5), expected_offset_m=0.5,
                       frame_count=10, tolerance_m=0.30)
    assert r.status == STATUS_OK


def test_relative_is_immune_to_robot_pose():
    """로봇이 통째로 움직여도 판정이 안 바뀐다.

    카메라 좌표가 평행이동해도 두 점의 차이는 그대로이므로
    AMCL 오차가 판정에 들어오지 않는다. 이 방식을 쓰는 이유가 이것이다.
    """
    base = judge_relative(scene(10, ext_cx=0.8), 0.0, 10, tolerance_m=0.30)

    shifted = []
    for s in scene(10, ext_cx=0.8):
        s.cx += 1.7      # 로봇이 옆으로 1.7 m 이동한 것과 같다
        s.cz += 2.3      # 앞뒤로도 2.3 m
        shifted.append(s)
    moved = judge_relative(shifted, 0.0, 10, tolerance_m=0.30)

    assert moved.status == base.status
    assert moved.offset_m == pytest.approx(base.offset_m, abs=1e-6)


def test_relative_missing_when_only_sign():
    samples = [cam('extinguisher_sign', 0.0, 1.5, cy=-0.9, frame=i)
               for i in range(10)]
    r = judge_relative(samples, 0.0, 10)
    assert r.status == STATUS_MISSING


def test_relative_uncertain_when_no_sign():
    # 표지판이 없으면 상대측정 불가 -> 호출자가 절대좌표로 넘어간다
    samples = [cam('fire_extinguisher', 0.0, 1.5, frame=i) for i in range(10)]
    r = judge_relative(samples, 0.0, 10)
    assert r.status == STATUS_UNCERTAIN
    assert '표지판' in r.note


def test_relative_pairs_within_same_frame_only():
    # 소화기는 0~4 프레임, 표지판은 5~9 프레임에만 -> 짝이 없다
    samples = [cam('fire_extinguisher', 0.0, 1.5, frame=i) for i in range(5)]
    samples += [cam('extinguisher_sign', 0.0, 1.5, frame=i) for i in range(5, 10)]
    r = judge_relative(samples, 0.0, 10)
    assert r.status == STATUS_UNCERTAIN


def test_teach_relative_returns_median():
    offset, stddev, count = teach_relative(scene(12, ext_cx=0.42))
    assert count == 12
    assert offset == pytest.approx(0.42, abs=0.01)
    assert stddev < 1e-6


def test_relative_works_without_tf():
    """map 프레임이 없어도(has_position=False) 상대측정은 동작해야 한다.

    Nav2 를 안 띄웠거나 AMCL 이 수렴 전이면 TF 변환이 실패해 has_position 이
    False 로 온다. 상대측정은 카메라 좌표만 쓰므로 그때도 판정할 수 있어야 한다.
    이것이 이 방식을 만든 이유다.
    """
    samples = scene(10, ext_cx=0.8)
    for s in samples:
        s.has_position = False      # TF 실패 상황
    r = judge_relative(samples, expected_offset_m=0.0, frame_count=10,
                       tolerance_m=0.30)
    assert r.status == STATUS_DISPLACED
    assert r.offset_m == pytest.approx(0.8, abs=0.01)


def test_teach_relative_works_without_tf():
    samples = scene(12, ext_cx=0.42)
    for s in samples:
        s.has_position = False
    offset, _stddev, count = teach_relative(samples)
    assert count == 12
    assert offset == pytest.approx(0.42, abs=0.01)
