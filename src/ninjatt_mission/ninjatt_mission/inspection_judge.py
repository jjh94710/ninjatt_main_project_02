"""소화기 '제자리 판정' 로직 (ROS 비의존).

핵심 판정 흐름
  1) 관측 구간 N 프레임 수집
  2) 기준 좌표 주변 max_search_radius_m 안의 fire_extinguisher 검출만 후보로 채택
  3) 후보가 잡힌 프레임 비율(detect_ratio)로 존재 여부 다수결
  4) 후보 좌표들의 중앙값 -> 기준 좌표와 XY 거리 계산
  5) 상태 분류 (BLOCKED > MISSING > DISPLACED > OK)

왜 좌표 비교인가:
  bounding box 유무만 보면 "소화기가 화면에 보인다"밖에 말하지 못한다.
  기준 map 좌표와의 거리를 재야 '제자리에 있다'를 판정할 수 있고,
  그래야 검출 결과가 로봇 행동(경고/재점검/기록)으로 이어진다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

# ExtinguisherStatus.msg 의 상수와 반드시 일치시킬 것
STATUS_OK = 0
STATUS_DISPLACED = 1
STATUS_MISSING = 2
STATUS_BLOCKED = 3
STATUS_UNCERTAIN = 4
STATUS_SKIPPED = 5

STATUS_NAMES = {
    STATUS_OK: 'OK',
    STATUS_DISPLACED: 'DISPLACED',
    STATUS_MISSING: 'MISSING',
    STATUS_BLOCKED: 'BLOCKED',
    STATUS_UNCERTAIN: 'UNCERTAIN',
    STATUS_SKIPPED: 'SKIPPED',
}


@dataclass
class JudgeParams:
    """판정 임계값. config/inspection_params.yaml 에서 주입한다."""

    class_extinguisher: str = 'fire_extinguisher'
    class_sign: str = 'extinguisher_sign'
    class_stand: str = 'extinguisher_stand'
    class_obstacle: str = 'obstacle_box'

    default_tolerance_m: float = 0.30      # 이 거리 이내면 제자리
    max_search_radius_m: float = 3.0       # 이 밖의 검출은 다른 지점 소화기로 간주
    blockage_radius_m: float = 0.60        # 기준 위치 이 반경 안의 적치물 -> BLOCKED
    min_detect_ratio: float = 0.5          # 프레임 과반 검출되어야 '존재'
    min_frames: int = 6                    # 관측 프레임이 이보다 적으면 UNCERTAIN
    min_confidence: float = 0.45


@dataclass
class Sample:
    """한 프레임에서 나온 검출 1건 (Detection.msg 를 평평하게 옮긴 것)."""

    class_name: str
    confidence: float
    has_position: bool = False
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    frame_index: int = 0
    # 카메라 optical frame 좌표 (x=오른쪽, y=아래, z=정면).
    # 상대측정은 이 값을 쓴다. map 좌표와 달리 AMCL 오차가 섞이지 않는다.
    cx: float = 0.0
    cy: float = 0.0
    cz: float = 0.0


@dataclass
class JudgeResult:
    status: int
    status_name: str = ''
    offset_m: float = 0.0
    confidence: float = 0.0
    detect_count: int = 0
    frame_count: int = 0
    measured: Optional[Tuple[float, float, float]] = None
    note: str = ''
    candidates: List[Sample] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not self.status_name:
            self.status_name = STATUS_NAMES.get(self.status, 'UNKNOWN')

    @property
    def is_abnormal(self) -> bool:
        return self.status in (STATUS_DISPLACED, STATUS_MISSING, STATUS_BLOCKED)

    @property
    def needs_recheck(self) -> bool:
        return self.status == STATUS_UNCERTAIN


def _dist_xy(ax: float, ay: float, bx: float, by: float) -> float:
    return math.hypot(ax - bx, ay - by)


def _median(values: Sequence[float]) -> float:
    s = sorted(values)
    n = len(s)
    if n == 0:
        return 0.0
    mid = n // 2
    return s[mid] if n % 2 else (s[mid - 1] + s[mid]) / 2.0


def judge_point(samples: Sequence[Sample],
                expected: Tuple[float, float, float],
                frame_count: int,
                tolerance_m: Optional[float] = None,
                params: Optional[JudgeParams] = None) -> JudgeResult:
    """관측 샘플들로 한 지점의 상태를 판정한다.

    samples     : 관측 구간 동안 수집된 모든 검출 (여러 프레임, 여러 클래스 혼재)
    expected    : 등록된 기준 map 좌표 (x, y, z)
    frame_count : 실제 관측된 프레임 수 (검출 0건인 프레임 포함)
    """
    prm = params or JudgeParams()
    tol = float(tolerance_m if tolerance_m is not None else prm.default_tolerance_m)
    ex, ey = float(expected[0]), float(expected[1])

    if frame_count < prm.min_frames:
        return JudgeResult(status=STATUS_UNCERTAIN, frame_count=frame_count,
                           note='관측 프레임 부족 (%d/%d)' % (frame_count, prm.min_frames))

    usable = [s for s in samples if s.confidence >= prm.min_confidence]

    # --- 후보 소화기: 기준 좌표 주변 max_search_radius_m 안에서 검출된 것만 ---
    candidates = [
        s for s in usable
        if s.class_name == prm.class_extinguisher and s.has_position
        and _dist_xy(s.x, s.y, ex, ey) <= prm.max_search_radius_m
    ]

    # depth 가 무효라 좌표가 없는 소화기 검출 (판정 불가 신호)
    no_depth_hits = [s for s in usable
                     if s.class_name == prm.class_extinguisher and not s.has_position]

    # --- 적치물이 기준 좌표 근처에 있는가 ---
    blockers = [
        s for s in usable
        if s.class_name == prm.class_obstacle and s.has_position
        and _dist_xy(s.x, s.y, ex, ey) <= prm.blockage_radius_m
    ]
    blocked_frames = len({s.frame_index for s in blockers})
    is_blocked = blocked_frames >= max(1, int(frame_count * prm.min_detect_ratio))

    detect_frames = len({s.frame_index for s in candidates})
    detect_ratio = detect_frames / float(frame_count)

    # ---------------------------------------------------------------- 미검출
    if detect_ratio < prm.min_detect_ratio:
        # 소화기는 보이는데 depth 만 무효인 경우 -> 판정 불가
        nd_frames = len({s.frame_index for s in no_depth_hits})
        if nd_frames / float(frame_count) >= prm.min_detect_ratio:
            return JudgeResult(
                status=STATUS_UNCERTAIN, frame_count=frame_count, detect_count=nd_frames,
                note='소화기는 보이나 depth 무효 (반사/거리/정렬 확인 필요)')

        if is_blocked:
            return JudgeResult(
                status=STATUS_BLOCKED, frame_count=frame_count, detect_count=detect_frames,
                note='기준 위치 앞이 적치물로 막힘 (소화기 미검출 - 가려졌을 가능성)')

        # 거치대/표지판이 보이면 "여기 있어야 하는데 없다"가 확정된다
        anchor = [s for s in usable if s.class_name in (prm.class_stand, prm.class_sign)]
        if anchor:
            return JudgeResult(
                status=STATUS_MISSING, frame_count=frame_count, detect_count=detect_frames,
                note='거치대/표지판은 검출되나 소화기 없음')

        return JudgeResult(
            status=STATUS_MISSING, frame_count=frame_count, detect_count=detect_frames,
            note='소화기 미검출 (검출률 %.0f%%)' % (detect_ratio * 100.0))

    # ---------------------------------------------------------------- 검출됨
    mx = _median([s.x for s in candidates])
    my = _median([s.y for s in candidates])
    mz = _median([s.z for s in candidates])
    offset = _dist_xy(mx, my, ex, ey)
    conf = sum(s.confidence for s in candidates) / len(candidates)

    common = dict(offset_m=offset, confidence=conf, detect_count=detect_frames,
                  frame_count=frame_count, measured=(mx, my, mz), candidates=candidates)

    if is_blocked:
        note = '소화기는 제자리이나 앞이 적치물로 막힘 (이탈 %.2f m)' % offset
        return JudgeResult(status=STATUS_BLOCKED, note=note, **common)

    if offset <= tol:
        note = '정상 (기준 대비 %.2f m / 허용 %.2f m)' % (offset, tol)
        return JudgeResult(status=STATUS_OK, note=note, **common)

    note = '위치 이탈 %.2f m (허용 %.2f m)' % (offset, tol)
    return JudgeResult(status=STATUS_DISPLACED, note=note, **common)


def teach_position(samples: Sequence[Sample],
                   class_name: str = 'fire_extinguisher',
                   min_confidence: float = 0.45):
    """티칭 모드용: 정상 상태 관측 샘플에서 기준 좌표와 산포를 뽑는다.

    returns: (좌표 또는 None, stddev_m, sample_count)
    stddev 가 크면(예: 0.1 m 초과) 관측 자세가 나쁜 것이므로 재티칭해야 한다.
    """
    pts = [s for s in samples
           if s.class_name == class_name and s.has_position and s.confidence >= min_confidence]
    if not pts:
        return None, 0.0, 0

    mx = _median([s.x for s in pts])
    my = _median([s.y for s in pts])
    mz = _median([s.z for s in pts])

    if len(pts) > 1:
        var = sum(_dist_xy(s.x, s.y, mx, my) ** 2 for s in pts) / len(pts)
        stddev = math.sqrt(var)
    else:
        stddev = 0.0

    return (mx, my, mz), stddev, len(pts)


# --------------------------------------------------------------------------
# localization 게이트
#
# 이 지도는 남북 약 80 m 의 평행 직선 복도로 이루어져 있다.
# 복도 한복판에서는 라이다에 20 m 내내 같은 그림이 보이므로
# AMCL 이 복도 축 방향으로 미끄러진다 (위치는 알지만 '어디까지 왔는지'를 잃는다).
#
# 이때 로봇 자기 위치가 0.5 m 밀리면 TF 로 변환한 소화기 map 좌표도 그대로 0.5 m 밀린다.
# -> 멀쩡한 소화기가 전부 DISPLACED 로 뒤집힌다.
# -> YOLO 도 depth 도 좌표 계산도 전부 정상인데 결과만 틀리는, 가장 찾기 어려운 고장.
#
# 그래서 판정 직전에 localization 품질을 확인하고,
# 신뢰할 수 없으면 상태를 바꾸지 말고 UNCERTAIN 으로 '보류'한다.
# UNCERTAIN 은 순찰 끝에 자동 재방문되므로, 그때 다시 재면 된다.
# --------------------------------------------------------------------------

def localization_ok(cov_xy: Optional[float], cov_yaw: Optional[float],
                    max_cov_xy: float, max_cov_yaw: float) -> bool:
    """공분산이 임계값 이내인가. 미수신(None)이면 판단하지 않고 True."""
    if cov_xy is None or cov_yaw is None:
        return True
    return cov_xy <= max_cov_xy and cov_yaw <= max_cov_yaw


def apply_localization_gate(result: JudgeResult,
                            cov_xy: Optional[float], cov_yaw: Optional[float],
                            max_cov_xy: float = 0.05,
                            max_cov_yaw: float = 0.06,
                            enabled: bool = True) -> JudgeResult:
    """localization 이 불량이면 판정을 UNCERTAIN 으로 보류한다.

    측정값(offset_m, measured, detect_count)은 지우지 않고 그대로 남긴다.
    리포트에서 "0.82 m 이탈로 측정됐으나 위치추정 불안정으로 보류" 를 읽을 수 있어야
    나중에 원인 분석이 가능하다.

    이미 UNCERTAIN 인 결과는 그대로 둔다 (사유를 덮어쓰지 않는다).
    """
    if not enabled or result.status == STATUS_UNCERTAIN:
        return result
    if localization_ok(cov_xy, cov_yaw, max_cov_xy, max_cov_yaw):
        return result

    original = result.status_name
    detail = '위치추정 불안정 (cov_xy=%.3f/%.3f cov_yaw=%.3f/%.3f)' % (
        cov_xy if cov_xy is not None else -1.0, max_cov_xy,
        cov_yaw if cov_yaw is not None else -1.0, max_cov_yaw)

    result.status = STATUS_UNCERTAIN
    result.status_name = STATUS_NAMES[STATUS_UNCERTAIN]
    result.note = '%s -> 판정 보류. 원래 판정 %s (%s)' % (detail, original, result.note)
    return result


# --------------------------------------------------------------------------
# 상대측정 판정 (표지판 기준)
#
# 절대 map 좌표 판정은 AMCL 오차를 그대로 떠안는다.
# 이 건물은 80 m 평행 복도라 복도 축 방향 공분산이 크고(std 0.2~0.4 m),
# 판정 허용오차 0.30 m 를 위치추정 오차가 거의 다 먹어버린다.
#
# 표지판은 벽에 고정되어 절대 움직이지 않는다.
# 소화기와 표지판을 "같은 프레임의 카메라 좌표"에서 재면
# 로봇이 어디에 있든 그 사이 거리는 변하지 않는다. AMCL 이 아예 빠진다.
#
# 단, 3D 거리를 그냥 쓰면 안 된다. 표지판은 벽 위쪽, 소화기는 바닥이라
# 세로 성분이 커서 수평 이탈이 묻힌다.
#     정상       3D 1.20 m
#     0.8 m 이탈 3D 1.44 m   <- 0.24 m 차이밖에 안 난다
# 수평 성분만 보면 이탈이 그대로 드러난다.
#     정상       수평 0.0 m
#     0.8 m 이탈 수평 0.8 m
# --------------------------------------------------------------------------

def horizontal_offset(a: 'Sample', b: 'Sample') -> float:
    """카메라 프레임에서 두 점의 수평 거리 (세로축 y 무시).

    optical frame 은 x=오른쪽, y=아래, z=정면이므로 수평면은 x-z 다.

    이 값이 로봇 자세와 무관한 이유:
      로봇이 이동하면 두 점이 함께 이동하므로 차이는 그대로다.
      로봇이 회전하면 x-z 평면에서 함께 회전하므로 크기는 그대로다.
    """
    return math.hypot(a.cx - b.cx, a.cz - b.cz)


def _pair_by_frame(samples: Sequence[Sample], cls_a: str, cls_b: str,
                   min_confidence: float):
    """프레임마다 두 클래스를 하나씩 짝지어 수평 거리를 낸다.

    좌표가 카메라 기준이므로 반드시 같은 프레임끼리 재야 한다.
    한 프레임에 같은 클래스가 여럿이면 신뢰도가 가장 높은 것을 쓴다.
    """
    frames: dict = {}
    for s in samples:
        # has_position(TF 성공 여부)이 아니라 카메라 좌표 유효성으로 거른다.
        # 상대측정은 TF 를 쓰지 않는 것이 존재 이유이므로, map 프레임이 없어도
        # depth 만 읽혔으면 판정할 수 있어야 한다.
        # cz 는 광축 방향 거리라 유효할 때만 0 보다 크다.
        if s.cz <= 0.0 or s.confidence < min_confidence:
            continue
        if s.class_name not in (cls_a, cls_b):
            continue
        slot = frames.setdefault(s.frame_index, {})
        key = 'a' if s.class_name == cls_a else 'b'
        if key not in slot or s.confidence > slot[key].confidence:
            slot[key] = s

    offsets = []
    for slot in frames.values():
        if 'a' in slot and 'b' in slot:
            offsets.append(horizontal_offset(slot['a'], slot['b']))
    return offsets


def judge_relative(samples: Sequence[Sample],
                   expected_offset_m: float,
                   frame_count: int,
                   tolerance_m: Optional[float] = None,
                   params: Optional[JudgeParams] = None) -> JudgeResult:
    """표지판을 기준으로 소화기의 수평 이탈을 판정한다.

    expected_offset_m 은 정상 상태에서 티칭으로 측정한 값이다.
    소화기가 표지판 바로 아래에 있으면 0 에 가깝다.
    """
    prm = params or JudgeParams()
    tol = float(tolerance_m if tolerance_m is not None else prm.default_tolerance_m)

    if frame_count < prm.min_frames:
        return JudgeResult(status=STATUS_UNCERTAIN, frame_count=frame_count,
                           note='관측 프레임 부족 (%d/%d)' % (frame_count, prm.min_frames))

    usable = [s for s in samples if s.confidence >= prm.min_confidence]
    ext_frames = len({s.frame_index for s in usable
                      if s.class_name == prm.class_extinguisher})
    sign_frames = len({s.frame_index for s in usable
                       if s.class_name == prm.class_sign})

    # 표지판이 안 보이면 이 방식으로는 판정할 수 없다 -> 호출자가 절대좌표로 넘어간다
    if sign_frames / float(frame_count) < prm.min_detect_ratio:
        return JudgeResult(status=STATUS_UNCERTAIN, frame_count=frame_count,
                           note='표지판 미검출 - 상대측정 불가')

    if ext_frames / float(frame_count) < prm.min_detect_ratio:
        return JudgeResult(
            status=STATUS_MISSING, frame_count=frame_count, detect_count=ext_frames,
            note='표지판은 검출되나 소화기 없음 (검출률 %.0f%%)'
                 % (100.0 * ext_frames / frame_count))

    offsets = _pair_by_frame(usable, prm.class_extinguisher, prm.class_sign,
                             prm.min_confidence)
    if not offsets:
        return JudgeResult(status=STATUS_UNCERTAIN, frame_count=frame_count,
                           note='소화기와 표지판이 같은 프레임에 함께 잡히지 않음')

    measured = _median(offsets)
    deviation = abs(measured - expected_offset_m)
    conf = sum(s.confidence for s in usable
               if s.class_name == prm.class_extinguisher) / max(1, ext_frames)

    common = dict(offset_m=deviation, confidence=conf, detect_count=ext_frames,
                  frame_count=frame_count)

    if deviation <= tol:
        note = ('정상 [표지판 기준] 수평 %.2f m / 기준 %.2f m (차이 %.2f m, 허용 %.2f m)'
                % (measured, expected_offset_m, deviation, tol))
        return JudgeResult(status=STATUS_OK, note=note, **common)

    note = ('위치 이탈 [표지판 기준] 수평 %.2f m / 기준 %.2f m (차이 %.2f m, 허용 %.2f m)'
            % (measured, expected_offset_m, deviation, tol))
    return JudgeResult(status=STATUS_DISPLACED, note=note, **common)


def teach_relative(samples: Sequence[Sample],
                   params: Optional[JudgeParams] = None):
    """정상 상태에서 표지판-소화기 수평 거리의 기준값을 측정한다.

    returns: (offset_m 또는 None, stddev_m, 짝지어진 프레임 수)
    stddev 가 크면(예: 0.05 m 초과) 관측 자세가 나쁜 것이므로 재티칭한다.
    """
    prm = params or JudgeParams()
    offsets = _pair_by_frame(samples, prm.class_extinguisher, prm.class_sign,
                             prm.min_confidence)
    if not offsets:
        return None, 0.0, 0

    med = _median(offsets)
    if len(offsets) > 1:
        var = sum((o - med) ** 2 for o in offsets) / len(offsets)
        stddev = math.sqrt(var)
    else:
        stddev = 0.0
    return med, stddev, len(offsets)
