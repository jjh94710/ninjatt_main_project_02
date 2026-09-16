"""Waypoint / 점검지점 / Trajectory 정의 로더 (ROS 비의존).

파일 3개로 역할을 나눈다.
  waypoints.yaml         : 이름 붙은 로봇 목표 자세 20개 이상 (필수 요건)
  inspection_points.yaml : 점검지점 = waypoint 참조 + 소화기 기준 map 좌표 + 허용오차
  facility_points.yaml   : 시설물 점검지점 = waypoint 참조 (비상계단/엘리베이터 앞 적치 확인)
  trajectories.yaml      : waypoint 이름의 순서 목록 4개 이상 (필수 요건)

waypoint 를 따로 두는 이유: 점검지점과 복도 경유점이 섞이지 않고,
"20개 waypoint / 4개 trajectory" 산출물을 그대로 문서에 붙일 수 있다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import yaml


@dataclass
class Waypoint:
    name: str
    x: float
    y: float
    yaw: float
    description: str = ''

    def quaternion(self) -> Tuple[float, float, float, float]:
        """yaw -> (qx, qy, qz, qw)."""
        half = self.yaw / 2.0
        return 0.0, 0.0, math.sin(half), math.cos(half)


@dataclass
class InspectionPoint:
    point_id: str
    name: str
    waypoint: str
    # 절대 map 기준 좌표. None 이면 아직 티칭하지 않은 지점이다.
    # (0,0,0) 으로 채우면 3 m 탐색 반경 밖이라 전부 MISSING 으로 뒤집히므로 비워 둔다.
    expected: Optional[Tuple[float, float, float]]
    tolerance_m: float = 0.30
    # 표지판 기준 상대측정. 정상 상태에서 티칭으로 잰 수평 거리 [m].
    # None 이면 상대측정을 쓰지 않고 절대 map 좌표로만 판정한다.
    expected_sign_offset_m: Optional[float] = None
    tolerance_rel_m: float = 0.30
    class_name: str = 'fire_extinguisher'
    observe_duration_s: float = 3.0
    check_blockage: bool = True
    enabled: bool = True
    note: str = ''

    def has_reference(self) -> bool:
        """판정에 쓸 기준값이 하나라도 있는가."""
        return self.expected is not None or self.expected_sign_offset_m is not None


@dataclass
class FacilityPoint:
    """비상계단 / 엘리베이터 점검지점.

    소화기와 달리 기준 좌표가 없다. 확인할 것은 "문 앞이 막혀 있는가" 하나이고,
    시설물 종류는 waypoint 로 이미 알기 때문에 비전에 묻지 않는다.
    """

    point_id: str
    name: str
    waypoint: str
    kind: str = '시설물'          # 비상계단 / 비상엘리베이터 / 화물엘리베이터 ...
    observe_duration_s: float = 4.0
    enabled: bool = True
    note: str = ''


@dataclass
class Registry:
    waypoints: Dict[str, Waypoint] = field(default_factory=dict)
    points: Dict[str, InspectionPoint] = field(default_factory=dict)
    facilities: Dict[str, FacilityPoint] = field(default_factory=dict)
    trajectories: Dict[str, List[str]] = field(default_factory=dict)

    def waypoint(self, name: str) -> Optional[Waypoint]:
        return self.waypoints.get(name)

    def point_at(self, waypoint_name: str) -> Optional[InspectionPoint]:
        """해당 waypoint 에 연결된 점검지점 (없으면 단순 경유점)."""
        for p in self.points.values():
            if p.waypoint == waypoint_name and p.enabled:
                return p
        return None

    def facility_at(self, waypoint_name: str) -> Optional[FacilityPoint]:
        """해당 waypoint 에 연결된 시설물 점검지점 (없으면 None)."""
        for f in self.facilities.values():
            if f.waypoint == waypoint_name and f.enabled:
                return f
        return None

    def trajectory(self, name: str) -> List[str]:
        return list(self.trajectories.get(name, []))

    def validate(self) -> List[str]:
        """설계 오류를 조기에 잡는다. 빈 리스트면 정상."""
        errors: List[str] = []
        for p in self.points.values():
            if p.waypoint not in self.waypoints:
                errors.append('점검지점 %s 의 waypoint "%s" 가 정의되지 않았다'
                              % (p.point_id, p.waypoint))
            if not p.has_reference():
                if p.enabled:
                    errors.append('점검지점 %s 는 enabled 인데 기준값(expected_object / '
                                  'expected_sign_offset_m)이 없다. 티칭 전까지 점검하지 못한다'
                                  % p.point_id)
                else:
                    errors.append('점검지점 %s 는 미티칭이라 순찰 때 점검하지 않고 지나간다'
                                  % p.point_id)
        for f in self.facilities.values():
            if f.waypoint not in self.waypoints:
                errors.append('시설물 점검지점 %s 의 waypoint "%s" 가 정의되지 않았다'
                              % (f.point_id, f.waypoint))
            if f.waypoint in {p.waypoint for p in self.points.values() if p.enabled}:
                errors.append('waypoint "%s" 에 소화기 점검지점과 시설물 점검지점이 겹친다. '
                              '미션은 소화기 점검을 먼저 하고 시설물 점검은 건너뛴다'
                              % f.waypoint)
        for tname, seq in self.trajectories.items():
            for wp in seq:
                if wp not in self.waypoints:
                    errors.append('trajectory "%s" 의 waypoint "%s" 가 정의되지 않았다'
                                  % (tname, wp))
        if len(self.waypoints) < 20:
            errors.append('waypoint 가 %d 개다. 필수 요건은 20개 이상.' % len(self.waypoints))
        if len(self.trajectories) < 4:
            errors.append('trajectory 가 %d 개다. 필수 요건은 4개 이상.'
                          % len(self.trajectories))
        return errors


def _load_yaml(path: str) -> dict:
    with open(path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


def load_registry(waypoints_path: str, points_path: str,
                  trajectories_path: str,
                  facility_points_path: str = '') -> Registry:
    """설정 파일들을 읽어 Registry 를 만든다.

    facility_points_path 는 나중에 추가된 파일이라 비워 둘 수 있다
    (기존 3개 인자 호출은 그대로 동작한다).
    """
    reg = Registry()

    for item in (_load_yaml(waypoints_path).get('waypoints') or []):
        wp = Waypoint(name=str(item['name']), x=float(item['x']), y=float(item['y']),
                      yaw=float(item.get('yaw', 0.0)),
                      description=str(item.get('description', '')))
        reg.waypoints[wp.name] = wp

    for item in (_load_yaml(points_path).get('inspection_points') or []):
        # 미티칭 지점은 expected_object: null 로 둔다. 키가 없어도 같다.
        exp = item.get('expected_object')
        ip = InspectionPoint(
            point_id=str(item['id']),
            name=str(item.get('name', item['id'])),
            waypoint=str(item['waypoint']),
            expected=((float(exp.get('x', 0.0)), float(exp.get('y', 0.0)),
                       float(exp.get('z', 0.0))) if exp else None),
            tolerance_m=float(item.get('tolerance_m', 0.30)),
            expected_sign_offset_m=(float(item['expected_sign_offset_m'])
                                    if item.get('expected_sign_offset_m') is not None
                                    else None),
            tolerance_rel_m=float(item.get('tolerance_rel_m', 0.30)),
            class_name=str(item.get('class_name', 'fire_extinguisher')),
            observe_duration_s=float(item.get('observe_duration_s', 3.0)),
            check_blockage=bool(item.get('check_blockage', True)),
            enabled=bool(item.get('enabled', True)),
            note=str(item.get('note', '')))
        reg.points[ip.point_id] = ip

    if facility_points_path:
        for item in (_load_yaml(facility_points_path).get('facility_points') or []):
            fp = FacilityPoint(
                point_id=str(item['id']),
                name=str(item.get('name', item['id'])),
                waypoint=str(item['waypoint']),
                kind=str(item.get('kind', '시설물')),
                observe_duration_s=float(item.get('observe_duration_s', 4.0)),
                enabled=bool(item.get('enabled', True)),
                note=str(item.get('note', '')))
            reg.facilities[fp.point_id] = fp

    for name, item in (_load_yaml(trajectories_path).get('trajectories', {}) or {}).items():
        reg.trajectories[str(name)] = [str(w) for w in item.get('sequence', [])]

    return reg
