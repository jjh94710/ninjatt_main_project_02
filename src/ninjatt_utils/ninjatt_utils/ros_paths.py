"""공통 경로 헬퍼.

제약사항 8: 절대 경로 회피. 항상 패키지 share 디렉터리를 기준으로 잡는다.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory


def share(package: str, *parts: str) -> str:
    """예: share('ninjatt_navigation', 'maps', 'ninjatt_service.yaml')"""
    return os.path.join(get_package_share_directory(package), *parts)


def report_dir(sub: str = '') -> str:
    """리포트 저장 디렉터리. 없으면 만든다."""
    base = os.path.expanduser('~/ninjatt_reports')
    path = os.path.join(base, sub) if sub else base
    os.makedirs(path, exist_ok=True)
    return path
