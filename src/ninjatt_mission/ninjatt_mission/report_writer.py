"""점검 리포트 저장 (ROS 비의존).

Wi-Fi 단절 대응의 핵심: 결과는 항상 Jetson 로컬에 먼저 남긴다.
네트워크 업로드는 있으면 좋은 부가 기능이지 전제가 아니다. (필수 요건 6)

산출물:
  ~/ninjatt_reports/patrol_YYYYmmdd_HHMMSS.json   원본 (재분석/이력 비교용)
  ~/ninjatt_reports/patrol_YYYYmmdd_HHMMSS.csv    시험기록서 붙여넣기용
  ~/ninjatt_reports/patrol_YYYYmmdd_HHMMSS.html   발표/시연용
  ~/ninjatt_reports/latest.json                   최근 1회 (GetLastReport 서비스)
"""

from __future__ import annotations

import csv
import json
import os
from datetime import datetime
from typing import Dict, List

CSV_HEADER = ['point_id', 'point_name', 'status', 'offset_m', 'tolerance_m',
              'confidence', 'detect_count', 'frame_count',
              'measured_x', 'measured_y', 'expected_x', 'expected_y',
              'loc_cov_xy', 'loc_cov_yaw', 'loc_gated',
              'image_path', 'note']


def _row(r: Dict) -> List:
    return [r.get(k, '') for k in CSV_HEADER]


def write_report(results: List[Dict], trajectory: str, started_at: str,
                 finished_at: str, duration_s: float,
                 out_dir: str = '~/ninjatt_reports') -> Dict[str, str]:
    """results: ExtinguisherStatus 를 dict 로 평평하게 만든 목록."""
    out_dir = os.path.expanduser(out_dir)
    os.makedirs(out_dir, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    base = os.path.join(out_dir, 'patrol_%s' % stamp)

    ok = sum(1 for r in results if r.get('status') == 'OK')
    skipped = sum(1 for r in results if r.get('status') == 'SKIPPED')
    abnormal = len(results) - ok - skipped

    payload = {
        'trajectory': trajectory,
        'started_at': started_at,
        'finished_at': finished_at,
        'duration_s': round(duration_s, 2),
        'total': len(results),
        'ok': ok,
        'abnormal': abnormal,
        'skipped': skipped,
        'results': results,
    }

    json_path = base + '.json'
    with open(json_path, 'w', encoding='utf-8') as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)

    with open(os.path.join(out_dir, 'latest.json'), 'w', encoding='utf-8') as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)

    csv_path = base + '.csv'
    with open(csv_path, 'w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f)
        w.writerow(CSV_HEADER)
        for r in results:
            w.writerow(_row(r))

    html_path = base + '.html'
    with open(html_path, 'w', encoding='utf-8') as f:
        f.write(_render_html(payload))

    return {'json': json_path, 'csv': csv_path, 'html': html_path}


_COLOR = {'OK': '#1a7f37', 'DISPLACED': '#d1242f', 'MISSING': '#d1242f',
          'BLOCKED': '#bc4c00', 'UNCERTAIN': '#9a6700', 'SKIPPED': '#57606a'}


def _render_html(p: Dict) -> str:
    rows = []
    for r in p['results']:
        status = r.get('status', '')
        color = _COLOR.get(status, '#57606a')
        img = r.get('image_path', '')
        img_cell = ('<a href="file://%s">사진</a>' % img) if img else '-'
        # localization 이 흔들린 지점은 한눈에 보여야 원인 분석이 빠르다
        cov = r.get('loc_cov_xy', '')
        cov_cell = ('<span style="color:#bc4c00;font-weight:600">%s ⚠</span>' % cov
                    if r.get('loc_gated') else str(cov))
        rows.append(
            '<tr><td>%s</td><td>%s</td>'
            '<td style="color:%s;font-weight:600">%s</td>'
            '<td>%s</td><td>%s / %s</td><td>%s</td><td>%s</td><td>%s</td></tr>'
            % (r.get('point_id', ''), r.get('point_name', ''), color, status,
               r.get('offset_m', ''), r.get('detect_count', ''),
               r.get('frame_count', ''), cov_cell, img_cell, r.get('note', '')))

    return (
        '<!doctype html><meta charset="utf-8">'
        '<title>NinjaTT 소화기 점검 리포트</title>'
        '<style>body{font-family:system-ui,sans-serif;margin:2rem;}'
        'table{border-collapse:collapse;width:100%%;}'
        'th,td{border:1px solid #d0d7de;padding:.5rem .6rem;text-align:left;font-size:14px}'
        'th{background:#f6f8fa}</style>'
        '<h1>소화기 순찰 점검 리포트</h1>'
        '<p>경로: <b>%s</b> / 시작: %s / 종료: %s / 소요: %.1f 초</p>'
        '<p>총 %d 지점 &nbsp; 정상 %d &nbsp; <b style="color:#d1242f">이상 %d</b>'
        ' &nbsp; 미점검 %d</p>'
        '<table><tr><th>ID</th><th>위치</th><th>상태</th><th>이탈(m)</th>'
        '<th>검출/프레임</th><th>loc cov</th><th>사진</th><th>비고</th></tr>%s</table>'
        % (p['trajectory'], p['started_at'], p['finished_at'], p['duration_s'],
           p['total'], p['ok'], p['abnormal'], p['skipped'], ''.join(rows)))


def status_to_dict(msg) -> Dict:
    """ExtinguisherStatus.msg -> 리포트용 dict."""
    return {
        'point_id': msg.point_id,
        'point_name': msg.point_name,
        'status': msg.status_name,
        'offset_m': round(float(msg.offset_m), 3),
        'tolerance_m': round(float(msg.tolerance_m), 3),
        'confidence': round(float(msg.confidence), 3),
        'detect_count': int(msg.detect_count),
        'frame_count': int(msg.frame_count),
        'measured_x': round(float(msg.measured_position.x), 3),
        'measured_y': round(float(msg.measured_position.y), 3),
        'expected_x': round(float(msg.expected_position.x), 3),
        'expected_y': round(float(msg.expected_position.y), 3),
        'loc_cov_xy': round(float(msg.loc_cov_xy), 4),
        'loc_cov_yaw': round(float(msg.loc_cov_yaw), 4),
        'loc_gated': bool(msg.loc_gated),
        'image_path': msg.image_path,
        'note': msg.note,
    }
