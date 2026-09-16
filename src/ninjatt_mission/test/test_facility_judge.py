"""시설물 점검 판정 단위시험 (ROS 통신 없이 순수 함수만)."""

import pytest

from ninjatt_interfaces.msg import ExtinguisherStatus

from ninjatt_mission.facility_inspector_node import judge_blockage, parse_result

BLOCKED = 'blocked'
UNKNOWN = 'unknown'


def labels(blocked=0, clear=0, unknown=0, conf=0.9):
    return ([(BLOCKED, conf)] * blocked + [('clear', conf)] * clear
            + [(UNKNOWN, 0.4)] * unknown)


def test_parse_result():
    assert parse_result('blocked,0.9321') == ('blocked', pytest.approx(0.9321))
    assert parse_result('unknown,0.4') == ('unknown', pytest.approx(0.4))
    assert parse_result('blocked') is None
    assert parse_result('blocked,abc') is None
    assert parse_result(',0.9') is None


def test_blocked_when_majority_blocked():
    status, note, conf, blocked, usable = judge_blockage(
        labels(blocked=8, clear=2), BLOCKED, UNKNOWN, 6, 0.6)
    assert status == ExtinguisherStatus.STATUS_BLOCKED
    assert (blocked, usable) == (8, 10)
    assert conf == pytest.approx(0.9)
    assert '적치물' in note


def test_ok_when_majority_clear():
    status, _, _, _, _ = judge_blockage(labels(blocked=1, clear=9), BLOCKED, UNKNOWN, 6, 0.6)
    assert status == ExtinguisherStatus.STATUS_OK


def test_uncertain_when_split():
    status, note, _, _, _ = judge_blockage(labels(blocked=5, clear=5), BLOCKED, UNKNOWN, 6, 0.6)
    assert status == ExtinguisherStatus.STATUS_UNCERTAIN
    assert '갈림' in note


def test_uncertain_when_too_few_frames():
    status, note, _, _, _ = judge_blockage(labels(blocked=3), BLOCKED, UNKNOWN, 6, 0.6)
    assert status == ExtinguisherStatus.STATUS_UNCERTAIN
    assert '프레임 부족' in note


def test_unknown_frames_are_not_counted_as_clear():
    # unknown 을 정상으로 세면 적치물을 놓친다. 분모에서 빼고, 남은 표본이 모자라면 보류한다.
    status, _, _, _, usable = judge_blockage(
        labels(blocked=7, unknown=20), BLOCKED, UNKNOWN, 6, 0.6)
    assert status == ExtinguisherStatus.STATUS_BLOCKED
    assert usable == 7

    status, _, _, _, _ = judge_blockage(labels(blocked=3, unknown=20), BLOCKED, UNKNOWN, 6, 0.6)
    assert status == ExtinguisherStatus.STATUS_UNCERTAIN
