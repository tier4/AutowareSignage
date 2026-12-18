# tests/signage_fms_client/test_schedule_converter.py
import copy

import pytest
from signage_fms_client.schedule_converter import (
    CHANGED_POINT_DEFAULT_NAME,
    PointNameUnavailable,
    convert_schedule,
    update_point_names,
)

NAMES = {1: "始発", 2: "中間;Middle", 3: "終点前", 4: None}


def make_schedule(statuses=None, timed=True):
    segments = []
    for i in range(2):
        departure, arrival = {"point_id": i + 1}, {"point_id": i + 2}
        if timed:
            departure["scheduled_at"] = "2026-12-17T10:{}0:00Z".format(i)
            arrival["scheduled_at"] = "2026-12-17T10:{}5:00Z".format(i)
        segments.append({"departure": departure, "arrival": arrival, "route_id": "r"})
    schedule = {
        "schedule_id": "s1",
        "schedule_type": "revenue_service",
        "status": "in_progress",
        "updated_at": "2026-12-17T09:00:00Z",
        "segments": segments,
    }
    if statuses:
        schedule["edge_tasks"] = [
            {"segment_index": i, "status": status} for i, status in enumerate(statuses)
        ]
    return schedule


def task_statuses(schedule):
    return [task["status"] for task in convert_schedule(schedule, NAMES)["tasks"]]


@pytest.mark.parametrize(
    "statuses, expected",
    [
        (None, ["doing", "todo"]),
        (["not_started", "not_started"], ["doing", "todo"]),
        (["in_progress", "not_started"], ["doing", "todo"]),
        (["completed", "not_started"], ["done", "doing"]),
        (["completed", "in_progress"], ["done", "doing"]),
        (["completed", "canceling"], ["done", "doing"]),
        (["completed", "completed"], ["done", "done"]),
        (["completed", "canceled"], ["done"]),
        (["canceled", "canceled"], []),
        (["canceled", "not_started"], ["doing"]),
    ],
)
def test_task_status(statuses, expected):
    assert task_statuses(make_schedule(statuses)) == expected


def test_fields():
    converted = convert_schedule(make_schedule(["in_progress", "not_started"]), NAMES)
    assert converted["schedule_id"] == "s1"
    assert converted["schedule_type"] == "revenue_service"
    assert converted["tags"] == []
    assert converted["tasks"][0] == {
        "task_type": "move",
        "status": "doing",
        "origin": {"point_id": 1, "name": "始発"},
        "destination": {"point_id": 2, "name": "中間;Middle"},
        "plan_start_time": "2026-12-17T10:00:00Z",
        "plan_end_time": "2026-12-17T10:05:00Z",
    }


def test_without_scheduled_time():
    for task in convert_schedule(make_schedule(timed=False), NAMES)["tasks"]:
        assert "plan_start_time" not in task
        assert "plan_end_time" not in task


def change_goal(schedule, index, point_id):
    schedule["edge_tasks"][index]["changed_segment"] = {
        "arrival_point": {"point_id": point_id, "reason_code": "forced_goal"}
    }


def test_changed_goal_is_used_for_arrival_and_next_departure():
    schedule = make_schedule(["completed", "in_progress"])
    change_goal(schedule, 0, 9)
    tasks = convert_schedule(schedule, {**NAMES, 9: "臨時"})["tasks"]
    assert tasks[0]["destination"] == {"point_id": 9, "name": "臨時"}
    assert tasks[1]["origin"] == {"point_id": 9, "name": "臨時"}


@pytest.mark.parametrize("names", [NAMES, {**NAMES, 9: None}])
def test_changed_goal_without_name_uses_default_name(names):
    # 方向幕が変更後の行先を判断できるよう point_id は変更後のまま、名前は一般的な表記にする
    schedule = make_schedule(["completed", "in_progress"])
    change_goal(schedule, 0, 9)
    tasks = convert_schedule(schedule, names)["tasks"]
    expected = {"point_id": 9, "name": CHANGED_POINT_DEFAULT_NAME}
    assert tasks[0]["destination"] == expected
    assert tasks[1]["origin"] == expected


def test_reroute_only_keeps_original_stop():
    schedule = make_schedule(["in_progress", "not_started"])
    schedule["edge_tasks"][0]["changed_segment"] = {"route": {"route_id": "r2"}}
    assert convert_schedule(schedule, NAMES)["tasks"][0]["destination"]["point_id"] == 2


def test_unknown_point_name_raises():
    with pytest.raises(PointNameUnavailable):
        convert_schedule(make_schedule(), {1: "始発"})


def test_point_without_name():
    # FMS に名前が登録されていない停留所は、v1 と同じく名前なしで渡す
    task = convert_schedule(make_schedule(), {**NAMES, 3: None})["tasks"][1]
    assert task["destination"] == {"point_id": 3}


def test_update_point_names():
    names = {1: "旧"}
    update_point_names({"point_details": [{"point_id": 1, "name": "新"}, {"point_id": 4}]}, names)
    update_point_names({}, names)
    assert names == {1: "新", 4: None}


def test_updated_at_follows_displayed_content():
    schedule = make_schedule(["in_progress", "not_started"])
    original = convert_schedule(schedule, NAMES)["updated_at"]

    # 表示に関係ない更新では変わらない
    unrelated = copy.deepcopy(schedule)
    unrelated["updated_at"] = "2026-12-17T09:59:00Z"
    unrelated["edge_tasks"][0]["departed_at"] = "2026-12-17T10:00:10Z"
    assert convert_schedule(unrelated, NAMES)["updated_at"] == original

    # updated_at が同じでも、区間の状態が進めば変わる
    progressed = copy.deepcopy(schedule)
    progressed["edge_tasks"][0]["status"] = "completed"
    assert convert_schedule(progressed, NAMES)["updated_at"] != original
