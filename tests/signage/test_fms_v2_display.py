# tests/signage/test_fms_v2_display.py
# FMS API v2 から変換したスケジュールと発車時刻のない便で、車内サイネージの表示を確認する。
import json
from datetime import datetime, timezone

import pytest
import signage.signage_utils as utils
from signage_fms_client.schedule_converter import convert_schedule

from test_final_out_of_service import _make_handler

NAMES = {1: "A;a", 2: "B;b", 3: "C;c"}
TIMES = ["2026-12-17T10:00:00Z", "2026-12-17T10:10:00Z"]
NOW = datetime(2026, 12, 17, 9, 55, tzinfo=timezone.utc).timestamp()


def v1_schedule(statuses):
    tasks = [
        {
            "task_type": "move",
            "status": status,
            "origin": {"point_id": i + 1, "name": NAMES[i + 1]},
            "destination": {"point_id": i + 2, "name": NAMES[i + 2]},
            "plan_start_time": TIMES[i],
        }
        for i, status in enumerate(statuses)
    ]
    return {
        "schedule_id": "s",
        "updated_at": "-".join(statuses),
        "schedule_type": "normal",
        "tags": [],
        "tasks": tasks,
    }


def v2_schedule(statuses, timed=True, schedule_id="s"):
    segments = [
        {"departure": {"point_id": i + 1}, "arrival": {"point_id": i + 2}} for i in range(2)
    ]
    if timed:
        for segment, time in zip(segments, TIMES):
            segment["departure"]["scheduled_at"] = segment["arrival"]["scheduled_at"] = time
    edge_tasks = [{"segment_index": i, "status": s} for i, s in enumerate(statuses)]
    schedule = {
        "schedule_id": schedule_id,
        "schedule_type": "revenue_service",
        "segments": segments,
        "edge_tasks": edge_tasks,
    }
    return convert_schedule(schedule, NAMES)


def receive(handler, data):
    handler._autoware.information.active_schedule = json.dumps(data)
    handler.process_station_list_from_fms()


def new_handler():
    h = _make_handler(utils.init_TaskList())
    h._current_task_details = utils.init_CurrentTask()
    h._loop_schedule_id = ""
    h._parameter.arriving_distance = 10
    h._autoware.information.goal_distance = 500
    h._node.get_clock().now().to_msg().sec = NOW
    h._announce_interface.check_announce_or_not.return_value = False
    return h


def update_view(handler):
    handler.calculate_time_callback()
    handler.view_mode_callback()
    view = dict(vars(handler._viewController))
    view.pop("clock_string")
    return view


@pytest.mark.parametrize("is_driving", [False, True])
@pytest.mark.parametrize(
    "v1, v2",
    [
        (["doing", "todo"], ["in_progress", "not_started"]),
        (["doing", "todo"], ["not_started", "not_started"]),
        (["done", "doing"], ["completed", "in_progress"]),
        (["done", "done"], ["completed", "completed"]),
    ],
)
def test_v1_and_v2_show_the_same_view(v1, v2, is_driving):
    views = []
    for data in (v1_schedule(v1), v2_schedule(v2)):
        h = new_handler()
        h._is_driving, h._is_stopping = is_driving, not is_driving
        receive(h, data)
        views.append(update_view(h))
    assert views[0] == views[1]


def test_next_schedule_replaces_out_of_service():
    h = new_handler()
    receive(h, v2_schedule(["completed", "in_progress"]))
    h.arrived_goal()
    assert update_view(h)["view_mode"] == "out_of_service"
    receive(h, v2_schedule(["not_started", "not_started"], schedule_id="next"))
    view = update_view(h)
    assert view["view_mode"] == "stopping"
    assert view["departure_station_name"] == ["A", "a"]
    assert view["display_phrase"] == "このバスはあと5分程で出発します"


def test_late_fms_response_does_not_rewind_after_arrival():
    h = new_handler()
    stale = v2_schedule(["in_progress", "not_started"])
    receive(h, stale)
    h.arrived_goal()
    receive(h, stale)
    assert h._current_task_details.departure_station == ["B", "b"]


def test_no_depart_time_clears_previous_phrase_without_announce():
    h = new_handler()
    h._display_phrase = "このバスはあと5分程で出発します"
    receive(h, v2_schedule(["in_progress", "not_started"], timed=False))
    assert update_view(h)["display_phrase"] == ""
    h._announce_interface.announce_going_to_depart_and_arrive.assert_not_called()
    h._node.get_logger().warning.assert_not_called()


def test_no_depart_time_still_shows_arrived_phrase():
    h = new_handler()
    receive(h, v2_schedule(["in_progress", "not_started"], timed=False))
    h.arrived_goal()
    h._announce_interface.in_interval.side_effect = lambda key: key == "arrived"
    view = update_view(h)
    assert view["view_mode"] == "arrived"
    assert view["display_phrase"] == "Bに到着しました"


def test_unreadable_depart_time_is_warned():
    h = new_handler()
    data = v1_schedule(["doing", "todo"])
    data["tasks"][0]["plan_start_time"] = "invalid"
    receive(h, data)
    assert update_view(h)["display_phrase"] == ""
    h._node.get_logger().warning.assert_called_once()
