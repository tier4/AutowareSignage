# tests/signage_fms_client/test_fms_api.py
import json
from unittest.mock import MagicMock

import pytest
from signage_fms_client.fms_api import FmsApi, FmsApiError
from signage_fms_client.schedule_converter import PointNameUnavailable

ENV = "https://fms.example/{}/projects/{{project_id}}/environments/{{environment_id}}"
V1_VEHICLE = ENV.format("v1") + "/vehicles/{vehicle_id}"
V1_ACTIVE = V1_VEHICLE + "/active_schedule"
V2_VEHICLE = ENV.format("v2") + "/vehicles/{vehicle_id}"
V2_ACTIVE = V2_VEHICLE + "/active_schedule"
V2_REMAINING = V2_VEHICLE + "/remaining_schedules"
V2_DETAIL = ENV.format("v2") + "/schedules/s1"
DETAILS = "?include_point_details=true"

BUS = (200, {"scheduling_mode": "bus"})
NOT_FOUND = (404, {"code": "ActiveScheduleNotFound", "message": "none"})
NAME_ERROR = (500, {"code": "PointDetailsResolutionFailed", "message": "failed"})


def schedule(status="in_progress", names=True):
    body = {
        "schedule_id": "s1",
        "schedule_type": "revenue_service",
        "status": status,
        "segments": [{"departure": {"point_id": 1}, "arrival": {"point_id": 2}}],
    }
    if names:
        body["point_details"] = [{"point_id": 1, "name": "A"}, {"point_id": 2, "name": "B"}]
    return (200, {"scheduling_mode": "bus", "schedule": body})


def remaining(*statuses):
    items = [{"schedule_id": "s{}".format(i + 1), "status": s} for i, s in enumerate(statuses)]
    return (200, {"scheduling_mode": "bus", "schedules": items})


class Agent:
    """URL ごとの応答を返し、呼び出しと渡されたタイムアウトを記録する。"""

    def __init__(self, responses, elapsed=0.0):
        self.responses = responses
        self.elapsed = elapsed
        self.now = 100.0
        self.calls = []
        self.timeouts = []

    def post(self, url, timeout):
        self.calls.append(url)
        self.timeouts.append(timeout)
        self.now += self.elapsed
        response = self.responses[url]
        if isinstance(response, Exception):
            raise response
        status, body = response
        return status, body if isinstance(body, str) else json.dumps(body)

    def api(self):
        return FmsApi("fms.example", self.post, MagicMock(), 8.0, clock=lambda: self.now)


@pytest.mark.parametrize("vehicle", [{"scheduling_mode": "classic"}, {}, {"scheduling_mode": "x"}])
def test_v1_vehicle_passes_response_through(vehicle):
    raw = '{"schedule_id" : "v1",  "tasks":[]}'
    agent = Agent({V1_VEHICLE: (200, vehicle), V1_ACTIVE: (200, raw)})
    api = agent.api()
    assert api.fetch_schedule() == raw
    assert api.fetch_schedule() == raw
    # バージョンの判断は最初の 1 回だけ
    assert agent.calls == [V1_VEHICLE, V1_ACTIVE, V1_ACTIVE]
    assert agent.timeouts[-1] == 8.0


def test_v1_error_response_is_passed_through():
    agent = Agent({V1_VEHICLE: (200, {}), V1_ACTIVE: (500, '{"message":"error"}')})
    assert agent.api().fetch_schedule() == '{"message":"error"}'


@pytest.mark.parametrize("failure", [TimeoutError("timeout"), (500, "error"), (200, "not json")])
def test_version_check_failure_uses_v1_then_retries(failure):
    agent = Agent({V1_VEHICLE: failure, V1_ACTIVE: (200, "{}"), V2_ACTIVE + DETAILS: schedule()})
    api = agent.api()
    assert api.fetch_schedule() == "{}"
    assert agent.calls == [V1_VEHICLE, V1_ACTIVE]

    agent.responses[V1_VEHICLE] = BUS
    assert json.loads(api.fetch_schedule())["schedule_id"] == "s1"


def test_version_check_leaves_time_for_schedule():
    agent = Agent({V1_VEHICLE: TimeoutError(), V1_ACTIVE: (200, "{}")}, elapsed=3.0)
    agent.api().fetch_schedule()
    assert agent.timeouts == [3.0, 5.0]


def test_v2_active_schedule():
    agent = Agent({V1_VEHICLE: BUS, V2_ACTIVE + DETAILS: schedule()})
    converted = json.loads(agent.api().fetch_schedule())
    assert converted["tasks"][0]["destination"] == {"point_id": 2, "name": "B"}
    assert agent.calls == [V1_VEHICLE, V2_ACTIVE + DETAILS]


# Agent がエラーコードを落として返す場合も、同じように扱う
@pytest.mark.parametrize("not_found", [NOT_FOUND, (404, {"status_code": 404, "message": "none"})])
@pytest.mark.parametrize("status", ["delivered", "in_progress"])
def test_v2_waiting_for_departure(not_found, status):
    agent = Agent(
        {
            V1_VEHICLE: BUS,
            V2_ACTIVE + DETAILS: not_found,
            V2_REMAINING: remaining(status, "undelivered"),
            V2_DETAIL + DETAILS: schedule(status),
        }
    )
    converted = json.loads(agent.api().fetch_schedule())
    assert [t["status"] for t in converted["tasks"]] == ["doing"]


@pytest.mark.parametrize(
    "statuses", [[], ["undelivered"], ["delivering"], ["suspended"], ["canceling", "delivered"]]
)
def test_v2_no_schedule_until_next_one_is_delivered(statuses):
    agent = Agent(
        {V1_VEHICLE: BUS, V2_ACTIVE + DETAILS: NOT_FOUND, V2_REMAINING: remaining(*statuses)}
    )
    assert agent.api().fetch_schedule() == "{}"


def test_v2_schedule_suspended_after_listing():
    agent = Agent(
        {
            V1_VEHICLE: BUS,
            V2_ACTIVE + DETAILS: NOT_FOUND,
            V2_REMAINING: remaining("delivered"),
            V2_DETAIL + DETAILS: schedule("suspended"),
        }
    )
    assert agent.api().fetch_schedule() == "{}"


@pytest.mark.parametrize(
    "active, rest",
    [
        ((404, {"code": "VehicleNotFound"}), None),
        ((404, {"message": "no code"}), (404, {"message": "no code"})),
        ((503, "unavailable"), None),
        ((200, "not json"), None),
        (TimeoutError("timeout"), None),
        (NOT_FOUND, (500, {"code": "InternalServerError"})),
    ],
)
def test_v2_failure_raises(active, rest):
    agent = Agent({V1_VEHICLE: BUS, V2_ACTIVE + DETAILS: active, V2_REMAINING: rest})
    with pytest.raises((FmsApiError, TimeoutError)):
        agent.api().fetch_schedule()


@pytest.mark.parametrize("name_error", [NAME_ERROR, (500, {"message": "failed"})])
def test_v2_point_name_failure_uses_remembered_names(name_error):
    agent = Agent({V1_VEHICLE: BUS, V2_ACTIVE + DETAILS: name_error})
    agent.responses[V2_ACTIVE] = schedule(names=False)
    api = agent.api()
    with pytest.raises(PointNameUnavailable):
        api.fetch_schedule()

    agent.responses[V2_ACTIVE + DETAILS] = schedule()
    expected = api.fetch_schedule()
    agent.responses[V2_ACTIVE + DETAILS] = name_error
    assert api.fetch_schedule() == expected


def test_v2_scheduling_mode_mismatch_rechecks_version():
    agent = Agent({V1_VEHICLE: BUS, V2_ACTIVE + DETAILS: (409, {"code": "SchedulingModeMismatch"})})
    api = agent.api()
    with pytest.raises(FmsApiError):
        api.fetch_schedule()
    # 判断をやり直せない間は v2 のまま (v1 のエラー応答で表示を消さない)
    agent.responses[V1_VEHICLE] = TimeoutError()
    with pytest.raises(FmsApiError):
        api.fetch_schedule()
    agent.responses[V1_VEHICLE] = (200, {"scheduling_mode": "classic"})
    agent.responses[V1_ACTIVE] = (200, "{}")
    assert api.fetch_schedule() == "{}"


def test_v2_total_time_is_limited():
    agent = Agent(
        {V1_VEHICLE: BUS, V2_ACTIVE + DETAILS: NOT_FOUND, V2_REMAINING: remaining("delivered")},
        elapsed=2.8,
    )
    with pytest.raises(TimeoutError):
        agent.api().fetch_schedule()
    assert agent.timeouts == pytest.approx([3.0, 5.2, 2.4])
