# tests/external_signage/test_fms_v2_destination.py
# FMS API v2 から変換したスケジュールで、方向幕が v1 と同じ行先を選ぶことを確認する。
from unittest.mock import MagicMock

import pytest
from signage_fms_client.schedule_converter import convert_schedule

from external_signage.external_signage_core import ExternalSignage

NAMES = {1: "A", 2: "B", 3: "C"}


@pytest.mark.parametrize(
    "statuses, expected",
    [
        (["not_started", "not_started"], "stop_b"),
        (["in_progress", "not_started"], "stop_b"),
        (["completed", "in_progress"], "stop_c"),
        (["completed", "completed"], "kaiso"),
    ],
)
def test_destination_from_v2_schedule(statuses, expected):
    signage = ExternalSignage.__new__(ExternalSignage)
    signage.node = MagicMock()
    signage._destination_mapping = {"2": "stop_b", "3": "stop_c"}
    schedule = {
        "schedule_id": "s",
        "schedule_type": "revenue_service",
        "segments": [
            {"departure": {"point_id": i}, "arrival": {"point_id": i + 1}} for i in (1, 2)
        ],
        "edge_tasks": [{"segment_index": i, "status": s} for i, s in enumerate(statuses)],
    }
    assert signage._resolve_destination(convert_schedule(schedule, NAMES))[0] == expected
