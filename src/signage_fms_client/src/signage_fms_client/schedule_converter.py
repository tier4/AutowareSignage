# This Python file uses the following encoding: utf-8
"""FMS API v2 のスケジュールを、v1 の active_schedule と同じ形に変換する。

車内サイネージと方向幕は v1 の形だけを読む。v2 の仕様変更はこのファイルで吸収する。
"""

import hashlib
import json

V2_TO_V1_STATUS = {
    "not_started": "todo",
    "in_progress": "doing",
    "canceling": "doing",
    "completed": "done",
}


# ゴール変更後の地点に名前が無いときの表示名。元の停留所名は実際の到着地点と違い、
# 名前なしで渡すと車内は「終点」と表示してしまうため、一般的な表記にする。
CHANGED_POINT_DEFAULT_NAME = "停留所; Stop"


class PointNameUnavailable(Exception):
    """停留所名を取得できず、覚えている名前でも補えない。"""


def update_point_names(schedule, point_names):
    """point_details の停留所名を point_names (point_id -> 名前、名前なしは None) に覚える。"""
    for point in schedule.get("point_details") or []:
        point_names[point["point_id"]] = point.get("name") or None


def convert_schedule(schedule, point_names):
    """v2 の schedule を v1 の形に変換する。

    point_names に無い停留所があれば PointNameUnavailable を送出する。名前なしで渡すと、
    途中の停留所も「終点」と表示されてしまうため。
    """
    edge_tasks = {task["segment_index"]: task for task in schedule.get("edge_tasks") or []}

    tasks = []
    changed_origin = None
    for index, segment in enumerate(schedule["segments"]):
        edge_task = edge_tasks.get(index, {})
        status = edge_task.get("status", "not_started")
        changed_destination = _changed_arrival(edge_task, point_names)

        if status != "canceled":
            task = {
                "task_type": "move",
                "status": V2_TO_V1_STATUS.get(status, "todo"),
                "origin": changed_origin or _point(segment["departure"], point_names),
                "destination": changed_destination or _point(segment["arrival"], point_names),
            }
            # 回送や時刻未指定の営業便には予定時刻が無い
            if segment["departure"].get("scheduled_at"):
                task["plan_start_time"] = segment["departure"]["scheduled_at"]
            if segment["arrival"].get("scheduled_at"):
                task["plan_end_time"] = segment["arrival"]["scheduled_at"]
            tasks.append(task)

        changed_origin = changed_destination

    # 出発待ちで進行中の区間が無いときは、次に走る区間を表示の対象にする
    if not any(task["status"] == "doing" for task in tasks):
        for task in tasks:
            if task["status"] == "todo":
                task["status"] = "doing"
                break

    converted = {
        "schedule_id": schedule["schedule_id"],
        "schedule_type": schedule["schedule_type"],
        "tags": [],
        "tasks": tasks,
    }
    # 車内サイネージは updated_at が同じなら読み飛ばす。v2 の updated_at をそのまま使うと、
    # 区間の状態変化の見逃しや、表示に関係ない更新による表示の巻き戻りが起こりうるため、
    # 表示に使う内容から作る。
    converted["updated_at"] = hashlib.sha256(
        json.dumps(converted, sort_keys=True).encode()
    ).hexdigest()
    return converted


def _point(endpoint, point_names):
    point_id = endpoint["point_id"]
    if point_id not in point_names:
        raise PointNameUnavailable("no name for point_id {}".format(point_id))
    point = {"point_id": point_id}
    if point_names[point_id]:
        point["name"] = point_names[point_id]
    return point


def _changed_arrival(edge_task, point_names):
    """ゴール変更後の到着地点。変更が無ければ None (元の停留所を使う)。

    point_id は変更後のものを渡す。方向幕は point_id で行先を決めるため。
    """
    arrival_point = (edge_task.get("changed_segment") or {}).get("arrival_point") or {}
    point_id = arrival_point.get("point_id")
    if point_id is None:
        return None
    return {"point_id": point_id, "name": point_names.get(point_id) or CHANGED_POINT_DEFAULT_NAME}
