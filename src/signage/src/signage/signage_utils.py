# !/usr/bin/env python3
# -*- coding: utf-8 -*-
# This Python file uses the following encoding: utf-8

DEFAULT_ROUTE_NAME = ["行き先案内", "Route Information"]
DEFAULT_DEPARTURE_NAME = "出発点; Start"
DEFAULT_ARRIVAL_NAME = "終点; Last Stop"
PREVIOUS_STATION_INDEX = -1  # TODO: check whether is -1 or 0
NEXT_STATION_DISPLAY_AMOUNT = 6
# 発車時刻のない便 (回送や時刻未指定の営業便) の depart_time。読み取れない時刻は -1
NO_DEPART_TIME = 0

from dataclasses import dataclass
from datetime import datetime
from dateutil import parser
from rclpy.duration import Duration


@dataclass
class TaskList:
    doing_list: list
    todo_list: list
    done_list: list


@dataclass
class CurrentTask:
    departure_station: list
    arrival_station: list
    depart_time: int


@dataclass
class ScheduleDetails:
    updated_time: str
    schedule_id: str
    schedule_type: str


@dataclass
class DisplayDetails:
    route_name: list
    previous_station: list
    next_station_list: list


def init_TaskList():
    return TaskList([], [], [])


def init_CurrentTask():
    return CurrentTask(["", ""], ["", ""], -1)


def init_ScheduleDetails():
    return ScheduleDetails("", "", "")


def init_DisplayDetails():
    return DisplayDetails(DEFAULT_ROUTE_NAME, ["", ""], [["", ""] * 5])


def check_schedule_update(schedule_details, data):
    return (
        schedule_details.updated_time == data["updated_at"]
        and schedule_details.schedule_id == data["schedule_id"]
    )


def update_schedule_details(data):
    return ScheduleDetails(data["updated_at"], data["schedule_id"], data["schedule_type"])


def process_tag(tags_list, key):
    for item in tags_list:
        if item["key"] == key:
            return item["value"]
    return ""


def split_name(name_string):
    name_list = name_string.split(";")
    if len(name_list) < 2:
        name_list.append("")
    return name_list


def get_route_name(tag_list):
    route_name = process_tag(tag_list, "route_name")
    if not route_name:
        return DEFAULT_ROUTE_NAME
    return split_name(route_name)


def separate_task_list(task_list):
    doing_list = []
    todo_list = []
    done_list = []
    for task in task_list:
        if task["task_type"] == "move":
            if task["status"] in ["doing"]:
                doing_list.append(task)
            elif task["status"] in ["todo"]:
                todo_list.append(task)
            elif task["status"] in ["done"]:
                done_list.append(task)
    return TaskList(doing_list, todo_list, done_list)


def process_current_task(task):
    if task.get("origin", "").get("name", ""):
        departure_station = split_name(task.get("origin", "").get("name", ""))
    else:
        departure_station = split_name(DEFAULT_DEPARTURE_NAME)

    if task.get("destination", "").get("name", ""):
        arrival_station = split_name(task.get("destination", "").get("name", ""))
    else:
        arrival_station = split_name(DEFAULT_ARRIVAL_NAME)

    if not task.get("plan_start_time"):
        depart_time = NO_DEPART_TIME
    else:
        try:
            date_time_obj = parser.parse(task["plan_start_time"])
            depart_time = datetime.timestamp(date_time_obj)
        except Exception:
            depart_time = -1

    return CurrentTask(departure_station, arrival_station, depart_time)


def get_previous_station_name_from_fms(done_list):
    previous_station_task = done_list[PREVIOUS_STATION_INDEX]
    return split_name(previous_station_task.get("origin", "").get("name", DEFAULT_DEPARTURE_NAME))


def get_destination_list(task_list):
    return [
        split_name(task.get("destination", "").get("name", DEFAULT_ARRIVAL_NAME))
        for task in task_list
    ]


def count_loop_stations(destination_list):
    count = len(destination_list)
    if count > 1 and destination_list[-1] == destination_list[0]:
        count -= 1
    return count


def auto_add_empty_list(station_list):
    for _ in range(NEXT_STATION_DISPLAY_AMOUNT - len(station_list)):
        station_list.append(["", ""])


def create_next_station_list(
    current_task_details,
    todo_list,
    call_type,
    schedule_type="",
    loop_station_count=0,
    loop_stations=None,
):
    station_list = [current_task_details.arrival_station] + get_destination_list(todo_list)

    if schedule_type == "loop" and loop_station_count > 0:
        departure_in_loop = current_task_details.departure_station in (loop_stations or [])
        limit = loop_station_count - 1 if departure_in_loop else loop_station_count
        station_list = station_list[: max(limit, 1)]

    auto_add_empty_list(station_list)
    return station_list[: NEXT_STATION_DISPLAY_AMOUNT - 1]


def get_remain_minute(depart_time, current_time):
    return (depart_time - current_time) / 60


def handle_phrase(phrase_type, value=0):
    return {
        "remain_minute": "このバスはあと{}分程で出発します".format(str(value)),
        "departing": "間もなく発車時刻です",
        "arriving": "間もなく到着します",
        "arrived": "{}に到着しました".format(value),
    }.get(phrase_type, "")


def check_timeout(current_time, trigger_time, duration):
    return current_time - trigger_time > Duration(seconds=duration)
