# This Python file uses the following encoding: utf-8
"""Web.Auto Agent 経由で、車両に合ったバージョンの FMS API からスケジュールを取得する。"""

import json
import time
from urllib.parse import quote

from signage_fms_client.schedule_converter import convert_schedule, update_point_names

ENVIRONMENT_PATH = "projects/{project_id}/environments/{environment_id}"
VEHICLE_PATH = ENVIRONMENT_PATH + "/vehicles/{vehicle_id}"

V2_SCHEDULING_MODE = "bus"
# 車両に配信済みで、出発待ちとして表示するスケジュールのステータス
DISPLAY_STATUSES = ("delivered", "in_progress")
# バージョンの判断に使う時間の上限 [s]。続けて行うスケジュール取得の時間を残す
VERSION_CHECK_TIMEOUT = 3.0

NO_SCHEDULE = "{}"


class FmsApiError(Exception):
    def __init__(self, url, status, code, message):
        super().__init__("{} -> {} {} {}".format(url, status, code, message))
        self.status = status
        self.code = code

    def matches(self, status, code):
        # Agent がエラーコードを落として返すことがあるため、コードが無ければステータスで判断する
        return self.status == status and self.code in ("", code)


class FmsApi:
    """post(url, timeout) は Agent に GET の中継を依頼し、(ステータス, 本文) を返す関数。"""

    def __init__(self, fms_url, post, logger, timeout, clock=time.monotonic):
        self._base = "https://" + fms_url
        self._post = post
        self._logger = logger
        self._timeout = timeout
        self._clock = clock
        self._deadline = 0.0
        self._is_v2 = False
        self._version_checked = False
        self._point_names = {}
        self._v2_source = ""

    def fetch_schedule(self):
        """/signage/active_schedule に配信する文字列を返す。取得できなければ例外を送出する。"""
        self._deadline = self._clock() + self._timeout
        if not self._version_checked:
            self._check_version()
        if not self._is_v2:
            # v1 の応答は、エラーも含めて加工しない
            return self._request("/v1/" + VEHICLE_PATH + "/active_schedule")[1]

        try:
            return self._fetch_v2()
        except FmsApiError as e:
            if e.matches(409, "SchedulingModeMismatch"):
                self._version_checked = False
            raise

    def _check_version(self):
        # 判断できない間は直前の判断 (初期値は v1) で取得を続け、次の周期にやり直す
        try:
            vehicle = self._get_json("/v1/" + VEHICLE_PATH, VERSION_CHECK_TIMEOUT)
            mode = vehicle.get("scheduling_mode")
        except Exception as e:
            self._logger.warning(
                "Unable to check the FMS API version, use {}, ERROR: {}".format(
                    "v2" if self._is_v2 else "v1", e
                )
            )
            return
        self._is_v2 = mode == V2_SCHEDULING_MODE
        self._version_checked = True
        self._logger.info(
            "FMS API version: {} (scheduling_mode: {})".format("v2" if self._is_v2 else "v1", mode)
        )

    def _fetch_v2(self):
        source = "active"
        try:
            schedule = self._get_v2_schedule("/v2/" + VEHICLE_PATH + "/active_schedule")
        except FmsApiError as e:
            if not e.matches(404, "ActiveScheduleNotFound"):
                raise
            # 出発待ちの間は active_schedule が無いため、配信済みの次の便を探す
            source = "remaining"
            schedule = self._get_waiting_schedule()

        if schedule is None:
            self._log_source("none")
            return NO_SCHEDULE
        converted = convert_schedule(schedule, self._point_names)
        self._log_source("{} {}".format(source, converted["schedule_id"]))
        return json.dumps(converted, ensure_ascii=False)

    def _get_waiting_schedule(self):
        page = self._get_json("/v2/" + VEHICLE_PATH + "/remaining_schedules")
        head = next(iter(page["schedules"]), None)
        if head is None or head["status"] not in DISPLAY_STATUSES:
            return None
        schedule = self._get_v2_schedule(
            "/v2/" + ENVIRONMENT_PATH + "/schedules/" + quote(head["schedule_id"], safe="")
        )
        # 一覧を取得したあとに、配信の保留や取消で状態が変わっていることがある
        return schedule if schedule["status"] in DISPLAY_STATUSES else None

    def _get_v2_schedule(self, path):
        try:
            schedule = self._get_json(path + "?include_point_details=true")["schedule"]
        except FmsApiError as e:
            if not e.matches(500, "PointDetailsResolutionFailed"):
                raise
            # 停留所名だけ取得できないときは、覚えている名前で補う
            self._logger.warning("Unable to get the point names, ERROR: {}".format(e))
            schedule = self._get_json(path)["schedule"]
        update_point_names(schedule, self._point_names)
        return schedule

    def _get_json(self, path, max_timeout=None):
        status, text = self._request(path, max_timeout)
        try:
            body = json.loads(text)
        except ValueError:
            body = None
        if status != 200 or not isinstance(body, dict):
            error = body if isinstance(body, dict) else {}
            raise FmsApiError(path, status, error.get("code", ""), error.get("message", text[:200]))
        return body

    def _request(self, path, max_timeout=None):
        remaining = self._deadline - self._clock()
        if remaining <= 0:
            raise TimeoutError("no time left for {}".format(path))
        timeout = remaining if max_timeout is None else min(remaining, max_timeout)
        return self._post(self._base + path, timeout)

    def _log_source(self, source):
        if source != self._v2_source:
            self._logger.info("FMS v2 schedule source: {}".format(source))
            self._v2_source = source
