# tests/external_signage/test_display_updater.py
import threading
import time
from unittest.mock import MagicMock

from external_signage import display_mode
from external_signage.display_updater import DisplayUpdater
from external_signage.external_signage_core import ExternalSignage

DISPLAYS = ["front", "back", "side"]


def _all(key):
    return {d: key for d in DISPLAYS}


class Recorder:
    """send の呼び出しを記録する。on_send で送信中に割り込む処理を差し込める。"""

    def __init__(self):
        self.sent = []
        self.on_send = None
        self.fail = set()

    def __call__(self, display_key, data_key):
        self.sent.append((display_key, data_key))
        if self.on_send:
            self.on_send(display_key, data_key)
        if (display_key, data_key) in self.fail:
            raise OSError("serial write failed")


def _updater(send):
    return DisplayUpdater(DISPLAYS, send, MagicMock(), interval_sec=0)


class TestProcess:
    def test_sends_all_displays_in_order(self):
        send = Recorder()
        _updater(send).process(_all("auto"))
        assert send.sent == [("front", "auto"), ("back", "auto"), ("side", "auto")]

    def test_skips_displays_already_showing_the_key(self):
        send = Recorder()
        updater = _updater(send)
        updater.process(_all("auto"))
        send.sent.clear()

        updater.process(_all("auto"))
        updater.process({"front": "miraikan", "back": "miraikan", "side": "auto"})

        assert send.sent == [("front", "miraikan"), ("back", "miraikan")]

    def test_newer_request_aborts_between_displays(self):
        # 前面を送っている最中に新しい要求が来たら、残りの面は旧内容を送らない
        send = Recorder()
        updater = _updater(send)
        send.on_send = lambda d, k: d == "front" and updater.request(_all("null"))

        updater.process(_all("auto"))

        assert send.sent == [("front", "auto")]

    def test_reverting_during_send_is_not_dropped(self):
        # null 表示中に auto を要求し、前面だけ送った時点で null に戻した場合、
        # 前面は auto のままなので null を送り直す必要がある (送信前に確定させていた旧実装では捨てていた)
        send = Recorder()
        updater = _updater(send)
        updater.process(_all("null"))
        send.sent.clear()
        send.on_send = lambda d, k: d == "front" and updater.request(_all("null"))

        updater.process(_all("auto"))
        send.on_send = None
        # スレッドと同じく、溜まった要求を取り出して処理する
        updater.process(updater._take_request())

        assert send.sent == [("front", "auto"), ("front", "null")]

    def test_failed_display_is_resent_next_time(self):
        send = Recorder()
        updater = _updater(send)
        send.fail = {("back", "auto")}

        updater.process(_all("auto"))
        send.fail = set()
        send.sent.clear()
        updater.process(_all("auto"))

        # 送れなかった面だけ送り直す。失敗しても他の面の送信は続ける
        assert send.sent == [("back", "auto")]
        updater._logger.error.assert_called_once()


class TestThread:
    def test_request_returns_without_waiting_for_send(self):
        release = threading.Event()
        send = Recorder()
        send.on_send = lambda d, k: release.wait(5)
        updater = _updater(send)
        updater.start()

        started = time.monotonic()
        updater.request(_all("auto"))
        assert time.monotonic() - started < 0.5

        release.set()
        assert updater.wait_idle(5)
        assert send.sent == [("front", "auto"), ("back", "auto"), ("side", "auto")]

    def test_only_latest_request_is_sent(self):
        # 送信中に積まれた要求は最新の 1 件だけが送られる
        release = threading.Event()
        send = Recorder()
        updater = _updater(send)
        send.on_send = lambda d, k: k == "auto" and release.wait(5)
        updater.start()

        updater.request(_all("auto"))
        while not send.sent:
            time.sleep(0.01)
        updater.request(_all("experiment"))
        updater.request(_all("mrm"))
        release.set()

        assert updater.wait_idle(5)
        assert send.sent == [("front", "auto")] + [(d, "mrm") for d in DISPLAYS]


class TestServiceDoesNotWaitForSend:
    def test_set_display_enable_returns_before_send_completes(self):
        # BUG-151: 3 面の送信 (5 秒以上) を待ってからサービスが応答していたため、
        # MOT がタイムアウトして表示は切り替わったのに失敗のスナックバーを出していた。
        release = threading.Event()
        send = Recorder()
        send.on_send = lambda d, k: release.wait(5)

        s = ExternalSignage.__new__(ExternalSignage)
        s.node = MagicMock()
        s.displays = {d: {} for d in DISPLAYS}
        s._settings = {
            "in_experiment": False,
            "airport": False,
            "display_mode": display_mode.AUTONOMOUS,
        }
        s._save_settings = MagicMock()
        s._display_updater = _updater(send)
        s._display_updater.start()

        response = MagicMock()
        started = time.monotonic()
        s.set_display_enable(MagicMock(data=False), response)

        assert time.monotonic() - started < 0.5
        assert response.success is True
        release.set()
        assert s._display_updater.wait_idle(5)
        assert send.sent == [(d, "null") for d in DISPLAYS]
