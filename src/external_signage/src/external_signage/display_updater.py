"""車外サイネージ (方向幕) へのシリアル送信を 1 本のスレッドで行う。

方向幕 3 面への送信は 1 面ごとに TD5 の転送と ACK 待ち、送信後の待ち (1 秒) があり、
全面で 5 秒以上かかる。ROS のコールバック内で送ると、その間サービスの応答が返らず
呼び出し側 (MOT) がタイムアウトする。そこでコールバックは表示したい内容を渡すだけにし、
送信はこのスレッドが後から行う。

- シリアルポートに書くのはこのスレッドだけにする (複数箇所から書くとパケットが混ざる)。
- 要求はキューに積まず、最新の 1 件だけを保持する。古い内容を順に送っても反映が遅れるだけのため。
- 1 面の送信途中では止めない (パケットの途中で切ると表示器の受信状態が崩れる)。
  面と面のあいだで新しい要求が来ていれば、残りの面は送らずに新しい要求へ切り替える。
- 同じ内容の再送を省く判定は「送り終えた内容」と比べる。送信前に確定させると、
  送信中に元の表示へ戻す要求が来たときに送り済みと誤認して捨ててしまう。
"""

import threading
import time


class DisplayUpdater:
    def __init__(self, display_keys, send, logger, interval_sec=1.0):
        """
        display_keys: 送信順のディスプレイ名 (例: ["front", "back", "side"])
        send: send(display_key, data_key) で 1 面ぶんを送信する関数
        interval_sec: 1 面送るごとに空ける時間 (従来の time.sleep(1) と同じ)
        """
        self._display_keys = list(display_keys)
        self._send = send
        self._logger = logger
        self._interval_sec = interval_sec
        self._cond = threading.Condition()
        self._pending = None
        self._busy = False
        # 面ごとに最後に送り終えた data_key。None は未送信または送信失敗で表示内容が不明。
        self._sent = {d: None for d in self._display_keys}
        self._thread = None

    def start(self):
        # ROS のメインループは無限ループで終了処理を持たないため daemon にする。
        # 送信途中で止まっても、次回起動時に全面を送り直す (_sent の初期値が None)。
        self._thread = threading.Thread(
            target=self._run, name="external_signage_sender", daemon=True
        )
        self._thread.start()

    def request(self, keys):
        """keys ({display_key: data_key}) を表示するよう要求する。送信を待たずに戻る。"""
        with self._cond:
            self._pending = dict(keys)
            self._cond.notify()

    def wait_idle(self, timeout=None):
        """未処理の要求が無く、送信中でもない状態になるまで待つ (テスト用)。"""
        with self._cond:
            return self._cond.wait_for(lambda: self._pending is None and not self._busy, timeout)

    def _take_request(self):
        with self._cond:
            self._busy = False
            self._cond.notify_all()
            self._cond.wait_for(lambda: self._pending is not None)
            keys, self._pending = self._pending, None
            self._busy = True
            return keys

    def _has_newer_request(self):
        with self._cond:
            return self._pending is not None

    def _run(self):
        while True:
            self.process(self._take_request())

    def process(self, keys):
        """keys を各面へ送る。新しい要求が来ていれば面と面のあいだで打ち切る。"""
        for display_key in self._display_keys:
            if self._has_newer_request():
                return
            data_key = keys[display_key]
            if self._sent[display_key] == data_key:
                continue
            try:
                self._send(display_key, data_key)
                self._sent[display_key] = data_key
            except Exception as e:
                # 表示内容が分からなくなったので、次の要求では同じ内容でも送り直す
                self._sent[display_key] = None
                self._logger.error(
                    "failed to send '{}' to display '{}': {}".format(data_key, display_key, e)
                )
            time.sleep(self._interval_sec)
