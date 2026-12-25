# tests/external_signage/test_driving_status.py
from unittest.mock import MagicMock

import pytest
from autoware_adapi_v1_msgs.msg import OperationModeState
from tier4_external_api_msgs.msg import DrivingStatus

from external_signage import display_mode
from external_signage.external_signage_core import ExternalSignage


def _operation_mode(mode, autoware_control=True):
    msg = OperationModeState()
    msg.mode = mode
    msg.is_autoware_control_enabled = autoware_control
    return msg


def _driving_status(mode):
    msg = DrivingStatus()
    msg.mode = mode
    return msg


@pytest.fixture
def signage():
    # コンストラクタはシリアルポートや設定ファイル (/opt/autoware/signage) に触れるため通さず、必要な属性だけ用意する
    s = ExternalSignage.__new__(ExternalSignage)
    s.node = MagicMock()
    s._settings = {"in_experiment": True, "airport": False, "display_mode": display_mode.AUTONOMOUS}
    # 本番の初期値 (ExternalSignage.__init__) に合わせる
    s.autoware_status = {"driving": False, "mrm": False}
    s._last_driving_mode = None
    s._mrm_ignore_behaviors = [13]
    s.display_signage = MagicMock()
    s.pub_mode_status = MagicMock()
    s._save_settings = MagicMock()
    return s


class TestSubDrivingStatus:
    @pytest.mark.parametrize("driving, expected", [(True, "auto"), (False, "null")])
    def test_level4_switches_to_l4(self, signage, driving, expected):
        signage.autoware_status["driving"] = driving
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        assert signage._settings["in_experiment"] is False
        signage.display_signage.assert_called_once_with(expected)
        signage._save_settings.assert_called_once()

    def test_stop_and_unknown_keep_previous_level(self, signage):
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        signage.display_signage.reset_mock()
        for mode in (DrivingStatus.STOP, DrivingStatus.UNKNOWN):
            signage.sub_driving_status(_driving_status(mode))
        assert signage._settings["in_experiment"] is False
        signage.display_signage.assert_not_called()

    def test_same_level_is_processed_once(self, signage):
        # availability/route の変化でも同じ mode が届くので、二度目は無視する
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        assert signage._save_settings.call_count == 1

    def test_failed_display_is_retried_on_next_message(self, signage):
        # 表示の要求で例外が出たレベルは記録せず、同じレベルの次メッセージで再試行する
        # (シリアル送信の失敗は送信スレッド側で扱うため、ここには届かない)
        signage.display_signage.side_effect = [RuntimeError("display request failed"), None]
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL2))
        assert signage._last_driving_mode is None
        signage._save_settings.assert_not_called()

        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL2))
        assert signage._last_driving_mode == DrivingStatus.LEVEL2
        signage._save_settings.assert_called_once()

    def test_failed_save_is_retried_on_next_message(self, signage):
        signage._save_settings.side_effect = [OSError("disk full"), None]
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        assert signage._last_driving_mode is None

        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        assert signage._last_driving_mode == DrivingStatus.LEVEL4

    def test_manual_mode_change_is_kept_until_level_changes(self, signage):
        # /signage/mode_change で L2 にした後、同じ LEVEL4 の再通知では L4 に戻さない (旧トピックと同等)
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        request = MagicMock(data=True)  # True is L2
        signage.change_mode(request, MagicMock())
        assert signage._settings["in_experiment"] is True

        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        assert signage._settings["in_experiment"] is True

        # 実際のレベル変化 (L2 -> L4) では追従する
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL2))
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        assert signage._settings["in_experiment"] is False


class TestInitialDisplay:
    def test_level4_blanks_display(self, signage):
        # LED は前回フレームを保持するため、Lv4 起動時も明示的に null を描画する。
        # 自動運転中かは未確認なので auto は出さない
        signage._settings["in_experiment"] = False
        signage._initial_display()
        signage.pub_mode_status.assert_called_once_with(False)
        signage.display_signage.assert_called_once_with("null")

    def test_level2_shows_experiment(self, signage):
        signage._initial_display()
        signage.pub_mode_status.assert_called_once_with(True)
        signage.display_signage.assert_called_once_with("experiment")


class TestRestartWhileLevel4:
    # Lv4 で走行後、自動モードのまま再起動した場合。走行状態は LEVEL4 のまま届く
    def _restart_in_level4(self, signage):
        signage._settings["in_experiment"] = False
        signage._initial_display()
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))

    def test_override_keeps_display_blank(self, signage):
        # オーバーライド中は mode が AUTONOMOUS のまま Autoware が制御していない
        self._restart_in_level4(signage)
        signage.sub_operation_mode(_operation_mode(OperationModeState.AUTONOMOUS, False))
        assert signage.autoware_status["driving"] is False
        assert ("auto",) not in [c.args for c in signage.display_signage.call_args_list]

    def test_autonomous_control_shows_auto(self, signage):
        self._restart_in_level4(signage)
        signage.display_signage.reset_mock()
        signage.sub_operation_mode(_operation_mode(OperationModeState.AUTONOMOUS, True))
        signage.display_signage.assert_called_once_with("auto")

    def test_operation_mode_before_driving_status(self, signage):
        # 受信順が逆 (operation mode が先) でも LEVEL4 受信時に auto を出す
        signage._settings["in_experiment"] = False
        signage.sub_operation_mode(_operation_mode(OperationModeState.AUTONOMOUS, True))
        signage.display_signage.reset_mock()
        signage._settings["in_experiment"] = True
        signage._last_driving_mode = DrivingStatus.LEVEL2
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        signage.display_signage.assert_called_once_with("auto")

    @pytest.mark.parametrize("autoware_control", [True, False])
    def test_airport_mrm_is_kept_on_level4(self, signage, autoware_control):
        # 空港モードで MRM 中に再起動し、MRM -> operation mode -> LEVEL4 の順に届いた場合
        signage._settings.update({"in_experiment": False, "airport": True})
        signage._initial_display()
        signage.sub_mrm_callback(MagicMock(state=2))
        signage.sub_operation_mode(_operation_mode(OperationModeState.AUTONOMOUS, autoware_control))
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        assert signage.display_signage.call_args.args == ("mrm",)

    def test_mrm_without_airport_is_not_shown_on_level4(self, signage):
        signage.autoware_status.update({"driving": True, "mrm": True})
        signage.sub_driving_status(_driving_status(DrivingStatus.LEVEL4))
        signage.display_signage.assert_called_once_with("auto")


class TestSubOperationMode:
    @pytest.fixture
    def level4(self, signage):
        signage._settings["in_experiment"] = False
        return signage

    @pytest.mark.parametrize(
        "mode, control",
        [
            (OperationModeState.AUTONOMOUS, False),
            (OperationModeState.STOP, True),
            (OperationModeState.LOCAL, True),
        ],
    )
    def test_not_driving_turns_off(self, level4, mode, control):
        level4.autoware_status["driving"] = True
        level4.sub_operation_mode(_operation_mode(mode, control))
        assert level4.autoware_status["driving"] is False
        level4.display_signage.assert_called_once_with("null")

    def test_same_state_does_not_redraw(self, level4):
        level4.sub_operation_mode(_operation_mode(OperationModeState.AUTONOMOUS, True))
        level4.sub_operation_mode(_operation_mode(OperationModeState.AUTONOMOUS, True))
        level4.display_signage.assert_called_once_with("auto")

    def test_airport_mrm_has_priority(self, level4):
        level4._settings["airport"] = True
        level4.autoware_status["mrm"] = True
        level4.sub_operation_mode(_operation_mode(OperationModeState.AUTONOMOUS, True))
        level4.display_signage.assert_called_once_with("mrm")

    def test_level2_only_updates_state(self, signage):
        signage.sub_operation_mode(_operation_mode(OperationModeState.AUTONOMOUS, True))
        assert signage.autoware_status["driving"] is True
        signage.display_signage.assert_not_called()

    @pytest.mark.parametrize("mode", [display_mode.OFF, display_mode.DESTINATION])
    def test_non_autonomous_display_mode_only_updates_state(self, level4, mode):
        level4._settings["display_mode"] = mode
        level4.sub_operation_mode(_operation_mode(OperationModeState.AUTONOMOUS, True))
        assert level4.autoware_status["driving"] is True
        level4.display_signage.assert_not_called()
