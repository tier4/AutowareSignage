# tests/external_signage/test_mrm_display.py
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from external_signage import display_mode
from external_signage.external_signage_core import ExternalSignage

NORMAL = 1
MRM_STATES = [2, 3, 4]
CONTINUE_DRIVING = 13  # 通常の自動走行を継続する


@pytest.fixture
def signage():
    # コンストラクタはシリアルポートや設定ファイルに触れるため通さず、必要な属性だけ用意する
    s = ExternalSignage.__new__(ExternalSignage)
    s.node = MagicMock()
    s._settings = {"in_experiment": False, "airport": True, "display_mode": display_mode.AUTONOMOUS}
    s.autoware_status = {"driving": True, "mrm": False}
    s._mrm_ignore_behaviors = [CONTINUE_DRIVING]
    s.display_signage = MagicMock()
    return s


def _mrm(state, behavior):
    return SimpleNamespace(state=state, behavior=behavior)


@pytest.mark.parametrize("state", MRM_STATES)
@pytest.mark.parametrize("behavior", [11, 12, 20, 21])
def test_mrm_is_shown_in_airport_mode(signage, state, behavior):
    signage.sub_mrm_callback(_mrm(state, behavior))
    signage.display_signage.assert_called_once_with("mrm")


@pytest.mark.parametrize("state", MRM_STATES)
@pytest.mark.parametrize("driving, expected", [(True, "auto"), (False, "null")])
def test_ignored_behavior_keeps_normal_display(signage, state, driving, expected):
    signage.autoware_status["driving"] = driving
    signage.sub_mrm_callback(_mrm(state, CONTINUE_DRIVING))
    assert signage.autoware_status["mrm"] is False
    signage.display_signage.assert_called_once_with(expected)


def test_trigger_and_restore_do_not_show_mrm_for_ignored_behavior(signage):
    # MRM 状態を参照する他の経路 (走行状態の通知 / 表示モードの復帰) でも「緊急停止中」を出さない
    signage.sub_mrm_callback(_mrm(2, CONTINUE_DRIVING))
    signage.display_signage.reset_mock()
    signage.trigger_external_signage(MagicMock(data=True), MagicMock())
    signage._restore_existing_display()
    assert [c.args for c in signage.display_signage.call_args_list] == [("auto",), ("auto",)]


def test_display_follows_behavior_change(signage):
    for behavior in (CONTINUE_DRIVING, 12, CONTINUE_DRIVING):
        signage.sub_mrm_callback(_mrm(2, behavior))
    signage.sub_mrm_callback(_mrm(NORMAL, 1))
    shown = [c.args[0] for c in signage.display_signage.call_args_list]
    assert shown == ["auto", "mrm", "auto", "auto"]
