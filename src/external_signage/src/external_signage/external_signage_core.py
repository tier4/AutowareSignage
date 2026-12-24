from dataclasses import dataclass
import datetime
import time
import serial
import json
import os
import uuid
import yaml
import rclpy
from std_srvs.srv import SetBool
from std_msgs.msg import Bool
from ament_index_python.packages import get_package_share_directory
import external_signage.packet_tools as packet_tools
import external_signage.display_mode as display_mode
from external_signage.display_updater import DisplayUpdater
from autoware_adapi_v1_msgs.msg import MrmState
from autoware_adapi_v1_msgs.msg import OperationModeState
from std_msgs.msg import String
from tier4_external_api_msgs.msg import DrivingStatus

# 車外サイネージの設定ファイルは車内サイネージ (signage_settings.json) と同じ signage 専用
# ディレクトリに置く。/opt/autoware 直下は他アプリと共用で、所有者/権限が他の都合で決まり
# サービスユーザーから書き込めないことがあるため、ecu_system_setup が専用ディレクトリを用意する。
SETTINGS_DIR = "/opt/autoware/signage"

# 表示モード等の永続設定。
SETTINGS_PATH = os.path.join(SETTINGS_DIR, "external_signage_settings.json")
# 旧配置 (ホームディレクトリ)。新しいファイルが無いときの移行元としてのみ読む。
LEGACY_SETTINGS_PATH = os.path.expanduser("~/settings.json")

# SYS-HMI-03: destination.point_id -> td5ファイル名prefix の紐付けを記載する外部ファイル。
# リビルド不要で運用時に編集できる。存在しなければパッケージ同梱テンプレート
# (config/destination_mapping.yaml) から生成する。
# 旧配置 (/opt/autoware/destination_mapping.yaml) は引き継がない。旧配置には実 point_id 判明前の
# 仮ID (2567/2568/2569) のままの車両があり、引き継ぐと誤った対応表が新しい配置へ固定されるため。
DESTINATION_MAPPING_PATH = os.path.join(SETTINGS_DIR, "destination_mapping.yaml")


def _write_atomic(path, text):
    # 一時ファイルへ書いてから置き換える。書き込み途中の電源断で中途半端なファイルが残ると、
    # 次回起動で壊れた設定を読む (対応表は種まきも走らなくなる) ため。
    tmp_path = path + ".tmp"
    with open(tmp_path, "w") as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp_path, path)


@dataclass
class Display:
    address1: int
    address2: int
    height: int
    width: int
    ack_query_ack: list
    ack_data_chunk: list


class Protocol:
    SOT = 0xAA
    EOT = 0x55
    SEND_COLOR = "\x1b[34;1m"
    RECV_COLOR = "\x1b[32;1m"
    ERR_COLOR = "\x1b[31;1m"

    def __init__(self):
        self.front = Display(
            address1=0x70,
            address2=0x8F,
            height=16,
            width=128,
            ack_query_ack=[0xAA, 0x70, 0x8F, 0x07, 0x12, 0x02, 0x1A, 0x01, 0x55],
            ack_data_chunk=[0xAA, 0x70, 0x8F, 0x07, 0x20, 0x30, 0x56, 0x01, 0x55],
        )
        self.back = Display(
            address1=0x80,
            address2=0x7F,
            height=16,
            width=128,
            ack_query_ack=[0xAA, 0x80, 0x7F, 0x07, 0x12, 0x02, 0x1A, 0x01, 0x55],
            ack_data_chunk=[0xAA, 0x80, 0x7F, 0x07, 0x20, 0x30, 0x56, 0x01, 0x55],
        )
        self.side = Display(
            address1=0x90,
            address2=0x6F,
            height=24,
            width=80,
            ack_query_ack=[0xAA, 0x90, 0x6F, 0x07, 0x12, 0x02, 0x1A, 0x01, 0x55],
            ack_data_chunk=[0xAA, 0x90, 0x6F, 0x07, 0x20, 0x30, 0x56, 0x01, 0x55],
        )


class DataSender:
    def __init__(self, bus, parser, protocol, node_logger):
        self._bus = bus
        self._parser = parser
        self._protocol = protocol
        self._logger = node_logger
        self._delay_time = 0.02

    def randomname(self):
        u = uuid.uuid4()
        return u.bytes

    def _send_heartbeat(self, data, ACK_QueryACK):
        timestamp = datetime.datetime.now()
        name_time_packet = packet_tools.gen_name_time_packet(self.randomname(), timestamp, False)
        self._bus.write(name_time_packet)
        packet_tools.dump_packet(name_time_packet, None, self._protocol.SEND_COLOR)
        time.sleep(self._delay_time)
        self._bus.write(data.heartbeat_packet)
        packet_tools.dump_packet(data.heartbeat_packet, None, self._protocol.SEND_COLOR)
        buf = self._parser.wait_ack()
        if not packet_tools.lists_match(buf, ACK_QueryACK):
            if len(buf) == 0:
                self._logger.error("No ACK received for heartbeat.")
            else:
                packet_tools.dump_packet(buf, None, self._protocol.ERR_COLOR)

    def _send_data_packets(self, data, ACK_DataChunk):
        for packet in data.data_packets:
            packet_tools.dump_packet(packet, None, self._protocol.SEND_COLOR)
            self._bus.write(packet)
            buf = self._parser.wait_ack()
            if not packet_tools.lists_match(buf, ACK_DataChunk):
                if len(buf) == 0:
                    self._logger.error("No ACK received for data packet.")
                else:
                    packet_tools.dump_packet(buf, None, self._protocol.ERR_COLOR)

    def send(self, data, ACK_QueryACK, ACK_DataChunk):
        self._send_heartbeat(data, ACK_QueryACK)
        self._send_data_packets(data, ACK_DataChunk)
        return  # Exit after sending all data packets


class ExternalSignage:
    def __init__(self, node):
        self.node = node
        self.protocol = Protocol()

        package_path = get_package_share_directory("external_signage") + "/resource/td5_file/"
        node.declare_parameter("serial_port", "/dev/ttyS0")
        self._serial_port = node.get_parameter("serial_port").get_parameter_value().string_value
        # MRM 中でも「緊急停止中」を表示しない behavior (13=通常の自動走行を継続する)
        node.declare_parameter("mrm.ignore_behaviors", [13])
        self._mrm_ignore_behaviors = list(
            node.get_parameter("mrm.ignore_behaviors").get_parameter_value().integer_array_value
        )

        # SYS-HMI-03: 行先表示用の destination.point_id -> td5ファイル名prefix 対応を起動時にロードする
        self._destination_mapping = self._load_destination_mapping()
        self._last_schedule_raw = ""

        try:
            self.bus = serial.Serial(
                self._serial_port,
                baudrate=38400,
                parity=serial.PARITY_EVEN,
                timeout=0.2,
                exclusive=False,
            )
            self.parser = packet_tools.Parser(self.bus)
            self._external_signage_available = True
        except Exception as e:
            self.node.get_logger().error(str(e))
            self._external_signage_available = False

        try:
            self.displays = {
                "front": self._load_display_data(self.protocol.front, package_path),
                "back": self._load_display_data(self.protocol.back, package_path),
                "side": self._load_display_data(self.protocol.side, package_path),
            }
        except Exception as e:
            self.node.get_logger().error(str(e))

        # シリアル送信は専用スレッドで行う。コールバック (サービス含む) は表示内容を決めて
        # 渡すだけにし、送信の完了 (全面で 5 秒以上) を待たずに戻る。
        # _initial_display より前に起動しておく。
        self._display_updater = None
        if self._external_signage_available:
            self._display_updater = DisplayUpdater(
                list(self.displays), self.send_data, self.node.get_logger()
            )
            self._display_updater.start()

        # driving は「Autoware が自動運転で制御中か」。起動直後は未確認なので False とし、
        # /api/operation_mode/state (transient_local) の受信で実際の状態に合わせる。
        self.autoware_status = {
            "driving": False,
            "mrm": False,
        }

        # ros interface
        api_qos = rclpy.qos.QoSProfile(
            history=rclpy.qos.QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=rclpy.qos.QoSReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        airport_mode_qos = rclpy.qos.QoSProfile(
            history=rclpy.qos.QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=rclpy.qos.QoSReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.QoSDurabilityPolicy.VOLATILE,
        )

        node.create_service(SetBool, "/signage/trigger_external", self.trigger_external_signage)
        node.create_service(SetBool, "/signage/mode_change", self.change_mode)
        self._sub_airport_mode = node.create_subscription(
            Bool, "/signage/airport_mode", self.change_airport_mode, airport_mode_qos
        )
        self.mode_status_pub_ = node.create_publisher(Bool, "/signage/mode_status", api_qos)
        self.setting_pub_ = node.create_publisher(String, "/signage/external/settings", api_qos)
        self._sub_mrm = node.create_subscription(
            MrmState,
            "/api/fail_safe/mrm_state",
            self.sub_mrm_callback,
            api_qos,
        )
        # 自動運転中か (operation mode が AUTONOMOUS かつ Autoware が制御中) を直接購読する。
        # 車内サイネージからの /signage/trigger_external は状態の変化時にしか届かないため、
        # 再起動直後の状態はこちらで決める。オーバーライド中は mode が AUTONOMOUS のまま
        # is_autoware_control_enabled だけ false になるので、両方を見る。
        # publisher は transient_local なので api_qos で起動時に最新状態を受信できる。
        self._sub_operation_mode = node.create_subscription(
            OperationModeState,
            "/api/operation_mode/state",
            self.sub_operation_mode,
            api_qos,
        )

        # Lv2/Lv4 判定は Monitoring API (tier4_monitoring) の走行状態から行う。
        # publisher は QoS(1).transient_local (RELIABLE) なので api_qos で受信できる。
        self._last_driving_mode = None
        self._sub_driving_status = node.create_subscription(
            DrivingStatus,
            "/api/external/get/monitoring/driving/status",
            self.sub_driving_status,
            api_qos,
        )

        # SYS-HMI-03: 行先表示モードの切替サービスと、行先決定に用いる active_schedule 購読
        # active_schedule の publisher (signage_fms_client) は RELIABLE + VOLATILE (depth10) のため
        # durability を VOLATILE で合わせる (api_qos の TRANSIENT_LOCAL だと不整合で受信できない)。
        schedule_qos = rclpy.qos.QoSProfile(
            history=rclpy.qos.QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=rclpy.qos.QoSReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.QoSDurabilityPolicy.VOLATILE,
        )
        # 表示モード (OFF / 自動運転状態表示 / 行先表示) の切替。
        # SetBool 2 本だが、状態の出処は settings["display_mode"] 1 本に集約している。
        # MOT のモード選択はどれを選んでも 1 コールで済む (下の各ハンドラのコメント参照)。
        node.create_service(SetBool, "/signage/display/enable", self.set_display_enable)
        node.create_service(SetBool, "/signage/display/destination", self.set_display_destination)
        self._sub_active_schedule = node.create_subscription(
            String, "/signage/active_schedule", self.sub_active_schedule, schedule_qos
        )

        # 設定を読む。新しい配置に無ければ旧配置から引き継ぎ、どちらにも無ければ既定値で作る。
        self._settings = self._load_settings()
        # 表示モード (in_experiment/airport と排他) を display_mode 1 キーへ正規化し永続化する。
        # 旧 destination_mode しか持たない設定ファイルはここで引き継がれる。
        display_mode.migrate(self._settings)
        try:
            self._save_settings()
        except Exception as e:
            # 保存先が用意されていなくても表示は継続する (変更時の保存で再試行される)。
            self.node.get_logger().error(
                "not able to save settings {}, ERROR: {}".format(SETTINGS_PATH, str(e))
            )

        self._initial_display()
        self.timer = node.create_timer(1, self.pub_setting)

    def _initial_display(self):
        # 起動時の表示。保存済みの表示モード/走行レベルから描画する。
        if self._is_display_off():
            # OFF: 全ディスプレイを空白にして固定する (再起動しても OFF のまま)
            self.pub_mode_status(False)
            self.display_signage("null")
        elif self._is_destination_mode():
            # 行先表示モード: active_schedule 受信までは回送中 (kaiso) を表示 (_resolve_destination)
            self.pub_mode_status(False)
            self._render_destination()
        elif self._settings.get("in_experiment", True):
            self.pub_mode_status(True)
            self.display_signage("experiment")
        else:
            # Lv4: LED は前回のフレームを保持するため明示的に空白にする。
            # 走行状態トピックは停止中だと STOP しか届かず描画が起きない。
            # 自動運転中かは未確認なので auto は出さず、/api/operation_mode/state の受信
            # (sub_operation_mode) で自動運転中と分かるまで null とする。
            self.pub_mode_status(False)
            self.display_signage("null")

    def _display_mode(self):
        return display_mode.from_settings(self._settings)

    def _is_display_off(self):
        return self._display_mode() == display_mode.OFF

    def _is_destination_mode(self):
        return self._display_mode() == display_mode.DESTINATION

    def _skip_autonomous_display(self):
        # 自動運転状態表示 (experiment/auto/mrm/null) を出さないモードかどうか。
        # OFF は空白固定、行先表示は行先td5 が描画を占有するため、どちらも出さない。
        return self._display_mode() != display_mode.AUTONOMOUS

    def pub_setting(self):
        setting = json.dumps(self._settings)
        msg = String()
        msg.data = setting
        self.setting_pub_.publish(msg)

    def pub_mode_status(self, status):
        msg = Bool()
        msg.data = status
        self.mode_status_pub_.publish(msg)

    def _load_destination_mapping(self):
        # destination.point_id -> td5ファイル名prefix の紐付けを外部ファイル (/opt/autoware/signage) から読む。
        # 無ければパッケージ同梱テンプレートから生成する。壊れている場合は空マッピングで
        # 継続する (フォールバックで null 表示)。運用時はこの外部ファイルを編集すればリビルド不要で反映される。
        # point_id は整数だが YAML キーの引用有無で int/str が揺れるため、キーを str に正規化して保持する。
        path = DESTINATION_MAPPING_PATH
        try:
            if not os.path.isfile(path):
                path = self._seed_destination_mapping()
            with open(path, "r") as f:
                data = yaml.safe_load(f) or {}
            raw_mapping = data.get("destination_mapping", {}) or {}
            mapping = {str(k): v for k, v in raw_mapping.items()}
            # 件数だけでは誤った対応表 (仮ID 等) に気付けないため、キーも出す。
            self.node.get_logger().info(
                "loaded destination_mapping from {}: {} entries {}".format(
                    path, len(mapping), sorted(mapping)
                )
            )
            return mapping
        except Exception as e:
            self.node.get_logger().warning(
                "destination_mapping load failed ({}), use empty mapping: {}".format(path, str(e))
            )
            return {}

    def _seed_destination_mapping(self):
        # 初回のみ: パッケージ同梱テンプレートを新しい配置へコピーして初期化する。コピーに失敗した場合は
        # テンプレートを直接読むパスを返す (表示は継続し、次回起動で再試行する)。
        source = (
            get_package_share_directory("external_signage") + "/config/destination_mapping.yaml"
        )
        try:
            os.makedirs(os.path.dirname(DESTINATION_MAPPING_PATH), exist_ok=True)
            with open(source, "r") as src:
                _write_atomic(DESTINATION_MAPPING_PATH, src.read())
        except Exception as e:
            self.node.get_logger().warning(
                "not able to seed destination_mapping to {}, read {} instead: {}".format(
                    DESTINATION_MAPPING_PATH, source, str(e)
                )
            )
            return source
        self.node.get_logger().info(
            "seeded destination_mapping from {} to {}".format(source, DESTINATION_MAPPING_PATH)
        )
        return DESTINATION_MAPPING_PATH

    def _load_td5(self, path, display):
        return packet_tools.TD5Data(
            path, display.address1, display.address2, display.height, display.width
        )

    def _load_display_data(self, display, package_path):
        auto_path = package_path + f"automatic_{display.width}x{display.height}.td5"
        experiment_path = package_path + f"experiment_{display.width}x{display.height}.td5"
        mrm_path = package_path + f"mrm_{display.width}x{display.height}.td5"
        null_path = package_path + f"null_{display.width}x{display.height}.td5"
        data = {
            "auto": self._load_td5(auto_path, display),
            "experiment": self._load_td5(experiment_path, display),
            "mrm": self._load_td5(mrm_path, display),
            "null": self._load_td5(null_path, display),
        }

        # SYS-HMI-03: 行先td5(mappingのprefix)と回送中(kaiso)td5を一括ロードしキャッシュする。
        # 未配置/ロード失敗のファイルはスキップし、表示時に null へフォールバックする。
        suffix = f"_{display.width}x{display.height}.td5"
        for dest_id, prefix in self._destination_mapping.items():
            path = package_path + "destination/" + f"{prefix}{suffix}"
            try:
                data[prefix] = self._load_td5(path, display)
            except Exception as e:
                self.node.get_logger().warning(
                    "destination td5 load failed ({} -> {}, {}x{}): {}".format(
                        dest_id, prefix, display.width, display.height, str(e)
                    )
                )
        try:
            data["kaiso"] = self._load_td5(package_path + f"kaiso{suffix}", display)
        except Exception as e:
            self.node.get_logger().warning(
                "kaiso td5 load failed ({}x{}): {}".format(display.width, display.height, str(e))
            )
        return data

    def send_data(self, display_key, data_key):
        display = self.displays[display_key]
        data = display[data_key]
        ack_query_ack = self.protocol.__dict__[display_key].ack_query_ack
        ack_data_chunk = self.protocol.__dict__[display_key].ack_data_chunk
        sender = DataSender(self.bus, self.parser, self.protocol, self.node.get_logger())
        sender.send(data, ack_query_ack, ack_data_chunk)

    # Lv4のときは自動運転中かどうかで表示を変更する。Lv2のときは変更しない
    def trigger_external_signage(self, request, response):
        try:
            self.autoware_status["driving"] = request.data
            # OFF / 行先表示モード中は既存表示を出さない (状態のみ更新)
            if self._skip_autonomous_display():
                response.success = True
                return response
            if self._settings["in_experiment"]:
                return response
            elif self._settings["airport"]:
                if self.autoware_status["mrm"]:
                    self.display_signage("mrm")
                else:
                    if request.data:
                        self.display_signage("auto")
                    else:
                        self.display_signage("null")
            else:
                if request.data:
                    self.display_signage("auto")
                else:
                    self.display_signage("null")
            response.success = True
        except Exception as e:
            self.node.get_logger().error(str(e))
        return response

    # 自動運転で制御中かどうかが変わったら、Lv4 の表示 (自動運行中 / 空白) を切り替える
    def sub_operation_mode(self, msg):
        try:
            driving = msg.mode == OperationModeState.AUTONOMOUS and msg.is_autoware_control_enabled
            if driving == self.autoware_status["driving"]:
                return
            self.node.get_logger().info("autoware driving -> {}".format(driving))
            self.autoware_status["driving"] = driving
            # OFF / 行先表示モード中は状態のみ更新する。Lv2 は走行状態で表示を変えない
            if self._skip_autonomous_display() or self._settings["in_experiment"]:
                return
            self._restore_existing_display()
        except Exception as e:
            self.node.get_logger().error("Unable to get the operation mode, ERROR: " + str(e))

    # MRMが発生していて空港モードの場合は「緊急停止中」表示にする
    def sub_mrm_callback(self, msg):
        try:
            # 通常走行を継続する MRM (ignore_behaviors) は MRM 非作動と同じ扱いにする
            self.autoware_status["mrm"] = (
                msg.state in [2, 3, 4] and msg.behavior not in self._mrm_ignore_behaviors
            )
            # OFF / 行先表示モード中は既存表示(mrm含む)を出さない (状態のみ更新)
            if self._skip_autonomous_display():
                return
            if self._settings["in_experiment"]:
                return
            if self._settings["airport"] and self.autoware_status["mrm"]:
                self.display_signage("mrm")
            else:
                if self.autoware_status["driving"]:
                    self.display_signage("auto")
                else:
                    self.display_signage("null")
        except Exception as e:
            self.node.get_logger().error("Unable to get the mrm, ERROR: " + str(e))

    # Monitoring API の走行状態を受け取り走行モード (Lv2/Lv4) を変更する
    def sub_driving_status(self, msg):
        try:
            # mode は operation mode が STOP なら STOP、手動運転など自動運転以外なら UNKNOWN になる。
            # 旧 level4_mode_manager の is_level4_driving と同じく直前のレベルを保持したいので、
            # LEVEL2/LEVEL4 のときだけ切り替える。
            if msg.mode not in (DrivingStatus.LEVEL2, DrivingStatus.LEVEL4):
                return
            # publisher は状態変化時のみ publish するが、availability/route の変化でも届くため、
            # レベルが変わったときだけ処理する。/signage/mode_change による手動切替も、
            # 旧トピックと同様に次の実レベル変化までは保持される。
            if msg.mode == self._last_driving_mode:
                return
            is_level4 = msg.mode == DrivingStatus.LEVEL4
            self.node.get_logger().info("driving level -> {}".format("L4" if is_level4 else "L2"))
            # OFF / 行先表示モード中は状態更新のみ行い既存表示は出さない
            skip_display = self._skip_autonomous_display()
            if is_level4:
                self.pub_mode_status(True)
                self._settings["in_experiment"] = False
                if not skip_display:
                    # LEVEL4 は operation mode が AUTONOMOUS なら届き、オーバーライド中
                    # (Autoware が制御していない) でも届く。auto を出すかは driving
                    # (sub_operation_mode で更新) で決める。空港モードで MRM 中なら mrm を優先する
                    self._restore_existing_display()
            else:
                self.pub_mode_status(False)
                self._settings["in_experiment"] = True
                if not skip_display:
                    self.display_signage("experiment")

            self._save_settings()
            # 保存まで終わってから記録する。保存に失敗した場合は同じレベルの次メッセージで再試行する。
            # 方向幕への送信は別スレッドで行うため、送信の失敗はここでは検知しない
            # (失敗した面は DisplayUpdater が次の表示要求で送り直す)
            self._last_driving_mode = msg.mode
        except Exception as e:
            self.node.get_logger().error(str(e))

    # l4かどうかのサービスを受け取り走行モードを変更する
    def change_mode(self, request, response):
        try:
            skip_display = self._skip_autonomous_display()
            if request.data:  # True is L2, False is L4.
                self.pub_mode_status(True)
                self._settings["in_experiment"] = True
                if not skip_display:
                    self.display_signage("experiment")
            else:
                self.pub_mode_status(False)
                self._settings["in_experiment"] = False
                if not skip_display:
                    self.display_signage("null")

            self._save_settings()
            response.success = True
        except Exception as e:
            self.node.get_logger().error(str(e))
            response.success = False
        return response

    # 空港モードにするかどうかのトピックを受け取り空港モードを変更する
    def change_airport_mode(self, msg):
        try:
            self._settings["airport"] = msg.data
            self._save_settings()
        except Exception as e:
            self.node.get_logger().error(str(e))

    def _load_settings(self):
        # 新しい配置 -> 旧配置 -> 既定値 の順に採用する。どれが効いたかを後から追えるよう
        # 採用元を必ずログに出し、新しい配置以外から読んだ場合は警告にする。
        for path in (SETTINGS_PATH, LEGACY_SETTINGS_PATH):
            try:
                if os.path.isfile(path):
                    with open(path, "r") as f:
                        settings = json.load(f)
                    if isinstance(settings, dict):
                        log = self.node.get_logger().info
                        if path != SETTINGS_PATH:
                            log = self.node.get_logger().warning
                        log("loaded settings from {}".format(path))
                        return settings
                    self.node.get_logger().error(
                        "not able to load settings {}, ERROR: not a JSON object".format(path)
                    )
            except Exception as e:
                self.node.get_logger().error(
                    "not able to load settings {}, ERROR: {}".format(path, str(e))
                )
        self.node.get_logger().warning("no settings file found, use default settings")
        return {"in_experiment": True, "airport": False}

    def _save_settings(self):
        os.makedirs(SETTINGS_DIR, exist_ok=True)
        _write_atomic(SETTINGS_PATH, json.dumps(self._settings, indent=4))

    def set_display_enable(self, request, response):
        # 表示の ON/OFF。
        #   data=false -> OFF (全ディスプレイを空白にして固定する)
        #   data=true  -> OFF を解除し自動運転状態表示へ戻す (既に表示中なら現状維持)
        # MOT の「OFF」選択はこの 1 コールで完結する。
        try:
            if request.data:
                if self._is_display_off():
                    self._apply_display_mode(display_mode.AUTONOMOUS)
            else:
                self._apply_display_mode(display_mode.OFF)
            response.success = True
        except Exception as e:
            self.node.get_logger().error(str(e))
            response.success = False
        return response

    def set_display_destination(self, request, response):
        # 表示内容の切替 (in_experiment/airport と排他)。
        #   data=true  -> 行先表示
        #   data=false -> 自動運転状態表示
        # OFF からでも 1 コールで目的のモードへ入る (MOT のモード選択は常に 1 コール)。
        try:
            self._apply_display_mode(
                display_mode.DESTINATION if request.data else display_mode.AUTONOMOUS
            )
            response.success = True
        except Exception as e:
            self.node.get_logger().error(str(e))
            response.success = False
        return response

    def _apply_display_mode(self, mode):
        # 表示モードを永続化し、そのモードの描画を即座に反映する。
        # 永続化に失敗した場合はメモリ上のモードを旧値へ戻し、表示も変えずに例外を伝播する
        # (サービスは失敗を返す)。戻さないと、表示器は旧モードのまま状態トピックだけ新モードを報告する。
        previous = self._settings.get(display_mode.SETTINGS_KEY)
        self._settings[display_mode.SETTINGS_KEY] = mode
        try:
            self._save_settings()
        except Exception:
            self._settings[display_mode.SETTINGS_KEY] = previous
            raise
        self.node.get_logger().info("display_mode -> {}".format(mode))
        if mode == display_mode.OFF:
            self.display_signage("null")
        elif mode == display_mode.DESTINATION:
            # 最新スケジュールから行先td5を描画する
            self._render_destination()
        else:
            # 現在の autoware_status / settings に従い既存表示へ復帰する
            self._restore_existing_display()

    def sub_active_schedule(self, msg):
        # active_schedule は常に保持し、行先表示モード時のみ描画に反映する
        self._last_schedule_raw = msg.data
        if not self._is_destination_mode():
            return
        self._render_destination()

    def _render_destination(self):
        # 最新の active_schedule から表示すべき td5 状態を決定して描画する。
        try:
            data = json.loads(self._last_schedule_raw) if self._last_schedule_raw else None
        except Exception as e:
            self.node.get_logger().warning("active_schedule JSON parse failed: " + str(e))
            self._display_state("null")
            return
        state_key, detail = self._resolve_destination(data)
        self.node.get_logger().info("destination display -> {} ({})".format(state_key, detail))
        self._display_state(state_key)

    def _resolve_destination(self, data):
        # 行先決定ロジック: doing[0] -> todo[0] -> 有効な行先なし。
        # 戻り値 (state_key, detail)。state_key は displays のデータキー (prefix / "kaiso" / "null")。
        # 有効な行先が取れない状態 (スケジュール無し/全完了) は回送中 (kaiso) とする (SYS-HMI-08)。
        # 行先表示モードでは走行中の自動運行中(auto)表示は行わない。
        if not data:
            # スケジュール無し/未受信 -> 回送中
            return "kaiso", "no schedule"
        tasks = data.get("tasks", [])
        doing = [t for t in tasks if t.get("task_type") == "move" and t.get("status") == "doing"]
        todo = [t for t in tasks if t.get("task_type") == "move" and t.get("status") == "todo"]
        task = doing[0] if doing else (todo[0] if todo else None)
        if task is None:
            # doing/todo の move タスクなし = スケジュール完了 -> 回送中
            return "kaiso", "schedule complete"
        dest = task.get("destination") or {}
        point_id = dest.get("point_id")
        dest_name = dest.get("name")
        if point_id is None:
            return "null", "no destination point_id"
        prefix = self._destination_mapping.get(str(point_id))
        if not prefix:
            self.node.get_logger().warning(
                "destination point_id not in mapping: {} ({})".format(point_id, dest_name)
            )
            return "null", "unmapped:{}".format(point_id)
        return prefix, "point_id={} name={}".format(point_id, dest_name)

    def _display_state(self, state_key):
        # 指定キーの td5 を持つディスプレイにはそれを、持たないディスプレイには null (空白) を表示する。
        # 例) 行先td5が 128x16 (front/back) のみで side (80x24) 未用意の場合、front/back は行先を、
        #     side は空白を表示する。全サイズが揃えば自動で全ディスプレイに出る。
        keys = {}
        for d in self.displays:
            if state_key in self.displays.get(d, {}):
                keys[d] = state_key
            else:
                keys[d] = "null"
                if state_key != "null":
                    self.node.get_logger().warning(
                        "td5 not available for '{}' on display '{}', showing null".format(
                            state_key, d
                        )
                    )
        self._display_signage_per_display(keys)

    def _restore_existing_display(self):
        # 自動運転状態表示へ入るとき、既存ロジック(実験/空港MRM/自動運転/停止)へ復帰する。
        if self._settings.get("in_experiment", True):
            self.display_signage("experiment")
        elif self._settings.get("airport") and self.autoware_status["mrm"]:
            self.display_signage("mrm")
        elif self.autoware_status["driving"]:
            self.display_signage("auto")
        else:
            self.display_signage("null")

    def display_signage(self, display_file):
        # 全ディスプレイに同一キーを表示する (既存呼び出し用の薄いラッパ)。
        self._display_signage_per_display({d: display_file for d in self.displays})

    def _display_signage_per_display(self, keys):
        # ディスプレイごとに表示する td5 キーを指定し、送信スレッドへ渡す (送信完了は待たない)。
        # keys: {display_key: data_key} (data_key は各ディスプレイの displays[display_key] に存在すること)
        # 送り済みと同じ内容の省略や、新しい要求による打ち切りは DisplayUpdater が行う。
        if self._display_updater is None:
            return
        self._display_updater.request(keys)
