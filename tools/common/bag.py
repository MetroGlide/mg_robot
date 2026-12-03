"""rosbag 操作に関する共通ユーティリティモジュール。"""

import os
from typing import Any, Dict, List, Optional, Tuple, Type

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from tools.common import loc_metrics as lm
from tools.common.geo import chain_static_transforms, quaternion_matrix, quaternion_to_yaw
from tools.common.pose_graph import NODE_MAX_GAP_SEC, load_slam_output
from tools.common.scan_map import MAX_POSE_GAP_SEC


def detect_storage_id(bag_path: str) -> str:
    """rosbagのパスから storage_id ('mcap' または 'sqlite3') を自動判定する。"""
    if os.path.isdir(bag_path):
        meta_path = os.path.join(bag_path, "metadata.yaml")
        if os.path.exists(meta_path):
            try:
                with open(meta_path, "r", encoding="utf-8") as f:
                    meta = yaml.safe_load(f)
                info = meta.get("rosbag2_bagfile_information", {})
                detected = info.get("storage_identifier")
                if detected:
                    return detected
            except Exception:
                pass
        for root, _, files in os.walk(bag_path):
            for file in files:
                if file.endswith(".mcap"):
                    return "mcap"
                if file.endswith(".db3"):
                    return "sqlite3"
    elif os.path.isfile(bag_path):
        if bag_path.endswith(".mcap"):
            return "mcap"
        if bag_path.endswith(".db3"):
            return "sqlite3"
    return "mcap"


def load_metadata(bag_path: str) -> Optional[Dict[str, Any]]:
    """rosbag の metadata.yaml が存在すればロードして返却する。"""
    meta_path = (
        os.path.join(bag_path, "metadata.yaml")
        if os.path.isdir(bag_path)
        else os.path.join(os.path.dirname(bag_path), "metadata.yaml")
    )
    if os.path.exists(meta_path):
        try:
            with open(meta_path, "r", encoding="utf-8") as f:
                return yaml.safe_load(f)
        except Exception:
            return None
    return None


def open_reader(
    bag_path: str,
    storage_id: Optional[str] = None,
    topics: Optional[List[str]] = None,
) -> rosbag2_py.SequentialReader:
    """rosbagリーダーを初期化してオープンし、リーダーを返却する。

    Args:
        bag_path: rosbag のディレクトリまたはファイルパス
        storage_id: ストレージ形式 ('mcap' / 'sqlite3')。未指定時は自動判定
        topics: 読み込み対象のトピック名リスト (フィルタリング)。未指定時は全トピック

    Returns:
        オープン済みの SequentialReader インスタンス
    """
    sid = storage_id or detect_storage_id(bag_path)
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id=sid)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    if topics is not None:
        storage_filter = rosbag2_py.StorageFilter(topics=topics)
        reader.set_filter(storage_filter)

    return reader


def open_writer(
    bag_path: str,
    storage_id: str = "mcap",
) -> rosbag2_py.SequentialWriter:
    """rosbagライターを初期化してオープンし、ライターを返却する。

    Args:
        bag_path: 出力先 rosbag のディレクトリまたはファイルパス
        storage_id: ストレージ形式 (デフォルト: 'mcap')

    Returns:
        writer
    """
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    writer = rosbag2_py.SequentialWriter()
    writer.open(storage_options, converter_options)
    return writer


class MessageDeserializer:
    """トピックのメッセージ型キャッシュおよびデシリアライズを行うクラス。"""

    def __init__(self, topic_types: Optional[Dict[str, str]] = None):
        self._type_map: Dict[str, str] = topic_types or {}
        self._class_cache: Dict[str, Type[Any]] = {}

    def register_topic_type(self, topic: str, msg_type_str: str):
        """トピック名と型文字列のマッピングを登録する。"""
        self._type_map[topic] = msg_type_str

    def get_message_class(self, msg_type_str: str) -> Type[Any]:
        """型文字列から ROS2 メッセージクラスを取得する (キャッシュ付き)。"""
        if msg_type_str not in self._class_cache:
            self._class_cache[msg_type_str] = get_message(msg_type_str)
        return self._class_cache[msg_type_str]

    def deserialize_by_type(self, msg_type_str: str, raw_data: bytes) -> Any:
        """型文字列から直接生データをデシリアライズする。"""
        msg_cls = self.get_message_class(msg_type_str)
        return deserialize_message(raw_data, msg_cls)

    def deserialize(self, topic: str, raw_data: bytes) -> Any:
        """トピック名から型を解決し、生データをデシリアライズする。"""
        msg_type_str = self._type_map.get(topic)
        if not msg_type_str:
            raise KeyError(f"トピック '{topic}' の型情報が登録されていません。")
        return self.deserialize_by_type(msg_type_str, raw_data)


def message_to_dict(msg: Any) -> Any:
    """ROS2 メッセージを辞書に再帰変換し、NumPy 配列やタプルも JSON シリアライズ可能な形式に変換する。"""
    if hasattr(msg, "__slots__"):
        result = {}
        for slot in msg.__slots__:
            val = getattr(msg, slot)
            if isinstance(val, (list, tuple)):
                result[slot] = [message_to_dict(v) for v in val]
            elif hasattr(val, "__slots__"):
                result[slot] = message_to_dict(val)
            elif isinstance(val, np.ndarray):
                result[slot] = val.tolist()
            else:
                result[slot] = val
        return result
    elif isinstance(msg, (list, tuple)):
        return [message_to_dict(v) for v in msg]
    elif isinstance(msg, np.ndarray):
        return msg.tolist()
    else:
        return msg


def read_map_base_poses(
    bag_path: str, map_frame: str, odom_frame: str, base_frame: str
) -> Tuple[np.ndarray, np.ndarray]:
    """/tf の map->odom と odom->base を合成した map->base の姿勢列 (時刻, [x, y, yaw])。"""
    mo, ob = read_map_odom_and_odom_base(bag_path, map_frame, odom_frame, base_frame)
    idx = lm.hold_index(mo[:, 0], ob[:, 0])
    valid = idx >= 0
    return ob[valid, 0], lm.compose(mo[idx[valid], 1:4], ob[valid, 1:4])


def read_map_odom_and_odom_base(
    bag_path: str, map_frame: str, odom_frame: str, base_frame: str
) -> Tuple[np.ndarray, np.ndarray]:
    """/tf の map->odom と odom->base の並び (それぞれ (時刻, x, y, yaw) の行、時刻の順)。"""
    reader = open_reader(bag_path, topics=["/tf"])
    deserializer = MessageDeserializer({t.name: t.type for t in reader.get_all_topics_and_types()})
    map_odom: List[List[float]] = []
    odom_base: List[List[float]] = []
    while reader.has_next():
        name, raw, _ = reader.read_next()
        for tf in deserializer.deserialize(name, raw).transforms:
            pair = (tf.header.frame_id, tf.child_frame_id)
            if pair not in ((map_frame, odom_frame), (odom_frame, base_frame)):
                continue
            q = tf.transform.rotation
            row = [tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9, tf.transform.translation.x,
                   tf.transform.translation.y, quaternion_to_yaw(q.x, q.y, q.z, q.w)]
            (map_odom if pair[0] == map_frame else odom_base).append(row)
    if not map_odom or not odom_base:
        raise SystemExit(f"エラー: {bag_path} の /tf に {map_frame}->{odom_frame} と {odom_frame}->{base_frame} が必要です。")
    return np.array(sorted(map_odom)), np.array(sorted(odom_base))


def read_static_transforms(bag_path: str) -> Dict[str, Tuple[str, np.ndarray]]:
    """rosbag の /tf_static を、子のフレーム -> (親のフレーム, 4x4 の変換) の対応にする。"""
    reader = open_reader(bag_path, topics=["/tf_static"])
    deserializer = MessageDeserializer({t.name: t.type for t in reader.get_all_topics_and_types()})
    static: Dict[str, Tuple[str, np.ndarray]] = {}
    while reader.has_next():
        name, raw, _ = reader.read_next()
        for tf in deserializer.deserialize(name, raw).transforms:
            q, p = tf.transform.rotation, tf.transform.translation
            t = np.eye(4)
            t[:3, :3] = quaternion_matrix(q.x, q.y, q.z, q.w)
            t[:3, 3] = (p.x, p.y, p.z)
            static[tf.child_frame_id] = (tf.header.frame_id, t)
    return static


def read_static_transform(bag_path: str, parent: str, child: str) -> np.ndarray:
    """rosbag の /tf_static から、parent から child への変換 (4x4) を返す。"""
    return chain_static_transforms(read_static_transforms(bag_path), parent, child)


def read_reference_poses(
    pose_bag: Optional[str], pose_graph_dir: Optional[str], map_frame: str, odom_frame: str, base_frame: str
) -> Tuple[np.ndarray, np.ndarray, float]:
    """基準の姿勢列 (時刻, [x, y, yaw]) と、補間を許す間隔の上限 [s] を返す。

    pose_bag は記録の /tf (map->base)。pose_graph_dir は slam_gnss_2d の出力 (pose_graph.json のキーフレーム。
    座標はその SLAM 地図の座標系)。どちらか一方を渡す。
    """
    if (pose_bag is None) == (pose_graph_dir is None):
        raise SystemExit("エラー: 姿勢は --pose-bag と --pose-graph のどちらか一方で指定してください。")
    if pose_bag is not None:
        times, poses = read_map_base_poses(pose_bag, map_frame, odom_frame, base_frame)
        return times, poses, MAX_POSE_GAP_SEC
    nodes, _, _ = load_slam_output(pose_graph_dir)
    return nodes[:, 0], nodes[:, 1:4], NODE_MAX_GAP_SEC
