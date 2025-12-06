import shutil
import tempfile
from argparse import ArgumentParser
from pathlib import Path

import numpy as np
import rosbag2_py
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import PointCloud2

pc2_dtype = np.dtype(
    [
        ("x", "float32"),
        ("y", "float32"),
        ("z", "float32"),
        ("intensity", "float32"),
        ("tag", "uint8"),
        ("line", "uint8"),
        ("timestamp", "float64"),
    ],
    align=False,
)


def read_messages(input_path: Path, filter: list = []):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(input_path), storage_id="mcap"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )

    topic_types = reader.get_all_topics_and_types()
    type_cache = {}

    def get_typename(topic_name):
        if topic_name not in type_cache:
            print(f"Getting typename for topic {topic_name}")
            for topic_type in topic_types:
                if topic_type.name == topic_name:
                    # We had different package name for livox node in truck project
                    typename = topic_type.type.replace(
                        "livox_driver", "livox_ros_driver2"
                    )
                    type_cache[topic_name] = typename
        return type_cache[topic_name]

    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if filter and topic not in filter: continue
        typename = get_typename(topic)
        msg_type = get_message(typename)
        msg = deserialize_message(data, msg_type)
        yield topic, typename, msg, timestamp
    del reader


def create_writer(output_path: Path):
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(output_path), storage_id="mcap"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )
    return writer


def convert_pc2_to_custom(msg: PointCloud2):
    out_msg = CustomMsg()
    out_msg.header = msg.header
    timebase = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    out_msg.timebase = timebase
    out_msg.point_num = msg.width
    out_msg.lidar_id = 192
    out_msg.points = []

    points = np.frombuffer(msg.data, dtype=pc2_dtype)
    for point in points:
        out_point = CustomPoint()
        out_point.x = float(point["x"])
        out_point.y = float(point["y"])
        out_point.z = float(point["z"])
        out_point.reflectivity = int(point["intensity"])
        out_point.tag = int(point["tag"])
        out_point.line = int(point["line"])

        ts = int(point["timestamp"])
        out_point.offset_time = max(0, ts - timebase)
        out_msg.points.append(out_point)

    return out_msg


def convert(input_path: Path, output_path: Path):
    input_topic = "/livox/lidar"
    output_topic = "/livox/lidar/converted"
    custom_msg_typename = "livox_ros_driver2/msg/CustomMsg"

    with tempfile.TemporaryDirectory() as tmp_dir:
        reader = read_messages(input_path, filter=[input_topic])
        tmp_path = Path(tmp_dir) / "output"
        writer = create_writer(tmp_path)

        writer.create_topic(
            rosbag2_py.TopicMetadata(
                id=1,
                name=output_topic,
                type=custom_msg_typename,
                serialization_format="cdr",
            )
        )

        for topic, _, msg, ts in reader:
            if topic == input_topic:
                msg = convert_pc2_to_custom(msg)
                writer.write(output_topic, serialize_message(msg), ts)

        del writer
        tmp_path = tmp_path / "output_0.mcap"
        if output_path.exists():
            output_path.unlink()
        shutil.copy(tmp_path, output_path)


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("-i", "--input", help="input mcap path")
    args = parser.parse_args()

    input_path = Path(args.input)
    output_path = input_path.with_suffix(".out.mcap")
    convert(input_path, output_path)
