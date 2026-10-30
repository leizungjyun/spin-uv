import argparse
import csv
import json
import math
from pathlib import Path

import cv2


def _load_ros2_modules():
    try:
        import rosbag2_py  # type: ignore
        from builtin_interfaces.msg import Time  # type: ignore
        from rclpy.serialization import serialize_message  # type: ignore
        from sensor_msgs.msg import CameraInfo, Image, Imu  # type: ignore
        from std_msgs.msg import String  # type: ignore
    except Exception as exc:  # pragma: no cover - runtime environment dependent
        raise RuntimeError(
            "需要在安装了 ROS2 和 rosbag2_py 的环境中运行该导出脚本。"
        ) from exc

    return {
        "rosbag2_py": rosbag2_py,
        "Time": Time,
        "serialize_message": serialize_message,
        "CameraInfo": CameraInfo,
        "Image": Image,
        "Imu": Imu,
        "String": String,
    }


def _timestamp_to_stamp(time_cls, timestamp_ns):
    stamp = time_cls()
    stamp.sec = int(timestamp_ns // 1_000_000_000)
    stamp.nanosec = int(timestamp_ns % 1_000_000_000)
    return stamp


def _dict_reader(path):
    with open(path, "r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def _json_reader(path):
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def _topic_metadata(rosbag2_py, name, msg_type, serialization_format="cdr"):
    topic_cls = getattr(rosbag2_py, "TopicMetadata", None)
    if topic_cls is None:
        topic_cls = rosbag2_py._storage.TopicMetadata  # type: ignore[attr-defined]
    try:
        return topic_cls(
            name=name,
            type=msg_type,
            serialization_format=serialization_format,
            offered_qos_profiles="",
        )
    except TypeError:
        return topic_cls(
            name=name,
            type=msg_type,
            serialization_format=serialization_format,
        )


def _intrinsics_to_camera_info(camera_info_cls, time_cls, timestamp_ns, frame_id, intrinsics, distortion_model="plumb_bob"):
    msg = camera_info_cls()
    msg.header.stamp = _timestamp_to_stamp(time_cls, timestamp_ns)
    msg.header.frame_id = frame_id
    msg.width = int(intrinsics["width"])
    msg.height = int(intrinsics["height"])
    msg.distortion_model = distortion_model
    coeffs = list(intrinsics.get("coeffs", [0.0] * 5))
    msg.d = [float(x) for x in coeffs[:5]]
    fx = float(intrinsics["fx"])
    fy = float(intrinsics["fy"])
    ppx = float(intrinsics["ppx"])
    ppy = float(intrinsics["ppy"])
    msg.k = [fx, 0.0, ppx, 0.0, fy, ppy, 0.0, 0.0, 1.0]
    msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    msg.p = [fx, 0.0, ppx, 0.0, 0.0, fy, ppy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return msg


def _image_to_msg(image_cls, time_cls, timestamp_ns, frame_id, image, encoding):
    msg = image_cls()
    msg.header.stamp = _timestamp_to_stamp(time_cls, timestamp_ns)
    msg.header.frame_id = frame_id
    msg.height = int(image.shape[0])
    msg.width = int(image.shape[1])
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = int(image.strides[0])
    msg.data = image.tobytes()
    return msg


def _euler_deg_to_quaternion(roll_deg, pitch_deg, yaw_deg):
    roll = math.radians(float(roll_deg))
    pitch = math.radians(float(pitch_deg))
    yaw = math.radians(float(yaw_deg))

    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


def _imu_row_to_msg(imu_cls, time_cls, row):
    timestamp_ns = int(row["timestamp_ns"])
    msg = imu_cls()
    msg.header.stamp = _timestamp_to_stamp(time_cls, timestamp_ns)
    msg.header.frame_id = "bike_imu_link"

    qx, qy, qz, qw = _euler_deg_to_quaternion(
        row.get("roll_deg", 0.0),
        row.get("pitch_deg", 0.0),
        row.get("yaw_deg", 0.0),
    )
    msg.orientation.x = qx
    msg.orientation.y = qy
    msg.orientation.z = qz
    msg.orientation.w = qw
    msg.angular_velocity.x = float(row.get("gyro_x", 0.0))
    msg.angular_velocity.y = float(row.get("gyro_y", 0.0))
    msg.angular_velocity.z = float(row.get("gyro_z", 0.0))
    msg.linear_acceleration.x = float(row.get("acc_x", 0.0))
    msg.linear_acceleration.y = float(row.get("acc_y", 0.0))
    msg.linear_acceleration.z = float(row.get("acc_z", 0.0))
    return msg


def _string_msg(string_cls, payload):
    msg = string_cls()
    msg.data = payload
    return msg


def export_sequence_to_rosbag2(sequence_dir, output_uri=None, storage_id="mcap"):
    modules = _load_ros2_modules()
    rosbag2_py = modules["rosbag2_py"]
    time_cls = modules["Time"]
    serialize_message = modules["serialize_message"]
    camera_info_cls = modules["CameraInfo"]
    image_cls = modules["Image"]
    imu_cls = modules["Imu"]
    string_cls = modules["String"]

    sequence_path = Path(sequence_dir).resolve()
    session_meta = _json_reader(sequence_path / "meta" / "session.json")
    camera_meta = _json_reader(sequence_path / "meta" / "camera.json")
    frame_rows = _dict_reader(sequence_path / "frames" / "frame_index.csv")
    state_rows = _dict_reader(sequence_path / "state" / "state.csv")

    if not frame_rows:
        raise RuntimeError("frame_index.csv 为空，无法导出 rosbag2。")
    if not state_rows:
        raise RuntimeError("state.csv 为空，无法导出 rosbag2。")

    output_uri = output_uri or str(sequence_path / "rosbag2")
    writer = rosbag2_py.SequentialWriter()
    storage_options = rosbag2_py.StorageOptions(uri=output_uri, storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    writer.open(storage_options, converter_options)

    topics = [
        ("/camera/color/image_raw", "sensor_msgs/msg/Image"),
        ("/camera/color/camera_info", "sensor_msgs/msg/CameraInfo"),
        ("/camera/aligned_depth_to_color/image_raw", "sensor_msgs/msg/Image"),
        ("/camera/aligned_depth_to_color/camera_info", "sensor_msgs/msg/CameraInfo"),
        ("/camera/depth/image_native", "sensor_msgs/msg/Image"),
        ("/camera/infra1/image_rect_raw", "sensor_msgs/msg/Image"),
        ("/vehicle/imu/external", "sensor_msgs/msg/Imu"),
        ("/vehicle/state_json", "std_msgs/msg/String"),
        ("/metadata/session_json", "std_msgs/msg/String"),
        ("/metadata/camera_json", "std_msgs/msg/String"),
    ]
    for name, msg_type in topics:
        writer.create_topic(_topic_metadata(rosbag2_py, name, msg_type))

    first_timestamp_ns = min(
        int(frame_rows[0]["timestamp_ns"]),
        int(state_rows[0]["timestamp_ns"]),
    )
    writer.write(
        "/metadata/session_json",
        serialize_message(_string_msg(string_cls, json.dumps(session_meta, ensure_ascii=False))),
        first_timestamp_ns,
    )
    writer.write(
        "/metadata/camera_json",
        serialize_message(_string_msg(string_cls, json.dumps(camera_meta, ensure_ascii=False))),
        first_timestamp_ns,
    )

    color_info = _intrinsics_to_camera_info(
        camera_info_cls,
        time_cls,
        first_timestamp_ns,
        "camera_color_optical_frame",
        camera_meta["rgb_intrinsics"],
    )
    aligned_depth_info = _intrinsics_to_camera_info(
        camera_info_cls,
        time_cls,
        first_timestamp_ns,
        "camera_color_optical_frame",
        camera_meta["rgb_intrinsics"] if camera_meta.get("align_depth_to_color", True) else camera_meta["depth_intrinsics"],
    )

    actions = []
    for row in frame_rows:
        timestamp_ns = int(row["timestamp_ns"])
        actions.append(("frame", timestamp_ns, row))
    for row in state_rows:
        timestamp_ns = int(row["timestamp_ns"])
        actions.append(("state", timestamp_ns, row))
    actions.sort(key=lambda item: item[1])

    for kind, timestamp_ns, row in actions:
        if kind == "frame":
            rgb_path = row.get("rgb_path", "")
            if rgb_path:
                rgb_img = cv2.imread(str(sequence_path / rgb_path), cv2.IMREAD_COLOR)
                if rgb_img is not None:
                    writer.write(
                        "/camera/color/image_raw",
                        serialize_message(
                            _image_to_msg(
                                image_cls,
                                time_cls,
                                timestamp_ns,
                                "camera_color_optical_frame",
                                rgb_img,
                                "bgr8",
                            )
                        ),
                        timestamp_ns,
                    )
                    color_info.header.stamp = _timestamp_to_stamp(time_cls, timestamp_ns)
                    writer.write(
                        "/camera/color/camera_info",
                        serialize_message(color_info),
                        timestamp_ns,
                    )

            depth_path = row.get("depth_path", "")
            if depth_path:
                depth_img = cv2.imread(str(sequence_path / depth_path), cv2.IMREAD_UNCHANGED)
                if depth_img is not None:
                    writer.write(
                        "/camera/aligned_depth_to_color/image_raw",
                        serialize_message(
                            _image_to_msg(
                                image_cls,
                                time_cls,
                                timestamp_ns,
                                "camera_color_optical_frame",
                                depth_img,
                                "16UC1",
                            )
                        ),
                        timestamp_ns,
                    )
                    aligned_depth_info.header.stamp = _timestamp_to_stamp(time_cls, timestamp_ns)
                    writer.write(
                        "/camera/aligned_depth_to_color/camera_info",
                        serialize_message(aligned_depth_info),
                        timestamp_ns,
                    )

            depth_native_path = row.get("depth_native_path", "")
            if depth_native_path:
                depth_native_img = cv2.imread(str(sequence_path / depth_native_path), cv2.IMREAD_UNCHANGED)
                if depth_native_img is not None:
                    writer.write(
                        "/camera/depth/image_native",
                        serialize_message(
                            _image_to_msg(
                                image_cls,
                                time_cls,
                                timestamp_ns,
                                "camera_depth_optical_frame",
                                depth_native_img,
                                "16UC1",
                            )
                        ),
                        timestamp_ns,
                    )

            ir_path = row.get("ir_path", "")
            if ir_path:
                ir_img = cv2.imread(str(sequence_path / ir_path), cv2.IMREAD_UNCHANGED)
                if ir_img is not None:
                    writer.write(
                        "/camera/infra1/image_rect_raw",
                        serialize_message(
                            _image_to_msg(
                                image_cls,
                                time_cls,
                                timestamp_ns,
                                "camera_infra1_optical_frame",
                                ir_img,
                                "mono8",
                            )
                        ),
                        timestamp_ns,
                    )

        elif kind == "state":
            writer.write(
                "/vehicle/imu/external",
                serialize_message(_imu_row_to_msg(imu_cls, time_cls, row)),
                timestamp_ns,
            )
            writer.write(
                "/vehicle/state_json",
                serialize_message(_string_msg(string_cls, json.dumps(row, ensure_ascii=False))),
                timestamp_ns,
            )

    return output_uri


def main():
    parser = argparse.ArgumentParser(description="Export collected sequence directory to rosbag2.")
    parser.add_argument("sequence_dir", help="Path to one collected sequence directory.")
    parser.add_argument("--output-uri", default=None, help="rosbag2 output directory. Defaults to <sequence_dir>/rosbag2")
    parser.add_argument("--storage-id", default="mcap", help="rosbag2 storage backend, e.g. sqlite3 or mcap.")
    args = parser.parse_args()

    output_uri = export_sequence_to_rosbag2(
        sequence_dir=args.sequence_dir,
        output_uri=args.output_uri,
        storage_id=args.storage_id,
    )
    print(f"rosbag2 exported to: {output_uri}")


if __name__ == "__main__":
    main()
