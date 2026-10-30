import csv
import json
import os
import time
from pathlib import Path

import queue
import threading

import cv2
import numpy as np
import pyrealsense2 as rs


STATE_FIELDS = [
    "timestamp_ns",
    "sync_timestamp_ns",
    "relative_time_s",
    "speed_mps",
    "wheel_rpm",
    "steering_angle_actual_deg",
    "steering_rate_deg_s",
    "steering_target_deg",
    "steering_cmd_angle",
    "roll_deg",
    "roll_rate_deg_s",
    "pitch_deg",
    "yaw_deg",
    "gyro_x",
    "gyro_y",
    "gyro_z",
    "acc_x",
    "acc_y",
    "acc_z",
    "ambient_temperature",
    "accelerator_cmd",
    "brake_cmd",
    "control_mode",
    "human_or_algo",
    "imu_device_timestamp",
    "imu_host_timestamp_ns",
    "imu_system_timestamp_ns",
    "steer_timestamp_ns",
    "steer_system_timestamp_ns",
    "wheel_timestamp_ns",
    "wheel_system_timestamp_ns",
]

FRAME_FIELDS = [
    "frame_id",
    "timestamp_ns",
    "sync_timestamp_ns",
    "relative_time_s",
    "rgb_path",
    "depth_path",
    "depth_native_path",
    "depth_preview_path",
    "ir_path",
    "rgb_frame_number",
    "depth_frame_number",
    "depth_native_frame_number",
    "ir_frame_number",
    "rgb_sensor_timestamp_ms",
    "depth_sensor_timestamp_ms",
    "depth_native_sensor_timestamp_ms",
    "ir_sensor_timestamp_ms",
    "rgb_timestamp_domain",
    "depth_timestamp_domain",
    "depth_native_timestamp_domain",
    "ir_timestamp_domain",
]

EVENT_FIELDS = [
    "timestamp_ns",
    "sync_timestamp_ns",
    "relative_time_s",
    "event_type",
    "message",
]

SYNC_FRAME_FIELDS = [
    "frame_id",
    "timestamp_ns",
    "sync_timestamp_ns",
    "relative_time_s",
    "rgb_frame_number",
    "depth_frame_number",
    "ir_frame_number",
    "rgb_sensor_timestamp_ms",
    "depth_sensor_timestamp_ms",
    "ir_sensor_timestamp_ms",
    "rgb_timestamp_domain",
    "depth_timestamp_domain",
    "ir_timestamp_domain",
    "steering_angle_actual_deg",
    "steering_rate_deg_s",
    "steer_sync_timestamp_ns",
    "steer_age_us",
    "speed_mps",
    "wheel_rpm",
    "wheel_sync_timestamp_ns",
    "wheel_age_us",
    "roll_deg",
    "roll_rate_deg_s",
    "pitch_deg",
    "yaw_deg",
    "gyro_x",
    "gyro_y",
    "gyro_z",
    "acc_x",
    "acc_y",
    "acc_z",
    "ambient_temperature",
    "imu_device_timestamp",
    "imu_sync_timestamp_ns",
    "imu_age_us",
]


def _safe_float(value):
    if value is None:
        return None
    try:
        return float(value)
    except Exception:
        return None


def _safe_sensor_option(sensor, option):
    try:
        if sensor and sensor.supports(option):
            return _safe_float(sensor.get_option(option))
    except Exception:
        return None
    return None


def _intrinsics_to_dict(intrinsics):
    return {
        "width": intrinsics.width,
        "height": intrinsics.height,
        "fx": intrinsics.fx,
        "fy": intrinsics.fy,
        "ppx": intrinsics.ppx,
        "ppy": intrinsics.ppy,
        "model": str(intrinsics.model),
        "coeffs": list(intrinsics.coeffs),
    }


def _extrinsics_to_dict(extrinsics):
    rotation = list(extrinsics.rotation)
    return {
        "rotation": [
            rotation[0:3],
            rotation[3:6],
            rotation[6:9],
        ],
        "translation": list(extrinsics.translation),
    }


def _write_json(path, payload):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)


def _wall_time_ns():
    return time.time_ns()


def _sync_time_ns():
    return time.monotonic_ns()


def _timestamp_domain_name(frame):
    try:
        return str(frame.get_frame_timestamp_domain()).split(".")[-1]
    except Exception:
        return ""


def _session_relative_time_s(session_start_sync_ns, sync_timestamp_ns):
    if session_start_sync_ns <= 0:
        return 0.0
    return (sync_timestamp_ns - session_start_sync_ns) / 1_000_000_000.0


def _age_us(anchor_sync_ns, sample_sync_ns):
    if anchor_sync_ns <= 0 or sample_sync_ns <= 0:
        return ""
    return int((anchor_sync_ns - sample_sync_ns) / 1000)


def _build_frame_synced_row(shared_data, frame_row):
    anchor_sync_ns = frame_row["sync_timestamp_ns"]
    return {
        "frame_id": frame_row["frame_id"],
        "timestamp_ns": frame_row["timestamp_ns"],
        "sync_timestamp_ns": anchor_sync_ns,
        "relative_time_s": frame_row["relative_time_s"],
        "rgb_frame_number": frame_row["rgb_frame_number"],
        "depth_frame_number": frame_row["depth_frame_number"],
        "ir_frame_number": frame_row["ir_frame_number"],
        "rgb_sensor_timestamp_ms": frame_row["rgb_sensor_timestamp_ms"],
        "depth_sensor_timestamp_ms": frame_row["depth_sensor_timestamp_ms"],
        "ir_sensor_timestamp_ms": frame_row["ir_sensor_timestamp_ms"],
        "rgb_timestamp_domain": frame_row["rgb_timestamp_domain"],
        "depth_timestamp_domain": frame_row["depth_timestamp_domain"],
        "ir_timestamp_domain": frame_row["ir_timestamp_domain"],
        "steering_angle_actual_deg": shared_data.current_steer_obs.value,
        "steering_rate_deg_s": shared_data.steering_rate_deg_s.value,
        "steer_sync_timestamp_ns": shared_data.steer_timestamp_ns.value,
        "steer_age_us": _age_us(anchor_sync_ns, shared_data.steer_timestamp_ns.value),
        "speed_mps": shared_data.frame_lin_vel.value,
        "wheel_rpm": shared_data.wheel_rpm.value,
        "wheel_sync_timestamp_ns": shared_data.wheel_timestamp_ns.value,
        "wheel_age_us": _age_us(anchor_sync_ns, shared_data.wheel_timestamp_ns.value),
        "roll_deg": shared_data.roll_deg.value,
        "roll_rate_deg_s": shared_data.roll_rate_deg_s.value,
        "pitch_deg": shared_data.pitch_deg.value,
        "yaw_deg": shared_data.yaw_deg.value,
        "gyro_x": shared_data.gyro_x.value,
        "gyro_y": shared_data.gyro_y.value,
        "gyro_z": shared_data.gyro_z.value,
        "acc_x": shared_data.acc_x.value,
        "acc_y": shared_data.acc_y.value,
        "acc_z": shared_data.acc_z.value,
        "ambient_temperature": shared_data.ambient_temperature.value,
        "imu_device_timestamp": shared_data.imu_device_timestamp.value,
        "imu_sync_timestamp_ns": shared_data.imu_host_timestamp_ns.value,
        "imu_age_us": _age_us(anchor_sync_ns, shared_data.imu_host_timestamp_ns.value),
    }


def generate_sequence_id(config):
    dataset_cfg = config.get("dataset", {})
    configured = str(dataset_cfg.get("sequence_id", "")).strip()
    if configured:
        return configured
    return time.strftime("sequence_%Y%m%d_%H%M%S", time.localtime())


def prepare_collection_session(config, device_paths):
    dataset_cfg = config.get("dataset", {})
    sequence_id = generate_sequence_id(config)
    base_dir = Path(dataset_cfg.get("base_dir", "./dataset_sequences")).resolve()
    session_dir = base_dir / sequence_id
    created_timestamp_ns = _wall_time_ns()
    created_sync_timestamp_ns = _sync_time_ns()

    for subdir in [
        session_dir / "meta",
        session_dir / "state",
        session_dir / "events",
        session_dir / "frames" / "rgb",
        session_dir / "frames" / "depth",
        session_dir / "frames" / "depth_native",
        session_dir / "frames" / "depth_preview",
        session_dir / "frames" / "ir",
    ]:
        subdir.mkdir(parents=True, exist_ok=True)

    session_meta = {
        "urban_village_id": dataset_cfg.get("urban_village_id", ""),
        "route_id": dataset_cfg.get("route_id", ""),
        "sequence_id": sequence_id,
        "operator": dataset_cfg.get("operator", ""),
        "notes": dataset_cfg.get("notes", ""),
        "created_at": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime()),
        "created_timestamp_ns": created_timestamp_ns,
        "created_sync_timestamp_ns": created_sync_timestamp_ns,
        "device_paths": device_paths,
        "environment": config.get("environment", {}),
        "camera": config.get("camera", {}),
        "steering": config.get("steering", {}),
        "wheel": config.get("wheel", {}),
        "controls": config.get("controls", {}),
    }
    _write_json(session_dir / "meta" / "session.json", session_meta)
    _write_json(session_dir / "meta" / "config_snapshot.json", config)

    return str(session_dir), sequence_id


def state_sampler_process(shared_data, record_queue, config):
    state_hz = max(float(config.get("recording", {}).get("state_hz", 100)), 1.0)
    interval_s = 1.0 / state_hz

    while shared_data.running.value:
      try:
        timestamp_ns = _wall_time_ns()
        sync_timestamp_ns = _sync_time_ns()
        row = {
            "timestamp_ns": timestamp_ns,
            "sync_timestamp_ns": sync_timestamp_ns,
            "relative_time_s": round(
                _session_relative_time_s(shared_data.session_start_ns.value, sync_timestamp_ns), 6
            ),
            "speed_mps": shared_data.frame_lin_vel.value,
            "wheel_rpm": shared_data.wheel_rpm.value,
            "steering_angle_actual_deg": shared_data.current_steer_obs.value,
            "steering_rate_deg_s": shared_data.steering_rate_deg_s.value,
            "steering_target_deg": shared_data.steering_angle.value,
            "steering_cmd_angle": shared_data.steering_cmd_angle.value,
            "roll_deg": shared_data.roll_deg.value,
            "roll_rate_deg_s": shared_data.roll_rate_deg_s.value,
            "pitch_deg": shared_data.pitch_deg.value,
            "yaw_deg": shared_data.yaw_deg.value,
            "gyro_x": shared_data.gyro_x.value,
            "gyro_y": shared_data.gyro_y.value,
            "gyro_z": shared_data.gyro_z.value,
            "acc_x": shared_data.acc_x.value,
            "acc_y": shared_data.acc_y.value,
            "acc_z": shared_data.acc_z.value,
            "ambient_temperature": shared_data.ambient_temperature.value,
            "accelerator_cmd": shared_data.accelerator.value,
            "brake_cmd": shared_data.brake.value,
            "control_mode": shared_data.duty_cycle_or_rpm.value,
            "human_or_algo": shared_data.human_or_algo.value,
            "imu_device_timestamp": shared_data.imu_device_timestamp.value,
            "imu_host_timestamp_ns": shared_data.imu_host_timestamp_ns.value,
            "imu_system_timestamp_ns": shared_data.imu_system_timestamp_ns.value,
            "steer_timestamp_ns": shared_data.steer_timestamp_ns.value,
            "steer_system_timestamp_ns": shared_data.steer_system_timestamp_ns.value,
            "wheel_timestamp_ns": shared_data.wheel_timestamp_ns.value,
            "wheel_system_timestamp_ns": shared_data.wheel_system_timestamp_ns.value,
        }
        record_queue.put({"type": "state", "row": row})
      except Exception as e:
        print(f"state_sampler 异常: {e}")
      time.sleep(interval_s)


def recorder_process(shared_data, record_queue, session_dir, config):
    session_path = Path(session_dir)
    state_csv = session_path / "state" / "state.csv"
    frame_csv = session_path / "frames" / "frame_index.csv"
    sync_csv = session_path / "frames" / "synced_frame_state.csv"
    event_csv = session_path / "events" / "events.csv"

    with open(state_csv, "w", newline="", encoding="utf-8") as state_f, \
            open(frame_csv, "w", newline="", encoding="utf-8") as frame_f, \
            open(sync_csv, "w", newline="", encoding="utf-8") as sync_f, \
            open(event_csv, "w", newline="", encoding="utf-8") as event_f:
        state_writer = csv.DictWriter(state_f, fieldnames=STATE_FIELDS)
        frame_writer = csv.DictWriter(frame_f, fieldnames=FRAME_FIELDS)
        sync_writer = csv.DictWriter(sync_f, fieldnames=SYNC_FRAME_FIELDS)
        event_writer = csv.DictWriter(event_f, fieldnames=EVENT_FIELDS)
        state_writer.writeheader()
        frame_writer.writeheader()
        sync_writer.writeheader()
        event_writer.writeheader()

        event_writer.writerow(
            {
                "timestamp_ns": _wall_time_ns(),
                "sync_timestamp_ns": _sync_time_ns(),
                "relative_time_s": 0.0,
                "event_type": "session_start",
                "message": "Recorder started",
            }
        )
        state_f.flush()
        frame_f.flush()
        sync_f.flush()
        event_f.flush()

        idle_loops_after_stop = 0
        while True:
            try:
                message = record_queue.get(timeout=0.2)
            except Exception:
                if shared_data.running.value:
                    continue
                idle_loops_after_stop += 1
                if idle_loops_after_stop >= 10:
                    break
                continue

            idle_loops_after_stop = 0
            msg_type = message.get("type")
            row = message.get("row", {})

            if msg_type == "state":
                state_writer.writerow(row)
                state_f.flush()
            elif msg_type == "frame":
                frame_writer.writerow(row)
                frame_f.flush()
            elif msg_type == "synced_frame":
                sync_writer.writerow(row)
                sync_f.flush()
            elif msg_type == "event":
                event_writer.writerow(row)
                event_f.flush()

        event_writer.writerow(
            {
                "timestamp_ns": _wall_time_ns(),
                "sync_timestamp_ns": _sync_time_ns(),
                "relative_time_s": round(
                    _session_relative_time_s(shared_data.session_start_ns.value, _sync_time_ns()), 6
                ),
                "event_type": "session_stop",
                "message": "Recorder stopped",
            }
        )
        event_f.flush()


def _image_writer_thread(write_queue, session_path):
    """后台线程：从队列取图片数据并写入磁盘。"""
    while True:
        item = write_queue.get()
        if item is None:  # 退出信号
            break
        for rel_path, image in item:
            cv2.imwrite(str(session_path / rel_path), image)


def camera_collect_process(shared_data, record_queue, session_dir, config):
    camera_cfg = config.get("camera", {})
    recording_cfg = config.get("recording", {})
    session_path = Path(session_dir)

    save_rgb = bool(recording_cfg.get("save_rgb", True))
    save_depth = bool(recording_cfg.get("save_depth", True))
    save_depth_native = bool(recording_cfg.get("save_depth_native", True))
    save_depth_preview = bool(recording_cfg.get("save_depth_preview", True))
    save_ir = bool(recording_cfg.get("save_ir", True))

    depth_width = int(camera_cfg.get("depth_width", 1280))
    depth_height = int(camera_cfg.get("depth_height", 720))
    color_width = int(camera_cfg.get("color_width", 1280))
    color_height = int(camera_cfg.get("color_height", 720))
    fps = int(camera_cfg.get("fps", 30))
    enable_ir = bool(camera_cfg.get("enable_ir", True))
    align_depth_to_color = bool(camera_cfg.get("align_depth_to_color", True))

    pipeline = rs.pipeline()
    rs_config = rs.config()
    rs_config.enable_stream(rs.stream.depth, depth_width, depth_height, rs.format.z16, fps)
    rs_config.enable_stream(rs.stream.color, color_width, color_height, rs.format.bgr8, fps)
    if enable_ir:
        rs_config.enable_stream(rs.stream.infrared, 1, depth_width, depth_height, rs.format.y8, fps)

    profile = None
    frame_id = 0

    try:
        profile = pipeline.start(rs_config)
        device = profile.get_device()
        aligner = rs.align(rs.stream.color) if align_depth_to_color else None
        color_sensor = next((sensor for sensor in device.sensors if sensor.get_info(rs.camera_info.name) == "RGB Camera"), None)
        depth_sensor = device.first_depth_sensor()
        if color_sensor and color_sensor.supports(rs.option.global_time_enabled):
            color_sensor.set_option(rs.option.global_time_enabled, 1)
        if depth_sensor and depth_sensor.supports(rs.option.global_time_enabled):
            depth_sensor.set_option(rs.option.global_time_enabled, 1)

        color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
        depth_profile = profile.get_stream(rs.stream.depth).as_video_stream_profile()
        ir_profile = None
        if enable_ir:
            try:
                ir_profile = profile.get_stream(rs.stream.infrared).as_video_stream_profile()
            except Exception:
                ir_profile = None

        camera_meta = {
            "camera_name": device.get_info(rs.camera_info.name),
            "camera_model": "D435i",
            "rgb_width": color_profile.get_intrinsics().width,
            "rgb_height": color_profile.get_intrinsics().height,
            "rgb_intrinsics": _intrinsics_to_dict(color_profile.get_intrinsics()),
            "rgb_distortion": _intrinsics_to_dict(color_profile.get_intrinsics())["coeffs"],
            "rgb_source_format": "bgr8",
            "rgb_exposure": _safe_sensor_option(color_sensor, rs.option.exposure),
            "rgb_gain": _safe_sensor_option(color_sensor, rs.option.gain),
            "rgb_white_balance": _safe_sensor_option(color_sensor, rs.option.white_balance),
            "rgb_global_time_enabled": _safe_sensor_option(color_sensor, rs.option.global_time_enabled),
            "depth_width": depth_profile.get_intrinsics().width,
            "depth_height": depth_profile.get_intrinsics().height,
            "depth_intrinsics": _intrinsics_to_dict(depth_profile.get_intrinsics()),
            "depth_unit": "mm",
            "depth_scale_m": _safe_float(depth_sensor.get_depth_scale()) if depth_sensor else None,
            "depth_range_min_m": _safe_sensor_option(depth_sensor, rs.option.min_distance),
            "depth_range_max_m": _safe_sensor_option(depth_sensor, rs.option.max_distance),
            "depth_global_time_enabled": _safe_sensor_option(depth_sensor, rs.option.global_time_enabled),
            "rgb_to_depth_extrinsics": _extrinsics_to_dict(color_profile.get_extrinsics_to(depth_profile)),
            "align_depth_to_color": align_depth_to_color,
            "aligned_depth_width": color_profile.get_intrinsics().width if align_depth_to_color else depth_profile.get_intrinsics().width,
            "aligned_depth_height": color_profile.get_intrinsics().height if align_depth_to_color else depth_profile.get_intrinsics().height,
            "ir_enabled": enable_ir and ir_profile is not None,
            "ir_intrinsics": _intrinsics_to_dict(ir_profile.get_intrinsics()) if ir_profile else None,
            "product_line": device.get_info(rs.camera_info.product_line),
            "serial_number": device.get_info(rs.camera_info.serial_number),
            "fps": fps,
        }
        _write_json(session_path / "meta" / "camera.json", camera_meta)

        # 启动异步写图线程
        write_queue = queue.Queue(maxsize=60)  # 缓冲约 2 秒 @30fps
        writer = threading.Thread(
            target=_image_writer_thread,
            args=(write_queue, session_path),
            daemon=True,
        )
        writer.start()

        while shared_data.running.value:
            try:
                frames = pipeline.wait_for_frames()
            except Exception:
                continue  # RealSense processing block 偶发错误，跳过该帧
            native_depth_frame = frames.get_depth_frame()
            color_frame = frames.get_color_frame()
            try:
                aligned_frames = aligner.process(frames) if aligner is not None else frames
            except Exception:
                continue  # 对齐失败，跳过该帧
            aligned_depth_frame = aligned_frames.get_depth_frame()
            aligned_color_frame = aligned_frames.get_color_frame()
            ir_frame = None
            if enable_ir:
                try:
                    ir_frame = frames.get_infrared_frame(1)
                except Exception:
                    ir_frame = None

            if not color_frame or not native_depth_frame or not aligned_depth_frame or not aligned_color_frame:
                continue

            timestamp_ns = _wall_time_ns()
            sync_timestamp_ns = _sync_time_ns()
            relative_time_s = round(
                _session_relative_time_s(shared_data.session_start_ns.value, sync_timestamp_ns), 6
            )
            frame_stem = f"{frame_id:06d}"

            color_image = np.asanyarray(aligned_color_frame.get_data())
            depth_image = np.asanyarray(aligned_depth_frame.get_data())
            depth_native_image = np.asanyarray(native_depth_frame.get_data())
            depth_preview = cv2.applyColorMap(
                cv2.convertScaleAbs(depth_image, alpha=0.03),
                cv2.COLORMAP_JET,
            )
            ir_image = np.asanyarray(ir_frame.get_data()) if ir_frame else None

            rgb_rel = f"frames/rgb/{frame_stem}.png"
            depth_rel = f"frames/depth/{frame_stem}.png"
            depth_native_rel = f"frames/depth_native/{frame_stem}.png"
            preview_rel = f"frames/depth_preview/{frame_stem}.jpg"
            ir_rel = f"frames/ir/{frame_stem}.png" if ir_image is not None else ""

            # ★ 先构建 frame_row 和 synced_row（传感器快照与帧时间戳几乎同步）
            frame_row = {
                "frame_id": frame_id,
                "timestamp_ns": timestamp_ns,
                "sync_timestamp_ns": sync_timestamp_ns,
                "relative_time_s": relative_time_s,
                "rgb_path": rgb_rel if save_rgb else "",
                "depth_path": depth_rel if save_depth else "",
                "depth_native_path": depth_native_rel if save_depth_native else "",
                "depth_preview_path": preview_rel if save_depth_preview else "",
                "ir_path": ir_rel if save_ir and ir_image is not None else "",
                "rgb_frame_number": aligned_color_frame.get_frame_number(),
                "depth_frame_number": aligned_depth_frame.get_frame_number(),
                "depth_native_frame_number": native_depth_frame.get_frame_number(),
                "ir_frame_number": ir_frame.get_frame_number() if ir_frame else "",
                "rgb_sensor_timestamp_ms": aligned_color_frame.get_timestamp(),
                "depth_sensor_timestamp_ms": aligned_depth_frame.get_timestamp(),
                "depth_native_sensor_timestamp_ms": native_depth_frame.get_timestamp(),
                "ir_sensor_timestamp_ms": ir_frame.get_timestamp() if ir_frame else "",
                "rgb_timestamp_domain": _timestamp_domain_name(aligned_color_frame),
                "depth_timestamp_domain": _timestamp_domain_name(aligned_depth_frame),
                "depth_native_timestamp_domain": _timestamp_domain_name(native_depth_frame),
                "ir_timestamp_domain": _timestamp_domain_name(ir_frame) if ir_frame else "",
            }
            synced_row = _build_frame_synced_row(shared_data, frame_row)

            # ★ 异步写图片（非阻塞，队列满则丢弃本帧图片）
            images_to_save = []
            if save_rgb:
                images_to_save.append((rgb_rel, color_image))
            if save_depth:
                images_to_save.append((depth_rel, depth_image))
            if save_depth_native:
                images_to_save.append((depth_native_rel, depth_native_image))
            if save_depth_preview:
                images_to_save.append((preview_rel, depth_preview))
            if save_ir and ir_image is not None:
                images_to_save.append((ir_rel, ir_image))
            try:
                write_queue.put_nowait(images_to_save)
            except queue.Full:
                pass  # 队列满则丢弃本帧图片，避免阻塞主循环

            record_queue.put({"type": "frame", "row": frame_row})
            record_queue.put({"type": "synced_frame", "row": synced_row})

            frame_id += 1

    except Exception as e:
        print(f"相机进程异常: {e}")
        record_queue.put(
            {
                "type": "event",
                "row": {
                    "timestamp_ns": _wall_time_ns(),
                    "sync_timestamp_ns": _sync_time_ns(),
                    "relative_time_s": round(
                        _session_relative_time_s(shared_data.session_start_ns.value, _sync_time_ns()), 6
                    ),
                    "event_type": "camera_error",
                    "message": str(e),
                },
            }
        )
    finally:
        try:
            write_queue.put(None)  # 通知写图线程退出
        except Exception:
            pass
        try:
            if profile is not None:
                pipeline.stop()
        except Exception:
            pass
