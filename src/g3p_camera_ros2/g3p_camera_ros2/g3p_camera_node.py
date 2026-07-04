#!/usr/bin/env python3
import json
import os
import select
import subprocess
import time
from copy import deepcopy
from pathlib import Path

os.environ.setdefault(
    "OPENCV_FFMPEG_CAPTURE_OPTIONS",
    "rtsp_transport;tcp|stimeout;5000000|max_delay;500000|buffer_size;102400",
)

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


class G3PCameraNode(Node):
    def __init__(self):
        super().__init__("g3p_camera_node")

        self.declare_parameter("rtsp_url", "rtsp://192.168.144.135/live")
        self.declare_parameter("frame_id", "g3p_camera_optical_frame")
        self.declare_parameter("camera_name", "g3p_camera")
        self.declare_parameter("image_topic", "image_raw")
        self.declare_parameter("camera_info_topic", "camera_info")
        self.declare_parameter("camera_info_url", "")
        self.declare_parameter("capture_backend", "ffmpeg")
        self.declare_parameter("output_encoding", "bgr8")
        self.declare_parameter("image_width", 960)
        self.declare_parameter("image_height", 544)
        self.declare_parameter("buffer_size", 1)
        self.declare_parameter("open_timeout_ms", 5000)
        self.declare_parameter("read_timeout_ms", 15000)
        self.declare_parameter("reconnect_after_failed_frames", 3)
        self.declare_parameter("reconnect_delay_sec", 1.0)
        self.declare_parameter("publish_rate", 0.0)
        self.declare_parameter("log_fps_interval_sec", 5.0)
        self.declare_parameter("publish_compressed", False)
        self.declare_parameter("compressed_topic", "image_raw/compressed")
        self.declare_parameter("jpeg_quality", 85)

        self.rtsp_url = self.get_parameter("rtsp_url").value
        self.frame_id = self.get_parameter("frame_id").value
        self.camera_name = self.get_parameter("camera_name").value
        self.image_topic = self.get_parameter("image_topic").value
        self.camera_info_topic = self.get_parameter("camera_info_topic").value
        self.camera_info_url = self.get_parameter("camera_info_url").value
        self.capture_backend = str(self.get_parameter("capture_backend").value).lower()
        self.output_encoding = self.get_parameter("output_encoding").value
        self.stream_width = int(self.get_parameter("image_width").value)
        self.stream_height = int(self.get_parameter("image_height").value)
        self.buffer_size = int(self.get_parameter("buffer_size").value)
        self.open_timeout_ms = int(self.get_parameter("open_timeout_ms").value)
        self.read_timeout_ms = int(self.get_parameter("read_timeout_ms").value)
        self.reconnect_after = int(self.get_parameter("reconnect_after_failed_frames").value)
        self.reconnect_delay_sec = float(self.get_parameter("reconnect_delay_sec").value)
        self.publish_rate = float(self.get_parameter("publish_rate").value)
        self.log_fps_interval_sec = float(self.get_parameter("log_fps_interval_sec").value)
        self.publish_compressed = bool(self.get_parameter("publish_compressed").value)
        self.compressed_topic = self.get_parameter("compressed_topic").value
        self.jpeg_quality = int(self.get_parameter("jpeg_quality").value)

        if self.capture_backend not in ("ffmpeg", "opencv"):
            raise ValueError("capture_backend must be ffmpeg or opencv")
        if self.output_encoding not in ("bgr8", "rgb8"):
            raise ValueError("output_encoding must be bgr8 or rgb8")

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, self.image_topic, qos)
        self.camera_info_pub = self.create_publisher(CameraInfo, self.camera_info_topic, qos)
        self.compressed_pub = None
        if self.publish_compressed:
            self.compressed_pub = self.create_publisher(CompressedImage, self.compressed_topic, qos)

        self.camera_info_template = self._load_camera_info(self.camera_info_url)
        self.cap = None
        self.ffmpeg_process = None
        self.ffmpeg_stderr_buffer = ""
        self.failed_reads = 0
        self.next_reconnect_time = 0.0
        self.frames_since_log = 0
        self.last_log_time = time.monotonic()
        self.warned_empty_camera_info = False

        self._open_capture()
        period = 0.001 if self.publish_rate <= 0.0 else max(0.001, 1.0 / self.publish_rate)
        self.capture_timer = self.create_timer(period, self._capture_once)

        self.get_logger().info(
            f"Publishing {self.rtsp_url} with {self.capture_backend} backend to topics "
            f"{self._full_topic_name(self.image_topic)} and "
            f"{self._full_topic_name(self.camera_info_topic)}"
        )

    def _full_topic_name(self, topic_name):
        if topic_name.startswith("/"):
            return topic_name
        namespace = self.get_namespace().rstrip("/")
        if namespace:
            return f"{namespace}/{topic_name}"
        return f"/{topic_name}"

    def _load_camera_info(self, camera_info_url):
        if not camera_info_url:
            self.get_logger().warn(
                "No camera_info_url set. Publishing uncalibrated CameraInfo with K[0] == 0."
            )
            return None

        path = camera_info_url
        if path.startswith("file://"):
            path = path[len("file://") :]
        path = Path(path).expanduser()
        if not path.exists():
            self.get_logger().warn(
                f"camera_info_url does not exist: {camera_info_url}. "
                "Publishing uncalibrated CameraInfo."
            )
            return None

        with path.open("r", encoding="utf-8") as stream:
            data = yaml.safe_load(stream) or {}

        info = CameraInfo()
        info.width = int(data.get("image_width", 0))
        info.height = int(data.get("image_height", 0))
        info.distortion_model = str(data.get("distortion_model", "plumb_bob"))
        info.d = self._matrix_data(data.get("distortion_coefficients"), expected_len=None)
        info.k = self._matrix_data(data.get("camera_matrix"), expected_len=9)
        info.r = self._matrix_data(data.get("rectification_matrix"), expected_len=9)
        info.p = self._matrix_data(data.get("projection_matrix"), expected_len=12)

        if not info.k or len(info.k) != 9:
            self.get_logger().warn(
                f"camera_info_url has no valid camera_matrix: {camera_info_url}. "
                "Publishing uncalibrated CameraInfo."
            )
            return None

        if not info.r or len(info.r) != 9:
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        if not info.p or len(info.p) != 12:
            info.p = [
                info.k[0],
                0.0,
                info.k[2],
                0.0,
                0.0,
                info.k[4],
                info.k[5],
                0.0,
                0.0,
                0.0,
                1.0,
                0.0,
            ]

        self.get_logger().info(f"Loaded camera calibration from {path}")
        return info

    @staticmethod
    def _matrix_data(value, expected_len=None):
        if value is None:
            return []
        if isinstance(value, dict):
            value = value.get("data", [])
        result = [float(v) for v in value]
        if expected_len is not None and len(result) != expected_len:
            return []
        return result

    def _open_capture(self):
        self._release_capture()
        if self.capture_backend == "ffmpeg":
            return self._open_ffmpeg_capture()
        return self._open_opencv_capture()

    def _open_ffmpeg_capture(self):
        if self.stream_width <= 0 or self.stream_height <= 0:
            if not self._probe_stream_geometry():
                self.next_reconnect_time = time.monotonic() + self.reconnect_delay_sec
                return False

        cmd = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel",
            "warning",
            "-rtsp_transport",
            "tcp",
            "-analyzeduration",
            "10000000",
            "-probesize",
            "10000000",
            "-i",
            self.rtsp_url,
            "-an",
            "-sn",
            "-dn",
            "-pix_fmt",
            "bgr24",
            "-f",
            "rawvideo",
            "pipe:1",
        ]

        self.get_logger().info(
            f"Starting ffmpeg rawvideo pipe: {self.stream_width}x{self.stream_height}"
        )
        try:
            self.ffmpeg_process = subprocess.Popen(
                cmd,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                bufsize=0,
            )
        except FileNotFoundError:
            self.get_logger().error("ffmpeg command not found. Install the ffmpeg package.")
            self.next_reconnect_time = time.monotonic() + self.reconnect_delay_sec
            return False

        self.failed_reads = 0
        return True

    def _probe_stream_geometry(self):
        cmd = [
            "ffprobe",
            "-rtsp_transport",
            "tcp",
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=width,height,r_frame_rate,codec_name",
            "-of",
            "json",
            self.rtsp_url,
        ]
        self.get_logger().info(f"Probing RTSP stream geometry: {self.rtsp_url}")
        try:
            result = subprocess.run(
                cmd,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=max(2.0, self.open_timeout_ms / 1000.0 + 3.0),
                check=False,
            )
        except FileNotFoundError:
            self.get_logger().error("ffprobe command not found. Install the ffmpeg package.")
            return False
        except subprocess.TimeoutExpired:
            self.get_logger().error("ffprobe timed out while probing the RTSP stream.")
            return False

        if result.returncode != 0:
            self.get_logger().error(f"ffprobe failed: {result.stderr.strip()}")
            return False

        try:
            data = json.loads(result.stdout)
            stream = data["streams"][0]
            self.stream_width = int(stream["width"])
            self.stream_height = int(stream["height"])
            rate = stream.get("r_frame_rate", "unknown")
            codec = stream.get("codec_name", "unknown")
            self.get_logger().info(
                f"RTSP probe succeeded: codec={codec}, size={self.stream_width}x{self.stream_height}, fps={rate}"
            )
            return self.stream_width > 0 and self.stream_height > 0
        except (KeyError, IndexError, TypeError, ValueError, json.JSONDecodeError) as exc:
            self.get_logger().error(f"Could not parse ffprobe output: {exc}")
            return False

    def _open_opencv_capture(self):
        self.get_logger().info(f"Opening RTSP stream with OpenCV: {self.rtsp_url}")
        self.cap = cv2.VideoCapture(self.rtsp_url, cv2.CAP_FFMPEG)
        if self.buffer_size > 0:
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, self.buffer_size)
        if hasattr(cv2, "CAP_PROP_OPEN_TIMEOUT_MSEC"):
            self.cap.set(cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, self.open_timeout_ms)
        if hasattr(cv2, "CAP_PROP_READ_TIMEOUT_MSEC"):
            self.cap.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, self.read_timeout_ms)

        if not self.cap.isOpened():
            self.get_logger().error(
                "Failed to open RTSP stream with OpenCV. Check Ethernet link, IP route, "
                "RTSP URL, and whether OpenCV was built with FFmpeg."
            )
            self.next_reconnect_time = time.monotonic() + self.reconnect_delay_sec
            return False

        self.stream_width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH) or self.stream_width)
        self.stream_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or self.stream_height)
        fps = float(self.cap.get(cv2.CAP_PROP_FPS) or 0.0)
        self.get_logger().info(
            f"OpenCV RTSP opened. Reported stream: {self.stream_width}x{self.stream_height} @ {fps:.2f} FPS"
        )
        self.failed_reads = 0
        return True

    def _capture_once(self):
        if not self._capture_is_open():
            if time.monotonic() >= self.next_reconnect_time:
                self._open_capture()
            return

        frame = self._read_frame()
        if frame is None:
            self.failed_reads += 1
            if self.failed_reads == 1 or self.failed_reads % 10 == 0:
                self.get_logger().warn(f"Failed to read frame ({self.failed_reads}/{self.reconnect_after})")
            if self.failed_reads >= self.reconnect_after:
                self.get_logger().warn("Too many failed reads. Reconnecting RTSP stream.")
                self._release_capture()
                self.next_reconnect_time = time.monotonic() + self.reconnect_delay_sec
                self.failed_reads = 0
            return

        self.failed_reads = 0
        stamp = self.get_clock().now().to_msg()
        self._publish_frame(frame, stamp)
        self._log_fps()

    def _capture_is_open(self):
        if self.capture_backend == "ffmpeg":
            return self.ffmpeg_process is not None and self.ffmpeg_process.poll() is None
        return self.cap is not None and self.cap.isOpened()

    def _read_frame(self):
        if self.capture_backend == "ffmpeg":
            return self._read_ffmpeg_frame()

        ok, frame = self.cap.read()
        if not ok or frame is None:
            return None
        return frame

    def _read_ffmpeg_frame(self):
        if self.ffmpeg_process is None or self.ffmpeg_process.stdout is None:
            return None
        self._drain_ffmpeg_stderr()
        if self.stream_width <= 0 or self.stream_height <= 0:
            return None

        frame_size = self.stream_width * self.stream_height * 3
        raw = self._read_exact(self.ffmpeg_process.stdout, frame_size, self.read_timeout_ms / 1000.0)
        self._drain_ffmpeg_stderr()
        if raw is None or len(raw) != frame_size:
            return None

        frame = np.frombuffer(raw, dtype=np.uint8).reshape((self.stream_height, self.stream_width, 3))
        return frame.copy()

    def _read_exact(self, pipe, size, timeout_sec):
        fd = pipe.fileno()
        chunks = []
        remaining = size
        deadline = time.monotonic() + max(0.1, timeout_sec)

        while remaining > 0:
            wait_time = deadline - time.monotonic()
            if wait_time <= 0.0:
                return None
            readable, _, _ = select.select([fd], [], [], min(wait_time, 0.25))
            if not readable:
                continue
            chunk = os.read(fd, remaining)
            if not chunk:
                return None
            chunks.append(chunk)
            remaining -= len(chunk)

        return b"".join(chunks)

    def _drain_ffmpeg_stderr(self):
        if self.ffmpeg_process is None or self.ffmpeg_process.stderr is None:
            return

        fd = self.ffmpeg_process.stderr.fileno()
        while True:
            readable, _, _ = select.select([fd], [], [], 0.0)
            if not readable:
                break
            try:
                chunk = os.read(fd, 4096)
            except OSError:
                break
            if not chunk:
                break

            text = chunk.decode("utf-8", errors="replace")
            self.ffmpeg_stderr_buffer += text
            lines = self.ffmpeg_stderr_buffer.splitlines(keepends=True)
            if lines and not lines[-1].endswith(("\n", "\r")):
                self.ffmpeg_stderr_buffer = lines.pop()
            else:
                self.ffmpeg_stderr_buffer = ""
            for line in lines:
                clean = line.strip()
                if clean:
                    self.get_logger().warn(f"ffmpeg: {clean}")

    def _publish_frame(self, frame, stamp):
        if self.output_encoding == "rgb8":
            output_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        else:
            output_frame = frame

        image_msg = self.bridge.cv2_to_imgmsg(output_frame, encoding=self.output_encoding)
        image_msg.header.stamp = stamp
        image_msg.header.frame_id = self.frame_id
        self.image_pub.publish(image_msg)

        height, width = frame.shape[:2]
        camera_info_msg = self._make_camera_info(width, height, image_msg.header)
        self.camera_info_pub.publish(camera_info_msg)

        if self.compressed_pub is not None:
            ok, encoded = cv2.imencode(
                ".jpg",
                frame,
                [int(cv2.IMWRITE_JPEG_QUALITY), max(1, min(100, self.jpeg_quality))],
            )
            if ok:
                compressed = CompressedImage()
                compressed.header = image_msg.header
                compressed.format = "jpeg"
                compressed.data = encoded.tobytes()
                self.compressed_pub.publish(compressed)

    def _make_camera_info(self, width, height, header):
        if self.camera_info_template is not None:
            info = deepcopy(self.camera_info_template)
            info.header = header
            if info.width and info.height and (info.width != width or info.height != height):
                self.get_logger().warn(
                    f"Calibration size {info.width}x{info.height} differs from stream "
                    f"{width}x{height}; publishing current image dimensions with calibration matrices.",
                    throttle_duration_sec=10.0,
                )
            info.width = width
            info.height = height
            return info

        if not self.warned_empty_camera_info:
            self.warned_empty_camera_info = True
            self.get_logger().warn("Camera is publishing uncalibrated CameraInfo. K[0] remains 0.")

        info = CameraInfo()
        info.header = header
        info.width = width
        info.height = height
        info.distortion_model = ""
        info.d = []
        info.k = [0.0] * 9
        info.r = [0.0] * 9
        info.p = [0.0] * 12
        return info

    def _log_fps(self):
        if self.log_fps_interval_sec <= 0.0:
            return
        self.frames_since_log += 1
        now = time.monotonic()
        elapsed = now - self.last_log_time
        if elapsed >= self.log_fps_interval_sec:
            fps = self.frames_since_log / elapsed
            self.get_logger().info(f"Published image rate: {fps:.1f} FPS")
            self.frames_since_log = 0
            self.last_log_time = now

    def _release_capture(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        if self.ffmpeg_process is not None:
            self._drain_ffmpeg_stderr()
            if self.ffmpeg_process.poll() is None:
                self.ffmpeg_process.terminate()
                try:
                    self.ffmpeg_process.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    self.ffmpeg_process.kill()
                    self.ffmpeg_process.wait(timeout=2.0)
            self._drain_ffmpeg_stderr()
            self.ffmpeg_process = None
            self.ffmpeg_stderr_buffer = ""

    def destroy_node(self):
        self._release_capture()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = G3PCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
