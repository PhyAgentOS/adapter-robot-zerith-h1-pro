"""Camera-only cached driver for Zerith H1 Pro."""

from __future__ import annotations

import logging
import threading
import time
from typing import Any

from . import camera_io
from .config import ZerithCameraStreamConfig

logger = logging.getLogger(__name__)


class ZerithH1ProCameraDriver:
    """Zerith camera cache driver.

    This mirrors the main robot driver's camera cache behavior while avoiding
    loading the H1 robot SDK in the camera process.
    """

    def __init__(
        self,
        *,
        sdk_root: str,
        camera_grpc_target: str,
        cameras: list[ZerithCameraStreamConfig],
        image_fps: int = 30,
        auto_connect: bool = True,
    ) -> None:
        if not cameras:
            raise ValueError("cameras 不能为空")
        self.sdk_root = sdk_root
        self.camera_grpc_target = camera_grpc_target
        self.cameras = cameras
        self.image_fps = image_fps
        self._camera_client = None
        self._camera_thread: threading.Thread | None = None
        self._connect_thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._camera_lock = threading.Lock()
        self._latest_camera_frames: dict[str, Any] = {}
        self._last_timestamps: dict[str, Any] = {}

        if auto_connect:
            self.connect()

    def connect(self) -> None:
        with self._camera_lock:
            if self._camera_client is not None:
                logger.warning("Camera driver is already connected.")
                return
            self._stop_event.clear()

        client = camera_io.connect_client(
            self.sdk_root,
            self.camera_grpc_target,
        )
        with self._camera_lock:
            if self._stop_event.is_set():
                stop = getattr(client, "stop", None)
                if callable(stop):
                    try:
                        stop()
                    except Exception:
                        logger.exception("停止 Zerith camera client 失败。")
                return
            self._camera_client = client
            self._camera_thread = threading.Thread(
                target=self._camera_loop,
                name="H1ProCameraOnlyLoop",
                daemon=True,
            )
            self._camera_thread.start()

    def start_async(self) -> None:
        """Connect to the camera service in a background thread without blocking Dora startup."""
        with self._camera_lock:
            if self._camera_client is not None or (
                self._connect_thread is not None and self._connect_thread.is_alive()
            ):
                return
            self._stop_event.clear()
            self._connect_thread = threading.Thread(
                target=self._connect_background,
                name="H1ProCameraConnect",
                daemon=True,
            )
            self._connect_thread.start()

    def _connect_background(self) -> None:
        try:
            self.connect()
        except Exception:
            logger.exception(
                "连接 Zerith camera service 失败 (%s)；节点将保持存活且不输出过时帧。",
                self.camera_grpc_target,
            )

    def disconnect(self) -> None:
        self._stop_event.set()
        connect_thread = self._connect_thread
        if connect_thread is not None and connect_thread is not threading.current_thread():
            connect_thread.join(timeout=2.0)
        self._connect_thread = None

        camera_thread = self._camera_thread
        if camera_thread is not None and camera_thread is not threading.current_thread():
            camera_thread.join(timeout=1.0)
        self._camera_thread = None

        with self._camera_lock:
            client = self._camera_client
            self._camera_client = None
            self._latest_camera_frames.clear()
            self._last_timestamps.clear()

        if client is not None:
            stop = getattr(client, "stop", None)
            if callable(stop):
                try:
                    stop()
                except Exception:
                    logger.exception("停止 Zerith camera client 失败。")

    def _poll_once(self, cv2: Any) -> None:
        client = self._camera_client
        if client is None:
            return
        for camera in self.cameras:
            if camera.enable_color:
                data = client.get_latest_frame(camera.name)
                if data:
                    frame, timestamp = data
                    if (
                        timestamp is not None
                        and self._last_timestamps.get(camera.output_id) == timestamp
                    ):
                        pass
                    else:
                        payload = camera_io.build_color_payload(
                            frame,
                            timestamp,
                            camera,
                            cv2,
                        )
                        with self._camera_lock:
                            self._latest_camera_frames[camera.output_id] = payload
                            if timestamp is not None:
                                self._last_timestamps[camera.output_id] = timestamp

            if camera.enable_depth and camera.depth_output_id:
                data = client.get_latest_depth(camera.name)
                if data:
                    depth, timestamp = data
                    if (
                        timestamp is not None
                        and self._last_timestamps.get(camera.depth_output_id) == timestamp
                    ):
                        pass
                    else:
                        payload = camera_io.build_depth_payload(
                            depth,
                            timestamp,
                            camera,
                            cv2,
                        )
                        with self._camera_lock:
                            self._latest_camera_frames[camera.depth_output_id] = payload
                            if timestamp is not None:
                                self._last_timestamps[camera.depth_output_id] = timestamp

    def _camera_loop(self) -> None:
        logger.info("Zerith H1 Pro camera cache thread started.")
        cv2 = camera_io.load_cv2()
        period = 1.0 / max(int(self.image_fps), 1)
        next_deadline = time.monotonic()
        while not self._stop_event.is_set():
            try:
                self._poll_once(cv2)
            except Exception as exc:
                logger.error("H1 Pro camera cache thread error: %s", exc)
            next_deadline += period
            remaining = next_deadline - time.monotonic()
            if remaining > 0.0:
                self._stop_event.wait(timeout=remaining)
            else:
                next_deadline = time.monotonic()

    def get_latest_encoded_image(self, output_id: str) -> Any | None:
        with self._camera_lock:
            return self._latest_camera_frames.get(output_id)

    def take_latest_encoded_image(self, output_id: str) -> Any | None:
        """Pop and return the latest unseen encoded frame for ``output_id``."""
        with self._camera_lock:
            return self._latest_camera_frames.pop(output_id, None)
