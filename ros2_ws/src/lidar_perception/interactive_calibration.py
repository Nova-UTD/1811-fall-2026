# Operator review and display previews for LiDAR-camera calibration.
#
# This is the calibration backend for the independent vehicle UI Hub. The hub
# uses preview-only frames; only an explicitly accepted pose updates the URDF.

from array import array
import copy
from functools import partial
import json
import math
from threading import Lock
import time
import xml.etree.ElementTree as ET

from geometry_msgs.msg import TransformStamped
from lidar_camera_calibration.algorithms import (
    confirm_initial_pose, estimate_initial_pose, prepare_fpfh, register_camera,
)
from lidar_camera_calibration.clouds import pack_registered_cloud
from lidar_camera_calibration.diagnostics import icp_quality_diagnostics, log_fpfh_diagnostics
from lidar_camera_calibration.mounts import camera_mount_matrix, update_camera_joints
import numpy as np
from rcl_interfaces.srv import SetParameters
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

HUB_PREFIX = "/lidar_perception/hub"
# Keep camera previews responsive without sending every scan to the Karbon.
PREVIEW_INTERVAL_S = 0.5


def sampled_preview_cloud(msg):
    # Copy about one quarter of a cloud's points for display only.
    #
    # Preserve each point's complete byte record and fields, including colors,
    # point padding, and endianness. Row padding is removed. The input is unchanged.
    preview = copy.copy(msg)
    if not msg.width or not msg.height:
        return preview
    if (not msg.point_step or msg.row_step < msg.width * msg.point_step or
            len(msg.data) < msg.row_step * msg.height):
        raise ValueError('Invalid point-cloud row or point size')
    # Opaque records let NumPy copy each point in one block without decoding
    # or iterating through its individual bytes.
    points = np.ndarray(
        shape=(msg.height, msg.width), dtype=np.dtype(('V', msg.point_step)),
        buffer=msg.data, strides=(msg.row_step, msg.point_step))
    # Keep an even grid for organized clouds; for a single row take every
    # fourth point. Both preserve spatial ordering without decoding XYZ.
    sampled = points[::2, ::2] if msg.height > 1 else points[:, ::4]
    preview.height, preview.width = sampled.shape
    preview.row_step = preview.width * preview.point_step
    preview.data = array('B', sampled.tobytes())
    return preview


def quaternion_from_matrix(matrix):
    # Convert a rigid rotation to ROS quaternion order (x, y, z, w).
    rotation = np.asarray(matrix, dtype=float)[:3, :3]
    trace = float(np.trace(rotation))
    if trace > 0:
        scale = math.sqrt(trace + 1.0) * 2.0
        return ((rotation[2, 1] - rotation[1, 2]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[1, 0] - rotation[0, 1]) / scale, 0.25 * scale)
    axis = int(np.argmax(np.diag(rotation)))
    if axis == 0:
        scale = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        return (0.25 * scale, (rotation[0, 1] + rotation[1, 0]) / scale,
                (rotation[0, 2] + rotation[2, 0]) / scale, (rotation[2, 1] - rotation[1, 2]) / scale)
    if axis == 1:
        scale = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        return ((rotation[0, 1] + rotation[1, 0]) / scale, 0.25 * scale,
                (rotation[1, 2] + rotation[2, 1]) / scale, (rotation[0, 2] - rotation[2, 0]) / scale)
    scale = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
    return ((rotation[0, 2] + rotation[2, 0]) / scale, (rotation[1, 2] + rotation[2, 1]) / scale,
            0.25 * scale, (rotation[1, 0] - rotation[0, 1]) / scale)


def finite_matrix(matrix):
    # Return a JSON-safe homogeneous matrix, or None if it is invalid.
    if matrix is None:
        return None
    try:
        values = np.asarray(matrix, dtype=float)
        return values.tolist() if values.shape == (4, 4) and np.isfinite(values).all() else None
    except (TypeError, ValueError):
        return None


def uncalibrated_description(description, config):
    # Reuse the mount validation and origin update, then restore the floating
    # joints used by the vehicle before calibration.
    identity = np.eye(4)
    robot = ET.fromstring(update_camera_joints(description, dict.fromkeys(config.cameras, identity), config))
    mount_joints = {camera.mount_joint for camera in config.cameras.values()}
    for joint in robot.findall('joint'):
        if joint.get('name') in mount_joints:
            joint.set('type', 'floating')
            joint.find('origin').set('rpy', '0 0 0')
    return ET.tostring(robot, encoding='unicode')


class InteractiveCalibration:

    def __init__(self, node):
        self.node = node
        self.cameras = tuple(node.config.cameras)
        self.active = False
        self.session = 0
        self.clearing = False
        self.clear_session = 0
        self.clear_result = (0, '')
        self.accepted = set()
        self.accepted_quality = {}
        self.candidates = {}
        self.reviews = {}
        self.review_published = set()
        self.review_published_at = {}
        self._last_preview = {}
        self.accept_queue = {}
        self.applying = None
        self.generation = {name: 0 for name in self.cameras}
        self.reasons = {name: "Waiting to start" for name in self.cameras}
        self.revision = 0
        self.overlay_lock = Lock()
        self.group = MutuallyExclusiveCallbackGroup()
        # latest keeps one queued preview cloud and uses best-effort delivery so the Hub can show recent camera data.
        # latched uses reliable, transient-local delivery to retain the latest Hub status while this publisher is running.
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # This publisher sends String messages containing JSON on "/lidar_perception/hub/status".
        # status() fills the JSON with camera states, sensor receive rates, and available poses for the Hub UI.
        # A compatible transient-local subscriber can receive the retained status after it connects.
        self.status_pub = node.create_publisher(String, f"{HUB_PREFIX}/status", latched)
        # TransformBroadcaster creates a publisher on "/tf" for the Hub camera preview frames.
        # Example: publish_cloud() sends the transform from the LiDAR frame to "hub_zed_front_cloud" for the front preview.
        # These preview transforms do not change the vehicle URDF or its accepted camera mounts.
        self.tf = TransformBroadcaster(node)
        # self.preview_pubs stores one PointCloud2 publisher for each camera name.
        # Example: self.preview_pubs["front"] publishes to "/lidar_perception/hub/clouds/front".
        # publish_cloud() labels the preview with a Hub-only frame so the UI can display a proposed or accepted pose.
        # During review, the preview uses the full camera cloud; otherwise, it may publish a sampled cloud.
        # If a subscriber is listening but no valid pose exists, an empty cloud clears the previous preview.
        self.preview_pubs = {name: node.create_publisher(PointCloud2, f"{HUB_PREFIX}/clouds/{name}", latest)
                             for name in self.cameras}
        self.services = [node.create_service(
            Trigger, f"{HUB_PREFIX}/{action}",
            lambda request, response, a=action: self.control(a, None, response),
            callback_group=self.group) for action in ("start", "stop")]
        self.services.append(node.create_service(
            Trigger, f"{HUB_PREFIX}/clear", self.clear_calibration, callback_group=self.group,
        ))
        for name in self.cameras:
            for action in ("review", "accept", "recompute", "release"):
                self.services.append(node.create_service(
                    Trigger, f"{HUB_PREFIX}/{name}/{action}",
                    lambda request, response, a=action, n=name: self.control(a, n, response),
                    callback_group=self.group))
        self.timer = node.create_timer(0.5, self.tick, callback_group=self.group)

    def stopped_cameras(self):
        return self.calibration_snapshot()[0]

    def calibration_snapshot(self):
        # Snapshot cameras to skip (None when inactive) and the current session.
        with self.node.state_lock:
            stopped = self.accepted | set(self.accept_queue) if self.active else None
            return stopped, self.session

    def session_active(self, session):
        # Check whether work still belongs to the active session.
        with self.node.state_lock:
            return self.active and session == self.session

    def note_reasons(self, reasons, stopped, session=None):
        with self.node.state_lock:
            if not self.active or (session is not None and session != self.session):
                return
            for name, reason in reasons.items():
                if reason and name not in stopped and name not in self.accepted and name not in self.accept_queue:
                    self.reasons[name] = reason

    def control(self, action, name, response):
        # Review freezes the displayed proposal, while new estimates continue in
        # the background. Accept always commits that exact reviewed proposal.
        with self.node.state_lock:
            if self.clearing:
                response.success, response.message = False, "Wait for calibration to finish clearing"
            elif action == "start":
                if not self.active:
                    self.session += 1
                    self.active = True
                    self.node.next_calibration = 0.0
                    for camera in self.cameras:
                        if camera not in self.accepted and camera not in self.accept_queue:
                            self.reasons[camera] = "Waiting for sensor data"
                response.success, response.message = True, "Calibration started"
            elif action == "stop":
                if self.active:
                    self.active = False
                    self.session += 1  # Discard results from the stopped session.
                    for camera in self.cameras:
                        self.candidates.pop(camera, None)
                        self.reviews.pop(camera, None)
                        self.review_published.discard(camera)
                        self.review_published_at.pop(camera, None)
                        self.node.pending_candidates.pop(camera, None)
                        self.node.camera_failures.pop(camera, None)
                        if camera not in self.accepted and camera in self.node.camera_poses:
                            # Keep the last accepted pose even if a replacement is applying.
                            self.accepted.add(camera)
                            if camera not in self.accept_queue:
                                self.reasons[camera] = "Previous calibration retained"
                        if camera in self.accepted or camera in self.accept_queue:
                            continue
                        self.generation[camera] += 1
                        self.node.retry_global.add(camera)
                        self.reasons[camera] = "Calibration stopped"
                response.success, response.message = True, "Calibration stopped; accepted poses retained"
            elif name not in self.cameras or not self.active:
                response.success, response.message = False, "Start calibration first"
            elif getattr(self.node, "saved_camera_mounts", None):
                response.success, response.message = False, "Wait for saved calibration to finish restoring"
            elif action == "review":
                candidate = self.candidates.get(name)
                if name in self.accepted or name in self.accept_queue:
                    response.success, response.message = False, "This camera is already accepted or applying"
                elif candidate is None or not candidate["ready"]:
                    response.success, response.message = False, "No valid proposal is ready"
                else:
                    self.reviews[name] = candidate
                    self.review_published.discard(name)
                    self.review_published_at.pop(name, None)
                    response.success, response.message = True, "Review preview selected"
            elif action == "accept":
                review = self.reviews.get(name)
                preview_time = self.review_published_at.get(name)
                if (review is None or name not in self.review_published or preview_time is None
                        or time.monotonic() - preview_time > self.node.config.max_cloud_age_s):
                    response.success, response.message = False, "Wait for a fresh review preview"
                elif name in self.accept_queue:
                    response.success, response.message = False, "Camera update is already being applied"
                else:
                    self.accept_queue[name] = review
                    self.reviews.pop(name, None)
                    self.review_published.discard(name)
                    self.review_published_at.pop(name, None)
                    self.generation[name] += 1  # Discard any calculation already in flight.
                    self.reasons[name] = "Applying accepted calibration"
                    response.success, response.message = True, "Accepted; applying vehicle transform"
            elif action == "recompute":
                if name in self.accept_queue:
                    response.success, response.message = False, "Wait for the current update to finish"
                else:
                    self.generation[name] += 1
                    self.accepted.discard(name)
                    self.reviews.pop(name, None)
                    self.review_published.discard(name)
                    self.review_published_at.pop(name, None)
                    self.candidates.pop(name, None)
                    self.node.pending_candidates.pop(name, None)
                    self.node.camera_failures.pop(name, None)
                    self.node.retry_global.add(name)
                    self.reasons[name] = "Recomputing from fresh scans"
                    self.node.next_calibration = 0.0
                    response.success, response.message = True, "Recomputing this camera"
            elif action == "release":
                self.reviews.pop(name, None)
                self.review_published.discard(name)
                self.review_published_at.pop(name, None)
                response.success, response.message = True, "Review closed"
            else:
                response.success, response.message = False, "Unknown calibration action"
        return response

    def clear_calibration(self, _request, response):
        # Acknowledge the queued request. The status topic carries the result
        # once the vehicle publisher replies and the reset is saved.
        node = self.node
        with node.state_lock:
            if node.update_in_flight:
                response.message = 'A vehicle transform update is in progress. Try again when it finishes.'
                return response
            description = node.robot_description
            if not description or not node.description_client.service_is_ready():
                response.message = 'Vehicle robot description is unavailable. Try again when it is online.'
                return response
            node.update_in_flight = self.clearing = True
        try:
            description = uncalibrated_description(description, node.config)
            request = SetParameters.Request()
            request.parameters = [Parameter('robot_description', Parameter.Type.STRING,
                                            description).to_parameter_msg()]
            future = node.description_client.call_async(request)
            with node.state_lock:
                node.pending_update = future
            future.add_done_callback(lambda reply: self.clear_done(reply, description))
            response.success, response.message = True, 'Clearing calibration…'
        except Exception as exc:
            with node.state_lock:
                node.pending_update = None
                node.update_in_flight = self.clearing = False
            response.message = f'Could not request calibration clear: {exc}'
            node.get_logger().error(response.message)
        return response

    def clear_done(self, future, description):
        node = self.node
        with node.state_lock:
            if node.pending_update is not future:
                return
        try:
            result = future.result()
            if len(result.results) != 1 or not result.results[0].successful:
                reason = result.results[0].reason if result.results else 'no parameter result'
                raise RuntimeError(reason)

            self._reset_state(description)
            save_error = node.persist_live_calibration(description)
            self._clear_clouds()
            if save_error:
                message = f'Live calibration cleared. Saving failed. Try clearing again. {save_error}'
            else:
                message = 'Calibration cleared and saved.'
                node.get_logger().info(message)
        except Exception as exc:
            message = f'Could not clear calibration: {exc}'
            node.get_logger().error(message)
        with node.state_lock:
            self.clear_result = (self.clear_result[0] + 1, message)
            node.pending_update = None
            node.update_in_flight = self.clearing = False

    def _reset_state(self, description):
        node = self.node
        with node.state_lock:
            self.active = False
            self.session += 1  # Invalidate work started before the reset.
            self.clear_session = self.session
            self.accepted.clear()
            self.accepted_quality.clear()
            self.candidates.clear()
            self.reviews.clear()
            self.review_published.clear()
            self.review_published_at.clear()
            self._last_preview.clear()
            self.accept_queue.clear()
            self.reasons = dict.fromkeys(self.cameras, 'Calibration cleared')
            node.camera_mounts.clear()
            node.camera_poses.clear()
            node.camera_anchors.clear()
            node.pending_candidates.clear()
            node.camera_failures.clear()
            node.retry_global.clear()
            node.saved_camera_mounts.clear()
            node.restored_cameras.clear()
            node.robot_description = description
            node.next_calibration = 0.0

    def _clear_clouds(self):
        config = self.node.config
        frame = config.reference_frame or config.cameras[self.cameras[0]].parent_frame
        empty = pack_registered_cloud([], Header(frame_id=frame), config)
        for publisher in self.preview_pubs.values():
            publisher.publish(empty)
        # Publish after any overlay that was already being built from an old pose.
        with self.overlay_lock:
            self.node.registered_pub.publish(empty)

    def status(self):
        now = time.monotonic()
        with self.node.data_lock:
            lidar = self.node.latest_lidar
            samples = self.node.camera_clouds.copy()
            receipts = {name: tuple(times) for name, times in self.node.cloud_receipts.items()}

        def rate(name):
            # Show a recent receive rate, never a stale or single-sample estimate.
            times = [stamp for stamp in receipts.get(name, ()) if 0 <= now - stamp <= 5.0]
            if len(times) < 2 or now - times[-1] > 3.0 or times[-1] <= times[0]:
                return None
            return round((len(times) - 1) / (times[-1] - times[0]), 1)
        with self.node.state_lock:
            cameras = {}
            for name in self.cameras:
                candidate = self.candidates.get(name)
                if name in self.accept_queue:
                    state = "applying"
                elif name in self.accepted:
                    state = "accepted"
                elif name in self.reviews:
                    state = "reviewing"
                elif not self.active:
                    state = "idle"
                elif candidate and candidate["ready"]:
                    state = "ready"
                else:
                    state = "searching"
                previous = self.node.pending_candidates.get(name)
                # Report the held review first, then applying, proposed, or accepted poses.
                selected = self.reviews.get(name)
                source = "review"
                if selected is None:
                    selected, source = self.accept_queue.get(name), "applying"
                if selected is None:
                    selected, source = candidate, "proposal"
                if selected is None:
                    pose = self.node.camera_poses.get(name)
                    if pose is not None:
                        selected = {"frames": pose[:2], "pose": pose[2],
                                    "mount": self.node.camera_mounts.get(name),
                                    "quality": self.accepted_quality.get(name)}
                        source = "accepted" if name in self.accepted else "previous"
                transform = None
                if selected is not None:
                    transform = {
                        "source": source,
                        "lidar_frame": selected["frames"][0],
                        "cloud_frame": selected["frames"][1],
                        'body_frame': self.node.config.cameras[name].body_frame,
                        "preview_frame": f"hub_zed_{name}_cloud",
                        "cloud_to_lidar": finite_matrix(selected.get("pose")),
                        "mount_to_base": finite_matrix(selected.get("mount")),
                        "quality": selected.get("quality"),
                    }
                cameras[name] = {
                    "state": state,
                    "detail": self.reasons[name],
                    "confirmations": len(previous["poses"]) if previous else 0,
                    "required": self.node.config.initial_pose_confirmations if self.node.config.initial_pose_confirmation_enabled else 1,
                    "review_visible": (name in self.review_published
                                       and now - self.review_published_at.get(name, float("-inf"))
                                       <= self.node.config.max_cloud_age_s),
                    "sensor_online": name in samples and now - samples[name][1] <= self.node.config.max_cloud_age_s,
                    "cloud_hz": rate(name),
                    "transform": transform,
                }
            payload = {"active": self.active, "cameras": cameras,
                       "clearing": self.clearing, "clear_session": self.clear_session,
                       "clear_result": self.clear_result,
                       "lidar_online": lidar is not None and now - lidar[1] <= self.node.config.max_cloud_age_s,
                       "lidar_hz": rate("lidar")}
        self.status_pub.publish(String(data=json.dumps(payload)))

    def tick(self):
        self.apply_queued()
        self.status()

    def apply_queued(self):
        # Serialize URDF updates so accepting multiple cameras never loses one.
        with self.node.state_lock:
            if getattr(self.node, "saved_camera_mounts", None):
                return
            if self.node.update_in_flight:
                if (self.applying is not None
                        and time.monotonic() - self.node.update_started > max(30.0, 3 * self.node.config.calibration_interval_s)):
                    self.reasons[self.applying] = "Still waiting for vehicle transform update"
                return  # A timed-out ROS request may still run; never overlap updates.
            if not self.accept_queue:
                candidate = None
            else:
                name = next(iter(self.accept_queue))
                candidate = self.accept_queue[name]
                description = self.node.robot_description
                mounts = self.node.camera_mounts.copy()
                if not description or not self.node.description_client.service_is_ready():
                    self.reasons[name] = "Waiting for vehicle robot_description service"
                    candidate = None
                else:
                    self.node.update_in_flight = True
                    self.node.update_started = time.monotonic()
                    self.applying = name
        if candidate is None:
            return
        try:
            new_description = update_camera_joints(
                description, {**mounts, name: candidate['mount']}, self.node.config,
            )
            request = SetParameters.Request()
            request.parameters = [Parameter("robot_description", Parameter.Type.STRING,
                                            new_description).to_parameter_msg()]
            future = self.node.description_client.call_async(request)
            with self.node.state_lock:
                self.node.pending_update = future
            future.add_done_callback(lambda result: self.update_done(result, name, candidate, new_description))
        except Exception as exc:
            with self.node.state_lock:
                self.accept_queue.pop(name, None)
                self.applying = None
                self.node.update_in_flight = False
                self.reasons[name] = f"Could not apply calibration: {exc}"
            self.node.get_logger().error(f"Could not apply {name} calibration: {exc}")

    def update_done(self, future, name, candidate, description):
        try:
            result = future.result()
            if len(result.results) != 1 or not result.results[0].successful:
                reason = result.results[0].reason if result.results else "no parameter result"
                raise RuntimeError(reason)
            with self.node.state_lock:
                if self.node.pending_update is not future:
                    return
                frames = candidate["frames"]
                pose = candidate["pose"].copy()
                self.node.robot_description = description
                self.node.accept_camera_poses(
                    {name: (*frames, pose)}, {name: candidate['mount'].copy()}, {name},
                )
                self.accepted_quality[name] = candidate.get("quality")
                self.accepted.add(name)
                self.candidates.pop(name, None)
                self.reasons[name] = "Accepted; calibration stopped"
            save_error = self.node.persist_live_calibration(description)
            if save_error:
                with self.node.state_lock:
                    self.reasons[name] = f'Live calibration active; could not save: {save_error}'
            else:
                self.node.get_logger().info(f"Saved camera calibration to {self.node.output_urdf}")
            self.node.get_logger().info(f"Accepted and applied {name} camera calibration.")
        except Exception as exc:
            with self.node.state_lock:
                if self.node.pending_update is future:
                    self.reasons[name] = f"Vehicle transform update failed: {exc}"
            self.node.get_logger().error(f"Could not apply {name} calibration: {exc}")
        finally:
            with self.node.state_lock:
                if self.node.pending_update is future:
                    self.accept_queue.pop(name, None)
                    self.applying = None
                    self.node.pending_update = None
                    self.node.update_in_flight = False

    def publish_cloud(self, name, msg):
        publisher = self.preview_pubs[name]
        if not publisher.get_subscription_count():
            return
        now = time.monotonic()
        with self.node.state_lock:
            session = self.session
            selected = (self.reviews.get(name) or self.accept_queue.get(name)
                        or self.candidates.get(name))
            if selected is None:
                accepted = self.node.camera_poses.get(name)
                selected = {"frames": accepted[:2], "pose": accepted[2]} if accepted else None
            valid = selected is not None and selected["frames"][1] == msg.header.frame_id
            reviewing = self.reviews.get(name) is selected and selected is not None
            signature = ((msg.header.frame_id, selected["frames"],
                          np.asarray(selected["pose"]).tobytes(), reviewing)
                         if valid else (msg.header.frame_id, None))
            previous = self._last_preview.get(name)
            if previous and previous[1] == signature and now - previous[0] < PREVIEW_INTERVAL_S:
                return
            if not valid:
                # Clear the old preview until a pose for this cloud frame is available.
                camera_config = self.node.config.cameras[name]
                reference_frame = self.node.config.reference_frame or camera_config.parent_frame
                publisher.publish(point_cloud2.create_cloud_xyz32(
                    Header(stamp=msg.header.stamp, frame_id=reference_frame), []))
                self._last_preview[name] = (time.monotonic(), signature)
                return
        # Keep full detail for the camera being reviewed, so the operator can
        # inspect alignment before accepting. Normal display uses fewer points.
        preview = copy.copy(msg) if reviewing else sampled_preview_cloud(msg)
        transform = TransformStamped()
        transform.header = Header(stamp=msg.header.stamp, frame_id=selected["frames"][0])
        transform.child_frame_id = f"hub_zed_{name}_cloud"
        pose = selected["pose"]
        translation = transform.transform.translation
        translation.x, translation.y, translation.z = (float(value) for value in pose[:3, 3])
        quaternion = transform.transform.rotation
        quaternion.x, quaternion.y, quaternion.z, quaternion.w = (float(value) for value in quaternion_from_matrix(pose))
        preview.header = Header(stamp=msg.header.stamp, frame_id=transform.child_frame_id)
        with self.node.state_lock:
            if session != self.session:
                return
            self.tf.sendTransform(transform)
            publisher.publish(preview)
            sent_at = time.monotonic()
            self._last_preview[name] = (sent_at, signature)
            if self.reviews.get(name) is selected and msg.width * msg.height:
                self.review_published.add(name)
                self.review_published_at[name] = sent_at

    def calibrate(self, lidar, header, cameras, reasons, session=None):
        # Produce proposals only. No vehicle TF is changed until the operator
        # reviews and accepts one of these exact poses.
        if session is None:
            with self.node.state_lock:
                session = self.session
        lidar_features = None
        for name in self.cameras:
            with self.node.state_lock:
                if not self.active or session != self.session:
                    return
                if name in self.accepted or name in self.accept_queue:
                    continue
                generation = self.generation[name]
            if name not in cameras:
                with self.node.state_lock:
                    if self.active and session == self.session and self.generation[name] == generation:
                        self.reasons[name] = reasons[name]
                continue
            msg, camera = cameras[name]
            frames = (header.frame_id, msg.header.frame_id)
            try:
                if lidar_features is None:
                    lidar_features = prepare_fpfh(lidar, self.node.config)
                    if self.node.config.cloud_diagnostics_enabled:
                        why = "not computed: too few points after FPFH downsampling" if lidar_features[0] is None else None
                        log_fpfh_diagnostics(
                            self.node.get_logger(), 'lidar', lidar_features[1], why,
                        )
                if not self.session_active(session):
                    return
                metrics = {}
                report_features = None
                if self.node.config.cloud_diagnostics_enabled:
                    report_features = partial(log_fpfh_diagnostics, self.node.get_logger(), name)
                initial_pose, reason = estimate_initial_pose(
                    camera, lidar_features, self.node.config, metrics, report_features,
                )
                ransac_metrics = metrics
                if not self.session_active(session):
                    return
                if initial_pose is None:
                    raise ValueError(reason)
                metrics = {}
                pose, reason = register_camera(
                    camera, lidar, initial_pose, self.node.config, metrics,
                )
                if not self.session_active(session):
                    return
                if pose is None:
                    raise ValueError(reason)
                if self.node.config.cloud_diagnostics_enabled and metrics:
                    quality_text = icp_quality_diagnostics(name, metrics, self.node.config)
                    self.node.get_logger().info(quality_text)
                mount = camera_mount_matrix(
                    self.node.tf_buffer, *frames, self.node.config.cameras[name], pose,
                )
                with self.node.state_lock:
                    if (session != self.session or self.generation[name] != generation or name in self.accepted
                            or name in self.accept_queue or not self.active):
                        continue
                    if self.node.config.initial_pose_confirmation_enabled:
                        _, reason = confirm_initial_pose(
                            self.node.pending_candidates, name, frames, pose, header.stamp, msg.header.stamp, self.node.config)
                    else:
                        reason = "Proposal ready for review"
                    self.revision += 1
                    self.candidates[name] = {
                        "frames": frames, "pose": pose.copy(), "mount": mount.copy(),
                        "ready": True, "revision": self.revision,
                        "quality": {
                            key: float(value) for key, value in {
                                "ransac_fitness": ransac_metrics.get("fitness"),
                                "ransac_matches": ransac_metrics.get("matches"),
                                "icp_fitness": metrics.get("fitness"),
                                "icp_rmse_m": metrics.get("rmse"),
                                "icp_matches": metrics.get("matches"),
                            }.items() if value is not None and math.isfinite(float(value))
                        },
                    }
                    self.reasons[name] = reason
            except Exception as exc:
                report_failure = False
                with self.node.state_lock:
                    if (self.active and session == self.session and self.generation[name] == generation and name not in self.accepted
                            and name not in self.accept_queue):
                        previous = self.node.pending_candidates.get(name)
                        count = len(previous["poses"]) if previous and previous["frames"] == frames else 0
                        suffix = f"; keeping {count}/{self.node.config.initial_pose_confirmations}" if count else ""
                        self.reasons[name] = f"{exc}{suffix}"
                        report_failure = True
                if report_failure:
                    self.node.get_logger().warning(f"Hub calibration {name}: {exc}", throttle_duration_sec=30.0)

