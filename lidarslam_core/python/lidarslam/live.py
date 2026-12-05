"""Live mapping without ROS 2: feed IMU and LiDAR messages as they arrive, get poses as they go.

A :class:`Session` is the one-pass mapping (:mod:`lidarslam.mapping`) driven message by message
instead of over a log: RKO-LIO registers each scan, its deskewed scan and odometry go to the
graph_based_slam backend at once, and the backend reports every scan's *live* pose: the odometry
pose corrected by the latest pose-graph optimization its background worker has finished, which
is what a robot could use at that moment (the backend's causal trajectory,
``trajectory_causal.tum``). :meth:`Session.finish` runs the backend's remaining stages and writes
the same files as ``python -m lidarslam map``. With ``store`` (:class:`lidarslam.store.Store`) the
finished session is added to that long-term map store and, as its first session, exported as the
store's Autoware bundle (milestone L2).

:func:`replay` plays a sensor log into a session, at the sensor's rate with ``realtime`` (the
playback waits for each message's log time), and records how far behind the data the poses came.
This is the "live" mode of docs/roadmap/long-term-mapping-2026-11.md (milestone L1).
"""

from __future__ import annotations

import gc
import json
from pathlib import Path
import sys
import time
from typing import Any, Callable

import numpy as np

from lidarslam import _core
from lidarslam.io import IMU, NAV_SAT_FIX, ODOMETRY, POINT_CLOUD2, SensorLog
from lidarslam.mapping import deskewed_cloud, odometry_message
from lidarslam.odometry import make_driver
from lidarslam.store import SessionRefused, Store

# An update whose submaps stand more than this far above or below the stored sessions' (95th
# percentile where the paths overlap) is not added to the store (lidarslam.height_check).
MAX_HEIGHT_DRIFT_M = 1.5

LivePose = dict[str, Any]

_FLOAT_FIELD_DTYPES = {7: 'f4', 8: 'f8'}


def _stamp_ns(header: Any) -> int:
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def _packed_cloud_xyz(cloud: Any) -> np.ndarray:
    """Decode finite (N, 3) float64 XYZ points from a ``_core.PackedCloud``."""
    count = int(cloud.width) * int(cloud.height)
    if count == 0:
        return np.empty((0, 3), dtype=np.float64)
    fields = {f.name: f for f in cloud.fields}
    for axis in 'xyz':
        if axis not in fields:
            raise ValueError(f'PackedCloud missing required field {axis!r}')
        field = fields[axis]
        if int(field.datatype) not in _FLOAT_FIELD_DTYPES or int(field.count) != 1:
            raise ValueError(
                f'PackedCloud field {axis!r} must be scalar float32/float64, '
                f'got datatype={field.datatype}, count={field.count}')
    endian = '>' if cloud.is_bigendian else '<'
    point_step = int(cloud.point_step)
    row_step = int(cloud.row_step)
    raw = np.frombuffer(cloud.data, dtype=np.uint8)
    if int(cloud.height) > 1:
        expected = int(cloud.height) * row_step
        if raw.size < expected:
            raise ValueError(f'PackedCloud data too short: {raw.size} < {expected}')
        rows = raw[:expected].reshape(int(cloud.height), row_step)[:, :int(cloud.width) * point_step]
        rows = rows.reshape(count, point_step)
    else:
        expected = count * point_step
        if raw.size < expected:
            raise ValueError(f'PackedCloud data too short: {raw.size} < {expected}')
        rows = raw[:expected].reshape(count, point_step)
    coords = []
    for axis in 'xyz':
        field = fields[axis]
        dtype = np.dtype(endian + _FLOAT_FIELD_DTYPES[int(field.datatype)])
        offset = int(field.offset)
        col = np.ascontiguousarray(rows[:, offset:offset + dtype.itemsize]).view(dtype)[:, 0]
        coords.append(col.astype(np.float64, copy=False))
    points = np.column_stack(coords)
    finite = np.isfinite(points).all(axis=1)
    return points if finite.all() else points[finite]


def _normalize_extrinsic(value: Any, source: str) -> list[float]:
    arr = np.asarray(value, dtype=np.float64).reshape(-1)
    if arr.size != 7 or not np.isfinite(arr).all() or np.linalg.norm(arr[:4]) < 1e-6:
        raise ValueError(
            f'{source}: extrinsic_lidar2base_quat_xyzw_xyz must be 7 finite values '
            '[qx, qy, qz, qw, x, y, z] with non-zero quaternion')
    return [float(v) for v in arr]


def _is_non_identity_extrinsic(extrinsic: list[float] | None) -> bool:
    if extrinsic is None:
        return False
    q = np.asarray(extrinsic[:4], dtype=np.float64)
    q = q / np.linalg.norm(q)
    t = np.asarray(extrinsic[4:], dtype=np.float64)
    return bool(np.linalg.norm(t) > 1e-6 or abs(q[3]) < 1.0 - 1e-6)


def _resolve_extrinsic(odometry_params: dict[str, Any] | None,
                       backend_params: dict[str, Any],
                       external_frontend: bool) -> list[float] | None:
    odom_raw = (odometry_params or {}).get('extrinsic_lidar2base_quat_xyzw_xyz')
    back_raw = backend_params.get('extrinsic_lidar2base_quat_xyzw_xyz')
    odom_ext = (_normalize_extrinsic(odom_raw, 'odometry_params')
                if odom_raw is not None else None)
    back_ext = (_normalize_extrinsic(back_raw, 'backend_params')
                if back_raw is not None else None)
    if odom_ext is not None and back_ext is not None:
        q_o = np.asarray(odom_ext[:4], dtype=np.float64)
        q_b = np.asarray(back_ext[:4], dtype=np.float64)
        q_o /= np.linalg.norm(q_o)
        q_b /= np.linalg.norm(q_b)
        rot_diff = min(np.linalg.norm(q_o - q_b), np.linalg.norm(q_o + q_b))
        trans_diff = np.linalg.norm(np.asarray(odom_ext[4:]) - np.asarray(back_ext[4:]))
        if rot_diff > 1e-5 or trans_diff > 1e-5:
            raise ValueError(
                'extrinsic_lidar2base_quat_xyzw_xyz mismatch between odometry_params and '
                f'backend_params (rot_diff={rot_diff:.3e}, trans_diff={trans_diff:.3e})')
        return odom_ext
    resolved = odom_ext if odom_ext is not None else back_ext
    if external_frontend and resolved is None:
        raise ValueError(
            'external frontend mode requires explicit extrinsic_lidar2base_quat_xyzw_xyz '
            'in backend_params or odometry_params/frontend_manifest')
    return resolved


class Session:
    """One live mapping session.

    ``odometry_params``: the RKO-LIO node's parameters; ``backend_params``: graph_based_slam's (as
    for :func:`lidarslam.mapping.run`). ``on_pose(pose)`` gets every scan's live pose as a dict:
    ``stamp_sec``, ``odometry`` and ``map`` (``[x, y, z, qx, qy, qz, qw]``), ``new_submap``,
    ``submaps``, ``corrections_applied``. The backend writes its files to ``out_dir`` at
    :meth:`finish`; with ``store`` (a :class:`lidarslam.store.Store` or its path, created when
    missing) the session is also added to that map store. ``initial_pose`` places the new
    odometry frame in an existing store as position and quaternion. After startup registration
    is accepted, subsequent callbacks also carry ``store_pose`` and ``store_frame``.
    ``track_store`` enables experimental inter-session factors after startup and stores the
    resulting absolute submap poses with the session.
    ``track_shared_surfaces`` enables tracking and uses geometry seen in multiple stored
    sessions when a shared registration target can be built.
    ``detect_changes`` accumulates removal evidence from anchored keyframe scans; with
    ``correct_tilt`` or ``height_profile`` they are traced before the commit, where the
    corrected session places them.
    ``filter_new_points`` also masks new voxels without repeated scan support in exports.
    ``refine_visibility`` also counts free space before the first hit for new submaps.
    ``max_height_drift`` (metres; None or 0 turns it off) keeps an anchored session out of the
    store when its submaps disagree in height with the stored sessions where the paths overlap
    (:mod:`lidarslam.height_check`); its outputs stay in ``out_dir`` and the summary says why.
    ``correct_tilt`` first corrects an anchored session's store transform by the roll, pitch and
    height that best fit its submaps to the stored sessions' where the paths overlap
    (:func:`lidarslam.height_check.correct`; not with store tracking, whose submap poses are
    stored as tracked).
    ``height_profile`` then also lowers each submap by a height offset fitted along the session
    (:func:`lidarslam.height_check.profile`), for drift that grows inside it.
    ``start_near_first_submap`` searches for a verified startup pose within 5 m of the first
    stored submap, when the operator knows that the recording starts in that area.
    ``relocalize_anywhere`` searches every stored keyframe for as long as the session runs
    and anchors once two keyframes agree on the session's place in the store.
    ``background_search`` runs those searches, and the backend's loop search and graph
    optimizations, on worker threads, so a slow search does not stall tracking; the anchor and the
    live corrections then depend on wall-clock timing (a replay with it is not deterministic,
    though the backend's loop edges and final outputs are unchanged). :func:`replay` turns it on
    with ``realtime``.
    """

    def __init__(self, odometry_params: dict[str, Any] | None, backend_params: dict[str, Any],
                 out_dir: str | Path, on_pose: Callable[[LivePose], None] | None = None,
                 log: Callable[[str, str], None] | None = None,
                 store: Store | str | Path | None = None,
                 initial_pose: list[float] | None = None,
                 track_store: bool = False, track_shared_surfaces: bool = False,
                 detect_changes: bool = False, filter_new_points: bool = False,
                 start_near_first_submap: bool = False, refine_visibility: bool = False,
                 relocalize_anywhere: bool = False, background_search: bool = False,
                 max_height_drift: float | None = MAX_HEIGHT_DRIFT_M,
                 correct_tilt: bool = True, height_profile: bool = True,
                 external_frontend: bool = False,
                 frontend_metadata: dict[str, Any] | None = None):
        filter_new_points = filter_new_points or refine_visibility
        detect_changes = detect_changes or filter_new_points
        if sum([initial_pose is not None, start_near_first_submap, relocalize_anywhere]) > 1:
            raise ValueError('choose one of initial_pose, start_near_first_submap and '
                             'relocalize_anywhere')
        localize = initial_pose is not None or start_near_first_submap or relocalize_anywhere
        if (track_store or track_shared_surfaces) and not localize:
            raise ValueError('store tracking requires a startup pose or launch-area search')
        self.out = Path(out_dir)
        self._store = (store if isinstance(store, Store) or store is None
                       else Store.open_or_create(store))
        if detect_changes and (self._store is None or (self._store.sessions and not localize)):
            raise ValueError('detect_changes requires a store and startup localization for updates')
        self._log = log
        self._external_frontend = bool(external_frontend)
        self._frontend_metadata = dict(frontend_metadata or {})
        self.out.mkdir(parents=True, exist_ok=True)
        odometry_params = dict(odometry_params or {})
        backend_params = dict(backend_params)
        extrinsic = _resolve_extrinsic(odometry_params, backend_params, self._external_frontend)
        if extrinsic is not None:
            backend_params['extrinsic_lidar2base_quat_xyzw_xyz'] = list(extrinsic)
            odometry_params.setdefault('extrinsic_lidar2base_quat_xyzw_xyz', list(extrinsic))
        if self._external_frontend:
            odometry_params.setdefault(
                'frontend', str(self._frontend_metadata.get('frontend', 'external')))
        self._extrinsic = extrinsic
        self._odometry_params = dict(odometry_params)
        if not self._external_frontend:
            odometry_params['publish_deskewed_scan'] = True
        self._startup = None
        self._windows = None
        self._changes = None
        self._change_rows = None
        if self._store is not None and hasattr(_core, 'StoreRelocalizer'):
            from lidarslam.relocalization import KeyframeWindows
            lidar_pose = (list(extrinsic[4:]) + list(extrinsic[:4]) if extrinsic is not None
                          else [0., 0., 0., 0., 0., 0., 1.])
            self._windows = KeyframeWindows(lidar_pose, self.out)
        if localize:
            if self._store is None or not self._store.sessions:
                raise ValueError('startup localization requires a store with a committed session')
            from lidarslam.relocalization import StartupRelocalization
            aligned = self._store._aligned_sessions()
            self._startup = StartupRelocalization(aligned, initial_pose,
                                                   track=track_store or track_shared_surfaces,
                                                   shared_surfaces=track_shared_surfaces,
                                                   anywhere=relocalize_anywhere,
                                                   background=background_search)
            if detect_changes:
                from lidarslam.map_changes import MapChanges
                self._changes = MapChanges([path for path, _ in aligned],
                                           self._startup.matcher.session_poses(),
                                           self._windows.extrinsic, filter_new_points,
                                           refine_visibility)
        self._track_shared_surfaces = track_shared_surfaces
        self._max_height_drift = max_height_drift
        self._correct_tilt = correct_tilt and not (track_store or track_shared_surfaces)
        self._height_profile = height_profile and not (track_store or track_shared_surfaces)
        if self._changes is not None:
            # The change evidence is traced where the session is committed, after the corrections.
            self._changes.defer = self._correct_tilt or self._height_profile
        backend_params.setdefault('offline_map_bundle', True)
        backend_params.setdefault('bag_path', str(self.out / 'live'))
        backend_params['output_dir'] = str(self.out)
        backend_params['causal_trajectory_output'] = True
        # The store keeps these parameters for later replays; the worker thread is a property of
        # this live run only.
        self._backend_params = backend_params
        if background_search:
            backend_params = {**backend_params, 'background_loop_search': True}

        self._base_frame = str(odometry_params.get('base_frame', ''))
        self._odom_frame = str(odometry_params.get('odom_frame') or 'odom')
        self._lidar_frame = str(odometry_params.get('lidar_frame') or '')
        self._driver = None if self._external_frontend else make_driver(odometry_params)
        self._external_odometry: list[tuple[int, list[float]]] = []
        self._pipeline = _core.BackendPipeline(backend_params, log)
        if not self._pipeline.configure():
            raise RuntimeError('the backend could not be configured (see its log)')
        self._on_pose = on_pose
        self._pipeline.set_live_pose_listener(self._pose)
        if self._store is not None:
            self._pipeline.keep_session_map(True)
        self._pipeline.begin()
        self.poses: list[LivePose] = []
        self.imu_messages = int(
            self._frontend_metadata.get('counts', {}).get('raw_imu_messages', 0)
            if self._external_frontend else 0)
        self.lidar_messages = 0
        self._finished = False

    @property
    def lidar_topic(self) -> str:
        if self._driver is None:
            return self._pipeline.cloud_topic
        return self._driver.lidar_topic

    @property
    def imu_topic(self) -> str:
        if self._driver is None:
            raise RuntimeError('external frontend session has no raw imu_topic')
        return self._driver.imu_topic

    @property
    def cloud_topic(self) -> str:
        return self._pipeline.cloud_topic

    @property
    def odometry_topic(self) -> str:
        return self._pipeline.odometry_topic

    @property
    def uses_gnss(self) -> bool:
        return self._pipeline.uses_gnss

    @property
    def gnss_topic(self) -> str:
        return self._pipeline.gnss_topic

    def decide_exploration(self, x: float, y: float) -> dict[str, Any]:
        """Return the explorer's next goal for a robot at (x, y) in the odometry frame.

        Needs the backend parameters ``pose_uncertainty_timeline`` and
        ``active_exploration_timeline`` (and no background search). The dict has ``status``
        (``goal``, ``exploration_done``, ``no_reachable_goal``, ``disabled``, ``no_submaps``),
        ``kind``, ``goal``, ``path`` (odometry frame), ``path_length``, ``revisit_mode``,
        ``newest_sigma`` and counts.
        """
        return self._pipeline.decide_exploration(x, y)

    def reject_exploration_goal(self, x: float, y: float) -> None:
        """Tell the explorer that the robot could not reach this goal (odometry frame)."""
        self._pipeline.reject_exploration_goal(x, y)

    def exploration_grid(self) -> dict[str, Any]:
        """Return the explorer's coverage grid (see ``decide_exploration``).

        ``cells`` holds bytes, 0 unknown / 1 free / 2 occupied, row by row (y outer) from cell
        (``x0``, ``y0``); a cell's integer coordinates are floor(world / ``resolution``).
        """
        return self._pipeline.exploration_grid()

    def _pose(self, pose: LivePose) -> None:
        if self._startup is not None:
            if self._startup.transform is not None:
                pose['store_pose'] = self._startup.store_pose(pose['map'])
                pose['store_frame'] = self._store.frame
        if pose['new_submap']:
            if self._windows is not None:
                self._windows.add_keyframe(pose)
            if self._startup is not None:
                self._startup.add_keyframe(pose)
        self.poses.append(pose)
        if self._on_pose is not None:
            self._on_pose(pose)

    def _consume_pair(self, cloud: Any, odom: Any, scan_xyz: np.ndarray,
                      time_ns: int, pose_7: list[float]) -> None:
        if self._windows is not None:
            self._windows.add_scan({
                'deskewed_scan': scan_xyz,
                'pose': pose_7,
                'time_ns': time_ns,
            })
        previous_count = len(self.poses)
        # Feed cloud then odometry so processPair() fires immediately and appends the live pose.
        self._pipeline.add_cloud(cloud)
        self._pipeline.add_odometry(odom)
        if self._windows is not None:
            stamp = time_ns * 1e-9
            for window in self._windows.advance(stamp):
                if self._startup is not None:
                    self._startup.observe(stamp, *window)
        if self._changes is not None:
            pose = self.poses[-1] if len(self.poses) > previous_count else None
            self._changes.observe(pose, scan_xyz, self._startup)

    def _forward(self) -> None:
        for output in self._driver.take_outputs():
            lidar_frame = self._lidar_frame.lstrip('/')
            cloud = deskewed_cloud(output, lidar_frame)
            odom = odometry_message(output, self._odom_frame, self._base_frame)
            self._consume_pair(cloud, odom, output['deskewed_scan'],
                               int(output['time_ns']), list(output['pose']))

    def add_frontend_pair(self, cloud: Any, odom: Any) -> None:
        """Consume one timestamp-paired (PackedCloud in LiDAR frame, Odometry in odom->base)."""
        if not self._external_frontend:
            raise RuntimeError('add_frontend_pair requires external_frontend=True')
        cloud_ns = _stamp_ns(cloud.header)
        odom_ns = _stamp_ns(odom.header)
        if cloud_ns != odom_ns:
            raise ValueError(
                f'frontend pair timestamp mismatch: cloud={cloud_ns} ns vs odom={odom_ns} ns')
        cloud_frame = str(cloud.header.frame_id).lstrip('/')
        child_frame = str(odom.child_frame_id).lstrip('/')
        if _is_non_identity_extrinsic(self._extrinsic):
            if not cloud_frame:
                raise ValueError(
                    'external frontend cloud frame_id must be non-empty when extrinsic is non-identity')
            if cloud_frame == child_frame:
                raise ValueError(
                    f'external frontend cloud frame_id ({cloud_frame!r}) equals odometry '
                    f'child_frame_id ({child_frame!r}) with non-identity extrinsic; backend '
                    'would skip extrinsic while relocalization/map_changes would apply it')
        if self._startup is not None:
            self._startup.receive(cloud.header)
        if not self._lidar_frame and cloud_frame:
            self._lidar_frame = cloud_frame
        scan_xyz = _packed_cloud_xyz(cloud)
        pose_7 = [float(v) for v in (*odom.position, *odom.orientation)]
        self._external_odometry.append((cloud_ns, pose_7))
        self.lidar_messages += 1
        self._consume_pair(cloud, odom, scan_xyz, cloud_ns, pose_7)

    def add_imu(self, imu: Any) -> None:
        """An IMU message (``lidarslam._core.Imu``, as :class:`lidarslam.io.SensorLog` reads)."""
        if self._driver is None:
            raise RuntimeError('add_imu is only used with the built-in RKO-LIO driver')
        if self._startup is not None:
            self._startup.receive(imu.header)
        self._driver.add_imu(imu)
        self.imu_messages += 1
        self._forward()

    def add_lidar(self, cloud: Any) -> None:
        """A LiDAR scan (``lidarslam._core.PackedCloud`` with per-point time)."""
        if self._driver is None:
            raise RuntimeError('add_lidar is only used with the built-in RKO-LIO driver')
        if self._startup is not None:
            self._startup.receive(cloud.header)
        if not self._lidar_frame:
            self._lidar_frame = cloud.header.frame_id
        self._driver.add_lidar(cloud)
        self.lidar_messages += 1
        self._forward()

    def add_gnss_fix(self, fix: Any) -> None:
        """A NavSatFix of the backend's ``gnss_topic`` (used with ``use_gnss``)."""
        self._pipeline.add_gnss_fix(fix)

    def _write_store_session(self, directory: str) -> int:
        count = self._pipeline.write_session_map(directory)
        if self._windows is not None:
            self._windows.write(directory)
        if self._startup is not None and self._startup.track:
            self._startup.write(directory, count)
        if self._change_rows is not None:
            self._changes.write(directory, self._change_rows)
        return count

    def changes(self) -> dict[str, Any]:
        """Return the current evidence for the committed reference sessions."""
        if self._changes is None:
            return {'references': [], 'rows': []}
        return {'references': list(self._changes.references), 'rows': self._changes.rows()}

    def finish(self) -> dict[str, Any]:
        """Runs the backend's remaining stages and writes its files; returns a summary."""
        if self._finished:
            raise RuntimeError('the session is already finished')
        self._finished = True
        if self._startup is not None:
            self._startup.close()
        if self._driver is not None:
            self._driver.write_tum(str(self.out / 'odometry_tum.txt'))
            dropped_trailing = self._driver.pending_lidar_frames
        else:
            with (self.out / 'odometry_tum.txt').open('w', encoding='utf-8') as handle:
                for time_ns, pose_7 in self._external_odometry:
                    handle.write(' '.join(f'{v:.9f}' for v in (time_ns * 1e-9, *pose_7)) + '\n')
            dropped_trailing = int(
                self._frontend_metadata.get('counts', {}).get('dropped_trailing_frames', 0))
        if not self._pipeline.finish():
            raise RuntimeError('the backend failed (see its log)')
        if self._windows is not None:
            for _ in self._windows.advance(float('inf')):
                pass
        summary = {
            'output_dir': str(self.out),
            'live_poses': len(self.poses),
            'imu_messages': self.imu_messages,
            'lidar_messages': self.lidar_messages,
            'dropped_trailing_frames': dropped_trailing,
        }
        if self._external_frontend:
            summary['frontend'] = str(self._frontend_metadata.get('frontend', 'external'))
            counts = self._frontend_metadata.get('counts', {})
            for key in ('raw_lidar_messages', 'kf_init_frames_consumed',
                        'map_init_frames_consumed', 'dropped_out_of_order_frames',
                        'dropped_unbracketed_frames'):
                if key in counts:
                    summary[key] = int(counts[key])
        if self._store is not None:
            info = {'live_poses': len(self.poses), 'lidar_messages': self.lidar_messages,
                    'first_stamp_sec': self.poses[0]['stamp_sec'] if self.poses else None,
                    'last_stamp_sec': self.poses[-1]['stamp_sec'] if self.poses else None}
            if self._external_frontend:
                info['frontend'] = summary['frontend']
                if self._frontend_metadata.get('raw_bag_path'):
                    info['raw_bag_path'] = str(self._frontend_metadata['raw_bag_path'])
            if self._startup is not None:
                summary['store_start_stamp_sec'] = self._startup.first_stamp
                summary['store_anchor_stamp_sec'] = self._startup.anchor_stamp
                if self._startup.track:
                    summary['store_tracking_observations'] = self._startup.tracking_observations
                if self._track_shared_surfaces:
                    shared_count = self._startup.shared_observations
                    info['shared_surface_observations'] = shared_count
                    summary['store_shared_surface_observations'] = shared_count
                if self._startup.transform is not None:
                    info['store_from_session'] = self._startup.transform.tolist()
                    summary['store_from_session'] = info['store_from_session']
                    if self._changes is not None:
                        info['map_change_evidence'] = True
                        if self._changes.refined_visibility:
                            info['map_change_refined_visibility'] = True
                        if not self._changes.defer:
                            self._change_rows = self._changes.rows()
                            summary['store_removed_voxels'] = int(
                                (self._change_rows[:, 8] == 2).sum())
            before_commit = None
            if ((self._correct_tilt or self._height_profile or self._max_height_drift) and
                    info.get('store_from_session') is not None):
                aligned = self._store._aligned_sessions()

                def before_commit(directory: str) -> dict[str, Any] | None:
                    from lidarslam.height_check import check, correct, profile, submap_poses
                    updates = None
                    deferred = self._changes is not None and self._changes.defer
                    if deferred:
                        anchored = submap_poses([directory], [info['store_from_session']])[0]
                    if self._correct_tilt:
                        result = correct(aligned, directory, info['store_from_session'])
                        summary['store_tilt_correction'] = {
                            k: v for k, v in result.items() if k != 'store_from_session'}
                        if result['corrected']:
                            updates = {'store_from_session': result['store_from_session'],
                                       'store_from_session_uncorrected':
                                           info['store_from_session'],
                                       'store_tilt_correction':
                                           summary['store_tilt_correction']}
                            summary['store_from_session'] = result['store_from_session']
                    transform = (updates or info)['store_from_session']
                    if self._height_profile:
                        result = profile(aligned, directory, transform)
                        summary['store_height_profile'] = result
                        if result['corrected']:
                            updates = {**(updates or {}), 'store_height_profile': result}
                    if self._max_height_drift:
                        result = check(aligned, directory, transform, self._max_height_drift)
                        summary['store_height_check'] = result
                        if result['refused']:
                            raise SessionRefused(
                                f"{result['p95_abs_dz_m']} m height difference (95th percentile "
                                f"over {result['compared_submaps']} submaps) to the stored "
                                f"sessions, above {self._max_height_drift} m")
                    if deferred:
                        corrections = None
                        if updates:
                            placed = submap_poses([directory], [transform])[0]
                            corrections = placed @ np.linalg.inv(anchored)
                        self._changes.trace(corrections)
                        self._change_rows = self._changes.rows()
                        self._changes.write(directory, self._change_rows)
                        summary['store_removed_voxels'] = int(
                            (self._change_rows[:, 8] == 2).sum())
                    return updates
            summary['store'] = str(self._store.path)
            try:
                entry = self._store.add_session(self._write_store_session,
                                                self._odometry_params, self._backend_params, info,
                                                export=False, log=self._log,
                                                before_commit=before_commit)
            except SessionRefused as refused:
                summary['store_refused'] = str(refused)
                if self._log is not None:
                    self._log('WARN', f'store: session not added: {refused}')
                return summary
            summary['store_session'] = entry['id']
            if self._changes is not None and self._changes.suppressed_new_voxels is not None:
                summary['store_suppressed_new_voxels'] = self._changes.suppressed_new_voxels
            # The export reads every stored session again: release what this session holds of
            # the store first (the relocalizer's keyframes, the change evidence, the backend).
            if self._startup is not None:
                self._startup.release()
            self._changes = self._change_rows = self._windows = self._pipeline = None
            gc.collect()
            _core.release_free_memory()
            self._store.export_if_aligned(log=self._log)
        return summary


def replay(log_path: str | Path, odometry_params: dict[str, Any],
           backend_params: dict[str, Any], out_dir: str | Path, realtime: bool = False,
           speed: float = 1.0, log: Callable[[str, str], None] | None = None,
           store: Store | str | Path | None = None,
           initial_pose: list[float] | None = None,
           track_store: bool = False, track_shared_surfaces: bool = False,
           detect_changes: bool = False, filter_new_points: bool = False,
           start_near_first_submap: bool = False, refine_visibility: bool = False,
           relocalize_anywhere: bool = False,
           max_height_drift: float | None = MAX_HEIGHT_DRIFT_M,
           correct_tilt: bool = True, height_profile: bool = True) -> dict[str, Any]:
    """Plays a sensor log into a :class:`Session` and writes its live trajectory and timing.

    With ``realtime`` each message is handed over no earlier than its log time after the first
    message, divided by ``speed``. Writes ``trajectory_live.tum`` (the live poses) and
    ``live_timing.json``. With ``realtime`` it records each pose's ``lag``: the wall time from
    the moment the pose's data time (the scan's end) was reached in the playback to the moment
    the pose was available; a live system keeps up when the lag stays small and does not grow.
    Store and tracking options are as for :class:`Session`. Once anchored,
    writes ``trajectory_store.tum`` for the poses available in the store frame after that decision.
    Processing time includes reading and dispatching sensor records and excludes playback sleep.
    Peak RSS is measured for the entire process on Linux and macOS.
    """
    out = Path(out_dir)
    lags: list[float] = []
    clock = {'wall_start': time.monotonic(), 'log_start_sec': None}
    anchor_wall_sec = None
    active_seconds = 0.0

    def on_pose(pose: LivePose) -> None:
        if realtime and clock['log_start_sec'] is not None:
            reached = clock['wall_start'] + (pose['stamp_sec'] - clock['log_start_sec']) / speed
            lags.append(time.monotonic() - reached)

    session = Session(odometry_params, backend_params, out, on_pose=on_pose, log=log,
                      store=store, initial_pose=initial_pose, track_store=track_store,
                      track_shared_surfaces=track_shared_surfaces, detect_changes=detect_changes,
                      filter_new_points=filter_new_points,
                      start_near_first_submap=start_near_first_submap,
                      relocalize_anywhere=relocalize_anywhere,
                      background_search=realtime,
                      refine_visibility=refine_visibility,
                      max_height_drift=max_height_drift, correct_tilt=correct_tilt,
                      height_profile=height_profile)
    topics = [session.lidar_topic, session.imu_topic]
    with SensorLog(log_path) as sensor_log:
        types = {t.name: t.msgtype for t in sensor_log.topics()}
        for topic, expected in ((session.lidar_topic, POINT_CLOUD2), (session.imu_topic, IMU)):
            if types.get(topic) != expected:
                raise KeyError(f'{topic}: not a {expected} topic of {log_path}')
        gnss = session.uses_gnss and types.get(session.gnss_topic) == NAV_SAT_FIX
        if gnss:
            topics.append(session.gnss_topic)
        log_start = None
        clock['wall_start'] = time.monotonic()
        dispatched = clock['wall_start']
        for record in sensor_log.records(topics):
            active_seconds += time.monotonic() - dispatched
            if log_start is None:
                log_start = record.log_time_ns
                clock['log_start_sec'] = log_start * 1e-9
            if realtime:
                due = clock['wall_start'] + (record.log_time_ns - log_start) * 1e-9 / speed
                delay = due - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
            dispatch_start = time.monotonic()
            if record.topic == session.imu_topic:
                session.add_imu(record.message)
            elif record.topic == session.lidar_topic:
                session.add_lidar(record.message)
            else:
                session.add_gnss_fix(record.message)
            if (session._startup is not None and anchor_wall_sec is None and
                    session._startup.anchor_stamp is not None):
                anchor_wall_sec = time.monotonic() - clock['wall_start']
            dispatched = time.monotonic()
            active_seconds += dispatched - dispatch_start
    data_sec = 0.0
    if session.poses:
        data_sec = session.poses[-1]['stamp_sec'] - session.poses[0]['stamp_sec']
    wall_sec = time.monotonic() - clock['wall_start']
    summary = session.finish()
    if session._startup is not None:
        summary['store_anchor_wall_sec'] = anchor_wall_sec
    finish_sec = time.monotonic() - clock['wall_start'] - wall_sec

    with (out / 'trajectory_live.tum').open('w', encoding='utf-8') as handle:
        for pose in session.poses:
            handle.write(' '.join(f'{v:.9f}' for v in (pose['stamp_sec'], *pose['map'])) + '\n')
    if session._startup is not None:
        store_poses = [pose for pose in session.poses if 'store_pose' in pose]
        path = out / 'trajectory_store.tum'
        if store_poses:
            with path.open('w', encoding='utf-8') as handle:
                for pose in store_poses:
                    handle.write(' '.join(f'{v:.9f}' for v in
                                          (pose['stamp_sec'], *pose['store_pose'])) + '\n')
        else:
            path.unlink(missing_ok=True)
    lags.sort()

    def percentile(values: list[float], q: float) -> float:
        return values[min(len(values) - 1, int(q * len(values)))] if values else 0.0

    peak_rss_mib = None
    if sys.platform in ('linux', 'darwin'):
        import resource
        rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        peak_rss_mib = rss / (1024 ** (2 if sys.platform == 'darwin' else 1))
    stats = {
        'realtime': realtime, 'speed': speed, 'live_poses': len(session.poses),
        'data_seconds': round(data_sec, 3), 'stream_wall_seconds': round(wall_sec, 3),
        'finish_wall_seconds': round(finish_sec, 3),
        'processing_wall_seconds': round(active_seconds, 3),
        'mean_processing_seconds_per_scan': (
            active_seconds / session.lidar_messages if session.lidar_messages else None),
        'process_peak_rss_mib': peak_rss_mib,
        'lag_seconds': ({'p50': percentile(lags, 0.5), 'p95': percentile(lags, 0.95),
                         'max': lags[-1] if lags else 0.0} if realtime else None),
    }
    (out / 'live_timing.json').write_text(json.dumps(stats, indent=2) + '\n', encoding='utf-8')
    summary.update(stats)
    return summary


def replay_frontend_input(
        log_path: str | Path, backend_params: dict[str, Any], out_dir: str | Path,
        odometry_params: dict[str, Any] | None = None,
        frontend_metadata: dict[str, Any] | None = None,
        cloud_topic: str | None = None, odom_topic: str | None = None,
        strict_pairing: bool = True, realtime: bool = False, speed: float = 1.0,
        log: Callable[[str, str], None] | None = None,
        store: Store | str | Path | None = None,
        initial_pose: list[float] | None = None,
        track_store: bool = False, track_shared_surfaces: bool = False,
        detect_changes: bool = False, filter_new_points: bool = False,
        start_near_first_submap: bool = False, refine_visibility: bool = False,
        relocalize_anywhere: bool = False,
        max_height_drift: float | None = MAX_HEIGHT_DRIFT_M,
        correct_tilt: bool = True, height_profile: bool = True) -> dict[str, Any]:
    """Play a pre-paired backend-input log (PointCloud2 + Odometry) into a live :class:`Session`.

    Reads ``cloud_topic`` and ``odom_topic`` (and optional GNSS) with :class:`SensorLog`, pairs
    them by exact nanosecond ``header.stamp`` regardless of arrival order, and feeds each pair
    through :meth:`Session.add_frontend_pair`, preserving the full backend, relocalization,
    height-check, map-change and Store commit pipeline without running RKO-LIO.
    """
    out = Path(out_dir)
    lags: list[float] = []
    clock = {'wall_start': time.monotonic(), 'log_start_sec': None}
    anchor_wall_sec = None
    active_seconds = 0.0

    def on_pose(pose: LivePose) -> None:
        if realtime and clock['log_start_sec'] is not None:
            reached = clock['wall_start'] + (pose['stamp_sec'] - clock['log_start_sec']) / speed
            lags.append(time.monotonic() - reached)

    meta = dict(frontend_metadata or {})
    if not meta:
        candidate = Path(log_path) / 'frontend_manifest.json'
        if candidate.is_file():
            meta = json.loads(candidate.read_text(encoding='utf-8'))

    odom_params = dict(odometry_params or {})
    if ('extrinsic_lidar2base_quat_xyzw_xyz' not in odom_params and
            'extrinsic_lidar2base_quat_xyzw_xyz' not in backend_params and
            'extrinsic_lidar2base_quat_xyzw_xyz' in meta):
        odom_params['extrinsic_lidar2base_quat_xyzw_xyz'] = list(
            meta['extrinsic_lidar2base_quat_xyzw_xyz'])
    for key in ('odom_frame', 'body_frame', 'lidar_frame'):
        target_key = 'base_frame' if key == 'body_frame' else key
        if target_key not in odom_params and meta.get(key):
            odom_params[target_key] = str(meta[key])

    session = Session(odom_params, backend_params, out, on_pose=on_pose, log=log,
                      store=store, initial_pose=initial_pose, track_store=track_store,
                      track_shared_surfaces=track_shared_surfaces, detect_changes=detect_changes,
                      filter_new_points=filter_new_points,
                      start_near_first_submap=start_near_first_submap,
                      relocalize_anywhere=relocalize_anywhere,
                      background_search=realtime,
                      refine_visibility=refine_visibility,
                      max_height_drift=max_height_drift, correct_tilt=correct_tilt,
                      height_profile=height_profile,
                      external_frontend=True, frontend_metadata=meta)

    target_cloud_topic = cloud_topic or str(meta.get('output_cloud_topic') or session.cloud_topic)
    target_odom_topic = odom_topic or str(meta.get('output_odom_topic') or session.odometry_topic)
    topics = [target_cloud_topic, target_odom_topic]

    pending_clouds: dict[int, Any] = {}
    pending_odoms: dict[int, Any] = {}
    duplicate_clouds = 0
    duplicate_odoms = 0
    gnss_fixes = 0

    with SensorLog(log_path) as sensor_log:
        types = {t.name: t.msgtype for t in sensor_log.topics()}
        for topic, expected in ((target_cloud_topic, POINT_CLOUD2),
                                (target_odom_topic, ODOMETRY)):
            if types.get(topic) != expected:
                raise KeyError(f'{topic}: not a {expected} topic of {log_path}')
        if session.uses_gnss and types.get(session.gnss_topic) == NAV_SAT_FIX:
            topics.append(session.gnss_topic)
        log_start = None
        clock['wall_start'] = time.monotonic()
        dispatched = clock['wall_start']
        for record in sensor_log.records(topics):
            active_seconds += time.monotonic() - dispatched
            if log_start is None:
                log_start = record.log_time_ns
                clock['log_start_sec'] = log_start * 1e-9
            if realtime:
                due = clock['wall_start'] + (record.log_time_ns - log_start) * 1e-9 / speed
                delay = due - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
            dispatch_start = time.monotonic()
            if record.topic == target_cloud_topic:
                stamp = _stamp_ns(record.message.header)
                if stamp in pending_odoms:
                    odom = pending_odoms.pop(stamp)
                    session.add_frontend_pair(record.message, odom)
                else:
                    if stamp in pending_clouds:
                        duplicate_clouds += 1
                    pending_clouds[stamp] = record.message
            elif record.topic == target_odom_topic:
                stamp = _stamp_ns(record.message.header)
                if stamp in pending_clouds:
                    cloud = pending_clouds.pop(stamp)
                    session.add_frontend_pair(cloud, record.message)
                else:
                    if stamp in pending_odoms:
                        duplicate_odoms += 1
                    pending_odoms[stamp] = record.message
            else:
                session.add_gnss_fix(record.message)
                gnss_fixes += 1
            if (session._startup is not None and anchor_wall_sec is None and
                    session._startup.anchor_stamp is not None):
                anchor_wall_sec = time.monotonic() - clock['wall_start']
            dispatched = time.monotonic()
            active_seconds += dispatched - dispatch_start

    if strict_pairing and (pending_clouds or pending_odoms or duplicate_clouds or duplicate_odoms):
        raise ValueError(
            f'{log_path}: unpaired or duplicate frontend messages '
            f'(unpaired_clouds={len(pending_clouds)}, unpaired_odoms={len(pending_odoms)}, '
            f'duplicate_clouds={duplicate_clouds}, duplicate_odoms={duplicate_odoms})')

    data_sec = 0.0
    if session.poses:
        data_sec = session.poses[-1]['stamp_sec'] - session.poses[0]['stamp_sec']
    wall_sec = time.monotonic() - clock['wall_start']
    summary = session.finish()
    if session._startup is not None:
        summary['store_anchor_wall_sec'] = anchor_wall_sec
    finish_sec = time.monotonic() - clock['wall_start'] - wall_sec

    with (out / 'trajectory_live.tum').open('w', encoding='utf-8') as handle:
        for pose in session.poses:
            handle.write(' '.join(f'{v:.9f}' for v in (pose['stamp_sec'], *pose['map'])) + '\n')
    if session._startup is not None:
        store_poses = [pose for pose in session.poses if 'store_pose' in pose]
        path = out / 'trajectory_store.tum'
        if store_poses:
            with path.open('w', encoding='utf-8') as handle:
                for pose in store_poses:
                    handle.write(' '.join(f'{v:.9f}' for v in
                                          (pose['stamp_sec'], *pose['store_pose'])) + '\n')
        else:
            path.unlink(missing_ok=True)
    lags.sort()

    def percentile(values: list[float], q: float) -> float:
        return values[min(len(values) - 1, int(q * len(values)))] if values else 0.0

    peak_rss_mib = None
    if sys.platform in ('linux', 'darwin'):
        import resource
        rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        peak_rss_mib = rss / (1024 ** (2 if sys.platform == 'darwin' else 1))
    stats = {
        'realtime': realtime, 'speed': speed, 'live_poses': len(session.poses),
        'data_seconds': round(data_sec, 3), 'stream_wall_seconds': round(wall_sec, 3),
        'finish_wall_seconds': round(finish_sec, 3),
        'processing_wall_seconds': round(active_seconds, 3),
        'mean_processing_seconds_per_scan': (
            active_seconds / session.lidar_messages if session.lidar_messages else None),
        'process_peak_rss_mib': peak_rss_mib,
        'unpaired_clouds': len(pending_clouds),
        'unpaired_odoms': len(pending_odoms),
        'gnss_fixes': gnss_fixes,
        'lag_seconds': ({'p50': percentile(lags, 0.5), 'p95': percentile(lags, 0.95),
                         'max': lags[-1] if lags else 0.0} if realtime else None),
    }
    (out / 'live_timing.json').write_text(json.dumps(stats, indent=2) + '\n', encoding='utf-8')
    summary.update(stats)
    return summary
