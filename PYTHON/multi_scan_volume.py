# -*- coding: 'unicode' -*-
# Multi-scan acquisition, registration, and volume estimation for KEYENCE LJ-S.

import copy
import ctypes
import json
import os
import queue
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
from dataclasses import dataclass
from tkinter import filedialog, messagebox, scrolledtext, ttk

import LJSwrap
import numpy as np

try:
    import open3d as o3d
except ImportError as exc:
    raise SystemExit(
        "Open3D is required. Install it in this environment with: "
        "pip install open3d") from exc


TRG_READY = 0x0020

# Sensor settings. Change these to match your controller.
DEVICE_ID = 0
IP_ADDRESS = (192, 168, 0, 1)
COMMAND_PORT = 24691
HIGH_SPEED_PORT = 24692
INTERPOLATE_YLINE = 1
TIMEOUT_SEC = 50
USE_EXTERNAL_TRIGGER = False
USE_IMAGE_FILTER = False

# Processing defaults. Tune these for your part size and scanner resolution.
DEFAULT_MAX_POINTS_PER_SCAN = 10000000
DEFAULT_REGISTRATION_VOXEL_MM = 0.20
DEFAULT_MERGE_VOXEL_MM = 0.05
DEFAULT_VOLUME_VOXEL_MM = 0.10
DEFAULT_POISSON_DEPTH = 9
DEFAULT_VOXEL_FILL_DILATION = 1
MAX_VOXEL_VOLUME_GRID_CELLS = 12000000


@dataclass
class HeightImageInfo:
    xsize: int
    ysize: int
    luminance_output: int
    n_x_start: int
    n_y_start: int
    pitch_x: int
    pitch_y: int
    pitch_z: int


@dataclass
class ScanResult:
    index: int
    point_cloud: o3d.geometry.PointCloud
    info: HeightImageInfo
    source_points: int
    rendered_points: int
    processing_timeout: bool


@dataclass
class RegistrationStep:
    source_index: int
    fitness: float
    inlier_rmse: float
    transformation: np.ndarray
    method: str = "automatic"


@dataclass
class VoxelVolumeResult:
    volume_mm3: float
    method: str
    voxel_size_mm: float
    dilation_steps: int
    raw_surface_voxels: int
    occupied_voxels: int
    filled_voxels: int
    grid_shape: tuple
    fill_iterations: int

    @property
    def volume_cm3(self):
        return self.volume_mm3 / 1000.0


@dataclass
class VolumeResult:
    volume_mm3: float
    method: str
    watertight: bool
    mesh: o3d.geometry.TriangleMesh
    voxel_result: object = None

    @property
    def volume_cm3(self):
        return self.volume_mm3 / 1000.0


@dataclass
class WorkspaceItem:
    item_id: int
    kind: str
    name: str
    geometry: object
    source: str = ""
    metadata: object = None


class LJSScanAcquirer:
    def __init__(self,
                 device_id=DEVICE_ID,
                 ip_address=IP_ADDRESS,
                 command_port=COMMAND_PORT,
                 high_speed_port=HIGH_SPEED_PORT,
                 interpolate_yline=INTERPOLATE_YLINE,
                 timeout_sec=TIMEOUT_SEC,
                 use_external_trigger=USE_EXTERNAL_TRIGGER,
                 use_image_filter=USE_IMAGE_FILTER):
        self.device_id = device_id
        self.ip_address = ip_address
        self.command_port = command_port
        self.high_speed_port = high_speed_port
        self.interpolate_yline = interpolate_yline
        self.timeout_sec = timeout_sec
        self.use_external_trigger = use_external_trigger
        self.use_image_filter = use_image_filter

        self.image_available = False
        self.acquisition_timeout = False
        self.processing_timeout = False
        self.close_complete = False
        self.height = None
        self.luminance = None
        self.ysize_acquired = 0
        self._callback_ref = LJSwrap.LJS8IF_CALLBACK_SIMPLE_ARRAY(
            self._callback_simple_array)

    def acquire(self, scan_index, max_points_per_scan):
        if self.interpolate_yline < 1 or self.interpolate_yline > 8:
            raise ValueError("INTERPOLATE_YLINE must be between 1 and 8.")

        ethernet_config = LJSwrap.LJS8IF_ETHERNET_CONFIG()
        for idx, value in enumerate(self.ip_address):
            ethernet_config.abyIpAddress[idx] = value
        ethernet_config.wPortNo = self.command_port

        library_initialized = False
        high_speed_initialized = False
        high_speed_started = False
        communication_open = False
        profinfo = LJSwrap.LJS8IF_HEIGHT_IMAGE_INFO()

        try:
            if 'LJS8IF_Initialize' in dir(LJSwrap):
                self._raise_if_error(
                    LJSwrap.LJS8IF_Initialize(),
                    'LJS8IF_Initialize')
                library_initialized = True

            self._raise_if_error(
                LJSwrap.LJS8IF_EthernetOpen(self.device_id, ethernet_config),
                'LJS8IF_EthernetOpen')
            communication_open = True

            self._raise_if_error(
                LJSwrap.LJS8IF_InitializeHighSpeedDataCommunicationSimpleArray(
                    self.device_id,
                    ethernet_config,
                    self.high_speed_port,
                    self._callback_ref,
                    0),
                'LJS8IF_InitializeHighSpeedDataCommunicationSimpleArray')
            high_speed_initialized = True

            req = LJSwrap.LJS8IF_HIGH_SPEED_PRE_START_REQ()
            req.bySendPosition = 2
            self._raise_if_error(
                LJSwrap.LJS8IF_PreStartHighSpeedDataCommunication(
                    self.device_id,
                    req,
                    self.use_image_filter,
                    profinfo),
                'LJS8IF_PreStartHighSpeedDataCommunication')

            self.image_available = False
            self.acquisition_timeout = False
            self.processing_timeout = False
            self.close_complete = False
            self.height = None
            self.luminance = None
            self.ysize_acquired = 0

            self._raise_if_error(
                LJSwrap.LJS8IF_StartHighSpeedDataCommunication(self.device_id),
                'LJS8IF_StartHighSpeedDataCommunication')
            high_speed_started = True

            wait_trigger_sec = 0.0
            if not self.use_external_trigger:
                wait_trigger_sec = self._wait_until_trigger_ready()
                self._raise_if_error(
                    LJSwrap.LJS8IF_Trigger(self.device_id),
                    'LJS8IF_Trigger')

            self._wait_until_image_available(wait_trigger_sec)
            if not self.image_available:
                raise TimeoutError("Image acquisition timed out.")

            info, height, luminance = self._prepare_acquired_arrays(profinfo)
            pcd, source_points, rendered_points = build_luminance_point_cloud(
                height,
                luminance,
                info,
                max_points=max_points_per_scan)

            return ScanResult(
                index=scan_index,
                point_cloud=pcd,
                info=info,
                source_points=source_points,
                rendered_points=rendered_points,
                processing_timeout=self.processing_timeout)

        finally:
            if high_speed_started:
                LJSwrap.LJS8IF_StopHighSpeedDataCommunication(self.device_id)
                self._wait_until_high_speed_close()
            if high_speed_initialized:
                LJSwrap.LJS8IF_FinalizeHighSpeedDataCommunication(
                    self.device_id)
            if communication_open:
                LJSwrap.LJS8IF_CommunicationClose(self.device_id)
            if library_initialized and 'LJS8IF_Finalize' in dir(LJSwrap):
                LJSwrap.LJS8IF_Finalize()

    @staticmethod
    def _raise_if_error(result, function_name):
        if result != 0:
            raise RuntimeError("%s failed: %s" % (function_name, hex(result)))

    def _wait_until_trigger_ready(self):
        status = ctypes.c_ushort()
        start_time = time.time()
        while True:
            LJSwrap.LJS8IF_GetAttentionStatus(self.device_id, status)
            if status.value & TRG_READY:
                return time.time() - start_time
            elapsed = time.time() - start_time
            if elapsed > self.timeout_sec:
                raise TimeoutError("Timed out waiting for trigger-ready status.")
            time.sleep(0.01)

    def _wait_until_image_available(self, wait_trigger_sec):
        start_time = time.time()
        remaining = max(0.1, self.timeout_sec - wait_trigger_sec)
        while True:
            if self.image_available:
                return
            if time.time() - start_time > remaining:
                self.acquisition_timeout = True
                return
            time.sleep(0.01)

    def _wait_until_high_speed_close(self):
        start_time = time.time()
        while True:
            if self.close_complete:
                return
            if time.time() - start_time > self.timeout_sec:
                return
            time.sleep(0.01)

    def _prepare_acquired_arrays(self, profinfo):
        if self.height is None:
            raise RuntimeError("No height data was acquired.")

        xsize = int(profinfo.wXPointNum)
        ysize = int(self.ysize_acquired or profinfo.wYLineNum)
        count = xsize * ysize
        height = self.height[:count].reshape(ysize, xsize)

        if self.luminance is None or len(self.luminance) < count:
            luminance = np.full((ysize, xsize), 192, dtype=np.uint8)
        else:
            luminance = self.luminance[:count].reshape(ysize, xsize)

        pitch_y = int(profinfo.dwPitchY)
        if self.interpolate_yline > 1:
            height = np.repeat(height, self.interpolate_yline, axis=0)
            luminance = np.repeat(luminance, self.interpolate_yline, axis=0)
            ysize *= self.interpolate_yline
            pitch_y = int(pitch_y / self.interpolate_yline)

        info = HeightImageInfo(
            xsize=xsize,
            ysize=ysize,
            luminance_output=int(profinfo.byLuminanceOutput),
            n_x_start=int(profinfo.nXStart),
            n_y_start=int(profinfo.nYStart),
            pitch_x=int(profinfo.dwPitchX),
            pitch_y=pitch_y,
            pitch_z=int(profinfo.dwPitchZ))
        return info, height.reshape(-1), luminance.reshape(-1)

    def _callback_simple_array(self,
                               p_header,
                               p_height,
                               p_lumi,
                               luminance_enable,
                               xpointnum,
                               profnum,
                               notify,
                               user):
        if notify in (0, 0x10000):
            if profnum != 0:
                if not self.image_available and not self.acquisition_timeout:
                    count = int(xpointnum * profnum)
                    self.processing_timeout = (
                        p_header.contents.byProcTimeout > 0)
                    self.height = np.ctypeslib.as_array(
                        p_height,
                        shape=(count,)).copy()
                    if luminance_enable == 1 and bool(p_lumi):
                        self.luminance = np.ctypeslib.as_array(
                            p_lumi,
                            shape=(count,)).copy()
                    else:
                        self.luminance = np.full(count, 192, dtype=np.uint8)
                    self.ysize_acquired = int(profnum)
                    self.image_available = True

        if notify == 1:
            self.close_complete = True
        return


def build_luminance_point_cloud(height_data, luminance_data, info, max_points):
    z_raw = np.asarray(height_data, dtype=np.uint16).reshape(
        info.ysize, info.xsize)
    lumi_raw = np.asarray(luminance_data, dtype=np.uint8).reshape(
        info.ysize, info.xsize)

    valid = z_raw != 0
    source_points = int(np.count_nonzero(valid))
    if source_points == 0:
        raise RuntimeError("The scan contains no valid height points.")

    if max_points and max_points > 0:
        sample_stride = max(1, int(np.ceil(np.sqrt(source_points / max_points))))
    else:
        sample_stride = 1

    if sample_stride > 1:
        z_raw = z_raw[::sample_stride, ::sample_stride]
        lumi_raw = lumi_raw[::sample_stride, ::sample_stride]
        valid = z_raw != 0

    x_index = np.arange(info.xsize, dtype=np.float32)[::sample_stride]
    y_index = np.arange(info.ysize, dtype=np.float32)[::sample_stride]
    x_mm = (info.n_x_start + info.pitch_x * x_index) / 100000.0
    y_mm = (info.n_y_start + info.pitch_y * y_index) / 100000.0

    y_pos, x_pos = np.nonzero(valid)
    z_points = ((z_raw[valid].astype(np.float32) - 32768.0)
                * info.pitch_z / 100000.0)

    points = np.empty((len(z_points), 3), dtype=np.float64)
    points[:, 0] = x_mm[x_pos]
    points[:, 1] = y_mm[y_pos]
    points[:, 2] = z_points

    luminance = lumi_raw[valid].astype(np.float64) / 255.0
    colors = np.empty((len(luminance), 3), dtype=np.float64)
    colors[:, 0] = luminance
    colors[:, 1] = luminance
    colors[:, 2] = luminance

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd.colors = o3d.utility.Vector3dVector(colors)
    return pcd, source_points, len(z_points)



def show_geometries_styled(geometries, window_name, point_size=1.0):
    """Display Open3D geometries with the same dark point-cloud style."""

    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name=window_name, width=1280, height=800)
    try:
        for geometry in geometries:
            vis.add_geometry(geometry)
        render_options = vis.get_render_option()
        render_options.background_color = np.asarray([0.0, 0.0, 0.0])
        render_options.point_size = point_size
        try:
            render_options.show_coordinate_frame = True
        except AttributeError:
            pass
        vis.run()
    finally:
        vis.destroy_window()


def validate_three_picked_points(pcd, picked_indices, label):
    if len(picked_indices) != 3:
        raise RuntimeError("Pick exactly 3 points on the %s cloud." % label)
    if len(set(picked_indices)) != 3:
        raise RuntimeError("The 3 %s points must be different points." % label)

    points = np.asarray(pcd.points)[list(picked_indices)]
    span = np.linalg.norm(points.max(axis=0) - points.min(axis=0))
    area2 = np.linalg.norm(np.cross(points[1] - points[0],
                                    points[2] - points[0]))
    if span <= 1e-9 or area2 < max(span * span * 1e-4, 1e-12):
        raise RuntimeError(
            "The 3 %s points are too close to a line. Pick a wider triangle."
            % label)


def run_pick_points_cli(input_path, output_path, window_name, left, top):
    pcd = o3d.io.read_point_cloud(input_path)
    if len(pcd.points) == 0:
        result = {"error": "Input point cloud has no points."}
        with open(output_path, "w", encoding="utf-8") as handle:
            json.dump(result, handle)
        return 1

    print("\n%s" % window_name)
    print("Rotate/pan/zoom normally.")
    print("Shift + left-click selects. Shift + right-click undoes.")
    print("Pick 3 points, then close this window.")

    vis = o3d.visualization.VisualizerWithEditing()
    vis.create_window(window_name=window_name,
                      width=760,
                      height=760,
                      left=int(left),
                      top=int(top))
    try:
        vis.add_geometry(pcd)
        render_options = vis.get_render_option()
        render_options.background_color = np.asarray([0.0, 0.0, 0.0])
        render_options.point_size = 3.0
        try:
            render_options.show_coordinate_frame = True
        except AttributeError:
            pass
        vis.run()
        picked = list(vis.get_picked_points())[:3]
    finally:
        vis.destroy_window()

    result = {"indices": picked}
    with open(output_path, "w", encoding="utf-8") as handle:
        json.dump(result, handle)
    return 0


def start_pick_process(pcd, temp_dir, role, title, left, top):
    input_path = os.path.join(temp_dir, "%s.ply" % role)
    output_path = os.path.join(temp_dir, "%s_picks.json" % role)
    if not o3d.io.write_point_cloud(input_path, pcd):
        raise RuntimeError("Failed to write temporary point cloud for %s." % role)

    command = [
        sys.executable,
        os.path.abspath(__file__),
        "--pick-points",
        input_path,
        output_path,
        title,
        str(left),
        str(top),
    ]
    return subprocess.Popen(command), output_path


def read_pick_result(output_path, role):
    if not os.path.exists(output_path):
        raise RuntimeError("%s picker did not write a result file." % role)
    with open(output_path, "r", encoding="utf-8") as handle:
        result = json.load(handle)
    if "error" in result:
        raise RuntimeError("%s picker failed: %s" % (role, result["error"]))
    indices = result.get("indices", [])[:3]
    if len(indices) < 3:
        raise RuntimeError(
            "Only %i %s point(s) were picked; 3 are required." %
            (len(indices), role))
    return [int(index) for index in indices]


def pick_corresponding_points_dual_windows(target, source, scan_index):
    print("\nPick correspondences for scan %i" % scan_index)
    print("Two independent Open3D picker processes will open.")
    print("Left window: accumulated TARGET cloud. Right window: SOURCE scan.")
    print("Rotate/pan/zoom either view normally.")
    print("Pick 3 matching points in each window, in the same order, then close both windows.")

    with tempfile.TemporaryDirectory(prefix="ljs_picks_") as temp_dir:
        target_proc, target_output = start_pick_process(
            target,
            temp_dir,
            "target",
            "TARGET accumulated cloud - pick 3 points",
            20,
            80)
        source_proc, source_output = start_pick_process(
            source,
            temp_dir,
            "source",
            "SOURCE scan %i - pick same 3 points" % scan_index,
            800,
            80)

        target_code = target_proc.wait()
        source_code = source_proc.wait()
        if target_code != 0:
            raise RuntimeError("Target picker exited with code %i." % target_code)
        if source_code != 0:
            raise RuntimeError("Source picker exited with code %i." % source_code)

        target_indices = read_pick_result(target_output, "target")
        source_indices = read_pick_result(source_output, "source")

    validate_three_picked_points(target, target_indices, "target")
    validate_three_picked_points(source, source_indices, "source")
    return target_indices, source_indices


def compute_transform_from_three_points(source,
                                        target,
                                        source_indices,
                                        target_indices):
    validate_three_picked_points(source, source_indices, "source")
    validate_three_picked_points(target, target_indices, "target")
    correspondences = np.column_stack((source_indices, target_indices)).astype(
        np.int32)
    return o3d.pipelines.registration.TransformationEstimationPointToPoint(
        False).compute_transformation(
            source,
            target,
            o3d.utility.Vector2iVector(correspondences))


def register_pair_with_initial_transform(source,
                                         target,
                                         voxel_size,
                                         initial_transform):
    source_down = source.voxel_down_sample(voxel_size)
    target_down = target.voxel_down_sample(voxel_size)
    if len(source_down.points) < 10 or len(target_down.points) < 10:
        raise RuntimeError(
            "Registration voxel size is too large; fewer than 10 points remain.")

    normal_radius = voxel_size * 2.0
    source_down.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=normal_radius,
                                             max_nn=30))
    target_down.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=normal_radius,
                                             max_nn=30))

    coarse = o3d.pipelines.registration.registration_icp(
        source_down,
        target_down,
        voxel_size * 2.0,
        initial_transform,
        o3d.pipelines.registration.TransformationEstimationPointToPlane())
    refined = o3d.pipelines.registration.registration_icp(
        source_down,
        target_down,
        voxel_size * 0.7,
        coarse.transformation,
        o3d.pipelines.registration.TransformationEstimationPointToPlane())
    return refined


def preprocess_for_registration(pcd, voxel_size):
    down = pcd.voxel_down_sample(voxel_size)
    if len(down.points) < 10:
        raise RuntimeError(
            "Registration voxel size is too large; fewer than 10 points remain.")

    down.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(
            radius=voxel_size * 2.0,
            max_nn=30))
    fpfh = o3d.pipelines.registration.compute_fpfh_feature(
        down,
        o3d.geometry.KDTreeSearchParamHybrid(
            radius=voxel_size * 5.0,
            max_nn=100))
    return down, fpfh


def register_pair(source, target, voxel_size):
    source_down, source_fpfh = preprocess_for_registration(source, voxel_size)
    target_down, target_fpfh = preprocess_for_registration(target, voxel_size)

    distance_threshold = voxel_size * 1.5
    coarse = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        source_down,
        target_down,
        source_fpfh,
        target_fpfh,
        True,
        distance_threshold,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(False),
        3,
        [
            o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(
                0.9),
            o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(
                distance_threshold),
        ],
        o3d.pipelines.registration.RANSACConvergenceCriteria(100000, 0.999))

    icp_distance = voxel_size * 0.6
    refined = o3d.pipelines.registration.registration_icp(
        source_down,
        target_down,
        icp_distance,
        coarse.transformation,
        o3d.pipelines.registration.TransformationEstimationPointToPlane())
    return refined


def merge_scans(scans, registration_voxel_size, merge_voxel_size, log):
    if not scans:
        raise RuntimeError("No scans are available to merge.")

    merged = copy.deepcopy(scans[0].point_cloud)
    steps = []

    if len(scans) == 1:
        log("Only one scan is available; using it as the merged cloud.")
        return merged, steps

    for scan in scans[1:]:
        log("Registering scan %i to accumulated cloud..." % scan.index)
        result = register_pair(scan.point_cloud, merged, registration_voxel_size)
        transformed = copy.deepcopy(scan.point_cloud)
        transformed.transform(result.transformation)
        merged += transformed
        if merge_voxel_size > 0:
            merged = merged.voxel_down_sample(merge_voxel_size)

        steps.append(RegistrationStep(
            source_index=scan.index,
            fitness=float(result.fitness),
            inlier_rmse=float(result.inlier_rmse),
            transformation=result.transformation,
            method="automatic"))
        log("Scan %i ICP fitness %.4f, RMSE %.4f mm" % (
            scan.index,
            result.fitness,
            result.inlier_rmse))

    return merged, steps


def dilate_voxel_mask_6_connected(mask, steps):
    result = mask.astype(bool, copy=True)
    for _ in range(int(steps)):
        padded = np.pad(result, 1, mode="constant", constant_values=False)
        expanded = padded[1:-1, 1:-1, 1:-1].copy()
        expanded |= padded[:-2, 1:-1, 1:-1]
        expanded |= padded[2:, 1:-1, 1:-1]
        expanded |= padded[1:-1, :-2, 1:-1]
        expanded |= padded[1:-1, 2:, 1:-1]
        expanded |= padded[1:-1, 1:-1, :-2]
        expanded |= padded[1:-1, 1:-1, 2:]
        result = expanded
    return result


def fill_voxel_mask_from_boundary(occupied):
    empty = np.logical_not(occupied)
    outside = np.zeros_like(occupied, dtype=bool)
    outside[0, :, :] = empty[0, :, :]
    outside[-1, :, :] = empty[-1, :, :]
    outside[:, 0, :] |= empty[:, 0, :]
    outside[:, -1, :] |= empty[:, -1, :]
    outside[:, :, 0] |= empty[:, :, 0]
    outside[:, :, -1] |= empty[:, :, -1]

    max_iterations = int(sum(occupied.shape)) + 1
    for iteration in range(max_iterations):
        grown = outside.copy()
        grown[1:, :, :] |= outside[:-1, :, :]
        grown[:-1, :, :] |= outside[1:, :, :]
        grown[:, 1:, :] |= outside[:, :-1, :]
        grown[:, :-1, :] |= outside[:, 1:, :]
        grown[:, :, 1:] |= outside[:, :, :-1]
        grown[:, :, :-1] |= outside[:, :, 1:]
        grown &= empty
        if np.count_nonzero(grown) == np.count_nonzero(outside):
            return np.logical_not(grown), iteration + 1
        outside = grown

    raise RuntimeError("Voxel flood fill did not converge; use a larger volume voxel size.")


def estimate_voxel_volume_from_point_cloud(work,
                                           voxel_size,
                                           dilation_steps,
                                           log=None):
    points = np.asarray(work.points)
    if len(points) < 4:
        raise RuntimeError("Too few points for voxel volume estimation.")

    voxel_size = float(voxel_size)
    if voxel_size <= 0.0:
        raise RuntimeError("Voxel size must be greater than zero.")
    dilation_steps = int(dilation_steps)
    if dilation_steps < 0:
        raise RuntimeError("Voxel fill dilation must be zero or greater.")

    padding_cells = max(2, dilation_steps + 2)
    origin = points.min(axis=0) - voxel_size * padding_cells
    indices = np.floor((points - origin) / voxel_size).astype(np.int64)
    shape = tuple(int(value) for value in (indices.max(axis=0) + padding_cells + 1))
    cell_count = int(np.prod(shape))
    if cell_count > MAX_VOXEL_VOLUME_GRID_CELLS:
        raise RuntimeError(
            "Voxel volume grid would contain %i cells (%s). Increase Volume voxel (mm)." %
            (cell_count, " x ".join(str(int(value)) for value in shape)))

    occupied = np.zeros(shape, dtype=bool)
    occupied[indices[:, 0], indices[:, 1], indices[:, 2]] = True
    raw_surface_voxels = int(np.count_nonzero(occupied))

    if dilation_steps > 0:
        occupied = dilate_voxel_mask_6_connected(occupied, dilation_steps)
    occupied_voxels = int(np.count_nonzero(occupied))

    if log is not None:
        log("Voxel fill grid: %s cells, %i occupied surface voxels%s." % (
            " x ".join(str(int(value)) for value in shape),
            raw_surface_voxels,
            ", %i after dilation" % occupied_voxels if dilation_steps > 0 else ""))

    filled = fill_voxel_mask_from_boundary(occupied)
    if isinstance(filled, tuple):
        filled_mask, fill_iterations = filled
    else:
        filled_mask = filled
        fill_iterations = 0
    filled_voxels = int(np.count_nonzero(filled_mask))
    volume_mm3 = filled_voxels * (voxel_size ** 3)

    method = "Filled voxel grid"
    if dilation_steps > 0:
        method += ", %i-voxel surface dilation" % dilation_steps
    if filled_voxels <= occupied_voxels:
        method += " (no enclosed interior warning)"

    return VoxelVolumeResult(
        volume_mm3=volume_mm3,
        method=method,
        voxel_size_mm=voxel_size,
        dilation_steps=dilation_steps,
        raw_surface_voxels=raw_surface_voxels,
        occupied_voxels=occupied_voxels,
        filled_voxels=filled_voxels,
        grid_shape=shape,
        fill_iterations=fill_iterations)

def estimate_volume_from_point_cloud(pcd, voxel_size, poisson_depth, voxel_dilation, log):
    if len(pcd.points) < 100:
        raise RuntimeError("The merged point cloud is too small for volume estimation.")

    work = pcd.voxel_down_sample(voxel_size)
    work, _ = work.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
    if len(work.points) < 100:
        raise RuntimeError("Too few points remain after volume preprocessing.")

    voxel_result = None
    try:
        voxel_result = estimate_voxel_volume_from_point_cloud(
            work,
            voxel_size,
            voxel_dilation,
            log)
        log("Voxel volume estimate: %.3f mm^3 (%.6f cm^3)." % (
            voxel_result.volume_mm3,
            voxel_result.volume_cm3))
        log("Voxel method: %s." % voxel_result.method)
    except RuntimeError as err:
        log("Voxel volume warning: %s" % err)

    log("Estimating normals for %i points..." % len(work.points))
    work.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(
            radius=voxel_size * 3.0,
            max_nn=50))
    try:
        work.orient_normals_consistent_tangent_plane(50)
    except RuntimeError:
        log("Normal orientation warning: continuing with unoriented normals.")

    log("Running Poisson surface reconstruction...")
    mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
        work,
        depth=int(poisson_depth))
    mesh.compute_vertex_normals()

    densities = np.asarray(densities)
    if len(densities) == len(mesh.vertices):
        trimmed = copy.deepcopy(mesh)
        density_limit = np.quantile(densities, 0.01)
        trimmed.remove_vertices_by_mask(densities < density_limit)
        trimmed.compute_vertex_normals()
        if trimmed.is_watertight():
            return VolumeResult(
                volume_mm3=abs(trimmed.get_volume()),
                method="Poisson mesh, low-density trim",
                watertight=True,
                mesh=trimmed,
                voxel_result=voxel_result)

    if mesh.is_watertight():
        return VolumeResult(
            volume_mm3=abs(mesh.get_volume()),
            method="Poisson mesh",
            watertight=True,
            mesh=mesh,
            voxel_result=voxel_result)

    log("Poisson mesh is not watertight; returning convex-hull volume fallback.")
    hull, _ = work.compute_convex_hull()
    hull.compute_vertex_normals()
    return VolumeResult(
        volume_mm3=abs(hull.get_volume()),
        method="Convex hull fallback (over-estimate for concave parts)",
        watertight=True,
        mesh=hull,
        voxel_result=voxel_result)

CLEANUP_MAX_UNDO_STEPS = 8


def geometry_coordinate_array(geometry):
    if isinstance(geometry, o3d.geometry.PointCloud):
        return np.asarray(geometry.points)
    if isinstance(geometry, o3d.geometry.TriangleMesh):
        return np.asarray(geometry.vertices)
    raise RuntimeError("Unsupported geometry type for cleanup.")


def geometry_bounds(geometry):
    points = geometry_coordinate_array(geometry)
    if len(points) == 0:
        raise RuntimeError("Geometry has no points or vertices.")
    return points.min(axis=0), points.max(axis=0)


def cleanup_result_not_empty(geometry, source_geometry=None):
    if isinstance(geometry, o3d.geometry.PointCloud):
        if len(geometry.points) == 0:
            raise RuntimeError("Cleanup removed all points.")
        return
    if isinstance(geometry, o3d.geometry.TriangleMesh):
        if len(geometry.vertices) == 0:
            raise RuntimeError("Cleanup removed all vertices.")
        if (source_geometry is not None and
                isinstance(source_geometry, o3d.geometry.TriangleMesh) and
                len(source_geometry.triangles) > 0 and
                len(geometry.triangles) == 0):
            raise RuntimeError("Cleanup removed all triangles.")
        if len(geometry.triangles) > 0:
            geometry.compute_vertex_normals()
        return
    raise RuntimeError("Unsupported geometry type for cleanup.")


def crop_geometry_with_box(geometry,
                           min_bound,
                           max_bound,
                           keep_inside=True,
                           rotation_degrees=None):
    min_bound = np.asarray(min_bound, dtype=np.float64)
    max_bound = np.asarray(max_bound, dtype=np.float64)
    if np.any(max_bound <= min_bound):
        raise RuntimeError("Box crop max values must be greater than min values.")

    center = (min_bound + max_bound) * 0.5
    half_extent = (max_bound - min_bound) * 0.5
    rotation = rotation_matrix_from_degrees(rotation_degrees)

    points = geometry_coordinate_array(geometry)
    local_points = (points - center) @ rotation
    inside = np.all(np.abs(local_points) <= (half_extent + 1e-12), axis=1)
    keep = inside if keep_inside else np.logical_not(inside)

    if isinstance(geometry, o3d.geometry.PointCloud):
        result = geometry.select_by_index(np.flatnonzero(keep).tolist())
    elif isinstance(geometry, o3d.geometry.TriangleMesh):
        result = copy.deepcopy(geometry)
        result.remove_vertices_by_mask(np.logical_not(keep).tolist())
        result.remove_unreferenced_vertices()
    else:
        raise RuntimeError("Unsupported geometry type for box crop.")

    cleanup_result_not_empty(result, geometry)
    return result


def cut_geometry_with_plane(geometry, normal, offset, keep_positive=True):
    normal = np.asarray(normal, dtype=np.float64)
    norm = np.linalg.norm(normal)
    if norm <= 1e-12:
        raise RuntimeError("Plane normal must not be zero.")
    normal = normal / norm
    offset = float(offset)

    points = geometry_coordinate_array(geometry)
    signed = np.dot(points, normal) - offset
    keep = signed >= 0.0 if keep_positive else signed <= 0.0

    if isinstance(geometry, o3d.geometry.PointCloud):
        result = geometry.select_by_index(np.flatnonzero(keep).tolist())
    elif isinstance(geometry, o3d.geometry.TriangleMesh):
        result = copy.deepcopy(geometry)
        result.remove_vertices_by_mask(np.logical_not(keep).tolist())
        result.remove_unreferenced_vertices()
    else:
        raise RuntimeError("Unsupported geometry type for plane cut.")

    cleanup_result_not_empty(result, geometry)
    return result


def keep_largest_component(geometry, point_eps=None, point_min_points=20, print_progress=False):
    if isinstance(geometry, o3d.geometry.TriangleMesh):
        if len(geometry.triangles) == 0:
            raise RuntimeError("Selected mesh has no triangles to cluster.")
        result = copy.deepcopy(geometry)
        labels, triangle_counts, cluster_areas = result.cluster_connected_triangles()
        labels = np.asarray(labels)
        triangle_counts = np.asarray(triangle_counts)
        cluster_areas = np.asarray(cluster_areas)
        if len(triangle_counts) == 0:
            raise RuntimeError("No mesh components were found.")
        scores = cluster_areas if len(cluster_areas) == len(triangle_counts) else triangle_counts
        largest = int(np.argmax(scores))
        result.remove_triangles_by_mask((labels != largest).tolist())
        result.remove_unreferenced_vertices()
        cleanup_result_not_empty(result, geometry)
        return result, int(len(triangle_counts))

    if isinstance(geometry, o3d.geometry.PointCloud):
        if len(geometry.points) == 0:
            raise RuntimeError("Selected point cloud has no points to cluster.")
        if point_eps is None or point_eps <= 0:
            raise RuntimeError("Point-cloud cluster eps must be greater than zero.")
        if point_min_points < 1:
            raise RuntimeError("Point-cloud cluster min points must be at least 1.")

        labels = np.asarray(geometry.cluster_dbscan(
            eps=float(point_eps),
            min_points=int(point_min_points),
            print_progress=print_progress))
        clustered = labels >= 0
        if not np.any(clustered):
            raise RuntimeError("DBSCAN did not find any point-cloud components.")
        counts = np.bincount(labels[clustered])
        largest = int(np.argmax(counts))
        result = geometry.select_by_index(np.flatnonzero(labels == largest).tolist())
        cleanup_result_not_empty(result, geometry)
        return result, int(len(counts))

    raise RuntimeError("Unsupported geometry type for component cleanup.")


def ply_file_has_faces(path):
    if os.path.splitext(path)[1].lower() != ".ply":
        return False
    try:
        with open(path, "rb") as handle:
            first_line = handle.readline(256).decode("ascii", "ignore").strip().lower()
            if first_line != "ply":
                return False
            for _ in range(512):
                line = handle.readline(4096)
                if not line:
                    break
                text = line.decode("ascii", "ignore").strip().lower().split()
                if len(text) >= 3 and text[0] == "element" and text[1] == "face":
                    return int(text[2]) > 0
                if text and text[0] == "end_header":
                    break
    except (OSError, ValueError):
        return False
    return False

def cleanup_default_eps(geometry):
    min_bound, max_bound = geometry_bounds(geometry)
    extent = max_bound - min_bound
    diagonal = float(np.linalg.norm(extent))
    if diagonal <= 0.0:
        return 0.1
    return max(diagonal * 0.01, 0.001)


def format_float(value):
    return "%.6g" % float(value)


CLEANUP_PREVIEW_MAX_POINTS = 300000
CLEANUP_PREVIEW_MAX_TRIANGLES = 300000


def cleanup_preview_geometry(geometry):
    result = copy.deepcopy(geometry)
    if isinstance(result, o3d.geometry.PointCloud):
        count = len(result.points)
        if count > CLEANUP_PREVIEW_MAX_POINTS:
            stride = int(np.ceil(count / float(CLEANUP_PREVIEW_MAX_POINTS)))
            result = result.uniform_down_sample(max(stride, 1))
        return result

    if isinstance(result, o3d.geometry.TriangleMesh):
        triangle_count = len(result.triangles)
        if triangle_count > CLEANUP_PREVIEW_MAX_TRIANGLES:
            try:
                result = result.simplify_quadric_decimation(
                    target_number_of_triangles=CLEANUP_PREVIEW_MAX_TRIANGLES)
            except RuntimeError:
                pass
        if len(result.triangles) > 0:
            result.compute_vertex_normals()
        return result

    return result


def geometry_size_text(geometry):
    if isinstance(geometry, o3d.geometry.PointCloud):
        return "%i points" % len(geometry.points)
    if isinstance(geometry, o3d.geometry.TriangleMesh):
        return "%i vertices, %i triangles" % (
            len(geometry.vertices),
            len(geometry.triangles))
    return "unknown geometry"


def padded_axis_bounds(min_value, max_value):
    min_value = float(min_value)
    max_value = float(max_value)
    extent = max_value - min_value
    if extent <= 0.0:
        pad = max(abs(min_value) * 0.01, 1.0)
    else:
        pad = max(extent * 0.02, 1e-9)
    return min_value - pad, max_value + pad


def rotation_matrix_from_degrees(rotation_degrees=None):
    if rotation_degrees is None:
        return np.eye(3, dtype=np.float64)
    angles = np.radians(np.asarray(rotation_degrees, dtype=np.float64))
    if angles.shape != (3,):
        raise RuntimeError("Rotation must contain X, Y, and Z angles.")
    return o3d.geometry.get_rotation_matrix_from_xyz(angles)


def rotated_axis_normal(axis, rotation_degrees=None):
    base_normals = {
        "X": np.asarray([1.0, 0.0, 0.0], dtype=np.float64),
        "Y": np.asarray([0.0, 1.0, 0.0], dtype=np.float64),
        "Z": np.asarray([0.0, 0.0, 1.0], dtype=np.float64),
    }
    if axis not in base_normals:
        raise RuntimeError("Plane axis must be X, Y, or Z.")
    normal = rotation_matrix_from_degrees(rotation_degrees) @ base_normals[axis]
    norm = np.linalg.norm(normal)
    if norm <= 1e-12:
        raise RuntimeError("Plane normal must not be zero.")
    return normal / norm


def projection_bounds(geometry, normal):
    points = geometry_coordinate_array(geometry)
    projected = np.dot(points, np.asarray(normal, dtype=np.float64))
    return float(projected.min()), float(projected.max())


def make_box_overlay(min_bound, max_bound, color, rotation_degrees=None):
    min_bound = np.asarray(min_bound, dtype=np.float64)
    max_bound = np.asarray(max_bound, dtype=np.float64)
    if np.any(max_bound <= min_bound):
        return None
    center = (min_bound + max_bound) * 0.5
    half_extent = (max_bound - min_bound) * 0.5
    x, y, z = half_extent
    local_points = np.asarray([
        [-x, -y, -z], [x, -y, -z], [x, y, -z], [-x, y, -z],
        [-x, -y, z], [x, -y, z], [x, y, z], [-x, y, z],
    ], dtype=np.float64)
    rotation = rotation_matrix_from_degrees(rotation_degrees)
    points = center + local_points @ rotation.T
    lines = np.asarray([
        [0, 1], [1, 2], [2, 3], [3, 0],
        [4, 5], [5, 6], [6, 7], [7, 4],
        [0, 4], [1, 5], [2, 6], [3, 7],
    ], dtype=np.int32)
    line_set = o3d.geometry.LineSet()
    line_set.points = o3d.utility.Vector3dVector(points)
    line_set.lines = o3d.utility.Vector2iVector(lines)
    line_set.colors = o3d.utility.Vector3dVector(
        np.tile(np.asarray(color, dtype=np.float64), (len(lines), 1)))
    return line_set


def make_plane_overlay(axis,
                       position,
                       min_bound,
                       max_bound,
                       color,
                       rotation_degrees=None,
                       center_point=None):
    min_bound = np.asarray(min_bound, dtype=np.float64)
    max_bound = np.asarray(max_bound, dtype=np.float64)
    normal = rotated_axis_normal(axis, rotation_degrees)

    if center_point is None:
        bbox_center = (min_bound + max_bound) * 0.5
        plane_center = bbox_center + normal * (float(position) - np.dot(normal, bbox_center))
    else:
        plane_center = np.asarray(center_point, dtype=np.float64)
    diagonal = float(np.linalg.norm(max_bound - min_bound))
    span = max(diagonal * 0.65, 1e-6)

    helper = np.asarray([0.0, 0.0, 1.0], dtype=np.float64)
    if abs(float(np.dot(helper, normal))) > 0.9:
        helper = np.asarray([0.0, 1.0, 0.0], dtype=np.float64)
    axis_u = np.cross(normal, helper)
    axis_u /= np.linalg.norm(axis_u)
    axis_v = np.cross(normal, axis_u)
    axis_v /= np.linalg.norm(axis_v)

    points = np.asarray([
        plane_center - span * axis_u - span * axis_v,
        plane_center + span * axis_u - span * axis_v,
        plane_center + span * axis_u + span * axis_v,
        plane_center - span * axis_u + span * axis_v,
    ], dtype=np.float64)

    lines = np.asarray([[0, 1], [1, 2], [2, 3], [3, 0]], dtype=np.int32)
    line_set = o3d.geometry.LineSet()
    line_set.points = o3d.utility.Vector3dVector(points)
    line_set.lines = o3d.utility.Vector2iVector(lines)
    line_set.colors = o3d.utility.Vector3dVector(
        np.tile(np.asarray(color, dtype=np.float64), (len(lines), 1)))
    return line_set

def line_set_to_preview_record(line_set):
    points = np.asarray(line_set.points, dtype=np.float64)
    lines = np.asarray(line_set.lines, dtype=np.int32)
    colors = np.asarray(line_set.colors, dtype=np.float64)
    return {
        "type": "line_set",
        "points": points.tolist(),
        "lines": lines.tolist(),
        "colors": colors.tolist(),
    }


def preview_record_to_line_set(record):
    line_set = o3d.geometry.LineSet()
    line_set.points = o3d.utility.Vector3dVector(
        np.asarray(record.get("points", []), dtype=np.float64))
    line_set.lines = o3d.utility.Vector2iVector(
        np.asarray(record.get("lines", []), dtype=np.int32))
    colors = np.asarray(record.get("colors", []), dtype=np.float64)
    if len(colors) == len(line_set.lines):
        line_set.colors = o3d.utility.Vector3dVector(colors)
    return line_set


def mesh_vertices_as_point_cloud(mesh):
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(np.asarray(mesh.vertices))
    colors = np.asarray(mesh.vertex_colors)
    if len(colors) == len(mesh.vertices):
        pcd.colors = o3d.utility.Vector3dVector(colors)
    return pcd


def write_preview_geometry_record(geometry, temp_dir, sequence, index):
    if isinstance(geometry, o3d.geometry.LineSet):
        return line_set_to_preview_record(geometry)

    filename = "preview_%06d_%02d.ply" % (sequence, index)
    path = os.path.join(temp_dir, filename)

    if isinstance(geometry, o3d.geometry.PointCloud):
        if not o3d.io.write_point_cloud(path, geometry):
            raise RuntimeError("Failed to write preview point cloud.")
        return {"type": "point_cloud", "path": path}

    if isinstance(geometry, o3d.geometry.TriangleMesh):
        if len(geometry.triangles) == 0:
            pcd = mesh_vertices_as_point_cloud(geometry)
            if not o3d.io.write_point_cloud(path, pcd):
                raise RuntimeError("Failed to write preview mesh vertices.")
            return {"type": "point_cloud", "path": path}
        mesh = copy.deepcopy(geometry)
        mesh.compute_vertex_normals()
        if not o3d.io.write_triangle_mesh(path, mesh):
            raise RuntimeError("Failed to write preview mesh.")
        return {"type": "triangle_mesh", "path": path}

    raise RuntimeError("Unsupported preview geometry type.")


def read_preview_geometry_record(record):
    geometry_type = record.get("type")
    if geometry_type == "line_set":
        return preview_record_to_line_set(record)
    if geometry_type == "point_cloud":
        pcd = o3d.io.read_point_cloud(record["path"])
        if len(pcd.points) == 0:
            raise RuntimeError("Preview point cloud has no points.")
        return pcd
    if geometry_type == "triangle_mesh":
        mesh = o3d.io.read_triangle_mesh(record["path"])
        if len(mesh.vertices) == 0:
            raise RuntimeError("Preview mesh has no vertices.")
        if len(mesh.triangles) > 0:
            mesh.compute_vertex_normals()
        return mesh
    raise RuntimeError("Unsupported preview record type: %s" % geometry_type)


def write_preview_command(command_path, payload):
    temp_path = command_path + ".tmp"
    with open(temp_path, "w", encoding="utf-8") as handle:
        json.dump(payload, handle)
    os.replace(temp_path, command_path)


def run_cleanup_preview_cli(command_dir, window_name, point_size):
    command_path = os.path.join(command_dir, "command.json")
    point_size = float(point_size)
    vis = o3d.visualization.Visualizer()
    if not vis.create_window(window_name=window_name,
                             width=1040,
                             height=820,
                             left=820,
                             top=80):
        return 1

    geometries = []
    last_sequence = None
    try:
        render_options = vis.get_render_option()
        render_options.background_color = np.asarray([0.0, 0.0, 0.0])
        render_options.point_size = point_size
        try:
            render_options.show_coordinate_frame = True
        except AttributeError:
            pass
        try:
            render_options.mesh_show_back_face = True
        except AttributeError:
            pass

        while True:
            if os.path.exists(command_path):
                try:
                    with open(command_path, "r", encoding="utf-8") as handle:
                        command = json.load(handle)
                except (OSError, ValueError):
                    command = None

                if command is not None:
                    if command.get("command") == "close":
                        break
                    sequence = command.get("sequence")
                    if sequence != last_sequence:
                        reset_camera = bool(command.get("reset_camera", False))
                        camera = None
                        if geometries and not reset_camera:
                            try:
                                camera = vis.get_view_control().convert_to_pinhole_camera_parameters()
                            except RuntimeError:
                                camera = None

                        for geometry in geometries:
                            try:
                                vis.remove_geometry(geometry, reset_bounding_box=False)
                            except TypeError:
                                vis.remove_geometry(geometry)
                            except RuntimeError:
                                pass
                        geometries = []

                        for record in command.get("geometries", []):
                            geometry = read_preview_geometry_record(record)
                            try:
                                vis.add_geometry(
                                    geometry,
                                    reset_bounding_box=reset_camera or camera is None)
                            except TypeError:
                                vis.add_geometry(geometry)
                            geometries.append(geometry)

                        if camera is not None and not reset_camera:
                            try:
                                vis.get_view_control().convert_from_pinhole_camera_parameters(
                                    camera,
                                    allow_arbitrary=True)
                            except TypeError:
                                try:
                                    vis.get_view_control().convert_from_pinhole_camera_parameters(camera)
                                except RuntimeError:
                                    pass
                            except RuntimeError:
                                pass
                        vis.update_renderer()
                        last_sequence = sequence

            if not vis.poll_events():
                break
            vis.update_renderer()
            time.sleep(0.03)
    finally:
        vis.destroy_window()
    return 0


class LiveOpen3DPreview:
    def __init__(self, window_name, point_size=1.0):
        self.window_name = window_name
        self.point_size = point_size
        self.process = None
        self.temp_dir = None
        self.command_path = None
        self.sequence = 0
        self.open = False

    def create(self):
        if self.open and self.process is not None and self.process.poll() is None:
            return
        self.close()
        self.temp_dir = tempfile.TemporaryDirectory(prefix="ljs_cleanup_preview_")
        self.command_path = os.path.join(self.temp_dir.name, "command.json")
        command = [
            sys.executable,
            os.path.abspath(__file__),
            "--cleanup-preview",
            self.temp_dir.name,
            self.window_name,
            str(self.point_size),
        ]
        self.process = subprocess.Popen(command)
        self.open = True

    def set_geometries(self, geometries, reset_camera=False):
        if not self.open or self.process is None:
            return
        if self.process.poll() is not None:
            self.open = False
            return

        self.sequence += 1
        records = []
        for index, geometry in enumerate(geometries):
            if geometry is None:
                continue
            records.append(write_preview_geometry_record(
                geometry,
                self.temp_dir.name,
                self.sequence,
                index))

        write_preview_command(
            self.command_path,
            {"sequence": self.sequence,
             "reset_camera": bool(reset_camera),
             "geometries": records})

    def poll(self):
        if not self.open or self.process is None:
            return False
        if self.process.poll() is not None:
            self.open = False
            return False
        return True

    def close(self):
        if self.process is not None and self.process.poll() is None:
            if self.command_path is not None:
                try:
                    write_preview_command(self.command_path, {"command": "close"})
                except OSError:
                    pass
            try:
                self.process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    self.process.kill()
        self.process = None
        self.open = False
        if self.temp_dir is not None:
            try:
                self.temp_dir.cleanup()
            except OSError:
                pass
        self.temp_dir = None
        self.command_path = None

class CleanupEditor(tk.Toplevel):
    def __init__(self, parent, item, apply_callback):
        super().__init__(parent)
        self.parent = parent
        self.item = item
        self.apply_callback = apply_callback
        self.current_geometry = copy.deepcopy(item.geometry)
        self.preview_geometry = cleanup_preview_geometry(self.current_geometry)
        self.component_preview_geometry = None
        self.undo_stack = []
        self.history = []
        self.dirty = False
        self.applied = False
        self.updating_controls = False
        self.preview_update_job = None
        self.preview_poll_job = None
        self.live_preview = None

        self.title("Cleanup - %s" % item.name)
        self.geometry("860x720")
        self.transient(parent)

        self.info_var = tk.StringVar()
        self.preview_status_var = tk.StringVar(value="Live preview is starting...")
        self.box_keep_var = tk.StringVar(value="inside")
        self.plane_axis_var = tk.StringVar(value="Z")
        self.plane_keep_var = tk.StringVar(value="positive")
        self.cluster_eps_var = tk.StringVar(value=format_float(cleanup_default_eps(self.current_geometry)))
        self.cluster_min_points_var = tk.StringVar(value="20")
        self.box_center_vars = {
            "cx": tk.DoubleVar(),
            "cy": tk.DoubleVar(),
            "cz": tk.DoubleVar(),
        }
        self.box_size_vars = {
            "sx": tk.DoubleVar(),
            "sy": tk.DoubleVar(),
            "sz": tk.DoubleVar(),
        }
        self.box_rotation_vars = {
            "rx": tk.DoubleVar(value=0.0),
            "ry": tk.DoubleVar(value=0.0),
            "rz": tk.DoubleVar(value=0.0),
        }
        self.plane_center_vars = {
            "cx": tk.DoubleVar(),
            "cy": tk.DoubleVar(),
            "cz": tk.DoubleVar(),
        }
        self.plane_rotation_vars = {
            "rx": tk.DoubleVar(value=0.0),
            "ry": tk.DoubleVar(value=0.0),
            "rz": tk.DoubleVar(value=0.0),
        }
        self.box_scales = {}
        self.plane_scale = None

        self._build_ui()
        self._install_traces()
        self._reset_box_to_current_bounds(schedule=False)
        self._reset_plane_to_current_center(schedule=False)
        self._refresh_status()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.lift()
        self.focus_set()
        self._open_live_preview()

    def _build_ui(self):
        root = ttk.Frame(self, padding=10)
        root.pack(fill=tk.BOTH, expand=True)

        ttk.Label(root, textvariable=self.info_var).pack(anchor=tk.W)
        ttk.Label(root, textvariable=self.preview_status_var).pack(anchor=tk.W, pady=(4, 0))

        self.cleanup_tabs = ttk.Notebook(root)
        self.cleanup_tabs.pack(fill=tk.X, pady=(10, 0))
        self.cleanup_tabs.bind("<<NotebookTabChanged>>", self._on_mode_changed)

        box_frame = ttk.Frame(self.cleanup_tabs, padding=8)
        self.cleanup_tabs.add(box_frame, text="Box")
        self._add_slider_row(box_frame, "Box center X", self.box_center_vars["cx"], "box_cx", 0)
        self._add_slider_row(box_frame, "Box center Y", self.box_center_vars["cy"], "box_cy", 1)
        self._add_slider_row(box_frame, "Box center Z", self.box_center_vars["cz"], "box_cz", 2)
        self._add_slider_row(box_frame, "Box size X", self.box_size_vars["sx"], "box_sx", 3)
        self._add_slider_row(box_frame, "Box size Y", self.box_size_vars["sy"], "box_sy", 4)
        self._add_slider_row(box_frame, "Box size Z", self.box_size_vars["sz"], "box_sz", 5)
        self._add_rotation_row(box_frame, "Box rot X (deg)", self.box_rotation_vars["rx"], 6)
        self._add_rotation_row(box_frame, "Box rot Y (deg)", self.box_rotation_vars["ry"], 7)
        self._add_rotation_row(box_frame, "Box rot Z (deg)", self.box_rotation_vars["rz"], 8)
        ttk.Radiobutton(
            box_frame,
            text="Keep inside box",
            variable=self.box_keep_var,
            value="inside",
            command=self._schedule_preview_update).grid(row=9, column=0, columnspan=2, sticky="w", pady=(8, 0))
        ttk.Radiobutton(
            box_frame,
            text="Delete inside box",
            variable=self.box_keep_var,
            value="outside",
            command=self._schedule_preview_update).grid(row=9, column=2, columnspan=2, sticky="w", pady=(8, 0))
        ttk.Button(
            box_frame,
            text="Reset to current bounds",
            command=self._reset_box_to_current_bounds).grid(row=10, column=0, columnspan=2, sticky="ew", pady=(8, 0), padx=(0, 6))
        ttk.Button(
            box_frame,
            text="Reset box rotation",
            command=self._reset_box_rotation).grid(row=10, column=2, columnspan=2, sticky="ew", pady=(8, 0))
        for column in range(4):
            box_frame.columnconfigure(column, weight=1)

        plane_frame = ttk.Frame(self.cleanup_tabs, padding=8)
        self.cleanup_tabs.add(plane_frame, text="Plane")
        ttk.Label(plane_frame, text="Axis").grid(row=0, column=0, sticky="w")
        ttk.OptionMenu(
            plane_frame,
            self.plane_axis_var,
            self.plane_axis_var.get(),
            "X",
            "Y",
            "Z",
            command=self._on_plane_axis_changed).grid(row=1, column=0, sticky="ew", padx=(0, 8))
        ttk.Label(plane_frame, text="Side to keep").grid(row=0, column=1, sticky="w")
        ttk.OptionMenu(
            plane_frame,
            self.plane_keep_var,
            self.plane_keep_var.get(),
            "positive",
            "negative",
            command=lambda _value: self._schedule_preview_update()).grid(row=1, column=1, sticky="ew", padx=(0, 8))
        self._add_slider_row(plane_frame, "Plane center X", self.plane_center_vars["cx"], "plane_cx", 2)
        self._add_slider_row(plane_frame, "Plane center Y", self.plane_center_vars["cy"], "plane_cy", 3)
        self._add_slider_row(plane_frame, "Plane center Z", self.plane_center_vars["cz"], "plane_cz", 4)
        self._add_rotation_row(plane_frame, "Plane rot X (deg)", self.plane_rotation_vars["rx"], 5)
        self._add_rotation_row(plane_frame, "Plane rot Y (deg)", self.plane_rotation_vars["ry"], 6)
        self._add_rotation_row(plane_frame, "Plane rot Z (deg)", self.plane_rotation_vars["rz"], 7)
        ttk.Button(
            plane_frame,
            text="Reset plane center",
            command=self._reset_plane_to_current_center).grid(row=8, column=0, columnspan=2, sticky="ew", pady=(8, 0), padx=(0, 6))
        ttk.Button(
            plane_frame,
            text="Reset plane rotation",
            command=self._reset_plane_rotation).grid(row=8, column=2, sticky="ew", pady=(8, 0))
        for column in range(4):
            plane_frame.columnconfigure(column, weight=1)

        component_frame = ttk.Frame(self.cleanup_tabs, padding=8)
        self.cleanup_tabs.add(component_frame, text="Components")
        ttk.Label(component_frame, text="Point-cloud eps (mm)").grid(row=0, column=0, sticky="w")
        ttk.Entry(component_frame, textvariable=self.cluster_eps_var).grid(row=1, column=0, sticky="ew", padx=(0, 8))
        ttk.Label(component_frame, text="Point min points").grid(row=0, column=1, sticky="w")
        ttk.Entry(component_frame, textvariable=self.cluster_min_points_var).grid(row=1, column=1, sticky="ew", padx=(0, 8))
        ttk.Button(
            component_frame,
            text="Update component preview",
            command=self._update_component_preview).grid(row=1, column=2, sticky="ew")
        for column in range(3):
            component_frame.columnconfigure(column, weight=1)

        history_frame = ttk.LabelFrame(root, text="Committed cleanup steps", padding=8)
        history_frame.pack(fill=tk.BOTH, expand=True, pady=(10, 0))
        self.history_text = scrolledtext.ScrolledText(history_frame, height=6, wrap=tk.WORD)
        self.history_text.pack(fill=tk.BOTH, expand=True)
        self.history_text.configure(state=tk.DISABLED)

        buttons = ttk.Frame(root)
        buttons.pack(fill=tk.X, pady=(10, 0))
        ttk.Button(
            buttons,
            text="Open live preview",
            command=self._open_live_preview).pack(side=tk.LEFT, padx=(0, 6))
        ttk.Button(
            buttons,
            text="Apply method",
            command=self._apply_selected_method).pack(side=tk.LEFT, padx=(0, 6))
        self.undo_button = ttk.Button(
            buttons,
            text="Undo",
            command=self._undo)
        self.undo_button.pack(side=tk.LEFT, padx=(0, 6))
        self.save_button = ttk.Button(
            buttons,
            text="Save as new item",
            command=self._apply_and_close)
        self.save_button.pack(side=tk.RIGHT, padx=(6, 0))
        ttk.Button(
            buttons,
            text="Cancel",
            command=self._cancel).pack(side=tk.RIGHT)

    def _add_slider_row(self, parent, label, variable, key, row):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=3)
        scale = ttk.Scale(parent, orient=tk.HORIZONTAL, variable=variable)
        scale.grid(row=row, column=1, columnspan=2, sticky="ew", padx=(0, 8), pady=3)
        ttk.Entry(parent, textvariable=variable, width=14).grid(row=row, column=3, sticky="ew", pady=3)
        self.box_scales[key] = scale

    def _add_rotation_row(self, parent, label, variable, row):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=3)
        scale = ttk.Scale(
            parent,
            orient=tk.HORIZONTAL,
            from_=-180.0,
            to=180.0,
            variable=variable)
        scale.grid(row=row, column=1, columnspan=2, sticky="ew", padx=(0, 8), pady=3)
        ttk.Entry(parent, textvariable=variable, width=14).grid(row=row, column=3, sticky="ew", pady=3)

    def _install_traces(self):
        for variable in self.box_center_vars.values():
            variable.trace_add("write", lambda *_args: self._on_control_changed())
        for variable in self.box_size_vars.values():
            variable.trace_add("write", lambda *_args: self._on_control_changed())
        for variable in self.box_rotation_vars.values():
            variable.trace_add("write", lambda *_args: self._on_control_changed())
        for variable in self.plane_center_vars.values():
            variable.trace_add("write", lambda *_args: self._on_control_changed())
        for variable in self.plane_rotation_vars.values():
            variable.trace_add("write", lambda *_args: self._on_control_changed())
        self.cluster_eps_var.trace_add("write", lambda *_args: self._on_component_setting_changed())
        self.cluster_min_points_var.trace_add("write", lambda *_args: self._on_component_setting_changed())

    def _selected_mode(self):
        try:
            index = self.cleanup_tabs.index("current")
        except tk.TclError:
            return "box"
        return ("box", "plane", "component")[index]

    def _on_mode_changed(self, _event=None):
        self._schedule_preview_update()

    def _on_control_changed(self):
        if self.updating_controls:
            return
        self._schedule_preview_update()


    def _on_component_setting_changed(self):
        self.component_preview_geometry = None
        if self._selected_mode() == "component":
            self._schedule_preview_update()

    def _set_wait_cursor(self, enabled):
        cursor = "watch" if enabled else ""
        self.configure(cursor=cursor)
        self.parent.configure(cursor=cursor)
        self.update_idletasks()

    def _open_live_preview(self):
        if self.live_preview is not None and self.live_preview.open:
            self._schedule_preview_update(delay_ms=0)
            return
        try:
            self.live_preview = LiveOpen3DPreview(
                "Cleanup live preview - %s" % self.item.name,
                point_size=1.0)
            self.live_preview.create()
            self._schedule_preview_update(delay_ms=0, reset_camera=True)
            self._pump_live_preview()
        except Exception as err:
            self.live_preview = None
            self.preview_status_var.set("Live preview unavailable: %s" % err)

    def _pump_live_preview(self):
        if self.preview_poll_job is not None:
            try:
                self.after_cancel(self.preview_poll_job)
            except tk.TclError:
                pass
            self.preview_poll_job = None
        if self.live_preview is None or not self.live_preview.open:
            return
        if self.live_preview.poll():
            self.preview_poll_job = self.after(30, self._pump_live_preview)
        else:
            self.live_preview = None
            self.preview_status_var.set("Live preview closed. Use Open live preview to reopen it.")

    def _schedule_preview_update(self, delay_ms=80, reset_camera=False):
        if self.updating_controls:
            return
        if self.preview_update_job is not None:
            try:
                self.after_cancel(self.preview_update_job)
            except tk.TclError:
                pass
        self.preview_update_job = self.after(
            delay_ms,
            lambda: self._update_live_preview(reset_camera=reset_camera))

    def _update_live_preview(self, reset_camera=False):
        self.preview_update_job = None
        mode = self._selected_mode()
        overlay = None
        try:
            if mode == "box":
                label, result, overlay = self._calculate_box_result(self.preview_geometry)
                status = "Preview: %s, %s" % (label, geometry_size_text(result))
            elif mode == "plane":
                label, result, overlay = self._calculate_plane_result(self.preview_geometry)
                status = "Preview: %s, %s" % (label, geometry_size_text(result))
            else:
                if self.component_preview_geometry is None:
                    result = self.preview_geometry
                    status = "Preview: current geometry. Click Update component preview to test largest-component cleanup."
                else:
                    result = self.component_preview_geometry
                    status = "Preview: largest component, %s" % geometry_size_text(result)
        except Exception as err:
            result = self.preview_geometry
            status = "Preview invalid: %s" % err

        self.preview_status_var.set(status)
        if self.live_preview is not None and self.live_preview.open:
            geometries = [result]
            if overlay is not None:
                geometries.append(overlay)
            self.live_preview.set_geometries(geometries, reset_camera=reset_camera)

    def _apply_selected_method(self):
        mode = self._selected_mode()
        try:
            self._set_wait_cursor(True)
            if mode == "box":
                label, result, _overlay = self._calculate_box_result(self.current_geometry)
            elif mode == "plane":
                label, result, _overlay = self._calculate_plane_result(self.current_geometry)
            else:
                label, result = self._calculate_component_result(self.current_geometry)
            cleanup_result_not_empty(result, self.current_geometry)
        except Exception as err:
            messagebox.showerror("Cleanup failed", str(err), parent=self)
            return
        finally:
            self._set_wait_cursor(False)

        self._commit_cleanup_result(label, result)

    def _commit_cleanup_result(self, label, result):
        self.undo_stack.append((self.current_geometry, list(self.history)))
        if len(self.undo_stack) > CLEANUP_MAX_UNDO_STEPS:
            self.undo_stack.pop(0)
        self.current_geometry = result
        self.preview_geometry = cleanup_preview_geometry(self.current_geometry)
        self.component_preview_geometry = None
        self.history.append(label)
        self.dirty = True
        self._reset_box_to_current_bounds(schedule=False)
        self._reset_plane_to_current_center(schedule=False)
        self._refresh_status()
        self._schedule_preview_update(delay_ms=0, reset_camera=False)

    def _calculate_box_result(self, geometry):
        center, size, min_bound, max_bound = self._get_box_parameters()
        rotation_degrees = self._get_box_rotation_degrees()
        keep_inside = self.box_keep_var.get() == "inside"
        label = "box crop %s center [%s, %s, %s], size [%s, %s, %s], rot [%s, %s, %s] deg" % (
            "inside" if keep_inside else "outside",
            format_float(center[0]),
            format_float(center[1]),
            format_float(center[2]),
            format_float(size[0]),
            format_float(size[1]),
            format_float(size[2]),
            format_float(rotation_degrees[0]),
            format_float(rotation_degrees[1]),
            format_float(rotation_degrees[2]))
        result = crop_geometry_with_box(
            geometry,
            min_bound,
            max_bound,
            keep_inside=keep_inside,
            rotation_degrees=rotation_degrees)
        color = [0.2, 0.9, 0.25] if keep_inside else [1.0, 0.25, 0.15]
        overlay = make_box_overlay(min_bound, max_bound, color, rotation_degrees)
        return label, result, overlay

    def _calculate_plane_result(self, geometry):
        axis = self.plane_axis_var.get()
        center = self._get_plane_center()
        rotation_degrees = self._get_plane_rotation_degrees()
        normal = rotated_axis_normal(axis, rotation_degrees)
        offset = float(np.dot(normal, center))
        keep_positive = self.plane_keep_var.get() == "positive"
        label = "plane cut keep rotated %s %s anchor [%s, %s, %s], rot [%s, %s, %s] deg" % (
            axis,
            ">=" if keep_positive else "<=",
            format_float(center[0]),
            format_float(center[1]),
            format_float(center[2]),
            format_float(rotation_degrees[0]),
            format_float(rotation_degrees[1]),
            format_float(rotation_degrees[2]))
        result = cut_geometry_with_plane(
            geometry,
            normal,
            offset,
            keep_positive=keep_positive)
        min_bound, max_bound = geometry_bounds(self.current_geometry)
        overlay = make_plane_overlay(
            axis,
            offset,
            min_bound,
            max_bound,
            [0.2, 0.75, 1.0],
            rotation_degrees,
            center_point=center)
        return label, result, overlay

    def _calculate_component_result(self, geometry):
        eps = None
        min_points = 20
        if isinstance(geometry, o3d.geometry.PointCloud):
            try:
                eps = float(self.cluster_eps_var.get())
                min_points = int(self.cluster_min_points_var.get())
            except ValueError as exc:
                raise RuntimeError(
                    "Point-cloud eps must be numeric and min points must be an integer.") from exc
        result, count = keep_largest_component(
            geometry,
            point_eps=eps,
            point_min_points=min_points)
        return "keep largest component from %i component(s)" % count, result

    def _update_component_preview(self):
        try:
            self._set_wait_cursor(True)
            _label, result = self._calculate_component_result(self.preview_geometry)
            self.component_preview_geometry = result
        except Exception as err:
            messagebox.showerror("Component preview failed", str(err), parent=self)
            return
        finally:
            self._set_wait_cursor(False)
        self._schedule_preview_update(delay_ms=0)

    def _undo(self):
        if not self.undo_stack:
            messagebox.showinfo("Undo", "There are no cleanup steps to undo.", parent=self)
            return
        self.current_geometry, self.history = self.undo_stack.pop()
        self.preview_geometry = cleanup_preview_geometry(self.current_geometry)
        self.component_preview_geometry = None
        self.dirty = len(self.history) > 0
        self._reset_box_to_current_bounds(schedule=False)
        self._reset_plane_to_current_center(schedule=False)
        self._refresh_status()
        self._schedule_preview_update(delay_ms=0, reset_camera=False)

    def _apply_and_close(self):
        if not self.dirty:
            messagebox.showinfo("Save cleanup", "No cleanup changes have been committed.", parent=self)
            return
        self.applied = True
        self.apply_callback(self.item, copy.deepcopy(self.current_geometry), list(self.history))
        self.destroy()

    def _cancel(self):
        if self.dirty:
            if not messagebox.askyesno(
                    "Discard cleanup",
                    "Discard committed cleanup steps?",
                    parent=self):
                return
        self.destroy()

    def _on_close(self):
        if not self.dirty:
            self.destroy()
            return
        answer = messagebox.askyesnocancel(
            "Close cleanup",
            "Save committed cleanup steps as a new item before closing?",
            parent=self)
        if answer is None:
            return
        if answer:
            self._apply_and_close()
        else:
            self.destroy()

    def destroy(self):
        if self.preview_update_job is not None:
            try:
                self.after_cancel(self.preview_update_job)
            except tk.TclError:
                pass
            self.preview_update_job = None
        if self.preview_poll_job is not None:
            try:
                self.after_cancel(self.preview_poll_job)
            except tk.TclError:
                pass
            self.preview_poll_job = None
        if self.live_preview is not None:
            self.live_preview.close()
            self.live_preview = None
        super().destroy()

    def _get_box_parameters(self):
        center = np.asarray([
            self._get_double_var(self.box_center_vars["cx"], "Box center X"),
            self._get_double_var(self.box_center_vars["cy"], "Box center Y"),
            self._get_double_var(self.box_center_vars["cz"], "Box center Z"),
        ], dtype=np.float64)
        size = np.asarray([
            self._get_double_var(self.box_size_vars["sx"], "Box size X"),
            self._get_double_var(self.box_size_vars["sy"], "Box size Y"),
            self._get_double_var(self.box_size_vars["sz"], "Box size Z"),
        ], dtype=np.float64)
        if np.any(size <= 0.0):
            raise RuntimeError("Box sizes must be greater than zero.")
        half_size = size * 0.5
        min_bound = center - half_size
        max_bound = center + half_size
        return center, size, min_bound, max_bound

    def _get_plane_center(self):
        return np.asarray([
            self._get_double_var(self.plane_center_vars["cx"], "Plane center X"),
            self._get_double_var(self.plane_center_vars["cy"], "Plane center Y"),
            self._get_double_var(self.plane_center_vars["cz"], "Plane center Z"),
        ], dtype=np.float64)

    def _get_box_rotation_degrees(self):
        return np.asarray([
            self._get_double_var(self.box_rotation_vars["rx"], "Box rot X"),
            self._get_double_var(self.box_rotation_vars["ry"], "Box rot Y"),
            self._get_double_var(self.box_rotation_vars["rz"], "Box rot Z"),
        ], dtype=np.float64)

    def _get_plane_rotation_degrees(self):
        return np.asarray([
            self._get_double_var(self.plane_rotation_vars["rx"], "Plane rot X"),
            self._get_double_var(self.plane_rotation_vars["ry"], "Plane rot Y"),
            self._get_double_var(self.plane_rotation_vars["rz"], "Plane rot Z"),
        ], dtype=np.float64)
    @staticmethod
    def _get_double_var(variable, name):
        try:
            return float(variable.get())
        except (ValueError, tk.TclError) as exc:
            raise RuntimeError("%s must be numeric." % name) from exc

    def _reset_box_to_current_bounds(self, schedule=True):
        min_bound, max_bound = geometry_bounds(self.current_geometry)
        center = (min_bound + max_bound) * 0.5
        size = max_bound - min_bound
        self.updating_controls = True
        try:
            for axis, key in ((0, "cx"), (1, "cy"), (2, "cz")):
                range_min, range_max = padded_axis_bounds(min_bound[axis], max_bound[axis])
                self.box_scales["box_" + key].configure(from_=range_min, to=range_max)
                self.box_center_vars[key].set(center[axis])
            for axis, key in ((0, "sx"), (1, "sy"), (2, "sz")):
                axis_size = float(size[axis])
                if axis_size <= 0.0:
                    axis_size = max(float(np.linalg.norm(size)) * 0.01, 0.001)
                min_size = max(axis_size * 0.001, 1e-6)
                max_size = max(axis_size * 2.0, min_size * 10.0)
                self.box_scales["box_" + key].configure(from_=min_size, to=max_size)
                self.box_size_vars[key].set(axis_size)
        finally:
            self.updating_controls = False
        if schedule:
            self._schedule_preview_update()

    def _reset_box_rotation(self):
        self.updating_controls = True
        try:
            for variable in self.box_rotation_vars.values():
                variable.set(0.0)
        finally:
            self.updating_controls = False
        self._schedule_preview_update()

    def _on_plane_axis_changed(self, _value=None):
        self._schedule_preview_update()

    def _reset_plane_rotation(self):
        self.updating_controls = True
        try:
            for variable in self.plane_rotation_vars.values():
                variable.set(0.0)
        finally:
            self.updating_controls = False
        self._schedule_preview_update()

    def _reset_plane_to_current_center(self, schedule=True):
        min_bound, max_bound = geometry_bounds(self.current_geometry)
        center = (min_bound + max_bound) * 0.5
        self.updating_controls = True
        try:
            for axis, key in ((0, "cx"), (1, "cy"), (2, "cz")):
                range_min, range_max = padded_axis_bounds(min_bound[axis], max_bound[axis])
                self.box_scales["plane_" + key].configure(from_=range_min, to=range_max)
                self.plane_center_vars[key].set(center[axis])
        finally:
            self.updating_controls = False
        if schedule:
            self._schedule_preview_update()
    def _refresh_status(self):
        min_bound, max_bound = geometry_bounds(self.current_geometry)
        preview_note = ""
        if isinstance(self.current_geometry, o3d.geometry.PointCloud):
            current_count = len(self.current_geometry.points)
            preview_count = len(self.preview_geometry.points)
            if preview_count < current_count:
                preview_note = " | live preview downsampled to %i points" % preview_count
        elif isinstance(self.current_geometry, o3d.geometry.TriangleMesh):
            current_count = len(self.current_geometry.triangles)
            preview_count = len(self.preview_geometry.triangles)
            if preview_count < current_count:
                preview_note = " | live preview simplified to %i triangles" % preview_count

        self.info_var.set(
            "%s | bounds X[%s, %s] Y[%s, %s] Z[%s, %s]%s" % (
                geometry_size_text(self.current_geometry),
                format_float(min_bound[0]),
                format_float(max_bound[0]),
                format_float(min_bound[1]),
                format_float(max_bound[1]),
                format_float(min_bound[2]),
                format_float(max_bound[2]),
                preview_note))
        self.undo_button.configure(state=tk.NORMAL if self.undo_stack else tk.DISABLED)
        self.save_button.configure(state=tk.NORMAL if self.dirty else tk.DISABLED)
        self.history_text.configure(state=tk.NORMAL)
        self.history_text.delete("1.0", tk.END)
        if self.history:
            for index, step in enumerate(self.history, start=1):
                self.history_text.insert(tk.END, "%i. %s\n" % (index, step))
        else:
            self.history_text.insert(tk.END, "No cleanup steps committed.\n")
        self.history_text.configure(state=tk.DISABLED)

class MultiScanVolumeApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("LJ-S Multi-Scan Volume")
        self.geometry("1080x720")

        self.events = queue.Queue()
        self.busy = False
        self.items = {}
        self.next_item_id = 1
        self.registration_steps = []

        self.max_points_var = tk.StringVar(value=str(DEFAULT_MAX_POINTS_PER_SCAN))
        self.registration_voxel_var = tk.StringVar(
            value=str(DEFAULT_REGISTRATION_VOXEL_MM))
        self.merge_voxel_var = tk.StringVar(value=str(DEFAULT_MERGE_VOXEL_MM))
        self.volume_voxel_var = tk.StringVar(value=str(DEFAULT_VOLUME_VOXEL_MM))
        self.poisson_depth_var = tk.StringVar(value=str(DEFAULT_POISSON_DEPTH))
        self.voxel_fill_dilation_var = tk.StringVar(
            value=str(DEFAULT_VOXEL_FILL_DILATION))
        self.manual_alignment_var = tk.BooleanVar(value=False)
        self.item_count_var = tk.StringVar(value="Items: 0")
        self.status_var = tk.StringVar(value="Ready")

        self._build_ui()
        self.after(100, self._poll_events)

    def _build_ui(self):
        root = ttk.Frame(self, padding=10)
        root.pack(fill=tk.BOTH, expand=True)

        settings = ttk.LabelFrame(root, text="Processing settings", padding=10)
        settings.pack(fill=tk.X)
        self._add_setting(settings, "Max points/scan", self.max_points_var, 0)
        self._add_setting(settings, "Registration voxel (mm)",
                          self.registration_voxel_var, 1)
        self._add_setting(settings, "Merge voxel (mm)", self.merge_voxel_var, 2)
        self._add_setting(settings, "Volume voxel (mm)", self.volume_voxel_var, 3)
        self._add_setting(settings, "Poisson depth", self.poisson_depth_var, 4)
        self._add_setting(settings, "Voxel fill dilation", self.voxel_fill_dilation_var, 5)

        options = ttk.Frame(root)
        options.pack(fill=tk.X, pady=(10, 0))
        self.manual_alignment_check = ttk.Checkbutton(
            options,
            text="Manual 3-point alignment before ICP",
            variable=self.manual_alignment_var)
        self.manual_alignment_check.pack(side=tk.LEFT)

        workspace = ttk.LabelFrame(root, text="Scans, merged point clouds, and meshes", padding=8)
        workspace.pack(fill=tk.BOTH, expand=True, pady=(10, 0))

        columns = ("kind", "name", "size", "source")
        self.item_tree = ttk.Treeview(
            workspace,
            columns=columns,
            show="headings",
            selectmode="extended",
            height=10)
        self.item_tree.heading("kind", text="Type")
        self.item_tree.heading("name", text="Name")
        self.item_tree.heading("size", text="Size")
        self.item_tree.heading("source", text="Source")
        self.item_tree.column("kind", width=90, stretch=False)
        self.item_tree.column("name", width=230, stretch=True)
        self.item_tree.column("size", width=140, stretch=False)
        self.item_tree.column("source", width=430, stretch=True)
        self.item_tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        scrollbar = ttk.Scrollbar(
            workspace,
            orient=tk.VERTICAL,
            command=self.item_tree.yview)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.item_tree.configure(yscrollcommand=scrollbar.set)

        actions = ttk.Frame(root)
        actions.pack(fill=tk.X, pady=(10, 0))

        self.acquire_button = ttk.Button(
            actions,
            text="Acquire new scan",
            command=self.acquire_scan)
        self.acquire_button.pack(side=tk.LEFT, padx=(0, 6))

        self.import_button = ttk.Button(
            actions,
            text="Import file",
            command=self.import_file)
        self.import_button.pack(side=tk.LEFT, padx=(0, 6))

        self.preview_button = ttk.Button(
            actions,
            text="Preview selected",
            command=self.preview_selected)
        self.preview_button.pack(side=tk.LEFT, padx=(0, 6))

        self.cleanup_button = ttk.Button(
            actions,
            text="Cleanup selected",
            command=self.cleanup_selected)
        self.cleanup_button.pack(side=tk.LEFT, padx=(0, 6))

        self.merge_button = ttk.Button(
            actions,
            text="Merge selected",
            command=self.merge_selected)
        self.merge_button.pack(side=tk.LEFT, padx=(0, 6))

        self.volume_button = ttk.Button(
            actions,
            text="Estimate volume",
            command=self.estimate_volume_selected)
        self.volume_button.pack(side=tk.LEFT, padx=(0, 6))

        self.save_button = ttk.Button(
            actions,
            text="Save selected",
            command=self.save_selected)
        self.save_button.pack(side=tk.LEFT, padx=(0, 6))

        self.delete_button = ttk.Button(
            actions,
            text="Delete selected",
            command=self.delete_selected)
        self.delete_button.pack(side=tk.LEFT, padx=(0, 6))

        summary = ttk.Frame(root)
        summary.pack(fill=tk.X, pady=(10, 0))
        ttk.Label(summary, textvariable=self.item_count_var).pack(side=tk.LEFT)
        ttk.Label(summary, textvariable=self.status_var).pack(side=tk.RIGHT)

        self.log_text = scrolledtext.ScrolledText(root, height=12, wrap=tk.WORD)
        self.log_text.pack(fill=tk.BOTH, expand=False, pady=(10, 0))
        self.log("Ready. Acquire scans, select items in the list, then preview, merge, estimate volume, save, or delete.")

    @staticmethod
    def _add_setting(parent, label, variable, column):
        frame = ttk.Frame(parent)
        frame.grid(row=0, column=column, sticky="ew", padx=(0, 10))
        ttk.Label(frame, text=label).pack(anchor=tk.W)
        ttk.Entry(frame, textvariable=variable, width=18).pack(fill=tk.X)
        parent.columnconfigure(column, weight=1)

    def acquire_scan(self):
        if self.busy:
            return
        try:
            max_points = self._parse_int(
                self.max_points_var.get(),
                "Max points/scan",
                minimum=1)
        except ValueError as err:
            messagebox.showerror("Invalid setting", str(err))
            return

        scan_index = self._next_scan_number()
        self._run_worker(
            "Acquiring scan %i..." % scan_index,
            lambda: self._acquire_scan_worker(scan_index, max_points))

    def _acquire_scan_worker(self, scan_index, max_points):
        acquirer = LJSScanAcquirer()
        scan = acquirer.acquire(scan_index, max_points)
        self.events.put(("scan", scan))

    def import_file(self):
        if self.busy:
            return
        paths = filedialog.askopenfilenames(
            title="Import point clouds or meshes",
            filetypes=[
                ("Open3D geometry", "*.ply *.pcd *.xyz *.xyzn *.xyzrgb *.pts *.stl *.obj *.off *.gltf *.glb"),
                ("Point clouds", "*.ply *.pcd *.xyz *.xyzn *.xyzrgb *.pts"),
                ("Meshes", "*.ply *.stl *.obj *.off *.gltf *.glb"),
                ("All files", "*.*"),
            ])
        if not paths:
            return

        imported = 0
        for path in paths:
            try:
                item = self._import_geometry_file(path)
            except RuntimeError as err:
                self.log("ERROR importing %s: %s" % (path, err))
                messagebox.showerror("Import failed", "%s\n\n%s" % (path, err))
                continue
            imported += 1
            self.log("Imported %s from %s." % (item.name, path))
        if imported:
            self.log("Imported %i file(s)." % imported)

    def _import_geometry_file(self, path):
        name = os.path.basename(path)
        extension = os.path.splitext(path)[1].lower()
        mesh_extensions = {".stl", ".obj", ".off", ".gltf", ".glb"}
        mesh_first = extension in mesh_extensions or ply_file_has_faces(path)

        mesh = None
        if mesh_first:
            mesh = o3d.io.read_triangle_mesh(path)
            if len(mesh.vertices) > 0 and len(mesh.triangles) > 0:
                mesh.compute_vertex_normals()
                return self._add_workspace_item(
                    kind="mesh",
                    name=name,
                    geometry=mesh,
                    source="Imported mesh: %s" % path)

        point_cloud = o3d.io.read_point_cloud(path)
        if len(point_cloud.points) > 0:
            return self._add_workspace_item(
                kind="scan",
                name=name,
                geometry=point_cloud,
                source="Imported point cloud: %s" % path)

        if mesh is None:
            mesh = o3d.io.read_triangle_mesh(path)
        if len(mesh.vertices) > 0:
            if len(mesh.triangles) > 0:
                mesh.compute_vertex_normals()
            return self._add_workspace_item(
                kind="mesh",
                name=name,
                geometry=mesh,
                source="Imported mesh: %s" % path)

        raise RuntimeError("Open3D could not read a point cloud or mesh from this file.")

    def merge_selected(self):
        if self.busy:
            return
        selected = self._selected_items()
        if len(selected) != 2:
            messagebox.showinfo(
                "Select two items",
                "Select exactly two point-cloud or mesh items to merge. "
                "The upper selected item is the target; the lower selected item is the source.")
            return
        target_item, source_item = selected

        try:
            target_pcd = self._item_as_point_cloud(target_item)
            source_pcd = self._item_as_point_cloud(source_item)
            registration_voxel = self._parse_float(
                self.registration_voxel_var.get(),
                "Registration voxel",
                minimum=0.0001)
            merge_voxel = self._parse_float(
                self.merge_voxel_var.get(),
                "Merge voxel",
                minimum=0.0)
        except ValueError as err:
            messagebox.showerror("Invalid setting", str(err))
            return
        except RuntimeError as err:
            messagebox.showerror("Cannot merge", str(err))
            return

        if self.manual_alignment_var.get():
            self._merge_selected_with_manual_picks(
                target_item,
                source_item,
                target_pcd,
                source_pcd,
                registration_voxel,
                merge_voxel)
        else:
            self._run_worker(
                "Merging selected items...",
                lambda: self._merge_worker(target_item,
                                           source_item,
                                           target_pcd,
                                           source_pcd,
                                           registration_voxel,
                                           merge_voxel))

    def _merge_selected_with_manual_picks(self,
                                          target_item,
                                          source_item,
                                          target_pcd,
                                          source_pcd,
                                          registration_voxel,
                                          merge_voxel):
        self.busy = True
        self.status_var.set("Manual merge...")
        self._set_buttons_enabled(False)
        self.update_idletasks()

        try:
            self.log("Manual alignment: target '%s', source '%s'." % (
                target_item.name,
                source_item.name))
            messagebox.showinfo(
                "Pick corresponding points",
                "Two Open3D picker windows will open as separate processes. "
                "Rotate/pan/zoom either view normally. Shift + left-click "
                "selects; shift + right-click undoes. Pick 3 matching "
                "points in each window in the same order, then close both "
                "windows.")
            target_indices, source_indices = pick_corresponding_points_dual_windows(
                target_pcd,
                source_pcd,
                source_item.item_id)

            initial_transform = compute_transform_from_three_points(
                source_pcd,
                target_pcd,
                source_indices,
                target_indices)
            result = register_pair_with_initial_transform(
                source_pcd,
                target_pcd,
                registration_voxel,
                initial_transform)
            merged, step = self._combine_registered_clouds(
                target_item,
                source_item,
                target_pcd,
                source_pcd,
                result,
                merge_voxel,
                "manual+icp")
            self._add_merged_item(target_item, source_item, merged, [step])
            self.log("Manual+ICP fitness %.4f, RMSE %.4f mm" % (
                result.fitness,
                result.inlier_rmse))
        except Exception as err:
            self.log("ERROR: %s" % err)
            messagebox.showerror("Manual merge failed", str(err))
        finally:
            self.busy = False
            self.status_var.set("Ready")
            self._set_buttons_enabled(True)

    def _merge_worker(self,
                      target_item,
                      source_item,
                      target_pcd,
                      source_pcd,
                      registration_voxel,
                      merge_voxel):
        self._thread_log("Registering '%s' onto '%s'..." % (
            source_item.name,
            target_item.name))
        result = register_pair(source_pcd, target_pcd, registration_voxel)
        merged, step = self._combine_registered_clouds(
            target_item,
            source_item,
            target_pcd,
            source_pcd,
            result,
            merge_voxel,
            "automatic")
        self.events.put(("merged_item", target_item, source_item, merged, [step]))

    def _combine_registered_clouds(self,
                                   target_item,
                                   source_item,
                                   target_pcd,
                                   source_pcd,
                                   registration_result,
                                   merge_voxel,
                                   method):
        transformed = copy.deepcopy(source_pcd)
        transformed.transform(registration_result.transformation)
        merged = copy.deepcopy(target_pcd)
        merged += transformed
        if merge_voxel > 0:
            merged = merged.voxel_down_sample(merge_voxel)

        step = RegistrationStep(
            source_index=source_item.item_id,
            fitness=float(registration_result.fitness),
            inlier_rmse=float(registration_result.inlier_rmse),
            transformation=registration_result.transformation,
            method=method)
        return merged, step

    def estimate_volume_selected(self):
        if self.busy:
            return
        selected = self._selected_items()
        if len(selected) != 1:
            messagebox.showinfo(
                "Select one item",
                "Select exactly one point cloud or mesh for volume estimation.")
            return
        item = selected[0]

        if isinstance(item.geometry, o3d.geometry.TriangleMesh):
            self._estimate_selected_mesh_volume(item)
            return

        try:
            pcd = self._item_as_point_cloud(item)
            volume_voxel = self._parse_float(
                self.volume_voxel_var.get(),
                "Volume voxel",
                minimum=0.0001)
            poisson_depth = self._parse_int(
                self.poisson_depth_var.get(),
                "Poisson depth",
                minimum=5,
                maximum=12)
            voxel_dilation = self._parse_int(
                self.voxel_fill_dilation_var.get(),
                "Voxel fill dilation",
                minimum=0,
                maximum=3)
        except ValueError as err:
            messagebox.showerror("Invalid setting", str(err))
            return
        except RuntimeError as err:
            messagebox.showerror("Cannot estimate volume", str(err))
            return

        self._run_worker(
            "Estimating volume...",
            lambda: self._volume_worker(item,
                                        pcd,
                                        volume_voxel,
                                        poisson_depth,
                                        voxel_dilation))

    def _volume_worker(self, item, pcd, volume_voxel, poisson_depth, voxel_dilation):
        result = estimate_volume_from_point_cloud(
            pcd,
            volume_voxel,
            poisson_depth,
            voxel_dilation,
            self._thread_log)
        self.events.put(("volume_item", item, result))

    def _estimate_selected_mesh_volume(self, item):
        mesh = copy.deepcopy(item.geometry)
        if len(mesh.triangles) == 0:
            messagebox.showerror("Cannot estimate volume", "Selected mesh has no triangles.")
            return
        mesh.compute_vertex_normals()
        if mesh.is_watertight():
            volume_mm3 = abs(mesh.get_volume())
            method = "Selected watertight mesh"
        else:
            vertices = np.asarray(mesh.vertices)
            if len(vertices) < 4:
                messagebox.showerror("Cannot estimate volume", "Mesh has too few vertices.")
                return
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(vertices)
            hull, _ = pcd.compute_convex_hull()
            volume_mm3 = abs(hull.get_volume())
            method = "Convex hull fallback from selected mesh"
        self.log("Volume for '%s': %.3f mm^3 (%.6f cm^3)" % (
            item.name,
            volume_mm3,
            volume_mm3 / 1000.0))
        self.log("Volume method: %s" % method)

    def preview_selected(self):
        selected = self._selected_items()
        if not selected:
            messagebox.showinfo("No selection", "Select one or more items to preview.")
            return
        geometries = [copy.deepcopy(item.geometry) for item in selected]
        show_geometries_styled(
            geometries,
            "Selected LJ-S Items",
            point_size=1.0)

    def cleanup_selected(self):
        if self.busy:
            return
        selected = self._selected_items()
        if len(selected) != 1:
            messagebox.showinfo(
                "Select one item",
                "Select exactly one point cloud or mesh to clean up.")
            return
        item = selected[0]
        if not isinstance(item.geometry, (o3d.geometry.PointCloud,
                                          o3d.geometry.TriangleMesh)):
            messagebox.showerror("Cannot clean up", "Unsupported selected item type.")
            return
        try:
            cleanup_result_not_empty(item.geometry)
        except RuntimeError as err:
            messagebox.showerror("Cannot clean up", str(err))
            return
        CleanupEditor(self, item, self._add_cleaned_item)

    def _add_cleaned_item(self, source_item, geometry, cleanup_steps):
        source = "Cleanup from %s" % source_item.name
        if cleanup_steps:
            source = "%s: %s" % (source, "; ".join(cleanup_steps))
        item = self._add_workspace_item(
            kind="cleaned",
            name="Cleaned %s" % source_item.name,
            geometry=geometry,
            source=source,
            metadata={"source_item": source_item.item_id,
                      "steps": cleanup_steps})
        self.log("Added %s: %s." % (item.name, self._item_size_label(item)))
        return item

    def save_selected(self):
        selected = self._selected_items()
        if len(selected) != 1:
            messagebox.showinfo("Select one item", "Select exactly one item to save.")
            return
        item = selected[0]

        if isinstance(item.geometry, o3d.geometry.PointCloud):
            path = filedialog.asksaveasfilename(
                defaultextension=".ply",
                filetypes=[("PLY point cloud", "*.ply"),
                           ("PCD point cloud", "*.pcd")])
            if path:
                o3d.io.write_point_cloud(path, item.geometry)
                self.log("Saved point cloud '%s': %s" % (item.name, path))
        elif isinstance(item.geometry, o3d.geometry.TriangleMesh):
            path = filedialog.asksaveasfilename(
                defaultextension=".ply",
                filetypes=[("PLY mesh", "*.ply"), ("STL mesh", "*.stl")])
            if path:
                o3d.io.write_triangle_mesh(path, item.geometry)
                self.log("Saved mesh '%s': %s" % (item.name, path))
        else:
            messagebox.showerror("Cannot save", "Unsupported selected item type.")

    def delete_selected(self):
        selected_iids = list(self.item_tree.selection())
        if not selected_iids:
            messagebox.showinfo("No selection", "Select one or more items to delete.")
            return
        if not messagebox.askyesno(
                "Delete selected",
                "Delete %i selected item(s)?" % len(selected_iids)):
            return
        for iid in selected_iids:
            item_id = int(iid)
            self.items.pop(item_id, None)
            if self.item_tree.exists(iid):
                self.item_tree.delete(iid)
        self._refresh_item_count()
        self.log("Deleted %i item(s)." % len(selected_iids))

    def _run_worker(self, status, target):
        self.busy = True
        self.status_var.set(status)
        self._set_buttons_enabled(False)
        thread = threading.Thread(
            target=self._worker_wrapper,
            args=(target,),
            daemon=True)
        thread.start()

    def _worker_wrapper(self, target):
        try:
            target()
        except Exception as err:
            self.events.put(("error", str(err)))
        finally:
            self.events.put(("done", None))

    def _poll_events(self):
        while True:
            try:
                event = self.events.get_nowait()
            except queue.Empty:
                break
            self._handle_event(event)
        self.after(100, self._poll_events)

    def _handle_event(self, event):
        kind = event[0]
        if kind == "log":
            self.log(event[1])
        elif kind == "scan":
            scan = event[1]
            item = self._add_workspace_item(
                kind="scan",
                name="Scan %i" % scan.index,
                geometry=scan.point_cloud,
                source="%i valid source points%s" % (
                    scan.source_points,
                    ", processing timeout" if scan.processing_timeout else ""),
                metadata=scan)
            self.log("Added %s: %i stored points." % (
                item.name,
                len(scan.point_cloud.points)))
        elif kind == "merged_item":
            target_item, source_item, merged, steps = event[1:]
            item = self._add_merged_item(target_item, source_item, merged, steps)
            step = steps[0]
            self.log("Added %s: %i points." % (item.name, len(merged.points)))
            self.log("Merge fitness %.4f, RMSE %.4f mm (%s)." % (
                step.fitness,
                step.inlier_rmse,
                step.method))
        elif kind == "volume_item":
            source_item, result = event[1:]
            item = self._add_workspace_item(
                kind="mesh",
                name="Volume mesh from %s" % source_item.name,
                geometry=result.mesh,
                source="Volume %.3f mm^3, %s" % (
                    result.volume_mm3,
                    result.method),
                metadata=result)
            self.log("Volume for '%s': %.3f mm^3 (%.6f cm^3)" % (
                source_item.name,
                result.volume_mm3,
                result.volume_cm3))
            self.log("Added %s. Volume method: %s" % (item.name, result.method))
            if result.voxel_result is not None:
                voxel = result.voxel_result
                self.log("Voxel comparison for '%s': %.3f mm^3 (%.6f cm^3)" % (
                    source_item.name,
                    voxel.volume_mm3,
                    voxel.volume_cm3))
                self.log(
                    "Voxel details: %s; pitch %.6g mm; grid %s; filled %i voxels." % (
                        voxel.method,
                        voxel.voxel_size_mm,
                        " x ".join(str(int(value)) for value in voxel.grid_shape),
                        voxel.filled_voxels))
        elif kind == "error":
            self.log("ERROR: %s" % event[1])
            messagebox.showerror("Operation failed", event[1])
        elif kind == "done":
            self.busy = False
            self.status_var.set("Ready")
            self._set_buttons_enabled(True)

    def _add_merged_item(self, target_item, source_item, merged, steps):
        name = "Merged %s + %s" % (target_item.name, source_item.name)
        source = "Target: %s; Source: %s" % (target_item.name, source_item.name)
        item = self._add_workspace_item(
            kind="merged",
            name=name,
            geometry=merged,
            source=source,
            metadata=steps)
        self.registration_steps.extend(steps)
        return item

    def _add_workspace_item(self,
                            kind,
                            name,
                            geometry,
                            source="",
                            metadata=None,
                            select=True):
        item_id = self.next_item_id
        self.next_item_id += 1
        item = WorkspaceItem(
            item_id=item_id,
            kind=kind,
            name=name,
            geometry=geometry,
            source=source,
            metadata=metadata)
        self.items[item_id] = item
        self.item_tree.insert(
            "",
            tk.END,
            iid=str(item_id),
            values=(self._kind_label(item),
                    item.name,
                    self._item_size_label(item),
                    item.source))
        if select:
            self.item_tree.selection_set(str(item_id))
            self.item_tree.see(str(item_id))
        self._refresh_item_count()
        return item

    def _selected_items(self):
        selected_iids = list(self.item_tree.selection())
        selected_iids.sort(key=lambda iid: self.item_tree.index(iid))
        return [self.items[int(iid)] for iid in selected_iids
                if int(iid) in self.items]

    def _item_as_point_cloud(self, item):
        geometry = item.geometry
        if isinstance(geometry, o3d.geometry.PointCloud):
            if len(geometry.points) == 0:
                raise RuntimeError("'%s' has no points." % item.name)
            return copy.deepcopy(geometry)
        if isinstance(geometry, o3d.geometry.TriangleMesh):
            if len(geometry.vertices) == 0:
                raise RuntimeError("'%s' has no vertices." % item.name)
            if len(geometry.triangles) > 0:
                sample_count = min(max(len(geometry.vertices) * 2, 10000), 200000)
                pcd = geometry.sample_points_uniformly(number_of_points=sample_count)
            else:
                pcd = o3d.geometry.PointCloud()
                pcd.points = o3d.utility.Vector3dVector(np.asarray(geometry.vertices))
            return pcd
        raise RuntimeError("'%s' is not a point cloud or mesh." % item.name)

    @staticmethod
    def _kind_label(item):
        if item.kind == "scan":
            return "Scan"
        if item.kind == "merged":
            return "Merged"
        if item.kind == "mesh":
            return "Mesh"
        if item.kind == "cleaned":
            return "Cleaned"
        return item.kind

    @staticmethod
    def _item_size_label(item):
        geometry = item.geometry
        if isinstance(geometry, o3d.geometry.PointCloud):
            return "%i points" % len(geometry.points)
        if isinstance(geometry, o3d.geometry.TriangleMesh):
            return "%i verts, %i tris" % (
                len(geometry.vertices),
                len(geometry.triangles))
        return ""

    def _next_scan_number(self):
        return 1 + sum(1 for item in self.items.values()
                       if item.kind == "scan")

    def _refresh_item_count(self):
        self.item_count_var.set("Items: %i" % len(self.items))

    def _thread_log(self, message):
        self.events.put(("log", message))

    def log(self, message):
        timestamp = time.strftime("%H:%M:%S")
        self.log_text.insert(tk.END, "[%s] %s\n" % (timestamp, message))
        self.log_text.see(tk.END)

    def _set_buttons_enabled(self, enabled):
        state = tk.NORMAL if enabled else tk.DISABLED
        for button in (self.acquire_button,
                       self.import_button,
                       self.preview_button,
                       self.cleanup_button,
                       self.merge_button,
                       self.volume_button,
                       self.save_button,
                       self.delete_button,
                       self.manual_alignment_check):
            button.configure(state=state)

    @staticmethod
    def _parse_float(value, name, minimum=None, maximum=None):
        try:
            parsed = float(value)
        except ValueError as exc:
            raise ValueError("%s must be a number." % name) from exc
        if minimum is not None and parsed < minimum:
            raise ValueError("%s must be at least %s." % (name, minimum))
        if maximum is not None and parsed > maximum:
            raise ValueError("%s must be at most %s." % (name, maximum))
        return parsed

    @staticmethod
    def _parse_int(value, name, minimum=None, maximum=None):
        try:
            parsed = int(value)
        except ValueError as exc:
            raise ValueError("%s must be an integer." % name) from exc
        if minimum is not None and parsed < minimum:
            raise ValueError("%s must be at least %s." % (name, minimum))
        if maximum is not None and parsed > maximum:
            raise ValueError("%s must be at most %s." % (name, maximum))
        return parsed


def main():
    app = MultiScanVolumeApp()
    app.mainloop()


if __name__ == '__main__':
    if len(sys.argv) >= 7 and sys.argv[1] == "--pick-points":
        raise SystemExit(run_pick_points_cli(sys.argv[2],
                                             sys.argv[3],
                                             sys.argv[4],
                                             sys.argv[5],
                                             sys.argv[6]))
    if len(sys.argv) >= 5 and sys.argv[1] == "--cleanup-preview":
        raise SystemExit(run_cleanup_preview_cli(sys.argv[2],
                                                 sys.argv[3],
                                                 sys.argv[4]))
    main()