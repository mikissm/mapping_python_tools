#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import sys
import csv
import time
import signal
import shutil
import struct
import subprocess
from pathlib import Path
from datetime import datetime
from dataclasses import dataclass
from typing import Optional, List

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from custom_msgs.msg import SignData
from nav_msgs.msg import Path as NavPath


@dataclass
class AppConfig:
    # ===== 고정값(규정용) =====
    year: str = "2026"
    team: str = "ROBIT"
    country: str = "South Korea"
    mission: str = "Mission01"   # <-- 고정 미션명 (UI에서 안 바꿔도 됨)

    # ===== 경로 (환경에 맞게 수정) =====
    ws_setup: str = str(Path.home() / "nav2_ws" / "install" / "setup.bash")
    fastlivo_root: str = str(Path.home() / "nav2_ws" / "src" / "FASTLIVO2_ROS2")
    export_base: str = str(Path.home() / "robocup_export")

    # ===== launch 명령 =====
    fastlivo_launch: str = "ros2 launch fast_livo mapping_avia.launch.py"

    # ===== UI 제어 토픽 =====
    start_topic: str = "/mapping_control/start"   # std_msgs/Bool
    stop_topic: str = "/mapping_control/stop"     # std_msgs/Bool (True => 종료+export)

    # ===== 동작 옵션 =====
    auto_start: bool = False
    startup_delay_sec: float = 2.0
    stop_timeout_sec: int = 30
    merged_pcd_relpath: str = "Log/PCD/merged.pcd"

    # 좌표계 변환 (이전 네 규정 기준 +Y forward 맞추려면 True 유지)
    # 만약 이번 규정/심사 기준에서 원본 좌표 그대로 원하면 False로 바꾸면 됨.
    apply_rrl_frame: bool = True

    # ===== GeoTIFF exporter (C++ node) =====
    geotiff_enable: bool = True
    geotiff_pkg: str = "geotiff_exporter"
    geotiff_exec: str = "geotiff_exporter_node"

    geotiff_resolution: float = 0.05
    geotiff_margin_m: float = 2.0
    geotiff_occ_threshold: int = 3
    geotiff_dilate_cells: int = 1
    geotiff_start_x: float = 0.0
    geotiff_start_y: float = 0.0

    # 천장/바닥 포인트 제거용 Z 필터 (단위: 미터)
    # 로봇이 위로 기울어 천장이 찍히는 경우 z_max_filter를 낮게 설정
    # None이면 필터 미적용
    z_min_filter: Optional[float] = None   # 예: -0.3 (바닥 아래 노이즈 제거)
    z_max_filter: Optional[float] = 2.0    # 예: 2.0 (천장 포인트 제거)


def now_dt():
    return datetime.now()

def fmt_date(dt: datetime) -> str:
    return dt.strftime("%Y-%m-%d")

def fmt_time(dt: datetime) -> str:
    return dt.strftime("%H-%M-%S")  # 파일명용 (하이픈)

def fmt_time_csv(dt: datetime) -> str:
    return dt.strftime("%H:%M:%S")  # CSV 데이터용 (콜론, 규정)

def ensure_dir(p: Path):
    p.mkdir(parents=True, exist_ok=True)


class FastLivoExportOrchestrator(Node):
    def __init__(self, cfg: AppConfig):
        super().__init__("fastlivo_export_orchestrator")
        self.cfg = cfg

        self.is_running = False
        self.start_dt: Optional[datetime] = None
        self.run_id: Optional[str] = None

        self.out_dir: Optional[Path] = None
        self.logs_dir: Optional[Path] = None
        self.output_dir: Optional[Path] = None

        self.pcd_out: Optional[Path] = None
        self.ply_out: Optional[Path] = None
        self.csv_out: Optional[Path] = None

        self.proc_colorizer: Optional[subprocess.Popen] = None
        self.proc_fastlivo: Optional[subprocess.Popen] = None
        self.tif_out: Optional[Path] = None

        self._poi_list: List[dict] = []
        self._poi_keys: set = set()
        self._path_points: List[tuple] = []

        self.sub_start = self.create_subscription(Bool, self.cfg.start_topic, self._cb_start, 10)
        self.sub_stop = self.create_subscription(Bool, self.cfg.stop_topic, self._cb_stop, 10)
        self.sub_object = self.create_subscription(SignData, "/object_location", self._cb_object_location, 10)
        self.sub_path = self.create_subscription(NavPath, "/path", self._cb_path, 10)

        self.get_logger().info("FastLIVO2 orchestrator ready")
        self.get_logger().info(f"Start topic: {self.cfg.start_topic}")
        self.get_logger().info(f"Stop topic : {self.cfg.stop_topic}")

        if self.cfg.auto_start:
            self.start_mapping()

    def _cb_start(self, msg: Bool):
        if msg.data:
            self.start_mapping()

    def _cb_stop(self, msg: Bool):
        if msg.data:
            self.stop_and_export()

    def _cb_object_location(self, msg: SignData):
        if not self.is_running:
            return

        # AprilTag는 family_id 형식(예: Standard41h12_3), 나머지는 hazmat
        name = msg.name
        x, y, z = msg.position.x, msg.position.y, msg.position.z
        if any(f in name for f in ("Standard41h12", "36h11", "25h9", "16h5")):
            det_type = "ar_code"
            # "tagStandard41h12_3" → "3"
            name = name.rsplit("_", 1)[-1] if "_" in name else name
        else:
            det_type = "hazmat_sign"

        # (0,0,0)은 TF/depth 실패 → 스킵. 3m 초과 필터는 world 좌표에 부적절 (C++ 측에서 처리됨)
        dist = (x**2 + y**2 + z**2) ** 0.5
        if dist < 0.01:
            return

        # PLY/GeoTIFF와 동일한 좌표계로 맞춤 (camera_init → RRL frame)
        if self.cfg.apply_rrl_frame:
            x, y = -y, x

        # 규정상 각 객체는 유일 → name 기준으로 한 번만 등록
        grid_key = name
        if grid_key in self._poi_keys:
            return

        self._poi_keys.add(grid_key)
        self._poi_list.append({
            "time": fmt_time_csv(now_dt()),
            "type": det_type,
            "name": name,
            "x": x,
            "y": y,
            "z": z,
        })
        self.get_logger().info(
            f"[POI] {det_type} '{name}' at ({msg.position.x:.2f}, {msg.position.y:.2f}, {msg.position.z:.2f})"
        )

    def _cb_path(self, msg: NavPath):
        if not self.is_running or not msg.poses:
            return
        # FASTLIVO2는 매 프레임 전체 누적 경로를 publish → 최신 메시지로 전체 교체
        pts = []
        for pose in msg.poses:
            pt = pose.pose.position
            if self.cfg.apply_rrl_frame:
                x, y = -pt.y, pt.x
            else:
                x, y = pt.x, pt.y
            pts.append((x, y))
        self._path_points = pts

    def start_mapping(self):
        if self.is_running:
            self.get_logger().warn("Already running.")
            return

        self.start_dt = now_dt()
        start_date = fmt_date(self.start_dt)
        start_time = fmt_time(self.start_dt)

        self.run_id = f"RoboCup{self.cfg.year}-{self.cfg.team}-{self.cfg.mission}-{start_time}"

        self.out_dir = Path(self.cfg.export_base) / self.run_id
        self.logs_dir = self.out_dir / "logs"
        self.output_dir = self.out_dir / "output"
        ensure_dir(self.logs_dir)
        ensure_dir(self.output_dir)

        self.pcd_out = self.output_dir / f"{self.run_id}-map.pcd"
        self.ply_out = self.output_dir / f"{self.run_id}.ply"               # 규정형식
        self.csv_out = self.output_dir / f"{self.run_id}-pois.csv"          # 규정형식
        self.tif_out = self.output_dir / f"{self.run_id}.tif"               # 규정형식 GeoTIFF

        # 타임스탬프 폴더 구조(Log/PCD/YYYYMMDD_HHMMSS/merged.pcd)이므로
        # 실행마다 새 폴더가 생성되어 이전 파일과 자동 분리됨. 백업 불필요.

        self.get_logger().info(f"RUN_ID: {self.run_id}")
        self.get_logger().info(f"OUT_DIR: {self.out_dir}")

        fastlio_log = self.logs_dir / "fast_livo.log"

        try:
            self.proc_fastlivo = self._spawn_ros(self.cfg.fastlivo_launch, fastlio_log)
            self.get_logger().info("FASTLIVO2 started")
        except Exception as e:
            self.get_logger().error(f"Failed to start FASTLIVO2: {e}")
            self._reset_runtime()
            return

        self.is_running = True
        self.get_logger().info("Mapping running... send stop topic when done.")

    def stop_and_export(self):
        if not self.is_running:
            self.get_logger().warn("Not running.")
            return

        self.get_logger().warn("Stop requested -> stopping processes")
        self._stop_proc_tree(self.proc_fastlivo, "FASTLIVO2")

        try:
            merged_pcd = self._find_merged_pcd()
            self._wait_for_file_stable(merged_pcd, timeout_sec=10.0)

            shutil.copy2(str(merged_pcd), str(self.pcd_out))
            self.get_logger().info(f"PCD copied: {self.pcd_out}")

            self._convert_pcd_to_ascii_ply(self.pcd_out, self.ply_out)
            self._write_poi_csv(self.csv_out)

            poi_markers_csv = self.output_dir / "poi_markers.csv"
            path_csv = self.output_dir / "path.csv"
            self._write_poi_markers_csv(poi_markers_csv)
            self._write_path_csv(path_csv)

            # GeoTIFF export (PLY -> GeoTIFF)
            if self.cfg.geotiff_enable:
                geotiff_log = self.logs_dir / "geotiff_exporter.log"
                self._run_geotiff_exporter(self.ply_out, geotiff_log,
                                           poi_markers_csv, path_csv)

            self.get_logger().info("=== Export complete ===")
            self.get_logger().info(f"PLY : {self.ply_out}")
            self.get_logger().info(f"CSV : {self.csv_out}")
            self.get_logger().info(f"PCD : {self.pcd_out}")
            if self.cfg.geotiff_enable:
                self.get_logger().info(f"TIFF: {self.tif_out}")

            self._copy_to_usb()

        except Exception as e:
            self.get_logger().error(f"Export failed: {e}")
        finally:
            self._reset_runtime()

    def _spawn_ros(self, ros_cmd: str, log_path: Path) -> subprocess.Popen:
        logf = open(log_path, "w", buffering=1)
        cmd = (
            f"source /opt/ros/humble/setup.bash && "
            f"source '{self.cfg.ws_setup}' && "
            f"{ros_cmd}"
        )
        proc = subprocess.Popen(
            ["bash", "-lc", cmd],
            stdout=logf,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid
        )
        proc._log_handle = logf  # type: ignore

        time.sleep(1.0)
        if proc.poll() is not None:
            raise RuntimeError(f"Process exited immediately (code={proc.returncode})")

        return proc

    def _stop_proc_tree(self, proc: Optional[subprocess.Popen], name: str):
        if proc is None:
            return

        if proc.poll() is not None:
            self._close_log(proc)
            self.get_logger().info(f"{name} already stopped")
            return

        self.get_logger().info(f"Stopping {name} with SIGINT...")
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except Exception:
            try:
                proc.send_signal(signal.SIGINT)
            except Exception:
                pass

        t0 = time.time()
        while time.time() - t0 < self.cfg.stop_timeout_sec:
            if proc.poll() is not None:
                self._close_log(proc)
                self.get_logger().info(f"{name} stopped cleanly")
                return
            time.sleep(0.5)

        self.get_logger().warn(f"{name} -> SIGTERM")
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except Exception:
            try:
                proc.terminate()
            except Exception:
                pass

        time.sleep(2.0)
        if proc.poll() is None:
            self.get_logger().warn(f"{name} -> SIGKILL")
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

        self._close_log(proc)

    def _close_log(self, proc: subprocess.Popen):
        fh = getattr(proc, "_log_handle", None)
        if fh is not None:
            try:
                fh.flush()
                fh.close()
            except Exception:
                pass

    def _find_merged_pcd(self) -> Path:
        """Log/PCD/ 하위 타임스탬프 폴더에서 가장 최신 merged.pcd를 반환."""
        pcd_base = Path(self.cfg.fastlivo_root) / "Log" / "PCD"

        # 타임스탬프 폴더 구조: Log/PCD/YYYYMMDD_HHMMSS/merged.pcd
        candidates = sorted(pcd_base.glob("*/merged.pcd"), key=lambda p: p.parent.name)
        if candidates:
            found = candidates[-1]
            self.get_logger().info(f"Found merged.pcd: {found}")
            return found

        # 레거시 경로 fallback: Log/PCD/merged.pcd
        legacy = pcd_base / "merged.pcd"
        if legacy.exists():
            self.get_logger().info(f"Found legacy merged.pcd: {legacy}")
            return legacy

        raise FileNotFoundError(f"merged.pcd not found under {pcd_base}")

    def _wait_for_file_stable(self, path: Path, timeout_sec=10.0):
        t0 = time.time()
        last_size = -1
        stable_count = 0

        while time.time() - t0 < timeout_sec:
            if path.exists():
                size = path.stat().st_size
                if size > 0 and size == last_size:
                    stable_count += 1
                else:
                    stable_count = 0
                last_size = size
                if stable_count >= 2:
                    return
            time.sleep(0.5)

        if not path.exists():
            raise FileNotFoundError(f"File not found: {path}")
        if path.stat().st_size == 0:
            raise RuntimeError(f"File is empty: {path}")

    def _write_poi_csv(self, csv_path: Path):
        if self.start_dt is None:
            self.start_dt = now_dt()

        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            # 규정 메타 헤더 (QUOTE_ALL)
            wh = csv.writer(f, quoting=csv.QUOTE_ALL)
            for row in [
                ["pois"],
                ["1.3"],
                [self.cfg.team],
                [self.cfg.country],
                [fmt_date(self.start_dt)],
                [fmt_time_csv(self.start_dt)],  # "HH:MM:SS" 콜론 형식 (규정)
                [self.cfg.mission],
                [],
            ]:
                wh.writerow(row)

            # 컬럼 헤더 — 규정 예시에서 따옴표 없음
            f.write("detection,time,type,name,x,y,z,robot,mode\n")

            # 데이터 행 — 숫자·time·mode는 따옴표 없음, type/name/robot은 따옴표 (규정 예시)
            for i, poi in enumerate(self._poi_list, 1):
                f.write(
                    f'{i},'
                    f'{poi["time"]},'
                    f'"{poi["type"]}",'
                    f'"{poi["name"]}",'
                    f'{poi["x"]:.3f},'
                    f'{poi["y"]:.3f},'
                    f'{poi["z"]:.3f},'
                    f'"Eclipse",'
                    f'T\n'
                )

        self.get_logger().info(f"CSV written: {len(self._poi_list)} detections -> {csv_path}")

    def _write_poi_markers_csv(self, csv_path: Path):
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["id", "type", "name", "x", "y"])  # id: geotiff 표시용 (규정)
            for i, poi in enumerate(self._poi_list, 1):
                w.writerow([i, poi["type"], poi["name"], f"{poi['x']:.3f}", f"{poi['y']:.3f}"])
        self.get_logger().info(f"POI markers CSV: {len(self._poi_list)} entries -> {csv_path}")

    def _write_path_csv(self, csv_path: Path):
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["x", "y"])
            for x, y in self._path_points:
                w.writerow([f"{x:.4f}", f"{y:.4f}"])
        self.get_logger().info(f"Path CSV: {len(self._path_points)} points -> {csv_path}")

    def _convert_pcd_to_ascii_ply(self, pcd_path: Path, ply_path: Path):
        if self.start_dt is None:
            self.start_dt = now_dt()

        start_time = fmt_time(self.start_dt)
        mission = self.cfg.mission
        apply_rrl = self.cfg.apply_rrl_frame
        z_min_f = self.cfg.z_min_filter
        z_max_f = self.cfg.z_max_filter

        if not pcd_path.is_file():
            raise FileNotFoundError(f"PCD not found: {pcd_path}")

        fields, sizes, types, counts = [], [], [], []
        width = height = points = None
        data_type = None

        with open(pcd_path, "rb") as f:
            # -----------------------------
            # Read PCD header
            # -----------------------------
            while True:
                line = f.readline()
                if not line:
                    raise RuntimeError("Invalid PCD header (EOF)")
                line = line.decode("utf-8", errors="ignore").strip()
                if not line or line.startswith("#"):
                    continue

                parts = line.split()
                key, vals = parts[0].upper(), parts[1:]

                if key == "FIELDS":
                    fields = vals
                elif key == "SIZE":
                    sizes = list(map(int, vals))
                elif key == "TYPE":
                    types = vals
                elif key == "COUNT":
                    counts = list(map(int, vals))
                elif key == "WIDTH":
                    width = int(vals[0])
                elif key == "HEIGHT":
                    height = int(vals[0])
                elif key == "POINTS":
                    points = int(vals[0])
                elif key == "DATA":
                    data_type = vals[0].lower()
                    break

            if points is None:
                if width is not None and height is not None:
                    points = width * height
                else:
                    raise RuntimeError("PCD POINTS missing")

            if data_type not in ("ascii", "binary"):
                raise RuntimeError(f"Unsupported PCD DATA type: {data_type}")

            if not counts:
                counts = [1] * len(fields)

            for req in ("x", "y", "z"):
                if req not in fields:
                    raise RuntimeError(f"PCD missing field: {req}")

            # field offsets
            offsets = []
            off = 0
            for t, s, c in zip(types, sizes, counts):
                offsets.append(off)
                off += s * c
            point_step = off

            idx = {n: i for i, n in enumerate(fields)}

            # color/intensity availability
            has_intensity = "intensity" in idx
            has_rgb_packed = "rgb" in idx
            has_rgba_packed = "rgba" in idx
            has_rgb_split = all(k in idx for k in ("r", "g", "b"))

            # NOTE:
            # 우선순위: rgb/rgba > r,g,b > intensity > xyz only
            use_color = has_rgb_packed or has_rgba_packed or has_rgb_split

            fmt_map = {
                ("F", 4): "f", ("F", 8): "d",
                ("I", 1): "b", ("I", 2): "h", ("I", 4): "i", ("I", 8): "q",
                ("U", 1): "B", ("U", 2): "H", ("U", 4): "I", ("U", 8): "Q",
            }

            pts = []
            intens = [] if (has_intensity and not use_color) else None
            cols = [] if use_color else None  # (r,g,b)

            def clamp_u8(v):
                try:
                    iv = int(v)
                except Exception:
                    iv = 0
                return 0 if iv < 0 else (255 if iv > 255 else iv)

            def packed_to_rgb_from_int(packed_val: int):
                # PCL packed RGB는 보통 0x00RRGGBB 또는 0xAARRGGBB 계열
                # alpha는 무시하고 하위 24비트만 사용
                u = int(packed_val) & 0xFFFFFFFF
                r = (u >> 16) & 0xFF
                g = (u >> 8) & 0xFF
                b = u & 0xFF
                return r, g, b

            def packed_float_to_rgb(packed_float: float):
                # PCD rgb가 float(F,4)로 저장된 경우 비트해석 필요
                u = struct.unpack("<I", struct.pack("<f", float(packed_float)))[0]
                r = (u >> 16) & 0xFF
                g = (u >> 8) & 0xFF
                b = u & 0xFF
                return r, g, b

            # -----------------------------
            # ASCII PCD
            # -----------------------------
            if data_type == "ascii":
                lines = f.read().decode("utf-8", errors="ignore").splitlines()
                for line in lines:
                    if not line.strip():
                        continue
                    vals = line.split()
                    if len(vals) < len(fields):
                        continue

                    x = float(vals[idx["x"]])
                    y = float(vals[idx["y"]])
                    z = float(vals[idx["z"]])

                    if apply_rrl:
                        x, y, z = (-y, x, z)

                    if z_min_f is not None and z < z_min_f:
                        continue
                    if z_max_f is not None and z > z_max_f:
                        continue

                    pts.append((x, y, z))

                    if use_color and cols is not None:
                        if has_rgb_split:
                            r = clamp_u8(vals[idx["r"]])
                            g = clamp_u8(vals[idx["g"]])
                            b = clamp_u8(vals[idx["b"]])
                            cols.append((r, g, b))
                        elif has_rgb_packed:
                            # ascii에서 rgb는 보통 float로 보이는 경우가 많음
                            i_rgb = idx["rgb"]
                            t_rgb = types[i_rgb].upper()
                            if t_rgb == "F":
                                r, g, b = packed_float_to_rgb(float(vals[i_rgb]))
                            else:
                                r, g, b = packed_to_rgb_from_int(int(float(vals[i_rgb])))
                            cols.append((r, g, b))
                        elif has_rgba_packed:
                            i_rgba = idx["rgba"]
                            t_rgba = types[i_rgba].upper()
                            if t_rgba == "F":
                                r, g, b = packed_float_to_rgb(float(vals[i_rgba]))
                            else:
                                r, g, b = packed_to_rgb_from_int(int(float(vals[i_rgba])))
                            cols.append((r, g, b))
                    elif intens is not None:
                        intens.append(float(vals[idx["intensity"]]))

            # -----------------------------
            # BINARY PCD
            # -----------------------------
            else:
                blob = f.read()
                expected = points * point_step
                if len(blob) < expected:
                    raise RuntimeError("Binary PCD too short")

                def unpacker(field_name):
                    i = idx[field_name]
                    key = (types[i], sizes[i])
                    if key not in fmt_map:
                        raise RuntimeError(f"Unsupported field format: {field_name} type={types[i]} size={sizes[i]}")
                    return struct.Struct("<" + fmt_map[key]), offsets[i], types[i].upper(), sizes[i]

                sx, ox, _, _ = unpacker("x")
                sy, oy, _, _ = unpacker("y")
                sz, oz, _, _ = unpacker("z")

                if use_color:
                    if has_rgb_split:
                        sr, or_, _, _ = unpacker("r")
                        sg, og, _, _ = unpacker("g")
                        sb, ob, _, _ = unpacker("b")
                    elif has_rgb_packed:
                        sRGB, oRGB, tRGB, sizeRGB = unpacker("rgb")
                    elif has_rgba_packed:
                        sRGB, oRGB, tRGB, sizeRGB = unpacker("rgba")
                elif intens is not None:
                    si, oi, _, _ = unpacker("intensity")

                for n in range(points):
                    base = n * point_step
                    x = sx.unpack_from(blob, base + ox)[0]
                    y = sy.unpack_from(blob, base + oy)[0]
                    z = sz.unpack_from(blob, base + oz)[0]

                    if apply_rrl:
                        x, y, z = (-y, x, z)

                    if z_min_f is not None and z < z_min_f:
                        continue
                    if z_max_f is not None and z > z_max_f:
                        continue

                    pts.append((float(x), float(y), float(z)))

                    if use_color and cols is not None:
                        if has_rgb_split:
                            r = clamp_u8(sr.unpack_from(blob, base + or_)[0])
                            g = clamp_u8(sg.unpack_from(blob, base + og)[0])
                            b = clamp_u8(sb.unpack_from(blob, base + ob)[0])
                            cols.append((r, g, b))
                        else:
                            raw = sRGB.unpack_from(blob, base + oRGB)[0]
                            # packed rgb/rgba 타입이 float이면 비트해석, 아니면 정수해석
                            if tRGB == "F" and sizeRGB == 4:
                                r, g, b = packed_float_to_rgb(float(raw))
                            else:
                                r, g, b = packed_to_rgb_from_int(int(raw))
                            cols.append((r, g, b))
                    elif intens is not None:
                        intens.append(float(si.unpack_from(blob, base + oi)[0]))

        # -----------------------------
        # Write ASCII PLY (규정형 + 색 지원)
        # -----------------------------
        with open(ply_path, "w", encoding="utf-8") as w:
            w.write("ply\n")
            w.write("format ascii 1.0\n")
            w.write(f"comment {start_time}\n")
            w.write(f"comment {mission}\n")
            w.write(f"element vertex {len(pts)}\n")
            w.write("property float x\n")
            w.write("property float y\n")
            w.write("property float z\n")

            if cols is not None:
                w.write("property uchar red\n")
                w.write("property uchar green\n")
                w.write("property uchar blue\n")
            elif intens is not None:
                # 규정상 선택 필드로 intensity 넣고 싶으면 유지
                w.write("property float intensity\n")

            w.write("end_header\n")

            if cols is not None:
                for (x, y, z), (r, g, b) in zip(pts, cols):
                    w.write(f"{x:.6f} {y:.6f} {z:.6f} {r} {g} {b}\n")
            elif intens is not None:
                for (x, y, z), it in zip(pts, intens):
                    w.write(f"{x:.6f} {y:.6f} {z:.6f} {it:.6f}\n")
            else:
                for x, y, z in pts:
                    w.write(f"{x:.6f} {y:.6f} {z:.6f}\n")

        z_filter_str = f"z=[{z_min_f}, {z_max_f}]" if (z_min_f is not None or z_max_f is not None) else "none"
        self.get_logger().info(
            f"PLY written: {ply_path} | pts={len(pts)} | color={'yes' if cols is not None else 'no'} | z_filter={z_filter_str}"
        )

    def _copy_to_usb(self):
        usb_base = Path(f"/media/{os.getenv('USER', 'beomsuchoi')}")
        if not usb_base.exists():
            self.get_logger().warn("USB 마운트 경로 없음, 복사 건너뜀")
            return

        drives = [d for d in usb_base.iterdir() if d.is_dir()]
        if not drives:
            self.get_logger().warn("USB 드라이브 없음, 복사 건너뜀")
            return

        usb = drives[0]
        dst = usb / self.run_id
        try:
            shutil.copytree(str(self.output_dir), str(dst))
            self.get_logger().info(f"=== USB 복사 완료: {dst} ===")
        except Exception as e:
            self.get_logger().error(f"USB 복사 실패: {e}")

    def _run_geotiff_exporter(self, ply_path: Path, log_path: Path,
                               poi_markers_csv: Optional[Path] = None,
                               path_csv: Optional[Path] = None):
        if self.tif_out is None:
            raise RuntimeError("tif_out is not set")

        if not ply_path.exists():
            raise FileNotFoundError(f"PLY not found for GeoTIFF export: {ply_path}")

        # label text = file name (규정에서 좌상단에 파일명 표기 요구)
        label = self.tif_out.name

        ros_cmd = (
            f"ros2 run {self.cfg.geotiff_pkg} {self.cfg.geotiff_exec} --ros-args "
            f"-p input_ply:='{ply_path}' "
            f"-p output_tif:='{self.tif_out}' "
            f"-p resolution:={self.cfg.geotiff_resolution} "
            f"-p margin_m:={self.cfg.geotiff_margin_m} "
            f"-p occ_threshold:={self.cfg.geotiff_occ_threshold} "
            f"-p dilate_cells:={self.cfg.geotiff_dilate_cells} "
            f"-p start_x:={self.cfg.geotiff_start_x} "
            f"-p start_y:={self.cfg.geotiff_start_y} "
            f"-p label_text:='{label}'"
        )
        if poi_markers_csv and poi_markers_csv.exists():
            ros_cmd += f" -p poi_csv:='{poi_markers_csv}'"
        if path_csv and path_csv.exists() and path_csv.stat().st_size > 10:
            ros_cmd += f" -p path_csv:='{path_csv}'"

        cmd = (
            f"source /opt/ros/humble/setup.bash && "
            f"source '{self.cfg.ws_setup}' && "
            f"{ros_cmd}"
        )

        self.get_logger().info("Running GeoTIFF exporter...")
        self.get_logger().info(f"  input_ply : {ply_path}")
        self.get_logger().info(f"  output_tif: {self.tif_out}")

        with open(log_path, "w", buffering=1) as logf:
            p = subprocess.run(["bash", "-lc", cmd], stdout=logf, stderr=subprocess.STDOUT)

        if p.returncode != 0:
            # 로그 tail 같이 보여주기
            tail = ""
            try:
                with open(log_path, "r", encoding="utf-8", errors="ignore") as f:
                    tail = "".join(f.readlines()[-80:])
            except Exception:
                pass
            raise RuntimeError(f"GeoTIFF exporter failed (code={p.returncode}). Log: {log_path}\n{tail}")

        if not self.tif_out.exists():
            raise RuntimeError(f"GeoTIFF output not found: {self.tif_out}")

        self.get_logger().info(f"GeoTIFF OK: {self.tif_out}")

    def _reset_runtime(self):
        self.is_running = False
        self.proc_colorizer = None
        self.proc_fastlivo = None
        self.start_dt = None
        self.run_id = None
        self.tif_out = None
        self._poi_list = []
        self._poi_keys = set()
        self._path_points = []


def main():
    rclpy.init()
    cfg = AppConfig()

    if not Path(cfg.ws_setup).exists():
        print(f"[WARN] ws_setup not found: {cfg.ws_setup}", file=sys.stderr)
    if not Path(cfg.fastlivo_root).exists():
        print(f"[WARN] fastlivo_root not found: {cfg.fastlivo_root}", file=sys.stderr)

    node = FastLivoExportOrchestrator(cfg)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node.is_running:
            node.stop_and_export()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
