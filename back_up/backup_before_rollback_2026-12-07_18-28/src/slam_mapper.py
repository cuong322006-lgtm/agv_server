import cv2
import numpy as np
import math
import base64
import time
import json
import os
from collections import deque


class SLAMMapper:
    def __init__(self, map_size=520, max_range_mm=6000, calib_path=None):
        self.map_size = map_size
        self.max_range_mm = max_range_mm  # Mở full phạm vi 6.0m (đường kính 12m 360 độ)
        self.scale = (map_size // 2) / max_range_mm

        # Mảng lưu khoảng cách thực tế của 360 góc (0..359 độ) từ mắt thần YDLidar X2
        # Mặc định mở full max_range_mm (Không có tường biên đóng khung)
        self.polar_dist_mm = np.full(360, float(self.max_range_mm), dtype=np.float32)
        self.polar_updated_at = np.zeros(360, dtype=np.float64)
        # Mảng khoảng cách theo hệ tọa độ gắn trên thân xe (không bị lệch bởi Odometry xoay)
        self.body_polar_dist_mm = np.full(360, float(self.max_range_mm), dtype=np.float32)
        self.body_polar_updated_at = np.zeros(360, dtype=np.float64)

        self.total_packets = 0
        self.last_hw_scan_time = 0.0
        self.last_s3_seen_time = 0.0
        self.s3_connected = False

        # Trạng thái vị trí xe AGV trên bản đồ
        self.robot_x_mm = 0.0
        self.robot_y_mm = 0.0
        self.robot_theta_deg = 0.0
        self.lidar_mount_offset_deg = 5.0  # Góc bù hướng lắp YDLidar X2 mặc định khớp đầu xe (theo ảnh đã căn chỉnh)
        # Kích thước thực tế thân xe AGV (25cm x 35cm) và vị trí đặt YDLidar X2 (góc đầu xe bên phải)
        self.car_width_mm = 250.0
        self.car_length_mm = 350.0
        self.lidar_inset_front_mm = 25.0
        self.lidar_inset_right_mm = 25.0
        self.ultrasonic_mm = 0
        self.last_ultrasonic_time = 0.0
        self.ultrasonic_history = deque(maxlen=60)

        # Trạng thái Trạm Định Vị Kho Di Động (Wi-Fi FTM 802.11mc + BLE Beacon - Bán kính 2m)
        self.beacon_calib_path = calib_path or os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "beacon_calib.json",
        )
        self.beacon_zone_id = 1
        self.beacon_dist_cm = 0
        self.beacon_rssi = 0
        self.beacon_in_zone = False
        self.beacon_src_mode = 0  # 0=None, 1=BLE, 2=FTM, 3=FTM+BLE
        self.zone_radius_cm = 200
        self.last_beacon_time = 0.0
        self.zone_center_mm = None
        self.auto_search_state = "IDLE"
        self.auto_search_target = ""

        # Bộ lọc chống nhảy sóng BLE & hiệu chuẩn 2 điểm (1m, 2m)
        self.beacon_tx_power_1m = -59.0
        self.beacon_path_loss_n = 2.4
        self.beacon_calib_rssi_1m = None
        self.beacon_calib_rssi_2m = None
        self.beacon_rssi_window = deque(maxlen=9)
        self.beacon_rssi_filtered = None
        self.beacon_dist_filtered_cm = 0.0
        self.beacon_hysteresis_cm = 20
        self.beacon_out_streak = 0
        self.beacon_ftm_offset_cm = 0.0
        self.beacon_ftm_raw_cm = 0.0
        self.beacon_ftm_window = deque(maxlen=5)
        self.is_robot_moving = False
        self.last_motion_time = 0.0
        self._load_beacon_calibration()

        self.last_command = "X (Dang cho lenh)"
        self.gripper_active = False
        self.trajectory = [(0.0, 0.0)]

        # Góc kim quét Radar xoay 360 độ liên tục
        self.sweep_angle_deg = 0.0
        self.last_render_time = time.time()

        print("[*] Radar SLAM 360° Thuần Phần Cứng YDLidar X2 (Full-Range 6m) đã khởi tạo.")

    def notify_s3_heartbeat(self):
        self.last_s3_seen_time = time.time()
        self.s3_connected = True

    def rotate_lidar_offset(self, delta_deg: float) -> float:
        self.lidar_mount_offset_deg = (self.lidar_mount_offset_deg + delta_deg) % 360.0
        print(f"[*] [SLAM] Da xoay goc bu huong dau xe Lidar thanh: {self.lidar_mount_offset_deg:.0f} deg")
        return self.lidar_mount_offset_deg

    def update_ultrasonic(self, dist_mm: int):
        self.ultrasonic_mm = int(dist_mm)
        self.last_ultrasonic_time = time.time()
        self.ultrasonic_history.append(self.ultrasonic_mm)

    def _load_beacon_calibration(self):
        try:
            if not os.path.exists(self.beacon_calib_path):
                return
            with open(self.beacon_calib_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            if isinstance(data, dict):
                self.beacon_tx_power_1m = float(data.get("tx_power_1m", -59.0))
                self.beacon_path_loss_n = float(data.get("path_loss_n", 2.4))
                c1 = data.get("calib_rssi_1m")
                c2 = data.get("calib_rssi_2m")
                self.beacon_calib_rssi_1m = float(c1) if c1 is not None else None
                self.beacon_calib_rssi_2m = float(c2) if c2 is not None else None
                self.beacon_ftm_offset_cm = float(data.get("ftm_offset_cm", 0.0))
        except Exception as e:
            print(f"[!] [BEACON-CALIB] Khong the doc file hieu chuan: {e}")

    def _save_beacon_calibration(self):
        try:
            data = {
                "tx_power_1m": round(float(self.beacon_tx_power_1m), 2),
                "path_loss_n": round(float(self.beacon_path_loss_n), 2),
                "calib_rssi_1m": self.beacon_calib_rssi_1m,
                "calib_rssi_2m": self.beacon_calib_rssi_2m,
                "ftm_offset_cm": round(float(self.beacon_ftm_offset_cm), 1),
            }
            with open(self.beacon_calib_path, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
        except Exception as e:
            print(f"[!] [BEACON-CALIB] Khong the luu file hieu chuan: {e}")

    def _clamp_beacon_distance(self, target_cm: float, max_step_cm: float) -> int:
        if self.beacon_dist_filtered_cm <= 0.0:
            self.beacon_dist_filtered_cm = target_cm
        else:
            delta = max(-max_step_cm, min(max_step_cm, target_cm - self.beacon_dist_filtered_cm))
            self.beacon_dist_filtered_cm += delta
        return int(round(self.beacon_dist_filtered_cm))

    def _recompute_ble_distance_now(self):
        if self.beacon_rssi_filtered is None:
            return
        raw_dist_m = 10.0 ** ((self.beacon_tx_power_1m - self.beacon_rssi_filtered) / (10.0 * self.beacon_path_loss_n))
        raw_dist_cm = max(15.0, min(1000.0, raw_dist_m * 100.0))
        self.beacon_dist_filtered_cm = raw_dist_cm
        self.beacon_dist_cm = int(round(raw_dist_cm))
        self.beacon_in_zone = bool(0 < self.beacon_dist_cm <= self.zone_radius_cm)
        self.beacon_out_streak = 0

    def _is_robot_actively_moving(self, now: float) -> bool:
        if self.is_robot_moving and (now - self.last_motion_time) < 1.5:
            return True
        if self.last_motion_time > 0.0 and (now - self.last_motion_time) < 3.0:
            return True
        return False

    def update_beacon(self, zone_id: int, dist_cm: int, rssi_dbm: int, in_zone: bool, src_mode: int):
        now = time.time()
        prev_ts = self.last_beacon_time
        was_in_zone = self.beacon_in_zone

        if prev_ts == 0.0 or (now - prev_ts) > 4.0:
            self.beacon_rssi_window.clear()
            self.beacon_rssi_filtered = None
            self.beacon_dist_filtered_cm = 0.0
            self.beacon_out_streak = 0
            self.beacon_ftm_window.clear()
            self.beacon_ftm_raw_cm = 0.0

        dt = max(0.05, min(1.0, now - prev_ts)) if prev_ts > 0.0 else 0.25
        moving = self._is_robot_actively_moving(now)
        self.beacon_zone_id = int(zone_id)
        self.beacon_src_mode = int(src_mode)

        if int(src_mode) == 1 and int(rssi_dbm) < 0:
            self.beacon_rssi_window.append(float(rssi_dbm))
            win = list(self.beacon_rssi_window)
            recent_med = float(np.median(win[-4:]))
            long_med = float(np.median(win))

            if self.beacon_rssi_filtered is None:
                self.beacon_rssi_filtered = recent_med

            trend_shift = abs(recent_med - self.beacon_rssi_filtered) >= 2.2
            if moving or trend_shift:
                rssi_delta = max(-4.5, min(5.0, recent_med - self.beacon_rssi_filtered))
                self.beacon_rssi_filtered += 0.65 * rssi_delta
                raw_dist_m = 10.0 ** ((self.beacon_tx_power_1m - self.beacon_rssi_filtered) / (10.0 * self.beacon_path_loss_n))
                raw_dist_cm = max(15.0, min(1000.0, raw_dist_m * 100.0))
                self.beacon_dist_cm = self._clamp_beacon_distance(raw_dist_cm, 220.0 * dt)
            else:
                diff_rssi = long_med - self.beacon_rssi_filtered
                if abs(diff_rssi) >= 1.6:
                    self.beacon_rssi_filtered += max(-1.5, min(2.0, 0.20 * diff_rssi))
                raw_dist_m = 10.0 ** ((self.beacon_tx_power_1m - self.beacon_rssi_filtered) / (10.0 * self.beacon_path_loss_n))
                raw_dist_cm = max(15.0, min(1000.0, raw_dist_m * 100.0))
                if self.beacon_dist_filtered_cm <= 0.0:
                    self.beacon_dist_filtered_cm = raw_dist_cm
                elif abs(raw_dist_cm - self.beacon_dist_filtered_cm) >= 15.0:
                    self._clamp_beacon_distance(raw_dist_cm, 40.0 * dt)
                self.beacon_dist_cm = int(round(self.beacon_dist_filtered_cm / 5.0) * 5)

            self.beacon_rssi = int(round(self.beacon_rssi_filtered))
        else:
            self.beacon_rssi = int(rssi_dbm)
            if int(dist_cm) > 0:
                self.beacon_ftm_window.append(float(dist_cm))
                med_raw = float(np.median(list(self.beacon_ftm_window)))
                self.beacon_ftm_raw_cm = med_raw
                corrected_cm = max(10.0, min(1000.0, med_raw - self.beacon_ftm_offset_cm))
                if moving or self.beacon_dist_filtered_cm <= 0.0 or abs(corrected_cm - self.beacon_dist_filtered_cm) >= 35.0:
                    self.beacon_dist_cm = self._clamp_beacon_distance(corrected_cm, 240.0 * dt)
                else:
                    if abs(corrected_cm - self.beacon_dist_filtered_cm) >= 15.0:
                        self._clamp_beacon_distance(corrected_cm, 40.0 * dt)
                    self.beacon_dist_cm = int(round(self.beacon_dist_filtered_cm / 5.0) * 5)
            else:
                self.beacon_dist_filtered_cm = 0.0
                self.beacon_dist_cm = 0

        if self.beacon_dist_cm <= 0:
            self.beacon_in_zone = False
            self.beacon_out_streak = 0
        elif self.beacon_dist_cm <= self.zone_radius_cm:
            self.beacon_in_zone = True
            self.beacon_out_streak = 0
        elif self.beacon_in_zone:
            if self.beacon_dist_cm > (self.zone_radius_cm + self.beacon_hysteresis_cm):
                self.beacon_out_streak += 1
                if self.beacon_out_streak >= 2:
                    self.beacon_in_zone = False
                    self.beacon_out_streak = 0
            else:
                self.beacon_out_streak = 0
        else:
            self.beacon_in_zone = False
            self.beacon_out_streak = 0

        self.last_beacon_time = now

        # Khi AGV vừa chạm ranh giới 2m lần đầu -> chốt tâm vùng kho ảo trên bản đồ SLAM để hiển thị trực quan
        if self.beacon_in_zone and (not was_in_zone or self.zone_center_mm is None) and self.beacon_dist_cm > 0:
            head_rad = math.radians(self.robot_theta_deg - 90.0)
            cx = self.robot_x_mm + (self.beacon_dist_cm * 10.0) * math.cos(head_rad)
            cy = self.robot_y_mm + (self.beacon_dist_cm * 10.0) * math.sin(head_rad)
            self.zone_center_mm = (cx, cy)

    def calibrate_beacon_point(self, distance_m: float) -> dict:
        now = time.time()
        d = round(float(distance_m), 1)
        if (now - self.last_beacon_time) < 4.0 and self.beacon_src_mode in (2, 3) and self.beacon_ftm_raw_cm > 0:
            if abs(d - 1.0) >= 0.05 and abs(d - 2.0) >= 0.05:
                return {"success": False, "message": "Chỉ hỗ trợ hiệu chuẩn tại mốc 1.0m hoặc 2.0m."}
            self.beacon_ftm_offset_cm = round(float(self.beacon_ftm_raw_cm) - d * 100.0, 1)
            self.beacon_dist_filtered_cm = d * 100.0
            self.beacon_dist_cm = int(round(d * 100.0))
            self.beacon_in_zone = bool(self.beacon_dist_cm <= self.zone_radius_cm)
            self.beacon_out_streak = 0
            self._save_beacon_calibration()
            return {
                "success": True,
                "mode": "FTM",
                "ftm_offset_cm": self.beacon_ftm_offset_cm,
                "ftm_raw_cm": int(round(self.beacon_ftm_raw_cm)),
                "message": f"Đã chuẩn FTM mốc {d:.0f}m | Raw={self.beacon_ftm_raw_cm/100:.2f}m -> Offset={self.beacon_ftm_offset_cm:+.1f} cm",
            }

        if (now - self.last_beacon_time) >= 4.0 or self.beacon_rssi_filtered is None:
            return {
                "success": False,
                "message": "Chưa nhận được sóng FTM/BLE ổn định từ Trạm Beacon để hiệu chuẩn.",
            }
        curr_rssi = round(float(self.beacon_rssi_filtered), 1)
        if abs(d - 1.0) < 0.05:
            self.beacon_calib_rssi_1m = curr_rssi
            self.beacon_tx_power_1m = curr_rssi
            if self.beacon_calib_rssi_2m is not None and (self.beacon_calib_rssi_1m - self.beacon_calib_rssi_2m) >= 2.0:
                n_val = (self.beacon_calib_rssi_1m - self.beacon_calib_rssi_2m) / (10.0 * math.log10(2.0))
                self.beacon_path_loss_n = round(max(1.6, min(4.5, n_val)), 2)
        elif abs(d - 2.0) < 0.05:
            self.beacon_calib_rssi_2m = curr_rssi
            if self.beacon_calib_rssi_1m is not None and (self.beacon_calib_rssi_1m - self.beacon_calib_rssi_2m) >= 2.0:
                n_val = (self.beacon_calib_rssi_1m - self.beacon_calib_rssi_2m) / (10.0 * math.log10(2.0))
                self.beacon_path_loss_n = round(max(1.6, min(4.5, n_val)), 2)
            else:
                self.beacon_tx_power_1m = round(curr_rssi + 10.0 * self.beacon_path_loss_n * math.log10(2.0), 1)
        else:
            return {"success": False, "message": "Chỉ hỗ trợ hiệu chuẩn tại mốc 1.0m hoặc 2.0m."}

        self._recompute_ble_distance_now()
        self._save_beacon_calibration()
        note = ""
        if (
            self.beacon_calib_rssi_1m is not None
            and self.beacon_calib_rssi_2m is not None
            and (self.beacon_calib_rssi_1m - self.beacon_calib_rssi_2m) < 2.0
        ):
            note = " (Lưu ý: RSSI 1m yếu hơn 2m do che khung xe -> giữ n mặc định và suy Tx từ mốc 2m)"
        return {
            "success": True,
            "message": f"Đã lưu mốc {d:.0f}m ({curr_rssi:.1f} dBm) | Tx(1m)={self.beacon_tx_power_1m:.1f} dBm, n={self.beacon_path_loss_n:.2f}{note}",
            "tx_power_1m": self.beacon_tx_power_1m,
            "path_loss_n": self.beacon_path_loss_n,
            "rssi": curr_rssi,
        }

    def reset_beacon_calibration(self) -> dict:
        self.beacon_tx_power_1m = -59.0
        self.beacon_path_loss_n = 2.4
        self.beacon_calib_rssi_1m = None
        self.beacon_calib_rssi_2m = None
        self.beacon_ftm_offset_cm = 0.0
        if (time.time() - self.last_beacon_time) < 4.0:
            if self.beacon_src_mode in (2, 3) and self.beacon_ftm_raw_cm > 0:
                corrected = max(10.0, min(1000.0, float(self.beacon_ftm_raw_cm)))
                self.beacon_dist_filtered_cm = corrected
                self.beacon_dist_cm = int(round(corrected))
                self.beacon_in_zone = bool(0 < self.beacon_dist_cm <= self.zone_radius_cm)
                self.beacon_out_streak = 0
            elif self.beacon_rssi_filtered is not None:
                self._recompute_ble_distance_now()
        self._save_beacon_calibration()
        return {
            "success": True,
            "message": "Đã đặt lại hiệu chuẩn Beacon về mặc định (FTM Offset=0 cm | Tx=-59.0 dBm, n=2.40).",
            "tx_power_1m": self.beacon_tx_power_1m,
            "path_loss_n": self.beacon_path_loss_n,
            "ftm_offset_cm": self.beacon_ftm_offset_cm,
        }

    def get_beacon_status(self) -> dict:
        now = time.time()
        online = (now - self.last_beacon_time) < 4.0 and self.beacon_dist_cm > 0
        mode_names = {0: "NONE", 1: "BLE", 2: "FTM", 3: "FTM+BLE"}
        return {
            "online": online,
            "zone_id": self.beacon_zone_id,
            "dist_cm": self.beacon_dist_cm if online else 0,
            "dist_m": round(self.beacon_dist_cm / 100.0, 2) if online else 0.0,
            "rssi": self.beacon_rssi if online else 0,
            "in_zone": bool(self.beacon_in_zone and online),
            "radius_cm": self.zone_radius_cm,
            "mode": mode_names.get(self.beacon_src_mode, "NONE") if online else "OFFLINE",
            "search_state": self.auto_search_state,
            "search_target": self.auto_search_target,
            "tx_power_1m": self.beacon_tx_power_1m,
            "path_loss_n": self.beacon_path_loss_n,
            "calib_rssi_1m": self.beacon_calib_rssi_1m,
            "calib_rssi_2m": self.beacon_calib_rssi_2m,
            "ftm_offset_cm": round(self.beacon_ftm_offset_cm, 1),
            "ftm_raw_cm": int(round(self.beacon_ftm_raw_cm)) if online else 0,
        }

    def get_front_obstacle_mm(self, half_angle_deg: int = 38, max_age_s: float = 0.45) -> float:
        """Trả về khoảng cách vật cản gần nhất trong hành lang phía trước đầu xe (HC-SR05 + Lidar thân xe)."""
        now = time.time()
        min_d = float(self.max_range_mm)
        if (now - self.last_ultrasonic_time) < 1.0 and 15 < self.ultrasonic_mm < min_d:
            min_d = float(self.ultrasonic_mm)
        if (now - self.last_hw_scan_time) < 1.5:
            for offset in range(-half_angle_deg, half_angle_deg + 1):
                b = offset % 360
                if (now - self.body_polar_updated_at[b]) < max_age_s:
                    d = float(self.body_polar_dist_mm[b])
                    if 40 < d < min_d:
                        # Kiểm tra vật cản có nằm trong hành lang bề rộng xe (~±190mm) hoặc góc trực diện (±22°)
                        lateral_mm = abs(d * math.sin(math.radians(offset)))
                        if abs(offset) <= 22 or lateral_mm <= 190.0:
                            min_d = d
        return min_d

    def get_sector_clearances(self, max_age_s: float = 0.5) -> dict:
        """Đo khoảng trống an toàn 4 hướng (Trước / Trái / Phải / Sau) theo hệ tọa độ thân xe."""
        now = time.time()

        def _min_sector(start_deg: int, end_deg: int) -> float:
            best = float(self.max_range_mm)
            if (now - self.last_hw_scan_time) >= 1.5:
                return best
            for deg in range(start_deg, end_deg + 1):
                b = deg % 360
                if (now - self.body_polar_updated_at[b]) < max_age_s:
                    d = float(self.body_polar_dist_mm[b])
                    if 40 < d < best:
                        best = d
            return best

        return {
            "front_mm": self.get_front_obstacle_mm(max_age_s=max_age_s),
            "left_mm": _min_sector(-105, -35),
            "right_mm": _min_sector(35, 105),
            "rear_mm": _min_sector(150, 210),
        }

    def get_ai_state_vector(self, prev_cmd: str = "X", prev_beacon_dist_cm: float = None) -> np.ndarray:
        """Trả về vector trạng thái chuẩn hóa 45 chiều (36 tia Lidar + Sonar + Beacon + lệnh trước)."""
        now = time.time()
        feats = []

        # 0..35: 36 sector Lidar thân xe (mỗi sector 10 độ, 3000mm = 1.0)
        hw_fresh = (now - self.last_hw_scan_time) < 1.5
        for i in range(36):
            center = i * 10
            min_d = 3000.0
            if hw_fresh:
                for offset in range(-5, 5):
                    b = (center + offset) % 360
                    if (now - self.body_polar_updated_at[b]) < 1.2:
                        d = float(self.body_polar_dist_mm[b])
                        if 40.0 < d < min_d:
                            min_d = d
            feats.append(max(0.0, min(1.0, min_d / 3000.0)))

        # 36: Siêu âm HC-SR05 chuẩn hóa (0..3000mm -> 0..1)
        if (now - self.last_ultrasonic_time) < 1.5 and 15 < self.ultrasonic_mm < 3000:
            feats.append(max(0.0, min(1.0, float(self.ultrasonic_mm) / 3000.0)))
        else:
            feats.append(1.0)

        # 37..40: Trạng thái Trạm Beacon (online, dist_norm, delta_norm, in_zone)
        b_stat = self.get_beacon_status()
        online = 1.0 if b_stat["online"] else 0.0
        dist_norm = min(float(b_stat["dist_cm"]), 1000.0) / 1000.0 if b_stat["online"] else 1.0
        if b_stat["online"] and prev_beacon_dist_cm is not None and prev_beacon_dist_cm > 0:
            delta_norm = max(-1.0, min(1.0, (float(b_stat["dist_cm"]) - float(prev_beacon_dist_cm)) / 100.0))
        else:
            delta_norm = 0.0
        in_zone = 1.0 if b_stat["in_zone"] else 0.0
        feats.extend([online, dist_norm, delta_norm, in_zone])

        # 41..44: One-hot lệnh trước đó (W, A, D, S)
        prev = (prev_cmd or "X").strip().upper()
        feats.extend([1.0 if prev == k else 0.0 for k in ("W", "A", "D", "S")])

        return np.array(feats, dtype=np.float32)

    def apply_control_command(self, cmd: str):
        self.last_s3_seen_time = time.time()
        self.s3_connected = True
        cmd = (cmd or "").strip().upper()
        if not cmd:
            return

        if cmd in ('W', 'S', 'A', 'D', 'Q', 'E', '1', '2', '3', '4'):
            self.is_robot_moving = True
            self.last_motion_time = time.time()
        elif cmd in ('X', 'G'):
            self.is_robot_moving = False

        # Giữ bản đồ ở chế độ Robot-Centric (Heading-Up) cố định, không cộng dồn sai số Odometry ảo làm trôi/lệch bản đồ
        if cmd == 'W':
            self.last_command = "W - TIEN LEN"
        elif cmd == 'S':
            self.last_command = "S - LUI LAI"
        elif cmd == 'A':
            self.last_command = "A - XOAY TRAI"
        elif cmd == 'D':
            self.last_command = "D - XOAY PHAI"
        elif cmd == 'Q':
            self.last_command = "Q - DI NGANG TRAI"
        elif cmd == 'E':
            self.last_command = "E - DI NGANG PHAI"
        elif cmd == '1':
            self.last_command = "W+A - TIEN CUA TRAI"
        elif cmd == '2':
            self.last_command = "W+D - TIEN CUA PHAI"
        elif cmd == '3':
            self.last_command = "S+A - LUI CUA TRAI"
        elif cmd == '4':
            self.last_command = "S+D - LUI CUA PHAI"
        elif cmd == 'G':
            self.gripper_active = not self.gripper_active
            state_str = "DANG GAP" if self.gripper_active else "MO TAY GAP"
            self.last_command = f"G - {state_str}"
        elif cmd == 'X':
            self.last_command = "X - DUNG XE"

    def update_scan(self, points):
        """
        Chỉ cập nhật 100% từ dữ liệu tia Laser thật của YDLidar X2!
        Vật cản cách bao nhiêu mét thì đường biên Radar co đúng về vòng tròn khoảng cách đó.
        """
        if not points:
            return

        now = time.time()
        self.total_packets += 1
        self.last_hw_scan_time = now
        self.last_s3_seen_time = now
        self.s3_connected = True

        for angle_deg, dist_mm in points:
            if dist_mm <= 40:
                continue

            body_angle = (angle_deg + self.lidar_mount_offset_deg) % 360.0
            body_bucket = int(round(body_angle)) % 360
            world_angle = (body_angle + self.robot_theta_deg) % 360.0
            bucket = int(round(world_angle)) % 360

            if dist_mm >= self.max_range_mm:
                self.polar_dist_mm[bucket] = float(self.max_range_mm)
                self.polar_updated_at[bucket] = now
                self.body_polar_dist_mm[body_bucket] = float(self.max_range_mm)
                self.body_polar_updated_at[body_bucket] = now
            else:
                old_d = float(self.body_polar_dist_mm[body_bucket])
                old_t = float(self.body_polar_updated_at[body_bucket])
                if (now - old_t) < 0.7 and old_d < self.max_range_mm * 0.96 and abs(dist_mm - old_d) < 250.0:
                    smoothed_d = 0.65 * float(dist_mm) + 0.35 * old_d
                else:
                    smoothed_d = float(dist_mm)

                self.polar_dist_mm[bucket] = smoothed_d
                self.polar_updated_at[bucket] = now
                self.body_polar_dist_mm[body_bucket] = smoothed_d
                self.body_polar_updated_at[body_bucket] = now
                # Làm liền đường biên giữa 2 tia kế cận (±1 độ)
                b_prev = (bucket - 1) % 360
                b_next = (bucket + 1) % 360
                if now - self.polar_updated_at[b_prev] > 0.15:
                    self.polar_dist_mm[b_prev] = smoothed_d
                if now - self.polar_updated_at[b_next] > 0.15:
                    self.polar_dist_mm[b_next] = smoothed_d
                bb_prev = (body_bucket - 1) % 360
                bb_next = (body_bucket + 1) % 360
                if now - self.body_polar_updated_at[bb_prev] > 0.15:
                    self.body_polar_dist_mm[bb_prev] = smoothed_d
                if now - self.body_polar_updated_at[bb_next] > 0.15:
                    self.body_polar_dist_mm[bb_next] = smoothed_d

    def reset_map(self):
        self.polar_dist_mm.fill(float(self.max_range_mm))
        self.polar_updated_at.fill(0.0)
        self.body_polar_dist_mm.fill(float(self.max_range_mm))
        self.body_polar_updated_at.fill(0.0)
        self.robot_x_mm = 0.0
        self.robot_y_mm = 0.0
        self.robot_theta_deg = 0.0
        self.trajectory = [(0.0, 0.0)]
        self.zone_center_mm = None
        self.last_command = "R - DA XOA BAN DO"

    def get_map_base64(self):
        now = time.time()
        dt = max(0.01, min(0.2, now - self.last_render_time))
        self.last_render_time = now

        # Kim quét Radar xoay 300 độ/giây
        self.sweep_angle_deg = (self.sweep_angle_deg + 300.0 * dt) % 360.0

        # Giải phóng các tia cũ dựa theo mốc quét cuối cùng (last_hw_scan_time) thay vì đồng hồ thực:
        # khi mạng lag hoặc ESP32-S3 quét BLE/FTM bị khựng 1-5s, toàn bộ bản đồ vẫn giữ ổn định, không bị chớp xóa trắng!
        if self.last_hw_scan_time > 0:
            if (now - self.last_hw_scan_time) > 6.0:
                self.body_polar_dist_mm.fill(float(self.max_range_mm))
                self.body_polar_updated_at.fill(0.0)
            else:
                stale_body_mask = (self.body_polar_updated_at > 0) & (
                    (self.last_hw_scan_time - self.body_polar_updated_at) > 1.8
                )
                self.body_polar_dist_mm[stale_body_mask] = float(self.max_range_mm)

        vis_map = np.full((self.map_size, self.map_size, 3), (28, 34, 40), dtype=np.uint8)
        # Tâm bản đồ chính là vị trí đặt YDLidar X2 (góc đầu xe bên phải), khóa chế độ Heading-Up
        lx, ly = self.map_size // 2, self.map_size // 2

        # Nội suy lấp khe hở nhỏ 1-2 độ trên bản sao hiển thị để đường tường không bắn tia gai nhấp nháy
        max_valid = self.max_range_mm * 0.96
        render_dists = self.body_polar_dist_mm.copy()
        for deg in range(360):
            if render_dists[deg] >= max_valid:
                d_left = None
                for step in (-1, -2):
                    val = float(self.body_polar_dist_mm[(deg + step) % 360])
                    if val < max_valid:
                        d_left = val
                        break
                d_right = None
                for step in (1, 2):
                    val = float(self.body_polar_dist_mm[(deg + step) % 360])
                    if val < max_valid:
                        d_right = val
                        break
                if d_left is not None and d_right is not None and abs(d_left - d_right) < 350.0:
                    render_dists[deg] = 0.5 * (d_left + d_right)

        # 1. Tính đa giác Đường Biên Radar 360 độ theo hệ tọa độ thân xe
        contour_pts = []
        obstacle_pts = []
        obstacle_count = 0

        for deg in range(360):
            rad = math.radians(deg - 90.0)
            d_disp = float(render_dists[deg])
            px = int(lx + d_disp * self.scale * math.cos(rad))
            py = int(ly + d_disp * self.scale * math.sin(rad))
            contour_pts.append([px, py])

            d_real = float(self.body_polar_dist_mm[deg])
            if d_real < max_valid:
                obstacle_count += 1
                rx_pt = int(lx + d_real * self.scale * math.cos(rad))
                ry_pt = int(ly + d_real * self.scale * math.sin(rad))
                obstacle_pts.append((rx_pt, ry_pt))

        if len(contour_pts) == 360:
            poly_arr = np.array([contour_pts], dtype=np.int32)
            overlay = vis_map.copy()
            cv2.fillPoly(overlay, poly_arr, (65, 95, 75))
            cv2.addWeighted(overlay, 0.45, vis_map, 0.55, 0, vis_map)
            cv2.polylines(vis_map, poly_arr, True, (180, 240, 100), 1, cv2.LINE_AA)

        # 2. Vẽ lưới góc 30 độ và các vòng tròn khoảng cách (1m -> 5m) đồng tâm tại Lidar (lx, ly)
        for deg_line in range(0, 360, 30):
            rad_l = math.radians(deg_line - 90.0)
            gx = int(lx + (self.map_size // 2) * math.cos(rad_l))
            gy = int(ly + (self.map_size // 2) * math.sin(rad_l))
            cv2.line(vis_map, (lx, ly), (gx, gy), (50, 60, 70), 1)

        for r_meter in range(1, int(self.max_range_mm // 1000) + 1):
            r_pix = int(r_meter * 1000 * self.scale)
            cv2.circle(vis_map, (lx, ly), r_pix, (85, 105, 115), 1, cv2.LINE_AA)
            cv2.putText(vis_map, f"{r_meter}m", (lx + 4, ly - r_pix + 13),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, (160, 190, 200), 1, cv2.LINE_AA)

        # 3. Vẽ các điểm Vật Cản thực tế từ tia Laser YDLidar X2 (màu đỏ tươi)
        for (px, py) in obstacle_pts:
            if 0 <= px < self.map_size and 0 <= py < self.map_size:
                cv2.circle(vis_map, (px, py), 3, (0, 50, 255), -1, cv2.LINE_AA)

        # 4. Kim quét Radar xoay 360 độ từ tâm Lidar
        sweep_rad = math.radians(self.sweep_angle_deg - 90.0)
        sx = int(lx + (self.map_size * 0.48) * math.cos(sweep_rad))
        sy = int(ly + (self.map_size * 0.48) * math.sin(sweep_rad))
        cv2.line(vis_map, (lx, ly), (sx, sy), (0, 255, 120), 2, cv2.LINE_AA)

        # 4b. Vẽ vòng cự ly Trạm Định Vị Kho ESP32-S3 đồng tâm xe (không trôi khỏi khung bản đồ)
        beacon_active = (now - self.last_beacon_time) < 4.0 and self.beacon_dist_cm > 0
        if beacon_active:
            br_pix = min(int((self.beacon_dist_cm * 10.0) * self.scale), (self.map_size // 2) - 8)
            zone_col = (0, 255, 220) if self.beacon_in_zone else (0, 180, 255)
            if br_pix > 10:
                cv2.circle(vis_map, (lx, ly), br_pix, zone_col, 1, cv2.LINE_AA)
                cv2.putText(vis_map, f"Z{self.beacon_zone_id}: {self.beacon_dist_cm/100:.2f}m",
                            (lx + 6, max(66, ly - br_pix + 14)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.38, zone_col, 1, cv2.LINE_AA)

        # 5. Vẽ khung chữ nhật thân xe AGV theo đúng tỷ lệ 25x35cm (Lidar đặt ở góc đầu xe bên phải)
        x_right = int(round(lx + self.lidar_inset_right_mm * self.scale))
        x_left = int(round(lx - (self.car_width_mm - self.lidar_inset_right_mm) * self.scale))
        y_front = int(round(ly - self.lidar_inset_front_mm * self.scale))
        y_rear = int(round(ly + (self.car_length_mm - self.lidar_inset_front_mm) * self.scale))

        car_fill = (180, 50, 200) if self.gripper_active else (40, 150, 60)
        car_overlay = vis_map.copy()
        cv2.rectangle(car_overlay, (x_left, y_front), (x_right, y_rear), car_fill, -1)
        cv2.addWeighted(car_overlay, 0.55, vis_map, 0.45, 0, vis_map)
        cv2.rectangle(vis_map, (x_left, y_front), (x_right, y_rear), (255, 255, 255), 1, cv2.LINE_AA)
        # Tô sáng cạnh cản trước đầu xe
        cv2.line(vis_map, (x_left, y_front), (x_right, y_front), (0, 255, 180), 2, cv2.LINE_AA)

        # Điểm đặt YDLidar X2 (góc đầu xe bên phải) & mũi tên chỉ hướng tiến thẳng (0°) từ Lidar
        cv2.circle(vis_map, (lx, ly), 3, (0, 255, 120), -1, cv2.LINE_AA)
        cv2.circle(vis_map, (lx, ly), 4, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.arrowedLine(vis_map, (lx, ly), (lx, ly - 28), (100, 255, 100), 2, cv2.LINE_AA, tipLength=0.35)

        # Vẽ chùm tia Cảm biến Siêu âm HC-SR05 từ chính giữa cản trước xe
        us_active = (now - self.last_ultrasonic_time) < 2.5 and self.ultrasonic_mm > 0
        if us_active:
            front_mid_x = (x_left + x_right) // 2
            front_mid_y = y_front
            us_dist_pix = min(int(self.ultrasonic_mm * self.scale), self.map_size // 2)
            uy = max(0, front_mid_y - us_dist_pix)
            us_color = (0, 0, 255) if self.ultrasonic_mm <= 300 else (0, 220, 255)
            cv2.line(vis_map, (front_mid_x, front_mid_y), (front_mid_x, uy), us_color, 2, cv2.LINE_AA)
            cv2.circle(vis_map, (front_mid_x, uy), 4, us_color, -1, cv2.LINE_AA)

        # 6. Thanh trạng thái HUD báo rõ ràng đã nhận được tia Laser từ dây TX của Lidar hay chưa
        hw_active = (now - self.last_hw_scan_time) < 3.0
        s3_online = (now - self.last_s3_seen_time) < 6.0

        cv2.rectangle(vis_map, (0, 0), (self.map_size, 54), (18, 22, 28), -1)

        if hw_active:
            status_text = f"YDLidar X2 DANG QUET: {obstacle_count} diem can (Goi #{self.total_packets})"
            status_color = (50, 255, 120)
        elif s3_online:
            status_text = "ESP32-S3 ONLINE | CHUA CO TIN HIEU TU DAY TX CUA LIDAR!"
            status_color = (0, 200, 255)
        else:
            status_text = "Lidar: Waiting for ESP32-S3..."
            status_color = (80, 80, 255)

        cv2.putText(vis_map, status_text, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.44, status_color, 1, cv2.LINE_AA)

        us_str = f" | SieuAm: {self.ultrasonic_mm/10:.1f}cm" if us_active else ""
        if beacon_active:
            b_tag = "TRONG 2m" if self.beacon_in_zone else "NGOAI 2m"
            b_str = f" | Z{self.beacon_zone_id}:{self.beacon_dist_cm/100:.2f}m({b_tag})"
        else:
            b_str = ""
        pose_text = f"Lenh: {self.last_command}{us_str}{b_str}"
        cv2.putText(vis_map, pose_text, (10, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (210, 215, 220), 1, cv2.LINE_AA)

        ret, buffer = cv2.imencode('.jpg', vis_map, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if not ret:
            return None
        return base64.b64encode(buffer).decode('utf-8')

    def get_ultrasonic_map_base64(self):
        """
        Vẽ Bản đồ Radar chuyên biệt cho Cảm biến Siêu âm HC-SR05 phía trước mũi xe:
          - Nửa trên: Quạt Radar ±15° (tầm đo 0..200cm), chia vùng Đỏ (<=20cm Phanh), Vàng (<=50cm Cảnh báo), Xanh (An toàn).
          - Nửa dưới: Biểu đồ lịch sử khoảng cách thời gian thực (60 mẫu gần nhất) kèm đường ngưỡng phanh 20cm.
        """
        now = time.time()
        W, H = 520, 420
        canvas = np.full((H, W, 3), (22, 27, 34), dtype=np.uint8)

        us_online = (now - self.last_ultrasonic_time) < 3.0
        us_valid = us_online and self.ultrasonic_mm > 0
        dist_cm = self.ultrasonic_mm / 10.0 if us_valid else 0.0

        # ---- 1. KHU VỰC RADAR QUẠT SIÊU ÂM (y: 54..295) ----
        cx, cy = W // 2, 282
        max_cm = 200.0
        max_r = 212  # Bán kính tối đa trên ảnh cho 200cm

        # Tô nền quạt nền ±35° (khung tham chiếu)
        bg_overlay = canvas.copy()
        cv2.ellipse(bg_overlay, (cx, cy), (max_r, max_r), 0, -125, -55, (36, 48, 58), -1, cv2.LINE_AA)
        # Tô vùng nguy hiểm <= 20cm (màu đỏ mờ)
        r_20 = int((20.0 / max_cm) * max_r)
        r_50 = int((50.0 / max_cm) * max_r)
        cv2.ellipse(bg_overlay, (cx, cy), (r_50, r_50), 0, -125, -55, (30, 58, 70), -1, cv2.LINE_AA)
        cv2.ellipse(bg_overlay, (cx, cy), (r_20, r_20), 0, -125, -55, (35, 35, 95), -1, cv2.LINE_AA)
        cv2.addWeighted(bg_overlay, 0.55, canvas, 0.45, 0, canvas)

        # Vẽ các vòng cung khoảng cách: 20cm, 50cm, 100cm, 150cm, 200cm
        for cm_mark, col, thick in [
            (20,  (60, 60, 255), 2),
            (50,  (0, 200, 255), 1),
            (100, (95, 120, 130), 1),
            (150, (80, 105, 115), 1),
            (200, (95, 120, 130), 1),
        ]:
            r_px = int((cm_mark / max_cm) * max_r)
            cv2.ellipse(canvas, (cx, cy), (r_px, r_px), 0, -125, -55, col, thick, cv2.LINE_AA)
            lx = int(cx + r_px * math.cos(math.radians(-55)) + 6)
            ly = int(cy + r_px * math.sin(math.radians(-55)) + 4)
            label_txt = f"{cm_mark}cm (PHANH)" if cm_mark == 20 else f"{cm_mark}cm"
            cv2.putText(canvas, label_txt, (lx, ly), cv2.FONT_HERSHEY_SIMPLEX, 0.36, col, 1, cv2.LINE_AA)

        # Vẽ tia chia góc -30°, -15°, 0°, +15°, +30°
        for ang_deg in (-30, -15, 0, 15, 30):
            rad = math.radians(ang_deg - 90.0)
            tx = int(cx + max_r * math.cos(rad))
            ty = int(cy + max_r * math.sin(rad))
            line_col = (90, 130, 145) if abs(ang_deg) == 15 else (55, 70, 80)
            cv2.line(canvas, (cx, cy), (tx, ty), line_col, 1, cv2.LINE_AA)

        # Vẽ chùm sóng siêu âm thực tế HC-SR05 (±15°) & vạch vật cản
        if us_valid:
            clamped_cm = min(max(dist_cm, 2.0), max_cm)
            d_r = int((clamped_cm / max_cm) * max_r)
            if dist_cm <= 20.0:
                beam_col = (40, 40, 255)      # Đỏ đậm - Phanh cứng
                state_txt = "PHANH KHAN CAP (<=20cm)!"
            elif dist_cm <= 50.0:
                beam_col = (0, 210, 255)      # Vàng cam - Cảnh báo gần
                state_txt = "CANH BAO VAT CAN GAN"
            else:
                beam_col = (90, 255, 130)     # Xanh lá - An toàn
                state_txt = "AN TOAN"

            beam_ov = canvas.copy()
            cv2.ellipse(beam_ov, (cx, cy), (d_r, d_r), 0, -105, -75, beam_col, -1, cv2.LINE_AA)
            cv2.addWeighted(beam_ov, 0.40, canvas, 0.60, 0, canvas)

            # Vẽ cung vật cản nổi bật tại khoảng cách đo được
            cv2.ellipse(canvas, (cx, cy), (d_r, d_r), 0, -106, -74, beam_col, 4, cv2.LINE_AA)
            # Điểm tâm vật cản + nhãn khoảng cách lớn
            oy = cy - d_r
            cv2.circle(canvas, (cx, oy), 5, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.putText(canvas, f"{dist_cm:.1f} cm", (cx - 34, max(66, oy - 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, beam_col, 2, cv2.LINE_AA)
        else:
            beam_col = (120, 130, 145)
            state_txt = "NGOAI TAM DO (>2m)" if us_online else "CHO TIN HIEU ESP32-S3"

        # Vẽ biểu tượng mũi xe AGV + 2 mắt siêu âm HC-SR05 ở đáy Radar
        cv2.rectangle(canvas, (cx - 26, cy - 6), (cx + 26, cy + 14), (60, 190, 120), -1)
        cv2.rectangle(canvas, (cx - 26, cy - 6), (cx + 26, cy + 14), (220, 255, 230), 1)
        cv2.circle(canvas, (cx - 11, cy - 6), 5, (220, 230, 240), -1, cv2.LINE_AA)
        cv2.circle(canvas, (cx + 11, cy - 6), 5, (220, 230, 240), -1, cv2.LINE_AA)
        cv2.putText(canvas, "HC-SR05", (cx - 24, cy + 9), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (15, 25, 20), 1, cv2.LINE_AA)

        # ---- 2. BIỂU ĐỒ LỊCH SỬ KHOẢNG CÁCH THỜI GIAN THỰC (y: 306..410) ----
        gx1, gy1, gx2, gy2 = 18, 306, W - 18, H - 10
        cv2.rectangle(canvas, (gx1, gy1), (gx2, gy2), (16, 20, 26), -1)
        cv2.rectangle(canvas, (gx1, gy1), (gx2, gy2), (60, 75, 90), 1)

        # Đường ngưỡng phanh 20cm trên biểu đồ
        gh = gy2 - gy1 - 12
        y_20 = int(gy2 - 6 - (20.0 / max_cm) * gh)
        for dx in range(gx1 + 4, gx2 - 4, 12):
            cv2.line(canvas, (dx, y_20), (min(dx + 6, gx2 - 4), y_20), (60, 60, 240), 1)
        cv2.putText(canvas, "20cm", (gx1 + 4, y_20 - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (80, 90, 255), 1, cv2.LINE_AA)
        cv2.putText(canvas, "Lich su 60 mau (0-200cm)", (gx2 - 148, gy1 + 13),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.33, (140, 160, 175), 1, cv2.LINE_AA)

        hist = list(self.ultrasonic_history)
        if len(hist) >= 2:
            pts = []
            n_pts = len(hist)
            gw = gx2 - gx1 - 10
            for idx, val_mm in enumerate(hist):
                val_cm = min(max(val_mm / 10.0, 0.0), max_cm) if val_mm > 0 else max_cm
                px = int(gx1 + 5 + (idx / max(1, 59)) * gw)
                py = int(gy2 - 6 - (val_cm / max_cm) * gh)
                pts.append([px, py])
            pts_arr = np.array(pts, dtype=np.int32)
            cv2.polylines(canvas, [pts_arr], False, (0, 220, 255), 2, cv2.LINE_AA)
            # Chấm đỏ cho các điểm <= 20cm
            for idx, val_mm in enumerate(hist):
                if 0 < val_mm <= 200:
                    cv2.circle(canvas, tuple(pts[idx]), 3, (50, 50, 255), -1, cv2.LINE_AA)

        # ---- 3. THANH HUD TRẠNG THÁI TRÊN CÙNG ----
        cv2.rectangle(canvas, (0, 0), (W, 50), (15, 19, 25), -1)
        if us_valid:
            hud_top = f"HC-SR05 ONLINE | Khoang cach: {dist_cm:.1f} cm ({self.ultrasonic_mm} mm)"
        elif us_online:
            hud_top = "HC-SR05 ONLINE | Khong co vat can trong tam 200 cm"
        else:
            hud_top = "HC-SR05 OFFLINE | Dang cho du lieu sieu am tu ESP32-S3..."

        cv2.putText(canvas, hud_top, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.44, beam_col, 1, cv2.LINE_AA)
        cv2.putText(canvas, f"Trang thai: {state_txt} | Nguong phanh: 20.0 cm", (10, 41),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (210, 215, 220), 1, cv2.LINE_AA)

        ret, buffer = cv2.imencode('.jpg', canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if not ret:
            return None
        return base64.b64encode(buffer).decode('utf-8')
