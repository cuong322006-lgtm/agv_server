import cv2
import numpy as np
import math
import base64
import time


class SLAMMapper:
    def __init__(self, map_size=520, max_range_mm=6000):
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
        self.ultrasonic_mm = 0
        self.last_ultrasonic_time = 0.0

        # Trạng thái Trạm Định Vị Kho Di Động (Wi-Fi FTM 802.11mc + BLE Beacon - Bán kính 3m)
        self.beacon_zone_id = 1
        self.beacon_dist_cm = 0
        self.beacon_rssi = 0
        self.beacon_in_zone = False
        self.beacon_src_mode = 0  # 0=None, 1=BLE, 2=FTM, 3=FTM+BLE
        self.zone_radius_cm = 300
        self.last_beacon_time = 0.0
        self.zone_center_mm = None
        self.auto_search_state = "IDLE"
        self.auto_search_target = ""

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

    def update_beacon(self, zone_id: int, dist_cm: int, rssi_dbm: int, in_zone: bool, src_mode: int):
        was_in_zone = self.beacon_in_zone
        self.beacon_zone_id = int(zone_id)
        self.beacon_dist_cm = int(dist_cm)
        self.beacon_rssi = int(rssi_dbm)
        self.beacon_in_zone = bool(in_zone)
        self.beacon_src_mode = int(src_mode)
        self.last_beacon_time = time.time()

        # Khi AGV vừa chạm ranh giới 3m lần đầu -> chốt tâm vùng kho ảo trên bản đồ SLAM để hiển thị trực quan
        if self.beacon_in_zone and (not was_in_zone or self.zone_center_mm is None) and dist_cm > 0:
            head_rad = math.radians(self.robot_theta_deg - 90.0)
            cx = self.robot_x_mm + (dist_cm * 10.0) * math.cos(head_rad)
            cy = self.robot_y_mm + (dist_cm * 10.0) * math.sin(head_rad)
            self.zone_center_mm = (cx, cy)

    def get_beacon_status(self) -> dict:
        now = time.time()
        online = (now - self.last_beacon_time) < 6.0 and self.beacon_dist_cm > 0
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
            "search_target": self.auto_search_target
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

        step_mm = 160.0
        turn_deg = 15.0

        if cmd == 'W':
            rad = math.radians(self.robot_theta_deg - 90.0)
            self.robot_x_mm += step_mm * math.cos(rad)
            self.robot_y_mm += step_mm * math.sin(rad)
            self.last_command = "W - TIEN LEN (+16cm)"
        elif cmd == 'S':
            rad = math.radians(self.robot_theta_deg - 90.0)
            self.robot_x_mm -= step_mm * math.cos(rad)
            self.robot_y_mm -= step_mm * math.sin(rad)
            self.last_command = "S - LUI LAI (-16cm)"
        elif cmd == 'A':
            self.robot_theta_deg = (self.robot_theta_deg - turn_deg) % 360.0
            self.last_command = f"A - RE TRAI ({int(self.robot_theta_deg)} deg)"
        elif cmd == 'D':
            self.robot_theta_deg = (self.robot_theta_deg + turn_deg) % 360.0
            self.last_command = f"D - RE PHAI ({int(self.robot_theta_deg)} deg)"
        elif cmd == 'G':
            self.gripper_active = not self.gripper_active
            state_str = "DANG GAP" if self.gripper_active else "MO TAY GAP"
            self.last_command = f"G - {state_str}"
        elif cmd == 'X':
            self.last_command = "X - DUNG XE"

        limit = self.max_range_mm * 0.45
        self.robot_x_mm = max(-limit, min(limit, self.robot_x_mm))
        self.robot_y_mm = max(-limit, min(limit, self.robot_y_mm))
        self.trajectory.append((self.robot_x_mm, self.robot_y_mm))
        if len(self.trajectory) > 200:
            self.trajectory.pop(0)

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
            body_angle = (angle_deg + self.lidar_mount_offset_deg) % 360.0
            body_bucket = int(round(body_angle)) % 360
            world_angle = (body_angle + self.robot_theta_deg) % 360.0
            bucket = int(round(world_angle)) % 360

            if dist_mm <= 40 or dist_mm >= self.max_range_mm:
                self.polar_dist_mm[bucket] = float(self.max_range_mm)
                self.polar_updated_at[bucket] = now
                self.body_polar_dist_mm[body_bucket] = float(self.max_range_mm)
                self.body_polar_updated_at[body_bucket] = now
            else:
                self.polar_dist_mm[bucket] = float(dist_mm)
                self.polar_updated_at[bucket] = now
                self.body_polar_dist_mm[body_bucket] = float(dist_mm)
                self.body_polar_updated_at[body_bucket] = now
                # Làm liền đường biên giữa 2 tia kế cận (±1 độ)
                b_prev = (bucket - 1) % 360
                b_next = (bucket + 1) % 360
                if now - self.polar_updated_at[b_prev] > 0.15:
                    self.polar_dist_mm[b_prev] = float(dist_mm)
                if now - self.polar_updated_at[b_next] > 0.15:
                    self.polar_dist_mm[b_next] = float(dist_mm)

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

        # Tự động giải phóng các góc mà vật cản đã dời đi sau 1.2 giây để biên mở rộng ra ngay lập tức
        stale_mask = (now - self.polar_updated_at) > 1.2
        self.polar_dist_mm[stale_mask] = float(self.max_range_mm)

        vis_map = np.full((self.map_size, self.map_size, 3), (28, 34, 40), dtype=np.uint8)
        center_x, center_y = self.map_size // 2, self.map_size // 2
        rx = int(center_x + self.robot_x_mm * self.scale)
        ry = int(center_y + self.robot_y_mm * self.scale)

        # 1. Tính đa giác Đường Biên Radar 360 độ từ dữ liệu thực của Lidar
        contour_pts = []
        obstacle_pts = []
        obstacle_count = 0

        for deg in range(360):
            d_mm = float(self.polar_dist_mm[deg])
            rad = math.radians(deg - 90.0)
            px = int(rx + d_mm * self.scale * math.cos(rad))
            py = int(ry + d_mm * self.scale * math.sin(rad))
            contour_pts.append([px, py])

            if d_mm < self.max_range_mm * 0.96:
                obstacle_count += 1
                obstacle_pts.append((px, py))

        if len(contour_pts) == 360:
            poly_arr = np.array([contour_pts], dtype=np.int32)
            overlay = vis_map.copy()
            cv2.fillPoly(overlay, poly_arr, (65, 95, 75))
            cv2.addWeighted(overlay, 0.45, vis_map, 0.55, 0, vis_map)
            cv2.polylines(vis_map, poly_arr, True, (180, 240, 100), 1, cv2.LINE_AA)

        # 2. Vẽ lưới góc 30 độ và các vòng tròn khoảng cách (1m -> 6m)
        for deg_line in range(0, 360, 30):
            rad_l = math.radians(deg_line - 90.0)
            lx = int(center_x + (self.map_size // 2) * math.cos(rad_l))
            ly = int(center_y + (self.map_size // 2) * math.sin(rad_l))
            cv2.line(vis_map, (center_x, center_y), (lx, ly), (50, 60, 70), 1)

        for r_meter in range(1, int(self.max_range_mm // 1000) + 1):
            r_pix = int(r_meter * 1000 * self.scale)
            cv2.circle(vis_map, (rx, ry), r_pix, (85, 105, 115), 1, cv2.LINE_AA)
            cv2.putText(vis_map, f"{r_meter}m", (rx + 4, ry - r_pix + 13),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, (160, 190, 200), 1, cv2.LINE_AA)

        # 3. Vẽ các điểm Vật Cản thực tế từ tia Laser YDLidar X2 (màu đỏ tươi, đã bỏ chấm vàng ảo)
        for (px, py) in obstacle_pts:
            if 0 <= px < self.map_size and 0 <= py < self.map_size:
                cv2.circle(vis_map, (px, py), 3, (0, 50, 255), -1, cv2.LINE_AA)

        # 4. Kim quét Radar xoay 360 độ
        sweep_rad = math.radians(self.sweep_angle_deg - 90.0)
        sx = int(rx + (self.map_size * 0.48) * math.cos(sweep_rad))
        sy = int(ry + (self.map_size * 0.48) * math.sin(sweep_rad))
        cv2.line(vis_map, (rx, ry), (sx, sy), (0, 255, 120), 2, cv2.LINE_AA)

        # 4b. Vẽ vòng tròn Vùng Kho Di Động bán kính 3.0m từ Trạm Định Vị ESP32-S3 (Wi-Fi FTM + BLE)
        beacon_active = (now - self.last_beacon_time) < 6.0 and self.beacon_dist_cm > 0
        if beacon_active and self.zone_center_mm is not None:
            zcx = int(center_x + self.zone_center_mm[0] * self.scale)
            zcy = int(center_y + self.zone_center_mm[1] * self.scale)
            zr_pix = int((self.zone_radius_cm * 10.0) * self.scale)
            zone_col = (0, 255, 220) if self.beacon_in_zone else (0, 180, 255)
            cv2.circle(vis_map, (zcx, zcy), zr_pix, zone_col, 2, cv2.LINE_AA)
            cv2.circle(vis_map, (zcx, zcy), 5, zone_col, -1, cv2.LINE_AA)
            cv2.putText(vis_map, f"KHO Z{self.beacon_zone_id} (3m)", (zcx + 8, zcy - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.40, zone_col, 1, cv2.LINE_AA)

        # 5. Vẽ quỹ đạo & vị trí xe AGV
        if len(self.trajectory) > 1:
            pts = []
            for tx_mm, ty_mm in self.trajectory:
                tx = int(center_x + tx_mm * self.scale)
                ty = int(center_y + ty_mm * self.scale)
                pts.append([tx, ty])
            pts_arr = np.array(pts, dtype=np.int32)
            cv2.polylines(vis_map, [pts_arr], False, (255, 160, 0), 2, cv2.LINE_AA)

        robot_color = (255, 0, 255) if self.gripper_active else (0, 230, 80)
        cv2.circle(vis_map, (rx, ry), 8, robot_color, -1, cv2.LINE_AA)
        cv2.circle(vis_map, (rx, ry), 9, (255, 255, 255), 1, cv2.LINE_AA)

        head_rad = math.radians(self.robot_theta_deg - 90.0)
        hx = int(rx + 28 * math.cos(head_rad))
        hy = int(ry + 28 * math.sin(head_rad))
        cv2.arrowedLine(vis_map, (rx, ry), (hx, hy), (100, 255, 100), 2, cv2.LINE_AA, tipLength=0.35)

        # Vẽ chùm tia Cảm biến Siêu âm HC-SR05 phía trước mũi xe nếu đang nhận tín hiệu
        us_active = (now - self.last_ultrasonic_time) < 2.5 and self.ultrasonic_mm > 0
        if us_active:
            us_dist_pix = min(int(self.ultrasonic_mm * self.scale), self.map_size // 2)
            ux = int(rx + us_dist_pix * math.cos(head_rad))
            uy = int(ry + us_dist_pix * math.sin(head_rad))
            us_color = (0, 0, 255) if self.ultrasonic_mm <= 200 else (0, 220, 255)
            cv2.line(vis_map, (rx, ry), (ux, uy), us_color, 2, cv2.LINE_AA)
            cv2.circle(vis_map, (ux, uy), 4, us_color, -1, cv2.LINE_AA)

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
            b_tag = "TRONG 3m" if self.beacon_in_zone else "NGOAI 3m"
            b_str = f" | Z{self.beacon_zone_id}:{self.beacon_dist_cm/100:.2f}m({b_tag})"
        else:
            b_str = ""
        pose_text = f"Lenh: {self.last_command}{us_str}{b_str}"
        cv2.putText(vis_map, pose_text, (10, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (210, 215, 220), 1, cv2.LINE_AA)

        ret, buffer = cv2.imencode('.jpg', vis_map, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if not ret:
            return None
        return base64.b64encode(buffer).decode('utf-8')
