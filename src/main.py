import asyncio
import os
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Request, Header, HTTPException, Response
from fastapi.responses import HTMLResponse, PlainTextResponse, StreamingResponse
from pydantic import BaseModel
import uvicorn
import io
import zipfile
import time as py_time
from lidar_tcp_server import LidarTCPServer
from vision_ai import VisionAI
from slam_mapper import SLAMMapper
from nav_imitation_ai import NavImitationAI
import json
import re
import subprocess
import sys

def get_project_root() -> str:
    d = os.path.dirname(os.path.abspath(__file__))
    if d not in sys.path:
        sys.path.insert(0, d)
    return os.path.dirname(d) if os.path.basename(d).lower() == "src" else d

PROJECT_ROOT = get_project_root()

app = FastAPI(title="AGV Server Dashboard (Secure Multi-Network)")

# ================= MÃ KHÓA BẢO MẬT CHỐNG LỘ DỮ LIỆU =================
# Chỉ những mạch ESP32 gửi kèm Header "X-AGV-Key: Cuong_AGV_Secret_2026" mới được phép đẩy dữ liệu!
AGV_SECRET_KEY = os.environ.get("AGV_SECRET_KEY", "Cuong_AGV_Secret_2026")

# Khởi tạo các module
def _on_esp_udp_wifi_ssid(role: str, ssid_label: str):
    global agv_s3_wifi_ssid, agv_cam_wifi_ssid
    if role == "S3":
        agv_s3_wifi_ssid = ssid_label
    elif role == "CAM":
        agv_cam_wifi_ssid = ssid_label

slam_mapper = SLAMMapper(map_size=500, max_range_mm=5000)
lidar_server = LidarTCPServer(
    host='0.0.0.0',
    port=8888,
    udp_port=8889,
    http_port=8000,
    secret_key=AGV_SECRET_KEY,
    slam_mapper=slam_mapper,
    on_wifi_ssid_cb=_on_esp_udp_wifi_ssid,
)
vision_ai = VisionAI()
nav_ai = NavImitationAI(slam_mapper=slam_mapper, project_root=PROJECT_ROOT)

class CameraSourceRequest(BaseModel):
    source: str

class CameraTransformRequest(BaseModel):
    action: str

class ControlCommandRequest(BaseModel):
    command: str

class ZoneSearchRequest(BaseModel):
    target: str = ""

class DeleteNavSessionRequest(BaseModel):
    session_id: str

class ArmCommandRequest(BaseModel):
    cmd: str

class BeaconCalibrateRequest(BaseModel):
    action: str = "ZERO"

pending_s3_arm_cmd = None

# === [MỚI NÂNG CẤP - BỘ ĐIỀU PHỐI TỰ ĐỘNG TÌM THÙNG HÀNG TRONG VÙNG KHO 3M] ===
zone_search_active = False
zone_search_target = ""
zone_search_prev_dist_cm = 0
zone_search_patrol_step = 0
zone_search_msg = "Chưa kích hoạt (Chờ lệnh tìm hàng)"

def match_target_in_vision(meta: dict, target: str):
    """Kiểm tra YOLOv8 boxes hoặc mã QR trên Camera có khớp thùng hàng yêu cầu không."""
    if not meta:
        return None
    t = (target or "").strip().lower()
    qr = (meta.get("qr") or "").strip()
    if qr and (not t or t in qr.lower()):
        w = meta.get("w") or 320
        return {"type": "QR", "label": qr, "cx": w / 2.0, "w": w}
    boxes = meta.get("boxes") or []
    w = meta.get("w") or 320
    for b in boxes:
        lbl = str(b.get("label", ""))
        if not t or t in lbl.lower():
            cx = (float(b.get("x1", 0)) + float(b.get("x2", w))) / 2.0
            return {"type": "YOLO", "label": lbl, "cx": cx, "w": w}
    return None

async def _execute_smart_obstacle_avoidance(clearances: dict, prefix_msg: str) -> str:
    """Phanh triệt tiêu quán tính, lùi nếu quá sát, và chọn hướng Trái/Phải thoáng hơn để né."""
    front_mm = clearances["front_mm"]
    left_mm = clearances["left_mm"]
    right_mm = clearances["right_mm"]
    rear_mm = clearances["rear_mm"]

    await lidar_server.send_command("X")
    await asyncio.sleep(0.08)

    if front_mm <= 260.0 and rear_mm > 350.0:
        await lidar_server.send_command("S")
        await asyncio.sleep(0.16)
        await lidar_server.send_command("X")
        return f"{prefix_msg} | Quá sát ({front_mm/10:.0f}cm) -> Phanh & lùi nhẹ..."

    if left_mm >= right_mm:
        await lidar_server.send_command("A")
        return f"{prefix_msg} | Né vật cản ({front_mm/10:.0f}cm) -> Rẽ TRÁI (thoáng {left_mm/10:.0f}cm)..."
    else:
        await lidar_server.send_command("D")
        return f"{prefix_msg} | Né vật cản ({front_mm/10:.0f}cm) -> Rẽ PHẢI (thoáng {right_mm/10:.0f}cm)..."

async def zone_3m_auto_search_loop():
    """
    Vòng lặp tự hành cho Kho Di Động bán kính 3m (Wi-Fi FTM + BLE Beacon):
      1. APPROACHING_ZONE : Ở ngoài 3m -> dò sóng tiến tới ranh giới 3m (né vật cản chủ động bằng Lidar + HC-SR05).
      2. SEARCHING_IN_ZONE: Vừa chạm ranh giới <= 3m -> đi tuần tra xung quanh trong vùng 3m tìm đúng thùng hàng.
      3. TARGET_LOCKED    : Thấy đúng thùng hàng -> căn giữa Camera & tiến lại gần khoảng cách 24cm -> Dừng & báo xong!
    """
    global zone_search_active, zone_search_prev_dist_cm, zone_search_patrol_step, zone_search_msg
    OBSTACLE_AVOID_MM = 460.0
    was_active = False

    while True:
        await asyncio.sleep(0.18)
        if not zone_search_active:
            if was_active:
                await lidar_server.send_command("X")
                was_active = False
            continue
        was_active = True

        b_stat = slam_mapper.get_beacon_status()
        meta = vision_ai.get_overlay_metadata()
        clearances = slam_mapper.get_sector_clearances()
        front_mm = clearances["front_mm"]

        # 1. Nếu chưa bắt được sóng Trạm Định Vị ESP32-S3 -> đứng yên chờ
        if not b_stat["online"]:
            slam_mapper.auto_search_state = "WAIT_BEACON"
            zone_search_msg = "⏳ Đang chờ tín hiệu từ Trạm ESP32-S3 (AGV_BEACON_Z1)..."
            await lidar_server.send_command("X")
            continue

        dist_cm = b_stat["dist_cm"]
        in_zone = b_stat["in_zone"]

        # 2. Nếu ĐÃ VÀO VÙNG 3M -> ưu tiên kiểm tra Camera xem có đúng thùng hàng cần tìm không
        if in_zone:
            hit = match_target_in_vision(meta, zone_search_target)
            if hit:
                slam_mapper.auto_search_state = "TARGET_LOCKED"
                cx, w = hit["cx"], hit["w"]
                if front_mm <= 240:
                    await lidar_server.send_command("X")
                    slam_mapper.auto_search_state = "TARGET_FOUND"
                    zone_search_msg = f"🎉 ĐÃ TÌM THẤY & TIẾP CẬN '{hit['label']}' (Cách {front_mm/10:.1f}cm)!"
                    zone_search_active = False
                    was_active = False
                    continue
                if cx < w * 0.36:
                    zone_search_msg = f"🎯 Thấy '{hit['label']}' bên TRÁI -> Đang xoay căn giữa..."
                    await lidar_server.send_command("A")
                elif cx > w * 0.64:
                    zone_search_msg = f"🎯 Thấy '{hit['label']}' bên PHẢI -> Đang xoay căn giữa..."
                    await lidar_server.send_command("D")
                else:
                    zone_search_msg = f"🎯 Khóa mục tiêu '{hit['label']}' -> Đang tiến lại gần..."
                    await lidar_server.send_command("W")
                continue

            # Chưa thấy thùng hàng -> Tuần tra xung quanh bên trong bán kính 1m
            slam_mapper.auto_search_state = "SEARCHING_IN_ZONE"
            if front_mm <= OBSTACLE_AVOID_MM:
                zone_search_msg = await _execute_smart_obstacle_avoidance(
                    clearances, f"🔄 Trong vùng 1m ({dist_cm/100:.2f}m)"
                )
            else:
                zone_search_patrol_step = (zone_search_patrol_step + 1) % 12
                if zone_search_patrol_step < 6:
                    zone_search_msg = f"🔍 Đang tuần tra trong vùng 1m ({dist_cm/100:.2f}m) tìm '{zone_search_target or 'thùng hàng'}'..."
                    await lidar_server.send_command("W")
                else:
                    zone_search_msg = f"🔍 Đang xoay quét Camera trong vùng 1m ({dist_cm/100:.2f}m)..."
                    await lidar_server.send_command("D")
            zone_search_prev_dist_cm = dist_cm
            continue

        # 3. Ở NGOÀI VÙNG 1M -> Định hướng trực tiếp bằng Đôi Tai C3+S3 (nếu đã cắm C3) hoặc Dò sóng Gradient
        slam_mapper.auto_search_state = "APPROACHING_ZONE"
        if front_mm <= OBSTACLE_AVOID_MM:
            zone_search_msg = await _execute_smart_obstacle_avoidance(
                clearances, f"🧭 Tới vùng 1m ({dist_cm/100:.2f}m)"
            )
        elif b_stat.get("has_dir"):
            bearing = int(b_stat.get("bearing_deg", 0))
            if bearing < -20:
                zone_search_msg = f"🧭 Đôi Tai C3+S3: Trạm ở BÊN TRÁI ({bearing}°, cách {dist_cm/100:.2f}m) -> Xoay TRÁI..."
                await lidar_server.send_command("A")
            elif bearing > 20:
                zone_search_msg = f"🧭 Đôi Tai C3+S3: Trạm ở BÊN PHẢI/SAU (+{bearing}°, cách {dist_cm/100:.2f}m) -> Xoay PHẢI..."
                await lidar_server.send_command("D")
            else:
                zone_search_msg = f"🚀 Khóa thẳng hướng Trạm ({bearing:+d}°, cách {dist_cm/100:.2f}m) -> Tiến thẳng vào vùng 1m!"
                await lidar_server.send_command("W")
        elif zone_search_prev_dist_cm > 0 and (dist_cm - zone_search_prev_dist_cm) > 30:
            # Dự phòng khi chưa cắm C3: Khoảng cách tăng lên -> xoay về phía thoáng hơn để đổi hướng
            turn_cmd = "A" if clearances["left_mm"] >= clearances["right_mm"] else "D"
            zone_search_msg = f"🧭 Đang đi lệch khỏi Trạm ({dist_cm/100:.2f}m) -> Xoay đổi hướng..."
            await lidar_server.send_command(turn_cmd)
        else:
            zone_search_msg = f"🚀 Đang tiến tới ranh giới 1m (Cách Trạm {dist_cm/100:.2f}m)..."
            await lidar_server.send_command("W")
        zone_search_prev_dist_cm = dist_cm

async def nav_imitation_loop():
    """Vòng lặp ghi mẫu lái tay định kỳ & điều khiển xe tự hành bằng Imitation Learning."""
    was_auto = False
    while True:
        await asyncio.sleep(0.18)
        if nav_ai.recording:
            nav_ai.tick_periodic_recording()

        if nav_ai.autopilot_active:
            was_auto = True
            cmd, conf, msg = nav_ai.predict_next_command()
            await lidar_server.send_command(cmd)
        elif was_auto:
            await lidar_server.send_command("X")
            was_auto = False
# ==============================================================================

# === [MỚI NÂNG CẤP - ĐỔI WIFI TỪ XA CHO CẢ 2 MẠCH ESP32 KHÔNG CẦN NẠP LẠI CODE] ===
class RemoteWiFiConfigRequest(BaseModel):
    ssid: str
    password: str

pending_cam_wifi_cfg = None
pending_s3_wifi_cfg = None
# ==================================================================================

def verify_secret_key(x_agv_key: str):
    if x_agv_key != AGV_SECRET_KEY:
        print(f"[!] CẢNH BÁO BẢO MẬT: Từ chối kết nối trái phép (Sai X-AGV-Key: {x_agv_key})")
        raise HTTPException(status_code=403, detail="Forbidden: Invalid X-AGV-Key")

# ================= API NHẬN DỮ LIỆU ĐẨY LÊN TỪ ESP32 (XUYÊN MẠNG) =================

import socket as py_socket
import threading

_cached_lan_ip = "127.0.0.1"
agv_s3_wifi_ssid = ""
agv_cam_wifi_ssid = ""
_cached_server_wifi_ssid = ""
_wifi_poller_started = False

def _query_lan_ip_sync() -> str:
    try:
        s = py_socket.socket(py_socket.AF_INET, py_socket.SOCK_DGRAM)
        s.settimeout(0.5)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"

def _query_server_wifi_ssid_sync() -> str:
    try:
        out = subprocess.check_output(
            ["netsh", "wlan", "show", "interfaces"],
            stderr=subprocess.DEVNULL,
            timeout=2,
        ).decode("utf-8", errors="ignore")
        for line in out.splitlines():
            if "BSSID" in line:
                continue
            m = re.match(r"^\s*SSID\s*:\s*(.+)$", line)
            if m:
                return m.group(1).strip()
    except Exception:
        pass
    return ""

def _refresh_network_info_sync():
    global _cached_lan_ip, _cached_server_wifi_ssid
    ip = _query_lan_ip_sync()
    if ip:
        _cached_lan_ip = ip
    ssid = _query_server_wifi_ssid_sync()
    if ssid or _cached_server_wifi_ssid == "":
        _cached_server_wifi_ssid = ssid

def _start_wifi_info_poller():
    global _wifi_poller_started
    if _wifi_poller_started:
        return
    _wifi_poller_started = True
    def _worker():
        while True:
            _refresh_network_info_sync()
            py_time.sleep(10.0)
    threading.Thread(target=_worker, daemon=True).start()

def get_current_lan_ip() -> str:
    if not _wifi_poller_started and _cached_lan_ip == "127.0.0.1":
        _refresh_network_info_sync()
    return _cached_lan_ip

def get_server_wifi_ssid() -> str:
    return _cached_server_wifi_ssid

def get_wifi_status() -> dict:
    server_ssid = get_server_wifi_ssid()
    s3 = agv_s3_wifi_ssid
    cam = agv_cam_wifi_ssid
    agv_ssid = s3 or cam
    lan_ip = get_current_lan_ip()

    if agv_ssid and server_ssid and agv_ssid != server_ssid:
        display_text = f"AGV: {agv_ssid} | PC: {server_ssid}"
    elif agv_ssid:
        display_text = f"{agv_ssid} (AGV)"
    elif server_ssid:
        display_text = server_ssid
    else:
        display_text = f"LAN ({lan_ip})"

    return {
        "display": display_text,
        "server_ssid": server_ssid,
        "agv_s3_ssid": s3,
        "agv_cam_ssid": cam,
        "lan_ip": lan_ip,
    }

@app.post("/api/push_frame", response_class=PlainTextResponse)
async def push_frame(request: Request, x_agv_key: str = Header(default="")):
    """
    ESP32-CAM chủ động bắn ảnh JPEG lên địa chỉ này (kèm mật khẩu X-AGV-Key).
    Trả về địa chỉ LAN hiện tại của Laptop để nếu ESP32-CAM ở cùng mạng thì tự động
    chuyển sang bắn trực tiếp LAN (25 FPS), nếu khác mạng thì giữ nguyên Tunnel!
    """
    verify_secret_key(x_agv_key)
    jpg_bytes = await request.body()
    vision_ai.receive_pushed_frame(jpg_bytes)
    return f"http://{get_current_lan_ip()}:8000/api/push_frame"

@app.post("/api/push_lidar", response_class=PlainTextResponse)
async def push_lidar(request: Request, x_agv_key: str = Header(default="")):
    """
    ESP32-S3 chủ động bắn gói dữ liệu YDLidar X2 lên địa chỉ này (kèm mật khẩu X-AGV-Key)
    và nhận lại ngay lệnh điều khiển (W, A, S, D, G, X) trong phần trả lời!
    """
    verify_secret_key(x_agv_key)
    raw_bytes = await request.body()
    cmd = lidar_server.receive_pushed_lidar(raw_bytes)
    return cmd

@app.websocket("/ws/push_frame")
async def ws_push_frame(websocket: WebSocket):
    """
    Đường ống WebSocket Siêu Tốc (WSS/WS) qua Đường Hầm Cloudflare cho ESP32-CAM:
    ESP32-CAM chỉ cần kết nối 1 lần và bắn liên hoàn các khung hình JPEG lên mà KHÔNG CẦN ĐỢI phản hồi!
    Loại bỏ 100% độ trễ khứ hồi (Round-Trip) và xóa vĩnh viễn lỗi -11!
    """
    global agv_cam_wifi_ssid
    key = websocket.headers.get("x-agv-key", "")
    if key != AGV_SECRET_KEY:
        await websocket.close(code=1008)
        return
    await websocket.accept()
    client_host = websocket.client.host if websocket.client else ""
    is_direct_lan = client_host not in ("127.0.0.1", "::1", "")
    raw_ssid = websocket.headers.get("x-wifi-ssid", "").strip()
    agv_cam_wifi_ssid = f"{raw_ssid} [LAN <5ms]" if (is_direct_lan and raw_ssid) else raw_ssid
    mode_tag = f"LAN TRỰC TIẾP ({client_host})" if is_direct_lan else "Đường Hầm Cloudflare"
    print(f"[*] ⚡ [CAM-WS] ESP32-CAM đã mở đường ống WebSocket Siêu Tốc qua {mode_tag}!")
    try:
        while True:
            jpg_bytes = await websocket.receive_bytes()
            # === [MỚI NÂNG CẤP - BẮN CẤU HÌNH WIFI MỚI XUỐNG ESP32-CAM NẾU CÓ] ===
            global pending_cam_wifi_cfg
            if pending_cam_wifi_cfg:
                await websocket.send_text(pending_cam_wifi_cfg)
                print(f"[*] [WIFI-OTA] Đã bắn cấu hình Wi-Fi mới xuống ESP32-CAM!")
                pending_cam_wifi_cfg = None
            else:
                # Phản hồi 1 ký tự 'K' ngay lập tức để chống đầy bộ đệm mạng (Zero Bufferbloat)
                await websocket.send_text("K")
            vision_ai.receive_pushed_frame(jpg_bytes)
    except Exception as e:
        print(f"[*] [CAM-WS] ESP32-CAM ngắt kết nối WebSocket: {e}")
    finally:
        agv_cam_wifi_ssid = ""

@app.websocket("/ws/push_lidar")
async def ws_push_lidar(websocket: WebSocket):
    """
    Đường ống WebSocket 2 chiều cho ESP32-S3 (hỗ trợ cả LAN trực tiếp lẫn dự phòng Đường Hầm).
    Loại bỏ gói 'K' dội ngược dư thừa để không gây nghẽn hàng đợi TCP.
    """
    global agv_s3_wifi_ssid
    key = websocket.headers.get("x-agv-key", "")
    if key != AGV_SECRET_KEY:
        await websocket.close(code=1008)
        return
    await websocket.accept()
    client_host = websocket.client.host if websocket.client else ""
    is_direct_lan = client_host not in ("127.0.0.1", "::1", "")
    raw_ssid = websocket.headers.get("x-wifi-ssid", "").strip()
    if not lidar_server.is_udp_direct_active():
        agv_s3_wifi_ssid = f"{raw_ssid} [LAN-WS]" if (is_direct_lan and raw_ssid) else raw_ssid
    slam_mapper.notify_s3_heartbeat()
    print(f"[*] [S3-WS] ESP32-S3 đã mở đường ống WebSocket ({'LAN ' + client_host if is_direct_lan else 'Tunnel'})!")
    try:
        while True:
            global pending_s3_wifi_cfg, pending_s3_arm_cmd
            if pending_s3_wifi_cfg:
                await websocket.send_text(pending_s3_wifi_cfg)
                print(f"[*] [WIFI-OTA] Đã bắn cấu hình Wi-Fi mới xuống ESP32-S3!")
                pending_s3_wifi_cfg = None
            if pending_s3_arm_cmd:
                await websocket.send_text(pending_s3_arm_cmd)
                pending_s3_arm_cmd = None
            try:
                raw_bytes = await asyncio.wait_for(websocket.receive_bytes(), timeout=0.015)
                if len(raw_bytes) > 1:
                    cmd = lidar_server.receive_pushed_lidar(raw_bytes)
                else:
                    cmd = lidar_server.receive_pushed_lidar(b"")
                if cmd:
                    await websocket.send_text(cmd)
            except asyncio.TimeoutError:
                cmd = lidar_server.receive_pushed_lidar(b"")
                if cmd:
                    await websocket.send_text(cmd)
    except Exception as e:
        print(f"[*] [S3-WS] ESP32-S3 ngắt kết nối WebSocket: {e}")
    finally:
        if not lidar_server.is_udp_direct_active():
            agv_s3_wifi_ssid = ""

HTML = """
<!DOCTYPE html>
<html lang="vi">
    <head>
        <meta charset="utf-8">
        <meta name="viewport" content="width=device-width, initial-scale=1.0">
        <title>AGV Control Center - Dashboard</title>
        <style>
            :root {
                --bg-main: #0f1419;
                --bg-sidebar: #161d24;
                --bg-panel: #1b242e;
                --bg-card: #151c23;
                --border: #2c3947;
                --accent: #00d8d6;
                --green: #05c46b;
                --yellow: #ffa801;
                --red: #ff5e57;
                --purple: #a55eea;
                --text: #eef2f6;
                --muted: #8b9bb0;
            }
            * { box-sizing: border-box; }
            html, body {
                margin: 0; padding: 0; height: 100%;
                font-family: 'Segoe UI', system-ui, -apple-system, sans-serif;
                background: var(--bg-main); color: var(--text);
                overflow: hidden;
            }

            .app-shell {
                display: flex; height: 100vh; width: 100vw; overflow: hidden;
            }

            /* ===== 1. SIDEBAR MENU BÊN TRÁI ===== */
            .sidebar {
                width: 224px; min-width: 224px;
                background: var(--bg-sidebar);
                border-right: 1px solid var(--border);
                display: flex; flex-direction: column;
                transition: width 0.2s ease, min-width 0.2s ease;
                z-index: 30; user-select: none;
            }
            .sidebar.collapsed { width: 64px; min-width: 64px; }
            .sidebar-head {
                height: 52px; display: flex; align-items: center; justify-content: space-between;
                padding: 0 14px; border-bottom: 1px solid var(--border);
            }
            .brand {
                display: flex; align-items: center; gap: 9px;
                font-weight: 800; font-size: 15px; color: var(--accent);
                white-space: nowrap; overflow: hidden;
            }
            .sidebar.collapsed .brand-text { display: none; }
            .collapse-btn {
                background: transparent; border: 1px solid var(--border); color: var(--text);
                width: 32px; height: 32px; border-radius: 7px; cursor: pointer; font-size: 16px;
                display: flex; align-items: center; justify-content: center; flex-shrink: 0;
            }
            .collapse-btn:hover { background: #24303d; border-color: var(--accent); }

            .nav-list {
                flex: 1; padding: 10px 8px; display: flex; flex-direction: column; gap: 6px;
                overflow-y: auto;
            }
            .nav-item {
                display: flex; align-items: center; gap: 11px;
                padding: 11px 12px; border-radius: 9px;
                border: 1px solid transparent; background: transparent; color: var(--text);
                cursor: pointer; text-align: left; font-size: 13.5px; font-weight: 600;
                position: relative; transition: 0.15s; white-space: nowrap;
            }
            .nav-item:hover { background: #212c38; border-color: #324152; }
            .nav-item.active {
                background: rgba(0, 216, 214, 0.14);
                border-color: var(--accent); color: var(--accent);
            }
            .nav-icon { font-size: 18px; width: 22px; text-align: center; flex-shrink: 0; }
            .sidebar.collapsed .nav-label { display: none; }
            .nav-dot {
                width: 8px; height: 8px; border-radius: 50%;
                margin-left: auto; display: none; flex-shrink: 0;
            }
            .nav-dot.on-green { display: block; background: var(--green); box-shadow: 0 0 8px var(--green); }
            .nav-dot.on-red { display: block; background: var(--red); box-shadow: 0 0 8px var(--red); }
            .nav-dot.on-yellow { display: block; background: var(--yellow); box-shadow: 0 0 8px var(--yellow); }
            .sidebar.collapsed .nav-dot { position: absolute; top: 7px; right: 7px; }

            .sidebar-foot {
                padding: 10px 12px; border-top: 1px solid var(--border);
                font-size: 11.5px; color: var(--muted); text-align: center;
            }
            .sidebar.collapsed .sidebar-foot { display: none; }

            /* ===== 2. PANEL TRƯỢT CHỨC NĂNG (DRAWER) ===== */
            .drawer-backdrop {
                position: fixed; inset: 0; background: rgba(0, 0, 0, 0.35);
                z-index: 20; display: none;
            }
            .drawer-backdrop.open { display: block; }
            .drawer {
                position: fixed; top: 52px; left: 224px; bottom: 64px;
                width: 375px; max-width: calc(100vw - 70px);
                background: var(--bg-panel); border-right: 1px solid var(--accent);
                box-shadow: 10px 0 30px rgba(0,0,0,0.55);
                z-index: 25; display: none; flex-direction: column;
                transition: left 0.2s ease;
            }
            .sidebar.collapsed ~ .drawer { left: 64px; }
            .drawer.open { display: flex; }
            .drawer-head {
                display: flex; align-items: center; justify-content: space-between;
                padding: 12px 16px; border-bottom: 1px solid var(--border);
                background: #161e27;
            }
            .drawer-title { font-size: 15px; font-weight: 700; color: var(--accent); margin: 0; }
            .drawer-close {
                background: #273340; border: none; color: #fff; width: 28px; height: 28px;
                border-radius: 6px; cursor: pointer; font-weight: bold;
            }
            .drawer-close:hover { background: var(--red); }
            .drawer-body {
                flex: 1; overflow-y: auto; padding: 14px 16px;
            }
            .panel-section { display: none; flex-direction: column; gap: 14px; }
            .panel-section.active { display: flex; }

            .card-group {
                background: #141b22; border: 1px solid var(--border);
                border-radius: 10px; padding: 12px; display: flex; flex-direction: column; gap: 10px;
            }
            .card-group-title {
                font-size: 12.5px; font-weight: 700; color: var(--muted);
                text-transform: uppercase; letter-spacing: 0.4px;
            }
            .btn-row { display: flex; gap: 8px; flex-wrap: wrap; }
            .input-full {
                width: 100%; padding: 9px 11px; border-radius: 7px;
                border: 1px solid #3c4d60; background: #0f1419; color: #fff; font-size: 13px;
            }
            .input-full:focus { outline: none; border-color: var(--accent); }
            .btn {
                padding: 8px 12px; border: none; border-radius: 7px; cursor: pointer;
                font-weight: 700; font-size: 13px; background: #0fbcf9; color: #111820;
                transition: 0.15s;
            }
            .btn:hover { filter: brightness(1.1); }
            .btn:disabled { opacity: 0.55; cursor: not-allowed; }
            .btn-secondary { background: var(--purple); color: #fff; }
            .btn-green { background: var(--green); color: #0f1419; }
            .btn-yellow { background: var(--yellow); color: #0f1419; }
            .btn-danger { background: var(--red); color: #fff; }
            .btn-muted { background: #3b4856; color: #fff; }
            .status-box {
                font-size: 12.5px; font-weight: 600; padding: 8px 10px;
                border-radius: 7px; background: #0f1419; border: 1px solid var(--border);
                color: #ffd32a; min-height: 34px; display: flex; align-items: center;
            }

            /* ===== 3. KHU VỰC CHÍNH (HEADER + 3 KHUNG + DRIVE DOCK) ===== */
            .main-area {
                flex: 1; display: flex; flex-direction: column; min-width: 0; height: 100vh;
            }
            .topbar {
                height: 52px; background: var(--bg-sidebar); border-bottom: 1px solid var(--border);
                padding: 0 14px; display: flex; align-items: center; justify-content: space-between;
                gap: 10px; flex-shrink: 0;
            }
            .topbar-left { display: flex; align-items: center; gap: 8px; flex-wrap: nowrap; overflow: hidden; }
            .pill {
                padding: 4px 10px; border-radius: 999px; font-size: 12px; font-weight: 700;
                white-space: nowrap; display: inline-flex; align-items: center; gap: 5px;
            }
            .pill-sec { background: rgba(5, 196, 107, 0.18); color: #0be881; border: 1px solid rgba(5,196,107,0.45); }
            .pill-beacon { background: #26313d; color: #cbd5e1; border: 1px solid #3c4d60; cursor: pointer; }
            .pill-ai { background: rgba(165, 94, 234, 0.18); color: #d2a8ff; border: 1px solid rgba(165,94,234,0.45); cursor: pointer; }
            .pill-wifi { background: rgba(0, 216, 214, 0.16); color: #00d8d6; border: 1px solid rgba(0, 216, 214, 0.45); cursor: pointer; }

            .view-tabs { display: flex; gap: 6px; flex-shrink: 0; }
            .view-tab {
                padding: 5px 10px; border-radius: 7px; border: 1px solid var(--border);
                background: #1c252f; color: var(--muted); font-size: 12px; font-weight: 700;
                cursor: pointer; transition: 0.15s;
            }
            .view-tab:hover { color: #fff; border-color: #52677d; }
            .view-tab.active { background: var(--accent); color: #0f1419; border-color: var(--accent); }

            /* Lưới 3 màn hình trực tiếp */
            .viewport {
                flex: 1; padding: 12px; min-height: 0;
                display: grid; gap: 12px;
                grid-template-columns: repeat(3, minmax(0, 1fr));
                grid-template-rows: 1fr;
            }
            .viewport.focus-mode { grid-template-columns: 1fr; }
            .feed-card {
                background: var(--bg-card); border: 1px solid var(--border);
                border-radius: 12px; display: flex; flex-direction: column;
                min-height: 0; overflow: hidden;
            }
            .feed-card.hidden { display: none; }
            .feed-head {
                padding: 8px 12px; background: #19222b; border-bottom: 1px solid var(--border);
                display: flex; align-items: center; justify-content: space-between;
                font-size: 13px; font-weight: 700; color: var(--text); flex-shrink: 0;
            }
            .feed-body {
                flex: 1; min-height: 0; position: relative; background: #06080b;
                display: flex; align-items: center; justify-content: center; padding: 4px;
            }
            .feed-body img {
                width: 100%; height: 100%; object-fit: contain; display: block;
            }
            .wait-text { color: #7f8fa6; font-size: 13px; text-align: center; padding: 10px; }

            /* ===== 4. THANH ĐIỀU KHIỂN DƯỚI ĐÁY (NHẤN GIỮ W/A/S/D) ===== */
            .drive-dock {
                height: 64px; background: var(--bg-sidebar); border-top: 1px solid var(--border);
                padding: 0 16px; display: flex; align-items: center; justify-content: space-between;
                gap: 12px; flex-shrink: 0; user-select: none;
            }
            .drive-hint { font-size: 12.5px; color: var(--muted); white-space: nowrap; }
            .drive-keys { display: flex; align-items: center; gap: 8px; }
            .ctrl-btn {
                min-width: 48px; height: 42px; padding: 0 14px;
                font-size: 15px; font-weight: 800; border-radius: 9px;
                border: 2px solid transparent; background: var(--yellow); color: #111820;
                cursor: pointer; touch-action: none; user-select: none;
                transition: transform 0.08s, background 0.08s, box-shadow 0.08s;
            }
            .ctrl-btn.holding {
                transform: scale(0.94); background: #0be881; color: #09120e;
                border-color: #ffffff; box-shadow: 0 0 14px rgba(11, 232, 129, 0.75);
            }
            .ctrl-btn.btn-grab { background: var(--green); color: #0f1419; }
            .ctrl-btn.btn-stop { background: var(--red); color: #fff; }
            .drive-status {
                font-size: 12.5px; font-weight: 700; color: #0be881;
                max-width: 340px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis;
            }

            @media (max-width: 1120px) {
                .viewport { grid-template-columns: repeat(2, minmax(0, 1fr)); grid-template-rows: 1fr 1fr; }
                .viewport.focus-mode { grid-template-columns: 1fr; grid-template-rows: 1fr; }
                .drive-hint { display: none; }
            }
            @media (max-width: 760px) {
                html, body { overflow: auto; }
                .app-shell { height: auto; min-height: 100vh; }
                .sidebar { width: 60px; min-width: 60px; }
                .sidebar .brand-text, .sidebar .nav-label, .sidebar .sidebar-foot { display: none; }
                .drawer { left: 60px; }
                .viewport { grid-template-columns: 1fr; grid-template-rows: auto; }
                .feed-card { height: 320px; }
                .topbar { flex-wrap: wrap; height: auto; padding: 8px; }
                .drive-dock { position: sticky; bottom: 0; height: auto; padding: 8px; flex-wrap: wrap; justify-content: center; }
            }
        </style>
    </head>
    <body>
        <div class="app-shell">
            <!-- ===== SIDEBAR MENU BÊN TRÁI ===== -->
            <aside class="sidebar" id="sidebar">
                <div class="sidebar-head">
                    <div class="brand"><span>🤖</span><span class="brand-text">AGV CONTROL</span></div>
                    <button class="collapse-btn" onclick="toggleSidebar()" title="Thu gọn / Mở rộng menu">☰</button>
                </div>
                <nav class="nav-list">
                    <button class="nav-item" id="nav-arm" onclick="openPanel('arm', '🦾 Cánh Tay Robot 4DOF')">
                        <span class="nav-icon">🦾</span><span class="nav-label">Cánh Tay 4DOF</span>
                    </button>
                    <button class="nav-item" id="nav-cam" onclick="openPanel('cam', '📷 Camera &amp; Lidar')">
                        <span class="nav-icon">📷</span><span class="nav-label">Camera &amp; Lidar</span>
                    </button>
                    <button class="nav-item" id="nav-zone" onclick="openPanel('zone', '📡 Định vị Kho 1m')">
                        <span class="nav-icon">📡</span><span class="nav-label">Định vị Kho 1m</span>
                        <span class="nav-dot" id="dot-zone"></span>
                    </button>
                    <button class="nav-item" id="nav-ai" onclick="openPanel('ai', '🧠 AI Tự Học Lái')">
                        <span class="nav-icon">🧠</span><span class="nav-label">AI Tự Học Lái</span>
                        <span class="nav-dot" id="dot-ai"></span>
                    </button>
                    <button class="nav-item" id="nav-dataset" onclick="openPanel('dataset', '📸 Dataset &amp; Update')">
                        <span class="nav-icon">📸</span><span class="nav-label">Dataset &amp; Code</span>
                        <span class="nav-dot" id="dot-dataset"></span>
                    </button>
                    <button class="nav-item" id="nav-wifi" onclick="openPanel('wifi', '📶 Cài Đặt Wi-Fi 2 ESP')">
                        <span class="nav-icon">📶</span><span class="nav-label">Cài Đặt Wi-Fi</span>
                    </button>
                    <button class="nav-item" id="nav-share" onclick="openPanel('share', '🌐 Chia Sẻ Link Xem')">
                        <span class="nav-icon">🌐</span><span class="nav-label">Chia Sẻ Link</span>
                    </button>
                </nav>
                <div class="sidebar-foot">Ấn ô chức năng để mở bảng cài đặt</div>
            </aside>

            <!-- ===== PANEL TRƯỢT CHỨC NĂNG ===== -->
            <div class="drawer-backdrop" id="drawer-backdrop" onclick="closePanel()"></div>
            <div class="drawer" id="drawer">
                <div class="drawer-head">
                    <h3 class="drawer-title" id="drawer-title">Chức năng</h3>
                    <button class="drawer-close" onclick="closePanel()" title="Đóng (ESC)">✕</button>
                </div>
                <div class="drawer-body">
                    <!-- 0b. ĐIỀU KHIỂN & HIỆU CHUẨN CÁNH TAY ROBOT 4DOF (PCA9685 + LƯU FLASH ESP32) -->
                    <div class="panel-section" id="panel-arm">
                        <div class="card-group">
                            <div class="card-group-title">Chỉnh Từng Khớp (4× MG996R 180°)</div>
                            <div style="font-size:12px; display:flex; flex-direction:column; gap:8px;">
                                <label>CH0 Đế xoay (15°–165°): <b id="arm-v0" style="color:#00d8d6;">30°</b>
                                    <input type="range" min="15" max="165" value="30" style="width:100%;" oninput="setArmJoint(0, this.value)" />
                                </label>
                                <label>CH1 Vai (25°–155°): <b id="arm-v1" style="color:#00d8d6;">115°</b>
                                    <input type="range" min="25" max="155" value="115" style="width:100%;" oninput="setArmJoint(1, this.value)" />
                                </label>
                                <label>CH2 Khuỷu (25°–155°): <b id="arm-v2" style="color:#00d8d6;">75°</b>
                                    <input type="range" min="25" max="155" value="75" style="width:100%;" oninput="setArmJoint(2, this.value)" />
                                </label>
                                <label>CH3 Tay kẹp (50°=Mở | 135°=Kẹp | 180°=Đóng): <b id="arm-v3" style="color:#00d8d6;">180°</b>
                                    <input type="range" min="40" max="180" value="180" style="width:100%;" oninput="setArmJoint(3, this.value)" />
                                </label>
                                <div class="btn-row" style="margin-top:4px;">
                                    <button class="btn btn-yellow" style="flex:1;" onclick="sendArmCmd('ACTION|GRIP_OPEN')">🖐️ Mở (50°)</button>
                                    <button class="btn btn-green" style="flex:1;" onclick="sendArmCmd('ACTION|GRIP_GRAB')">🤏 Kẹp (135°)</button>
                                    <button class="btn btn-muted" style="flex:1;" onclick="sendArmCmd('ACTION|GRIP_CLOSE')">✊ Đóng (180°)</button>
                                </div>
                            </div>
                        </div>
                        <div class="card-group">
                            <div class="card-group-title">1. Hiệu Chuẩn &amp; Lưu Vào Flash ESP32</div>
                            <div class="btn-row">
                                <button class="btn btn-green" style="flex:1;" onclick="sendArmCmd('SAVE_FRONT')">💾 Lưu Góc TRƯỚC XE</button>
                                <button class="btn btn-yellow" style="flex:1;" onclick="sendArmCmd('SAVE_REAR')">💾 Lưu Góc SAU THÙNG</button>
                            </div>
                            <div class="btn-row">
                                <button class="btn btn-secondary" style="flex:1;" onclick="sendArmCmd('SAVE_SAFE_LIFT')">⬆️ Lưu Góc Né Lidar</button>
                                <button class="btn btn-muted" onclick="sendArmCmd('RELEASE')">🔓 Thả Lỏng</button>
                            </div>
                        </div>
                        <div class="card-group">
                            <div class="card-group-title">2. Điều Khiển Nhanh (Tự Né YDLidar X2)</div>
                            <div class="btn-row">
                                <button class="btn" style="flex:1;" onclick="sendArmCmd('ACTION|HOME')">🏠 Trước Đầu Xe</button>
                                <button class="btn btn-green" style="flex:1;" onclick="sendArmCmd('ACTION|PICK')">🤏 Gắp Hàng</button>
                            </div>
                            <button class="btn btn-yellow" onclick="sendArmCmd('ACTION|DROP_REAR')">🔄 Xoay Phải → Thả Sau Thùng</button>
                            <div class="btn-row">
                                <button class="btn btn-danger" style="flex:1;" onclick="sendArmCmd('ACTION|LEFT')">⬅️ Trái (Đỏ -25°)</button>
                                <button class="btn" style="flex:1; background:#0984e3; color:#fff;" onclick="sendArmCmd('ACTION|RIGHT')">➡️ Phải (Xanh +45°)</button>
                            </div>
                            <div class="status-box" id="arm-status-box" style="font-size:12px;">Chỉnh 4 thanh trượt khớp tư thế trước xe rồi bấm Lưu Flash</div>
                        </div>
                    </div>

                    <!-- 1. CAMERA & LIDAR -->
                    <div class="panel-section" id="panel-cam">
                        <div class="card-group">
                            <div class="card-group-title">Nguồn Camera</div>
                            <input type="text" class="input-full" id="cam-url" value="push" placeholder="push (Mặc định) hoặc 0 (Webcam)" />
                            <button class="btn" onclick="changeCamera()">Đổi Chế Độ Camera</button>
                        </div>
                        <div class="card-group">
                            <div class="card-group-title">Chỉnh Chiều Video</div>
                            <div class="btn-row">
                                <button class="btn btn-secondary" onclick="transformCam('rotate_90')">↻ Xoay 90°</button>
                                <button class="btn btn-secondary" onclick="transformCam('rotate_180')">⇅ Lật 180°</button>
                                <button class="btn btn-secondary" onclick="transformCam('flip_h')">⇄ Lật Ngang</button>
                                <button class="btn btn-secondary" onclick="transformCam('flip_v')">⇵ Lật Dọc</button>
                            </div>
                        </div>
                        <div class="card-group">
                            <div class="card-group-title">Chỉnh Hướng YDLidar X2 &amp; Bản Đồ</div>
                            <div class="btn-row">
                                <button class="btn btn-yellow" onclick="rotateLidar(-15)">↺ -15°</button>
                                <button class="btn btn-yellow" onclick="rotateLidar(15)">↻ +15°</button>
                                <button class="btn btn-yellow" onclick="rotateLidar(90)">↻ +90°</button>
                            </div>
                            <button class="btn btn-danger" onclick="resetMap()">🗑️ Xóa Bản Đồ SLAM</button>
                        </div>
                    </div>

                    <!-- 2. ĐỊNH VỊ KHO 1M & ĐÔI TAI ĐỊNH HƯỚNG 360° (C3 MINI + S3) -->
                    <div class="panel-section" id="panel-zone">
                        <div class="card-group">
                            <div class="card-group-title">Trạng Thái Trạm Kho &amp; La Bàn Đôi Tai 360°</div>
                            <div id="beacon-live-badge" style="padding: 8px 10px; border-radius: 8px; background: #32404e; color: #fff; font-weight: 700; font-size: 13px; text-align: center;">Chưa thấy Trạm AGV_BEACON_Z1</div>
                            <div id="beacon-dir-box" style="padding: 9px 10px; border-radius: 8px; background: #0f1419; border: 1px solid #2c3947; font-size: 12.5px; display: flex; flex-direction: column; gap: 5px;">
                                <div style="display:flex; justify-content:space-between; align-items:center;">
                                    <span>🧭 Hướng Trạm:</span>
                                    <b id="beacon-dir-text" style="color:#00d8d6; font-size:13.5px;">Chưa cắm C3 cổng P2</b>
                                </div>
                                <div style="display:flex; justify-content:space-between; font-size:11.5px; color:#8b9bb0;">
                                    <span id="ear-left-rssi">👂 Trái (C3): -- dBm</span>
                                    <span id="ear-right-rssi">👂 Phải (S3): -- dBm</span>
                                </div>
                                <div style="font-size:11px; color:#8b9bb0;" id="ear-cal-info">Bù lệch 0° đang lưu: 0.0 dB</div>
                            </div>
                            <div class="btn-row">
                                <button class="btn btn-yellow" style="flex:1;" onclick="calibrateBeaconZero('ZERO')" title="Đặt Trạm Kho thẳng trước mũi xe ~1m rồi bấm để khóa góc 0°">⚖️ Cân Bằng Hướng 0°</button>
                                <button class="btn btn-muted" onclick="calibrateBeaconZero('RESET')" title="Xóa bù lệch về 0.0 dB">↺ Reset</button>
                            </div>
                        </div>
                        <div class="card-group">
                            <div class="card-group-title">Tìm Thùng Hàng Trong Bán Kính 1m</div>
                            <input type="text" class="input-full" id="zone-target-input" placeholder="Tên thùng / Mã QR (để trống = bất kỳ)" />
                            <div class="btn-row">
                                <button class="btn btn-green" style="flex:1;" onclick="startZoneSearch()">🎯 Tự Tìm Vùng 1m</button>
                                <button class="btn btn-danger" onclick="stopZoneSearch()">⏹ Dừng</button>
                            </div>
                            <div class="status-box" id="zone-search-status">Chưa kích hoạt (Chờ lệnh tìm hàng)</div>
                        </div>
                    </div>

                    <!-- 3. AI TỰ HỌC ĐIỀU HƯỚNG -->
                    <div class="panel-section" id="panel-ai">
                        <div class="card-group">
                            <div class="card-group-title">Imitation Learning (Học Lái Từ Người)</div>
                            <div class="status-box" id="nav-ai-stats" style="color: #0be881;">Mẫu: 0 | Model: Chưa có</div>
                            <button id="btn-nav-rec" class="btn btn-yellow" onclick="toggleNavRecord()">🔴 Ghi Dữ Liệu Lái Mẫu</button>
                            <button id="btn-nav-train" class="btn btn-secondary" onclick="trainNavAI()">🎓 Train AI (60 epochs)</button>
                            <div class="btn-row">
                                <button id="btn-nav-auto" class="btn btn-green" style="flex:1;" onclick="startNavAutopilot()">🤖 Chạy AI Tự Học</button>
                                <button class="btn btn-danger" onclick="stopNavAutopilot()">⏹ Dừng AI</button>
                            </div>
                            <button class="btn btn-muted" onclick="clearNavDataset()">🗑️ Xóa Toàn Bộ Mẫu</button>
                            <div class="status-box" id="nav-ai-status">Sẵn sàng ghi dữ liệu lái mẫu</div>
                        </div>
                        <div class="card-group">
                            <div class="card-group-title">Kho Các Lần Ghi Mẫu (Bấm Xóa Từng Lần)</div>
                            <div id="nav-ai-sessions" style="display:flex; flex-direction:column; gap:6px; max-height:220px; overflow-y:auto;">
                                <div style="font-size:12px; color:#8b9bb4;">Chưa có phiên ghi mẫu nào được lưu.</div>
                            </div>
                        </div>
                    </div>

                    <!-- 4. DATASET YOLOV8 & UPDATE CODE -->
                    <div class="panel-section" id="panel-dataset">
                        <div class="card-group">
                            <div class="card-group-title">Thu Thập Dataset YOLOv8 (Ảnh Gốc Sạch)</div>
                            <button class="btn btn-yellow" onclick="captureOneDataset()">📸 Chụp 1 Ảnh Mẫu</button>
                            <button id="btn-auto-cap" class="btn" style="background: #ff9f1a; color: #111820;" onclick="toggleAutoDataset()">⚡ Tự Động Chụp 150 Ảnh (0.5s/tấm)</button>
                            <div class="status-box" id="dataset-status" style="color: #0be881;">Kho ảnh: Đang kiểm tra...</div>
                        </div>
                        <div class="card-group">
                            <div class="card-group-title">Đóng Gói Mã Nguồn</div>
                            <button class="btn" onclick="window.location.href='/api/download_update'">📦 Tải Gói Update Code (.zip)</button>
                        </div>
                    </div>

                    <!-- 5. CÀI ĐẶT WI-FI TỪ XA -->
                    <div class="panel-section" id="panel-wifi">
                        <div class="card-group">
                            <div class="card-group-title">Đổi Wi-Fi Từ Xa (Lưu Flash 2 ESP32)</div>
                            <input type="text" class="input-full" id="remote-ssid" placeholder="Nhập Tên Wi-Fi 2.4GHz mới..." />
                            <input type="text" class="input-full" id="remote-pass" placeholder="Nhập Mật khẩu Wi-Fi..." />
                            <button class="btn btn-green" onclick="pushRemoteWiFi()">💾 Lưu &amp; Đổi Wi-Fi 2 Mạch</button>
                            <button class="btn btn-danger" onclick="clearRemoteWiFi()">🗑️ Xóa Wi-Fi Đã Lưu (Về Gốc)</button>
                            <div class="status-box" id="wifi-ota-status">Nhập Wi-Fi mới để đồng bộ OTA xuống 2 mạch</div>
                        </div>
                    </div>

                    <!-- 6. CHIA SẺ LINK -->
                    <div class="panel-section" id="panel-share">
                        <div class="card-group">
                            <div class="card-group-title">Link Internet (Cloudflare — Mọi Mạng)</div>
                            <input type="text" class="input-full" id="share-tunnel-url" readonly value="Đang lấy link Internet..." style="color:#0be881; font-weight:bold;" onclick="copyShareLink('share-tunnel-url')" />
                            <button class="btn" onclick="copyShareLink('share-tunnel-url')">📋 Copy Link Internet</button>
                        </div>
                        <div class="card-group">
                            <div class="card-group-title">Link LAN Nội Bộ (Cùng Wi-Fi)</div>
                            <input type="text" class="input-full" id="share-lan-url" readonly value="http://127.0.0.1:8000" style="color:#ffd32a; font-weight:bold;" onclick="copyShareLink('share-lan-url')" />
                            <button class="btn btn-secondary" onclick="copyShareLink('share-lan-url')">📋 Copy Link LAN</button>
                        </div>
                        <div class="status-box" id="copy-link-status" style="color:#0be881;">Bấm Copy để gửi cho điện thoại / máy khác</div>
                    </div>
                </div>
            </div>

            <!-- ===== KHU VỰC CHÍNH BÊN PHẢI ===== -->
            <div class="main-area">
                <header class="topbar">
                    <div class="topbar-left">
                        <span class="pill pill-sec">🔒 X-AGV-Key</span>
                        <span class="pill pill-beacon" id="hdr-beacon-pill" onclick="openPanel('zone', '📡 Định vị Kho 1m')">📡 Kho 1m: Chưa thấy</span>
                        <span class="pill pill-ai" id="hdr-ai-pill" onclick="openPanel('ai', '🧠 AI Tự Học Lái')">🧠 AI: Sẵn sàng</span>
                        <span class="pill pill-wifi" id="hdr-wifi-pill" onclick="openPanel('wifi', '📶 Cài Đặt Wi-Fi 2 ESP')" title="Mạng Wi-Fi đang kết nối">📶 Wi-Fi: Đang kiểm tra...</span>
                    </div>
                    <div class="view-tabs">
                        <button class="view-tab active" id="tab-all" onclick="setViewMode('all')">⊞ Xem cả 3</button>
                        <button class="view-tab" id="tab-cam" onclick="setViewMode('cam')">📷 Camera</button>
                        <button class="view-tab" id="tab-slam" onclick="setViewMode('slam')">🗺️ SLAM</button>
                        <button class="view-tab" id="tab-sonar" onclick="setViewMode('sonar')">📡 Siêu âm</button>
                    </div>
                </header>

                <main class="viewport" id="viewport">
                    <section class="feed-card" id="card-cam">
                        <div class="feed-head"><span>📷 Camera Stream (YOLOv8 + QR)</span></div>
                        <div class="feed-body" id="camera-box">
                            <img id="camera-feed" src="" alt="Camera Feed" style="display:none;" />
                            <canvas id="ai-overlay" style="position:absolute; top:0; left:0; width:100%; height:100%; pointer-events:none;"></canvas>
                            <span class="wait-text" id="cam-wait-text">Đang khởi tạo luồng video...</span>
                        </div>
                    </section>

                    <section class="feed-card" id="card-slam">
                        <div class="feed-head"><span>🗺️ Bản Đồ SLAM (YDLidar X2)</span></div>
                        <div class="feed-body" id="map-box">
                            <img id="map-feed" src="" alt="SLAM Map" style="display:none;" />
                            <span class="wait-text" id="map-wait-text">Đang khởi tạo bản đồ...</span>
                        </div>
                    </section>

                    <section class="feed-card" id="card-sonar">
                        <div class="feed-head"><span>📡 Bản Đồ Siêu Âm (HC-SR05 — Phanh 20cm)</span></div>
                        <div class="feed-body" id="sonar-box">
                            <img id="sonar-feed" src="" alt="Ultrasonic Map" style="display:none;" />
                            <span class="wait-text" id="sonar-wait-text">Đang khởi tạo bản đồ siêu âm...</span>
                        </div>
                    </section>
                </main>

                <footer class="drive-dock">
                    <div class="drive-hint">🎮 <b>Nhấn GIỮ W/A/S/D để chạy — THẢ TAY là dừng</b></div>
                    <div class="drive-keys">
                        <button class="ctrl-btn" id="btn-W" data-hold-cmd="W">W ▲</button>
                        <button class="ctrl-btn" id="btn-A" data-hold-cmd="A">A ◀</button>
                        <button class="ctrl-btn" id="btn-S" data-hold-cmd="S">S ▼</button>
                        <button class="ctrl-btn" id="btn-D" data-hold-cmd="D">D ▶</button>
                        <button class="ctrl-btn btn-grab" onclick="sendCmd('G')">Gắp (G)</button>
                        <button class="ctrl-btn btn-stop" onclick="forceStopAGV()">Dừng (X)</button>
                    </div>
                    <div class="drive-status" id="cmd-status">Sẵn sàng điều khiển</div>
                </footer>
            </div>
        </div>

        <script>
            // ===== MENU SIDEBAR, DRAWER & CHẾ ĐỘ XEM =====
            var currentPanelId = null;

            function toggleSidebar() {
                document.getElementById('sidebar').classList.toggle('collapsed');
            }

            function openPanel(id, title) {
                var drawer = document.getElementById('drawer');
                var backdrop = document.getElementById('drawer-backdrop');
                if (currentPanelId === id && drawer.classList.contains('open')) {
                    closePanel();
                    return;
                }
                currentPanelId = id;
                document.getElementById('drawer-title').innerHTML = title;
                document.querySelectorAll('.panel-section').forEach(function(el) { el.classList.remove('active'); });
                document.querySelectorAll('.nav-item').forEach(function(el) { el.classList.remove('active'); });
                var sec = document.getElementById('panel-' + id);
                var nav = document.getElementById('nav-' + id);
                if (sec) sec.classList.add('active');
                if (nav) nav.classList.add('active');
                drawer.classList.add('open');
                backdrop.classList.add('open');
            }

            function closePanel() {
                document.getElementById('drawer').classList.remove('open');
                document.getElementById('drawer-backdrop').classList.remove('open');
                document.querySelectorAll('.nav-item').forEach(function(el) { el.classList.remove('active'); });
                currentPanelId = null;
            }

            function setViewMode(mode) {
                var vp = document.getElementById('viewport');
                var cards = {
                    cam: document.getElementById('card-cam'),
                    slam: document.getElementById('card-slam'),
                    sonar: document.getElementById('card-sonar')
                };
                document.querySelectorAll('.view-tab').forEach(function(t) { t.classList.remove('active'); });
                var tab = document.getElementById('tab-' + mode);
                if (tab) tab.classList.add('active');

                if (mode === 'all') {
                    vp.classList.remove('focus-mode');
                    Object.keys(cards).forEach(function(k) { cards[k].classList.remove('hidden'); });
                } else {
                    vp.classList.add('focus-mode');
                    Object.keys(cards).forEach(function(k) {
                        if (k === mode) cards[k].classList.remove('hidden');
                        else cards[k].classList.add('hidden');
                    });
                }
            }

            // ===== WEBSOCKET NHẬN DỮ LIỆU REALTIME =====
            var wsProtocol = (location.protocol === "https:") ? "wss://" : "ws://";
            var ws = new WebSocket(wsProtocol + location.host + "/ws");
            var camImg = document.getElementById('camera-feed');
            var aiCanvas = document.getElementById('ai-overlay');
            var aiCtx = aiCanvas.getContext('2d');
            var camWaitText = document.getElementById('cam-wait-text');
            var mapImg = document.getElementById('map-feed');
            var mapWaitText = document.getElementById('map-wait-text');
            var sonarImg = document.getElementById('sonar-feed');
            var sonarWaitText = document.getElementById('sonar-wait-text');

            function drawOverlay(meta) {
                if (!meta) return;
                var w = meta.w || 320;
                var h = meta.h || 240;
                if (aiCanvas.width !== w) aiCanvas.width = w;
                if (aiCanvas.height !== h) aiCanvas.height = h;
                aiCtx.clearRect(0, 0, w, h);

                aiCtx.fillStyle = "rgba(0, 0, 0, 0.45)";
                aiCtx.fillRect(4, 4, 175, 22);
                aiCtx.font = "bold 12px Segoe UI, sans-serif";
                aiCtx.fillStyle = "#0be881";
                aiCtx.fillText("FPS: " + meta.fps + " | AI: " + meta.ai_fps, 10, 19);

                if (meta.boxes && meta.boxes.length > 0) {
                    aiCtx.strokeStyle = "#00d8d6";
                    aiCtx.lineWidth = 2;
                    aiCtx.fillStyle = "#00d8d6";
                    for (var i = 0; i < meta.boxes.length; i++) {
                        var b = meta.boxes[i];
                        aiCtx.strokeRect(b.x1, b.y1, b.x2 - b.x1, b.y2 - b.y1);
                        aiCtx.fillText(b.label, b.x1, Math.max(14, b.y1 - 4));
                    }
                }
                if (meta.qr) {
                    aiCtx.fillStyle = "#ffd32a";
                    aiCtx.font = "bold 14px Segoe UI, sans-serif";
                    aiCtx.fillText("QR: " + meta.qr, 10, h - 12);
                }
            }

            ws.onmessage = function(event) {
                var msg = JSON.parse(event.data);
                if (msg.camera) {
                    camImg.style.display = "block";
                    camWaitText.style.display = "none";
                    camImg.src = "data:image/jpeg;base64," + msg.camera;
                }
                if (msg.meta) { drawOverlay(msg.meta); }
                if (msg.map) {
                    mapImg.style.display = "block";
                    mapWaitText.style.display = "none";
                    mapImg.src = "data:image/jpeg;base64," + msg.map;
                }
                if (msg.sonar_map) {
                    sonarImg.style.display = "block";
                    sonarWaitText.style.display = "none";
                    sonarImg.src = "data:image/jpeg;base64," + msg.sonar_map;
                }
                if (msg.dataset) { updateDatasetUI(msg.dataset); }
                if (msg.beacon) { updateBeaconUI(msg.beacon); }
                if (msg.nav_ai) { updateNavAIUI(msg.nav_ai); }
                if (msg.wifi) { updateWifiUI(msg.wifi); }
            };

            // ===== API CAMERA & LIDAR =====
            async function changeCamera() {
                var src = document.getElementById('cam-url').value;
                await fetch('/api/camera', {
                    method: 'POST', headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({source: src})
                });
            }
            async function transformCam(action) {
                await fetch('/api/camera/transform', {
                    method: 'POST', headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({action: action})
                });
            }
            async function resetMap() { await fetch('/api/reset_map', {method: 'POST'}); }
            async function rotateLidar(deg) { await fetch('/api/lidar/rotate?deg=' + deg, {method: 'POST'}); }

            // ===== API ĐỊNH VỊ KHO 3M =====
            function updateBeaconUI(b) {
                if (!b) return;
                var badge = document.getElementById('beacon-live-badge');
                var st = document.getElementById('zone-search-status');
                var hdr = document.getElementById('hdr-beacon-pill');
                var dot = document.getElementById('dot-zone');
                var dirTxt = document.getElementById('beacon-dir-text');
                var earL = document.getElementById('ear-left-rssi');
                var earR = document.getElementById('ear-right-rssi');
                var calInfo = document.getElementById('ear-cal-info');
                dot.className = 'nav-dot';

                if (earL) {
                    earL.innerText = b.c3_online
                        ? ("👂 Trái (C3): " + (b.c3_rssi ? (b.c3_rssi + " dBm") : "Đang dò..."))
                        : "👂 Trái (C3): Chưa cắm P2";
                    earL.style.color = b.c3_online ? "#0be881" : "#8b9bb0";
                }
                if (earR) {
                    earR.innerText = "👂 Phải (S3): " + (b.rssi ? (b.rssi + " dBm") : "-- dBm");
                    earR.style.color = b.rssi ? "#00d8d6" : "#8b9bb0";
                }
                if (calInfo && typeof b.cal_offset_db !== 'undefined') {
                    calInfo.innerText = "Bù lệch 0° đang lưu trong Flash: " + (b.cal_offset_db >= 0 ? "+" : "") + b.cal_offset_db + " dB";
                }
                if (dirTxt) {
                    if (b.has_dir) {
                        var angStr = (b.bearing_deg >= 0 ? "+" : "") + b.bearing_deg + "°";
                        dirTxt.innerText = b.dir_label + " (" + angStr + ")";
                        dirTxt.style.color = (Math.abs(b.bearing_deg) <= 18) ? "#0be881" : "#ffd32a";
                    } else {
                        dirTxt.innerText = b.dir_label || "Chưa định hướng";
                        dirTxt.style.color = "#8b9bb0";
                    }
                }

                var dirShort = b.has_dir ? (" | " + (b.bearing_deg >= 0 ? "+" : "") + b.bearing_deg + "°") : "";
                if (b.online) {
                    if (b.in_zone) {
                        badge.style.background = "#05c46b"; badge.style.color = "#111820";
                        badge.innerText = "✅ TRONG VÙNG 1M | Z" + b.zone_id + ": " + b.dist_m.toFixed(2) + "m" + dirShort + " [" + b.mode + "]";
                        hdr.style.background = "rgba(5,196,107,0.22)"; hdr.style.color = "#0be881"; hdr.style.borderColor = "#05c46b";
                        hdr.innerText = "📡 Kho Z" + b.zone_id + ": " + b.dist_m.toFixed(2) + "m" + dirShort + " (TRONG 1m)";
                        dot.classList.add('on-green');
                    } else {
                        badge.style.background = "#ffa801"; badge.style.color = "#111820";
                        badge.innerText = "📡 NGOÀI VÙNG 1M | Z" + b.zone_id + ": " + b.dist_m.toFixed(2) + "m" + dirShort + " [" + b.mode + "]";
                        hdr.style.background = "rgba(255,168,1,0.22)"; hdr.style.color = "#ffd32a"; hdr.style.borderColor = "#ffa801";
                        hdr.innerText = "📡 Kho Z" + b.zone_id + ": " + b.dist_m.toFixed(2) + "m" + dirShort;
                        dot.classList.add('on-yellow');
                    }
                } else {
                    badge.style.background = "#32404e"; badge.style.color = "#ffffff";
                    badge.innerText = b.c3_online ? "C3 Đã Kết Nối Cổng P2 | Đang chờ bật Trạm Kho..." : "Chưa thấy Trạm AGV_BEACON_Z1";
                    hdr.style.background = "#26313d"; hdr.style.color = "#cbd5e1"; hdr.style.borderColor = "#3c4d60";
                    hdr.innerText = b.c3_online ? "📡 Kho 1m: C3 Sẵn sàng" : "📡 Kho 1m: Chưa thấy";
                }
                if (b.active) { dot.className = 'nav-dot on-green'; }
                if (b.search_msg) { st.innerText = b.search_msg; }
            }

            async function calibrateBeaconZero(act) {
                var res = await fetch('/api/beacon/calibrate', {
                    method: 'POST', headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({action: act || 'ZERO'})
                });
                var data = await res.json();
                document.getElementById('zone-search-status').innerText = data.message;
            }

            async function startZoneSearch() {
                var target = document.getElementById('zone-target-input').value.trim();
                var res = await fetch('/api/zone_search/start', {
                    method: 'POST', headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({target: target})
                });
                var data = await res.json();
                document.getElementById('zone-search-status').innerText = data.message;
            }
            async function stopZoneSearch() {
                var res = await fetch('/api/zone_search/stop', {method: 'POST'});
                var data = await res.json();
                document.getElementById('zone-search-status').innerText = data.message;
            }

            // ===== API AI TỰ HỌC (IMITATION LEARNING) =====
            var lastNavSessionsSig = "";
            function renderNavSessions(n) {
                var box = document.getElementById('nav-ai-sessions');
                if (!box) return;
                var list = (n.sessions || []).filter(function(s) {
                    return !(n.recording && n.current_session_id && s.id === n.current_session_id);
                });
                var sig = list.map(function(s) { return s.id + ":" + s.count; }).join("|");
                if (sig === lastNavSessionsSig) return;
                lastNavSessionsSig = sig;

                if (list.length === 0) {
                    box.innerHTML = '<div style="font-size:12px; color:#8b9bb4;">Chưa có phiên ghi mẫu nào được lưu.</div>';
                    return;
                }
                box.innerHTML = list.map(function(s) {
                    var c = s.counts || {};
                    var detail = "W:" + (c.W || 0) + " A:" + (c.A || 0) + " D:" + (c.D || 0) + " S:" + (c.S || 0) + " X:" + (c.X || 0);
                    return '<div style="display:flex; align-items:center; justify-content:space-between; gap:8px; padding:7px 9px; background:#0f1419; border:1px solid #2c3947; border-radius:7px;">'
                        + '<div style="min-width:0;">'
                        + '<div style="font-size:12.5px; font-weight:700; color:#e6edf3;">🕒 ' + s.label + ' — <span style="color:#0be881;">' + s.count + ' mẫu</span></div>'
                        + '<div style="font-size:11px; color:#8b9bb4; margin-top:2px;">' + detail + '</div>'
                        + '</div>'
                        + '<button class="btn btn-danger" style="padding:4px 8px; font-size:11.5px; flex-shrink:0;" data-sid="' + s.id + '" onclick="deleteNavSession(this.dataset.sid)">🗑️ Xóa</button>'
                        + '</div>';
                }).join('');
            }

            function updateNavAIUI(n) {
                if (!n) return;
                var btnRec = document.getElementById('btn-nav-rec');
                var btnTrain = document.getElementById('btn-nav-train');
                var btnAuto = document.getElementById('btn-nav-auto');
                var statsEl = document.getElementById('nav-ai-stats');
                var stEl = document.getElementById('nav-ai-status');
                var hdr = document.getElementById('hdr-ai-pill');
                var dot = document.getElementById('dot-ai');
                dot.className = 'nav-dot';

                if (n.recording) {
                    btnRec.style.background = "#ff3f34"; btnRec.style.color = "#fff";
                    btnRec.innerText = "⏹ Dừng Ghi Mẫu (" + n.total_samples + ")";
                    hdr.innerText = "🔴 AI: Đang ghi (" + n.total_samples + ")";
                    dot.classList.add('on-red');
                } else {
                    btnRec.style.background = "#ffa801"; btnRec.style.color = "#111820";
                    btnRec.innerText = "🔴 Ghi Dữ Liệu Lái Mẫu";
                }

                if (n.training_in_progress) {
                    btnTrain.disabled = true;
                    btnTrain.innerText = "⏳ Đang Train (" + n.train_epoch + "/" + n.train_total_epochs + ")";
                    hdr.innerText = "⏳ AI: Train " + n.train_epoch + "/" + n.train_total_epochs;
                    dot.classList.add('on-yellow');
                } else {
                    btnTrain.disabled = false;
                    btnTrain.innerText = "🎓 Train AI (60 epochs)";
                }

                if (n.autopilot_active) {
                    btnAuto.style.background = "#0be881"; btnAuto.innerText = "🤖 Đang Tự Lái...";
                    hdr.innerText = "🤖 AI: Đang Tự Lái";
                    dot.classList.add('on-green');
                } else {
                    btnAuto.style.background = "#05c46b"; btnAuto.innerText = "🤖 Chạy AI Tự Học";
                    if (!n.recording && !n.training_in_progress) {
                        hdr.innerText = "🧠 AI: " + (n.model_loaded ? ("Sẵn sàng (" + n.total_samples + " mẫu)") : "Chưa Train");
                    }
                }

                var modelTxt = n.model_loaded ? ("Đã nạp (Val " + (n.val_acc * 100).toFixed(1) + "%)") : "Chưa có";
                statsEl.innerText = "Tổng kho: " + n.total_samples + " mẫu | Model: " + modelTxt;
                if (n.status_message) { stEl.innerText = n.status_message; }
                renderNavSessions(n);
            }

            async function deleteNavSession(sessionId) {
                if (!confirm("Xóa toàn bộ các mẫu trong lần ghi này?")) return;
                var res = await fetch('/api/nav_ai/session/delete', {
                    method: 'POST', headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({session_id: sessionId})
                });
                updateNavAIUI(await res.json());
            }

            async function toggleNavRecord() {
                var res = await fetch('/api/nav_ai/record/toggle', {method: 'POST'});
                updateNavAIUI(await res.json());
            }
            async function trainNavAI() {
                var res = await fetch('/api/nav_ai/train', {method: 'POST'});
                document.getElementById('nav-ai-status').innerText = (await res.json()).message;
            }
            async function startNavAutopilot() {
                var res = await fetch('/api/nav_ai/autopilot/start', {method: 'POST'});
                document.getElementById('nav-ai-status').innerText = (await res.json()).message;
            }
            async function stopNavAutopilot() {
                var res = await fetch('/api/nav_ai/autopilot/stop', {method: 'POST'});
                document.getElementById('nav-ai-status').innerText = (await res.json()).message;
            }
            async function clearNavDataset() {
                if (!confirm("Bạn có chắc muốn xóa toàn bộ dữ liệu lái mẫu đã ghi?")) return;
                var res = await fetch('/api/nav_ai/dataset/clear', {method: 'POST'});
                updateNavAIUI(await res.json());
            }
            fetch('/api/nav_ai/status').then(r => r.json()).then(d => updateNavAIUI(d)).catch(() => {});

            // ===== API WI-FI TỪ XA =====
            async function pushRemoteWiFi() {
                var ssid = document.getElementById('remote-ssid').value.trim();
                var pass = document.getElementById('remote-pass').value.trim();
                if (!ssid) { alert("Vui lòng nhập Tên Wi-Fi 2.4GHz!"); return; }
                var res = await fetch('/api/wifi_config', {
                    method: 'POST', headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({ssid: ssid, password: pass})
                });
                document.getElementById('wifi-ota-status').innerText = (await res.json()).status;
            }
            async function clearRemoteWiFi() {
                if (!confirm("Bạn có chắc muốn XÓA Wi-Fi đã lưu trong Flash của cả 2 ESP để quay về Wi-Fi mặc định?")) return;
                var res = await fetch('/api/wifi_config', {
                    method: 'POST', headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({ssid: "CLEAR", password: ""})
                });
                document.getElementById('wifi-ota-status').innerText = (await res.json()).status;
            }
            function updateWifiUI(w) {
                if (!w) return;
                var pill = document.getElementById('hdr-wifi-pill');
                if (!pill) return;
                pill.innerText = "📶 Wi-Fi: " + (w.display || "Không rõ");
                pill.title = "Máy chủ: " + (w.server_ssid || "Không rõ")
                    + " | ESP32-S3: " + (w.agv_s3_ssid || "Chưa kết nối")
                    + " | ESP32-CAM: " + (w.agv_cam_ssid || "Chưa kết nối")
                    + " | IP: " + (w.lan_ip || "");
            }
            fetch('/api/wifi_status').then(r => r.json()).then(d => updateWifiUI(d)).catch(() => {});

            // ===== API DATASET YOLOV8 =====
            function updateDatasetUI(ds) {
                if (!ds) return;
                var statusEl = document.getElementById('dataset-status');
                var btnAuto = document.getElementById('btn-auto-cap');
                var dot = document.getElementById('dot-dataset');
                dot.className = 'nav-dot';
                if (ds.active) {
                    btnAuto.style.background = "#ff3f34"; btnAuto.style.color = "white";
                    btnAuto.innerText = "🛑 Dừng Chụp Tự Động (" + ds.captured + "/" + ds.target + ")";
                    statusEl.innerText = "⚡ Đang chụp: " + ds.captured + "/" + ds.target + " | Tổng kho: " + ds.total_files + " ảnh";
                    dot.classList.add('on-yellow');
                } else {
                    btnAuto.style.background = "#ff9f1a"; btnAuto.style.color = "#111820";
                    btnAuto.innerText = "⚡ Tự Động Chụp 150 Ảnh (0.5s/tấm)";
                    statusEl.innerText = "📁 Tổng kho (dataset_thung_hang): " + ds.total_files + " ảnh";
                }
            }
            async function captureOneDataset() {
                var res = await fetch('/api/dataset/capture_one', {method: 'POST'});
                document.getElementById('dataset-status').innerText = (await res.json()).message;
            }
            async function toggleAutoDataset() {
                var res = await fetch('/api/dataset/toggle_auto', {method: 'POST'});
                updateDatasetUI(await res.json());
            }
            fetch('/api/dataset/status').then(r => r.json()).then(d => updateDatasetUI(d)).catch(() => {});

            // ===== API ĐIỀU KHIỂN CÁNH TAY ROBOT 4DOF =====
            var armSendTimers = {};
            function setArmJoint(ch, val) {
                var el = document.getElementById('arm-v' + ch);
                if (el) el.innerText = val + "°";
                if (armSendTimers[ch]) clearTimeout(armSendTimers[ch]);
                armSendTimers[ch] = setTimeout(function() {
                    sendArmCmd("SET|" + ch + "|" + val);
                }, 70);
            }

            async function sendArmCmd(cmdStr) {
                try {
                    var res = await fetch('/api/arm/command', {
                        method: 'POST', headers: {'Content-Type': 'application/json'},
                        body: JSON.stringify({cmd: cmdStr})
                    });
                    var d = await res.json();
                    var st = document.getElementById('arm-status-box');
                    if (st) st.innerText = d.message || ("Đã gửi: " + cmdStr);
                } catch (e) {}
            }

            // ===== API CHIA SẺ LINK =====
            var shareLinkTimer = null;
            async function refreshShareLinks() {
                try {
                    var res = await fetch('/api/share_links');
                    var data = await res.json();
                    if (data.lan_url) document.getElementById('share-lan-url').value = data.lan_url;
                    if (data.tunnel_url) {
                        document.getElementById('share-tunnel-url').value = data.tunnel_url;
                        if (data.tunnel_url.indexOf("https://") === 0 && shareLinkTimer) {
                            clearInterval(shareLinkTimer); shareLinkTimer = null;
                        }
                    }
                } catch (e) {}
            }
            refreshShareLinks();
            shareLinkTimer = setInterval(refreshShareLinks, 3000);

            function copyShareLink(inputId) {
                var inp = document.getElementById(inputId);
                var val = inp.value;
                if (!val || val.indexOf("http") !== 0) {
                    alert("Đường hầm Cloudflare đang khởi tạo, vui lòng đợi vài giây!");
                    return;
                }
                navigator.clipboard.writeText(val).then(function() {
                    document.getElementById('copy-link-status').innerText = "✅ Đã Copy: " + val;
                }).catch(function() {
                    inp.select(); document.execCommand('copy');
                    document.getElementById('copy-link-status').innerText = "✅ Đã Copy!";
                });
            }

            // ===== ĐIỀU KHIỂN W/A/S/D KIỂU NHẤN GIỮ ĐA PHÍM (W+A, W+D, S+A, S+D) — THẢ TAY RA (DỪNG NGAY) =====
            var heldKeys = new Set();
            var activeHoldCmd = null;
            var holdHeartbeatTimer = null;
            var holdCmdInFlight = false;
            var holdCmdInFlightAt = 0;

            async function sendCmd(cmd, isHeartbeat) {
                // Ưu tiên đẩy tức thì 0.1ms qua ống WebSocket Dashboard đang mở sẵn (không tốn thời gian bắt tay HTTP)
                if (typeof ws !== 'undefined' && ws && ws.readyState === WebSocket.OPEN) {
                    ws.send("CMD:" + cmd);
                    document.getElementById('cmd-status').innerText = "⚡ Lệnh tức thì: " + cmd;
                    return;
                }
                if (isHeartbeat && holdCmdInFlight && (Date.now() - holdCmdInFlightAt) < 1500) return;
                holdCmdInFlight = true;
                holdCmdInFlightAt = Date.now();
                try {
                    var res = await fetch('/api/control', {
                        method: 'POST', headers: {'Content-Type': 'application/json'},
                        body: JSON.stringify({command: cmd})
                    });
                    var data = await res.json();
                    document.getElementById('cmd-status').innerText = data.status;
                } catch (e) {} finally {
                    holdCmdInFlight = false;
                }
            }

            function computeCombinedCmd() {
                var fwd = (heldKeys.has('W') ? 1 : 0) - (heldKeys.has('S') ? 1 : 0);
                var turn = (heldKeys.has('D') ? 1 : 0) - (heldKeys.has('A') ? 1 : 0);
                if (fwd > 0 && turn < 0) return '1'; // W + A: Tiến cua trái
                if (fwd > 0 && turn > 0) return '2'; // W + D: Tiến cua phải
                if (fwd < 0 && turn < 0) return '3'; // S + A: Lùi cua trái
                if (fwd < 0 && turn > 0) return '4'; // S + D: Lùi cua phải
                if (fwd > 0) return 'W';
                if (fwd < 0) return 'S';
                if (turn < 0) return 'A';
                if (turn > 0) return 'D';
                return null;
            }

            function setHoldButtonVisual() {
                ['W', 'A', 'S', 'D'].forEach(function(k) {
                    var el = document.getElementById('btn-' + k);
                    if (!el) return;
                    if (heldKeys.has(k)) el.classList.add('holding');
                    else el.classList.remove('holding');
                });
            }

            function clearHoldHeartbeat() {
                if (holdHeartbeatTimer !== null) {
                    clearInterval(holdHeartbeatTimer);
                    holdHeartbeatTimer = null;
                }
            }

            function syncHoldDriveState() {
                setHoldButtonVisual();
                var nextCmd = computeCombinedCmd();
                if (nextCmd === null) {
                    var wasMoving = (activeHoldCmd !== null);
                    activeHoldCmd = null;
                    clearHoldHeartbeat();
                    if (wasMoving) sendCmd('X', false);
                    return;
                }
                if (nextCmd !== activeHoldCmd || holdHeartbeatTimer === null) {
                    clearHoldHeartbeat();
                    activeHoldCmd = nextCmd;
                    sendCmd(nextCmd, false);
                    holdHeartbeatTimer = setInterval(function() {
                        if (activeHoldCmd !== null) sendCmd(activeHoldCmd, true);
                    }, 180);
                }
            }

            function startHoldDrive(cmd) {
                heldKeys.add(cmd);
                syncHoldDriveState();
            }

            function stopHoldDrive(cmd) {
                if (cmd) heldKeys.delete(cmd);
                else heldKeys.clear();
                syncHoldDriveState();
            }

            function forceStopAGV() {
                heldKeys.clear();
                activeHoldCmd = null;
                clearHoldHeartbeat();
                setHoldButtonVisual();
                sendCmd('X', false);
            }

            // Gắn sự kiện nhấn giữ cho cả Chuột & Cảm ứng điện thoại (Pointer Events)
            document.querySelectorAll('[data-hold-cmd]').forEach(function(btn) {
                var cmd = btn.getAttribute('data-hold-cmd');
                btn.addEventListener('pointerdown', function(e) {
                    e.preventDefault();
                    if (btn.setPointerCapture) {
                        try { btn.setPointerCapture(e.pointerId); } catch (_) {}
                    }
                    startHoldDrive(cmd);
                });
                btn.addEventListener('pointerup', function(e) {
                    e.preventDefault();
                    stopHoldDrive(cmd);
                });
                btn.addEventListener('pointercancel', function() { stopHoldDrive(cmd); });
                btn.addEventListener('lostpointercapture', function() { stopHoldDrive(cmd); });
                btn.addEventListener('contextmenu', function(e) { e.preventDefault(); });
            });

            // Gắn sự kiện bàn phím: Nhấn giữ W/A/S/D để đi, nhả phím là dừng X ngay!
            document.addEventListener('keydown', function(e) {
                if (e.key === 'Escape') { closePanel(); return; }
                if (document.activeElement && document.activeElement.tagName === 'INPUT') return;
                var key = e.key.toUpperCase();
                if (['W', 'A', 'S', 'D'].includes(key)) {
                    if (e.repeat) return; // Chống gửi lặp liên tục khi giữ phím
                    e.preventDefault();
                    startHoldDrive(key);
                } else if (key === 'G') {
                    sendCmd('G');
                } else if (key === 'X' || key === ' ') {
                    e.preventDefault();
                    forceStopAGV();
                }
            });

            document.addEventListener('keyup', function(e) {
                if (document.activeElement && document.activeElement.tagName === 'INPUT') return;
                var key = e.key.toUpperCase();
                if (['W', 'A', 'S', 'D'].includes(key)) {
                    stopHoldDrive(key);
                }
            });

            // An toàn tuyệt đối: nếu chuyển cửa sổ/tab khi đang giữ phím -> lập tức dừng xe!
            window.addEventListener('blur', function() {
                if (heldKeys.size > 0 || activeHoldCmd !== null) forceStopAGV();
            });
            document.addEventListener('visibilitychange', function() {
                if (document.hidden && (heldKeys.size > 0 || activeHoldCmd !== null)) forceStopAGV();
            });
        </script>
    </body>
</html>
"""

@app.get("/")
async def get():
    return HTMLResponse(HTML)

@app.post("/api/camera")
async def set_camera(req: CameraSourceRequest):
    ok = vision_ai.set_camera_source(req.source)
    return {"success": ok, "source": req.source}

@app.post("/api/camera/transform")
async def transform_camera(req: CameraTransformRequest):
    act = req.action
    if act == "rotate_90":
        vision_ai.set_transform(rotate_mode=vision_ai.rotate_mode + 1)
    elif act == "rotate_180":
        vision_ai.set_transform(rotate_mode=vision_ai.rotate_mode + 2)
    elif act == "flip_h":
        vision_ai.set_transform(flip_h=not vision_ai.flip_h)
    elif act == "flip_v":
        vision_ai.set_transform(flip_v=not vision_ai.flip_v)
    return {
        "rotate_deg": vision_ai.rotate_mode * 90,
        "flip_h": vision_ai.flip_h,
        "flip_v": vision_ai.flip_v
    }

@app.post("/api/reset_map")
async def reset_map():
    slam_mapper.reset_map()
    return {"success": True}

@app.post("/api/lidar/rotate")
async def rotate_lidar(deg: float = 15.0):
    new_offset = slam_mapper.rotate_lidar_offset(deg)
    return {"success": True, "lidar_offset_deg": new_offset}

@app.post("/api/control")
async def control_agv(req: ControlCommandRequest):
    global zone_search_active, zone_search_msg
    # Nếu người dùng bấm phím điều khiển tay -> tự động nhường quyền khỏi chế độ tự tìm hàng / AI tự học
    if zone_search_active:
        zone_search_active = False
        slam_mapper.auto_search_state = "IDLE"
        zone_search_msg = "Đã dừng chế độ tự tìm hàng (Chuyển sang lái tay)"
    if nav_ai.autopilot_active:
        nav_ai.autopilot_active = False
        nav_ai.status_message = "Đã dừng AI Tự Học (Chuyển sang lái tay / DAgger)"
    nav_ai.record_manual_command(req.command)
    status_msg = await lidar_server.send_command(req.command)
    return {"status": status_msg}

@app.post("/api/zone_search/start")
async def api_start_zone_search(req: ZoneSearchRequest):
    global zone_search_active, zone_search_target, zone_search_prev_dist_cm, zone_search_patrol_step, zone_search_msg
    if nav_ai.autopilot_active:
        nav_ai.stop_autopilot()
    zone_search_target = req.target.strip()
    zone_search_prev_dist_cm = 0
    zone_search_patrol_step = 0
    zone_search_active = True
    slam_mapper.auto_search_target = zone_search_target
    slam_mapper.auto_search_state = "APPROACHING_ZONE"
    zone_search_msg = f"🚀 Đã bật tự tìm '{zone_search_target or 'thùng hàng bất kỳ'}' trong vùng kho 1m!"
    print(f"[*] [ZONE-1M] {zone_search_msg}")
    return {"success": True, "message": zone_search_msg}

@app.post("/api/zone_search/stop")
async def api_stop_zone_search():
    global zone_search_active, zone_search_msg
    zone_search_active = False
    slam_mapper.auto_search_state = "IDLE"
    zone_search_msg = "⏹ Đã dừng tìm hàng tự động."
    await lidar_server.send_command("X")
    return {"success": True, "message": zone_search_msg}

@app.get("/api/zone_search/status")
async def api_zone_search_status():
    st = slam_mapper.get_beacon_status()
    st["active"] = zone_search_active
    st["search_msg"] = zone_search_msg
    return st

@app.post("/api/beacon/calibrate")
async def api_beacon_calibrate(req: BeaconCalibrateRequest):
    global pending_s3_arm_cmd
    act = (req.action or "ZERO").strip().upper()
    if act not in ("ZERO", "RESET"):
        act = "ZERO"
    wire_cmd = f"#BCAL:{act}\n"
    if not lidar_server.push_udp_payload_now(wire_cmd):
        pending_s3_arm_cmd = wire_cmd
    msg = slam_mapper.calibrate_server_dual_ear(act)
    print(f"[*] [DUAL-EAR] {msg}")
    return {"success": True, "message": msg}

# === [MỚI NÂNG CẤP - API IMITATION LEARNING (HỌC BẮT CHƯỚC LÁI XE TỰ HÀNH)] ===
@app.get("/api/nav_ai/status")
async def api_nav_ai_status():
    return nav_ai.get_status()

@app.post("/api/nav_ai/record/toggle")
async def api_nav_ai_toggle_record():
    return nav_ai.toggle_recording()

@app.post("/api/nav_ai/train")
async def api_nav_ai_train():
    return nav_ai.start_training_async(epochs=60)

@app.post("/api/nav_ai/autopilot/start")
async def api_nav_ai_autopilot_start():
    global zone_search_active, zone_search_msg
    if zone_search_active:
        zone_search_active = False
        slam_mapper.auto_search_state = "IDLE"
        zone_search_msg = "Đã tắt Tìm Vùng 1m (Chuyển sang AI Tự Học)"
    return nav_ai.start_autopilot()

@app.post("/api/nav_ai/autopilot/stop")
async def api_nav_ai_autopilot_stop():
    res = nav_ai.stop_autopilot()
    await lidar_server.send_command("X")
    return res

@app.post("/api/nav_ai/dataset/clear")
async def api_nav_ai_dataset_clear():
    return nav_ai.clear_dataset()

@app.post("/api/nav_ai/session/delete")
async def api_nav_ai_session_delete(req: DeleteNavSessionRequest):
    return nav_ai.delete_session(req.session_id)

# === [MỚI NÂNG CẤP - API CẬP NHẬT WIFI TỪ XA CHO CẢ ESP32-CAM & ESP32-S3] ===
@app.get("/api/wifi_status")
async def api_wifi_status():
    return get_wifi_status()

@app.post("/api/wifi_config")
async def update_remote_wifi(req: RemoteWiFiConfigRequest):
    global pending_cam_wifi_cfg, pending_s3_wifi_cfg
    if req.ssid.strip() == "CLEAR":
        cfg_str = "#WIFI:CLEAR\n"
        pending_cam_wifi_cfg = cfg_str
        if not lidar_server.push_udp_payload_now(cfg_str):
            pending_s3_wifi_cfg = cfg_str
        print("[*] [WIFI-OTA] Đã gửi lệnh XÓA FLASH về mặc định cho cả 2 ESP32!")
        return {"status": "Đã gửi lệnh XÓA Wi-Fi đã lưu về mặc định cho cả 2 ESP!"}
    cfg_str = f"#WIFI:{req.ssid.strip()}|{req.password.strip()}\n"
    pending_cam_wifi_cfg = cfg_str
    if not lidar_server.push_udp_payload_now(cfg_str):
        pending_s3_wifi_cfg = cfg_str
    print(f"[*] [WIFI-OTA] Đã gửi lệnh đổi Wi-Fi sang '{req.ssid.strip()}' cho cả ESP32-CAM và ESP32-S3!")
    return {"status": f"Đã gửi Wi-Fi '{req.ssid.strip()}' xuống 2 mạch ESP32!"}

# === [MỚI NÂNG CẤP - API CHỤP DATASET YOLOV8 & ĐÓNG GÓI UPDATE CODE] ===
@app.post("/api/dataset/capture_one")
async def api_capture_one_dataset():
    return vision_ai.capture_single_dataset_image()

@app.post("/api/dataset/toggle_auto")
async def api_toggle_auto_dataset():
    return vision_ai.toggle_auto_capture(target_count=150, interval_sec=0.5)

@app.get("/api/dataset/status")
async def api_dataset_status():
    return vision_ai.get_dataset_status()

@app.get("/api/share_links")
async def api_share_links():
    """Trả về cả Link Internet (Cloudflare Tunnel) và Link LAN nội bộ để copy gửi cho máy khác."""
    lan_ip = get_current_lan_ip()
    lan_url = f"http://{lan_ip}:8000"
    tunnel_url = ""
    try:
        import run_tunnel_sync
        if getattr(run_tunnel_sync, "CURRENT_TUNNEL_URL", ""):
            tunnel_url = run_tunnel_sync.CURRENT_TUNNEL_URL
    except Exception:
        pass
    if not tunnel_url:
        try:
            base_dir = PROJECT_ROOT
            txt_path = os.path.join(base_dir, "tools", "current_tunnel_url.txt")
            if not os.path.exists(txt_path):
                txt_path = os.path.join(base_dir, "current_tunnel_url.txt")
            if os.path.exists(txt_path):
                with open(txt_path, "r", encoding="utf-8") as f:
                    tunnel_url = f.read().strip()
        except Exception:
            pass
    return {
        "lan_url": lan_url,
        "tunnel_url": tunnel_url if tunnel_url else "Đang khởi tạo link .trycloudflare.com (đợi 3s)..."
    }

@app.post("/api/arm/command")
async def api_arm_command(req: ArmCommandRequest):
    global pending_s3_arm_cmd
    wire_cmd = f"#ARM:{req.cmd.strip()}\n"
    if lidar_server.push_udp_payload_now(wire_cmd):
        print(f"[*] ⚡ [ARM-UDP] Đã bắn trực tiếp lệnh cánh tay (<2ms) xuống ESP32-S3: {req.cmd.strip()}")
    else:
        pending_s3_arm_cmd = wire_cmd
        print(f"[*] [ARM-4DOF] Đã gửi lệnh cánh tay xuống ESP32-S3: {req.cmd.strip()}")
    return {"success": True, "message": f"✅ Đã gửi: {req.cmd.strip()}"}

@app.get("/api/download_update")
async def api_download_update():
    """
    Tự động gom toàn bộ các file code (.py, .bat, .md, firmware/*.ino và model .pt mới nếu có)
    nén thành 1 file Update_Code_AGV.zip ngay trong bộ nhớ RAM và tải thẳng về trình duyệt!
    Bỏ qua thư mục venv (2GB) và cloudflared.exe (55MB) để gói cập nhật siêu nhẹ (<100KB).
    """
    base_dir = PROJECT_ROOT
    update_dir = os.path.join(base_dir, "Goi_Update_Code")
    os.makedirs(update_dir, exist_ok=True)
    mem_zip = io.BytesIO()
    allowed_exts = ('.py', '.bat', '.md', '.ino', '.h', '.cpp', '.json', '.yaml', '.yml', '.gitignore')
    skip_dirs = {'venv', '__pycache__', '.git', 'dataset_thung_hang', 'Goi_Update_Code'}

    with zipfile.ZipFile(mem_zip, mode="w", compression=zipfile.ZIP_DEFLATED) as zf:
        for root, dirs, files in os.walk(base_dir):
            dirs[:] = [d for d in dirs if d not in skip_dirs]
            for file in files:
                if file.lower().startswith("update_code_agv") and file.lower().endswith(".zip"):
                    continue
                # Lấy tất cả file code hoặc file model AI mới (như best.pt, thung_hang.pt)
                is_code = file.lower().endswith(allowed_exts)
                is_custom_model = file.lower().endswith('.pt') and file.lower() != 'yolov8n.pt'
                if is_code or is_custom_model:
                    full_path = os.path.join(root, file)
                    rel_path = os.path.relpath(full_path, base_dir)
                    zf.write(full_path, arcname=rel_path)

    # Đồng thời lưu luôn file zip vừa đóng gói vào thư mục E:\agv_server\Goi_Update_Code\
    zip_bytes = mem_zip.getvalue()
    try:
        latest_path = os.path.join(update_dir, "Update_Code_AGV.zip")
        with open(latest_path, "wb") as f_out:
            f_out.write(zip_bytes)
    except Exception:
        pass

    mem_zip.seek(0)
    headers = {
        "Content-Disposition": 'attachment; filename="Update_Code_AGV.zip"'
    }
    return StreamingResponse(mem_zip, media_type="application/zip", headers=headers)

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    print("[*] Web Dashboard đã kết nối WebSocket!")

    vision_ai.start_camera()

    async def _recv_dashboard_cmds():
        global zone_search_active, zone_search_msg
        try:
            while True:
                txt = await websocket.receive_text()
                if txt.startswith("CMD:"):
                    c = txt[4:].strip().upper()
                    if not c:
                        continue
                    if zone_search_active:
                        zone_search_active = False
                        slam_mapper.auto_search_state = "IDLE"
                        zone_search_msg = "Đã dừng chế độ tự tìm hàng (Chuyển sang lái tay)"
                    if nav_ai.autopilot_active:
                        nav_ai.autopilot_active = False
                        nav_ai.status_message = "Đã dừng AI Tự Học (Chuyển sang lái tay / DAgger)"
                    nav_ai.record_manual_command(c)
                    await lidar_server.send_command(c)
        except Exception:
            pass

    recv_task = asyncio.create_task(_recv_dashboard_cmds())

    try:
        last_sent_cam_id = -1
        last_map_sent_time = 0.0
        last_meta_sent_time = 0.0
        last_rendered_data_ver = -1
        while True:
            payload = {}
            cur_cam_id = getattr(vision_ai, "rendered_frame_id", 0)
            b64_frame = vision_ai.get_processed_frame_base64()
            if b64_frame and cur_cam_id != last_sent_cam_id:
                payload["camera"] = b64_frame
                payload["meta"] = vision_ai.get_overlay_metadata()
                last_sent_cam_id = cur_cam_id

            now = asyncio.get_event_loop().time()
            cur_data_ver = getattr(slam_mapper, "data_version", 0)
            has_fresh_sensor = (cur_data_ver != last_rendered_data_ver)
            # Khi có gói UDP Lidar/Siêu âm/Beacon mới -> đẩy lên giao diện ngay ở tốc độ ~22 FPS (45ms)!
            map_interval = 0.045 if has_fresh_sensor else 0.14
            if now - last_map_sent_time >= map_interval:
                b64_map = slam_mapper.get_map_base64()
                if b64_map:
                    payload["map"] = b64_map
                b64_sonar = slam_mapper.get_ultrasonic_map_base64()
                if b64_sonar:
                    payload["sonar_map"] = b64_sonar
                b_stat = slam_mapper.get_beacon_status()
                b_stat["active"] = zone_search_active
                b_stat["search_msg"] = zone_search_msg
                payload["beacon"] = b_stat
                last_rendered_data_ver = cur_data_ver
                last_map_sent_time = now

            if now - last_meta_sent_time >= 0.25:
                payload["dataset"] = vision_ai.get_dataset_status()
                payload["nav_ai"] = nav_ai.get_status()
                payload["wifi"] = get_wifi_status()
                last_meta_sent_time = now

            if payload:
                await websocket.send_text(json.dumps(payload))

            await asyncio.sleep(0.006)
    except WebSocketDisconnect:
        print("[*] Web Dashboard đã ngắt kết nối WebSocket.")
    except Exception as e:
        print(f"[!] Lỗi WebSocket: {e}")
    finally:
        recv_task.cancel()

def auto_start_tunnel_if_needed():
    import threading
    base_dir = PROJECT_ROOT
    cloudflared_path = os.path.join(base_dir, "tools", "cloudflared.exe")
    if not os.path.exists(cloudflared_path):
        cloudflared_path = os.path.join(base_dir, "cloudflared.exe")
    if not os.path.exists(cloudflared_path):
        return

    try:
        import subprocess
        out = subprocess.check_output('tasklist /FI "IMAGENAME eq cloudflared.exe"', shell=True, text=True, stderr=subprocess.DEVNULL)
        if "cloudflared.exe" in out:
            print("[*] Phat hien cloudflared.exe cu dang chay ngam -> Dang khoi dong lai Tunnel moi de dong bo ntfy.sh...")
            subprocess.call('taskkill /F /IM cloudflared.exe', shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        pass

    print("[*] Dang tu dong kich hoat Cloudflare Tunnel va Dong bo ntfy.sh...")
    def _tunnel_worker():
        try:
            import run_tunnel_sync
            run_tunnel_sync.main()
        except Exception as err:
            print(f"[!] Loi khoi dong Cloudflare Tunnel: {err}")

    t = threading.Thread(target=_tunnel_worker, daemon=True)
    t.start()

@app.on_event("startup")
async def startup_event():
    print("[*] Đang khởi động AGV Server (Port 8000 - Push Mode Bảo Mật & Port 8888 - TCP Lidar)...")
    _start_wifi_info_poller()
    vision_ai.start_camera()
    asyncio.create_task(lidar_server.start())
    asyncio.create_task(zone_3m_auto_search_loop())
    asyncio.create_task(nav_imitation_loop())
    auto_start_tunnel_if_needed()

if __name__ == "__main__":
    uvicorn.run(
        app,
        host="0.0.0.0",
        port=8000,
        ws_ping_interval=None,
        ws_ping_timeout=None,
        ws_max_size=16777216  # Mở rộng ống nhận WebSocket lên 16 MB/khung hình để gửi nguyên tệp ảnh lớn không bị cắt
    )
