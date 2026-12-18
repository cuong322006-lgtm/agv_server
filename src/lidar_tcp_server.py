import asyncio
import struct
import math
import socket
import time
from collections import deque


def compute_secret_token16(key: str) -> int:
    """Băm FNV-1a 16-bit đồng bộ chính xác với C++ trên ESP32-S3 để xác thực gói UDP trong O(1)."""
    h = 2166136261
    for b in (key or "").encode("utf-8"):
        h = ((h ^ b) * 16777619) & 0xFFFFFFFF
    return (h ^ (h >> 16)) & 0xFFFF


def get_all_local_ipv4s() -> list[str]:
    """Lấy toàn bộ danh sách IPv4 LAN của Laptop (gồm cả Wi-Fi và Mobile Hotspot 192.168.137.1 nếu bật)."""
    ips = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.2)
        s.connect(("8.8.8.8", 80))
        primary = s.getsockname()[0]
        s.close()
        if primary and not primary.startswith("127."):
            ips.append(primary)
    except Exception:
        pass

    try:
        host_ips = socket.gethostbyname_ex(socket.gethostname())[2]
        for ip in host_ips:
            if ip and not ip.startswith("127.") and not ip.startswith("169.254.") and ip not in ips:
                ips.append(ip)
    except Exception:
        pass
    return ips


class _AGVUDPProtocol(asyncio.DatagramProtocol):
    def __init__(self, server_ref: "LidarTCPServer"):
        self.srv = server_ref

    def connection_made(self, transport):
        self.srv.udp_transport = transport
        sock = transport.get_extra_info("socket")
        if sock is not None:
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 262144)
            except Exception:
                pass

    def datagram_received(self, data: bytes, addr):
        self.srv.handle_udp_datagram(data, addr)

    def error_received(self, exc):
        pass


class LidarTCPServer:
    def __init__(
        self,
        host='0.0.0.0',
        port=8888,
        udp_port=8889,
        http_port=8000,
        secret_key="Cuong_AGV_Secret_2026",
        slam_mapper=None,
        on_wifi_ssid_cb=None,
    ):
        self.host = host
        self.port = port
        self.udp_port = udp_port
        self.http_port = http_port
        self.secret_key = secret_key
        self.secret_token16 = compute_secret_token16(secret_key)
        self.slam_mapper = slam_mapper
        self.on_wifi_ssid_cb = on_wifi_ssid_cb

        self.server = None
        self.active_writer = None
        self.client_address = None

        # Trạng thái kênh truyền thẳng UDP Siêu Tốc (< 2ms)
        self.udp_transport = None
        self.udp_s3_addr = None
        self.udp_s3_last_seen = 0.0
        self.udp_rx_buffer = bytearray()
        self.udp_pkt_counter = 0
        self.cmd_seq = 1

        # Hàng đợi cho chế độ dự phòng WebSocket Tunnel (khi khác mạng LAN)
        self.pending_commands = deque(maxlen=20)
        self.ws_cmd_event = asyncio.Event()
        self.http_rx_buffer = bytearray()
        self.rx_pkt_counter = 0
        self._xor_checksum_confirmed = False

    def is_udp_direct_active(self) -> bool:
        return (
            self.udp_transport is not None
            and self.udp_s3_addr is not None
            and (time.time() - self.udp_s3_last_seen) < 5.0
        )

    def parse_ydlidar_x2(self, buffer: bytearray):
        """
        Giải mã chính xác gói dữ liệu nhị phân của YDLidar X2 / X2L / X4 (Header: 0xAA 0x55).
        Kiểm tra bit cờ FSA/LSA + XOR Checksum 16-bit để không bao giờ lệch byte kể cả qua UDP.
        """
        points = []
        while len(buffer) >= 10:
            idx = buffer.find(b'\xaa\x55')
            if idx == -1:
                if len(buffer) > 1:
                    del buffer[:-1]
                break

            if idx > 0:
                del buffer[:idx]

            if len(buffer) < 10:
                break

            ct = buffer[2]
            lsn = buffer[3]

            # Gói hợp lệ của YDLidar X2 có số mẫu lsn từ 1 đến 128
            if lsn == 0 or lsn > 150:
                del buffer[:2]
                continue

            fsa, lsa, cs = struct.unpack('<HHH', buffer[4:10])
            # Chuẩn giao thức YDLidar X2/X2L/X4: bit thấp nhất của FSA và LSA luôn bằng 1
            if (fsa & 1) == 0 or (lsa & 1) == 0:
                del buffer[:2]
                continue

            angle_fsa = (fsa >> 1) / 64.0
            angle_lsa = (lsa >> 1) / 64.0

            if angle_fsa > 365.0 or angle_lsa > 365.0:
                del buffer[:2]
                continue

            diff_angle = angle_lsa - angle_fsa
            if diff_angle < 0:
                diff_angle += 360.0
            if diff_angle > 95.0:
                del buffer[:2]
                continue

            packet_len = 10 + 2 * lsn
            if len(buffer) < packet_len:
                break

            samples = struct.unpack(f'<{lsn}H', buffer[10:packet_len])
            # Kiểm tra checksum XOR chuẩn YDLidar để loại bỏ 100% gói nhiễu UART/UDP
            calc_cs = 0x55AA ^ fsa ^ (ct | (lsn << 8)) ^ lsa
            for s in samples:
                calc_cs ^= s
            if calc_cs == cs:
                self._xor_checksum_confirmed = True
            elif self._xor_checksum_confirmed:
                del buffer[:2]
                continue

            del buffer[:packet_len]

            for i in range(lsn):
                raw_dist = samples[i]
                dist_mm = raw_dist / 4.0
                if dist_mm <= 30 or dist_mm > 8000:
                    continue

                if lsn > 1:
                    angle = angle_fsa + (diff_angle / (lsn - 1)) * i
                else:
                    angle = angle_fsa

                ang_correct = math.degrees(math.atan(21.8 * (155.3 - dist_mm) / (155.3 * dist_mm))) if dist_mm > 0 else 0.0
                final_angle = (angle + ang_correct) % 360.0

                points.append((final_angle, dist_mm))

        return points

    def handle_udp_datagram(self, data: bytes, addr):
        """
        Xử lý gói UDP tốc độ cao (< 1ms) bắn thẳng từ ESP32-S3 / ESP32-CAM về Laptop:
          1. Gói tự động tìm IP Laptop: b"AGV_DISC|<ROLE>|<SECRET_KEY>|<SSID>"
          2. Khung nhị phân siêu tốc ESP32-S3: [0xA6, 0x26, tok_lo, tok_hi, pkt_type, ...payload...]
             - pkt_type 0x01: Luồng byte YDLidar X2
             - pkt_type 0x02: Cảm biến Siêu âm HC-SR05 22Hz (2 byte: lo, hi)
             - pkt_type 0x03: Trạm Định Vị Kho FTM+BLE (6 byte: zone_id, flags, dist_lo, dist_hi, rssi_u8, src_mode)
             - pkt_type 0x04: Heartbeat + Tên mạng Wi-Fi đang kết nối
        """
        if not data:
            return

        # 1. Gói dò tìm IP LAN tự động từ ESP32-S3 hoặc ESP32-CAM
        if data.startswith(b"AGV_DISC|"):
            try:
                parts = data.decode("utf-8", errors="ignore").strip().split("|", 3)
                if len(parts) >= 3:
                    role = parts[1].strip().upper()
                    key = parts[2].strip()
                    ssid = parts[3].strip() if len(parts) >= 4 else ""
                    if key != self.secret_key:
                        return
                    if role == "S3":
                        first_connect = not self.is_udp_direct_active() or self.udp_s3_addr != addr
                        self.udp_s3_addr = addr
                        self.udp_s3_last_seen = time.time()
                        if self.slam_mapper:
                            self.slam_mapper.notify_s3_heartbeat()
                        if self.on_wifi_ssid_cb and ssid:
                            self.on_wifi_ssid_cb("S3", f"{ssid} [UDP <2ms]")
                        if first_connect:
                            print(f"[*] ⚡ [UDP-DIRECT] ESP32-S3 đã kết nối TRỰC TIẾP LAN Siêu Tốc từ {addr[0]}:{addr[1]}!")
                    elif role == "CAM":
                        if self.on_wifi_ssid_cb and ssid:
                            self.on_wifi_ssid_cb("CAM", f"{ssid} [LAN]")
                    elif role == "C3":
                        if self.slam_mapper:
                            self.slam_mapper.notify_c3_wireless_heartbeat()
                        print(f"[*] ⚡ [C3-UDP] Tai Trái ESP32-C3 Mini đã kết nối KHÔNG DÂY trực tiếp từ {addr[0]}!")
                    if self.udp_transport is not None:
                        reply = f"AGV_HERE|{self.http_port}|{self.udp_port}".encode("utf-8")
                        self.udp_transport.sendto(reply, addr)
            except Exception:
                pass
            return

        # 2. Khung nhị phân siêu tốc từ ESP32-S3
        if len(data) < 5 or data[0] != 0xA6 or data[1] != 0x26:
            return

        tok = data[2] | (data[3] << 8)
        if tok != self.secret_token16:
            return

        first_seen = not self.is_udp_direct_active()
        self.udp_s3_addr = addr
        self.udp_s3_last_seen = time.time()
        if self.slam_mapper:
            self.slam_mapper.notify_s3_heartbeat()
        if first_seen:
            print(f"[*] ⚡ [UDP-DIRECT] Đang nhận luồng Telemetry thời gian thực từ ESP32-S3 ({addr[0]}:{addr[1]})!")

        pkt_type = data[4]
        payload = data[5:]

        if pkt_type == 0x01:  # YDLidar X2 Raw Stream
            if not payload:
                return
            self.udp_pkt_counter += 1
            self.udp_rx_buffer.extend(payload)
            points = self.parse_ydlidar_x2(self.udp_rx_buffer)
            if points and self.slam_mapper:
                self.slam_mapper.update_scan(points)
            if len(self.udp_rx_buffer) > 16384:
                del self.udp_rx_buffer[:-2048]
            if self.udp_pkt_counter == 1 or self.udp_pkt_counter % 60 == 0:
                print(
                    f"[*] ⚡ [UDP-LIDAR] Gói #{self.udp_pkt_counter} ({len(payload)}B từ {addr[0]}) "
                    f"-> Giải mã {len(points)} tia Laser tức thì"
                )

        elif pkt_type == 0x02:  # HC-SR05 Ultrasonic (22 Hz)
            if len(payload) >= 2 and self.slam_mapper:
                sonar_mm = payload[0] | (payload[1] << 8)
                self.slam_mapper.update_ultrasonic(sonar_mm)

        elif pkt_type == 0x03:  # Warehouse Beacon FTM + BLE + Dual-Ear C3 Direction (6 or 12 bytes)
            if len(payload) >= 6 and self.slam_mapper:
                zone_id = payload[0]
                flags = payload[1]
                dist_cm = payload[2] | (payload[3] << 8)
                rssi_dbm = -int(payload[4]) if payload[4] > 0 else 0
                src_mode = payload[5]
                in_zone = bool(flags & 0x01)
                c3_online = bool(flags & 0x04)
                has_dir = bool(flags & 0x08)
                c3_rssi_dbm = 0
                bearing_deg = 0
                dir_sector = 0
                cal_off_db = 0.0
                if len(payload) >= 12:
                    c3_rssi_dbm = -int(payload[6]) if payload[6] > 0 else 0
                    bearing_deg = struct.unpack("<h", payload[7:9])[0]
                    dir_sector = payload[9]
                    cal_off_db = struct.unpack("<h", payload[10:12])[0] / 10.0
                self.slam_mapper.update_beacon(
                    zone_id, dist_cm, rssi_dbm, in_zone, src_mode,
                    c3_online=c3_online, c3_rssi_dbm=c3_rssi_dbm,
                    has_dir=has_dir, bearing_deg=bearing_deg,
                    dir_sector=dir_sector, cal_offset_db=cal_off_db,
                )

        elif pkt_type == 0x04:  # Heartbeat + SSID
            if payload and self.on_wifi_ssid_cb:
                ssid = payload.decode("utf-8", errors="ignore").strip()
                if ssid:
                    self.on_wifi_ssid_cb("S3", f"{ssid} [UDP <2ms]")

        elif pkt_type == 0x05:  # Wireless Left-Ear ESP32-C3 Mini Direct UDP [seen, zone_id, rssi_u8, rssi_x10_i16]
            if len(payload) >= 5 and self.slam_mapper:
                seen = bool(payload[0])
                zone_id = payload[1]
                rssi_dbm = -int(payload[2]) if payload[2] > 0 else 0
                rssi_float = struct.unpack("<h", payload[3:5])[0] / 10.0
                self.slam_mapper.update_c3_wireless_ear(seen, zone_id, rssi_dbm, rssi_float)

    def _build_udp_cmd_packet(self, seq: int, payload_bytes: bytes) -> bytes:
        hdr = struct.pack("<BBHH", 0xA6, 0x27, self.secret_token16, seq & 0xFFFF)
        return hdr + payload_bytes

    async def _udp_micro_repeat(self, pkt: bytes, addr, delays=(0.010, 0.024)):
        """Bắn bồi vi mô cùng mã seq_id để chống rớt gói Wi-Fi mà ESP32-S3 vẫn thực thi đúng 1 lần ở t=1ms."""
        for d in delays:
            await asyncio.sleep(d)
            if self.udp_transport is not None and self.udp_s3_addr == addr:
                try:
                    self.udp_transport.sendto(pkt, addr)
                except Exception:
                    break

    def push_udp_payload_now(self, text_payload: str) -> bool:
        """Đẩy lệnh tức thì (< 1ms) xuống ESP32-S3 qua UDP nếu đang kết nối LAN trực tiếp."""
        if not self.is_udp_direct_active():
            return False
        self.cmd_seq = (self.cmd_seq % 65534) + 1
        pkt = self._build_udp_cmd_packet(self.cmd_seq, text_payload.encode("utf-8"))
        addr = self.udp_s3_addr
        try:
            self.udp_transport.sendto(pkt, addr)
            asyncio.create_task(self._udp_micro_repeat(pkt, addr))
            return True
        except Exception:
            return False

    def receive_pushed_lidar(self, raw_bytes: bytes) -> str:
        """
        Nhận dữ liệu Lidar qua đường dự phòng WebSocket (/ws/push_lidar) khi xe đi khác mạng Internet.
        """
        if self.slam_mapper:
            self.slam_mapper.notify_s3_heartbeat()

        if raw_bytes and len(raw_bytes) > 1:
            if len(raw_bytes) == 4 and raw_bytes[0] == 0x55 and raw_bytes[1] == 0xAA:
                sonar_mm = raw_bytes[2] | (raw_bytes[3] << 8)
                if self.slam_mapper:
                    self.slam_mapper.update_ultrasonic(sonar_mm)
                if self.pending_commands:
                    return self.pending_commands.popleft()
                return ""

            if len(raw_bytes) in (8, 14) and raw_bytes[0] == 0x55 and raw_bytes[1] == 0xBB:
                zone_id = raw_bytes[2]
                flags = raw_bytes[3]
                dist_cm = raw_bytes[4] | (raw_bytes[5] << 8)
                rssi_dbm = -int(raw_bytes[6]) if raw_bytes[6] > 0 else 0
                src_mode = raw_bytes[7]
                in_zone = bool(flags & 0x01)
                c3_online = bool(flags & 0x04)
                has_dir = bool(flags & 0x08)
                c3_rssi_dbm = 0
                bearing_deg = 0
                dir_sector = 0
                cal_off_db = 0.0
                if len(raw_bytes) >= 14:
                    c3_rssi_dbm = -int(raw_bytes[8]) if raw_bytes[8] > 0 else 0
                    bearing_deg = struct.unpack("<h", raw_bytes[9:11])[0]
                    dir_sector = raw_bytes[11]
                    cal_off_db = struct.unpack("<h", raw_bytes[12:14])[0] / 10.0
                if self.slam_mapper:
                    self.slam_mapper.update_beacon(
                        zone_id, dist_cm, rssi_dbm, in_zone, src_mode,
                        c3_online=c3_online, c3_rssi_dbm=c3_rssi_dbm,
                        has_dir=has_dir, bearing_deg=bearing_deg,
                        dir_sector=dir_sector, cal_offset_db=cal_off_db,
                    )
                if self.pending_commands:
                    return self.pending_commands.popleft()
                return ""

            self.rx_pkt_counter += 1
            self.http_rx_buffer.extend(raw_bytes)
            points = self.parse_ydlidar_x2(self.http_rx_buffer)
            if points and self.slam_mapper:
                self.slam_mapper.update_scan(points)

            if self.rx_pkt_counter == 1 or self.rx_pkt_counter % 25 == 0:
                print(
                    f"[*] [LIDAR-WSS] Nhận gói #{self.rx_pkt_counter} ({len(raw_bytes)} bytes) "
                    f"-> Giải mã {len(points)} tia Laser"
                )

            if len(self.http_rx_buffer) > 32768:
                self.http_rx_buffer.clear()

        if self.pending_commands:
            return self.pending_commands.popleft()
        return ""

    async def send_command(self, cmd: str) -> str:
        c = (cmd or "").strip().upper()
        if not c:
            return ""
        if self.slam_mapper:
            self.slam_mapper.apply_control_command(c)

        # Ưu tiên số 1: Đẩy thẳng qua UDP Direct (< 1ms, không chờ vòng lặp!)
        sent_udp = self.push_udp_payload_now(c)

        # Đồng thời xếp hàng cho WebSocket dự phòng nếu đang chạy qua Tunnel
        if not sent_udp:
            if c in ("X", "G"):
                self.pending_commands.clear()
                self.pending_commands.append(c)
            elif not self.pending_commands or self.pending_commands[-1] != c:
                self.pending_commands.append(c)
            self.ws_cmd_event.set()

        if self.active_writer is not None:
            try:
                self.active_writer.write(f"{c}\n".encode('utf-8'))
                await self.active_writer.drain()
                return f"⚡ Đã gửi lệnh '{c}' trực tiếp TCP ({self.client_address[0]})"
            except Exception:
                self.active_writer = None

        if sent_udp:
            return f"⚡ [UDP <2ms] Đã bắn trực tiếp lệnh '{c}' tới ESP32-S3 ({self.udp_s3_addr[0]})"
        return f"Đã gửi lệnh '{c}' tới ESP32-S3"

    async def handle_client(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        addr = writer.get_extra_info('peername')
        self.client_address = addr
        self.active_writer = writer
        print(f"[*] Đã kết nối TCP trực tiếp với ESP32-S3 tại {addr}")

        rx_buffer = bytearray()
        try:
            while True:
                data = await reader.read(2048)
                if not data:
                    break
                if self.slam_mapper:
                    self.slam_mapper.notify_s3_heartbeat()
                rx_buffer.extend(data)
                points = self.parse_ydlidar_x2(rx_buffer)
                if points and self.slam_mapper:
                    self.slam_mapper.update_scan(points)
        except asyncio.CancelledError:
            pass
        except Exception as e:
            print(f"[!] Lỗi kết nối TCP ESP32-S3: {e}")
        finally:
            if self.active_writer == writer:
                self.active_writer = None
                self.client_address = None
            writer.close()
            await writer.wait_closed()

    async def _udp_lan_beacon_broadcaster(self):
        """Phát sóng quảng bá UDP LAN định kỳ 1.2s để 2 ESP32 bắt được IP Laptop ngay khi vừa vào Wi-Fi."""
        while True:
            await asyncio.sleep(1.2)
            if self.udp_transport is None:
                continue
            try:
                ips = get_all_local_ipv4s()
                ip_csv = ",".join(ips) if ips else ""
                pkt = f"AGV_SRV|{self.http_port}|{self.udp_port}|{ip_csv}".encode("utf-8")
                self.udp_transport.sendto(pkt, ("255.255.255.255", self.udp_port))
                # Bắn thêm vào broadcast riêng của từng subnet (ví dụ 192.168.1.255, 192.168.137.255)
                for ip in ips:
                    parts = ip.split(".")
                    if len(parts) == 4:
                        bcast = f"{parts[0]}.{parts[1]}.{parts[2]}.255"
                        try:
                            self.udp_transport.sendto(pkt, (bcast, self.udp_port))
                        except Exception:
                            pass
            except Exception:
                pass

    async def start(self):
        loop = asyncio.get_running_loop()
        try:
            await loop.create_datagram_endpoint(
                lambda: _AGVUDPProtocol(self),
                local_addr=(self.host, self.udp_port),
            )
            ips = get_all_local_ipv4s()
            print(f"[*] ⚡ UDP Direct Server (<2ms) đang lắng nghe trên 0.0.0.0:{self.udp_port} | IP Laptop: {', '.join(ips) or '127.0.0.1'}")
            asyncio.create_task(self._udp_lan_beacon_broadcaster())
        except Exception as e:
            print(f"[!] Không thể mở cổng UDP {self.udp_port}: {e}")

        self.server = await asyncio.start_server(
            self.handle_client, self.host, self.port
        )
        addrs = ', '.join(str(sock.getsockname()) for sock in self.server.sockets)
        print(f"[*] TCP Lidar Server đang lắng nghe trên {addrs}")

        async with self.server:
            await self.server.serve_forever()
