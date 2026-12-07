# BÁO CÁO KỸ THUẬT TỔNG HỢP TOÀN DIỆN DỰ ÁN XE TỰ HÀNH AGV

**Tên dự án:** Hệ thống Điều khiển, Giám sát Thị giác AI, Định vị Radar SLAM 2D & Cánh tay Robot Bốc Xếp Hàng cho Xe Tự Hành AGV 4 Bánh Mecanum  
**Kiến trúc phần cứng:** Dual ESP32 (`AI-Thinker ESP32-CAM` + `ESP32-S3-DevKitC-1 N16R8V`) · `YDLidar X2` · `HC-SR05` · `PCA9685` · `AS5600` · `2×TB6612FNG` · `2×LM2596`  
**Kiến trúc phần mềm & AI:** Python 3.10+ / FastAPI · YOLOv8 (`best.pt` / `yolov8n.pt`) · `pyzbar` + OpenCV · Radar SLAM 2D · A* Pathfinding · Visual Servoing Docking · Cloudflare Tunnel · `ntfy.sh`  
**Ngày tổng hợp báo cáo:** 07/12/2026  
**Phiên bản:** Master Consolidated Technical Report (Tổng hợp toàn bộ báo cáo hiện có + Mã nguồn cố định)

---

## TỔNG QUAN PHẠM VI TỔNG HỢP BÁO CÁO

Báo cáo này hợp nhất toàn bộ tài liệu kỹ thuật, thiết kế cơ khí 2D/3D CAD, thiết kế phần cứng & đi dây mạch in PCB Altium, dữ liệu huấn luyện mô hình AI, hướng dẫn vận hành – bàn giao và báo cáo mã nguồn chi tiết của các module đã cố định từ trước đến nay trong kho dự án `d:\do_an`.

| Nhóm hạng mục | Trạng thái trong báo cáo này | Chi tiết tài liệu / tệp nguồn được tổng hợp |
| :--- | :---: | :--- |
| **Báo cáo kiến trúc 3 phân hệ ESP32, mạng P2P, nguồn & vận hành** | **ĐÃ GỘP ĐẦY ĐỦ** | `Báo cáo Tổng hợp 3 Module ESP32 AGV.doc`, `README.md`, `HANDOVER_AI_GUIDE.md`, `AGENTS.md` |
| **Báo cáo cơ khí, khung xe tải đầu vuông, bản vẽ 2D/3D CAD** | **ĐÃ GỘP ĐẦY ĐỦ** | `Báo cáo Thiết kế Cơ khí và Khung Xe AGV.md/.doc`, `Ban_Ve_Phac_Thao_2D_Khung_Xe_AGV.html`, `Thiet_Ke_3D_AGV.html`, `Thiet_Ke_AGV_3D.scad`, `build_inventor_agv.vbs`, `Inventor_Macro_Ve_AGV.bas`, `Inventor_CAD_Files/`, `Bao_Cao/4_3D khung xe/` |
| **Báo cáo phần cứng, đi dây PCB Altium, hồ sơ đặt mạch & DRC** | **ĐÃ GỘP ĐẦY ĐỦ** | `Báo cáo Thiết kế Mạch và Hướng dẫn Đi dây PCB AGV.md/.doc`, `yeu-cau-bao-gia-pcb.txt`, `Design Rule Check - PCB1.html`, `invoice.pdf`, `salesContract.pdf`, `PinMap_AGV.h` |
| **Dữ liệu huấn luyện YOLOv8, Imitation Learning & hiệu chuẩn Beacon** | **ĐÃ GỘP ĐẦY ĐỦ** | `data/dataset_thung_hang/` (175 ảnh), `args.yaml`, `results.csv`, `models/best.pt`, `data/nav_imitation_dataset.csv`, `models/nav_policy.pt`, `beacon_calib.json` |
| **Mã nguồn các module cố định (không cần sửa code)** | **ĐÃ GỘP BÁO CÁO CODE** | Các script CAD (`*.scad`, `*.vbs`, `*.bas`, `*.html`), `src/pathfinding_ai.py`, `src/docking_ai.py`, `src/train_nav_ai.py`, `src/run_tunnel_sync.py`, `src/pack_update.py`, `git_helper.py`, `src/test_ai_modules.py`, `src/test_ai_suite.py`, các file `.bat` & `tools/requirements.txt` |
| **Firmware vi điều khiển & các file Python đang fix lỗi/tối ưu** | **TẠM CHƯA GỘP CODE** | Toàn bộ `firmware/*.ino` (`esp32_cam_stream.ino`, `esp32_s3_lidar.ino`, `esp32_s3_beacon.ino`, `test_4_motor_tb6612.ino`) và 5 file Python đang chỉnh sửa (`src/main.py`, `src/slam_mapper.py`, `src/lidar_tcp_server.py`, `src/vision_ai.py`, `src/nav_imitation_ai.py`) — chỉ giữ phần kiến trúc/nguyên lý tổng quan và liệt kê theo dõi ở Chương 8. |

---

## MỤC LỤC TỔNG THỂ

- **CHƯƠNG 1: TỔNG QUAN KIẾN TRÚC TOÀN HỆ THỐNG XE TỰ HÀNH AGV**
  - 1.1. Sơ đồ khối kiến trúc phân tán 3 tầng hệ thống
  - 1.2. 4 Luồng dữ liệu thời gian thực (Real-time Pipeline)
  - 1.3. Bảng tổng hợp các công nghệ cốt lõi toàn diện
  - 1.4. Giao diện dữ liệu cảm biến toàn cục & Bộ lệnh điều khiển động học chuẩn hóa
- **CHƯƠNG 2: PHÂN TÍCH KỸ THUẬT 3 PHÂN HỆ CỐT LÕI (KIẾN TRÚC, GIAO THỨC & NGUYÊN LÝ)**
  - 2.1. Phân hệ 1 — Thị giác Máy tính & Truyền hình ảnh (ESP32-CAM + OV2640)
  - 2.2. Phân hệ 2 — Cảm biến Laser 2D YDLidar X2 & Động học AGV (ESP32-S3)
  - 2.3. Phân hệ 3 — Cấu hình Wi-Fi Thông minh, Đồng bộ P2P & Bảo mật
- **CHƯƠNG 3: THIẾT KẾ CƠ KHÍ, KHUNG XE, BẢN VẼ 2D/3D CAD & GIA CÔNG**
  - 3.1. Kiến trúc xe tải đầu vuông (Cab-Over Truck AGV) & Kết cấu vật liệu lai
  - 3.2. Sơ đồ bố trí hình học tổng thể (Top View & Side Elevation View)
  - 3.3. Bảng thông số kích thước chi tiết toàn bộ thân xe (17 hạng mục)
  - 3.4. Bảng kê kích thước cắt thanh sắt V lỗ (`V25 × 25 × 2 mm`)
  - 3.5. Tọa độ định vị cảm biến, cánh tay Robot, khoang gầm & quy tắc bánh Mecanum chữ `X`
  - 3.6. Hồ sơ bản vẽ 3D CAD (Autodesk Inventor 2027, SolidWorks, OpenSCAD, Three.js)
- **CHƯƠNG 4: THIẾT KẾ PHẦN CỨNG, SƠ ĐỒ NGUYÊN LÝ, ĐI DÂY & GIA CÔNG PCB (ALTIUM DESIGNER)**
  - 4.1. Tổng quan kiến trúc phần cứng 5 khối
  - 4.2. Thiết kế nguồn xung Buck DC-DC chống Brownout & bảo vệ motor
  - 4.3. Toàn bộ 8 bảng kết nối chi tiết linh kiện (Cập nhật bản 18/11/2026)
  - 4.4. File khai báo chân phần cứng cố định (`PinMap_AGV.h`)
  - 4.5. Lưu ý sống còn về `GPIO35`/`GPIO36` & tắt PSRAM khi nạp code ESP32-S3
  - 4.6. Hồ sơ đặt gia công PCB thực tế & Kết quả kiểm tra Altium DRC
- **CHƯƠNG 5: DỮ LIỆU HUẤN LUỆN & KẾT QUẢ MÔ HÌNH AI**
  - 5.1. Kho dữ liệu ảnh sạch thu thập cho YOLOv8 (`dataset_thung_hang/`)
  - 5.2. Cấu hình & siêu tham số huấn luyện mô hình `train_advanced`
  - 5.3. Kết quả định lượng theo các mốc Epoch (`results.csv`) & biểu đồ đánh giá
  - 5.4. Dữ liệu thực nghiệm Imitation Learning & hiệu chuẩn định vị BLE Beacon
- **CHƯƠNG 6: BÁO CÁO MÃ NGUỒN CHI TIẾT CÁC MODULE CỐ ĐỊNH (KHÔNG CẦN SỬA CODE)**
  - 6.1. Nhóm mã nguồn vẽ & dựng hình CAD 2D/3D tự động
  - 6.2. Module AI Tự Động Tìm Đường (`src/pathfinding_ai.py`)
  - 6.3. Module AI Tự Động Cập Cảng Bốc Xếp (`src/docking_ai.py`)
  - 6.4. Script CLI Huấn Luyện AI Tự Lái (`src/train_nav_ai.py`)
  - 6.5. Hạ tầng Cloudflare Tunnel & Đồng bộ `ntfy.sh` (`src/run_tunnel_sync.py`)
  - 6.6. Công cụ đóng gói Update & Đồng bộ Git 1-Click (`src/pack_update.py`, `git_helper.py`)
  - 6.7. Bộ kiểm thử tự động các module AI (`src/test_ai_modules.py`, `src/test_ai_suite.py`)
  - 6.8. Hệ thống script triển khai & cấu hình môi trường cố định (`*.bat`, `requirements.txt`)
- **CHƯƠNG 7: HƯỚNG DẪN VẬN HÀNH, TRIỂN KHAI & MA TRẬN XỬ LÝ SỰ CỐ (TỪ A – Z)**
  - 7.1. Cài đặt môi trường trên máy mới
  - 7.2. Quy trình khởi động hệ thống hàng ngày (10 giây)
  - 7.3. Quy trình cài đặt Wi-Fi 1 chạm & Xóa mạng từ xa
  - 7.4. Bảng mã phím điều khiển Web Dashboard
  - 7.5. Ma trận Chẩn đoán & Xử lý Sự cố toàn diện (Troubleshooting Matrix)
  - 7.6. Lộ trình tích hợp Mission AI & Đóng gói `.EXE`
- **CHƯƠNG 8: CẤU TRÚC DỰ ÁN & PHẦN MÃ NGUỒN ĐANG FIX LỖI (TẠM CHƯA GỘP)**
  - 8.1. Sơ đồ cây thư mục hiện tại của `d:\do_an`
  - 8.2. Bảng tổng hợp các file cố định đã đưa vào báo cáo tổng
  - 8.3. Danh mục các file đang fix lỗi / tối ưu (tạm chưa gộp) & khung chờ cập nhật

---

## CHƯƠNG 1: TỔNG QUAN KIẾN TRÚC TOÀN HỆ THỐNG XE TỰ HÀNH AGV

### 1.1. Sơ đồ khối kiến trúc phân tán 3 tầng hệ thống

Hệ thống Xe Tự Hành AGV (Automated Guided Vehicle) được thiết kế theo mô hình kiến trúc phân tán 3 tầng (3-Tier Distributed Architecture), giải quyết triệt để bài toán quá tải tài nguyên vi điều khiển, đảm bảo khả năng truyền dữ liệu cự ly xa xuyên Internet không phụ thuộc mạng LAN nội bộ, và đạt độ trễ phản hồi cấp mili-giây:

```mermaid
flowchart TD
    subgraph T1["Tầng 1: Cảm biến & Chấp hành (Dual Edge Nodes)"]
        CAM["AI-Thinker ESP32-CAM\n(OV2640 + 4MB PSRAM + DMA)"]
        S3["ESP32-S3-DevKitC-1 (N16R8V)\n(YDLidar X2 + HC-SR05 + 2xTB6612 + PCA9685 + AS5600)"]
        CAM <-->|"P2P Sync /peer_sync (WPA2-PSK)"| S3
    end

    subgraph T2["Tầng 2: Truyền dẫn Đám mây & Đồng bộ (Cloud Tunneling)"]
        CF["Cloudflare Tunnel (cloudflared.exe)\nWSS SSL/TLS 256-bit (Port 443)"]
        NTFY["Kênh ntfy.sh/cuong_agv_tunnel_2026_secret\nZero-Touch Domain Auto-Sync"]
    end

    subgraph T3["Tầng 3: Máy chủ AI & Giao diện Điều khiển (FastAPI Server)"]
        API["FastAPI Server (Port 8000)\nAsyncio Event Loop"]
        VIS["Vision AI Pipeline\nBicubic + YOLOv8 + pyzbar/QR"]
        SLAM["SLAM & AI Navigation\n0xAA 0x55 + A* + Docking + Imitation AI"]
        UI["Web Dashboard (Browser)\nLive AI Video + Radar Canvas 2D + Keyboard Control"]
        API --> VIS
        API --> SLAM
        VIS --> UI
        SLAM --> UI
    end

    CAM -->|"WSS /ws/stream_cam (12-15 FPS)\nACK 'K' Zero-Bufferbloat"| CF
    S3 <-->|"WSS /ws/push_lidar (Full-Duplex)\nUplink 3000 pts/s | Downlink W,A,S,D,G,X,U,J"| CF
    CF <--> API
    API -->|"PUT domain mới"| NTFY
    NTFY -->|"HTTP GET domain"| CAM
    NTFY -->|"HTTP GET domain"| S3
```

Chi tiết vai trò từng tầng:
* **Tầng 1 — Cảm biến & Cơ cấu chấp hành (Dual Edge Node):** Bao gồm 2 vi điều khiển ESP32 hoạt động song song độc lập:
  * **Node 1 (`AI-Thinker ESP32-CAM`):** Chuyên trách thu nhận hình ảnh quang học từ cảm biến OV2640 qua bus DMA 8-bit, nén JPEG phần cứng và đẩy trực tiếp lên Cloud/Server.
  * **Node 2 (`ESP32-S3-DevKitC-1`):** Chuyên trách kích hoạt và thu thập dữ liệu quét Laser 360° từ cảm biến YDLidar X2 qua cổng UART với bộ đệm vòng 4096 bytes, đọc cảm biến siêu âm HC-SR05 và cảm biến góc từ AS5600, đồng thời nhận lệnh động học (`W, A, S, D, G, X, U, J`) để điều khiển 4 bánh Mecanum qua 2 mạch cầu H TB6612FNG và cánh tay robot 3 bậc tự do qua mạch PCA9685.
* **Tầng 2 — Truyền dẫn Đám mây & Đồng bộ Tự động (Cloud Tunneling & Zero-Touch Sync):**
  * Đường hầm Cloudflare Tunnel (`cloudflared.exe`) tạo đường ống WSS (WebSocket Secure) mã hóa SSL/TLS xuyên qua mọi lớp tường lửa và Router NAT.
  * Kênh thông báo đám mây `ntfy.sh/cuong_agv_tunnel_2026_secret` giúp 2 bo mạch ESP32 tự động nhận biết tên miền `*.trycloudflare.com` mới mỗi khi Server khởi động mà không cần nạp lại firmware.
* **Tầng 3 — Máy chủ Trí tuệ Nhân tạo & Giao diện Điều khiển (AI Web Server & Dashboard):**
  * Máy chủ Python FastAPI bất đồng bộ (Asynchronous Event Loop) xử lý đồng thời các luồng WebSocket nhị phân và cung cấp REST API tại `http://localhost:8000`.
  * Pipeline xử lý hình ảnh AI: Nâng cấp nội suy Cubic, nhận diện vật cản/thùng hàng bằng YOLOv8, đọc mã QR bằng `pyzbar` / OpenCV, và trích xuất tọa độ 4 đỉnh QR.
  * Pipeline SLAM & Điều hướng tự hành: Giải mã nhị phân `0xAA 0x55`, bù quang sai hình học, dựng lưới chiếm chỗ (Occupancy Grid), tìm đường A*, điều khiển Visual Servoing cập cảng (Docking AI) và vẽ Radar Canvas 2D không giới hạn biên.

### 1.2. 4 Luồng dữ liệu thời gian thực (Real-time Pipeline)

Hệ thống duy trì 4 luồng dữ liệu liên tục và độc lập, triệt tiêu các điểm nghẽn cổ chai (bottleneck):
1. **Luồng Uplink Video Stream (`ESP32-CAM -> Server`):** Khung hình JPEG độ phân giải HQVGA (`240×176`, xử lý/hiển thị chuẩn `320×240`) được đẩy liên tục với tốc độ 12–15 FPS qua WebSocket WSS `/ws/stream_cam`. Cơ chế **Zero-Bufferbloat ACK `'K'`** giữ hàng đợi truyền luôn bằng 0.
2. **Luồng Uplink Lidar Data (`ESP32-S3 -> Server`):** Dữ liệu quét Laser thô tốc độ ~3000 điểm đo/giây được đẩy nhị phân qua WebSocket WSS `/ws/push_lidar`. Server giải mã tức thời và phát tán dữ liệu tọa độ bản đồ lên Web Dashboard.
3. **Luồng Downlink Điều khiển Động học (`Server -> ESP32-S3`):** Các ký tự lệnh điều khiển (`W, A, S, D, G, X, U, J`) được đẩy ngược xuống ESP32-S3 trên chính đường ống WSS với độ trễ dưới `15 ms`.
4. **Luồng P2P Sync Cấu hình Wi-Fi (`ESP32-CAM <-> ESP32-S3`):** Khi người dùng kết nối vào Wi-Fi AP cấu hình của một mạch và lưu mạng mới, mạch đó gửi HTTP POST `/peer_sync` sang mạch còn lại để cả 2 cùng lưu vào Flash NVS và gia nhập mạng mới đồng thời.

### 1.3. Bảng tổng hợp các công nghệ cốt lõi toàn diện

| Hạng mục / Phân hệ | Công nghệ tích hợp | Lợi ích kỹ thuật đạt được |
| :--- | :--- | :--- |
| **ESP32-CAM (Vision)** | - FreeRTOS Dual-Core Pinned Task<br>- DMA Hardware Buffer + 4MB PSRAM (`fb_count = 2`)<br>- Single-Packet TLS Record (`16 KB`)<br>- Zero-Bufferbloat ACK `'K'` Flow Control<br>- Smart ABR Auto Quality (`12 – 16`) | Giải phóng 100% Core 0 cho Wi-Fi & SSL, tốc độ gửi chỉ 2–5 ms/ảnh, hình ảnh không vỡ màu, không nghẽn buffer RAM, độ trễ 30–50 ms. |
| **ESP32-S3 (Lidar, Động cơ & Tay gắp)** | - Native WSS WebSocket (`WiFiClientSecure`)<br>- Auto-Swap & Auto-Lock UART + Xung kích `0xA5 0x60`<br>- Binary Parser `0xAA 0x55` & Optical Correction<br>- 4 Động cơ Mecanum (`2×TB6612FNG`) + Tay robot (`PCA9685` + `AS5600`) | Không phụ thuộc thư viện ngoài (`ArduinoWebsockets`), tự thích ứng dây Lidar, điều khiển tức thời, phản hồi góc xoay đế 360° từng độ. |
| **Hệ thống Mạng & Provisioning** | - Flash NVS Storage (`Preferences.h`)<br>- Captive Portal DNS Server (Port 53)<br>- P2P Mutual Auto-Sync (`/peer_sync`)<br>- Dual Reset (`/peer_clear` & `#WIFI:CLEAR`)<br>- WPA2-PSK Protected AP (Pass: `12345678`) | Lưu mạng vĩnh viễn không mất khi mất nguồn, tự bung trang cài đặt khi bắt Wi-Fi, chỉ nhập mạng 1 lần cho cả 2 mạch, bảo mật chống truy cập trái phép. |
| **Server & AI Dashboard** | - FastAPI Asynchronous Event Loop<br>- YOLOv8 Real-time Inference (`best.pt` / `yolov8n.pt`)<br>- OpenCV Cubic Smoothing + `pyzbar` QR Reader<br>- Occupancy Grid + A* + Visual Servoing Docking<br>- HTML5 Canvas 2D Unbounded Radar SLAM | Nhận diện thùng hàng/vật cản và đọc mã QR ngay trên luồng video, quy hoạch lộ trình né vật cản động, cập cảng bốc xếp chính xác milimét. |

### 1.4. Giao diện dữ liệu cảm biến toàn cục & Bộ lệnh điều khiển động học chuẩn hóa

Theo tài liệu bàn giao kỹ thuật (`AGENTS.md` & `HANDOVER_AI_GUIDE.md`), các module AI cấp cao tương tác trực tiếp thông qua 2 đối tượng toàn cục và bộ lệnh động học chuẩn hóa:

#### A. Dữ liệu Radar Laser 2D (`slam_mapper`)
* `slam_mapper.polar_dist_mm`: Mảng NumPy 360 phần tử (`np.float32`), lưu khoảng cách thực tế tính bằng milimét (`mm`) từ tâm xe đến vật cản ở 360 góc quét (`0°` đến `359°`):
  * Góc `0°`: Phía trước đầu xe.
  * Góc `90°`: Phía bên phải xe.
  * Góc `180°`: Phía sau đuôi xe.
  * Góc `270°`: Phía bên trái xe.
* `slam_mapper.robot_x_mm`, `slam_mapper.robot_y_mm`: Tọa độ vị trí ước tính của xe trên mặt phẳng 2D (Odometry, đơn vị `mm`).
* `slam_mapper.robot_theta_deg` *(bản cũ ghi `robot_heading_deg`)*: Hướng xoay hiện tại của xe (`0°..360°`).
* `slam_mapper.max_range_mm`: Cự ly quét tối đa (mặc định `5000–6000 mm`).

#### B. Dữ liệu Thị giác Máy tính (`vision_ai`)
* `vision_ai.latest_raw_frame`: Khung hình ảnh gốc OpenCV BGR `ndarray` (kích thước `320×240` hoặc `240×176` nội suy).
* `vision_ai.latest_boxes`: Danh sách vật cản/thùng hàng phát hiện bởi YOLOv8 dạng `(x1, y1, x2, y2, label)` (ví dụ `(50, 60, 180, 220, "person 0.88")`).
* `vision_ai.latest_qr_data`: Chuỗi ký tự giải mã từ mã QR (chuỗi rỗng `""` nếu không có mã QR).
* `vision_ai.latest_qr_pts`: Tọa độ 4 đỉnh của mã QR trên khung hình để tính tâm, góc lệch và khoảng cách căn chỉnh xe.

#### C. Bộ lệnh điều khiển động học & cơ cấu chấp hành
* `'W'`: Tiến thẳng (Forward).
* `'S'`: Lùi lại (Backward).
* `'A'`: Quay trái tại chỗ (Rotate Left).
* `'D'`: Quay phải tại chỗ (Rotate Right).
* `'G'`: Phanh khẩn cấp (Active Emergency Brake) / Kích hoạt kẹp gắp trong ngữ cảnh tay kẹp (`DockingAI` mode `"gripper"`).
* `'X'`: Dừng tự do (Coast Stop).
* `'U'` / `'J'`: Nâng càng / Hạ càng (hoặc chu trình cánh tay gắp hàng qua PCA9685 I2C `0x40`).
* Chu trình trạng thái cánh tay 3 Servo (theo thiết kế trong `AGENTS.md`): `ARM_STATUS:IDLE -> GRABBING -> LIFTING -> PLACING_ON_BED -> RELEASED -> HOME` bằng **Chu trình Động học Cố định (Fixed Kinematic Trajectory)** kết hợp **Nội suy mượt (15 ms/bước)**.

---

## CHƯƠNG 2: PHÂN TÍCH KỸ THUẬT 3 PHÂN HỆ CỐT LÕI (KIẾN TRÚC, GIAO THỨC & NGUYÊN LÝ)

> **Lưu ý về phạm vi mã nguồn:** Chương này tổng hợp đầy đủ kiến trúc phần cứng, thuật toán, giao thức mạng và công thức toán học từ `Báo cáo Tổng hợp 3 Module ESP32 AGV.doc`. Phần trích đoạn mã nguồn C++ trong `firmware/*.ino` đang được tiếp tục sửa lỗi nên tạm thời chưa gộp vào bản báo cáo tổng này.

### 2.1. Phân hệ 1 — Thị giác Máy tính & Truyền hình ảnh (`AI-Thinker ESP32-CAM` + `OV2640`)

#### 2.1.1. Đặc tính phần cứng & sơ đồ chân chuẩn AI-Thinker OV2640
Phân hệ thị giác sử dụng bo mạch `AI-Thinker ESP32-CAM` tích hợp cảm biến ảnh Omnivision `OV2640` (tối đa 2 MP UXGA):
* **Bộ nhớ ngoài 4MB PSRAM (Pseudo-SRAM):** Giao tiếp qua bus SPI tốc độ cao, đóng vai trò vùng đệm khung hình (`Frame Buffer`). Nhờ PSRAM, hệ thống cấu hình được đệm đôi `fb_count = 2` (`CAMERA_FB_IN_PSRAM`) và `grab_mode = CAMERA_GRAB_LATEST` mà không tiêu tốn SRAM nội (520 KB).
* **Giao tiếp DVP 8-bit song song + DMA:** Dữ liệu ảnh (`D0–D7` ứng với `Y2–Y9`) cùng các tín hiệu đồng bộ `VSYNC`, `HREF`, `PCLK` chuyển thẳng vào PSRAM qua DMA, giảm tải cho CPU.
* **Bộ nén JPEG phần cứng trên OV2640:** Cảm biến xuất trực tiếp `PIXFORMAT_JPEG` tại độ phân giải `FRAMESIZE_HQVGA` (`240×176`), chất lượng khởi tạo `jpeg_quality = 13`, xung nhịp `XCLK = 20 MHz` từ LEDC Timer 0.

Bảng định nghĩa chân cố định kết nối cảm biến OV2640 trên bo AI-Thinker ESP32-CAM:

| Tín hiệu OV2640 | GPIO ESP32-CAM | Chức năng kỹ thuật |
| :--- | :---: | :--- |
| `PWDN_GPIO_NUM` | `32` | Điều khiển nguồn cảm biến (Power Down, tích cực mức cao) |
| `RESET_GPIO_NUM` | `-1` | Reset cảm biến (nối phần cứng sẵn) |
| `XCLK_GPIO_NUM` | `0` | Xung nhịp đồng hồ chủ 20 MHz (lưu ý `GPIO 0` nối `GND` khi nạp code) |
| `SIOD_GPIO_NUM` / `SIOC_GPIO_NUM` | `26` / `27` | Bus I2C (SCCB Data / Clock) cấu hình thanh ghi OV2640 |
| `Y9` .. `Y2` (`D7` .. `D0`) | `35, 34, 39, 36, 21, 19, 18, 5` | 8 bit dữ liệu ảnh song song DVP |
| `VSYNC` / `HREF` / `PCLK` | `25` / `23` / `22` | Đồng bộ khung dọc, tham chiếu dòng ngang và xung điểm ảnh |

#### 2.1.2. 6 Công nghệ cốt lõi trên phân hệ thị giác
1. **Phân tách thuần nhân vi xử lý (FreeRTOS Dual-Core Pinned Task):**
   * **Core 0:** Dành riêng 100% tài nguyên cho ngăn xếp Wi-Fi và mã hóa SSL/TLS (`WiFiClientSecure`).
   * **Core 1:** Chạy tác vụ `streamTask` (`priority = 2`), chuyên lấy ảnh (`esp_camera_fb_get`), đóng gói và trả buffer (`esp_camera_fb_return`) ngay sau khi sao chép để tránh memory leak.
2. **Kỹ thuật gộp gói đơn khối (Single-Packet TLS Record Write `16 KB`):**
   * Cấp phát bộ đệm tĩnh `ws_pkt_buf` kích thước `16.384 bytes`.
   * Toàn bộ Header WebSocket RFC 6455 (`0x82` Binary FIN, độ dài 2 hoặc 4 byte, cờ `MASK 0x80` + 4 byte Masking Key từ `esp_random()`, dữ liệu payload XOR Mask) được ghép liên tiếp và đẩy qua `secureClient.write(ws_pkt_buf, total_size)` trong **đúng 1 lần gọi hàm**, giảm thời gian gửi xuống `2 – 5 ms/ảnh` và tránh phân mảnh RAM (`malloc/free`).
3. **Điều tiết luồng phản hồi Zero-Bufferbloat bằng tín hiệu ACK `'K'`:**
   * Biến đếm `in_flight_frames` tăng lên 1 mỗi khi gửi ảnh. Nếu `in_flight_frames >= 1`, tác vụ tạm chờ và bỏ qua khung thừa để không gây ùn ứ hàng đợi TCP/Router.
   * Khi Server Python nhận trọn vẹn ảnh, Server gửi trả 1 byte `'K'` (ACK); hàm `drainServerAcks()` đọc `'K'` và giảm `in_flight_frames--` để chụp khung tiếp theo. Độ trễ thực tế giữ ở mức `30 – 50 ms`.
4. **Tự động điều chỉnh thích ứng độ nén hình ảnh (Smart ABR Quality `12 – 16`):**
   * Đo thời gian gửi `send_ms` và kích thước ảnh JPEG.
   * Nếu `send_ms > 100 ms` hoặc kích thước ảnh `> 11 KB`: tăng chỉ số `jpeg_quality` lên `15 – 16` để giảm dung lượng, giữ mượt khung hình.
   * Nếu mạng thông thoáng (`send_ms < 25 ms`): hạ `jpeg_quality` về `12 – 13` để tăng độ sắc nét cho AI nhận diện.
5. **Tự động đồng bộ link đường hầm đám mây (Zero-Touch Cloudflare Sync):**
   * ESP32 gửi HTTP GET lên `https://ntfy.sh/cuong_agv_tunnel_2026_secret` trước khi nối WebSocket để lấy tên miền `*.trycloudflare.com` mới nhất gán vào `tunnel_host`.
6. **Kiến trúc AI đa tầng trên Server (3-Tier AI Processing Pipeline):**
   * *Tầng 1:* Nội suy bậc ba (Bicubic Interpolation) nâng kích thước và khử răng cưa.
   * *Tầng 2:* Suy luận YOLOv8 thời gian thực phát hiện thùng hàng / người / vật cản kèm độ tin cậy.
   * *Tầng 3:* Giải mã mã vạch / QR Code qua `pyzbar` (và fallback OpenCV `QRCodeDetector`) phục vụ dẫn đường và cập cảng.

---

### 2.2. Phân hệ 2 — Cảm biến Laser 2D YDLidar X2 & Động học AGV (`ESP32-S3`)

#### 2.2.1. Nguyên lý & thông số kỹ thuật YDLidar X2
* **Vi điều khiển:** `ESP32-S3` (Xtensa Dual-Core 32-bit LX7, 240 MHz, 512 KB SRAM, hỗ trợ GPIO Matrix Routing định tuyến UART linh hoạt và cổng USB Native CDC).
* **Nguyên lý đo:** Tam giác quang học (Optical Triangulation) dùng tia laser hồng ngoại Class I (an toàn mắt người) hội tụ phản xạ lên cảm biến tuyến tính `Linear CCD Sensor`.
* **Thông số YDLidar X2:**
  * Dải đo khoảng cách: `0.12 m – 8.0 m`.
  * Tần số lấy mẫu: `3.000 mẫu/giây` (`3 kHz`).
  * Góc quét: `360°` toàn phương vị; tốc độ quay motor: `5 Hz – 8 Hz` (`300 – 480 vòng/phút`).
  * Độ phân giải góc: `0.6° – 1.0°`.
  * Giao tiếp: UART TTL `115.200 bps` (8N1), bộ đệm nhận mở rộng `4096 bytes`.

#### 2.2.2. Các công nghệ cốt lõi trên phân hệ LiDAR & Động học
1. **Đường ống WebSocket Full-Duplex WSS Native (`WiFiClientSecure`):**
   * Loại bỏ hoàn toàn thư viện ngoài `ArduinoWebsockets.h` (vốn hay lỗi biên dịch trên Arduino IDE).
   * Tự thực hiện HTTP Upgrade Handshake RFC 6455 qua cổng `443` với `X-Secret-Key`, kiểm tra mã phản hồi `HTTP/1.1 101 Switching Protocols`.
   * Vừa đẩy luồng byte nhị phân Lidar lên `/ws/push_lidar` (Uplink), vừa đọc khung Text WebSocket (`Opcode 0x01`) nhận lệnh động học và `#WIFI:CLEAR` (Downlink) trên cùng kết nối TCP TLS.
2. **Tự động dò, đảo chiều mềm & khóa cứng chân UART (Auto-Swap & Auto-Lock):**
   * Trong giai đoạn lắp thử nghiệm dây cắm rời trên `GPIO 16` và `GPIO 15`, thuật toán `tryLidarPinPair()` bật `M_EN` mức HIGH, phát xung khởi động `0xA5 0x60`, lắng nghe `600 ms`: nếu nhận `>= 16 bytes` hợp lệ thì kích hoạt `lidar_pin_locked = true`; nếu thất bại thì tự đảo cặp chân `(16, 15) <-> (15, 16)`.
   * > **Ghi chú đối chiếu phần cứng chính thức (PCB Altium 11/2026):** Khi đã hàn chết lên mạch in 2 lớp `PCB1.PcbDoc`, chân kết nối YDLidar X2 (`P1`) được cố định vào **`GPIO11` (`LIDA-TX` / UART RX2)** và **`GPIO12` (`LIDA-EN` / M_EN)**. Thông số chi tiết được trình bày tại Chương 4.
3. **Giải mã khung nhị phân `0xAA 0x55` & Công thức bù góc quang sai:**

| Trường dữ liệu | Kích thước | Mô tả chi tiết & Công thức tính |
| :--- | :---: | :--- |
| **PH** (Packet Header) | `2 bytes` | Mã định danh đầu gói luôn là `0xAA 0x55` (Little-Endian `0x55AA`) |
| **CT** (Packet Type) | `1 byte` | Bit 0 = `1`: Bắt đầu vòng quét mới (Zero Angle Flag); Bit 0 = `0`: Gói thông thường |
| **LSN** (Sample Quantity) | `1 byte` | Số lượng mẫu đo khoảng cách trong gói (thường 20–40 mẫu) |
| **FSA** (First Angle) | `2 bytes` | Góc mẫu đầu tiên: $\text{Angle}_{\text{FSA}} = \dfrac{\text{FSA} \gg 1}{64.0}$ (Độ; bit 0 luôn bằng 1) |
| **LSA** (Last Angle) | `2 bytes` | Góc mẫu cuối cùng: $\text{Angle}_{\text{LSA}} = \dfrac{\text{LSA} \gg 1}{64.0}$ (Độ; bit 0 luôn bằng 1) |
| **CS** (Check Code) | `2 bytes` | Mã kiểm lỗi XOR của toàn bộ các từ 16-bit trong gói tin |
| **Sᵢ** (Sample Distance) | $\text{LSN} \times 2\text{ bytes}$ | Khoảng cách thực tế từng điểm: $\text{Distance}_i = \dfrac{S_i}{4.0}$ (mm) |

* **Công thức hiệu chỉnh quang sai hình học (Optical Angle Correction):** Do trục phát và thu quang học lệch nhau một khoảng cơ học, bộ giải mã bù góc thực tế để tường phẳng không bị cong dạng cánh cung:
  $$\text{Angle}_{\text{Corrected}} = \text{Angle}_i + \arctan\left(\frac{21.8 \times (155.3 - \text{Distance}_i)}{155.3 \times \text{Distance}_i}\right)$$
4. **Bản đồ Radar SLAM 2D không biên giới hạn (Unbounded Dynamic Radar Canvas):**
   * Hỗ trợ Zoom & Pan tự do toàn không gian bán kính 6–8 m.
   * Phân dải màu nhiệt: `< 0.5 m` (Đỏ cảnh báo), `0.5 – 1.5 m` (Vàng), `> 1.5 m` (Xanh lục).
   * Vòng tròn đồng tâm mỗi `1 m` và lưới chia góc `30°`, vẽ quỹ đạo di chuyển của xe (Cyan Trail).
5. **Mô hình động học 2D & Odometry:**
   * Tích phân ước lượng vị trí theo thời gian $\Delta t$:
     $$x_t = x_{t-1} + v \cdot \cos(\theta) \cdot \Delta t, \qquad y_t = y_{t-1} + v \cdot \sin(\theta) \cdot \Delta t, \qquad \theta_t = \theta_{t-1} + \omega \cdot \Delta t$$
   * Trên phần cứng thực tế sử dụng **4 động cơ giảm tốc kim loại 1:90** gắn **4 bánh đa hướng Mecanum 80 mm** điều khiển qua 2 driver cầu H `TB6612FNG` (hỗ trợ cả chuyển động tiến/lùi, quay tại chỗ và di chuyển ngang/chéo).

---

### 2.3. Phân hệ 3 — Cấu hình Wi-Fi Thông minh, Đồng bộ P2P & Bảo mật

#### 2.3.1. Bài toán thực tế & giải pháp Flash NVS
Khi toàn bộ bo mạch được lắp kín bên trong khoang gầm kỹ thuật của xe AGV, việc tháo vỏ cắm cáp nạp lại SSID/Password mỗi khi đổi địa điểm xưởng là bất tiện. Hệ thống lưu thông tin mạng vào phân vùng bộ nhớ không bay hơi **NVS (Non-Volatile Storage)** thông qua thư viện `<Preferences.h>`:
* Namespace: `"agv_wifi"`; hai khóa chuỗi: `"ssid"` và `"pass"`.
* Dữ liệu không mất khi tắt công tắc chính hoặc hết pin; khi khởi động gọi `loadWiFiFromFlash()`, khi lưu gọi `saveWiFiToFlash()`, khi reset gọi `clearWiFiFromFlash()`.

#### 2.3.2. Captive Portal DNS Cổng 53 tự bung cửa sổ
Khi khởi động không tìm thấy mạng Wi-Fi quen thuộc (sau khoảng 8 giây quét):
1. Hai bo mạch bật chế độ AP+STA (`WIFI_AP_STA`) với IP tĩnh `192.168.4.1/24`:
   * **ESP32-CAM:** SSID `AGV_CAM_WIFI` (Mật khẩu WPA2-PSK: `12345678`).
   * **ESP32-S3:** SSID `AGV_S3_WIFI` (Mật khẩu WPA2-PSK: `12345678`).
2. `DNSServer` lắng nghe cổng UDP `53`, trả IP `192.168.4.1` cho mọi truy vấn tên miền (Wildcard `"*"`).
3. WebServer cổng `80` đón đầu toàn bộ URL kiểm tra kết nối của các hệ điều hành:
   * **Android:** `/generate_204`, `/gen_204`.
   * **Apple iOS / iPadOS / macOS:** `/hotspot-detect.html`.
   * **Windows:** `/connecttest.txt`, `/redirect`.
4. Trình duyệt hệ thống tự bung trang `"CÀI ĐẶT WI-FI XE AGV"` tràn màn hình (thời gian chờ tối đa `90 giây`) mà người dùng không cần gõ địa chỉ IP.

#### 2.3.3. Đồng bộ kép P2P 1-chạm & Xóa Wi-Fi 2 phương thức
* **Đồng bộ P2P 1-chạm (`syncWiFiToSiblingESP`):** Khi người dùng lưu Wi-Fi trên một mạch (ví dụ ESP32-CAM), mạch đó tự quét tìm AP của mạch còn lại (`AGV_S3_WIFI`), kết nối bằng mật khẩu `12345678`, gửi `HTTP POST http://192.168.4.1/peer_sync` (`ssid=...&pass=...`). Mạch nhận lưu ngay vào NVS và cả 2 cùng chuyển sang mạng Wi-Fi mới. Quá trình đối xứng hoàn toàn nếu thao tác từ ESP32-S3 sang `AGV_CAM_WIFI`.
* **Xóa Wi-Fi về mặc định (2 cách):**
  1. *Tại chỗ trên Captive Portal:* Bấm nút xóa trên trang `192.168.4.1` (`/clear`), mạch tự xóa NVS và gọi `/peer_clear` sang mạch anh em.
  2. *Từ xa trên Web Dashboard (Remote OTA Clear):* Dashboard gọi `POST /api/wifi_config` với `{"ssid": "CLEAR", "password": ""}` -> Server đẩy chuỗi `#WIFI:CLEAR\n` qua WSS xuống cả 2 ESP32 để xóa trắng NVS.
* **Bảo mật WPA2-PSK (`12345678`):** Chống người lạ kết nối vào AP cấu hình để xóa mạng hoặc chiếm quyền điều khiển.

---

## CHƯƠNG 3: THIẾT KẾ CƠ KHÍ, KHUNG XE, BẢN VẼ 2D/3D CAD & GIA CÔNG

*(Tổng hợp chi tiết từ `Báo cáo Thiết kế Cơ khí và Khung Xe AGV.md/.doc`, `Ban_Ve_Phac_Thao_2D_Khung_Xe_AGV.html`, `Thiet_Ke_3D_AGV.html`, `Thiet_Ke_AGV_3D.scad`, `Inventor_CAD_Files/` và `Bao_Cao/4_3D khung xe/`)*

### 3.1. Kiến trúc xe tải đầu vuông (Cab-Over Truck AGV) & Kết cấu vật liệu lai

Thiết kế cơ khí của xe tự hành AGV lấy cảm hứng từ dòng **xe tải đầu vuông công nghiệp (Cab-Over Square Truck)** gồm 2 phân khu chức năng rõ rệt: **Đầu Cabin điều hướng & gắp hàng** phía trước (`10 × 25 × 10 cm`) và **Thùng chở hàng kèm khoang gầm kỹ thuật** phía sau (`25 × 25 × 5 cm`).

#### Giải pháp phân bổ vật liệu tối ưu tải trọng (Hybrid Chassis)
Để đảm bảo **4 động cơ giảm tốc bánh răng kim loại 1:90 (3–6V, chuẩn TT)** hoạt động đạt hiệu suất cao nhất khi di chuyển ngang (Strafe) bằng bánh Mecanum 80 mm và không gây quá dòng cho 2 IC cầu H `TB6612FNG`, tổng trọng lượng bản thân xe (chưa tính hàng) được kiểm soát dưới ngưỡng **`2.0 – 2.5 kg`**:
1. **Khung gầm chịu lực chính (Main Chassis Frame):** Sử dụng **thanh sắt V lỗ đa năng `V25 × 25 × 2 mm`** (hoặc thép tấm mỏng đục lỗ `1.0 – 1.2 mm`) giúp hạ thấp trọng tâm (Center of Gravity), chống võng sàn, tạo 4 hốc rãnh bánh xe âm vào thân và chịu lực vặn xoắn khi xe đi ngang.
2. **Vỏ Cabin đầu vuông & Thành thùng hàng:** Sử dụng tấm **Alu (nhôm nhựa), Mica hoặc nhựa In 3D** gắn lên khung xương thép để giữ form vuông vức, thẩm mỹ cao và giảm ~50% khối lượng phần thân trên.
3. **Giá đỡ động cơ (Motor Mounts):** Sử dụng **4 gá ôm chữ U chuyên dụng chuẩn TT (`G140`/`G141`)** hoặc gá hợp kim nhôm chữ L, cố định mỗi động cơ bằng 2 bu-lông `M3 × 30 mm` xuyên thân kèm đai ốc chống tự tháo.

### 3.2. Sơ đồ bố trí hình học tổng thể (Top View & Side Elevation View)

#### 3.2.1. Bản vẽ mặt bằng nhìn từ trên xuống (Top View)

```text
                  [MẶT TRƯỚC ĐẦU XE - RỘNG 250mm (25cm)]
                  +-------[HC-SR05 Chính Giữa]-------+
     Bánh Trước   |  (Lidar X2)    [ĐẾ CÁNH TAY]     |   Bánh Trước
     Trái 80mm ===|   Cách trái     Chính giữa       |=== Phải 80mm
    (Tâm X=65mm)  |     50mm       (X=40, Y=125)     |   (Tâm X=65mm)
                  |       CABIN (100 x 250 mm)       |
                  +----------------------------------+  <-- Vách ngăn X = 100mm (10cm)
                  |                                  |
                  |         THÙNG CHỞ HÀNG           |
                  |       (250 x 250 x 50 mm)        |
                  |                                  |
                  |    [Dưới gầm sàn thùng chứa:     |
     Bánh Sau     |     Mạch PCB 150x90mm + Pin]     |   Bánh Sau
     Trái 80mm ===|                                  |=== Phải 80mm
    (Tâm X=285mm) |                                  |   (Tâm X=285mm)
                  +----------------------------------+
                  [ĐUÔI XE - TỔNG CHIỀU DÀI X = 350mm (35cm)]
```

#### 3.2.2. Bản vẽ mặt cắt dọc nhìn ngang (Side Elevation View)

```text
          [ESP32-CAM gắn trên cổ tay]
                 \   [Cánh Tay 3 Servo]
       [Lidar X2] \      ||
         [===]     \____/||\____
      +------------+               (Nóc Cabin cao 175mm so với mặt đất)
      |            |
      |   CABIN    |   +------------------------+  (Mép thành thùng cao 125mm)
      | 100x100mm  |   |   LÒNG THÙNG CHỞ HÀNG  |  (Thành thùng cao 50mm)
  [o] |            |---|     (Dài 250 mm)       |  <-- Mặt sàn thùng (Cao 75mm)
HC-SR +------------+---+------------------------+
      |   KHOANG GẦM KỸ THUẬT (Cao 45mm)        |  <-- Chứa PCB 150x90mm + Pin 3S
      +-----(O)--------------------------(O)----+  <-- Đáy gầm cách đất 30mm
           Bánh Trước 80mm             Bánh Sau 80mm
           (Tâm X = 65mm)              (Tâm X = 285mm)
```

### 3.3. Bảng thông số kích thước chi tiết toàn bộ thân xe (17 hạng mục)

| STT | Hạng mục thiết kế cơ khí | Kích thước (`cm`) | Kích thước (`mm`) | Dung sai & Ghi chú gia công |
| :-: | :--- | :---: | :---: | :--- |
| **I** | **KÍCH THƯỚC BAO CHUNG (OVERALL)** | | | |
| 1 | Chiều dài tổng thể khung xe ($L$) | **`35.0 cm`** | **`350 mm`** | Gồm `100 mm` đầu Cabin + `250 mm` Thùng xe |
| 2 | Chiều rộng thân khung xe ($W$) | **`25.0 cm`** | **`250 mm`** | Thiết kế 4 hốc bánh âm sâu `45 mm` × dài `96 mm` (lọt lòng dầm gầm `160 mm`); nếu lắp bánh ngoài rộng phủ bì `~320 mm` |
| 3 | Khoảng sáng gầm xe ($H_{\text{clear}}$) | **`3.0 cm`** | **`30 mm`** | Từ mặt đất đến mặt đáy khoang gầm kỹ thuật |
| 4 | Chiều dày khoang gầm kỹ thuật ($H_{\text{bay}}$) | **`4.5 cm`** | **`45 mm`** | Độ cao từ `30 mm` đến `75 mm` (chứa vừa PCB + ESP32-S3 + Pin) |
| 5 | Độ cao mặt sàn thùng hàng ($H_{\text{bed}}$) | **`7.5 cm`** | **`75 mm`** | Tính từ mặt đất lên mặt sàn đặt thùng hàng |
| **II** | **KÍCH THƯỚC CABIN ĐẦU VUÔNG** | | | |
| 6 | Chiều dài Cabin ($L_{\text{cab}}$) | **`10.0 cm`** | **`100 mm`** | Tính từ mũi xe ($X = 0$) đến vách ngăn thùng ($X = 100\text{ mm}$) |
| 7 | Chiều rộng Cabin ($W_{\text{cab}}$) | **`25.0 cm`** | **`250 mm`** | Đồng bộ bề ngang với thân xe |
| 8 | Chiều cao Cabin ($H_{\text{cab}}$) | **`10.0 cm`** | **`100 mm`** | Tính từ mặt sàn thùng (`75 mm`) $\rightarrow$ Đỉnh nóc cao `175 mm` |
| **III** | **KÍCH THƯỚC THÙNG CHỞ HÀNG PHÍA SAU** | | | |
| 9 | Chiều dài lòng thùng ($L_{\text{cargo}}$) | **`25.0 cm`** | **`250 mm`** | Từ vách sau Cabin ($X = 100\text{ mm}$) đến đuôi xe ($X = 350\text{ mm}$) |
| 10 | Chiều rộng lòng thùng ($W_{\text{cargo}}$) | **`25.0 cm`** | **`250 mm`** | Mặt sàn vuông `250 × 250 mm`, thiết kế dạng nắp mở bản lề |
| 11 | Chiều cao thành thùng ($H_{\text{wall}}$) | **`5.0 cm`** | **`50 mm`** | Mép trên thành thùng cao `125 mm` so với đất, giữ hàng không xê dịch |
| **IV** | **HỆ THỐNG BÁNH XE MECANUM & ĐỘNG CƠ** | | | |
| 12 | Kích thước bánh xe Mecanum | **`8.0 × 3.8 cm`** | **`80 × 38 mm`** | 4 bánh đa hướng (2 bánh Trái + 2 bánh Phải), khớp trục TT |
| 13 | Độ cao tâm trục động cơ so với đất | **`4.0 cm`** | **`40 mm`** | Bằng đúng bán kính bánh xe $R = 40\text{ mm}$ |
| 14 | Tọa độ trục 2 bánh trước ($X_{\text{front}}$) | **`6.5 cm`** | **`65 mm`** | Tính từ mũi xe (nằm thẳng dưới trọng tâm Cabin & Cánh tay) |
| 15 | Tọa độ trục 2 bánh sau ($X_{\text{rear}}$) | **`28.5 cm`** | **`285 mm`** | Cách đuôi xe `65 mm` |
| 16 | Chiều dài cơ sở 2 trục ($L_{\text{wheelbase}}$) | **`22.0 cm`** | **`220 mm`** | Khoảng cách tâm trục trước $\leftrightarrow$ tâm trục sau |
| 17 | Khoảng cách tâm 2 lỗ bắt ốc trên Motor | **`1.75 cm`** | **`17.5 mm`** | Lỗ $\Phi 3.2\text{ mm}$, dùng bu-lông `M3 × 30 mm` + gá chữ U `G140`/`G141` |

### 3.4. Bảng kê kích thước cắt thanh sắt V lỗ (`V25 × 25 × 2 mm`)

Theo bản vẽ phác thảo 2D gia công (`Ban_Ve_Phac_Thao_2D_Khung_Xe_AGV.html`), danh sách phôi thanh sắt V lỗ cần cắt gồm:

| STT | Tên đoạn khung cần cắt | Số lượng | Chiều dài cắt | Vị trí lắp ráp trên khung xe |
| :-: | :--- | :---: | :---: | :--- |
| 1 | **Dầm dọc gầm chính** (tạo hốc bánh) | `02 thanh` | `350 mm` (`35 cm`) | Chạy dọc suốt gầm xe, đặt thu vào trong `45 mm` mỗi bên (lọt lòng giữa 2 thanh là `160 mm`). |
| 2 | **Dầm dọc tầng sàn trên** | `02 thanh` | `350 mm` (`35 cm`) | Chạy dọc theo 2 mép ngoài cùng (`250 mm`) ở độ cao mặt sàn `75 mm` (phủ trên 4 hốc bánh xe). |
| 3 | **Dầm ngang khung gầm, sàn & nóc** | `09 thanh` | `250 mm` (`25 cm`) | 4 thanh chắn trước/sau 4 hốc bánh ở đáy gầm (`X=0, 113, 212, 325`) + 3 thanh ở sàn thùng + 2 thanh trước/sau nóc Cabin. |
| 4 | **Thanh sườn hông giữa 2 hốc bánh** | `02 thanh` | `124 mm` (`12.4 cm`) | Nối mép ngoài giữa hốc bánh trước và hốc bánh sau (từ `X = 113 mm` đến `X = 237 mm`). |
| 5 | **Thanh đỡ Bo mạch PCB (`150×90 mm`)** | `02 thanh` | `160 mm` (`16 cm`) | Bắt ngang qua 2 dầm dọc gầm, cách nhau đúng `140 mm` để bắt 4 trụ đồng góc PCB (`140×80 mm`). |
| 6 | **4 Trụ đứng khung Cabin** | `04 thanh` | `100 mm` (`10 cm`) | Dựng thẳng đứng từ mặt sàn (`75 mm`) lên tới nóc Cabin (`175 mm`). |
| 7 | **Khung nóc Cabin & Đỡ Mâm Xoay Bi** | `04 thanh` | `100 mm` (`10 cm`) | 2 thanh mép ngoài + 2 thanh ở giữa cách nhau `71 mm` để bắt 4 góc Mâm Xoay Bi Sắt. |
| 8 | **Khung thành thùng hàng phía sau** | `02 dọc + 2 trụ + 1 ngang` | `250 mm` / `50 mm` | 2 thanh dọc dài `250 mm` + 2 trụ góc đuôi cao `50 mm` + 1 thanh ngang đuôi dài `250 mm`. |

### 3.5. Tọa độ định vị cảm biến, cánh tay Robot, khoang gầm & quy tắc bánh Mecanum

#### 3.5.1. Cụm Cánh Tay Robot 3 Bậc Tự Do + Mâm Xoay Bi Sắt + Camera Eye-in-Hand
* **Mâm xoay bi sắt vuông (Lazy Susan Turntable):** Kích thước `71 × 71 mm` (3 inch), gắn trên nóc Cabin tại tọa độ ngang $Y = 125\text{ mm}$ (chính giữa trục đối xứng dọc), tọa độ dọc $X = 40\text{ mm}$ *(trong bản vẽ CAD `45 mm` tính từ mép trước Cabin)*.
* **Phân bổ 4 kênh Servo qua mạch `PCA9685` (địa chỉ I2C `0x40`) + Cảm biến góc `AS5600` (`0x36`):**
  * **Kênh 0 — Khớp Đế xoay ngang (1× MG996R 360° dưới gầm mâm xoay):** Gắn kết hợp cảm biến từ 12-bit `AS5600` (4096 bước) đọc góc quay tuyệt đối `0.0° – 360.0°`.
    * Góc `0°`: Hướng thẳng ra phía trước đầu xe để tiếp cận và gắp thùng hàng.
    * Góc `0° ± 30°`: Lia qua lại quét tìm mã QR và căn tâm thùng hàng.
    * Góc `180°`: Quay ngược ra phía sau để đặt thùng hàng vào chính giữa thùng xe (`250 × 250 mm`).
  * **Kênh 1 & Kênh 2 — Khớp Vai & Khớp Khuỷu nâng hạ (2× MG996R 180°, kích thước chuẩn `40.3 × 20.0 × 36.6 mm`, tai `53.6 mm`, nhông đồng 25T):** Điều khiển độ vươn và nâng/hạ thùng hàng.
  * **Kênh 3 (hoặc Kênh 2 trên cấu hình 3 Servo) — Khớp Ngàm Kẹp bánh răng song song (1× MG996R 180°):** Đóng/mở kẹp gắp thùng hàng.
* **Vị trí gắn Camera AI ESP32-CAM ("Eye-in-Hand"):** Gắn cố định trên cổ tay cánh tay (phía trên ngàm kẹp `30 mm`), trục quang học song song hướng mở ngón kẹp.

#### 3.5.2. Cảm biến Quét Laser 360° YDLidar X2 (Trên nóc Cabin)
* **Tọa độ tâm mắt đọc:** Cách mép trái Cabin `50 mm` (trong bản CAD Inventor đặt ở `Y = 45 mm`, cách tâm đế cánh tay `75–80 mm`), cách mép trước Cabin `45 mm`.
* **Độ cao lắp đặt:** Bắt trên 4 trụ đồng Standoff M3 cao `30 – 40 mm` trên mặt nóc Cabin (`175 mm`), đưa thấu kính laser lên độ cao `~205 – 239 mm` so với mặt đất.
* **Lọc góc khuất cơ khí:** Phần mềm SLAM & Pathfinding tự động lọc các điểm phản xạ cự ly gần (`< 150 mm` / vùng thân cánh tay) để tránh tạo vật cản ảo.

#### 3.5.3. Cảm biến Siêu âm HC-SR05 (Mặt trước Cabin)
* **Vị trí khoét lỗ:** Chính giữa mặt trước cản Cabin (`Y = 125 mm`), độ cao tâm cách mặt đất `~58 – 60 mm`.
* **Kích thước lỗ khoét:** 2 lỗ tròn đường kính `16 mm`, khoảng cách tâm 2 lỗ `26 mm`.

#### 3.5.4. Khoang gầm kỹ thuật & Quy tắc lắp 4 bánh Mecanum chữ `X`
* **Khoang gầm kỹ thuật (`250 × 250 × 45 mm` dưới sàn thùng):**
  * Bo mạch PCB trung tâm (`150 × 90 mm`, 4 lỗ M3 `140 × 80 mm`) đặt trên 4 trụ đồng cách điện cao `10 – 12 mm`.
  * Khối Pin Li-ion 3S 12V đặt sát trục giữa xe để cân bằng tải trọng 4 bánh.
  * Mặt sàn thùng hàng phía trên (`250 × 250 mm`) thiết kế dạng nắp mở bản lề để thao tác công tắc nguồn, nạp code và bảo trì mạch.
* **Quy tắc lắp chiều con lăn 4 bánh Mecanum `80 mm` (Bắt buộc chuẩn chữ `X` nhìn từ trên xuống):**
  * **Bánh Trước - Trái (`M1`):** Con lăn hướng `\`
  * **Bánh Trước - Phải (`M2`):** Con lăn hướng `/`
  * **Bánh Sau - Trái (`M3`):** Con lăn hướng `/`
  * **Bánh Sau - Phải (`M4`):** Con lăn hướng `\`

### 3.6. Hồ sơ bản vẽ 3D CAD (Autodesk Inventor 2027, SolidWorks, OpenSCAD, Three.js)

Dự án đã hoàn thiện bộ hồ sơ CAD đa nền tảng lưu trữ trong `D:\do_an\Inventor_CAD_Files\` và `D:\do_an\Bao_Cao\`:

1. **Bộ Autodesk Inventor 2027 (`Inventor_CAD_Files/` & `Bao_Cao/2_Thiet_Ke_3D_CAD/Inventor_CAD_AGV/`):**
   * `01_Khung_Sat_V_Lo_Co_Hoc_Banh.ipt` — Khung sắt V lỗ V25 có 4 hốc rãnh bánh xe.
   * `02_Cum_4_Banh_Mecanum80_Va_Motor_1_90.ipt` — Cụm 4 bánh Mecanum 80 mm + 4 motor xanh 1:90 + gá G140.
   * `03_Bo_Mach_PCB_150x90_Altium.ipt` — Bo mạch PCB 150×90 mm chuẩn Gerber Altium + khối Pin 3S.
   * `04_Mam_Xoay_Bi_Sat_71x71_MG996R_360_AS5600.ipt` — Mâm xoay bi sắt 71×71 + Servo MG996R 360° + cảm biến AS5600.
   * `05_Canh_Tay_3xMG996R_180_Kep_Banh_Rang_ESP32CAM.ipt` — Cánh tay 3×MG996R 180° + kẹp bánh răng song song + ESP32-CAM.
   * `06_Cam_Bien_YDLidar_X2_Va_HCSR05.ipt` — Cảm biến YDLidar X2 & HC-SR05.
   * `AGV_Xe_Tai_Dau_Vuong_Assembly.iam` — Bản vẽ lắp tổng thể 6 cụm chi tiết.
2. **Bộ SolidWorks (`Bao_Cao/4_3D khung xe/`):**
   * Bản lắp tổng thể: `Ban_ve_lap_AGV.SLDASM`.
   * 14 chi tiết khung xe (`.SLDPRT`): `17.6mm_V3.SLDPRT`, `canh_ben_cabin_1.SLDPRT`, `canh_ben_cabin_2.SLDPRT`, `La6_250mm.SLDPRT`, `Ngang_cabin.SLDPRT`, `Ngang_cabin_2.SLDPRT`, `Ngang_cabin_3.SLDPRT`, `pass_ge.SLDPRT`, `V3_12,4mm.SLDPRT`, `V3_13cm_cabin.SLDPRT`, `V3_17,6mm.SLDPRT`, `V3_22cm_thung.SLDPRT`, `V3_25mm.SLDPRT`, `V3_khung_giua.SLDPRT`.
   * Cụm cánh tay (`ARM/`): `ĐẾ.SLDPRT` (+ `ĐẾ.SLDDRW`, `ĐẾ.pdf`), `Part2.SLDPRT` (+ `Part2.SLDDRW`, `Part2.pdf`), `Part3.SLDPRT` (+ `Part3.SLDDRW`, `Part3.pdf`).
3. **Trình xem tương tác & Bản vẽ 2D/3D nhẹ:**
   * `Bao_Cao/2_Thiet_Ke_3D_CAD/Thiet_Ke_3D_AGV.html` (Three.js tương tác, có bảng BOM, chế độ bung lắp ráp, mô phỏng gắp hàng, bản vẽ 2D ISO/TCVN, xuất `.STL`).
   * `Bao_Cao/2_Thiet_Ke_3D_CAD/Thiet_Ke_AGV_3D.scad` (Mô hình tham số OpenSCAD/FreeCAD).
   * `Bao_Cao/1_Tai_Lieu_Bao_Cao/Ban_Ve_Phac_Thao_2D_Khung_Xe_AGV.html` (4 hình chiếu SVG tỷ lệ 1px = 1mm + bảng cắt phôi).
   * `Bao_Cao/2_Thiet_Ke_3D_CAD/ảnh 3d/` (9 ảnh chụp render 3D `Screenshot 2026-11-18 ...png`).

---

## CHƯƠNG 4: THIẾT KẾ PHẦN CỨNG, SƠ ĐỒ NGUYÊN LÝ, ĐI DÂY & GIA CÔNG PCB (ALTIUM DESIGNER)

*(Tổng hợp đầy đủ từ `Báo cáo Thiết kế Mạch và Hướng dẫn Đi dây PCB AGV.md/.doc`, `Báo cáo Tổng hợp 3 Module ESP32 AGV.doc`, `yeu-cau-bao-gia-pcb.txt`, `Design Rule Check - PCB1.html` và thư mục `Bao_Cao/3_Mach_PCB_Altium/`)*

### 4.1. Tổng quan kiến trúc phần cứng 5 khối

* **Bộ điều khiển trung tâm:** `ESP32-S3-DevKitC-1 (N16R8V)` (Dual-Core Xtensa LX7 240 MHz).
* **Phần mềm thiết kế:** Altium Designer (`xe_tu_hanh.PrjPcb`, `Sheet1.SchDoc`, `PCB1.PcbDoc`).
* **Quy cách chế tạo mạch:** Mạch in 2 lớp (2-Layer FR-4 PCB), kích thước **`150 × 90 mm`** (4 lỗ bắt trụ M3 khoảng cách `140 × 80 mm`), độ dày `1.6 mm`, đồng `1 oz` (`35 µm`), phủ xanh lá, bề mặt mạ thiếc chì (`HASL with lead`), test điện 100% (`E-test`).
* **Ngày cập nhật sơ đồ nguyên lý mới nhất:** `18/11/2026` (bổ sung Header `P2` cho cảm biến góc từ 360° `AS5600`).

Hệ thống điện tử chia thành 5 khối chức năng module hóa:
1. **Khối Xử Lý Trung Tâm (Master Controller - `U3`):** ESP32-S3 DevKitC-1 đảm nhiệm giao tiếp Wi-Fi WebSocket lên Server, điều khiển 2 cầu H `TB6612FNG`, đọc `YDLidar X2` qua UART (`GPIO11`/`GPIO12`), kích hoạt siêu âm `HC-SR05` (`GPIO14`/`GPIO13`), và điều khiển **bus I2C kép (`SDA = GPIO6`, `SCL = GPIO10`)** nối chung `PCA9685` (`0x40`) và `AS5600` (`0x36`).
2. **Khối Quản Lý Nguồn & Hạ Áp (`PS1` & `PS2`):**
   * Nguồn sơ cấp: Pin Li-ion 3S (`11.1 V` danh định, `12.6 V` đầy) cấp qua cọc nguồn `HD6`.
   * Buck `PS1` (`LM2596` → `5.1 V / 3 A`): Cấp riêng cho ESP32-S3, ESP32-CAM, YDLidar X2, HC-SR05, nguồn logic `VCC` cho 2×TB6612 và `PCA9685`.
   * Buck `PS2` (`LM2596` → `6.0 V / 3 A`): Cấp riêng cho chân công suất `VM` của 2×TB6612 (bảo vệ 4 động cơ 3–6V khỏi quá áp 12V) và thanh ray $V^+$ của `PCA9685` nuôi các động cơ Servo.
3. **Khối Công Suất Động Cơ (`U2`, `U4` - 2×TB6612FNG):** Mỗi mạch Dual H-Bridge MOSFET điều khiển 2 động cơ DC 1:90; mỗi kênh có tụ hóa `$470\,\mu\text{F}/25\,\text{V}$` bù áp tức thời và tụ gốm `$100\,\text{nF}$` dập nhiễu cao tần.
4. **Khối Chấp Hành Servo & Phản Hồi Góc (`U1` + `P2`):** `PCA9685` (`0x40`) tạo xung phần cứng 12-bit PWM điều khiển 1 Servo `MG996R 360°` (Kênh 0 - Đế xoay) + 3 Servo `MG996R 180°` (Kênh 1, 2, 3 - Vai, Khuỷu, Kẹp); `AS5600` (`0x36`) đọc góc tuyệt đối `0.0° – 360.0°` (4096 bước) trên cùng bus I2C.
5. **Khối Cảm Biến Định Vị & Thị Giác:** `YDLidar X2` (`P1`), `HC-SR05` / `HY-SRF05` (`JP1` qua cầu phân áp $1\text{k}\Omega : 2\text{k}\Omega$), và `AI-Thinker ESP32-CAM` (nguồn 5V).

---

### 4.2. Thiết kế nguồn xung Buck DC-DC chống sụt áp (Brownout) & bảo vệ phần cứng

Hiện tượng **Brownout Reset** (vi điều khiển tự reset liên tục hoặc nháy đèn flash ESP32-CAM khi phát sóng Wi-Fi hoặc khởi động motor Lidar) xảy ra do:
* Khi chip ESP32 kích hoạt bộ khuếch đại công suất RF Wi-Fi, dòng đỉnh tức thời vọt từ `80 mA` lên `500 – 800 mA` trong vài micro-giây.
* Động cơ quay tháp của `YDLidar X2` khi khởi động tạo dòng khởi động (Inrush Current) lên tới `1.0 A – 1.5 A`.
* Nếu dùng cổng USB máy tính hoặc IC tuyến tính `AMS1117 3.3V`, đường `5V` bị sụt dưới ngưỡng bảo vệ `2.8 – 3.0 V` gây reset chip.

**Giải pháp chuẩn công nghiệp đã áp dụng:**
1. Dùng 2 module nguồn xung Buck DC-DC (`LM2596` hoặc `MP1584`) dòng định mức tối thiểu `3.0 A` tách riêng mạch Logic (`5.1 V`) và mạch Công suất Motor/Servo (`6.0 V`).
2. Hàn bổ sung tụ hóa nhôm **`1000 µF / 16 V`** song song ngay sát chân `5V` và `GND` của `ESP32-CAM` và `ESP32-S3` làm bể tích năng lượng cục bộ, bù áp tức thời khi phát xung RF.
3. Trong firmware vô hiệu hóa cảnh báo sụt áp giả bằng thanh ghi phần cứng `WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);`.
4. Với cảm biến siêu âm `HC-SR05` (ngõ ra `ECHO` mức `5.0 V`), bắt buộc qua cầu phân áp điện trở **$1\text{ k}\Omega : 2\text{ k}\Omega$** hạ xuống **`3.33 V`** an toàn trước khi đưa vào `GPIO13` của ESP32-S3.

---

### 4.3. Toàn bộ 8 bảng kết nối chi tiết linh kiện (Bản cập nhật 18/11/2026)

#### 4.3.1. Bảng 1 — Sơ đồ chân vi điều khiển trung tâm `ESP32-S3-DevKitC-1` (`U3`)

| Chân trên Bo DevKit | Tên Pin / Net Label | Hướng tín hiệu | Kết nối đến linh kiện | Chức năng chi tiết trong hệ thống AGV |
| :--- | :--- | :--- | :--- | :--- |
| **J1_1, J1_2** | `3V3` / `M1.1` | Nguồn ra | Chân `STBY` của 2×TB6612 & Pin 1 (`VCC`) của Header `P2 (AS5600)` | Kéo chân Standby kích hoạt 2 Driver động cơ và cấp nguồn chuẩn `3.3V` cho cảm biến góc từ `AS5600` |
| **J1_6** | `GPIO6` / `SV1.2` | I/O (SDA) | Chân `SDA` của `PCA9685` **và** Pin 4 (`SDA`) của `P2 (AS5600)` | Đường truyền dữ liệu bus I2C chung cho cả `PCA9685` (`0x40`) và `AS5600` (`0x36`) |
| **J1_16** | `GPIO10` / `SV1.1` | Output (SCL) | Chân `SCL` của `PCA9685` **và** Pin 3 (`SCL`) của `P2 (AS5600)` | Đường xung nhịp đồng hồ bus I2C (`400 kHz`) chung cho cả `PCA9685` và `AS5600` |
| **J1_17** | `GPIO11` / `LIDA-TX` | Input (RX2) | Chân `TX` của `YDLidar X2` (`P1.2`) | Nhận dòng byte dữ liệu điểm đo quét laser 360° |
| **J1_18** | `GPIO12` / `LIDA-EN` | Output | Chân `M_EN` của `YDLidar X2` (`P1.3`) | Bật / Tắt motor quay quét laser của mắt LiDAR |
| **J1_19** | `GPIO13` | Input | Điểm giữa cầu phân áp $1\text{k}\Omega : 2\text{k}\Omega$ | Nhận xung phản hồi `ECHO` từ `HC-SR05` (giảm áp từ `5V` xuống `3.3V`) |
| **J1_20** | `GPIO14` / `HC-SR05.1` | Output | Chân `TRIG` của `HC-SR05` (`JP1.2`) | Phát xung siêu âm `10 µs` kích hoạt đo khoảng cách |
| **J3_18** | `GPIO21` / `M1.2` | Output (PWM) | Chân `PWMA` của TB6612 #1 (`U2`) | Điều xung PWM tốc độ Động cơ 1 (Trước - Trái) |
| **J3_16** | `GPIO48` / `M1.3` | Output (DIR) | Chân `AIN1` của TB6612 #1 (`U2`) | Điều khiển chiều quay Động cơ 1 (Trước - Trái) |
| **J3_17** | `GPIO47` / `M1.4` | Output (DIR) | Chân `AIN2` của TB6612 #1 (`U2`) | Điều khiển chiều quay Động cơ 1 (Trước - Trái) |
| **J3_12** | `GPIO36` / `M1.7` | Output (PWM) | Chân `PWMB` của TB6612 #1 (`U2`) | Điều xung PWM tốc độ Động cơ 2 (Trước - Phải) *(Bắt buộc tắt PSRAM khi nạp)* |
| **J3_15** | `GPIO45` / `M1.8` | Output (DIR) | Chân `BIN1` của TB6612 #1 (`U2`) | Điều khiển chiều quay Động cơ 2 (Trước - Phải) |
| **J3_13** | `GPIO35` / `M1.9` | Output (DIR) | Chân `BIN2` của TB6612 #1 (`U2`) | Điều khiển chiều quay Động cơ 2 (Trước - Phải) *(Bắt buộc tắt PSRAM khi nạp)* |
| **J3_10** | `GPIO38` / `M1.12` | Output (PWM) | Chân `PWMA` của TB6612 #2 (`U4`) | Điều xung PWM tốc độ Động cơ 3 (Sau - Trái) |
| **J3_8** | `GPIO40` / `M1.13` | Output (DIR) | Chân `AIN1` của TB6612 #2 (`U4`) | Điều khiển chiều quay Động cơ 3 (Sau - Trái) |
| **J3_9** | `GPIO39` / `M1.14` | Output (DIR) | Chân `AIN2` của TB6612 #2 (`U4`) | Điều khiển chiều quay Động cơ 3 (Sau - Trái) |
| **J3_5** | `GPIO2` / `M1.17` | Output (PWM) | Chân `PWMB` của TB6612 #2 (`U4`) | Điều xung PWM tốc độ Động cơ 4 (Sau - Phải) |
| **J3_7** | `GPIO41` / `M1.18` | Output (DIR) | Chân `BIN1` của TB6612 #2 (`U4`) | Điều khiển chiều quay Động cơ 4 (Sau - Phải) |
| **J3_6** | `GPIO42` / `M1.19` | Output (DIR) | Chân `BIN2` của TB6612 #2 (`U4`) | Điều khiển chiều quay Động cơ 4 (Sau - Phải) |
| **J1_21** | `5V0` / `5v1` | Nguồn vào | Ngõ ra `OUT+` của Buck LM2596 #1 (`PS1`) | Cấp nguồn `5.1V` nuôi toàn bộ vi điều khiển ESP32-S3 |
| **J1_22, J3_1, J3_21, J3_22** | `GND` | Nguồn âm | Net `GND_Logic` | Nối chung mass hệ thống logic vi điều khiển |

#### 4.3.2. Bảng 2 — Driver `TB6612FNG #1` (`U2` — Cụm Động Cơ Trước: M1 & M2)

| Số chân IC | Ký hiệu chân | Net trên Schematic | Kết nối thực tế / Ngoại vi | Chức năng kỹ thuật |
| :---: | :--- | :--- | :--- | :--- |
| **1** | `VM` | `6v` | Ngõ ra Buck 2 (qua tụ $C_1$ $470\,\mu\text{F}$) | Nguồn công suất động cơ `3–6V` an toàn |
| **2** | `VCC` | `5v1` | Ngõ ra Buck 1 (qua tụ $C_2$ $100\,\text{nF}$) | Nguồn logic nội IC (`2.7V – 5.5V`) |
| **3, 8, 9** | `GND` | `GND_PWR` | Nối về cực âm Cọc nguồn `HD6` | Mass công suất thoát dòng lớn của motor |
| **4** | `A01` | `M1.5` | Pin 1 của Cọc Terminal `HD2` | Cực dương Động cơ Trước - Trái (`M1`) |
| **5** | `A02` | `M1.6` | Pin 2 của Cọc Terminal `HD2` | Cực âm Động cơ Trước - Trái (`M1`) |
| **6** | `B02` | `M1.11` | Pin 2 của Cọc Terminal `HD3` | Cực âm Động cơ Trước - Phải (`M2`) |
| **7** | `B01` | `M1.10` | Pin 1 của Cọc Terminal `HD3` | Cực dương Động cơ Trước - Phải (`M2`) |
| **10** | `PWMB` | `M1.7` | `GPIO36` (`J3_12`) của ESP32-S3 | Tín hiệu xung PWM tốc độ Motor 2 (`20 kHz`) |
| **11** | `BIN2` | `M1.9` | `GPIO35` (`J3_13`) của ESP32-S3 | Logic điều khiển chiều quay Motor 2 |
| **12** | `BIN1` | `M1.8` | `GPIO45` (`J3_15`) của ESP32-S3 | Logic điều khiển chiều quay Motor 2 |
| **13** | `STBY` | `M1.1` | Chân `3V3` (`J1_2`) của ESP32-S3 | Kéo CAO để giải phóng chế độ Standby |
| **14** | `AIN1` | `M1.3` | `GPIO48` (`J3_16`) của ESP32-S3 | Logic điều khiển chiều quay Motor 1 |
| **15** | `AIN2` | `M1.4` | `GPIO47` (`J3_17`) của ESP32-S3 | Logic điều khiển chiều quay Motor 1 |
| **16** | `PWMA` | `M1.2` | `GPIO21` (`J3_18`) của ESP32-S3 | Tín hiệu xung PWM tốc độ Motor 1 (`20 kHz`) |

#### 4.3.3. Bảng 3 — Driver `TB6612FNG #2` (`U4` — Cụm Động Cơ Sau: M3 & M4)

| Số chân IC | Ký hiệu chân | Net trên Schematic | Kết nối thực tế / Ngoại vi | Chức năng kỹ thuật |
| :---: | :--- | :--- | :--- | :--- |
| **1** | `VM` | `6v` | Ngõ ra Buck 2 (qua tụ $C_3$ $470\,\mu\text{F}$) | Nguồn công suất động cơ Sau `3–6V` an toàn |
| **2** | `VCC` | `5v1` | Ngõ ra Buck 1 (qua tụ $C_4$ $100\,\text{nF}$) | Nguồn logic nội IC TB6612 |
| **3, 8, 9** | `GND` | `GND_PWR` | Nối về cực âm Cọc nguồn `HD6` | Mass công suất thoát dòng lớn của motor |
| **4** | `A01` | `M1.15` | Pin 1 của Cọc Terminal `HD4` | Cực dương Động cơ Sau - Trái (`M3`) |
| **5** | `A02` | `M1.16` | Pin 2 của Cọc Terminal `HD4` | Cực âm Động cơ Sau - Trái (`M3`) |
| **6** | `B02` | `M1.21` | Pin 2 của Cọc Terminal `HD5` | Cực âm Động cơ Sau - Phải (`M4`) |
| **7** | `B01` | `M1.20` | Pin 1 của Cọc Terminal `HD5` | Cực dương Động cơ Sau - Phải (`M4`) |
| **10** | `PWMB` | `M1.17` | `GPIO2` (`J3_5`) của ESP32-S3 | Tín hiệu xung PWM tốc độ Motor 4 |
| **11** | `BIN2` | `M1.19` | `GPIO42` (`J3_6`) của ESP32-S3 | Logic điều khiển chiều quay Motor 4 |
| **12** | `BIN1` | `M1.18` | `GPIO41` (`J3_7`) của ESP32-S3 | Logic điều khiển chiều quay Motor 4 |
| **13** | `STBY` | `M1.1` | Chân `3V3` (`J1_2`) của ESP32-S3 | Kéo CAO để giải phóng chế độ Standby |
| **14** | `AIN1` | `M1.13` | `GPIO40` (`J3_8`) của ESP32-S3 | Logic điều khiển chiều quay Motor 3 |
| **15** | `AIN2` | `M1.14` | `GPIO39` (`J3_9`) của ESP32-S3 | Logic điều khiển chiều quay Motor 3 |
| **16** | `PWMA` | `M1.12` | `GPIO38` (`J3_10`) của ESP32-S3 | Tín hiệu xung PWM tốc độ Motor 3 |

#### 4.3.4. Bảng 4 — 2 Module Hạ Áp DC-DC Buck `LM2596` (`PS1` & `PS2`)

| Ký hiệu | Tên Pin Module | Net kết nối | Điện áp định mức | Chức năng & Tải tiêu thụ |
| :---: | :--- | :--- | :---: | :--- |
| **`PS1`** *(Buck Logic)* | `IN+` | `+12` | `11.1V – 12.6V` | Nhận nguồn từ cọc pin chính `HD6` |
| | `IN-` | `GND_PWR` | `0V` | Mass đầu vào công suất cao |
| | `OUT+` | `5v1` | **`5.1V DC (3A)`** | Nuôi ESP32-S3, ESP32-CAM, YDLidar X2, HC-SR05, `VCC` TB6612, `VCC` PCA9685 |
| | `OUT-` | `GND_Logic` | `0V` | Mass đầu ra nguồn sạch nuôi vi điều khiển |
| **`PS2`** *(Buck Động Cơ & Servo)* | `IN+` | `+12` | `11.1V – 12.6V` | Nhận nguồn từ cọc pin chính `HD6` |
| | `IN-` | `GND_PWR` | `0V` | Mass đầu vào công suất cao |
| | `OUT+` | `6v` | **`6.0V DC (3A)`** | Cấp nguồn cho `VM` của 2×TB6612 (4 động cơ 3–6V) và thanh ray $V^+$ của PCA9685 nuôi Servo |
| | `OUT-` | `GND_Logic` | `0V` | Nối chung mass hệ thống logic |

#### 4.3.5. Bảng 5 — Module Mở Rộng 16 Kênh PWM `PCA9685` (`U1`)

| Tên nhóm chân | Ký hiệu chân | Net kết nối | Điện áp | Mục đích sử dụng |
| :--- | :--- | :--- | :---: | :--- |
| **Nguồn Logic IC** | `VCC_1, VCC_2` | `5v1` | `5.0V` | Nguồn nuôi chip PCA9685 |
| **Nguồn Công Suất** | `V+_1` đến `V+_18` | `6v` | `6.0V` | Cấp điện dòng cao trực tiếp cho các động cơ Servo |
| **Mass Hệ Thống** | `GND_1` đến `GND_18` | `GND_Logic` | `0V` | Mass chung cho chip PCA9685 và các Servo |
| **Kích Hoạt Ngõ Ra** | `OE_1, OE_2` | `GND_Logic` | `0V` | Kéo thấp xuống mass để cho phép ngõ ra PWM hoạt động liên tục |
| **Giao Tiếp I2C** | `SDA_1, SDA_2` | `SV1.2` | `3.3V` | Nối vào `GPIO6` (`J1_6`) của ESP32-S3 |
| | `SCL_1, SCL_2` | `SV1.1` | `3.3V` | Nối vào `GPIO10` (`J1_16`) của ESP32-S3 |

#### 4.3.6. Bảng 6 — Cảm biến Siêu âm `HC-SR05` / `HY-SRF05` (`JP1`)

| Số chân `JP1` | Ký hiệu trên Cảm biến | Net kết nối | Mức điện áp | Mô tả & Cách đấu nối bảo vệ chân chip |
| :---: | :--- | :--- | :---: | :--- |
| **Pin 1** | `VCC` | `5v1` | `+5.0V` | Cấp nguồn nuôi bộ phát siêu âm `40 kHz` |
| **Pin 2** | `TRIG` | `HC-SR05.1` | `3.3V` | Cắm vào `GPIO14` (`J1_20`) của ESP32-S3 |
| **Pin 3** | `ECHO` | `HC-SR05.2` | `5.0V -> 3.33V` | **Qua cầu phân áp trở:** Nối vào 1 đầu $R_1$ (`1kΩ`), đầu ra nối `GPIO13` (`J1_19`) và $R_2$ (`2kΩ`) xuống GND |
| **Pin 4** | `OUT` | *Bỏ trống (NC)* | `--` | Chân chuyển chế độ của HY-SRF05, không cắm vào mass |
| **Pin 5** | `GND` | `GND_Logic` | `0V` | Chân mass thực sự của cảm biến |

#### 4.3.7. Bảng 7 — Cảm biến Laser 2D `YDLidar X2` (`P1` - `Lida-x2`)

| Chân Header | Tên tín hiệu | Net kết nối | Hướng truyền | Chức năng |
| :---: | :--- | :--- | :---: | :--- |
| **Pin 1** | `VCC` | `5v1` | Nguồn vào | Cấp nguồn `5V` nuôi quang học và motor quay (đỉnh $\ge 1.5\text{A}$) |
| **Pin 2** | `TX` | `LIDA-TX` | Lidar $\rightarrow$ ESP32 | Nối vào `GPIO11` (`J1_17` - UART RX2 của ESP32-S3) |
| **Pin 3** | `M_EN` / `M_CTR` | `LIDA-EN` | ESP32 $\rightarrow$ Lidar | Nối vào `GPIO12` (`J1_18` - Bật/tắt motor quét) |
| **Pin 4** | `GND` | `GND_Logic` | `0V` | Mass hệ thống logic |

#### 4.3.8. Bảng 8 — Cảm biến Góc Từ 360° `AS5600` (`P2` - Header 4 Chân `2.54 mm`) & Lưu ý đấu nối `ESP32-CAM`

* **Vị trí trên PCB (`PCB1.PcbDoc`):** Đặt `P2` ở cạnh trên bo mạch, ngay sát bên cạnh Header `P1` (`YDLidar X2`) và đầu trên của `PCA9685` (`U1`) để đi dây bus I2C cực ngắn ($\sim 10\text{ mm}$), hạn chế nhảy Via.
* **Trên bo `AS5600` (nằm trên nóc Cabin):** Hàn nối tắt chân `DIR` trực tiếp sang `GND` để cố định chiều tăng góc thuận kim đồng hồ (`0° -> 360°`); hai chân `OUT` và `GPO` bỏ trống; chỉ cần kéo đúng 4 sợi dây xuống `P2`.

| Chân Header `P2` (PCB) | Nối tới chân `AS5600` | Tên Net (`Sheet1.SchDoc`) | Kết nối về ESP32-S3 / PCA9685 | Mức điện áp & Quy tắc đi dây PCB |
| :---: | :---: | :---: | :--- | :--- |
| **Pin 1** | `VCC` | `M1.1` *(hoặc `3V3`)* | Chân `3V3` (`J1_1` / `J1_2`) của ESP32-S3 *(hoặc `5v1` nếu giữ nguyên `R1` trên bo AS5600)* | `3.3V DC` (Độ rộng đường mạch: `0.5 mm`) |
| **Pin 2** | `GND` *(+ nối tắt `DIR` vào `GND`)* | `GND_Logic` | Mass chung hệ thống logic (`GND`) | `0V` (Phủ đồng Polygon Pour `GND_Logic` trực tiếp vào chân) |
| **Pin 3** | `SCL` | `SV1.1` | Nối chung `GPIO10` (`J1_16`) & `SCL_1` của `PCA9685` | `3.3V` I2C Clock `400 kHz` (Độ rộng `0.3 – 0.4 mm`, đi song song `SDA`) |
| **Pin 4** | `SDA` | `SV1.2` | Nối chung `GPIO6` (`J1_6`) & `SDA_1` của `PCA9685` | `3.3V` I2C Data (`0.3 – 0.4 mm`). Địa chỉ I2C `AS5600 = 0x36`, không trùng `PCA9685 = 0x40` |

* **Đấu nối `AI-Thinker ESP32-CAM`:** Cấp nguồn `5V` từ mạch Buck `5.1V` (`PS1`), nối `GND` chung mass toàn xe; chân `GPIO 0` nối `GND` khi nạp code qua mạch nạp USB-TTL và tháo ra khi chạy thực tế (Run Mode).

---

### 4.4. File khai báo chân phần cứng cố định (`PinMap_AGV.h`)

File khai báo chân cố định khớp 100% với PCB đã thiết kế và đặt gia công:

```cpp
#ifndef PINMAP_AGV_H
#define PINMAP_AGV_H

// ==========================================
// 1. ĐỘNG CƠ CẦU TRƯỚC (DRIVER TB6612 #1)
// ==========================================
#define M1_PWM_PIN    21    // Động cơ 1 (Trước-Trái) - Xung PWM
#define M1_IN1_PIN    48    // Động cơ 1 - Chiều quay AIN1
#define M1_IN2_PIN    47    // Động cơ 1 - Chiều quay AIN2

#define M2_PWM_PIN    36    // Động cơ 2 (Trước-Phải) - Xung PWM (Lưu ý: Tắt PSRAM khi nạp)
#define M2_IN1_PIN    45    // Động cơ 2 - Chiều quay BIN1
#define M2_IN2_PIN    35    // Động cơ 2 - Chiều quay BIN2 (Lưu ý: Tắt PSRAM khi nạp)

// ==========================================
// 2. ĐỘNG CƠ CẦU SAU (DRIVER TB6612 #2)
// ==========================================
#define M3_PWM_PIN    38    // Động cơ 3 (Sau-Trái) - Xung PWM
#define M3_IN1_PIN    40    // Động cơ 3 - Chiều quay AIN1
#define M3_IN2_PIN    39    // Động cơ 3 - Chiều quay AIN2

#define M4_PWM_PIN    2     // Động cơ 4 (Sau-Phải) - Xung PWM
#define M4_IN1_PIN    41    // Động cơ 4 - Chiều quay BIN1
#define M4_IN2_PIN    42    // Động cơ 4 - Chiều quay BIN2

// ==========================================
// 3. BUS I2C KÉP: 16 SERVO (PCA9685) + CẢM BIẾN GÓC 360° (AS5600)
// ==========================================
#define I2C_SDA_PIN       6     // Chân dữ liệu SDA (Net SV1.2 - Dùng chung PCA9685 & AS5600)
#define I2C_SCL_PIN       10    // Chân xung nhịp SCL (Net SV1.1 - Dùng chung PCA9685 & AS5600)
#define PCA9685_I2C_ADDR  0x40  // Địa chỉ I2C của Module 16 Kênh Servo PCA9685 (U1)
#define AS5600_I2C_ADDR   0x36  // Địa chỉ I2C của Cảm biến góc từ 360° AS5600 (P2)

// ==========================================
// 4. MẮT QUÉT 2D LIDAR (YDLIDAR X2)
// ==========================================
#define LIDAR_RX_PIN  11    // Nhận dữ liệu PointCloud từ Lidar TX
#define LIDAR_EN_PIN  12    // Bật / tắt motor quay quét

// ==========================================
// 5. CẢM BIẾN SIÊU ÂM TRÁNH VA CHẠM (HC-SR05)
// ==========================================
#define SONAR_TRIG_PIN 14   // Chân phát xung Trigger
#define SONAR_ECHO_PIN 13   // Chân nhận xung Echo (qua cầu phân áp 1k:2k)

#endif // PINMAP_AGV_H
```

---

### 4.5. Lưu ý sống còn về `GPIO35` / `GPIO36` & tắt PSRAM khi nạp code ESP32-S3

> **CỰC KỲ QUAN TRỌNG VỀ BỘ NHỚ PSRAM:**  
> Vì `GPIO35` và `GPIO36` trên phiên bản `ESP32-S3 N16R8` được nối nội bộ vào đường dữ liệu của bộ nhớ Octal PSRAM:  
> Khi biên dịch và nạp code trên Arduino IDE, **BẮT BUỘC** chọn:  
> **`Tools` $\rightarrow$ `PSRAM` $\rightarrow$ `Disabled` (Tắt PSRAM)**.  
> Khi tắt PSRAM, chip ESP32-S3 giải phóng hoàn toàn 2 chân này để xuất xung PWM (`GPIO36`) và chiều quay `BIN2` (`GPIO35`) cho Động cơ 2 (`M2`) ổn định mà không bị treo hoặc panic reset.

---

### 4.6. Hồ sơ đặt gia công PCB thực tế & Kết quả kiểm tra Altium DRC

#### 4.6.1. Thông số đặt gia công mạch in thực tế (`yeu-cau-bao-gia-pcb.txt` & `In_PCB/`)
* **Đơn vị gia công:** `DATMACHINPCB.COM` (lưu kèm chứng từ `In_PCB/invoice.pdf` và `In_PCB/salesContract.pdf`).
* **Cấu hình đặt mạch:** 2 lớp · `90 × 150 mm` · số lượng `5 mạch`.
* **Vật liệu & hoàn thiện:** `FR-4` · dày `1.6 mm` · sơn phủ xanh lá · đồng `1 oz` · bề mặt mạ thiếc chì (`HASL with lead`) · kiểm tra điện 100% (`E-test`).
* **Chi phí tham khảo tiền diện tích:** `124.875 ₫` (chưa gồm chi phí thiết lập đơn hàng).
* **Gói Gerber xuất xưởng:** `PCB_AGV_Mecanum.zip` và `PCB_AGV_v2.zip` trong `Project Outputs for xe_tu_hanh/`.

#### 4.6.2. Báo cáo kiểm tra quy tắc thiết kế Altium DRC (`Design Rule Check - PCB1.html`, `19/11/2026 02:32:08 AM`)

| Quy tắc kiểm tra (Rule) | Ngưỡng cấu hình | Số vi phạm | Trạng thái |
| :--- | :--- | :---: | :---: |
| Clearance Constraint | `Gap = 0.35 mm` | `0` | Đạt |
| Short-Circuit Constraint | `Allowed = No` | `0` | Đạt |
| Width Constraint | `Min = 0.5 mm`, `Max = 2.5 mm`, `Preferred = 2 mm` | `0` | Đạt |
| Routing Topology / Power Plane Connect | Shortest / Relief (`0.508 mm`, 4 entries) | `0` | Đạt |
| Hole Size / Hole To Hole Clearance | `0.025 – 4 mm` / Gap `0.254 mm` | `0` | Đạt |
| Minimum Solder Mask Sliver | `Gap = 0.1 mm` | `0` | Đạt |
| Height Constraint | `Min = 0 mm`, `Max = 25.4 mm`, `Pref = 12.7 mm` | `0` | Đạt |
| **Un-Routed Net Constraint** | `(All)` | **`3`** | **Cần lưu ý kiểm tra khi hàn mạch** |
| **Net Antennae** | `Tolerance = 0 mm` | **`1`** | **Cần lưu ý kiểm tra khi hàn mạch** |

* **Chi tiết 4 điểm cảnh báo DRC ghi nhận ở bản `19/11/2026`:**
  1. `Un-Routed Net (GND_Logic)`: Giữa Pad `U1-GND_13 (140.716 mm, 66.548 mm)` (Multi-Layer) và Via `(142.6 mm, 66.6 mm)`.
  2. `Un-Routed Net (GND_Logic)`: Giữa Pad `U1-GND_9 (140.716 mm, 51.308 mm)` (Multi-Layer) và Via `(142.6 mm, 50.6 mm)`.
  3. `Un-Routed Net (GND_Logic)`: Giữa Pad `U4-3 (20.701 mm, 42.418 mm)` (Multi-Layer) và Via `(22.6 mm, 42.6 mm)`.
  4. `Net Antennae`: Via `(104.6 mm, 70.6 mm)` từ Top Layer sang Bottom Layer.
  *(Ghi chú: 3 cảnh báo Un-Routed đều thuộc vùng chân `GND_Logic` của thanh `PCA9685` (`U1`) và chân `3` `GND` của `TB6612 #2` (`U4`). Khi lắp ráp thực tế trên mạch đã in, cần đo thông mạch bằng đồng hồ VOM các chân này về `GND_Logic` / `GND_PWR` và câu dây bổ sung nếu lớp phủ đồng bị hở).*

---

## CHƯƠNG 5: DỮ LIỆU HUẤN LUYỆN & KẾT QUẢ MÔ HÌNH AI

### 5.1. Kho dữ liệu ảnh sạch thu thập cho YOLOv8 (`data/dataset_thung_hang/`)

* **Số lượng ảnh đã thu thập tại chỗ:** **`175` ảnh `.jpg`** chụp thực tế từ luồng `ESP32-CAM` (`latest_raw_frame` sạch, không dính overlay chữ FPS hay khung bounding box) vào ngày `12/11/2026`.
* **Cơ chế thu thập:** Thông qua bộ API tích hợp sẵn (`/api/dataset/capture_one`, `/api/dataset/toggle_auto`, `/api/dataset/status`) và các nút trên Web Dashboard.

### 5.2. Cấu hình & siêu tham số huấn luyện mô hình `train_advanced` (`args.yaml`)

Dữ liệu được gán nhãn và huấn luyện thành công thành mô hình nhận diện thùng hàng tùy biến lưu tại `models/best.pt` (`52.031.506 bytes` $\approx 49.62\text{ MiB}$, bản sao gốc nằm tại `data/train/content/runs/detect/train_advanced/weights/best.pt`):

| Tham số huấn luyện (`args.yaml`) | Giá trị cấu hình |
| :--- | :--- |
| `task` / `mode` | `detect` / `train` |
| `model` (Pretrained Backbone) | `yolov8m.pt` (`pretrained: true`) |
| `data` | `/content/carton_dataset-1/data.yaml` |
| `epochs` / `patience` | `300` (Early stopping `patience = 50`, dừng ở Epoch `146`) |
| `batch` / `imgsz` | `16` / `640` |
| `amp` / `optimizer` | `true` / `auto` (`lr0 = 0.01`, `lrf = 0.01`, `momentum = 0.937`, `weight_decay = 0.0005`) |
| `augment` | `true` (`mosaic = 1.0`, `close_mosaic = 10`, `fliplr = 0.5`, `scale = 0.5`, `translate = 0.1`, `erasing = 0.4`, `auto_augment = randaugment`, `hsv_h = 0.015`, `hsv_s = 0.7`, `hsv_v = 0.4`) |
| `loss weights` | `box = 7.5`, `cls = 0.5`, `dfl = 1.5` |

### 5.3. Kết quả định lượng theo các mốc Epoch (`results.csv`) & biểu đồ đánh giá

Quá trình huấn luyện chạy đến **Epoch `146`** (tổng thời gian `1307.2 giây` $\approx 21.8\text{ phút}$ trên GPU Colab), các chỉ số đánh giá chính xác ghi nhận từ `results.csv`:

| Epoch | Precision (B) | Recall (B) | mAP@50 (B) | mAP@50-95 (B) | `val/box_loss` | `val/cls_loss` | Ghi chú mốc huấn luyện |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **1** | `0.6000` | `0.1150` | `0.0602` | `0.0340` | `1.4145` | `12.6332` | Khởi tạo epoch đầu |
| **15** | `0.8693` | `0.7807` | `0.8562` | `0.6367` | `0.7874` | `0.9363` | Vượt mốc 85% mAP50 |
| **30** | `0.9121` | `0.8716` | `0.9048` | `0.6383` | `0.7412` | `0.5360` | Vượt mốc 90% mAP50 |
| **60** | `0.8941` | `0.8883` | **`0.9334`** | `0.6708` | `0.6521` | `0.4710` | **Đạt đỉnh mAP@50 cao nhất (`93.34%`)** |
| **96** | `0.9430` | `0.8221` | `0.9134` | **`0.6966`** | `0.6268` | `0.4656` | **Đạt đỉnh mAP@50-95 cao nhất (`69.66%`)** |
| **112** | `0.9070` | **`0.9308`** | `0.9293` | `0.6923` | `0.6110` | `0.4158` | **Đạt đỉnh Recall cao nhất (`93.08%`)** |
| **143** | **`0.9679`** | `0.8491` | `0.8905` | `0.6931` | **`0.5520`** | `0.4372` | Độ chính xác nhận diện rất cao, `val/box_loss` thấp nhất |
| **146** | `0.9639` | `0.7979` | `0.8990` | `0.6722` | `0.6162` | `0.5301` | Epoch dừng huấn luyện (Early Stopping) |

Toàn bộ biểu đồ trực quan kết quả huấn luyện được lưu tại `data/train/content/runs/detect/train_advanced/`:
* Đường cong đánh giá: `BoxF1_curve.png`, `BoxPR_curve.png`, `BoxP_curve.png`, `BoxR_curve.png`.
* Ma trận nhầm lẫn & phân bố nhãn: `confusion_matrix.png`, `confusion_matrix_normalized.png`, `labels.jpg`, `results.png`.
* Ảnh kiểm chứng batch train/val: `train_batch0..2.jpg`, `val_batch0_labels.jpg`, `val_batch0_pred.jpg`, `val_batch1_labels.jpg`, `val_batch1_pred.jpg`.

### 5.4. Dữ liệu thực nghiệm Imitation Learning & hiệu chuẩn định vị BLE Beacon

* **Tập dữ liệu lái mẫu Imitation Learning (`data/nav_imitation_dataset.csv`):** Hiện có **`454` dòng** (bao gồm 1 dòng tiêu đề + `453` mẫu lái thực tế đã ghi nhận), đã huấn luyện ra mô hình chính sách điều hướng `models/nav_policy.pt` (`63.797 bytes`). *(Lưu ý: mã nguồn `src/nav_imitation_ai.py` đang trong quá trình tối ưu nên tạm chưa gộp ở Chương 6; script CLI huấn luyện cố định `src/train_nav_ai.py` được báo cáo ở mục 6.4).*
* **Thông số hiệu chuẩn trạm định vị BLE Beacon (`beacon_calib.json`):**
  ```json
  {
    "tx_power_1m": -59.0,
    "path_loss_n": 1.63,
    "calib_rssi_1m": -59.0,
    "calib_rssi_2m": -63.9
  }
  ```
  Các tham số thực đo tại khoảng cách `1 m` (`-59.0 dBm`) và `2 m` (`-63.9 dBm`) cho hệ số suy hao đường truyền `path_loss_n = 1.63` dùng trong bộ lọc khoảng cách vùng kho (`zone_radius_cm = 200`).

---

## CHƯƠNG 6: BÁO CÁO MÃ NGUỒN CHI TIẾT CÁC MODULE CỐ ĐỊNH (KHÔNG CẦN SỬA CODE)

Chương này báo cáo chi tiết kiến trúc lập trình, giải thuật, tham số, hàm/lớp và luồng xử lý của toàn bộ các tệp mã nguồn **đã ổn định, cố định** trong dự án (không nằm trong danh sách các file đang fix lỗi).

---

### 6.1. Nhóm Mã Nguồn Vẽ & Dựng Hình CAD 2D/3D Tự Động (Cố định)

#### 6.1.1. Mô hình tham số OpenSCAD — `Bao_Cao/2_Thiet_Ke_3D_CAD/Thiet_Ke_AGV_3D.scad` (`122` dòng)
* **Mục đích:** Định nghĩa mô hình 3D tham số bằng mã nguồn OpenSCAD/FreeCAD với độ phân giải đường cong `$fn = 40`, đơn vị `mm`.
* **Bảng biến kích thước tham số toàn cục:**
  * `total_L = 350`, `total_W = 250`, `well_depth = 45`, `well_length = 96` (tạo lòng trong `inner_W = 160 mm` chừa 4 hốc bánh xe).
  * `cab_L = 100`, `cab_H = 100`, `wall_H = 50`, `vbar_size = 25`, `vbar_thick = 2.0`, `turntable_size = 71`.
  * Cao độ chuẩn: `ground_clear = 30`, `bay_H = 45`, `bed_Z = 75`, `roof_Z = 175`.
* **5 Module hình học chính:**
  1. `slotted_vbar(len, s, t)`: Dựng thanh sắt chữ L có dãy lỗ đục dọc 2 cánh đường kính `6.5 mm`, bước lỗ `20 mm`.
  2. `servo_mg996r()`: Dựng thân Servo `40.3 × 20.0 × 36.6 mm`, tai bắt ốc `53.6 × 19.5 × 2.5 mm`, cổ trục Ø12 mm và nhông đồng 25T cao tổng `47.6 mm`.
  3. `lazy_susan_turntable(sz, yaw_deg)`: Dựng 2 tấm vuông `71 × 71 × 2.2 mm` kẹp vòng bi tròn ở giữa (`d = sz * 0.75`, cao `3.5 mm`).
  4. `pcb_150x90_altium()`: Dựng board `150 × 90 × 1.6 mm`, khoét 4 lỗ Ø3.2 mm tại `(5,5), (5,85), (145,5), (145,85)`, kèm các khối linh kiện `ESP32-S3`, `2×TB6612`, `2×LM2596` và `PCA9685`.
  5. `agv_inventor_assembly()`: Lắp ráp 2 dầm dọc gầm tại `Y = 45` và `Y = 180`, 4 dầm ngang tại `X = 0, 113, 212, 325`, khung sàn trên, 4 trụ Cabin, cụm mâm xoay tại `(45, 125, 175)` và PCB đặt ở `(125, 80, 44)`.

#### 6.1.2. Hệ thống COM Automation & Macro VBA dựng 3D Autodesk Inventor 2027
* **Các tệp nguồn cố định:**
  * `Bao_Cao/2_Thiet_Ke_3D_CAD/Inventor_CAD_AGV/build_inventor_agv.vbs` (`452` dòng VBScript) & bản sao trong `Inventor_CAD_Files/build_inventor_agv.vbs`.
  * `Bao_Cao/2_Thiet_Ke_3D_CAD/Inventor_CAD_AGV/Inventor_Macro_Ve_AGV.bas` (`262` dòng VBA Macro chạy trực tiếp bằng `ALT+F11 -> F5`).
  * `Bao_Cao/2_Thiet_Ke_3D_CAD/1_Click_Ve_Truc_Tiep_Tren_Inventor_2027.bat` (`14` dòng) & `Inventor_CAD_AGV/1_Click_Ve_Truc_Tiep_Tren_Inventor_2027.bat` (`10` dòng) gọi `cscript.exe //NoLogo "build_inventor_agv.vbs"`.
* **Cơ chế hoạt động của `build_inventor_agv.vbs`:**
  1. Kết nối tới đối tượng COM `GetObject(, "Inventor.Application")` hoặc khởi chạy mới `CreateObject("Inventor.Application")`, chờ `invApp.Ready` tối đa 40 giây, bật `SilentOperation = True`.
  2. Hàm `mm(val)` chia `10.0` để quy đổi milimét sang centimet (đơn vị nội bộ của Inventor API).
  3. Bộ hàm tạo hình khối trên mặt phẳng `XY` (`WorkPlanes.Item(3)`): `AddBoxMM`, `AddCylZ_MM`, `AddSlottedVBarX/Y/Z` (đục lỗ Ø6.4 mm bước `25 mm`), `AddMG996RAt`, `SetPartColorRGB`.
  4. Tự động xuất 6 file chi tiết `.ipt` và ghép vào file lắp ráp tổng thể `AGV_Xe_Tai_Dau_Vuong_Assembly.iam` (đặt `occ1.Grounded = True` cho khung xe chính, chuyển hiển thị `kShadedWithEdgesRendering`, `GoHome()`, `Fit()`).

#### 6.1.3. Trình xem CAD 3D tương tác Three.js — `Bao_Cao/2_Thiet_Ke_3D_CAD/Thiet_Ke_3D_AGV.html` (`1682` dòng)
* **Các nhóm hàm cốt lõi:**
  * Dựng chi tiết 3D: `createSlottedSteelTexture()`, `createSlottedVBar()`, `createCornerGussetPlate()`, `createMG996RServo()`, `createMultiPurposeServoBracket()`, `createDetailedTurntableAssembly(71)`, `createDetailedGearGripper(54)`, `createDimensionLine3D()`, `createExplodedTrail()`.
  * Điều khiển giao diện & tương tác: `setCameraView(mode)` (Iso, Top, Side, Front, Soi gầm & hốc bánh), `focusPart()`, `toggleExplodeQuick()` (bung lắp ráp), `startPickAndPlaceDemo()` (mô phỏng động học gắp hàng), `toggleGroup()`.
  * Kỹ thuật & xuất xưởng: `populateBOMTable()` (xuất bảng vật tư BOM), `draw2DBlueprintSheets()` (vẽ bản vẽ kỹ thuật 2D `.IDW` tiêu chuẩn ISO/TCVN với 4 hình chiếu: Top View, Side Section View, Detail A Mâm xoay + AS5600, Detail B Các khớp cánh tay & kẹp bánh răng), và `exportSTL()` (xuất file 3D `.STL`).

#### 6.1.4. Bản vẽ phác thảo 2D SVG & bảng phôi — `Bao_Cao/1_Tai_Lieu_Bao_Cao/Ban_Ve_Phac_Thao_2D_Khung_Xe_AGV.html` (`363` dòng)
* Sử dụng 4 đồ họa `<svg>` tỷ lệ thực `1px = 1mm` trên lưới nền `20×20 mm`:
  1. Hình chiếu bằng khung gầm & 4 hốc bánh xe (`L = 350 mm`, `W = 250 mm`, 4 hốc `45×96 mm`, PCB `150×90 mm`).
  2. Hình chiếu cạnh & bố trí tầng (`Side View`, gầm `30 mm`, khoang kỹ thuật `45 mm`, thùng `50 mm`, đỉnh nóc Cabin `175 mm`, wheelbase `220 mm`).
  3. Mặt bằng khoan lỗ nóc Cabin (`100×250 mm`, Mâm xoay `71×71`, `YDLidar X2` cách trái `50 mm`, cách tâm đế tay `75 mm`).
  4. Sơ đồ quy tắc lắp con lăn 4 bánh Mecanum `80 mm` chuẩn chữ `X` (`M1 \`, `M2 /`, `M3 /`, `M4 \`).
* Tích hợp bảng kê 8 nhóm phôi sắt V lỗ `V25×25×2 mm` và CSS `@media print` cho phép in trực tiếp hoặc lưu PDF.

---

### 6.2. Module AI Tự Động Tìm Đường — `src/pathfinding_ai.py` (`498` dòng)

Module quy hoạch quỹ đạo toàn cục, tránh vật cản động và điều khiển bám đường thời gian thực cho xe AGV.

#### 6.2.1. Cấu trúc 4 lớp (`Class`) và thông số kỹ thuật

| Lớp (`Class`) | Vai trò | Tham số & Cơ chế cốt lõi |
| :--- | :--- | :--- |
| **`OccupancyGridMap`** | Bản đồ lưới chiếm chỗ 2D | - Kích thước mặc định: `200 × 200` ô, độ phân giải `50.0 mm/ô` $\rightarrow$ bao quát vùng `10 m × 10 m`.<br>- Tọa độ thế giới `(0, 0)` nằm tại tâm lưới `(100, 100)`.<br>- Hàm `update_from_lidar()`: lọc tia hợp lệ `60.0 < d_mm < max_valid_range_mm * 0.95` (mặc định `5500 mm`), đổi tọa độ cực sang Đề-các theo công thức $\text{rad} = \text{radians}(\text{deg} - 90.0)$.<br>- **Obstacle Inflation:** dùng phép giãn hình thái học `cv2.dilate` với kernel elip bán kính `inflation_radius_mm = 220.0 mm` ($\approx 4$ ô) để tránh va quẹt thân xe.<br>- `find_nearest_free_cell()`: tìm ô tự do gần nhất trong bán kính `10` ô nếu điểm đầu/đích rơi vào vùng đệm an toàn. |
| **`AStarPlanner`** | Bộ tìm đường toàn cục A* | - Tìm đường trên lưới `inflated_grid` theo **8 hướng di chuyển**: 4 hướng thẳng (chi phí `1.0`) và 4 hướng chéo (chi phí `1.414`).<br>- Heuristic: Khoảng cách Euclidean `math.hypot(dx, dy)`.<br>- **Chống cắt góc chéo:** Khi đi chéo `(dx != 0 and dy != 0)`, bắt buộc cả 2 ô kề `(cx + dx, cy)` và `(cx, cy + dy)` phải trống (`is_cell_free`). |
| **`PathSmoother`** | Làm mượt lộ trình | - Dùng thuật toán **Bresenham Line-of-Sight** (`has_line_of_sight`) kiểm tra tầm nhìn thẳng trên `inflated_grid` từ điểm hiện tại tới điểm xa nhất có thể nhìn thẳng để loại bỏ các điểm gãy khúc zíc-zắc dư thừa. |
| **`PathfindingAI`** | Bộ điều khiển bám đường & giám sát an toàn | - Ngưỡng chạm waypoint: `waypoint_reached_threshold_mm = 160.0 mm`.<br>- Ngưỡng chạm đích cuối: `goal_reached_threshold_mm = 120.0 mm`.<br>- Dung sai hướng: `heading_tolerance_deg = 14.0°`.<br>- Cự ly phanh khẩn cấp: `emergency_stop_distance_mm = 320.0 mm` (quét cung mũi xe `345°..359°` và `0°..15°` cộng bù góc `robot_theta_deg`, bỏ qua nhiễu `< 40 mm`).<br>- Chu kỳ vòng lặp bám đường: `_navigation_loop()` chạy bất đồng bộ bằng `asyncio`, tự động kích hoạt **Dynamic Replanning** khi bị kẹt vật cản quá `replan_cooldown = 2.5 s`. |

#### 6.2.2. Công thức điều khiển bám đường & Sơ đồ luồng `PathfindingAI`
Tại mỗi bước trong `_navigation_loop()`:
1. Tính vector tới waypoint tiếp theo: $\Delta x = x_{\text{wp}} - x_{\text{robot}}$, $\Delta y = y_{\text{wp}} - y_{\text{robot}}$.
2. Đổi về góc hướng mục tiêu trong hệ quy chiếu `slam_mapper` (góc `0°` hướng lên `-Y`):
   $$\text{target\_heading\_deg} = (\text{degrees}(\text{atan2}(\Delta y, \Delta x)) + 90.0) \bmod 360.0$$
3. Tính sai số góc chuẩn hóa về $[-180^\circ, +180^\circ]$:
   $$\text{heading\_err} = (\text{target\_heading\_deg} - r_\theta + 180.0) \bmod 360.0 - 180.0$$
   * Nếu $|\text{heading\_err}| > 14^\circ$: phát `'D'` (nếu dương) hoặc `'A'` (nếu âm), nghỉ `0.08 s`.
   * Nếu $|\text{heading\_err}| \le 14^\circ$: phát `'W'` tiến thẳng, nghỉ `0.12 s`.

```mermaid
flowchart TD
    S["set_goal(goal_x, goal_y)"] --> U["Cập nhật OccupancyGridMap từ polar_dist_mm\n+ Dilate bán kính 220mm"]
    U --> A["A* Planner (8 hướng, chống cắt góc)"]
    A -->|"Không có đường"| F["state = FAILED"]
    A -->|"Có đường"| SM["PathSmoother (Bresenham Ray-Casting)"]
    SM --> L["_navigation_loop() (NAVIGATING)"]
    L --> OBS{"check_front_obstacle()\nd < 320mm ở góc 345°..15°?"}
    OBS -->|"Có vật cản"| BRK["Phát 'G' phanh khẩn cấp (0.4s)\nstate = OBSTACLE_BLOCKED"]
    BRK --> RP{"Kẹt > 2.5s?"}
    RP -->|"Có"| RE["Dynamic Replanning A*"] --> L
    RP -->|"Chưa"| L
    OBS -->|"An toàn"| WP{"dist_to_wp <= ngưỡng?\n(160mm WP / 120mm Goal)"}
    WP -->|"Chạm đích cuối"| OK["Phát 'X' dừng xe\nstate = REACHED_GOAL"]
    WP -->|"Chạm WP giữa"| NEXT["Tăng current_waypoint_idx"] --> L
    WP -->|"Chưa tới"| CTL{"|heading_err| > 14°?"}
    CTL -->|"Có"| TURN["Phát 'D' (>0) hoặc 'A' (<0)"] --> L
    CTL -->|"Không"| FWD["Phát 'W' tiến thẳng"] --> L
```

---

### 6.3. Module AI Tự Động Cập Cảng Bốc Xếp — `src/docking_ai.py` (`299` dòng)

Module kết hợp **Visual Servoing** (từ tọa độ 4 đỉnh mã QR trên khung hình Camera `320×240`) và **Lidar Distance Fusion** (đo cự ly góc `355°..5°` theo hướng xe) để tiếp cận và bốc xếp hàng chính xác từng milimét.

#### 6.3.1. Tham số cấu hình cốt lõi của `DockingAI`
* Khung hình tham chiếu: `320 × 240 px`, tâm mục tiêu `center_x_target = 160.0 px`.
* Vùng dung sai căn tâm (Deadband): `deadband_px = 18.0 px` (vùng thẳng hướng: `142 px – 178 px`).
* Khoảng cách dừng cập cảng chuẩn: `target_dock_distance_mm = 150.0 mm`, dung sai `distance_tolerance_mm = 25.0 mm` (ngưỡng kích hoạt dừng `<= 175.0 mm`).
* Khoảng chuyển từ `APPROACHING` sang `PRECISION_DOCK`: `<= 350.0 mm`.
* Timeout mất dấu mã QR: `4.5 giây` (nếu mất dấu lâu hơn sẽ tự quay lại `SEARCHING`).
* 4 chế độ hành động `CARGO_ACTION`: `"lift"` (gửi `'U'`, chờ `2.5 s`), `"drop"` (gửi `'J'`, chờ `2.5 s`), `"gripper"` (gửi `'G'`, chờ `1.8 s`), `"dock_only"` (chỉ đỗ xe, chờ `0.5 s`).

#### 6.3.2. Máy trạng thái 6 bước (`State Machine`)

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SEARCHING: start_docking(target_tag, action)
    SEARCHING --> ALIGNING: Thấy QR khớp target_tag
    ALIGNING --> APPROACHING: |cx - 160| <= 18px
    APPROACHING --> PRECISION_DOCK: front_dist <= 350mm
    PRECISION_DOCK --> CARGO_ACTION: front_dist <= 175mm -> Phát 'G' (0.4s)
    CARGO_ACTION --> UNDOCKING: Xong lệnh 'U'/'J'/'G'
    UNDOCKING --> COMPLETED: Lùi 'S' 3 nhịp + 'X'
    ALIGNING --> SEARCHING: Mất QR > 4.5s
    APPROACHING --> SEARCHING: Mất QR > 4.5s
    PRECISION_DOCK --> SEARCHING: Mất QR > 4.5s
```

Chi tiết từng trạng thái trong `_docking_loop()`:
1. **`SEARCHING`:** Xoay quét xen kẽ (`8` nhịp `'D'` sau đó `12` nhịp `'A'`, mỗi nhịp `0.3 s`) cho tới khi giải mã được QR khớp `target_tag` (hoặc bất kỳ QR nào nếu `target_tag == ""`).
2. **`ALIGNING`:** Tính `cx = sum(p[0])/len(pts)`. Nếu `offset_x = cx - 160` vượt `±18 px`, phát `'A'` (nếu `< 0`) hoặc `'D'` (nếu `> 0`) mỗi `0.12 s` đến khi vào deadband.
3. **`APPROACHING`:** Tiến thẳng bằng `'W'` (`0.18 s`), đồng thời liên tục kiểm tra nếu `|offset_x| > 1.5 × 18 = 27 px` thì nắn hướng lại (`'A'`/`'D'`, `0.08 s`). Khi Lidar phía trước `<= 350 mm` thì chuyển sang `PRECISION_DOCK`.
4. **`PRECISION_DOCK`:** Nhấp từng bước tiến ngắn (`'W'` `0.09 s` rồi nhả `'X'` `0.15 s`) để tránh quán tính vượt quá. Khi `front_dist_mm <= 175 mm`, phát phanh khẩn cấp `'G'` và chờ `0.4 s`.
5. **`CARGO_ACTION`:** Phát lệnh cơ khí tương ứng (`'U'`, `'J'`, `'G'` hoặc giữ nguyên vị trí).
6. **`UNDOCKING` & `COMPLETED`:** Thực hiện lùi an toàn 3 nhịp (`'S'` + `0.2 s` × 3 lần) rồi phát `'X'`, kết thúc chu trình.

---

### 6.4. Script CLI Huấn Luyện AI Tự Lái — `src/train_nav_ai.py` (`57` dòng)

* **Chức năng:** Công cụ dòng lệnh (CLI) độc lập dùng để huấn luyện mạng học bắt chước (Imitation Learning / Behavioral Cloning — PyTorch) từ tập dữ liệu lái mẫu `data/nav_imitation_dataset.csv` và lưu trọng số tại `models/nav_policy.pt`.
* **Tham số dòng lệnh (`argparse`):**
  * `--epochs`: Số epoch huấn luyện (mặc định `60`).
  * `--lr`: Learning rate (mặc định `1e-3`).
* **Luồng thực thi:** Tự động xác định `PROJECT_ROOT`, khởi tạo `SLAMMapper(map_size=500, max_range_mm=5000)` và `NavImitationAI`, in thống kê phân bố số lượng mẫu theo từng nhãn hành động (`W, A, D, S, X`), gọi `nav_ai.train_model(epochs, lr)`, trả về mã thoát `1` nếu lỗi và in độ chính xác Validation (`val_acc`) cùng đường dẫn model khi hoàn tất.

---

### 6.5. Hạ tầng Cloudflare Tunnel & Đồng bộ `ntfy.sh` — `src/run_tunnel_sync.py` (`56` dòng)

* **Chức năng:** Khởi chạy tiến trình đường hầm `cloudflared.exe` tới `http://127.0.0.1:8000` qua giao thức HTTP/2 và tự động phát tên miền mới lên đám mây cho 2 ESP32.
* **Cơ chế xử lý chi tiết:**
  * Tìm kiếm binary `cloudflared.exe` theo thứ tự ưu tiên: `tools/cloudflared.exe` $\rightarrow$ `<root>/cloudflared.exe` $\rightarrow$ PATH hệ thống.
  * Chạy lệnh: `cloudflared.exe tunnel --protocol http2 --url http://127.0.0.1:8000`.
  * Dùng regex `https://([a-zA-Z0-9\-]+\.trycloudflare\.com)` đọc từng dòng stdout để bóc tách tên miền ngẫu nhiên ngay khi đường hầm sẵn sàng.
  * Hàm `publish_tunnel_domain(domain)`:
    1. Lưu URL đầy đủ `https://<domain>` vào `tools/current_tunnel_url.txt`.
    2. Dùng `ssl._create_unverified_context()` gửi HTTP `PUT` chứa tên miền lên `https://ntfy.sh/cuong_agv_tunnel_2026_secret` (timeout `5 s`). Việc bỏ qua kiểm tra chứng chỉ SSL ở bước này giúp khắc phục triệt để lỗi `CERTIFICATE_VERIFY_FAILED` khi đồng hồ hệ thống Windows bị đặt lệch năm (2026).

---

### 6.6. Công cụ đóng gói Update & Đồng bộ Git 1-Click — `src/pack_update.py` (`80` dòng) & `git_helper.py` (`244` dòng)

#### 6.6.1. `src/pack_update.py` — Đóng gói bản cập nhật siêu nhẹ (`< 100 KB`)
* **Mục đích:** Tạo gói nén cập nhật nhanh để gửi qua Zalo/mạng giữa các máy trong nhóm mà không kèm `venv` (~2 GB) hay `cloudflared.exe` (55 MB).
* **Quy tắc lọc file:**
  * Phần mở rộng cho phép (`allowed_exts`): `.py`, `.bat`, `.md`, `.ino`, `.h`, `.cpp`, `.json`, `.yaml`, `.yml`, `.gitignore`.
  * Model `.pt`: chỉ đóng gói file `.pt` tùy biến (loại trừ `yolov8n.pt`).
  * Thư mục bỏ qua (`skip_dirs`): `venv`, `__pycache__`, `.git`, `dataset_thung_hang`, `Goi_Update_Code`.
* **Đầu ra:** Sắp xếp file theo thời gian sửa mới nhất lên đầu (đánh dấu `[MOI SUA]` cho 3 file mới nhất), nén thành 2 bản trong `Goi_Update_Code/`: `Update_Code_AGV.zip` và `Update_Code_AGV_YYYYMMDD_HHMMSS.zip`, đồng thời tự mở cửa sổ Windows Explorer trỏ vào thư mục `Goi_Update_Code`.

#### 6.6.2. `git_helper.py` & `src/git_helper.py` — Đồng bộ nhóm GitHub 1-Click
* **Tự động hóa Git:** `find_git_exe()` quét các vị trí chuẩn trên Windows hoặc `where git`; nếu chưa có sẽ tự gọi `winget install --id Git.Git -e --source winget`.
* **Hỗ trợ tên file tiếng Việt:** Tự động chạy `git config core.quotepath false` để không bị escape ký tự Unicode trên tên thư mục/báo cáo tiếng Việt.
* **Sao lưu an toàn trước khi Pull (`backup_modified_files`):** Tự động copy toàn bộ file đang sửa đổi cục bộ sang `Goi_Update_Code/Backup_May_Hien_Tai_YYYYMMDD_HHMMSS/` trước khi kéo code mới.
* **Chế độ Push (`do_push`):** `git add .` $\rightarrow$ `git commit` $\rightarrow$ `git push -u origin main`; nếu remote có commit mới hơn thì tự động `pull --rebase --autostash` (fallback `--no-rebase -X ours`) rồi push lại.
* **Chế độ Pull (`do_pull`):** Cho phép chọn `[1] Tự động GỘP CHUNG` (`pull --rebase --autostash`, nếu xung đột chuyển sang commit tạm + `pull --no-rebase -X theirs`) hoặc `[2] Ghi đè 100% theo bản GitHub` (`fetch` + `reset --hard origin/main`).

---

### 6.7. Bộ kiểm thử tự động các module AI — `src/test_ai_modules.py` (`97` dòng) & `src/test_ai_suite.py` (`158` dòng)

* **`src/test_ai_modules.py`:** Tập kiểm thử nhanh 2 module cốt lõi:
  * `test_pathfinding()`: Kiểm tra ánh xạ `world_to_grid(0,0) == (100,100)`, kiểm tra `cv2.dilate` thổi phồng tường chắn, kiểm tra `AStarPlanner` tìm được đường vòng từ `(0,0)` đến `(0, 1500)`, `PathSmoother` giảm số waypoint và công thức góc heading (`0°` cho `(0,-1000)`, `90°` cho `(1000,0)`).
  * `test_docking()`: Mock `VisionAI` và `SLAMMapper`, kiểm tra `_get_qr_center()` ra đúng `(150.0, 130.0)` và `_get_front_lidar_distance()` trả về `152.0 mm`.
* **`src/test_ai_suite.py`:** Bộ kiểm thử tích hợp 5 hạng mục toàn hệ thống:
  1. `[1/5] test_grid_and_astar()`: Ánh xạ lưới `200×200`, thổi phồng tường chắn tại `gy = 110`, A* tìm đường tới `(0, 1200)` và kiểm chứng `PathSmoother` rút gọn waypoint.
  2. `[2/5] test_kinematics_and_obstacle()`: Kiểm tra hướng heading và phát hiện vật cản nguy hiểm trước mũi xe (`< 320 mm`) ở cả góc `theta = 0°` (`250 mm`) lẫn khi xe quay `theta = 90°` (`280 mm`).
  3. `[3/5] test_docking_visual_servoing()`: Kiểm tra tính tâm QR lệch phải (`cx = 220 px`, vượt `deadband_px = 18 px`) và đọc khoảng cách Lidar `150.0 mm`.
  4. `[4/5] test_slam_mapper_enhancements()`: Kiểm tra `apply_control_command('U')` / `('J')`, `set_planned_path()` và khả năng render bản đồ Base64 (`len > 500`).
  5. `[5/5] test_fastapi_endpoints()`: Kiểm tra `main.app` có đầy đủ 8 route chuẩn (`/api/ai/navigate`, `/api/ai/dock`, `/api/ai/stop`, `/api/ai/status`, `/api/control`, `/api/camera`, `/api/wifi_config`, `/ws`).

---

### 6.8. Hệ thống script triển khai & cấu hình môi trường cố định (`tools/` & thư mục gốc)

| Đường dẫn file | Nội dung & Vai trò |
| :--- | :--- |
| `tools/requirements.txt` | Liệt kê 7 thư viện Python cốt lõi: `fastapi`, `uvicorn`, `websockets`, `opencv-python`, `ultralytics`, `pyzbar`, `numpy`. |
| `tools/install.bat` | Script 1-click tự tạo môi trường ảo `venv`, nâng cấp `pip` và cài đặt toàn bộ gói trong `requirements.txt`. |
| `start_server.bat` | Tự động tìm `tools\venv` hoặc `venv` (tự gọi `install.bat` nếu chưa có), sau đó khởi chạy `python src\main.py` mở cổng `8000`. |
| `tools/start_tunnel.bat` | Kích hoạt `venv` và chạy `src\run_tunnel_sync.py` mở đường hầm Cloudflare + đồng bộ `ntfy.sh`. |
| `tools/train_nav_ai.bat` | Kích hoạt `venv` và chạy `src\train_nav_ai.py %*` để huấn luyện model `nav_policy.pt`. |
| `tools/dong_goi_update.bat` | Kích hoạt `venv` và chạy `src\pack_update.py` đóng gói file gửi Zalo. |
| `1_Day_Code_Len_Git.bat` | Tự dò tìm `python.exe` trên Windows (kể cả qua `py` launcher hoặc thư mục cài đặt chuẩn, bỏ qua WindowsApps alias) và gọi `git_helper.py push`. |
| `2_Keo_Code_Moi_Ve.bat` | Tự dò tìm `python.exe` tương tự và gọi `git_helper.py pull` để kéo và gộp code mới từ GitHub. |

---

## CHƯƠNG 7: HƯỚNG DẪN VẬN HÀNH, TRIỂN KHAI & MA TRẬN XỬ LÝ SỰ CỐ (TỪ A – Z)

### 7.1. Cài đặt môi trường trên máy mới
1. Cài đặt **Python 3.10, 3.11 hoặc 3.12** (tick chọn *"Add python.exe to PATH"* khi cài đặt).
2. Nhấp đúp vào `tools/install.bat` (hoặc chạy trực tiếp `start_server.bat` để tự gọi `install.bat`): tập lệnh sẽ tự tạo môi trường ảo `venv`, nâng cấp `pip` và cài đặt toàn bộ thư viện trong `tools/requirements.txt` (`fastapi`, `uvicorn`, `websockets`, `opencv-python`, `ultralytics`, `pyzbar`, `numpy`).

### 7.2. Quy trình khởi động hệ thống hàng ngày (10 giây)
1. **Bước 1 — Khởi động Server AI:** Nhấp đúp `start_server.bat` (chạy `src\main.py`). Server mở giao diện Web Dashboard tại `http://localhost:8000` và nạp mô hình YOLOv8 (`models/best.pt` hoặc `yolov8n.pt`).
2. **Bước 2 — Mở đường hầm Internet ra ngoài (tùy chọn khi chạy qua 4G/ngoài LAN):** Nhấp đúp `tools/start_tunnel.bat` (`src\run_tunnel_sync.py`). Hệ thống tự mở Cloudflare Tunnel (`--protocol http2`), lưu link vào `tools/current_tunnel_url.txt` và phát tên miền lên `https://ntfy.sh/cuong_agv_tunnel_2026_secret`.
3. **Bước 3 — Bật công tắc nguồn xe AGV:** Hai vi điều khiển `ESP32-CAM` và `ESP32-S3` tự kết nối Wi-Fi đã lưu trong Flash NVS, đọc link tunnel mới nhất từ `ntfy.sh` và thiết lập kết nối WSS về máy chủ; motor YDLidar X2 bắt đầu quay quét 360°.
4. **Bước 4 — Giám sát & Điều khiển:** Mở trình duyệt truy cập `http://localhost:8000`.

### 7.3. Quy trình cài đặt Wi-Fi 1 chạm (Captive Portal + P2P Sync) & Xóa mạng
* **Cài đặt Wi-Fi mới khi mang xe đến địa điểm khác:**
  1. Bật nguồn xe AGV; sau `8 giây` không tìm thấy Wi-Fi cũ, 2 mạch tự phát mạng cài đặt.
  2. Trên điện thoại kết nối vào `AGV_CAM_WIFI` (hoặc `AGV_S3_WIFI`), mật khẩu WPA2-PSK: **`12345678`**.
  3. Cửa sổ `"CÀI ĐẶT WI-FI XE AGV"` tự bung lên màn hình (qua Captive Portal DNS cổng 53).
  4. Chọn tên Wi-Fi mới, nhập mật khẩu và bấm **`[LƯU & KẾT NỐI NGAY]`**.
  5. Mạch vừa nhập sẽ tự động gửi HTTP POST `/peer_sync` sang mạch còn lại để cả 2 cùng lưu Flash NVS và chuyển sang mạng mới đồng thời.
* **Xóa Wi-Fi đã lưu về mặc định (2 cách):**
  * *Tại chỗ:* Bấm nút xóa (`/clear`) trên trang cấu hình `192.168.4.1` (tự động gọi `/peer_clear` sang mạch kia).
  * *Từ xa:* Bấm nút xóa Wi-Fi trên Web Dashboard (`POST /api/wifi_config` với `{"ssid": "CLEAR", "password": ""}`) $\rightarrow$ Server đẩy `#WIFI:CLEAR` qua WSS xuống cả 2 ESP32.

### 7.4. Bảng mã phím điều khiển Web Dashboard

| Phím điều khiển | Hành động động học | Mã lệnh gửi ESP32-S3 | Phản ứng của cơ cấu chấp hành |
| :--- | :--- | :---: | :--- |
| **W** / Mũi tên Lên | Tiến thẳng | `'W'` | Các bánh chủ động quay tiến về phía trước |
| **S** / Mũi tên Xuống | Lùi lại | `'S'` | Các bánh chủ động quay lùi về phía sau |
| **A** / Mũi tên Trái | Quay trái | `'A'` | Bánh phải tiến, bánh trái lùi (Quay trái tại chỗ) |
| **D** / Mũi tên Phải | Quay phải | `'D'` | Bánh trái tiến, bánh phải lùi (Quay phải tại chỗ) |
| **Spacebar** / **G** | Phanh khẩn cấp | `'G'` | Khóa cứng động cơ lập tức (Active Brake) / Kẹp gắp (`DockingAI`) |
| **X** | Dừng tự do | `'X'` | Ngắt xung động cơ, xe dừng tự do theo quán tính |
| **U** / **J** | Nâng / Hạ càng | `'U'` / `'J'` | Kích hoạt cơ cấu nâng/hạ (hoặc chu trình cánh tay robot `PCA9685`) |

### 7.5. Ma trận Chẩn đoán & Xử lý Sự cố toàn diện (Troubleshooting Matrix)

| Hiện tượng sự cố | Nguyên nhân kỹ thuật cốt lõi | Giải pháp khắc phục dứt điểm |
| :--- | :--- | :--- |
| **Biên dịch ESP32-S3 báo `ArduinoWebsockets.h: No such file or directory`** | Mở nhầm bản `.ino` cũ trước khi chuyển sang WSS Native hoặc IDE chưa nạp lại file mới. | Đóng Arduino IDE, mở đúng `firmware/esp32_s3_lidar/esp32_s3_lidar.ino` bản mới dùng `<WiFiClientSecure.h>` có sẵn, không cần thư viện ngoài. |
| **ESP32-S3 bị treo / không chạy Động cơ 2 (`M2`) khi nạp code** | `GPIO35` (`M2_IN2_PIN`) và `GPIO36` (`M2_PWM_PIN`) xung đột với chân dữ liệu Octal PSRAM trên `ESP32-S3 N16R8`. | Trong Arduino IDE bắt buộc vào **`Tools -> PSRAM -> Disabled`** trước khi biên dịch & nạp code. |
| **ESP32-CAM chớp đèn flash liên tục hoặc tự Reset** | Sụt áp nguồn (**Brownout Reset**) do cấp qua USB máy tính hoặc thiếu dòng đỉnh lúc phát RF Wi-Fi (`500–800 mA`). | Cấp nguồn `5.1V / 3A` từ Buck `LM2596` (`PS1`), hàn thêm tụ hóa `1000 µF / 16 V` sát chân `5V–GND`, tắt thanh ghi Brownout trong firmware. |
| **Động cơ YDLidar X2 không quay hoặc Radar không có điểm** | Đảo nhầm dây `TX`/`M_EN`, thiếu dòng khởi động `1.0–1.5A`, hoặc sai chân UART. | Đảm bảo nguồn `5.1V / 3A`, kiểm tra đúng `GPIO11 (TX)` & `GPIO12 (M_EN)` trên PCB (hoặc khởi động lại để chạy Auto-Swap `0xA5 0x60` nếu dùng bản nối dây `15/16`). |
| **Không đồng bộ được link Tunnel lên `ntfy.sh` (`CERTIFICATE_VERIFY_FAILED`)** | Đồng hồ Windows đặt năm 2026 khiến xác thực SSL chứng chỉ bị từ chối. | Trong `src/run_tunnel_sync.py` đã dùng `ssl._create_unverified_context()`; kiểm tra kết nối Internet và khởi động lại `start_tunnel.bat`. |
| **Hỏng/hở mạch chân `GND` trên `U1` (`PCA9685`) hoặc `U4` (`TB6612 #2`)** | Báo cáo DRC `19/11/2026` ghi nhận 3 Un-Routed Net tại `U1-GND_13`, `U1-GND_9` và `U4-3`. | Dùng đồng hồ VOM đo thông mạch các chân này về `GND_Logic` / `GND_PWR` trên PCB thật; nếu hở, câu một dây đồng nhỏ nối về chân mass kề cận. |

### 7.6. Lộ trình tích hợp Mission AI & Đóng gói `.EXE` (Từ `AGENTS.md` & `HANDOVER_AI_GUIDE.md`)
* **Tích hợp Mission AI ("Đi lấy thùng hàng mã QR = X"):** Phối hợp `YDLidar X2` (`polar_dist_mm` dẫn đường A* & né vật cản `0.15 m – 8 m`), `ESP32-CAM` (`YOLOv8 best.pt` nhận diện thùng hàng + `pyzbar` đọc đúng mã QR + `DockingAI` Visual Servoing căn tâm $X \approx 160\text{ px}$), `HC-SR05` đo áp sát (`8 – 12 cm`) và cánh tay 3 Servo `PCA9685` + `AS5600` gắp đặt lên thùng xe theo quỹ đạo nội suy mượt `15 ms/bước`.
* **Đóng gói phần mềm thương mại:** Sau khi hoàn thiện và kiểm thử ổn định toàn bộ module đang fix lỗi, sử dụng **PyInstaller** kết hợp **Inno Setup** để đóng gói server Python thành bộ cài đặt duy nhất `AGV_Setup_v1.0.exe`.

---

## CHƯƠNG 8: CẤU TRÚC DỰ ÁN & PHẦN MÃ NGUỒN ĐANG FIX LỖI (TẠM CHƯA GỘP)

### 8.1. Sơ đồ cây thư mục hiện tại của `d:\do_an`

```text
d:\do_an\
├── .gitignore
├── 1_Day_Code_Len_Git.bat              # [Cố định] Đẩy code lên GitHub 1-click
├── 2_Keo_Code_Moi_Ve.bat               # [Cố định] Kéo & gộp code từ GitHub 1-click
├── AGENTS.md                           # [Đã gộp] Hướng dẫn kiến trúc & AI Roadmap
├── beacon_calib.json                   # [Đã gộp] Tham số hiệu chuẩn BLE Beacon
├── git_helper.py                       # [Cố định - Đã gộp] Đồng bộ Git + backup tự động
├── start_server.bat                    # [Cố định - Đã gộp] Khởi chạy FastAPI Server (Port 8000)
├── back_up/
│   └── slam_backup_2026-12-05_17-01-08/ # Bản sao lưu slam_mapper.py & lidar_tcp_server.py (05/12/2026)
├── Bao_Cao/
│   ├── 1_Tai_Lieu_Bao_Cao/
│   │   ├── BAO_CAO_TONG_HOP_CHI_TIET_DU_AN_AGV.md  # <-- BÁO CÁO TỔNG HỢP NÀY
│   │   ├── Ban_Ve_Phac_Thao_2D_Khung_Xe_AGV.html   # [Đã gộp] Bản vẽ 2D SVG & bảng cắt V25
│   │   ├── Báo cáo Thiết kế Cơ khí và Khung Xe AGV.md / .doc
│   │   ├── Báo cáo Thiết kế Mạch và Hướng dẫn Đi dây PCB AGV.md / .doc
│   │   ├── Báo cáo Tổng hợp 3 Module ESP32 AGV.doc
│   │   ├── HANDOVER_AI_GUIDE.md
│   │   └── README.md
│   ├── 2_Thiet_Ke_3D_CAD/
│   │   ├── Thiet_Ke_3D_AGV.html                    # [Đã gộp] Trình xem 3D Three.js + 2D IDW + BOM + STL
│   │   ├── Thiet_Ke_AGV_3D.scad                    # [Đã gộp] Code 3D OpenSCAD
│   │   ├── 1_Click_Ve_Truc_Tiep_Tren_Inventor_2027.bat
│   │   ├── Inventor_CAD_AGV/                       # [Đã gộp] build_inventor_agv.vbs, .bas, .bat
│   │   └── ảnh 3d/                                 # 9 ảnh render + Project Outputs for xe_tu_hanh
│   ├── 3_Mach_PCB_Altium/
│   │   ├── In_PCB/                                 # invoice.pdf, salesContract.pdf
│   │   └── Đồ Án 1/                                # yeu-cau-bao-gia-pcb.txt, Sheet1.SchDoc, PCB1.PcbDoc, DRC, Gerber
│   └── 4_3D khung xe/                              # Bộ SolidWorks: Ban_ve_lap_AGV.SLDASM, 14 .SLDPRT & ARM/
├── data/
│   ├── dataset_thung_hang/                         # 175 ảnh sạch thu thập từ ESP32-CAM
│   ├── nav_imitation_dataset.csv                   # 454 dòng dữ liệu lái mẫu Imitation Learning
│   └── train/content/runs/detect/train_advanced/   # args.yaml, results.csv, biểu đồ & weights YOLOv8
├── firmware/                                       # [TẠM CHƯA GỘP CODE - ĐANG FIX LỖI]
│   ├── esp32_cam_stream/esp32_cam_stream.ino
│   ├── esp32_s3_beacon/esp32_s3_beacon.ino
│   ├── esp32_s3_lidar/esp32_s3_lidar.ino
│   └── test_4_motor_tb6612/test_4_motor_tb6612.ino
├── Inventor_CAD_Files/                             # 6 file .ipt + AGV_Xe_Tai_Dau_Vuong_Assembly.iam + scripts
├── models/
│   ├── best.pt                                     # Trọng số YOLOv8 nhận diện thùng hàng (~52 MB)
│   └── nav_policy.pt                               # Trọng số Imitation Learning (63.8 KB)
├── src/
│   ├── docking_ai.py                               # [Cố định - Đã gộp] Visual Servoing + Lidar Docking
│   ├── git_helper.py                               # [Cố định - Đã gộp] Bản đồng bộ trong src/
│   ├── pack_update.py                              # [Cố định - Đã gộp] Đóng gói Update < 100 KB
│   ├── pathfinding_ai.py                           # [Cố định - Đã gộp] Occupancy Grid + A* + Smoother
│   ├── run_tunnel_sync.py                          # [Cố định - Đã gộp] Cloudflare Tunnel + ntfy.sh
│   ├── test_ai_modules.py                          # [Cố định - Đã gộp] Unit test Pathfinding & Docking
│   ├── test_ai_suite.py                            # [Cố định - Đã gộp] Test tích hợp 5 hạng mục AI & API
│   ├── train_nav_ai.py                             # [Cố định - Đã gộp] CLI huấn luyện nav_policy.pt
│   ├── main.py                                     # [TẠM CHƯA GỘP CODE - ĐANG FIX LỖI]
│   ├── slam_mapper.py                              # [TẠM CHƯA GỘP CODE - ĐANG FIX LỖI]
│   ├── lidar_tcp_server.py                         # [TẠM CHƯA GỘP CODE - ĐANG FIX LỖI]
│   ├── vision_ai.py                                # [TẠM CHƯA GỘP CODE - ĐANG FIX LỖI]
│   └── nav_imitation_ai.py                         # [TẠM CHƯA GỘP CODE - ĐANG FIX LỖI]
└── tools/
    ├── cloudflared.exe, current_tunnel_url.txt
    ├── dong_goi_update.bat, install.bat, requirements.txt, start_tunnel.bat, train_nav_ai.bat
    └── venv/
```

### 8.2. Bảng tổng hợp các file cố định đã đưa vào báo cáo tổng

| Nhóm | Danh sách tệp cố định đã báo cáo | Chương tương ứng |
| :--- | :--- | :---: |
| **Tài liệu báo cáo gốc** | `Báo cáo Tổng hợp 3 Module ESP32 AGV.doc`, `Báo cáo Thiết kế Cơ khí và Khung Xe AGV.md/.doc`, `Báo cáo Thiết kế Mạch và Hướng dẫn Đi dây PCB AGV.md/.doc`, `HANDOVER_AI_GUIDE.md`, `AGENTS.md`, `README.md` | Chương 1, 2, 3, 4, 7 |
| **CAD 2D/3D & Altium** | `Thiet_Ke_AGV_3D.scad`, `build_inventor_agv.vbs`, `Inventor_Macro_Ve_AGV.bas`, `1_Click_Ve_Truc_Tiep_Tren_Inventor_2027.bat`, `Thiet_Ke_3D_AGV.html`, `Ban_Ve_Phac_Thao_2D_Khung_Xe_AGV.html`, `yeu-cau-bao-gia-pcb.txt`, `Design Rule Check - PCB1.html` | Chương 3, 4, 6 (6.1) |
| **Dữ liệu AI & Hiệu chuẩn** | `args.yaml`, `results.csv`, `beacon_calib.json`, `data/dataset_thung_hang/`, `data/nav_imitation_dataset.csv` | Chương 5 |
| **Mã nguồn Python cố định** | `src/pathfinding_ai.py`, `src/docking_ai.py`, `src/train_nav_ai.py`, `src/run_tunnel_sync.py`, `src/pack_update.py`, `git_helper.py`, `src/git_helper.py`, `src/test_ai_modules.py`, `src/test_ai_suite.py` | Chương 6 (6.2 – 6.7) |
| **Batch & Cấu hình** | `tools/requirements.txt`, `tools/install.bat`, `start_server.bat`, `tools/start_tunnel.bat`, `tools/train_nav_ai.bat`, `tools/dong_goi_update.bat`, `1_Day_Code_Len_Git.bat`, `2_Keo_Code_Moi_Ve.bat` | Chương 6 (6.8), 7 |

### 8.3. Danh mục các file đang fix lỗi / tối ưu — TẠM CHƯA GỘP MÃ NGUỒN

Theo trạng thái hiện tại trên nhánh làm việc (`git status`), nhóm các tệp dưới đây vẫn đang được chỉnh sửa, thử nghiệm và sửa lỗi nên **chưa gộp phân tích mã nguồn chi tiết** vào bản báo cáo tổng này. Sau khi hoàn tất fix lỗi và ổn định toàn hệ thống, phần code của các file này sẽ được bổ sung vào **Chương 9 & Chương 10**:

| STT | Đường dẫn tệp đang xử lý | Trạng thái | Ghi chú & Hồ sơ liên quan |
| :-: | :--- | :---: | :--- |
| 1 | `firmware/esp32_cam_stream/esp32_cam_stream.ino` | Đang sửa đổi (`M`) | Firmware truyền ảnh WSS, Zero-Bufferbloat ACK `'K'`, Smart ABR, Eye-in-Hand. |
| 2 | `firmware/esp32_s3_lidar/esp32_s3_lidar.ino` | Đang sửa đổi (`M`) | Firmware điều khiển 4 động cơ Mecanum, đọc Lidar X2, siêu âm HC-SR05, PCA9685 + AS5600, Beacon. |
| 3 | `firmware/esp32_s3_beacon/esp32_s3_beacon.ino` | Đang sửa đổi (`M`) | Firmware phát/đo trạm Beacon định vị kho (BLE / Wi-Fi FTM 802.11mc). |
| 4 | `firmware/test_4_motor_tb6612/test_4_motor_tb6612.ino` | Firmware test riêng | Chương trình kiểm tra độc lập 4 động cơ qua 2 driver TB6612FNG. |
| 5 | `src/main.py` | Đang sửa đổi (`M`) | Server FastAPI trung tâm, WebSocket, REST API & giao diện Web Dashboard. |
| 6 | `src/slam_mapper.py` | Đang sửa đổi (`M`) | Bộ xử lý SLAM 2D, lọc Beacon, Odometry & vẽ Radar Canvas *(có bản sao lưu tại `back_up/slam_backup_2026-12-05_17-01-08/`)*. |
| 7 | `src/lidar_tcp_server.py` | Đang sửa đổi (`M`) | Bộ phân tích gói tin `0xAA 0x55`, kiểm tra bit `FSA/LSA` & XOR checksum YDLidar X2 *(có bản sao lưu 05/12/2026)*. |
| 8 | `src/vision_ai.py` | Đang sửa đổi (`M`) | Pipeline YOLOv8 + giải mã QR (`pyzbar` ưu tiên + fallback `QRCodeDetector`) + thu thập dataset. |
| 9 | `src/nav_imitation_ai.py` | Đang sửa đổi (`M`) | Mạng MLP Behavioral Cloning 45 chiều `NavPolicyNet`, mirror augmentation & Safety Shield. |

#### Khung chờ bổ sung sau khi hoàn tất fix lỗi (Placeholder)
* **[Chờ cập nhật] CHƯƠNG 9: BÁO CÁO MÃ NGUỒN FIRMWARE VI ĐIỀU KHIỂN (`firmware/*.ino`)** — Sẽ bổ sung khi hoàn tất hiệu chỉnh `esp32_cam_stream.ino`, `esp32_s3_lidar.ino`, `esp32_s3_beacon.ino` và `test_4_motor_tb6612.ino`.
* **[Chờ cập nhật] CHƯƠNG 10: BÁO CÁO MÃ NGUỒN SERVER TRUNG TÂM & CÁC MODULE ĐANG TỐI ƯU (`main.py`, `slam_mapper.py`, `lidar_tcp_server.py`, `vision_ai.py`, `nav_imitation_ai.py`)** — Sẽ bổ sung khi chốt phiên bản ổn định cuối cùng.

---
*Kết thúc Báo cáo Kỹ thuật Tổng hợp Toàn diện Dự án Xe Tự Hành AGV (Phiên bản 07/12/2026).*
