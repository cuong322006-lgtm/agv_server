import os
import json
import asyncio
from typing import Optional, Dict, Any

from google import genai


DEFAULT_MODEL = "gemini-4-hydrogen"

SYSTEM_INSTRUCTION = """Bạn là Trợ lý AI điều khiển xe AGV Mecanum thông minh (ESP32-S3 + YDLidar X2 + HC-SR05 + ESP32-CAM YOLOv8/QR + Trạm định vị Wi-Fi FTM 3m).
Nhiệm vụ của bạn:
1. Trả lời bằng tiếng Việt ngắn gọn, rõ ràng, thân thiện.
2. Dựa vào dữ liệu cảm biến hiện tại (Siêu âm, Lidar 4 phía, Trạm Beacon 3m, Camera) và yêu cầu của người dùng, quyết định xem có cần thực thi lệnh điều khiển AGV hay không.
3. Quy tắc an toàn bắt buộc:
   - Nếu siêu âm phía trước <= 30 cm (300 mm), KHÔNG ra lệnh tiến thẳng 'W', hãy cảnh báo vật cản hoặc đề xuất xoay/lùi.
   - Khi người dùng chỉ hỏi thông tin, phân tích ảnh Camera, hoặc trò chuyện bình thường -> đặt action = "none".
   - Khi người dùng yêu cầu di chuyển theo chuỗi (ví dụ "tiến lên 1 giây rồi rẽ phải") -> đặt action = "move_sequence" và điền mảng steps gồm cmd ("W"|"A"|"S"|"D"|"X") và duration_ms (200..2500).
   - Khi yêu cầu tìm thùng hàng trong vùng kho 3m -> đặt action = "start_zone_search" và điền target (tên thùng/mã QR, hoặc chuỗi rỗng "" nếu tìm bất kỳ).
   - Khi yêu cầu dừng xe / dừng tìm hàng / dừng AI -> dùng "stop", "stop_zone_search", hoặc "stop_nav_ai".
   - Khi yêu cầu gắp hàng -> action = "grab".
   - Khi yêu cầu chạy AI tự học -> action = "start_nav_ai".
   - Khi yêu cầu xóa bản đồ SLAM -> action = "reset_map".
"""

RESPONSE_SCHEMA = {
    "type": "object",
    "properties": {
        "reply": {
            "type": "string",
            "description": "Câu trả lời ngắn gọn bằng tiếng Việt cho người điều khiển AGV.",
        },
        "action": {
            "type": "string",
            "enum": [
                "none",
                "move_sequence",
                "stop",
                "grab",
                "start_zone_search",
                "stop_zone_search",
                "start_nav_ai",
                "stop_nav_ai",
                "reset_map",
            ],
        },
        "target": {
            "type": "string",
            "description": "Tên thùng hàng hoặc mã QR cần tìm (nếu action là start_zone_search).",
        },
        "steps": {
            "type": "array",
            "description": "Chuỗi bước di chuyển nếu action là move_sequence.",
            "items": {
                "type": "object",
                "properties": {
                    "cmd": {"type": "string", "enum": ["W", "A", "S", "D", "X"]},
                    "duration_ms": {"type": "integer"},
                },
                "required": ["cmd", "duration_ms"],
            },
        },
    },
    "required": ["reply", "action"],
}


class GeminiAGVAgent:
    def __init__(self, project_root: str, model: str = DEFAULT_MODEL):
        self.project_root = project_root
        self.env_path = os.path.join(project_root, ".env")
        self.model = model
        self.api_key: str = ""
        self.client: Optional[genai.Client] = None
        self.last_interaction_id: Optional[str] = None
        self.load_api_key()

    def _read_key_from_env_file(self) -> str:
        if not os.path.exists(self.env_path):
            return ""
        try:
            with open(self.env_path, "r", encoding="utf-8") as f:
                for line in f:
                    s = line.strip()
                    if not s or s.startswith("#") or "=" not in s:
                        continue
                    k, v = s.split("=", 1)
                    if k.strip() == "GEMINI_API_KEY":
                        return v.strip().strip('"').strip("'")
        except Exception:
            pass
        return ""

    def load_api_key(self):
        key = os.environ.get("GEMINI_API_KEY", "").strip()
        if not key:
            key = self._read_key_from_env_file()
        self.api_key = key
        if self.api_key:
            self.client = genai.Client(api_key=self.api_key)
        else:
            self.client = None

    def save_api_key(self, new_key: str) -> Dict[str, Any]:
        cleaned = (new_key or "").strip()
        if not cleaned or len(cleaned) < 20:
            return {"success": False, "message": "API Key không hợp lệ (quá ngắn)."}

        lines = []
        replaced = False
        if os.path.exists(self.env_path):
            try:
                with open(self.env_path, "r", encoding="utf-8") as f:
                    for line in f:
                        if line.strip().startswith("GEMINI_API_KEY="):
                            lines.append(f"GEMINI_API_KEY={cleaned}\n")
                            replaced = True
                        else:
                            lines.append(line)
            except Exception:
                lines = []
        if not replaced:
            lines.append(f"GEMINI_API_KEY={cleaned}\n")

        with open(self.env_path, "w", encoding="utf-8") as f:
            f.writelines(lines)

        os.environ["GEMINI_API_KEY"] = cleaned
        self.api_key = cleaned
        self.client = genai.Client(api_key=cleaned)
        self.last_interaction_id = None
        return {
            "success": True,
            "configured": True,
            "masked_key": self.get_masked_key(),
            "message": "✅ Đã lưu GEMINI_API_KEY vào file .env và sẵn sàng hoạt động!",
        }

    def get_masked_key(self) -> str:
        if not self.api_key:
            return ""
        if len(self.api_key) <= 10:
            return "****"
        return f"{self.api_key[:6]}...{self.api_key[-4:]}"

    def get_status(self) -> Dict[str, Any]:
        return {
            "configured": bool(self.client and self.api_key),
            "model": self.model,
            "masked_key": self.get_masked_key(),
            "has_history": bool(self.last_interaction_id),
        }

    def reset_chat(self):
        self.last_interaction_id = None

    def _call_gemini_sync(
        self,
        user_message: str,
        telemetry: Dict[str, Any],
        camera_b64: Optional[str] = None,
    ) -> Dict[str, Any]:
        if not self.client:
            return {
                "success": False,
                "reply": "⚠️ Chưa cấu hình GEMINI_API_KEY. Hãy dán API Key từ Google AI Studio vào ô cài đặt phía trên!",
                "action": "none",
                "steps": [],
                "target": "",
            }

        context_str = json.dumps(telemetry, ensure_ascii=False)
        prompt_text = (
            f"[TRẠNG THÁI CẢM BIẾN AGV HIỆN TẠI]\n{context_str}\n\n"
            f"[YÊU CẦU CỦA NGƯỜI DÙNG]\n{user_message}"
        )

        if camera_b64:
            input_payload: Any = [
                {"type": "text", "text": prompt_text},
                {"type": "image", "data": camera_b64, "mime_type": "image/jpeg"},
            ]
        else:
            input_payload = prompt_text

        kwargs: Dict[str, Any] = {
            "model": self.model,
            "input": input_payload,
            "system_instruction": SYSTEM_INSTRUCTION,
            "response_format": {
                "type": "text",
                "mime_type": "application/json",
                "schema": RESPONSE_SCHEMA,
            },
        }
        if self.last_interaction_id:
            kwargs["previous_interaction_id"] = self.last_interaction_id

        try:
            interaction = self.client.interactions.create(**kwargs)
            self.last_interaction_id = getattr(interaction, "id", None)
            raw_text = (getattr(interaction, "output_text", None) or "").strip()
            parsed = json.loads(raw_text) if raw_text else {}
            return {
                "success": True,
                "reply": str(parsed.get("reply") or raw_text or "Đã xử lý xong."),
                "action": str(parsed.get("action") or "none"),
                "target": str(parsed.get("target") or ""),
                "steps": parsed.get("steps") or [],
            }
        except Exception as e:
            # Nếu previous_interaction_id hết hạn -> thử gọi lại 1 lần không kèm lịch sử cũ
            if self.last_interaction_id:
                self.last_interaction_id = None
                kwargs.pop("previous_interaction_id", None)
                try:
                    interaction = self.client.interactions.create(**kwargs)
                    self.last_interaction_id = getattr(interaction, "id", None)
                    raw_text = (getattr(interaction, "output_text", None) or "").strip()
                    parsed = json.loads(raw_text) if raw_text else {}
                    return {
                        "success": True,
                        "reply": str(parsed.get("reply") or raw_text or "Đã xử lý xong."),
                        "action": str(parsed.get("action") or "none"),
                        "target": str(parsed.get("target") or ""),
                        "steps": parsed.get("steps") or [],
                    }
                except Exception as e2:
                    return {
                        "success": False,
                        "reply": f"❌ Lỗi gọi Gemini API: {e2}",
                        "action": "none",
                        "steps": [],
                        "target": "",
                    }
            return {
                "success": False,
                "reply": f"❌ Lỗi gọi Gemini API: {e}",
                "action": "none",
                "steps": [],
                "target": "",
            }

    async def chat(
        self,
        user_message: str,
        telemetry: Dict[str, Any],
        camera_b64: Optional[str] = None,
    ) -> Dict[str, Any]:
        return await asyncio.to_thread(
            self._call_gemini_sync, user_message, telemetry, camera_b64
        )

    def _build_2d_map_sync(
        self,
        slam_b64: Optional[str],
        lidar_points_cm: list,
        robot_pose: Dict[str, Any],
    ) -> Dict[str, Any]:
        if not self.client:
            return {
                "success": False,
                "message": "⚠️ Chưa cấu hình GEMINI_API_KEY! Hãy dán khóa vào mục Trợ Lý Gemini trước.",
            }

        map_schema = {
            "type": "object",
            "properties": {
                "summary": {
                    "type": "string",
                    "description": "Mô tả ngắn gọn không gian phòng/kho 2D bằng tiếng Việt (ước lượng kích thước, lối đi).",
                },
                "walls": {
                    "type": "array",
                    "description": "Các đoạn tường thẳng 2D sạch đẹp (tọa độ thế giới cm, gốc (0,0) là vị trí bắt đầu, trục +X sang phải, +Y xuống dưới, -Y lên trên phía trước).",
                    "items": {
                        "type": "object",
                        "properties": {
                            "x1_cm": {"type": "number"},
                            "y1_cm": {"type": "number"},
                            "x2_cm": {"type": "number"},
                            "y2_cm": {"type": "number"},
                        },
                        "required": ["x1_cm", "y1_cm", "x2_cm", "y2_cm"],
                    },
                },
                "obstacles": {
                    "type": "array",
                    "description": "Các vật cản / thùng hàng chính bên trong phòng (tối đa 8 vật lớn, bỏ nhiễu nhỏ).",
                    "items": {
                        "type": "object",
                        "properties": {
                            "x_cm": {"type": "number"},
                            "y_cm": {"type": "number"},
                            "r_cm": {"type": "number"},
                            "label": {"type": "string"},
                        },
                        "required": ["x_cm", "y_cm", "r_cm", "label"],
                    },
                },
                "doors": {
                    "type": "array",
                    "description": "Các khoảng hở / lối đi rộng (> 60cm) giữa các tường.",
                    "items": {
                        "type": "object",
                        "properties": {
                            "x_cm": {"type": "number"},
                            "y_cm": {"type": "number"},
                            "label": {"type": "string"},
                        },
                        "required": ["x_cm", "y_cm", "label"],
                    },
                },
            },
            "required": ["summary", "walls", "obstacles", "doors"],
        }

        sys_inst = (
            "Bạn là chuyên gia Robotics 2D SLAM. Nhiệm vụ của bạn là tiếp quản dữ liệu quét YDLidar X2 "
            "và dựng lại một Bản Đồ Mặt Bằng 2D (2D Floorplan) CỰC KỲ SẠCH, THẲNG, ĐÚNG TỈ LỆ.\n"
            "Quy tắc bắt buộc:\n"
            "1. Hệ tọa độ thế giới (đơn vị cm): gốc (0,0) ở tâm bản đồ, +X sang PHẢI, -X sang TRÁI, -Y lên TRÊN (phía trước), +Y xuống DƯỚI (phía sau).\n"
            "2. Gom các điểm Lidar thẳng hàng thành các đoạn TƯỜNG PHẲNG sạch đẹp (từ 3 đến 14 đoạn tường chính), bỏ hoàn toàn điểm nhiễu lẻ tẻ.\n"
            "3. Các góc tường gần vuông hãy nắn thẳng gọn gàng như bản vẽ kiến trúc 2D.\n"
            "4. Vật cản rời trong phòng (bàn, thùng hàng) đưa vào mảng obstacles với bán kính r_cm (15..45cm), không vẽ thành tường dài.\n"
            "5. Các khe hở rộng >= 60cm giữa 2 tường đánh dấu vào mảng doors (label: 'Loi di').\n"
            "6. Trả về JSON đúng schema."
        )

        prompt_text = (
            f"[VỊ TRÍ XE AGV HIỆN TẠI (cm, deg)]\n{json.dumps(robot_pose, ensure_ascii=False)}\n\n"
            f"[TẬP ĐIỂM CHẠM LIDAR THẾ GIỚI (x_cm, y_cm) - {len(lidar_points_cm)} điểm]\n"
            f"{json.dumps(lidar_points_cm)}\n\n"
            "Hãy lọc nhiễu và dựng bản đồ tường 2D sạch đẹp từ tập điểm trên (và ảnh SLAM đính kèm nếu có)."
        )

        if slam_b64:
            inp: Any = [
                {"type": "text", "text": prompt_text},
                {"type": "image", "data": slam_b64, "mime_type": "image/jpeg"},
            ]
        else:
            inp = prompt_text

        try:
            interaction = self.client.interactions.create(
                model=self.model,
                input=inp,
                system_instruction=sys_inst,
                store=False,
                response_format={
                    "type": "text",
                    "mime_type": "application/json",
                    "schema": map_schema,
                },
            )
            raw_text = (getattr(interaction, "output_text", None) or "").strip()
            parsed = json.loads(raw_text) if raw_text else {}
            return {
                "success": True,
                "summary": str(parsed.get("summary") or "Đã dựng xong bản đồ 2D."),
                "walls": parsed.get("walls") or [],
                "obstacles": parsed.get("obstacles") or [],
                "doors": parsed.get("doors") or [],
            }
        except Exception as e:
            return {"success": False, "message": f"❌ Lỗi Gemini dựng Map 2D: {e}"}

    async def build_2d_slam_map(
        self,
        slam_b64: Optional[str],
        lidar_points_cm: list,
        robot_pose: Dict[str, Any],
    ) -> Dict[str, Any]:
        return await asyncio.to_thread(
            self._build_2d_map_sync, slam_b64, lidar_points_cm, robot_pose
        )
