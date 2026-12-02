"""
Module Imitation Learning (Behavioral Cloning) cho Xe Tự Hành AGV.
Học từ dữ liệu người lái mẫu (State 45 chiều -> Hành động W/A/D/S/X)
kèm tăng cường dữ liệu đối xứng (Horizontal Mirror) và lớp Safety Shield.
"""

import csv
import os
import threading
import time
from typing import Dict, Optional, Tuple

import numpy as np
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, TensorDataset

ACTIONS = ["W", "A", "D", "S", "X"]
ACTION_TO_IDX = {a: i for i, a in enumerate(ACTIONS)}
STATE_DIM = 45


def mirror_state_and_action(state: np.ndarray, action_idx: int) -> Tuple[np.ndarray, int]:
    """Lật đối xứng ngang vector trạng thái 45 chiều và nhãn hành động (A <-> D)."""
    mirrored = state.copy()
    for i in range(36):
        mirrored[i] = state[(36 - i) % 36]
    # Hoán đổi one-hot prev_A (index 42) và prev_D (index 43)
    mirrored[42], mirrored[43] = state[43], state[42]

    new_idx = action_idx
    if action_idx == ACTION_TO_IDX["A"]:
        new_idx = ACTION_TO_IDX["D"]
    elif action_idx == ACTION_TO_IDX["D"]:
        new_idx = ACTION_TO_IDX["A"]
    return mirrored, new_idx


class NavPolicyNet(nn.Module):
    """Mạng MLP nhẹ suy luận hành động điều hướng AGV từ vector 45 chiều."""

    def __init__(self, input_dim: int = STATE_DIM, num_actions: int = len(ACTIONS)):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(input_dim, 128),
            nn.LayerNorm(128),
            nn.ReLU(),
            nn.Dropout(0.15),
            nn.Linear(128, 64),
            nn.LayerNorm(64),
            nn.ReLU(),
            nn.Dropout(0.10),
            nn.Linear(64, num_actions),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.net(x)


class NavImitationAI:
    """Quản lý ghi dữ liệu lái mẫu, huấn luyện PyTorch BC và suy luận lái tự động."""

    def __init__(
        self,
        slam_mapper,
        project_root: str,
        dataset_path: Optional[str] = None,
        model_path: Optional[str] = None,
    ):
        self.slam_mapper = slam_mapper
        self.project_root = project_root
        self.dataset_path = dataset_path or os.path.join(
            project_root, "data", "nav_imitation_dataset.csv"
        )
        self.model_path = model_path or os.path.join(
            project_root, "models", "nav_policy.pt"
        )
        os.makedirs(os.path.dirname(self.dataset_path), exist_ok=True)
        os.makedirs(os.path.dirname(self.model_path), exist_ok=True)

        self._lock = threading.Lock()

        # Trạng thái ghi dữ liệu lái mẫu
        self.recording = False
        self.last_manual_cmd = "X"
        self.last_manual_time = 0.0
        self.prev_beacon_dist_cm: Optional[float] = None
        self.prev_recorded_cmd = "X"
        self.last_record_time = 0.0
        self.total_samples = 0
        self.action_counts: Dict[str, int] = {a: 0 for a in ACTIONS}

        # Trạng thái Autopilot
        self.autopilot_active = False
        self.prev_auto_cmd = "X"
        self.prev_auto_beacon_dist: Optional[float] = None
        self.last_pred_cmd = "X"
        self.last_pred_conf = 0.0
        self.last_shield_triggered = False

        # Trạng thái huấn luyện
        self.training_in_progress = False
        self.train_epoch = 0
        self.train_total_epochs = 60
        self.train_loss = 0.0
        self.val_acc = 0.0
        self.status_message = "Sẵn sàng ghi dữ liệu lái mẫu"

        self.model: Optional[NavPolicyNet] = None
        self._count_dataset()
        self.load_model()

    def _count_dataset(self):
        counts = {a: 0 for a in ACTIONS}
        total = 0
        if os.path.exists(self.dataset_path):
            try:
                with open(self.dataset_path, "r", encoding="utf-8") as f:
                    reader = csv.reader(f)
                    header = next(reader, None)
                    for row in reader:
                        if len(row) == 2 + STATE_DIM:
                            act = row[1].strip().upper()
                            if act in counts:
                                counts[act] += 1
                                total += 1
            except Exception as e:
                print(f"[!] Lỗi đọc dataset điều hướng: {e}")
        with self._lock:
            self.action_counts = counts
            self.total_samples = total

    def load_model(self) -> bool:
        if not os.path.exists(self.model_path):
            with self._lock:
                self.model = None
            return False
        try:
            ckpt = torch.load(self.model_path, map_location="cpu", weights_only=False)
            net = NavPolicyNet(
                input_dim=int(ckpt.get("input_dim", STATE_DIM)),
                num_actions=len(ckpt.get("actions", ACTIONS)),
            )
            net.load_state_dict(ckpt["state_dict"])
            net.eval()
            with self._lock:
                self.model = net
                self.val_acc = float(ckpt.get("val_acc", self.val_acc))
            print(f"[*] [NAV-AI] Đã nạp model từ {self.model_path} (val_acc={self.val_acc:.2%})")
            return True
        except Exception as e:
            print(f"[!] [NAV-AI] Lỗi nạp model: {e}")
            with self._lock:
                self.model = None
            return False

    def toggle_recording(self) -> dict:
        with self._lock:
            self.recording = not self.recording
            if self.recording:
                self.prev_beacon_dist_cm = None
                self.prev_recorded_cmd = "X"
                self.status_message = "🔴 Đang ghi dữ liệu lái mẫu (Hãy lái xe bằng W/A/D/S/X)..."
            else:
                self.status_message = f"⏹ Đã dừng ghi mẫu (Tổng kho: {self.total_samples} mẫu)"
        return self.get_status()

    def record_sample(self, cmd: str, min_interval_s: float = 0.0) -> bool:
        norm_cmd = (cmd or "").strip().upper()
        if norm_cmd not in ACTION_TO_IDX:
            return False

        now = time.time()
        with self._lock:
            if not self.recording:
                return False
            if min_interval_s > 0.0 and (now - self.last_record_time) < min_interval_s:
                return False

            state = self.slam_mapper.get_ai_state_vector(
                self.prev_recorded_cmd, self.prev_beacon_dist_cm
            )
            need_header = (
                not os.path.exists(self.dataset_path)
                or os.path.getsize(self.dataset_path) == 0
            )
            try:
                with open(self.dataset_path, "a", newline="", encoding="utf-8") as f:
                    writer = csv.writer(f)
                    if need_header:
                        header = ["timestamp", "action"] + [f"f{i}" for i in range(STATE_DIM)]
                        writer.writerow(header)
                    row = [f"{now:.3f}", norm_cmd] + [f"{float(v):.5f}" for v in state]
                    writer.writerow(row)
            except Exception as e:
                print(f"[!] [NAV-AI] Lỗi ghi CSV mẫu lái: {e}")
                return False

            self.last_record_time = now
            self.prev_recorded_cmd = norm_cmd
            b_stat = self.slam_mapper.get_beacon_status()
            if b_stat["online"] and b_stat["dist_cm"] > 0:
                self.prev_beacon_dist_cm = float(b_stat["dist_cm"])
            self.total_samples += 1
            self.action_counts[norm_cmd] += 1
            return True

    def record_manual_command(self, cmd: str):
        norm_cmd = (cmd or "").strip().upper()
        self.last_manual_cmd = norm_cmd
        self.last_manual_time = time.time()
        if self.recording and norm_cmd in ACTION_TO_IDX:
            self.record_sample(norm_cmd, min_interval_s=0.0)

    def tick_periodic_recording(self):
        if not self.recording:
            return
        if self.last_manual_cmd in ("W", "A", "D", "S") and (
            time.time() - self.last_manual_time
        ) <= 0.55:
            self.record_sample(self.last_manual_cmd, min_interval_s=0.15)

    def clear_dataset(self) -> dict:
        with self._lock:
            if os.path.exists(self.dataset_path):
                try:
                    os.remove(self.dataset_path)
                except Exception as e:
                    return {"success": False, "message": f"Không thể xóa dataset: {e}"}
            self.total_samples = 0
            self.action_counts = {a: 0 for a in ACTIONS}
            self.status_message = "🗑️ Đã xóa sạch dataset lái mẫu."
        return {"success": True, "message": self.status_message, **self.get_status()}

    def _load_dataset_arrays(self) -> Tuple[np.ndarray, np.ndarray]:
        states = []
        labels = []
        if not os.path.exists(self.dataset_path):
            return np.empty((0, STATE_DIM), dtype=np.float32), np.empty((0,), dtype=np.int64)

        with open(self.dataset_path, "r", encoding="utf-8") as f:
            reader = csv.reader(f)
            next(reader, None)
            for row in reader:
                if len(row) != 2 + STATE_DIM:
                    continue
                act = row[1].strip().upper()
                if act not in ACTION_TO_IDX:
                    continue
                try:
                    vec = [float(v) for v in row[2:]]
                except ValueError:
                    continue
                if len(vec) == STATE_DIM and np.all(np.isfinite(vec)):
                    states.append(vec)
                    labels.append(ACTION_TO_IDX[act])

        if not states:
            return np.empty((0, STATE_DIM), dtype=np.float32), np.empty((0,), dtype=np.int64)
        return np.array(states, dtype=np.float32), np.array(labels, dtype=np.int64)

    def train_model(self, epochs: int = 60, lr: float = 1e-3, batch_size: int = 32) -> dict:
        X, y = self._load_dataset_arrays()
        n = len(y)
        if n < 25:
            msg = f"Cần ít nhất 25 mẫu dữ liệu lái mẫu (hiện có {n} mẫu)."
            with self._lock:
                self.training_in_progress = False
                self.status_message = msg
            return {"success": False, "message": msg, "total_samples": n}

        with self._lock:
            self.training_in_progress = True
            self.train_epoch = 0
            self.train_total_epochs = epochs
            self.train_loss = 0.0
            self.status_message = f"🧠 Đang huấn luyện AI từ {n} mẫu ({epochs} epochs)..."

        try:
            rng = np.random.default_rng(42)
            perm = rng.permutation(n)
            val_size = max(5, int(round(0.2 * n)))
            val_size = min(val_size, n - 5)

            val_idx = perm[:val_size]
            train_idx = perm[val_size:]

            X_train_raw, y_train_raw = X[train_idx], y[train_idx]
            X_val, y_val = X[val_idx], y[val_idx]

            # Tăng cường đối xứng ngang cho tập train
            aug_states = []
            aug_labels = []
            for s, lbl in zip(X_train_raw, y_train_raw):
                aug_states.append(s)
                aug_labels.append(int(lbl))
                ms, ml = mirror_state_and_action(s, int(lbl))
                aug_states.append(ms)
                aug_labels.append(ml)

            X_train = np.array(aug_states, dtype=np.float32)
            y_train = np.array(aug_labels, dtype=np.int64)

            # Trọng số lớp cân bằng cho các lệnh ít xuất hiện
            counts = np.bincount(y_train, minlength=len(ACTIONS)).astype(np.float32)
            weights = np.ones(len(ACTIONS), dtype=np.float32)
            present = counts > 0
            num_present = int(np.sum(present))
            if num_present > 0:
                total_tr = float(len(y_train))
                weights[present] = total_tr / (num_present * counts[present])
                weights = np.clip(weights, 0.5, 6.0)

            torch.manual_seed(42)
            net = NavPolicyNet(STATE_DIM, len(ACTIONS))
            criterion = nn.CrossEntropyLoss(weight=torch.tensor(weights, dtype=torch.float32))
            optimizer = torch.optim.AdamW(net.parameters(), lr=lr, weight_decay=1e-4)

            train_ds = TensorDataset(torch.from_numpy(X_train), torch.from_numpy(y_train))
            train_loader = DataLoader(
                train_ds, batch_size=min(batch_size, len(train_ds)), shuffle=True
            )

            X_val_t = torch.from_numpy(X_val)
            y_val_t = torch.from_numpy(y_val)

            best_val_acc = -1.0
            best_state_dict = None

            for ep in range(1, epochs + 1):
                net.train()
                ep_loss = 0.0
                steps = 0
                for bx, by in train_loader:
                    optimizer.zero_grad()
                    logits = net(bx)
                    loss = criterion(logits, by)
                    loss.backward()
                    optimizer.step()
                    ep_loss += float(loss.item())
                    steps += 1
                avg_loss = ep_loss / max(1, steps)

                net.eval()
                with torch.no_grad():
                    val_logits = net(X_val_t)
                    preds = torch.argmax(val_logits, dim=1)
                    v_acc = float((preds == y_val_t).float().mean().item())

                if v_acc >= best_val_acc:
                    best_val_acc = v_acc
                    best_state_dict = {k: v.cpu().clone() for k, v in net.state_dict().items()}

                with self._lock:
                    self.train_epoch = ep
                    self.train_loss = round(avg_loss, 4)
                    self.val_acc = round(best_val_acc, 4)

            if best_state_dict is not None:
                net.load_state_dict(best_state_dict)
            net.eval()

            ckpt = {
                "state_dict": net.state_dict(),
                "input_dim": STATE_DIM,
                "actions": ACTIONS,
                "val_acc": float(best_val_acc),
                "num_samples": n,
                "trained_at": time.time(),
            }
            torch.save(ckpt, self.model_path)

            with self._lock:
                self.model = net
                self.training_in_progress = False
                self.val_acc = round(float(best_val_acc), 4)
                self.status_message = (
                    f"✅ Đã train xong ({n} mẫu) | Độ chính xác Val: {best_val_acc * 100:.1f}%"
                )

            return {
                "success": True,
                "message": self.status_message,
                "num_samples": n,
                "val_acc": float(best_val_acc),
                "model_path": self.model_path,
                "action_counts": dict(self.action_counts),
            }
        except Exception as e:
            msg = f"❌ Lỗi khi huấn luyện AI: {e}"
            with self._lock:
                self.training_in_progress = False
                self.status_message = msg
            return {"success": False, "message": msg}

    def start_training_async(self, epochs: int = 60) -> dict:
        with self._lock:
            if self.training_in_progress:
                return {"success": False, "message": "Đang huấn luyện AI, vui lòng chờ..."}
            if self.total_samples < 25:
                msg = f"Cần ít nhất 25 mẫu dữ liệu lái mẫu (hiện có {self.total_samples} mẫu)."
                self.status_message = msg
                return {"success": False, "message": msg}

        t = threading.Thread(
            target=self.train_model, kwargs={"epochs": epochs}, daemon=True
        )
        t.start()
        return {"success": True, "message": f"🚀 Bắt đầu train AI ({epochs} epochs)..."}

    def start_autopilot(self) -> dict:
        with self._lock:
            if self.model is None:
                self.autopilot_active = False
                self.status_message = "⚠️ Chưa có model AI! Hãy ghi >= 25 mẫu và bấm Train AI trước."
                return {"success": False, "message": self.status_message}
            self.recording = False
            self.autopilot_active = True
            self.prev_auto_cmd = "X"
            self.prev_auto_beacon_dist = None
            self.last_shield_triggered = False
            self.status_message = "🤖 AI Tự Học đang điều khiển xe (Bấm W/A/S/D để can thiệp)..."
        return {"success": True, "message": self.status_message}

    def stop_autopilot(self) -> dict:
        with self._lock:
            self.autopilot_active = False
            self.last_shield_triggered = False
            self.status_message = "⏹ Đã tắt chế độ AI Tự Học."
        return {"success": True, "message": self.status_message}

    def predict_next_command(self) -> Tuple[str, float, str]:
        with self._lock:
            net = self.model
            prev_cmd = self.prev_auto_cmd
            prev_bdist = self.prev_auto_beacon_dist

        if net is None:
            msg = "Chưa có model AI (hãy ghi mẫu và Train trước)"
            with self._lock:
                self.last_pred_cmd = "X"
                self.last_pred_conf = 0.0
                self.status_message = msg
            return "X", 0.0, msg

        state = self.slam_mapper.get_ai_state_vector(prev_cmd, prev_bdist)
        with torch.no_grad():
            logits = net(torch.from_numpy(state).unsqueeze(0))
            probs = torch.softmax(logits, dim=1).squeeze(0)
            pred_idx = int(torch.argmax(probs).item())
            conf = float(probs[pred_idx].item())

        cmd = ACTIONS[pred_idx]
        shield_on = False
        clearances = self.slam_mapper.get_sector_clearances()
        front_mm = clearances["front_mm"]

        if cmd == "W" and front_mm <= 320.0:
            shield_on = True
            if front_mm <= 240.0 and clearances["rear_mm"] > 350.0:
                cmd = "S"
                reason = f"🛡️ Safety Shield ({front_mm/10:.0f}cm) -> Lùi 'S' (AI gốc: W {conf*100:.0f}%)"
            else:
                cmd = "A" if clearances["left_mm"] >= clearances["right_mm"] else "D"
                side = "TRÁI" if cmd == "A" else "PHẢI"
                reason = f"🛡️ Safety Shield ({front_mm/10:.0f}cm) -> Rẽ {side} '{cmd}' (AI gốc: W {conf*100:.0f}%)"
        else:
            reason = f"🤖 AI chọn '{cmd}' (Độ tin cậy: {conf*100:.0f}% | Trước: {front_mm/10:.0f}cm)"

        b_stat = self.slam_mapper.get_beacon_status()
        with self._lock:
            self.prev_auto_cmd = cmd
            if b_stat["online"] and b_stat["dist_cm"] > 0:
                self.prev_auto_beacon_dist = float(b_stat["dist_cm"])
            self.last_pred_cmd = cmd
            self.last_pred_conf = round(conf, 4)
            self.last_shield_triggered = shield_on
            self.status_message = reason

        return cmd, conf, reason

    def get_status(self) -> dict:
        with self._lock:
            return {
                "recording": self.recording,
                "autopilot_active": self.autopilot_active,
                "model_loaded": self.model is not None,
                "total_samples": self.total_samples,
                "action_counts": dict(self.action_counts),
                "training_in_progress": self.training_in_progress,
                "train_epoch": self.train_epoch,
                "train_total_epochs": self.train_total_epochs,
                "train_loss": self.train_loss,
                "val_acc": self.val_acc,
                "last_pred_cmd": self.last_pred_cmd,
                "last_pred_conf": self.last_pred_conf,
                "shield_triggered": self.last_shield_triggered,
                "status_message": self.status_message,
            }
