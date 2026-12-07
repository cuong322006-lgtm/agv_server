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
        self.current_session_id: str = ""
        self.sessions: list = []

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
        self.train_total_epochs = 100
        self.train_loss = 0.0
        self.val_acc = 0.0
        self.val_macro_f1 = 0.0
        self.per_class_acc: Dict[str, Optional[float]] = {a: None for a in ACTIONS}
        self.split_mode: str = ""
        self.best_epoch: int = 0
        self.data_warning: str = ""
        self._prev_auto_probs: Optional[np.ndarray] = None
        self.status_message = "Sẵn sàng ghi dữ liệu lái mẫu"

        self.model: Optional[NavPolicyNet] = None
        self._count_dataset()
        self.load_model()

    def _read_rows_with_sessions(self):
        counts = {a: 0 for a in ACTIONS}
        valid_rows = []
        session_map = {}
        session_order = []
        legacy_idx = 0
        prev_legacy_ts = None

        if os.path.exists(self.dataset_path):
            try:
                with open(self.dataset_path, "r", encoding="utf-8") as f:
                    reader = csv.reader(f)
                    next(reader, None)
                    for row in reader:
                        if len(row) < 2 + STATE_DIM:
                            continue
                        ts_str = row[0].strip()
                        act = row[1].strip().upper()
                        if act not in counts:
                            continue
                        feat_strs = row[2 : 2 + STATE_DIM]
                        try:
                            ts_val = float(ts_str)
                            vec = [float(v) for v in feat_strs]
                        except ValueError:
                            continue
                        if len(vec) != STATE_DIM or not np.all(np.isfinite(vec)):
                            continue

                        if len(row) >= 3 + STATE_DIM and row[2 + STATE_DIM].strip():
                            sid = row[2 + STATE_DIM].strip()
                        else:
                            if prev_legacy_ts is None or (ts_val - prev_legacy_ts) > 15.0:
                                legacy_idx += 1
                            prev_legacy_ts = ts_val
                            sid = f"legacy_{legacy_idx}"

                        valid_rows.append((ts_str, act, feat_strs, sid))
                        counts[act] += 1
                        if sid not in session_map:
                            session_map[sid] = {
                                "id": sid,
                                "label": time.strftime("%d/%m %H:%M:%S", time.localtime(ts_val)),
                                "count": 0,
                                "counts": {a: 0 for a in ACTIONS},
                                "started_at": ts_val,
                            }
                            session_order.append(sid)
                        session_map[sid]["count"] += 1
                        session_map[sid]["counts"][act] += 1
            except Exception as e:
                print(f"[!] Lỗi đọc dataset điều hướng: {e}")

        sessions_list = [session_map[s] for s in reversed(session_order)]
        return valid_rows, counts, sessions_list

    def _refresh_dataset_locked(self):
        valid_rows, counts, sessions_list = self._read_rows_with_sessions()
        self.action_counts = counts
        self.total_samples = len(valid_rows)
        self.sessions = sessions_list
        self.data_warning = self._build_data_warning(counts)

    def _count_dataset(self):
        with self._lock:
            self._refresh_dataset_locked()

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
                self.val_macro_f1 = float(ckpt.get("val_macro_f1", 0.0))
                pca = ckpt.get("per_class_acc")
                if isinstance(pca, dict):
                    self.per_class_acc = {a: pca.get(a) for a in ACTIONS}
                else:
                    self.per_class_acc = {a: None for a in ACTIONS}
                self.split_mode = str(ckpt.get("split_mode", ""))
                self.best_epoch = int(ckpt.get("best_epoch", 0))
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
                existing_ids = {s["id"] for s in self.sessions}
                sid = time.strftime("%Y%m%d_%H%M%S")
                if sid in existing_ids:
                    sid = f"{sid}_{int(time.time() * 100) % 1000}"
                self.current_session_id = sid
                self.prev_beacon_dist_cm = None
                self.prev_recorded_cmd = "X"
                self.status_message = "🔴 Đang ghi dữ liệu lái mẫu (Hãy lái xe bằng W/A/D/S/X)..."
            else:
                self.current_session_id = ""
                self._refresh_dataset_locked()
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
            if not self.current_session_id:
                self.current_session_id = time.strftime("%Y%m%d_%H%M%S")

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
                        header = (
                            ["timestamp", "action"]
                            + [f"f{i}" for i in range(STATE_DIM)]
                            + ["session_id"]
                        )
                        writer.writerow(header)
                    row = (
                        [f"{now:.3f}", norm_cmd]
                        + [f"{float(v):.5f}" for v in state]
                        + [self.current_session_id]
                    )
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
            min_interval = 0.14 if norm_cmd == self.prev_recorded_cmd else 0.0
            self.record_sample(norm_cmd, min_interval_s=min_interval)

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
            self.sessions = []
            self.current_session_id = ""
            self.data_warning = ""
            self.status_message = "🗑️ Đã xóa sạch dataset lái mẫu."
        return {"success": True, "message": self.status_message, **self.get_status()}

    def delete_session(self, session_id: str) -> dict:
        sid = (session_id or "").strip()
        if not sid:
            return {"success": False, "message": "Thiếu mã phiên cần xóa.", **self.get_status()}
        with self._lock:
            if self.training_in_progress:
                return {"success": False, "message": "Đang huấn luyện AI, không thể xóa mẫu lúc này!", **self.get_status()}
            if self.recording and sid == self.current_session_id:
                return {"success": False, "message": "Hãy dừng ghi mẫu trước khi xóa phiên đang ghi!", **self.get_status()}

            valid_rows, _, _ = self._read_rows_with_sessions()
            kept_rows = [r for r in valid_rows if r[3] != sid]
            removed = len(valid_rows) - len(kept_rows)
            if removed <= 0:
                return {"success": False, "message": "Không tìm thấy phiên mẫu cần xóa.", **self.get_status()}

            try:
                if not kept_rows:
                    if os.path.exists(self.dataset_path):
                        os.remove(self.dataset_path)
                else:
                    with open(self.dataset_path, "w", newline="", encoding="utf-8") as f:
                        writer = csv.writer(f)
                        header = (
                            ["timestamp", "action"]
                            + [f"f{i}" for i in range(STATE_DIM)]
                            + ["session_id"]
                        )
                        writer.writerow(header)
                        for ts_str, act, feat_strs, r_sid in kept_rows:
                            writer.writerow([ts_str, act] + feat_strs + [r_sid])
            except Exception as e:
                return {"success": False, "message": f"Lỗi khi xóa phiên mẫu: {e}", **self.get_status()}

            self._refresh_dataset_locked()
            self.status_message = f"🗑️ Đã xóa {removed} mẫu cũ (Còn lại: {self.total_samples} mẫu)."
            msg = self.status_message

        return {"success": True, "removed": removed, "message": msg, **self.get_status()}

    def _build_data_warning(self, counts_dict: Dict[str, int]) -> str:
        low = [f"{a}({counts_dict.get(a, 0)})" for a in ("A", "D", "S") if counts_dict.get(a, 0) < 15]
        if low:
            return f"⚠️ Ít mẫu: {', '.join(low)} — nên ghi thêm để rẽ/né mượt hơn"
        return ""

    def _load_dataset_with_sessions(self) -> Tuple[np.ndarray, np.ndarray, list]:
        valid_rows, _, _ = self._read_rows_with_sessions()
        states = []
        labels = []
        sids = []
        for _, act, feat_strs, sid in valid_rows:
            if act not in ACTION_TO_IDX:
                continue
            states.append([float(v) for v in feat_strs])
            labels.append(ACTION_TO_IDX[act])
            sids.append(sid)
        if not states:
            return np.empty((0, STATE_DIM), dtype=np.float32), np.empty((0,), dtype=np.int64), []
        return np.array(states, dtype=np.float32), np.array(labels, dtype=np.int64), sids

    def _load_dataset_arrays(self) -> Tuple[np.ndarray, np.ndarray]:
        X, y, _ = self._load_dataset_with_sessions()
        return X, y

    def _split_train_val_leak_free(self, y: np.ndarray, session_ids: list, rng) -> Tuple[np.ndarray, np.ndarray, str]:
        n = len(y)
        sess_groups: Dict[str, list] = {}
        for idx, sid in enumerate(session_ids):
            sess_groups.setdefault(sid, []).append(idx)

        target_val = max(5, int(round(0.2 * n)))
        target_val = min(target_val, n - 5)
        unique_sids = list(sess_groups.keys())

        if len(unique_sids) >= 5:
            perm_sids = [unique_sids[i] for i in rng.permutation(len(unique_sids))]
            val_idx_list = []
            max_val = n - 5
            for sid in perm_sids:
                idxs = sess_groups[sid]
                if len(val_idx_list) + len(idxs) <= max_val:
                    if not val_idx_list or abs((len(val_idx_list) + len(idxs)) - target_val) <= abs(len(val_idx_list) - target_val):
                        val_idx_list.extend(idxs)
                if len(val_idx_list) >= target_val:
                    break
            if len(val_idx_list) >= 1 and (n - len(val_idx_list)) >= 5:
                val_set = set(val_idx_list)
                val_idx = np.array(sorted(val_idx_list), dtype=np.int64)
                train_idx = np.array([i for i in range(n) if i not in val_set], dtype=np.int64)
                return train_idx, val_idx, "session"

        val_idx_list = []
        for sid in unique_sids:
            idxs = sess_groups[sid]
            if len(idxs) >= 2:
                v_cnt = max(1, int(round(0.2 * len(idxs))))
                v_cnt = min(v_cnt, len(idxs) - 1)
                val_idx_list.extend(idxs[-v_cnt:])
        if not val_idx_list or (n - len(val_idx_list)) < 1:
            v_cnt = max(1, min(target_val, n - 1))
            val_idx_list = list(range(n - v_cnt, n))
        val_set = set(val_idx_list)
        val_idx = np.array(sorted(val_idx_list), dtype=np.int64)
        train_idx = np.array([i for i in range(n) if i not in val_set], dtype=np.int64)
        return train_idx, val_idx, "block"

    def _augment_batch(self, bx: torch.Tensor) -> torch.Tensor:
        x = bx.clone()
        x[:, :36] = torch.clamp(x[:, :36] + torch.randn_like(x[:, :36]) * 0.025, 0.0, 1.0)
        x[:, 36] = torch.clamp(x[:, 36] + torch.randn_like(x[:, 36]) * 0.025, 0.0, 1.0)
        drop_mask = torch.rand_like(x[:, :36]) < 0.05
        x[:, :36][drop_mask] = 1.0

        shift_probs = torch.rand(x.size(0), device=x.device)
        for i in range(x.size(0)):
            if shift_probs[i] < 0.20:
                s = 1 if torch.rand(1, device=x.device).item() < 0.5 else -1
                x[i, :36] = torch.roll(x[i, :36], shifts=s, dims=0)

        online_mask = x[:, 37] > 0.5
        if torch.any(online_mask):
            x[online_mask, 38] = torch.clamp(
                x[online_mask, 38] + torch.randn_like(x[online_mask, 38]) * 0.03, 0.0, 1.0
            )
            x[online_mask, 39] = torch.clamp(
                x[online_mask, 39] + torch.randn_like(x[online_mask, 39]) * 0.03, -1.0, 1.0
            )
        x[:, 41:45] = 0.0
        return x

    def _compute_val_metrics(self, preds_np: np.ndarray, y_val_np: np.ndarray) -> Tuple[float, float, Dict[str, Optional[float]]]:
        val_acc = float(np.mean(preds_np == y_val_np)) if len(y_val_np) > 0 else 0.0
        per_class_acc: Dict[str, Optional[float]] = {}
        f1_list = []
        for c_idx, act in enumerate(ACTIONS):
            true_c = y_val_np == c_idx
            pred_c = preds_np == c_idx
            support = int(np.sum(true_c))
            if support > 0:
                tp = int(np.sum(true_c & pred_c))
                fp = int(np.sum((~true_c) & pred_c))
                fn = support - tp
                per_class_acc[act] = round(float(tp) / float(support), 4)
                denom = 2 * tp + fp + fn
                f1_list.append((2.0 * tp / denom) if denom > 0 else 0.0)
            else:
                per_class_acc[act] = None
        macro_f1 = float(np.mean(f1_list)) if f1_list else 0.0
        return val_acc, macro_f1, per_class_acc

    def train_model(self, epochs: int = 100, lr: float = 1.5e-3, batch_size: int = 32) -> dict:
        X, y, sids = self._load_dataset_with_sessions()
        # Loại bỏ mẫu dừng 'X' do nhả phím giữa đường khi chưa vào vùng 2m
        if len(y) > 0:
            keep_mask = (y != ACTION_TO_IDX["X"]) | (X[:, 40] > 0.5)
            if int(np.sum(keep_mask)) >= 25:
                X = X[keep_mask]
                y = y[keep_mask]
                sids = [sid for sid, keep in zip(sids, keep_mask) if keep]
        # Ẩn 4 cột lệnh trước (f41..f44) để AI không học vẹt tự khóa vòng lặp A->A / D->D
        if len(X) > 0:
            X = X.copy()
            X[:, 41:45] = 0.0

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
            train_idx, val_idx, split_mode = self._split_train_val_leak_free(y, sids, rng)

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

            # Trọng số lớp cân bằng (sqrt) tránh khuếch đại quá mức lệnh rẽ
            counts = np.bincount(y_train, minlength=len(ACTIONS)).astype(np.float32)
            weights = np.ones(len(ACTIONS), dtype=np.float32)
            present = counts > 0
            num_present = int(np.sum(present))
            if num_present > 0:
                total_tr = float(len(y_train))
                weights[present] = np.sqrt(total_tr / (num_present * counts[present]))
                weights = np.clip(weights, 0.7, 2.5)

            torch.manual_seed(42)
            net = NavPolicyNet(STATE_DIM, len(ACTIONS))
            criterion = nn.CrossEntropyLoss(
                weight=torch.tensor(weights, dtype=torch.float32), label_smoothing=0.05
            )
            optimizer = torch.optim.AdamW(net.parameters(), lr=lr, weight_decay=2e-4)
            scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(
                optimizer, T_max=max(1, epochs), eta_min=1e-4
            )

            train_ds = TensorDataset(torch.from_numpy(X_train), torch.from_numpy(y_train))
            train_loader = DataLoader(
                train_ds, batch_size=min(batch_size, len(train_ds)), shuffle=True
            )

            X_val_t = torch.from_numpy(X_val)

            best_score = -1.0
            best_val_acc = 0.0
            best_macro_f1 = 0.0
            best_per_class: Dict[str, Optional[float]] = {a: None for a in ACTIONS}
            best_epoch = 0
            no_improve = 0
            best_state_dict = None

            for ep in range(1, epochs + 1):
                net.train()
                ep_loss = 0.0
                steps = 0
                for bx, by in train_loader:
                    bx_aug = self._augment_batch(bx)
                    optimizer.zero_grad()
                    logits = net(bx_aug)
                    loss = criterion(logits, by)
                    loss.backward()
                    torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
                    optimizer.step()
                    ep_loss += float(loss.item())
                    steps += 1
                scheduler.step()
                avg_loss = ep_loss / max(1, steps)

                net.eval()
                with torch.no_grad():
                    val_logits = net(X_val_t)
                    preds = torch.argmax(val_logits, dim=1).cpu().numpy()

                v_acc, v_f1, v_pca = self._compute_val_metrics(preds, y_val)
                score = 0.5 * v_acc + 0.5 * v_f1

                if score > best_score + 1e-4:
                    best_score = score
                    best_val_acc = v_acc
                    best_macro_f1 = v_f1
                    best_per_class = v_pca
                    best_epoch = ep
                    best_state_dict = {k: v.cpu().clone() for k, v in net.state_dict().items()}
                    no_improve = 0
                else:
                    no_improve += 1

                with self._lock:
                    self.train_epoch = ep
                    self.train_loss = round(avg_loss, 4)
                    self.val_acc = round(best_val_acc, 4)
                    self.val_macro_f1 = round(best_macro_f1, 4)
                    self.best_epoch = best_epoch
                    self.split_mode = split_mode

                if ep >= 25 and no_improve >= 25:
                    break

            if best_state_dict is not None:
                net.load_state_dict(best_state_dict)
            net.eval()

            ckpt = {
                "state_dict": net.state_dict(),
                "input_dim": STATE_DIM,
                "actions": ACTIONS,
                "ignore_prev_cmd": True,
                "val_acc": float(best_val_acc),
                "val_macro_f1": float(best_macro_f1),
                "per_class_acc": best_per_class,
                "split_mode": split_mode,
                "best_epoch": int(best_epoch),
                "num_samples": n,
                "trained_at": time.time(),
            }
            torch.save(ckpt, self.model_path)

            with self._lock:
                self.model = net
                self.training_in_progress = False
                self.val_acc = round(float(best_val_acc), 4)
                self.val_macro_f1 = round(float(best_macro_f1), 4)
                self.per_class_acc = best_per_class
                self.split_mode = split_mode
                self.best_epoch = int(best_epoch)
                self.data_warning = self._build_data_warning(self.action_counts)
                self.status_message = (
                    f"✅ Đã train xong ({n} mẫu) | Val Acc: {best_val_acc * 100:.1f}% | "
                    f"Macro-F1: {best_macro_f1 * 100:.1f}% | Best Ep: {best_epoch} ({split_mode})"
                )
                msg_out = self.status_message
                warn_out = self.data_warning
                counts_out = dict(self.action_counts)

            return {
                "success": True,
                "message": msg_out,
                "num_samples": n,
                "val_acc": float(best_val_acc),
                "val_macro_f1": float(best_macro_f1),
                "per_class_acc": best_per_class,
                "split_mode": split_mode,
                "best_epoch": int(best_epoch),
                "data_warning": warn_out,
                "model_path": self.model_path,
                "action_counts": counts_out,
            }
        except Exception as e:
            msg = f"❌ Lỗi khi huấn luyện AI: {e}"
            with self._lock:
                self.training_in_progress = False
                self.status_message = msg
            return {"success": False, "message": msg}

    def start_training_async(self, epochs: int = 100) -> dict:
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
        return {"success": True, "message": f"🚀 Bắt đầu train AI nâng cao ({epochs} epochs)..."}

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
            self._prev_auto_probs = None
            self.last_shield_triggered = False
            self.status_message = "🤖 AI Tự Học đang điều khiển xe (Bấm W/A/S/D để can thiệp)..."
        return {"success": True, "message": self.status_message}

    def stop_autopilot(self) -> dict:
        with self._lock:
            self.autopilot_active = False
            self._prev_auto_probs = None
            self.last_shield_triggered = False
            self.status_message = "⏹ Đã tắt chế độ AI Tự Học."
        return {"success": True, "message": self.status_message}

    def predict_next_command(self) -> Tuple[str, float, str]:
        with self._lock:
            net = self.model
            prev_cmd = self.prev_auto_cmd
            prev_bdist = self.prev_auto_beacon_dist
            prev_probs = self._prev_auto_probs

        if net is None:
            msg = "Chưa có model AI (hãy ghi mẫu và Train trước)"
            with self._lock:
                self.last_pred_cmd = "X"
                self.last_pred_conf = 0.0
                self.status_message = msg
            return "X", 0.0, msg

        state = self.slam_mapper.get_ai_state_vector(prev_cmd, prev_bdist)
        state[41:45] = 0.0
        with torch.no_grad():
            logits = net(torch.from_numpy(state).unsqueeze(0))
            probs_np = torch.softmax(logits, dim=1).squeeze(0).cpu().numpy()

        if prev_probs is not None and prev_probs.shape == probs_np.shape:
            smooth_probs = 0.65 * probs_np + 0.35 * prev_probs
        else:
            smooth_probs = probs_np

        pred_idx = int(np.argmax(smooth_probs))
        conf = float(smooth_probs[pred_idx])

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
            self._prev_auto_probs = None if shield_on else smooth_probs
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
                "val_macro_f1": self.val_macro_f1,
                "per_class_acc": dict(self.per_class_acc),
                "split_mode": self.split_mode,
                "best_epoch": self.best_epoch,
                "data_warning": self.data_warning,
                "last_pred_cmd": self.last_pred_cmd,
                "last_pred_conf": self.last_pred_conf,
                "shield_triggered": self.last_shield_triggered,
                "status_message": self.status_message,
                "current_session_id": self.current_session_id,
                "sessions": list(self.sessions),
            }
