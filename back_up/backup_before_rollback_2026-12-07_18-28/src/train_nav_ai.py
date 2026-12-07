"""
Script CLI huấn luyện mô hình AI Tự Lái Bắt Chước (Imitation Learning)
từ dữ liệu lái mẫu trong data/nav_imitation_dataset.csv -> models/nav_policy.pt
"""

import argparse
import os
import sys

SRC_DIR = os.path.dirname(os.path.abspath(__file__))
if SRC_DIR not in sys.path:
    sys.path.insert(0, SRC_DIR)

PROJECT_ROOT = os.path.dirname(SRC_DIR) if os.path.basename(SRC_DIR).lower() == "src" else SRC_DIR

from nav_imitation_ai import ACTIONS, NavImitationAI
from slam_mapper import SLAMMapper


def main():
    parser = argparse.ArgumentParser(description="Huấn luyện AI điều hướng AGV (Imitation Learning)")
    parser.add_argument("--epochs", type=int, default=100, help="Số epoch huấn luyện (mặc định: 100)")
    parser.add_argument("--lr", type=float, default=1.5e-3, help="Learning rate (mặc định: 0.0015)")
    args = parser.parse_args()

    print("================================================================")
    print("   HUẤN LUYỆN AI TỰ LÁI AGV (IMITATION LEARNING - PYTORCH)")
    print("================================================================")

    slam_mapper = SLAMMapper(map_size=500, max_range_mm=5000)
    nav_ai = NavImitationAI(slam_mapper=slam_mapper, project_root=PROJECT_ROOT)

    status = nav_ai.get_status()
    print(f"[*] Dataset: {nav_ai.dataset_path}")
    print(f"[*] Tổng số mẫu hiện có: {status['total_samples']}")
    counts_str = " | ".join(f"{a}: {status['action_counts'].get(a, 0)}" for a in ACTIONS)
    print(f"[*] Phân bố lệnh: {counts_str}")
    print("-" * 64)

    res = nav_ai.train_model(epochs=args.epochs, lr=args.lr)
    if not res.get("success"):
        print(f"[!] THẤT BẠI: {res.get('message')}")
        sys.exit(1)

    print("================================================================")
    print("   KẾT QUẢ HUẤN LUYỆN")
    print("================================================================")
    print(f" - Tổng số mẫu dùng train/val : {res['num_samples']}")
    counts_str = " | ".join(f"{a}: {res['action_counts'].get(a, 0)}" for a in ACTIONS)
    print(f" - Phân bố từng lệnh         : {counts_str}")
    print(f" - Độ chính xác Validation   : {res['val_acc'] * 100:.2f}% | Macro-F1: {res.get('val_macro_f1', 0.0) * 100:.2f}%")
    pca = res.get("per_class_acc") or {}
    pca_str = " | ".join(f"{a}: {pca[a] * 100:.0f}%" if pca.get(a) is not None else f"{a}: --" for a in ACTIONS)
    print(f" - Đánh giá từng phím        : {pca_str}")
    print(f" - Chia tập / Best Epoch     : {res.get('split_mode', '')} / epoch {res.get('best_epoch', 0)}")
    if res.get("data_warning"):
        print(f" - Cảnh báo dữ liệu          : {res['data_warning']}")
    print(f" - File model đã lưu         : {res['model_path']}")
    print("================================================================")


if __name__ == "__main__":
    main()
