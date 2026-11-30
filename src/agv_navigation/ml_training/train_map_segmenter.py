"""Train, benchmark, fold BatchNorm, and export Model 1 (Tiny U-Net Occupancy Grid Segmenter).

Benchmarks:
  1. SimpleFlatCNN baseline (3 -> 16 -> 16 -> 4)
  2. TinyUNet (exact 16/24/32 encoder-bottleneck-decoder with bilinear 2x + skip connections)

Uses class-weighted CrossEntropyLoss + Soft Dice Loss so rare DOORWAY pixels
achieve strong recall and F1. Exports folded Conv2d weights (`map_segmenter.npz`),
saves benchmark metrics (`map_segmenter_metrics.json`, leaving `model_metadata.json`
untouched), and verifies pure-NumPy runtime parity (`max_abs_diff < 1e-4`) plus
held-out validation on `hospital_map.pgm` and `hardware_map.pgm`.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from typing import Dict, List, Sequence, Tuple

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, TensorDataset

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from agv_navigation.ml_perception.map_segmenter_runtime import (  # noqa: E402
    CLASS_NAMES,
    MapSegmenterRuntime,
    extract_map_features,
)
from ml_training.generate_map_segmentation_data import (  # noqa: E402
    pseudo_label_occupancy_grid,
    read_map_resolution,
    read_pgm,
)


class _ConvBNReLU(nn.Module):
    """Conv2d(3x3, pad=1, bias=False) -> BatchNorm2d -> ReLU."""

    def __init__(self, in_ch: int, out_ch: int):
        super().__init__()
        self.conv = nn.Conv2d(in_ch, out_ch, kernel_size=3, padding=1, bias=False)
        self.bn = nn.BatchNorm2d(out_ch)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return F.relu(self.bn(self.conv(x)), inplace=False)


class SimpleFlatCNN(nn.Module):
    """Flat 3 -> 16 -> 16 -> 4 convolutional baseline without multi-scale U-Net bottleneck."""

    def __init__(self, num_classes: int = 4):
        super().__init__()
        self.conv1 = _ConvBNReLU(3, 16)
        self.conv2 = _ConvBNReLU(16, 16)
        self.head = nn.Conv2d(16, num_classes, kernel_size=1, bias=True)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        h = self.conv2(self.conv1(x))
        return self.head(h)


class TinyUNet(nn.Module):
    """Exact Tiny U-Net architecture matching `MapSegmenterRuntime` pure-NumPy layers."""

    def __init__(self, num_classes: int = 4):
        super().__init__()
        self.enc1_1 = _ConvBNReLU(3, 16)
        self.enc1_2 = _ConvBNReLU(16, 16)
        self.pool1 = nn.MaxPool2d(2, 2)

        self.enc2_1 = _ConvBNReLU(16, 24)
        self.enc2_2 = _ConvBNReLU(24, 24)
        self.pool2 = nn.MaxPool2d(2, 2)

        self.bot_1 = _ConvBNReLU(24, 32)
        self.bot_2 = _ConvBNReLU(32, 32)

        self.dec2_1 = _ConvBNReLU(56, 24)
        self.dec1_1 = _ConvBNReLU(40, 16)
        self.head = nn.Conv2d(16, num_classes, kernel_size=1, bias=True)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        e1 = self.enc1_2(self.enc1_1(x))
        e2 = self.enc2_2(self.enc2_1(self.pool1(e1)))
        b = self.bot_2(self.bot_1(self.pool2(e2)))

        up2 = F.interpolate(b, scale_factor=2, mode="bilinear", align_corners=False)
        d2 = self.dec2_1(torch.cat((up2, e2), dim=1))

        up1 = F.interpolate(d2, scale_factor=2, mode="bilinear", align_corners=False)
        d1 = self.dec1_1(torch.cat((up1, e1), dim=1))
        return self.head(d1)


def fold_conv_bn(block: _ConvBNReLU) -> Tuple[np.ndarray, np.ndarray]:
    """Fold Conv2d + BatchNorm2d into a single `(weight, bias)` pair for eval inference."""
    conv = block.conv
    bn = block.bn
    w = conv.weight.detach().cpu().numpy().astype(np.float64)
    b_conv = (
        conv.bias.detach().cpu().numpy().astype(np.float64)
        if conv.bias is not None
        else np.zeros(w.shape[0], dtype=np.float64)
    )
    mean = bn.running_mean.detach().cpu().numpy().astype(np.float64)
    var = bn.running_var.detach().cpu().numpy().astype(np.float64)
    gamma = bn.weight.detach().cpu().numpy().astype(np.float64)
    beta = bn.bias.detach().cpu().numpy().astype(np.float64)

    scale = gamma / np.sqrt(var + float(bn.eps))
    w_folded = (w * scale[:, None, None, None]).astype(np.float32)
    b_folded = ((b_conv - mean) * scale + beta).astype(np.float32)
    return w_folded, b_folded


def export_tiny_unet_npz(model: TinyUNet, out_path: str) -> Dict[str, np.ndarray]:
    """Fold all BatchNorm2d layers and export `TinyUNet` weights to `.npz`."""
    model.eval()
    payload: Dict[str, np.ndarray] = {}
    blocks = (
        ("enc1_1", model.enc1_1),
        ("enc1_2", model.enc1_2),
        ("enc2_1", model.enc2_1),
        ("enc2_2", model.enc2_2),
        ("bot_1", model.bot_1),
        ("bot_2", model.bot_2),
        ("dec2_1", model.dec2_1),
        ("dec1_1", model.dec1_1),
    )
    for name, blk in blocks:
        w, b = fold_conv_bn(blk)
        payload[f"{name}_w"] = w
        payload[f"{name}_b"] = b

    payload["head_w"] = model.head.weight.detach().cpu().numpy().astype(np.float32)
    payload["head_b"] = model.head.bias.detach().cpu().numpy().astype(np.float32)
    payload["class_names"] = np.asarray(CLASS_NAMES)

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    np.savez(out_path, **payload)
    return payload


def _soft_dice_loss(logits: torch.Tensor, targets: torch.Tensor, class_weights: torch.Tensor) -> torch.Tensor:
    probs = F.softmax(logits, dim=1)
    one_hot = F.one_hot(targets, num_classes=logits.shape[1]).permute(0, 3, 1, 2).float()
    dims = (0, 2, 3)
    inter = torch.sum(probs * one_hot, dim=dims)
    card = torch.sum(probs + one_hot, dim=dims)
    dice = (2.0 * inter + 1e-4) / (card + 1e-4)
    w = class_weights / torch.sum(class_weights)
    return torch.sum((1.0 - dice) * w)


def compute_segmentation_metrics(preds: np.ndarray, targets: np.ndarray, num_classes: int = 4) -> Dict[str, object]:
    """Compute confusion-matrix-based per-class P/R/F1/IoU, accuracy, macro-F1, and mIoU."""
    p = preds.ravel().astype(np.int64)
    t = targets.ravel().astype(np.int64)
    cm = np.bincount(t * num_classes + p, minlength=num_classes * num_classes).reshape(num_classes, num_classes)

    per_class: Dict[str, Dict[str, float]] = {}
    f1s: List[float] = []
    ious: List[float] = []
    for c in range(num_classes):
        tp = float(cm[c, c])
        fp = float(cm[:, c].sum() - tp)
        fn = float(cm[c, :].sum() - tp)
        prec = tp / max(1.0, tp + fp)
        rec = tp / max(1.0, tp + fn)
        f1 = (2.0 * tp) / max(1.0, 2.0 * tp + fp + fn)
        iou = tp / max(1.0, tp + fp + fn)
        support = int(cm[c, :].sum())
        per_class[CLASS_NAMES[c]] = {
            "precision": round(prec, 4),
            "recall": round(rec, 4),
            "f1": round(f1, 4),
            "iou": round(iou, 4),
            "support_px": support,
        }
        if support > 0:
            f1s.append(f1)
            ious.append(iou)

    acc = float(np.trace(cm)) / max(1.0, float(cm.sum()))
    return {
        "pixel_accuracy": round(acc, 4),
        "macro_f1": round(float(np.mean(f1s)) if f1s else 0.0, 4),
        "miou": round(float(np.mean(ious)) if ious else 0.0, 4),
        "per_class": per_class,
    }


def _augment_batch(xb: torch.Tensor, yb: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor]:
    """Random dihedral D4 transform (isotropic for free/occ/EDT features)."""
    k = int(torch.randint(0, 4, (1,)).item())
    if k > 0:
        xb = torch.rot90(xb, k, dims=(2, 3))
        yb = torch.rot90(yb, k, dims=(1, 2))
    if torch.rand(1).item() < 0.5:
        xb = torch.flip(xb, dims=(3,))
        yb = torch.flip(yb, dims=(2,))
    if torch.rand(1).item() < 0.5:
        xb = torch.flip(xb, dims=(2,))
        yb = torch.flip(yb, dims=(1,))
    return xb, yb


def _train_model(
    model: nn.Module,
    name: str,
    X_train: np.ndarray,
    y_train: np.ndarray,
    X_val: np.ndarray,
    y_val: np.ndarray,
    class_weights: np.ndarray,
    epochs: int,
    batch_size: int,
    lr: float,
    seed: int = 42,
) -> Tuple[nn.Module, Dict[str, object]]:
    torch.manual_seed(seed)
    np.random.seed(seed)
    device = torch.device("cpu")
    model = model.to(device)

    train_ds = TensorDataset(torch.from_numpy(X_train), torch.from_numpy(y_train.astype(np.int64)))
    train_loader = DataLoader(train_ds, batch_size=batch_size, shuffle=True, drop_last=False)

    ce_weights = torch.tensor(class_weights, dtype=torch.float32, device=device)
    dice_weights = torch.tensor([0.5, 1.0, 2.0, 1.0], dtype=torch.float32, device=device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=lr, weight_decay=1e-4)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=max(1, epochs))

    best_score = -1.0
    best_state = None
    t0 = time.perf_counter()

    X_val_t = torch.from_numpy(X_val)
    for ep in range(1, epochs + 1):
        model.train()
        loss_sum = 0.0
        n_batches = 0
        for xb, yb in train_loader:
            xb, yb = _augment_batch(xb, yb)
            optimizer.zero_grad(set_to_none=True)
            logits = model(xb)
            ce = F.cross_entropy(logits, yb, weight=ce_weights)
            dl = _soft_dice_loss(logits, yb, dice_weights)
            loss = 0.55 * ce + 0.45 * dl
            loss.backward()
            optimizer.step()
            loss_sum += float(loss.item())
            n_batches += 1
        scheduler.step()

        if ep % 5 == 0 or ep == epochs:
            model.eval()
            val_preds: List[np.ndarray] = []
            with torch.no_grad():
                for i in range(0, len(X_val_t), 64):
                    out = model(X_val_t[i : i + 64])
                    val_preds.append(out.argmax(dim=1).cpu().numpy().astype(np.uint8))
            pred_arr = np.concatenate(val_preds, axis=0)
            metrics = compute_segmentation_metrics(pred_arr, y_val)
            door_f1 = metrics["per_class"]["DOORWAY"]["f1"]
            sel_score = 0.6 * float(metrics["macro_f1"]) + 0.4 * float(door_f1)
            if sel_score >= best_score:
                best_score = sel_score
                best_state = {k: v.detach().clone() for k, v in model.state_dict().items()}
            print(
                f"  [{name}] epoch {ep:02d}/{epochs} loss={loss_sum / max(1, n_batches):.4f} "
                f"val_acc={metrics['pixel_accuracy']:.4f} val_macroF1={metrics['macro_f1']:.4f} "
                f"val_mIoU={metrics['miou']:.4f} door_F1={door_f1:.4f}"
            )

    train_sec = time.perf_counter() - t0
    if best_state is not None:
        model.load_state_dict(best_state)
    model.eval()

    val_preds_final: List[np.ndarray] = []
    with torch.no_grad():
        for i in range(0, len(X_val_t), 64):
            val_preds_final.append(model(X_val_t[i : i + 64]).argmax(dim=1).cpu().numpy().astype(np.uint8))
    val_pred_arr = np.concatenate(val_preds_final, axis=0)
    final_metrics = compute_segmentation_metrics(val_pred_arr, y_val)
    final_metrics["num_params"] = int(sum(p.numel() for p in model.parameters()))
    final_metrics["train_seconds"] = round(train_sec, 2)
    return model, final_metrics


def _eval_torch_and_parity(
    model: TinyUNet,
    runtime: MapSegmenterRuntime,
    img: np.ndarray,
    resolution: float,
) -> Tuple[np.ndarray, np.ndarray, float, float]:
    """Compare PyTorch TinyUNet and pure-NumPy MapSegmenterRuntime on arbitrary `(H, W)` grid."""
    feats = extract_map_features(img, resolution=resolution)
    _, h, w = feats.shape
    pad_h = (4 - (h % 4)) % 4
    pad_w = (4 - (w % 4)) % 4
    feats_pad = np.pad(feats, ((0, 0), (0, pad_h), (0, pad_w)), mode="constant", constant_values=0.0)

    with torch.no_grad():
        t_logits = model(torch.from_numpy(feats_pad[None, :, :, :]))[0, :, :h, :w]
        t_probs = F.softmax(t_logits, dim=0).cpu().numpy().astype(np.float32)

    t0 = time.perf_counter()
    np_mask, np_probs = runtime.predict(img, resolution=resolution)
    infer_ms = (time.perf_counter() - t0) * 1000.0

    max_abs_diff = float(np.max(np.abs(t_probs - np_probs)))
    return np_mask, np_probs, max_abs_diff, infer_ms


def train_and_benchmark(
    dataset_path: str,
    model_out: str,
    metrics_out: str,
    epochs_unet: int = 30,
    epochs_flat: int = 24,
    batch_size: int = 32,
) -> Dict[str, object]:
    data = np.load(dataset_path)
    imgs = data["imgs"]
    masks = data["masks"]
    resolutions = data["resolutions"]
    is_real = data["is_real"]
    is_val = data["is_val"]

    print(f"Loaded dataset {dataset_path}: N={len(imgs)}, shape={imgs.shape[1:]}")
    t_feat = time.perf_counter()
    X_all = np.stack([extract_map_features(imgs[i], float(resolutions[i])) for i in range(len(imgs))], axis=0)
    print(f"Extracted (3, H, W) features in {time.perf_counter() - t_feat:.2f}s")

    train_idx = np.where(~is_val)[0]
    val_idx = np.where(is_val)[0]
    # Upweight real calibration training samples 3x so SLAM noise characteristics are well represented
    real_train_idx = np.where((~is_val) & is_real)[0]
    if len(real_train_idx) > 0:
        train_idx_bal = np.concatenate([train_idx, real_train_idx, real_train_idx])
    else:
        train_idx_bal = train_idx

    X_train, y_train = X_all[train_idx_bal], masks[train_idx_bal]
    X_val, y_val = X_all[val_idx], masks[val_idx]

    # Inverse-sqrt class weighting with extra boost for rare DOORWAY pixels
    counts = np.bincount(y_train.ravel(), minlength=4).astype(np.float64)
    freqs = counts / np.maximum(1.0, counts.sum())
    inv_sqrt = np.sqrt(np.median(freqs) / np.maximum(freqs, 1e-6))
    class_weights = np.clip(inv_sqrt, 0.5, 5.0).astype(np.float32)
    class_weights[2] = max(float(class_weights[2]), 3.5)
    print(f"Train samples={len(X_train)} (unique={len(train_idx)}), Val samples={len(X_val)}")
    print(f"Class weights [NON, CORR, DOOR, ROOM]: {np.round(class_weights, 3).tolist()}")

    print("\nTraining baseline SimpleFlatCNN (3->16->16->4)...")
    flat_model, flat_metrics = _train_model(
        SimpleFlatCNN(),
        "SimpleFlatCNN",
        X_train,
        y_train,
        X_val,
        y_val,
        class_weights=class_weights,
        epochs=epochs_flat,
        batch_size=batch_size,
        lr=3e-3,
    )

    print("\nTraining TinyUNet (enc16/24 -> bot32 -> dec24/16 -> head4)...")
    unet_model, unet_metrics = _train_model(
        TinyUNet(),
        "TinyUNet",
        X_train,
        y_train,
        X_val,
        y_val,
        class_weights=class_weights,
        epochs=epochs_unet,
        batch_size=batch_size,
        lr=2.5e-3,
    )

    export_tiny_unet_npz(unet_model, model_out)
    print(f"\nExported folded TinyUNet weights to {model_out}")

    runtime = MapSegmenterRuntime(model_out)

    # Split validation breakdown (synthetic val vs real calibration val)
    val_synth_mask = (~is_real) & is_val
    val_real_mask = is_real & is_val

    def _eval_subset(subset_idx: np.ndarray) -> Dict[str, object]:
        preds = np.stack([runtime.predict_from_features(X_all[i], float(resolutions[i]))[0] for i in subset_idx], axis=0)
        return compute_segmentation_metrics(preds, masks[subset_idx])

    val_synth_metrics = _eval_subset(np.where(val_synth_mask)[0])
    val_real_metrics = _eval_subset(np.where(val_real_mask)[0]) if np.any(val_real_mask) else {}

    # Pure-NumPy vs PyTorch parity check across 32 validation patches
    max_patch_diff = 0.0
    patch_times_ms: List[float] = []
    for i in val_idx[:32]:
        _, _, diff, ms = _eval_torch_and_parity(unet_model, runtime, imgs[i], float(resolutions[i]))
        max_patch_diff = max(max_patch_diff, diff)
        patch_times_ms.append(ms)

    # Strictly held-out real map validation (hospital_map.pgm & hardware_map.pgm)
    ws_root = os.path.abspath(os.path.join(PKG_ROOT, "..", ".."))
    held_out_paths = {
        "hospital_map.pgm": os.path.join(ws_root, "src", "agv_description", "maps", "pgm", "hospital_map.pgm"),
        "hardware_map.pgm": os.path.join(ws_root, "maps", "pgm", "hardware_map.pgm"),
    }
    held_out_results: Dict[str, Dict[str, object]] = {}
    max_heldout_diff = 0.0
    for name, path in held_out_paths.items():
        if not os.path.exists(path):
            continue
        raw_img = read_pgm(path)
        res = read_map_resolution(path, default=0.05)
        pseudo_gt = pseudo_label_occupancy_grid(raw_img, resolution=res)
        pred_mask, _, diff, infer_ms = _eval_torch_and_parity(unet_model, runtime, raw_img, res)
        max_heldout_diff = max(max_heldout_diff, diff)
        m = compute_segmentation_metrics(pred_mask, pseudo_gt)
        m["shape"] = list(raw_img.shape)
        m["infer_ms"] = round(infer_ms, 2)
        m["torch_numpy_max_abs_diff"] = float(f"{diff:.3e}")
        held_out_results[name] = m

    overall_max_diff = max(max_patch_diff, max_heldout_diff)
    if overall_max_diff >= 1e-4:
        raise AssertionError(f"PyTorch vs NumPy parity failed: max_abs_diff={overall_max_diff:.6e} >= 1e-4")

    report: Dict[str, object] = {
        "dataset": dataset_path,
        "model_path": model_out,
        "classes": list(CLASS_NAMES),
        "benchmarks": {
            "SimpleFlatCNN": flat_metrics,
            "TinyUNet": unet_metrics,
        },
        "validation_breakdown_numpy": {
            "synthetic_val": val_synth_metrics,
            "real_calibration_val": val_real_metrics,
        },
        "held_out_real_maps": held_out_results,
        "runtime_parity": {
            "max_abs_diff_val_patches": float(f"{max_patch_diff:.3e}"),
            "max_abs_diff_held_out": float(f"{max_heldout_diff:.3e}"),
            "parity_passed_lt_1e_4": bool(overall_max_diff < 1e-4),
            "mean_patch_128x128_ms": round(float(np.mean(patch_times_ms)), 2),
        },
    }

    os.makedirs(os.path.dirname(os.path.abspath(metrics_out)), exist_ok=True)
    with open(metrics_out, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)

    print(f"\nSaved benchmark metrics to {metrics_out}")
    print(f"PyTorch vs NumPy max_abs_diff: {overall_max_diff:.3e} (< 1e-4 PASSED)")
    print(f"Mean 128x128 pure-NumPy inference time: {np.mean(patch_times_ms):.2f} ms")
    print("Held-out real map metrics (vs morphological pseudo-labels):")
    for name, m in held_out_results.items():
        print(
            f"  {name} {m['shape']}: acc={m['pixel_accuracy']:.4f}, macroF1={m['macro_f1']:.4f}, "
            f"mIoU={m['miou']:.4f}, door_F1={m['per_class']['DOORWAY']['f1']:.4f}, "
            f"infer={m['infer_ms']:.2f}ms, diff={m['torch_numpy_max_abs_diff']:.2e}"
        )
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description="Train & benchmark Model 1 (Tiny U-Net Occupancy Grid Segmenter).")
    parser.add_argument(
        "--dataset",
        default=os.path.abspath(os.path.join(PKG_ROOT, "..", "..", "ml_datasets", "map_segmentation_dataset.npz")),
    )
    parser.add_argument(
        "--model-out",
        default=os.path.join(PKG_ROOT, "models", "map_segmenter.npz"),
    )
    parser.add_argument(
        "--metrics-out",
        default=os.path.join(PKG_ROOT, "models", "map_segmenter_metrics.json"),
    )
    parser.add_argument("--epochs-unet", type=int, default=30)
    parser.add_argument("--epochs-flat", type=int, default=24)
    parser.add_argument("--batch-size", type=int, default=32)
    args = parser.parse_args()

    train_and_benchmark(
        dataset_path=args.dataset,
        model_out=args.model_out,
        metrics_out=args.metrics_out,
        epochs_unet=args.epochs_unet,
        epochs_flat=args.epochs_flat,
        batch_size=args.batch_size,
    )


if __name__ == "__main__":
    main()
