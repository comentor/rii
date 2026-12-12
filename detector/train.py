#!/usr/bin/env python3
"""train.py - train BoatNet on the captured frames (box GPU, pixi env of detector/box/).

    pixi run python train.py --name boat-good          --lights day,evening
    pixi run python train.py --name boat-evening-blind --lights day

Same architecture, same initial weights (seed 0), same augmentation, same number of optimiser steps and
batch size for every model; the ONLY difference between the two models is which lights of the TRAIN split
they see. Frames come from <scenes>/dataset.json (label.py). Output: runs/<name>/{model.pt,train.jsonl,train.json}.

Box budget (shared machine): torch's allocator is capped with set_per_process_memory_fraction (default 0.33 of
16 GB = 5.4 GB, never above 0.4 = 6.5 GB: another service on that GPU fails silently when it runs out of VRAM),
and at most 4 DataLoader workers (the box's RAM must stay >= 5 GB available).
"""
import argparse
import json
import math
import os
import time

import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image
from torch.utils.data import DataLoader, Dataset

from model import STRIDE, BoatNet, n_params

HERE = os.path.dirname(os.path.abspath(__file__))
MAX_OBJ = 64


def gaussian_targets(boxes, ignore, h, w):
    """CenterNet-style targets on the stride-4 grid. Elliptical gaussians (TTFNet: sigma = 0.54 * side / 6)."""
    hm = np.zeros((h, w), np.float32)
    mask = np.ones((h, w), np.float32)
    ind = np.zeros(MAX_OBJ, np.int64)
    reg = np.zeros((MAX_OBJ, 4), np.float32)
    rm = np.zeros(MAX_OBJ, np.float32)
    ys, xs = np.mgrid[0:h, 0:w].astype(np.float32)
    for x1, y1, x2, y2 in ignore:
        mask[max(int(y1 // STRIDE), 0):int(math.ceil(y2 / STRIDE)), max(int(x1 // STRIDE), 0):int(math.ceil(x2 / STRIDE))] = 0.0
    for j, (x1, y1, x2, y2) in enumerate(boxes[:MAX_OBJ]):
        bw, bh = max(x2 - x1, 1.0), max(y2 - y1, 1.0)
        cx, cy = (x1 + x2) / 2 / STRIDE, (y1 + y2) / 2 / STRIDE
        ix, iy = min(int(cx), w - 1), min(int(cy), h - 1)
        sx, sy = max(0.54 * bw / STRIDE / 6, 0.6), max(0.54 * bh / STRIDE / 6, 0.6)
        g = np.exp(-((xs - ix) ** 2 / (2 * sx * sx) + (ys - iy) ** 2 / (2 * sy * sy)))
        hm = np.maximum(hm, g)
        hm[iy, ix] = 1.0
        mask[iy, ix] = 1.0
        ind[j] = iy * w + ix
        reg[j] = (cx - ix, cy - iy, math.log(bw / STRIDE), math.log(bh / STRIDE))
        rm[j] = 1.0
    return hm[None], mask[None], ind, reg, rm


class Frames(Dataset):
    def __init__(self, items, augment, seed=0):
        self.items, self.augment = items, augment
        self.rng = np.random.default_rng(seed)            # the flips; each loader worker gets its own stream (seed_worker)

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        it = self.items[i]
        img = np.asarray(Image.open(it["img"]).convert("RGB"), dtype=np.uint8)
        h, w = img.shape[:2]
        boxes = [list(b) for b in it["boxes"]]
        ignore = [list(b) for b in it["ignore"]]
        if self.augment:
            rng = self.rng
            if rng.uniform() < 0.5:
                img = img[:, ::-1]
                boxes = [[w - b[2], b[1], w - b[0], b[3]] for b in boxes]
                ignore = [[w - b[2], b[1], w - b[0], b[3]] for b in ignore]
            if rng.uniform() < 0.5:
                img = img[::-1]
                boxes = [[b[0], h - b[3], b[2], h - b[1]] for b in boxes]
                ignore = [[b[0], h - b[3], b[2], h - b[1]] for b in ignore]
        hm, mask, ind, reg, rm = gaussian_targets(boxes, ignore, h // STRIDE, w // STRIDE)
        x = torch.from_numpy(np.array(img)).permute(2, 0, 1)            # a writable copy (PIL arrays and flipped views are not)
        return x, torch.from_numpy(hm), torch.from_numpy(mask), torch.from_numpy(ind), torch.from_numpy(reg), torch.from_numpy(rm)


def seed_worker(worker_id):
    """DataLoader worker_init_fn. Workers are forked copies of the dataset, so without this they all draw the same
    flips; torch gives worker k the seed base_seed + k, and base_seed comes from torch.manual_seed."""
    info = torch.utils.data.get_worker_info()
    info.dataset.rng = np.random.default_rng(info.seed)


def make_repeatable(seed):
    """Seeds what a run draws from, and takes the GPU's timing-based choice of kernels out of it."""
    torch.manual_seed(seed)                               # initial weights, batch order, loader seeds, the GPU jitter's noise
    np.random.seed(seed)
    torch.backends.cudnn.benchmark = False                # True picks convolution kernels by timing them, so the numerics change from run to run
    torch.backends.cudnn.deterministic = True


def jitter(x):
    """Mild photometric jitter on the GPU (the SAME for every model): per image contrast and brightness
    0.85-1.15 around its mean, gaussian noise sigma 0-3 grey levels. x: float [B, 3, H, W] in 0..255."""
    b = x.shape[0]
    u = lambda lo, hi: torch.empty(b, 1, 1, 1, device=x.device).uniform_(lo, hi)
    m = x.mean(dim=(1, 2, 3), keepdim=True)
    x = (x - m) * u(0.85, 1.15) + m * u(0.85, 1.15)
    x = x + torch.randn_like(x) * u(0.0, 3.0)
    return x.clamp_(0, 255)


def losses(heat_logits, reg_pred, hm, mask, ind, reg, rm):
    """Penalty-reduced focal loss on the heatmap (CenterNet) + L1 on offset and log-size at the centres."""
    p = torch.sigmoid(heat_logits.float()).clamp(1e-4, 1 - 1e-4)
    pos = (hm == 1).float()
    neg = (1 - pos) * mask
    pos_l = torch.log(p) * (1 - p) ** 2 * pos
    neg_l = torch.log(1 - p) * p ** 2 * (1 - hm) ** 4 * neg
    npos = pos.sum().clamp(min=1.0)
    l_hm = -(pos_l.sum() + neg_l.sum()) / npos
    b = reg_pred.shape[0]
    g = torch.gather(reg_pred.float().reshape(b, 4, -1), 2, ind.unsqueeze(1).expand(b, 4, ind.shape[1])).permute(0, 2, 1)
    w = rm.unsqueeze(-1)
    l_off = (F.l1_loss(g[..., :2], reg[..., :2], reduction="none") * w).sum() / (rm.sum() * 2).clamp(min=1.0)
    l_wh = (F.l1_loss(g[..., 2:], reg[..., 2:], reduction="none") * w).sum() / (rm.sum() * 2).clamp(min=1.0)
    return l_hm, l_off, l_wh


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--lights", required=True, help="comma list of lights of the TRAIN split to use: day | day,evening")
    ap.add_argument("--scenes", default=os.path.join(HERE, "scenes"))
    ap.add_argument("--steps", type=int, default=16000)
    ap.add_argument("--batch", type=int, default=12)
    ap.add_argument("--lr", type=float, default=2e-3)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--vram-fraction", type=float, default=0.33)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    if a.vram_fraction > 0.4 or a.workers > 4:
        raise SystemExit("the box allows --vram-fraction <= 0.4 and --workers <= 4")

    out = os.path.join(HERE, "runs", a.name)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(a.scenes, "dataset.json")) as f:
        ds = json.load(f)
    lights = a.lights.split(",")
    items = [fr for fr in ds["frames"] if fr["split"] == "train" and fr["light"] in lights]
    make_repeatable(a.seed)
    dev = torch.device("cuda")
    torch.cuda.set_per_process_memory_fraction(a.vram_fraction, 0)
    net = BoatNet().to(dev).to(memory_format=torch.channels_last)
    opt = torch.optim.AdamW(net.parameters(), lr=a.lr, weight_decay=1e-4)
    warm = 300

    def lr_at(s):
        return a.lr * (s / warm if s < warm else 0.5 * (1 + math.cos(math.pi * (s - warm) / max(a.steps - warm, 1))))

    scaler = torch.amp.GradScaler("cuda")
    dl = DataLoader(Frames(items, True, a.seed), batch_size=a.batch, shuffle=True, num_workers=a.workers, pin_memory=True,
                    drop_last=True, persistent_workers=True, prefetch_factor=2, worker_init_fn=seed_worker)
    meta = {"name": a.name, "lights": lights, "train_frames": len(items), "train_boxes": sum(len(i["boxes"]) for i in items),
            "train_scenes": len({i["seed"] for i in items}), "steps": a.steps, "batch": a.batch, "lr": a.lr, "seed": a.seed,
            "params": n_params(net), "torch": str(torch.__version__), "cuda": str(torch.version.cuda), "gpu": torch.cuda.get_device_name(0)}
    print(json.dumps(meta), flush=True)
    log = open(os.path.join(out, "train.jsonl"), "w")
    step, t0 = 0, time.time()
    net.train()
    acc = np.zeros(3)
    nacc = 0
    while step < a.steps:
        for x, hm, mask, ind, reg, rm in dl:
            if step >= a.steps:
                break
            for g in opt.param_groups:
                g["lr"] = lr_at(step)
            x = jitter(x.to(dev, non_blocking=True).float()).div_(255.0).contiguous(memory_format=torch.channels_last)
            hm, mask, ind, reg, rm = (t.to(dev, non_blocking=True) for t in (hm, mask, ind, reg, rm))
            with torch.autocast("cuda", dtype=torch.float16):
                heat, rp = net(x)
            l_hm, l_off, l_wh = losses(heat, rp, hm, mask, ind, reg, rm)
            loss = l_hm + l_off + l_wh
            opt.zero_grad(set_to_none=True)
            scaler.scale(loss).backward()
            scaler.unscale_(opt)
            torch.nn.utils.clip_grad_norm_(net.parameters(), 10.0)
            scaler.step(opt)
            scaler.update()
            acc += [l_hm.item(), l_off.item(), l_wh.item()]
            nacc += 1
            step += 1
            if step % 100 == 0 or step == a.steps:
                el = time.time() - t0
                rec = {"step": step, "hm": acc[0] / nacc, "off": acc[1] / nacc, "wh": acc[2] / nacc, "lr": lr_at(step), "sec": round(el, 1),
                       "img_per_s": round(step * a.batch / el, 1), "vram_peak_alloc_mb": round(torch.cuda.max_memory_allocated() / 2 ** 20),
                       "vram_peak_reserved_mb": round(torch.cuda.max_memory_reserved() / 2 ** 20)}
                log.write(json.dumps(rec) + "\n")
                log.flush()
                print(json.dumps(rec), flush=True)
                acc[:] = 0
                nacc = 0
    torch.save({"state_dict": net.state_dict(), "meta": meta}, os.path.join(out, "model.pt"))
    meta["seconds"] = round(time.time() - t0, 1)
    meta["vram_peak_alloc_mb"] = round(torch.cuda.max_memory_allocated() / 2 ** 20)
    meta["vram_peak_reserved_mb"] = round(torch.cuda.max_memory_reserved() / 2 ** 20)
    with open(os.path.join(out, "train.json"), "w") as f:
        json.dump(meta, f, indent=1)
    print(f"saved {out}/model.pt after {meta['seconds']} s", flush=True)


if __name__ == "__main__":
    main()
