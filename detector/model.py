"""BoatNet - a small CenterNet-style boat detector (our own code, no third-party detector weights or code).

Backbone: plain conv-BN-ReLU stages with residual blocks down to stride 32; a top-down feature pyramid
back to stride 4; two heads at stride 4 (160 x 120 cells for a 640 x 480 frame):
    heat  1 channel   sigmoid = "a boat centre is in this cell"
    reg   4 channels  sub-cell offset (dx, dy) and log(box width / 4), log(box height / 4)
Trained from scratch (no ImageNet weights: nothing to license, and the domain is synthetic anyway).

Deployed wraps it for ONNX: input = one camera frame as it comes, uint8 [1, 480, 640, 3] RGB;
output = the top-K peaks, decoded in the graph:
    boxes   float32 [1, K, 4]   x1, y1, x2, y2 in pixels of the input frame
    scores  float32 [1, K]      0..1, sorted descending (threshold them on the device)
"""
import torch
import torch.nn as nn
import torch.nn.functional as F

STRIDE = 4
H, W = 480, 640
TOPK = 64


def cbr(cin, cout, k=3, s=1):
    return nn.Sequential(nn.Conv2d(cin, cout, k, s, k // 2, bias=False), nn.BatchNorm2d(cout), nn.ReLU(inplace=True))


class Res(nn.Module):
    def __init__(self, c):
        super().__init__()
        self.a = cbr(c, c)
        self.b = nn.Sequential(nn.Conv2d(c, c, 3, 1, 1, bias=False), nn.BatchNorm2d(c))

    def forward(self, x):
        return F.relu(x + self.b(self.a(x)))


class BoatNet(nn.Module):
    def __init__(self, ch=(24, 48, 80, 128, 160), fpn=64):
        super().__init__()
        self.stem = cbr(3, ch[0], 3, 2)                                            # /2
        self.s4 = nn.Sequential(cbr(ch[0], ch[1], 3, 2), Res(ch[1]))               # /4
        self.s8 = nn.Sequential(cbr(ch[1], ch[2], 3, 2), Res(ch[2]), Res(ch[2]))   # /8
        self.s16 = nn.Sequential(cbr(ch[2], ch[3], 3, 2), Res(ch[3]), Res(ch[3]))  # /16
        self.s32 = nn.Sequential(cbr(ch[3], ch[4], 3, 2), Res(ch[4]))              # /32
        self.l4, self.l8, self.l16, self.l32 = (nn.Conv2d(c, fpn, 1) for c in ch[1:])
        self.m16, self.m8, self.m4 = cbr(fpn, fpn), cbr(fpn, fpn), cbr(fpn, fpn)
        self.heat = nn.Sequential(cbr(fpn, fpn), nn.Conv2d(fpn, 1, 1))
        self.reg = nn.Sequential(cbr(fpn, fpn), nn.Conv2d(fpn, 4, 1))
        nn.init.constant_(self.heat[-1].bias, -2.19)                               # prior p = 0.1

    def forward(self, x):
        """x: float [B, 3, H, W] in 0..1 -> heat logits [B, 1, H/4, W/4], reg [B, 4, H/4, W/4]"""
        c4 = self.s4(self.stem(x))
        c8 = self.s8(c4)
        c16 = self.s16(c8)
        c32 = self.s32(c16)
        p = self.l32(c32)
        p = self.m16(self.l16(c16) + F.interpolate(p, scale_factor=2.0, mode="nearest"))
        p = self.m8(self.l8(c8) + F.interpolate(p, scale_factor=2.0, mode="nearest"))
        p = self.m4(self.l4(c4) + F.interpolate(p, scale_factor=2.0, mode="nearest"))
        return self.heat(p), self.reg(p)


def decode(heat_logits, reg, k=TOPK):
    """Peaks of the heatmap -> boxes [B, k, 4] (input pixels) and scores [B, k]. Same code in the ONNX graph."""
    hm = torch.sigmoid(heat_logits)
    peak = F.max_pool2d(hm, 3, 1, 1)
    hm = hm * (peak == hm).to(hm.dtype)
    b, _, h, w = hm.shape
    scores, idx = hm.reshape(b, h * w).topk(k, dim=1)
    ys = torch.div(idx, w, rounding_mode="floor").to(hm.dtype)
    xs = (idx - torch.div(idx, w, rounding_mode="floor") * w).to(hm.dtype)
    g = torch.gather(reg.reshape(b, 4, h * w), 2, idx.unsqueeze(1).expand(b, 4, k))
    cx = (xs + g[:, 0]) * STRIDE
    cy = (ys + g[:, 1]) * STRIDE
    bw = torch.exp(g[:, 2].clamp(-4.0, 6.0)) * STRIDE
    bh = torch.exp(g[:, 3].clamp(-4.0, 6.0)) * STRIDE
    boxes = torch.stack([cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2], dim=-1)
    return boxes, scores


class Deployed(nn.Module):
    """uint8 HWC frame in, decoded boxes out: what the ONNX file contains."""

    def __init__(self, net, k=TOPK):
        super().__init__()
        self.net, self.k = net, k

    def forward(self, image):
        # cast BEFORE the transpose: TensorRT takes a uint8 network input only when a Cast consumes it
        # (a uint8 Transpose output is an "intermediate uint8 tensor" it refuses - found on ORT 1.32 / TRT 10.16)
        x = image.to(torch.float32).permute(0, 3, 1, 2) * (1.0 / 255.0)
        heat, reg = self.net(x)
        return decode(heat, reg, self.k)


def n_params(m):
    return sum(p.numel() for p in m.parameters())
