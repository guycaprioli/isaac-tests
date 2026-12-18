"""The brand classifier of classify-v1.py as a callable for the sorting loop, and view fusion.

BrandClassifier wraps the resnet18 that classify-v1.py trained on 224 px crops (bounding
box of the phone plus 15 percent padding, resized without keeping the aspect) and the
temperature and threshold it wrote to brand-calibration.json. `classify(crop)` returns
(brand, confidence, probabilities) for one RGB crop; `fuse(views)` combines the calibrated
probability vectors of several views of the same phone (overhead, wrist, the under-view
station) as a product of experts, renormalised, and applies the same threshold: a fused
confidence below it means "unknown".

Torch imports in the Isaac venv (torch 2.11 cu130 is installed there), so the classifier
runs in the simulator's process; the weights are loaded lazily on the first crop. A
process without torch can still use fuse() and the thresholding, which are numpy only.
"""
from __future__ import annotations

import json
import os
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_WEIGHTS = os.path.join(HERE, "runs", "classify-v1", "brand-resnet18.pt")
DEFAULT_CALIBRATION = os.path.join(HERE, "runs", "classify-v1", "brand-calibration.json")
BRANDS = ["apple", "samsung", "google", "motorola", "other"]
# Exponent per view in the product of experts. The overhead and wrist cameras see the same
# face of the phone, so their readings are not independent witnesses: together they carry
# one vote (0.5 each); the station sees the other face and carries a full vote. A view not
# named here counts 1.0.
VIEW_WEIGHTS = {"cam1": 0.5, "cam2": 0.5, "wrist": 0.5, "station": 1.0}
PAD_FRACTION = 0.15                     # classify-v1.py: pad = int(0.15 * max(w, h))
MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def load_calibration(path: str = DEFAULT_CALIBRATION) -> dict:
    with open(path) as fh:
        cal = json.load(fh)
    cal.setdefault("brands", BRANDS)
    cal.setdefault("crop", 224)
    return cal


def crop_box(bbox: Sequence[float], width: int, height: int, pad_fraction: float = PAD_FRACTION) -> Tuple[int, int, int, int]:
    """The crop the classifier was trained on: (x, y, w, h) padded by pad_fraction of the
    longer side, clipped to the image. Returns (left, top, right, bottom) in pixels."""
    x, y, w, h = bbox
    pad = int(pad_fraction * max(w, h))
    return (int(max(0, x - pad)), int(max(0, y - pad)),
            int(min(width, x + w + pad)), int(min(height, y + h + pad)))


def crop_from(image: np.ndarray, bbox: Sequence[float], pad_fraction: float = PAD_FRACTION) -> Optional[np.ndarray]:
    """Cut the classifier's crop out of an RGB(A) image (H, W, C); None if the box is empty."""
    if image is None or image.ndim < 3 or image.size == 0:
        return None
    H, W = image.shape[:2]
    l, t, r, b = crop_box(bbox, W, H, pad_fraction)
    if r - l < 4 or b - t < 4:
        return None
    return np.ascontiguousarray(image[t:b, l:r, :3])


def bbox_of_points(us: Iterable[float], vs: Iterable[float]) -> Tuple[float, float, float, float]:
    """(x, y, w, h) of a set of pixel coordinates."""
    us, vs = np.asarray(list(us), dtype=float), np.asarray(list(vs), dtype=float)
    return float(us.min()), float(vs.min()), float(us.max() - us.min()), float(vs.max() - vs.min())


def touches_border(bbox: Sequence[float], width: int, height: int, margin: int = 2) -> bool:
    """True when the box is cut by the image edge; classify-v1 trained on uncut phones only,
    so a cut crop is a weaker witness."""
    x, y, w, h = bbox
    return x <= margin - 1 or y <= margin - 1 or x + w >= width - margin or y + h >= height - margin


def fuse(views: Sequence[Sequence[float]], threshold: float, brands: Sequence[str] = BRANDS,
         weights: Optional[Sequence[float]] = None) -> Tuple[Optional[str], float, np.ndarray]:
    """Product of experts over calibrated probability vectors, renormalised, then the
    threshold. Returns (brand or None, fused confidence, fused probabilities); with no
    views the brand is None and the confidence 0. `weights` are exponents per view (1 =
    a full vote, 0.5 = half a vote) for views that are not independent witnesses."""
    views = [np.asarray(v, dtype=float) for v in views if v is not None and len(v)]
    if not views:
        return None, 0.0, np.full(len(brands), 1.0 / len(brands))
    weights = [1.0] * len(views) if weights is None else list(weights)
    log_p = np.zeros(len(views[0]))
    for p, w in zip(views, weights):
        p = np.clip(p, 1e-6, 1.0)
        p = p / p.sum()
        log_p += w * np.log(p)
    log_p -= log_p.max()
    fused = np.exp(log_p)
    fused /= fused.sum()
    k = int(np.argmax(fused))
    conf = float(fused[k])
    return (brands[k] if conf >= threshold else None), conf, fused


class BrandClassifier:
    """classify-v1's resnet18 behind one call. `classify(crop)` takes an RGB crop (H, W, 3
    uint8) already cut by crop_from and returns (brand, confidence, probabilities): brand
    is None when the calibrated confidence is below the threshold (the unknown bin), the
    probabilities are the temperature-scaled softmax, in the order of `self.brands`."""

    def __init__(self, weights: str = DEFAULT_WEIGHTS, calibration: str = DEFAULT_CALIBRATION, device: Optional[str] = None):
        self.weights_path = weights
        self.cal = load_calibration(calibration)
        self.brands: List[str] = list(self.cal["brands"])
        self.temperature = float(self.cal["temperature"])
        self.threshold = float(self.cal["threshold"])
        self.crop_px = int(self.cal["crop"])
        self.device_name = device
        self.view_weights = dict(VIEW_WEIGHTS)
        self._net = None
        self.calls = 0

    # ----- the network, loaded on first use --------------------------------
    def _load(self):
        import torch
        import torchvision
        dev = self.device_name or ("cuda" if torch.cuda.is_available() else "cpu")
        net = torchvision.models.resnet18(weights=None)
        net.fc = torch.nn.Linear(net.fc.in_features, len(self.brands))
        net.load_state_dict(torch.load(self.weights_path, map_location="cpu"))
        net.eval().to(dev)
        self._net, self._torch, self._dev = net, torch, dev

    def _tensor(self, crop: np.ndarray):
        from PIL import Image
        img = Image.fromarray(np.asarray(crop)[:, :, :3].astype(np.uint8)).resize((self.crop_px, self.crop_px), Image.BILINEAR)
        arr = (np.asarray(img, dtype=np.float32) / 255.0 - MEAN) / STD
        return self._torch.from_numpy(np.ascontiguousarray(arr.transpose(2, 0, 1)))

    def probabilities(self, crops: Sequence[np.ndarray]) -> np.ndarray:
        """Calibrated probability vectors for a batch of crops, shape (n, brands)."""
        if self._net is None:
            self._load()
        if not len(crops):
            return np.zeros((0, len(self.brands)))
        torch = self._torch
        batch = torch.stack([self._tensor(c) for c in crops]).to(self._dev)
        with torch.no_grad():
            logits = self._net(batch).float().cpu() / self.temperature
            probs = torch.softmax(logits, 1).numpy()
        self.calls += len(crops)
        return probs

    def classify(self, crop: np.ndarray) -> Tuple[Optional[str], float, np.ndarray]:
        p = self.probabilities([crop])[0]
        k = int(np.argmax(p))
        conf = float(p[k])
        return (self.brands[k] if conf >= self.threshold else None), conf, p

    def decide(self, probs: Sequence[float]) -> Tuple[Optional[str], float]:
        """Brand and confidence from a probability vector under this classifier's threshold."""
        p = np.asarray(probs, dtype=float)
        k = int(np.argmax(p))
        return (self.brands[k] if p[k] >= self.threshold else None), float(p[k])

    def fuse(self, views: Sequence[Sequence[float]], weights: Optional[Sequence[float]] = None,
             view_names: Optional[Sequence[str]] = None):
        """Fuse with explicit weights, or with VIEW_WEIGHTS looked up by view name."""
        if weights is None and view_names is not None:
            weights = [self.view_weights.get(n, 1.0) for n in view_names]
        return fuse(views, self.threshold, self.brands, weights)
