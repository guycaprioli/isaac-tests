"""The brand classifier of classify-v1.py as a callable for the sorting loop, and view fusion.

BrandClassifier wraps the resnet18 that classify-v1.py trained on 224 px crops (bounding
box of the phone plus 15 percent padding, resized without keeping the aspect) and the
temperature and threshold it wrote to brand-calibration.json. `classify(crop)` returns
(brand, confidence, probabilities) for one RGB crop; `fuse(views)` combines the calibrated
probability vectors of several views of the same phone (overhead, wrist, the under-view
station) as a product of experts, renormalised, and applies the same threshold: a fused
confidence below it means "unknown".

classify-v2.py adds a sixth class, "screen": a crop that shows the screen face, whichever
the brand. The class is not a brand: a view's "screen" mass says "this face carries no
brand", so fuse() spreads it evenly over the brands before the product of experts (the
view then pulls toward uniform instead of toward a wrong brand) and the fused vector
carries 0 at the screen entry; a lone screen view fuses to about uniform and is "unknown".
`BrandClassifier.from_dir(path)` loads either version from its folder; the class list comes
from the calibration file, so the network's head is sized from it.

Torch imports in the Isaac venv (torch 2.11 cu130 is installed there), so the classifier
runs in the simulator's process; the weights are loaded lazily on the first crop. A
process without torch can still use fuse() and the thresholding, which are numpy only.
"""
from __future__ import annotations

import logging
import json
import os
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_WEIGHTS = os.path.join(HERE, "runs", "classify-v1", "brand-resnet18.pt")
DEFAULT_CALIBRATION = os.path.join(HERE, "runs", "classify-v1", "brand-calibration.json")
BRANDS = ["apple", "samsung", "google", "motorola", "other"]
SCREEN = "screen"                       # classify-v2's sixth class: the screen face, any brand
UNINFORMATIVE = (SCREEN,)               # classes that name no brand; fuse() spreads their mass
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


def brand_indices(brands: Sequence[str]) -> List[int]:
    """Positions of the brand classes (everything that is not in UNINFORMATIVE)."""
    return [i for i, b in enumerate(brands) if b not in UNINFORMATIVE]


def brand_mass(p: Sequence[float], brands: Sequence[str] = BRANDS) -> np.ndarray:
    """A view's probability vector with the uninformative classes' mass ("screen") spread
    evenly over the brands and 0 left at their entries: the brand evidence of the view.
    Same length as `brands`; sums to 1 when p does. A five-class vector passes unchanged."""
    p = np.asarray(p, dtype=float).copy()
    if len(p) != len(brands):
        return p
    idx = brand_indices(brands)
    if len(idx) == len(brands):
        return p
    other = [i for i in range(len(brands)) if i not in idx]
    spread = float(p[other].sum()) / max(1, len(idx))
    p[idx] += spread
    p[other] = 0.0
    return p


SCREEN_LABEL_MIN = 0.5                  # mean screen mass over the views from which an unsure reading is logged as "screen"...
SCREEN_LABEL_MAX_CONF = 0.5             # ...as long as no brand has an even chance: a back view at 0.88 beside screen views keeps its brand


def screen_mass(views: Sequence[Sequence[float]], brands: Sequence[str] = BRANDS) -> float:
    """Mean "screen" probability over the views (0 for five-class vectors or no views)."""
    if SCREEN not in brands:
        return 0.0
    k = list(brands).index(SCREEN)
    vals = [float(v[k]) for v in views if v is not None and len(v) == len(brands)]
    return float(np.mean(vals)) if vals else 0.0


def label(brand: Optional[str], fused: Sequence[float], views: Sequence[Sequence[float]],
          brands: Sequence[str] = BRANDS) -> str:
    """The name a reading goes by in the log and on the detection. The fused brand when it
    cleared the threshold; else "screen" when the views mostly saw the screen face (mean
    screen mass at least SCREEN_LABEL_MIN) and no brand has an even chance in the fused
    vector (below SCREEN_LABEL_MAX_CONF: the face carries no brand, so no brand name belongs
    in the log); else the brand the unsure reading leans to (the fused argmax), so a station
    back view at 0.88 beside two screen views is logged as its brand, not as "screen".
    Never a zone key past the threshold: a name other than a brand only comes with an
    unsure confidence, which cell.sorting.brand_zone_of sends to the unknown bin."""
    if brand is not None:
        return brand
    fused = np.asarray(fused, dtype=float)
    idx = brand_indices(brands)
    lean = max(idx, key=lambda i: fused[i])
    if screen_mass(views, brands) >= SCREEN_LABEL_MIN and fused[lean] < SCREEN_LABEL_MAX_CONF:
        return SCREEN
    return brands[lean]


def fuse(views: Sequence[Sequence[float]], threshold: float, brands: Sequence[str] = BRANDS,
         weights: Optional[Sequence[float]] = None) -> Tuple[Optional[str], float, np.ndarray]:
    """Product of experts over calibrated probability vectors, renormalised, then the
    threshold. Returns (brand or None, fused confidence, fused probabilities); with no
    views the brand is None and the confidence 0. `weights` are exponents per view (1 =
    a full vote, 0.5 = half a vote) for views that are not independent witnesses. A
    "screen" entry (classify-v2) is spread over the brands per view first (brand_mass), so
    a screen view is uninformative rather than a vote for a wrong brand, and the fused
    vector carries 0 there: the answer is always a brand or None."""
    views = [np.asarray(v, dtype=float) for v in views if v is not None and len(v)]
    idx = brand_indices(brands)
    uniform = np.zeros(len(brands)); uniform[idx] = 1.0 / len(idx)
    if not views:
        return None, 0.0, uniform
    weights = [1.0] * len(views) if weights is None else list(weights)
    log_p = np.zeros(len(brands))
    for p, w in zip(views, weights):
        p = brand_mass(p, brands)
        p = np.clip(p, 1e-6, 1.0)
        p = p / p.sum()
        log_p += w * np.log(p)
    log_p -= log_p[idx].max()
    fused = np.exp(log_p)
    fused[[i for i in range(len(brands)) if i not in idx]] = 0.0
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
        self.brands: List[str] = list(self.cal["brands"])       # the network's classes, "screen" included in v2
        self.brand_names: List[str] = [self.brands[i] for i in brand_indices(self.brands)]
        self.temperature = float(self.cal["temperature"])
        self.threshold = float(self.cal["threshold"])
        self.crop_px = int(self.cal["crop"])
        self.device_name = device
        self.view_weights = dict(VIEW_WEIGHTS)
        self._net = None
        self.calls = 0

    @classmethod
    def from_dir(cls, run_dir: str, device: Optional[str] = None) -> "BrandClassifier":
        """A classifier from a run folder (runs/classify-v1, runs/classify-v2): the
        brand-resnet18.pt and brand-calibration.json inside it."""
        if not os.path.isabs(run_dir):
            run_dir = os.path.join(HERE, run_dir)
        return cls(os.path.join(run_dir, "brand-resnet18.pt"), os.path.join(run_dir, "brand-calibration.json"), device)

    @property
    def run_dir(self) -> str:
        return os.path.dirname(os.path.abspath(self.weights_path))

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
        logging.getLogger(__name__).info("brand classifier on %s (%s)", dev, "requested" if self.device_name else "chosen: cuda if available")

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
        """(brand or None, brand confidence, raw calibrated probabilities over self.brands).
        The raw vector keeps the screen mass for the log; the decision is brand-only."""
        p = self.probabilities([crop])[0]
        brand, conf = self.decide(p)
        return brand, conf, p

    def decide(self, probs: Sequence[float]) -> Tuple[Optional[str], float]:
        """Brand and confidence from a probability vector under this classifier's threshold:
        the screen mass spread over the brands first, so a screen reading is unknown."""
        p = brand_mass(probs, self.brands)
        k = int(np.argmax(p))
        return (self.brands[k] if p[k] >= self.threshold else None), float(p[k])

    def screen_probability(self, probs: Sequence[float]) -> float:
        """The view's "screen" mass (0 for a five-class classifier)."""
        p = np.asarray(probs, dtype=float)
        return float(p[self.brands.index(SCREEN)]) if SCREEN in self.brands and len(p) == len(self.brands) else 0.0

    def fuse(self, views: Sequence[Sequence[float]], weights: Optional[Sequence[float]] = None,
             view_names: Optional[Sequence[str]] = None):
        """Fuse with explicit weights, or with VIEW_WEIGHTS looked up by view name."""
        if weights is None and view_names is not None:
            weights = [self.view_weights.get(n, 1.0) for n in view_names]
        return fuse(views, self.threshold, self.brands, weights)
