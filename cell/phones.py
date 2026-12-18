"""Phone stand-ins: textured USD boxes of phone size, one look per model.

Two catalogues share the `PhoneModel` type. `MODELS` here holds the eight
invented stand-ins from phase 3 (brand "other"); `cell/catalogue.py` holds
20 historic models across five brands with public dimensions, brand logos
and camera layouts (PLAN-v2 area 1). Each model has a body size, back colour
options and finish, a camera bump layout, a logo mark and bezel widths, so a
detector has something per model, and a classifier something per brand, to
learn. Small per-instance variation (colour choice and shift, wear marks,
wallpaper or an off screen) comes from a seed.

Each generated phone is a USD file with a 6-face `UsdGeom.Mesh` box, per-face
UVs, three `UsdPreviewSurface` materials (screen, back, sides) reading PNG
textures beside the file, rigid-body physics with a mass, and semantic labels
(`class` = phone, `model` = the model name). Metres, z up, origin at the body
centre, screen on +z, the +x end is the phone's top (where the cameras are).

Works with plain `pxr` and PIL; Isaac Sim is not needed to author or check
the assets. Generated files are cached per (model, seed) under
`assets/phones/<model>_s<seed>/`.
"""
import json
import math
import random
import shutil
from dataclasses import asdict, dataclass
from pathlib import Path

from PIL import Image, ImageDraw
try:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade
except ImportError:                       # ~/env_gputest has no pxr: the textures and models still work there
    Gf = Sdf = Usd = UsdGeom = UsdPhysics = UsdSemantics = UsdShade = None

ASSET_DIR = Path(__file__).resolve().parent.parent / "assets" / "phones"
TEXTURE_LONG_EDGE = 512
SIDE_TEXTURE_HEIGHT = 32
REAL_SUFFIX = "_real"                     # assets/phones/<model>_real/: textures photographed off a real phone (phones-v3.py)
TEXTURE_FACES = ("screen", "back", "sides")

# Body size limits the catalogue must respect (mm); tests check them.
LENGTH_MM = (140.0, 165.0)
WIDTH_MM = (68.0, 80.0)
THICKNESS_MM = (7.0, 9.0)
MASS_KG = (0.17, 0.23)


@dataclass(frozen=True)
class CameraBump:
    """A dark rounded rectangle on the back with lens circles.

    u, v: centre as fractions of the length (0 = bottom end, 1 = top end) and
    width (0 = one long edge, 1 = the other). du, dv: size as fractions of
    the length and width. layout: how the lenses sit inside it."""
    u: float
    v: float
    du: float
    dv: float
    lenses: int
    layout: str  # "row" (along the length), "column" (across the width), "grid", "triangle", "diagonal", "single"
    radius: float = 0.35  # corner radius as a fraction of the shorter side
    flash: str = "none"  # a small flash dot beside the bump: "none", "right" (across the width), "below" (toward the bottom end)
    lens_scale: float = 1.0  # multiplies the lens radius (pills and modules have larger lenses than the default)


@dataclass(frozen=True)
class PhoneModel:
    name: str
    size_mm: tuple  # length (x), width (y), thickness (z)
    back_colour: tuple  # linear-ish RGB 0..1
    back_roughness: float
    bump: CameraBump
    logo: str  # generic: "ring", "triangle", "bar", "diamond", "dot", "hexagon", "square", "chevron";
    #            brand marks: "apple" (bitten apple), "samsung" (wordmark bar), "google" (ring G), "motorola" (batwing)
    logo_light: bool  # light mark on the back (else dark); with back_colours the body luminance decides instead
    bezel_mm: float  # side bezel (and end bezel unless end_bezel_mm is set)
    notch: str  # "hole", "notch", "none", "hole-left", "home-round" (round home button), "home-pill", "keys" (capacitive keys)
    mass_kg: float
    # Fields with defaults, added for the brand catalogue; the eight stand-ins above use the defaults.
    brand: str = "other"  # the sort key: one of cell.catalogue.BRANDS
    year: int = 0  # release year, 0 for an invented stand-in
    label: str = ""  # display name ("iPhone 4"); empty means the name
    back_colours: tuple = ()  # colour options; the seed picks one (empty: back_colour only)
    end_bezel_mm: float = None  # bezel at the top and bottom ends (None: same as bezel_mm)
    top_panel: float = 0.0  # fraction of the length at the top end in a darker glossy panel (Pixel-style two-tone)

    @property
    def size_m(self):
        return tuple(s / 1000.0 for s in self.size_mm)

    @property
    def display_name(self):
        return self.label or self.name

    @property
    def end_bezel(self):
        return self.bezel_mm if self.end_bezel_mm is None else self.end_bezel_mm


MODELS = [
    PhoneModel("alpha", (146.7, 71.5, 7.8), (0.14, 0.15, 0.17), 0.35,
               CameraBump(0.86, 0.72, 0.17, 0.36, 3, "triangle"), "ring", True, 2.5, "hole", 0.172),
    PhoneModel("bravo", (160.8, 78.1, 7.7), (0.62, 0.72, 0.85), 0.30,
               CameraBump(0.85, 0.78, 0.22, 0.20, 2, "row"), "triangle", False, 2.0, "notch", 0.221),
    PhoneModel("charlie", (151.0, 71.0, 8.3), (0.16, 0.32, 0.24), 0.55,
               CameraBump(0.88, 0.50, 0.10, 0.92, 3, "column", 0.5), "bar", True, 3.0, "hole-left", 0.195),
    PhoneModel("delta", (158.0, 73.5, 8.9), (0.92, 0.92, 0.90), 0.40,
               CameraBump(0.82, 0.50, 0.22, 0.48, 4, "grid", 1.0), "diamond", False, 2.5, "none", 0.205),
    PhoneModel("echo", (140.5, 68.5, 7.2), (0.68, 0.14, 0.16), 0.30,
               CameraBump(0.88, 0.80, 0.12, 0.24, 1, "single"), "ring", True, 4.0, "hole", 0.170),
    PhoneModel("foxtrot", (164.5, 79.5, 8.6), (0.05, 0.05, 0.06), 0.60,
               CameraBump(0.85, 0.22, 0.24, 0.20, 2, "row", 0.5), "hexagon", True, 2.0, "notch", 0.228),
    PhoneModel("golf", (155.0, 75.0, 8.0), (0.68, 0.62, 0.82), 0.45,
               CameraBump(0.86, 0.74, 0.18, 0.38, 4, "grid"), "square", False, 3.0, "hole", 0.190),
    PhoneModel("hotel", (148.0, 70.0, 7.5), (0.80, 0.68, 0.46), 0.35,
               CameraBump(0.88, 0.50, 0.12, 0.56, 2, "column", 0.5), "chevron", False, 3.5, "none", 0.178),
]
MODEL_BY_NAME = {m.name: m for m in MODELS}


def get_model(model, asset_dir=None):
    """A PhoneModel from a PhoneModel or a name, looked up in MODELS, then cell.catalogue.CATALOGUE,
    then the model.json of a real-texture folder (a photographed phone of unknown brand, real_<n>)."""
    if isinstance(model, PhoneModel):
        return model
    if model in MODEL_BY_NAME:
        return MODEL_BY_NAME[model]
    from cell import catalogue  # the catalogue imports PhoneModel from here, so import lazily
    if model in catalogue.CATALOGUE_BY_NAME:
        return catalogue.CATALOGUE_BY_NAME[model]
    real = load_real_model(model, asset_dir)
    if real is not None:
        return real
    raise KeyError(f"no phone model named {model!r}")


def real_dir(model, asset_dir=None):
    """The folder of a model's real textures, assets/phones/<name>_real/ (may not exist)."""
    name = model.name if isinstance(model, PhoneModel) else str(model)
    return Path(asset_dir or ASSET_DIR) / f"{name}{REAL_SUFFIX}"


def real_faces(model, asset_dir=None):
    """Which of screen, back and sides have a photographed texture file for this model."""
    d = real_dir(model, asset_dir)
    return tuple(f for f in TEXTURE_FACES if (d / f"{f}.png").exists())


def real_models(asset_dir=None):
    """Names of every model with at least one photographed face under the asset folder."""
    root = Path(asset_dir or ASSET_DIR)
    if not root.exists():
        return []
    return sorted(p.name[:-len(REAL_SUFFIX)] for p in root.iterdir()
                  if p.is_dir() and p.name.endswith(REAL_SUFFIX) and real_faces(p.name[:-len(REAL_SUFFIX)], asset_dir))


def generic_model(name, length_mm, width_mm, thickness_mm=8.0, back_colour=(0.12, 0.12, 0.14), brand="other", label=""):
    """A plain PhoneModel for a photographed phone of unknown brand: measured size, the back's
    colour, a dark mark and a single lens so the generated faces (for whatever was not
    photographed) look like a phone. Mass from a typical density (about 0.175 kg per 150 mm)."""
    L, W, T = float(length_mm), float(width_mm), float(thickness_mm)
    return PhoneModel(name=name, size_mm=(L, W, T), back_colour=tuple(float(c) for c in back_colour), back_roughness=0.4,
                      bump=CameraBump(0.9, 0.8, 0.08, 0.16, 1, "single"), logo="ring", logo_light=sum(back_colour) < 1.5,
                      bezel_mm=3.0, notch="none", mass_kg=round(0.175 * L / 150.0, 3), brand=brand, label=label or name)


def save_real_model(model, asset_dir=None):
    """Write a model's fields to its real-texture folder's model.json (for real_<n> models,
    which no catalogue holds); returns the path."""
    d = real_dir(model, asset_dir)
    d.mkdir(parents=True, exist_ok=True)
    p = d / "model.json"
    with open(p, "w") as fh:
        json.dump(asdict(model), fh, indent=1)
    return p


def load_real_model(name, asset_dir=None):
    """The PhoneModel saved by save_real_model under assets/phones/<name>_real/, or None."""
    p = real_dir(name, asset_dir) / "model.json"
    if not p.exists():
        return None
    with open(p) as fh:
        d = json.load(fh)
    d["bump"] = CameraBump(**d["bump"])
    for k in ("size_mm", "back_colour"):
        d[k] = tuple(d[k])
    d["back_colours"] = tuple(tuple(c) for c in d.get("back_colours", ()))
    return PhoneModel(**d)


def all_models():
    """The eight stand-ins followed by the 20 catalogue models."""
    from cell import catalogue
    return list(MODELS) + list(catalogue.CATALOGUE)


def models_by_brand(models=None):
    """{brand: [PhoneModel, ...]} over the catalogue (default) or the given models, brands in BRANDS order."""
    from cell import catalogue
    models = list(catalogue.CATALOGUE) if models is None else [get_model(m) for m in models]
    out = {b: [] for b in catalogue.BRANDS}
    for m in models:
        out.setdefault(m.brand, []).append(m)
    return out


# --- Textures -------------------------------------------------------------------

def _rgb8(rgb):
    return tuple(max(0, min(255, int(round(c * 255)))) for c in rgb)


def _shift(rgb, rng, amount=0.05):
    return tuple(max(0.0, min(1.0, c + rng.uniform(-amount, amount))) for c in rgb)


def _texture_size(model):
    L, W, _ = model.size_mm
    return TEXTURE_LONG_EDGE, max(8, int(round(TEXTURE_LONG_EDGE * W / L)))


def _px_per_mm(model):
    return TEXTURE_LONG_EDGE / model.size_mm[0]


def _wallpaper(size, rng):
    """A simple randomised wallpaper: two-colour gradient with a few shapes."""
    w, h = size
    a = tuple(rng.randint(10, 200) for _ in range(3))
    b = tuple(rng.randint(40, 255) for _ in range(3))
    img = Image.new("RGB", size)
    px = img.load()
    direction = rng.choice(("x", "y", "diag"))
    for y in range(h):
        for x in range(w):
            f = {"x": x / max(1, w - 1), "y": y / max(1, h - 1),
                 "diag": (x / max(1, w - 1) + y / max(1, h - 1)) / 2}[direction]
            px[x, y] = tuple(int(a[i] * (1 - f) + b[i] * f) for i in range(3))
    draw = ImageDraw.Draw(img, "RGBA")
    for _ in range(rng.randint(2, 6)):
        cx, cy, r = rng.randint(0, w), rng.randint(0, h), rng.randint(h // 8, h // 2)
        col = tuple(rng.randint(0, 255) for _ in range(3)) + (rng.randint(60, 160),)
        if rng.random() < 0.5:
            draw.ellipse((cx - r, cy - r, cx + r, cy + r), fill=col)
        else:
            draw.rectangle((cx - r, cy - r, cx + r, cy + r), fill=col)
    if rng.random() < 0.6:  # an icon grid, four rows across the width
        n_rows, n_cols = 4, rng.randint(4, 6)
        cell = h / (n_rows + 1)
        icon = int(cell * 0.68)
        x0 = w * 0.1
        for r in range(n_rows):
            for c in range(n_cols):
                x = int(x0 + c * cell * 1.15)
                y = int(cell * 0.6 + r * cell)
                if x + icon > w * 0.9:
                    continue
                col = tuple(rng.randint(30, 255) for _ in range(3)) + (230,)
                draw.rounded_rectangle((x, y, x + icon, y + icon), radius=icon // 4, fill=col)
    return img


def _draw_screen(model, rng):
    """Screen face: bezel, display (wallpaper or off), notch or punch hole at the top (+x, right)."""
    w, h = _texture_size(model)
    ppm = _px_per_mm(model)
    bezel = max(2, int(round(model.bezel_mm * ppm)))
    end = max(2, int(round(model.end_bezel * ppm)))
    img = Image.new("RGB", (w, h), (6, 6, 8))
    draw = ImageDraw.Draw(img)
    # bezel ring in a near-black that varies a little per model; a light-bodied phone with
    # home-button era bezels had a white front, so follow the body there
    frame_col = _rgb8(tuple(min(1.0, c * 0.25 + 0.02) for c in model.back_colour))
    light_front = model.notch in ("home-round", "home-pill") and sum(model.back_colour) > 2.2
    if light_front:
        frame_col = _rgb8(tuple(min(1.0, c * 0.9 + 0.05) for c in model.back_colour))
    draw.rectangle((0, 0, w - 1, h - 1), fill=frame_col)
    inner = (end, bezel, w - 1 - end, h - 1 - bezel)
    screen_on = rng.random() < 0.6
    if screen_on:
        wall = _wallpaper((inner[2] - inner[0] + 1, inner[3] - inner[1] + 1), rng)
        img.paste(wall, (inner[0], inner[1]))
    else:
        off = tuple(rng.randint(4, 14) for _ in range(3))
        draw.rounded_rectangle(inner, radius=int(4 * ppm), fill=off)
    draw = ImageDraw.Draw(img, "RGBA")
    # notch / punch hole at the top end (right of the image)
    hole_r = int(1.8 * ppm)
    if model.notch == "hole":
        cx, cy = w - bezel - int(5 * ppm), h // 2
        draw.ellipse((cx - hole_r, cy - hole_r, cx + hole_r, cy + hole_r), fill=(0, 0, 0, 255))
    elif model.notch == "hole-left":
        cx, cy = w - bezel - int(5 * ppm), bezel + int(6 * ppm)
        draw.ellipse((cx - hole_r, cy - hole_r, cx + hole_r, cy + hole_r), fill=(0, 0, 0, 255))
    elif model.notch == "notch":
        nw, nh = int(5 * ppm), int(26 * ppm)
        draw.rounded_rectangle((w - bezel - nw, h // 2 - nh // 2, w - 1, h // 2 + nh // 2),
                               radius=nw // 2, fill=frame_col + (255,))
    elif model.notch in ("home-round", "home-pill", "keys"):
        # home-button era: an earpiece slot in the top bezel and a button or keys in the bottom one
        dark = (20, 20, 22, 255) if light_front else (70, 70, 74, 255)
        sw, sh = int(1.5 * ppm), int(12 * ppm)
        draw.rounded_rectangle((w - end // 2 - sw // 2, h // 2 - sh // 2, w - end // 2 + sw // 2, h // 2 + sh // 2),
                               radius=sw // 2, fill=dark)
        bx = end // 2
        if model.notch == "home-round":
            r = int(5.5 * ppm)
            draw.ellipse((bx - r, h // 2 - r, bx + r, h // 2 + r), fill=dark, outline=(120, 120, 124, 255), width=1)
            r2 = int(2.6 * ppm)
            draw.rounded_rectangle((bx - r2, h // 2 - r2, bx + r2, h // 2 + r2), radius=r2 // 3,
                                   outline=(120, 120, 124, 255), width=1)
        elif model.notch == "home-pill":
            pw, ph = int(3.2 * ppm), int(10 * ppm)
            draw.rounded_rectangle((bx - pw // 2, h // 2 - ph // 2, bx + pw // 2, h // 2 + ph // 2),
                                   radius=pw // 2, fill=dark, outline=(120, 120, 124, 255), width=1)
            for ky in (h // 2 - int(16 * ppm), h // 2 + int(16 * ppm)):  # capacitive keys either side
                kr = int(1.2 * ppm)
                draw.ellipse((bx - kr, ky - kr, bx + kr, ky + kr), fill=(110, 110, 114, 255))
        else:
            for ky in (h // 2 - int(14 * ppm), h // 2, h // 2 + int(14 * ppm)):
                kr = int(1.4 * ppm)
                draw.ellipse((bx - kr, ky - kr, bx + kr, ky + kr), fill=(110, 110, 114, 255))
    # a faint smudge or two on glossy glass
    for _ in range(rng.randint(0, 3)):
        cx, cy = rng.randint(bezel, w - bezel), rng.randint(bezel, h - bezel)
        rx, ry = rng.randint(int(4 * ppm), int(14 * ppm)), rng.randint(int(3 * ppm), int(8 * ppm))
        draw.ellipse((cx - rx, cy - ry, cx + rx, cy + ry), fill=(255, 255, 255, rng.randint(6, 18)))
    return img


def _lens_centres(bump, box, lens_r):
    """Lens centres inside the bump box for its layout."""
    x0, y0, x1, y1 = box
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    n = bump.lenses
    if n == 1 or bump.layout == "single":
        return [(cx, cy)]
    if bump.layout == "row":
        xs = [x0 + (x1 - x0) * (i + 1) / (n + 1) for i in range(n)]
        return [(x, cy) for x in xs]
    if bump.layout == "column":
        ys = [y0 + (y1 - y0) * (i + 1) / (n + 1) for i in range(n)]
        return [(cx, y) for y in ys]
    if bump.layout == "triangle":
        d = lens_r * 1.6
        return [(cx - d, cy - d), (cx - d, cy + d), (cx + d, cy)][:n]
    if bump.layout == "grid":
        d = lens_r * 1.5
        return [(cx - d, cy - d), (cx + d, cy - d), (cx - d, cy + d), (cx + d, cy + d)][:n]
    if bump.layout == "diagonal":
        d = lens_r * 1.3
        return [(cx - d, cy + d), (cx + d, cy - d)][:n]
    raise ValueError(bump.layout)


def _glyph(cx, cy, r, up, right):
    """Image point of a glyph coordinate given in the phone's upright frame (seen from the back,
    top end up): up runs to the phone's top end (+x, image right), right to image +y."""
    return (cx + up * r, cy + right * r)


def _draw_logo(draw, kind, cx, cy, r, col, bg=None):
    """A logo mark centred on (cx, cy) with half-size r. `bg` is the body colour the
    brand marks cut into (the apple's bite, the letter gaps, the batwing)."""
    bg = bg if bg is not None else (0, 0, 0, 255)
    if kind == "apple":
        # a bitten apple: round body, dent at the top, bite on the right, leaf over the dent
        draw.ellipse((cx - r * 0.95, cy - r * 0.95, cx + r * 0.95, cy + r * 0.95), fill=col)
        dx, dy = _glyph(cx, cy, r, 0.95, 0.0)
        draw.ellipse((dx - r * 0.3, dy - r * 0.3, dx + r * 0.3, dy + r * 0.3), fill=bg)
        bx, by = _glyph(cx, cy, r, 0.15, 1.05)
        draw.ellipse((bx - r * 0.42, by - r * 0.42, bx + r * 0.42, by + r * 0.42), fill=bg)
        lx, ly = _glyph(cx, cy, r, 1.15, -0.25)
        draw.ellipse((lx - r * 0.22, ly - r * 0.4, lx + r * 0.22, ly + r * 0.4), fill=col)
    elif kind == "samsung":
        # a wordmark: a bar across the width with gaps that read as seven letters
        half_len, half_th = r * 1.9, r * 0.32
        draw.rounded_rectangle((cx - half_th, cy - half_len, cx + half_th, cy + half_len),
                               radius=int(half_th), fill=col)
        gap = max(1, int(r * 0.12))
        for i in range(1, 7):
            gy = cy - half_len + 2 * half_len * i / 7
            draw.rectangle((cx - half_th, gy - gap / 2, cx + half_th, gy + gap / 2), fill=bg)
    elif kind == "google":
        # a ring G: a ring open toward the phone's right, with a bar from the opening to the centre
        wdt = max(2, int(r * 0.3))
        draw.arc((cx - r, cy - r, cx + r, cy + r), start=120, end=60, fill=col, width=wdt)
        ex, ey = _glyph(cx, cy, r, math.cos(math.radians(60)), math.sin(math.radians(60)))
        draw.line([(ex, ey), (ex, cy)], fill=col, width=wdt)
    elif kind == "motorola":
        # a batwing in a circle: filled disc with an M cut out
        draw.ellipse((cx - r, cy - r, cx + r, cy + r), fill=col)
        m = [(-0.6, -0.42), (0.35, -0.42), (0.0, 0.0), (0.35, 0.42), (-0.6, 0.42),
             (-0.6, 0.2), (0.0, 0.2), (-0.32, 0.0), (0.0, -0.2), (-0.6, -0.2)]
        draw.polygon([_glyph(cx, cy, r, u, v) for u, v in m], fill=bg)
    elif kind == "ring":
        draw.ellipse((cx - r, cy - r, cx + r, cy + r), outline=col, width=max(2, r // 4))
    elif kind == "dot":
        draw.ellipse((cx - r, cy - r, cx + r, cy + r), fill=col)
    elif kind == "triangle":
        draw.polygon([(cx + r, cy), (cx - r * 0.8, cy - r * 0.9), (cx - r * 0.8, cy + r * 0.9)], fill=col)
    elif kind == "bar":
        draw.rounded_rectangle((cx - r * 1.8, cy - r * 0.35, cx + r * 1.8, cy + r * 0.35),
                               radius=int(r * 0.3), fill=col)
    elif kind == "diamond":
        draw.polygon([(cx + r, cy), (cx, cy - r), (cx - r, cy), (cx, cy + r)], fill=col)
    elif kind == "hexagon":
        pts = [(cx + r * math.cos(math.radians(60 * i)), cy + r * math.sin(math.radians(60 * i)))
               for i in range(6)]
        draw.polygon(pts, outline=col, width=max(2, r // 4))
    elif kind == "square":
        draw.rectangle((cx - r * 0.8, cy - r * 0.8, cx + r * 0.8, cy + r * 0.8), fill=col)
    elif kind == "chevron":
        wdt = max(2, r // 3)
        draw.line([(cx - r, cy - r), (cx + r * 0.2, cy), (cx - r, cy + r)], fill=col, width=wdt)
        draw.line([(cx - r * 0.2, cy - r), (cx + r, cy), (cx - r * 0.2, cy + r)], fill=col, width=wdt)
    else:
        raise ValueError(kind)


def _draw_back(model, rng):
    """Back face: body colour (shifted a little), camera bump with lenses, logo, wear."""
    w, h = _texture_size(model)
    ppm = _px_per_mm(model)
    base = rng.choice(model.back_colours) if model.back_colours else model.back_colour
    body = _rgb8(_shift(base, rng, 0.04))
    img = Image.new("RGB", (w, h), body)
    draw = ImageDraw.Draw(img, "RGBA")
    if model.top_panel > 0:  # two-tone back: a darker glossy panel at the top end
        px0 = int(w * (1.0 - model.top_panel))
        panel = tuple(int(c * 0.72) for c in body)
        draw.rectangle((px0, 0, w - 1, h - 1), fill=panel + (255,))
        draw.line([(px0, 0), (px0, h - 1)], fill=(255, 255, 255, 50), width=1)
        draw.line([(px0 + int(2 * ppm), int(2 * ppm)), (w - int(2 * ppm), int(2 * ppm))],
                  fill=(255, 255, 255, 28), width=max(1, int(0.8 * ppm)))
    # faint edge darkening so the back is not a flat fill
    edge = int(1.5 * ppm)
    draw.rectangle((0, 0, w - 1, h - 1), outline=(0, 0, 0, 60), width=edge)
    # camera bump: u along the length (image x), v across the width (image y, 0 at the bottom)
    b = model.bump
    bw, bh = b.du * w, b.dv * h
    cx, cy = b.u * w, (1.0 - b.v) * h
    box = (cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2)
    rad = int(b.radius * min(bw, bh) / 2)
    dark = tuple(int(c * 0.3) for c in body[:3])
    draw.rounded_rectangle(box, radius=rad, fill=dark + (255,), outline=(255, 255, 255, 40), width=2)
    lens_r = int(min(bw, bh) * (0.3 if b.lenses == 1 else 0.19) * b.lens_scale)
    if b.flash != "none":  # a small flash window beside the bump
        fr = int(1.8 * ppm)
        if b.flash == "right":
            fx, fy = cx, box[3] + fr + int(1.5 * ppm)
        else:
            fx, fy = box[0] - fr - int(1.5 * ppm), cy
        draw.ellipse((fx - fr, fy - fr, fx + fr, fy + fr), fill=(235, 225, 190, 255), outline=(60, 60, 60, 255), width=1)
    for lx, ly in _lens_centres(b, box, lens_r):
        draw.ellipse((lx - lens_r, ly - lens_r, lx + lens_r, ly + lens_r), fill=(12, 12, 16, 255),
                     outline=(170, 170, 180, 255), width=max(1, lens_r // 5))
        gr = max(1, lens_r // 3)
        draw.ellipse((lx - gr, ly - gr, lx + gr, ly + gr), fill=(60, 70, 110, 255))
    # logo at the centre of the length, slightly below the bump
    lum = 0.299 * body[0] + 0.587 * body[1] + 0.114 * body[2]
    logo_light = (lum < 140) if model.back_colours else model.logo_light
    logo_col = (235, 235, 235, 255) if logo_light else (25, 25, 28, 255)
    if logo_light and lum > 200:
        logo_col = (120, 120, 125, 255)
    _draw_logo(draw, model.logo, int(w * 0.5), int(h * 0.5), int(6 * ppm), logo_col, bg=body + (255,))
    # wear: a few thin light scratches and corner scuffs
    for _ in range(rng.randint(0, 8)):
        x, y = rng.randint(0, w), rng.randint(0, h)
        ang, ln = rng.uniform(0, math.pi), rng.randint(int(3 * ppm), int(25 * ppm))
        draw.line([(x, y), (x + ln * math.cos(ang), y + ln * math.sin(ang))],
                  fill=(255, 255, 255, rng.randint(25, 70)), width=1)
    for _ in range(rng.randint(0, 3)):
        corner = rng.choice([(0, 0), (w, 0), (0, h), (w, h)])
        r = rng.randint(int(2 * ppm), int(6 * ppm))
        draw.ellipse((corner[0] - r, corner[1] - r, corner[0] + r, corner[1] + r),
                     fill=(200, 200, 200, rng.randint(30, 80)))
    return img


def _draw_sides(model, rng, body=None):
    """Side band: darker body colour, a seam line, power and volume buttons. `body` (RGB 0..1)
    replaces the model's colour: the rail colour read off a photographed back."""
    w, h = TEXTURE_LONG_EDGE, SIDE_TEXTURE_HEIGHT
    body = _shift(model.back_colour, rng, 0.03) if body is None else tuple(float(c) for c in body)
    rail = _rgb8(tuple(c * 0.75 + 0.03 for c in body))
    img = Image.new("RGB", (w, h), rail)
    draw = ImageDraw.Draw(img, "RGBA")
    draw.line([(0, h // 2), (w, h // 2)], fill=(0, 0, 0, 90), width=1)
    btn = _rgb8(tuple(c * 0.6 for c in body))
    # power button near the top (right), volume rocker a little lower
    draw.rounded_rectangle((int(w * 0.70), h // 4, int(w * 0.76), 3 * h // 4), radius=h // 8, fill=btn)
    draw.rounded_rectangle((int(w * 0.56), h // 4, int(w * 0.66), 3 * h // 4), radius=h // 8, fill=btn)
    # antenna lines
    for u in (0.12, 0.88):
        draw.line([(int(w * u), 0), (int(w * u), h)], fill=(255, 255, 255, 70), width=1)
    return img


def make_textures(model, seed, out_dir, keep=()):
    """Write screen, back and side PNGs for a (model, seed); returns {face: Path}. Faces named
    in `keep` that already exist in out_dir are left as they are (photographed textures)."""
    model = get_model(model)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    rng = random.Random(f"{model.name}:{seed}")
    paths = {}
    for face, fn in (("screen", _draw_screen), ("back", _draw_back), ("sides", _draw_sides)):
        img = fn(model, rng)                      # always drawn, so the rng sequence (and the generated look) is unchanged
        p = out_dir / f"{face}.png"
        if not (face in keep and p.exists()):
            img.save(p, optimize=True)
        paths[face] = p
    return paths


def sides_texture(model, body_rgb, out_path):
    """A side band in a given body colour (RGB 0..1), for a photographed back; returns the path."""
    img = _draw_sides(get_model(model), random.Random(f"{getattr(model, 'name', model)}:sides"), body=body_rgb)
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    img.save(out_path, optimize=True)
    return out_path


# --- USD --------------------------------------------------------------------------

# Box faces: (vertex indices counter-clockwise from outside, outward normal).
_FACES = [
    ((4, 5, 6, 7), (0, 0, 1)),    # +z screen
    ((0, 3, 2, 1), (0, 0, -1)),   # -z back
    ((1, 2, 6, 5), (1, 0, 0)),    # +x top end
    ((0, 4, 7, 3), (-1, 0, 0)),   # -x bottom end
    ((2, 3, 7, 6), (0, 1, 0)),    # +y
    ((0, 1, 5, 4), (0, -1, 0)),   # -y
]
FACE_SCREEN, FACE_BACK, FACES_SIDE = 0, 1, (2, 3, 4, 5)


def box_points(size_m):
    hx, hy, hz = (s / 2 for s in size_m)
    return [Gf.Vec3f(-hx, -hy, -hz), Gf.Vec3f(hx, -hy, -hz), Gf.Vec3f(hx, hy, -hz), Gf.Vec3f(-hx, hy, -hz),
            Gf.Vec3f(-hx, -hy, hz), Gf.Vec3f(hx, -hy, hz), Gf.Vec3f(hx, hy, hz), Gf.Vec3f(-hx, hy, hz)]


def face_uv(point, normal, size_m):
    """UV of a box corner on the face with this outward normal.

    s runs to the right and t up for a viewer outside the face with z up
    (for the two z faces, with +x to the right), so a texture's right edge is
    the phone's top end on both the screen and the back and neither is mirrored."""
    L, W, T = size_m
    x, y, z = point
    nx, ny, nz = normal
    if nz > 0:
        return Gf.Vec2f(x / L + 0.5, y / W + 0.5)
    if nz < 0:
        return Gf.Vec2f(x / L + 0.5, 0.5 - y / W)
    if nx > 0:
        return Gf.Vec2f(y / W + 0.5, z / T + 0.5)
    if nx < 0:
        return Gf.Vec2f(0.5 - y / W, z / T + 0.5)
    if ny > 0:
        return Gf.Vec2f(0.5 - x / L, z / T + 0.5)
    return Gf.Vec2f(x / L + 0.5, z / T + 0.5)


def _preview_material(stage, path, texture_rel, roughness, metallic=0.0):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    shader.CreateInput("specular", Sdf.ValueTypeNames.Float).Set(0.5)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")

    reader = UsdShade.Shader.Define(stage, path + "/st_reader")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)

    tex = UsdShade.Shader.Define(stage, path + "/texture")
    tex.CreateIdAttr("UsdUVTexture")
    tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(texture_rel))
    tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
    tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
    tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
    tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
    return mat


def write_phone_usd(model, seed, out_path, textures=None, real_texture=None):
    """Write one phone as a USD file. Textures are made beside it unless given. `real_texture`
    names a folder of photographed faces (screen.png, back.png, sides.png; any subset): those
    files are used (copied beside the USD when the folder is another), the missing faces are
    generated for the seed, and the prim records which faces are real in `phone:realFaces`.
    The generated path (real_texture None) is unchanged."""
    model = get_model(model)
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    real = ()
    if real_texture is not None:
        src = Path(real_texture)
        real = tuple(f for f in TEXTURE_FACES if (src / f"{f}.png").exists())
        if not real:
            raise FileNotFoundError(f"no screen.png, back.png or sides.png under {src}")
        for f in real:
            if (src / f"{f}.png").resolve() != (out_path.parent / f"{f}.png").resolve():
                shutil.copyfile(src / f"{f}.png", out_path.parent / f"{f}.png")
        textures = make_textures(model, seed, out_path.parent, keep=real)
    if textures is None:
        textures = make_textures(model, seed, out_path.parent)
    size = model.size_m

    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    root = UsdGeom.Xform.Define(stage, "/phone")
    stage.SetDefaultPrim(root.GetPrim())
    prim = root.GetPrim()
    prim.CreateAttribute("phone:model", Sdf.ValueTypeNames.String).Set(model.name)
    prim.CreateAttribute("phone:seed", Sdf.ValueTypeNames.Int).Set(int(seed))
    prim.CreateAttribute("phone:size", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*size))
    prim.CreateAttribute("phone:realFaces", Sdf.ValueTypeNames.StringArray).Set(list(real))

    # semantics
    UsdSemantics.LabelsAPI.Apply(prim, "class").GetLabelsAttr().Set(["phone"])
    UsdSemantics.LabelsAPI.Apply(prim, "model").GetLabelsAttr().Set([model.name])

    # physics on the root: rigid body with mass; collision on the mesh as a box
    UsdPhysics.RigidBodyAPI.Apply(prim)
    mass = UsdPhysics.MassAPI.Apply(prim)
    mass.CreateMassAttr(float(model.mass_kg))

    # the box mesh
    mesh = UsdGeom.Mesh.Define(stage, "/phone/body")
    pts = box_points(size)
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr([4] * len(_FACES))
    mesh.CreateFaceVertexIndicesAttr([i for face, _ in _FACES for i in face])
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateDoubleSidedAttr(False)
    normals = [Gf.Vec3f(*n) for _, n in _FACES for _ in range(4)]
    mesh.CreateNormalsAttr(normals)
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
    uvs = [face_uv(pts[i], n, size) for face, n in _FACES for i in face]
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                 UsdGeom.Tokens.faceVarying)
    st.Set(uvs)
    hx, hy, hz = (s / 2 for s in size)
    mesh.CreateExtentAttr([Gf.Vec3f(-hx, -hy, -hz), Gf.Vec3f(hx, hy, hz)])
    mesh.CreateDisplayColorAttr([Gf.Vec3f(*model.back_colour)])
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("boundingCube")

    # materials, bound through material-binding subsets
    rel = {k: "./" + Path(v).name for k, v in textures.items()}
    mats = {
        "screen": _preview_material(stage, "/phone/Looks/screen", rel["screen"], 0.1),
        "back": _preview_material(stage, "/phone/Looks/back", rel["back"], model.back_roughness),
        "sides": _preview_material(stage, "/phone/Looks/sides", rel["sides"], 0.7),
    }
    subsets = {"screen": [FACE_SCREEN], "back": [FACE_BACK], "sides": list(FACES_SIDE)}
    for name, faces in subsets.items():
        sub = UsdGeom.Subset.CreateGeomSubset(mesh, name, UsdGeom.Tokens.face, faces,
                                              "materialBind", UsdGeom.Tokens.partition)
        UsdShade.MaterialBindingAPI.Apply(sub.GetPrim()).Bind(mats[name])

    # a physics material so the pile settles like phones, not rubber balls
    pmat = UsdShade.Material.Define(stage, "/phone/Looks/physics")
    pm = UsdPhysics.MaterialAPI.Apply(pmat.GetPrim())
    pm.CreateStaticFrictionAttr(0.5)
    pm.CreateDynamicFrictionAttr(0.4)
    pm.CreateRestitutionAttr(0.05)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(pmat, materialPurpose="physics")

    stage.GetRootLayer().Save()
    return out_path


def asset_path(model, seed, asset_dir=None, real_texture=False):
    model = get_model(model, asset_dir)
    if real_texture:
        return real_dir(model, asset_dir) / "phone.usda"
    return Path(asset_dir or ASSET_DIR) / f"{model.name}_s{int(seed)}" / "phone.usda"


def ensure_asset(model, seed, asset_dir=None, real_texture=False):
    """Generate the (model, seed) asset if it is not cached; returns its path. With
    `real_texture` the asset is assets/phones/<model>_real/phone.usda, built once from the
    photographed faces in that folder (the missing ones generated for the seed); the
    generated per-seed assets are untouched."""
    model = get_model(model, asset_dir)
    path = asset_path(model, seed, asset_dir, real_texture)
    if not path.exists():
        write_phone_usd(model, seed, path, real_texture=path.parent if real_texture else None)
    return path


def pose_rotation(yaw_deg, face_up=True):
    """Rotation for a phone at a yaw; face down flips it 180 deg about x first."""
    rot = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(yaw_deg))
    if not face_up:
        rot = Gf.Rotation(Gf.Vec3d(1, 0, 0), 180.0) * rot
    return rot


def spawn_phone(stage, path, model, position, yaw_deg=0.0, face_up=True, seed=None, asset_dir=None, real_texture=False, rotation=None):
    """Reference a generated phone into `stage` at `path`, posed; returns the prim.

    `position` is the body centre in metres. Face down = rotated 180 deg
    about x, so the screen looks at -z and the top end stays at +x
    (then yawed). `seed` picks the instance look (default 0); `real_texture`
    uses the model's photographed faces (ensure_asset)."""
    model = get_model(model, asset_dir)
    seed = 0 if seed is None else int(seed)
    usd = ensure_asset(model, seed, asset_dir, real_texture)
    prim = stage.DefinePrim(path, "Xform")
    prim.GetReferences().AddReference(str(usd.resolve()))
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*position))
    q = (rotation if rotation is not None else pose_rotation(yaw_deg, face_up)).GetQuat()
    xf.AddOrientOp().Set(Gf.Quatf(q.GetReal(), Gf.Vec3f(*q.GetImaginary())))
    prim.CreateAttribute("phone:faceUp", Sdf.ValueTypeNames.Bool).Set(bool(face_up))
    prim.CreateAttribute("phone:yaw", Sdf.ValueTypeNames.Float).Set(float(yaw_deg))
    return prim


def _randint(rng, lo, hi):
    """Inclusive random int from a numpy Generator or a random.Random."""
    if hasattr(rng, "integers"):
        return int(rng.integers(lo, hi + 1))
    return rng.randint(lo, hi)


def random_pile(stage, n, patch_m, rng, prefix="/World/phones", centre=(0.0, 0.0), table_z=0.0,
                seeds=(0, 1, 2), models=None, drop_m=0.03, asset_dir=None, real_texture=False, each=False, dz=0.012):
    """Scatter n phones over a square patch of side patch_m, a few centimetres up.

    With each=True the models are used in the given order (models[i % len]) instead of at random.
    Random model, seed, yaw and face up or down. Each later phone starts a
    little higher than the one before so stacked drops do not start
    interpenetrating; physics settles them. Returns the list of prims."""
    models = [get_model(m, asset_dir) for m in (models or MODELS)]
    stage.DefinePrim(prefix, "Xform")
    prims = []
    half = patch_m / 2
    for i in range(n):
        model = models[i % len(models)] if each else models[_randint(rng, 0, len(models) - 1)]
        seed = seeds[_randint(rng, 0, len(seeds) - 1)]
        x = centre[0] + float(rng.uniform(-half, half))
        y = centre[1] + float(rng.uniform(-half, half))
        z = table_z + model.size_m[2] / 2 + drop_m + i * dz
        yaw = float(rng.uniform(0.0, 360.0))
        face_up = bool(rng.uniform(0.0, 1.0) < 0.5)
        prims.append(spawn_phone(stage, f"{prefix}/phone_{i:02d}", model, (x, y, z), yaw, face_up,
                                 seed, asset_dir, real_texture))
    return prims


def random_rotation(rng):
    """A uniformly random 3D orientation (unit quaternion from four normals)."""
    v = [float(rng.normal()) for _ in range(4)]
    n = math.sqrt(sum(a * a for a in v)) or 1.0
    v = [a / n for a in v]
    return Gf.Rotation(Gf.Quatd(v[0], Gf.Vec3d(v[1], v[2], v[3])))


def model_list(n, names, rng):
    """n model names: every name n // len(names) times, the remainder drawn without replacement, shuffled."""
    names = list(names)
    out = names * (n // len(names))
    rest = list(names)
    rng.shuffle(rest)
    out += rest[:n % len(names)]
    rng.shuffle(out)
    return out


PILE_KINDS = ("default", "each", "high", "scattered", "dumped")
# The scattered patch is a square around the pile centre (directly under cam1, layout of 2026-12-18, so
# (0, 0.457)): half 0.23 m keeps its near edge 0.227 m from the base (outside the 0.20 m keep-out), its
# farthest corner at 0.724 m (within the 0.80 m reach) and the whole patch inside cam1's footprint.
SCATTER_SIZE = 0.46
HIGH_SIZE = 0.18


def pile_by_kind(stage, kind, n, rng, models, centre, patch_m, prefix="/World/phones", table_z=0.0, asset_dir=None):
    """Build the pile for a recorder kind and return (prims, centre used). `models` is the catalogue's
    name list; n above len(models) cycles through them with repeats.
      default    random models (with replacement) over patch_m, small drops (the original pile)
      each       the models in shuffled order (cycled for n > len), over patch_m
      high       a small patch (0.18 m), phones released one above the other every 25 mm: a mound
      scattered  spread over a 0.46 m in-reach patch around `centre` with centres at least 0.12 m apart
      dumped     a loose column 0.25 m and up above a point near the centre, random 3D orientations"""
    names = list(models)
    if kind == "default":
        return random_pile(stage, n, patch_m, rng, prefix, centre, table_z, models=names, asset_dir=asset_dir), centre
    order = model_list(n, names, rng)
    if kind == "each":
        return random_pile(stage, n, patch_m, rng, prefix, centre, table_z, models=order, each=True, asset_dir=asset_dir), centre
    if kind == "high":
        return random_pile(stage, n, HIGH_SIZE, rng, prefix, centre, table_z, models=order, each=True, drop_m=0.03,
                           asset_dir=asset_dir, dz=0.025), centre
    stage.DefinePrim(prefix, "Xform")
    prims = []
    if kind == "scattered":
        c, half = tuple(centre), SCATTER_SIZE / 2
        pts, min_d = [], 0.12
        for i in range(n):
            for attempt in range(400):
                x, y = c[0] + float(rng.uniform(-half, half)), c[1] + float(rng.uniform(-half, half))
                if all(math.hypot(x - a, y - b) >= min_d for a, b in pts):
                    break
                if attempt % 100 == 99:
                    min_d *= 0.9
            pts.append((x, y))
            m = get_model(order[i], asset_dir)
            prims.append(spawn_phone(stage, f"{prefix}/phone_{i:02d}", m, (x, y, table_z + m.size_m[2] / 2 + 0.01),
                                     float(rng.uniform(0, 360)), bool(rng.uniform(0, 1) < 0.5), _randint(rng, 0, 2), asset_dir))
        return prims, c
    if kind == "dumped":
        mx, my = centre[0] + float(rng.uniform(-0.03, 0.03)), centre[1] + float(rng.uniform(-0.03, 0.03))
        for i in range(n):
            m = get_model(order[i], asset_dir)
            x, y = mx + float(rng.normal(0, 0.06)), my + float(rng.normal(0, 0.06))
            z = table_z + 0.25 + i * 0.0075 + float(rng.uniform(0, 0.01))
            prims.append(spawn_phone(stage, f"{prefix}/phone_{i:02d}", m, (x, y, z), 0.0, True, _randint(rng, 0, 2), asset_dir,
                                     rotation=random_rotation(rng)))
        return prims, centre
    raise ValueError(f"pile kind {kind!r}, expected one of {PILE_KINDS}")
