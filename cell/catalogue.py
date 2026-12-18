"""The brand catalogue: 20 historic phone models across five brands (PLAN-v2 area 1 step 1).

# ============================================================================
# OWNER-EDITABLE LIST. Add, remove or correct models freely; keep four or so
# per brand so the classifier sees each brand in several shapes. The `brand`
# field is the sort key: `cell/sorting.py` routes phones by it and the drop
# zones are one per brand plus "unknown". Dimensions are the public spec-sheet
# figures in millimetres (length, width, thickness) and grams; the one-line
# comment on each entry names the source. Colours and bump positions are read
# off product photographs and are approximate; they only need to be
# consistent per model.
# ============================================================================

Each entry is a `cell.phones.PhoneModel`, so `cell.phones.ensure_asset`,
`spawn_phone` and `random_pile` take catalogue models and names unchanged
(`random_pile(..., models=CATALOGUE)`). The texture generator reads the
brand-specific fields: `logo` ("apple", "samsung", "google", "motorola" or a
generic mark for "other"), the camera bump built by the layout helpers below,
`back_colours` (one picked per seed), `end_bezel_mm` and `notch` for the
screen-to-body look (home buttons and capacitive keys on the older phones),
and `top_panel` for the two-tone Pixel backs.

Frame conventions (see cell/phones.py): the +x end is the phone's top, where
the cameras are. Bump positions are given from the back, phone upright:
`from_top_mm` down from the top end, `from_left_mm` from the viewer's left
edge (so an iPhone's corner camera is top-left here, as on the real back).
"""
from cell.phones import CameraBump, PhoneModel

BRANDS = ("apple", "samsung", "google", "motorola", "other")
UNKNOWN = "unknown"  # the bin for a phone the classifier is not sure about; not a brand of any model

# Size limits the catalogue must respect (mm); tests/test_catalogue.py checks them.
LENGTH_MM = (100.0, 180.0)
WIDTH_MM = (50.0, 90.0)
THICKNESS_MM = (6.0, 14.0)


# --- Camera layout helpers ----------------------------------------------------------
# Each returns a CameraBump from millimetre figures. `size` is the model's (L, W, T).

def _bump(size, from_top_mm, from_left_mm, len_mm, wid_mm, lenses, layout, radius, flash="none", lens_scale=1.0):
    L, W, _ = size
    return CameraBump(u=1.0 - from_top_mm / L, v=1.0 - from_left_mm / W, du=len_mm / L, dv=wid_mm / W,
                      lenses=lenses, layout=layout, radius=radius, flash=flash, lens_scale=lens_scale)


def single(size, from_top_mm, from_left_mm, diameter_mm, flash="right", module_mm=None):
    """One lens; round by default, or inside a square module of module_mm (Pixel 4a, Moto G5 Plus)."""
    if module_mm is None:
        return _bump(size, from_top_mm, from_left_mm, diameter_mm, diameter_mm, 1, "single", 1.0, flash)
    return _bump(size, from_top_mm, from_left_mm, module_mm, module_mm, 1, "single", 0.35 if module_mm > 16 else 1.0,
                 flash, lens_scale=diameter_mm / module_mm / 0.6)


def dual_vertical(size, from_top_mm, from_left_mm, len_mm, wid_mm, flash="none"):
    """Two lenses stacked along the length (iPhone X pill, HTC Duo camera)."""
    return _bump(size, from_top_mm, from_left_mm, len_mm, wid_mm, 2, "row", 1.0, flash, lens_scale=1.7)


def dual_horizontal(size, from_top_mm, from_left_mm, len_mm, wid_mm, flash="none"):
    """Two lenses side by side across the width."""
    return _bump(size, from_top_mm, from_left_mm, len_mm, wid_mm, 2, "column", 1.0, flash, lens_scale=1.7)


def triple(size, from_top_mm, from_left_mm, len_mm, wid_mm, across=False, round_module=False):
    """Three lenses in a rectangular module along the length (Galaxy S20, Moto G Power), or
    across the width (OnePlus 7T's round module)."""
    return _bump(size, from_top_mm, from_left_mm, len_mm, wid_mm, 3, "column" if across else "row",
                 1.0 if round_module else 0.3, lens_scale=0.65 if round_module else 1.5)


def square_module(size, from_top_mm, from_left_mm, side_mm, lenses=2):
    """A square camera module in the corner with lenses on the diagonal (iPhone 11) or in a triangle."""
    return _bump(size, from_top_mm, from_left_mm, side_mm, side_mm, lenses, "diagonal" if lenses == 2 else "triangle",
                 0.35, lens_scale=1.0)


# --- Colours (linear-ish RGB 0..1), named after the makers' colour names ------------------
BLACK = (0.06, 0.06, 0.07)
WHITE = (0.92, 0.92, 0.90)
SPACE_GREY = (0.33, 0.34, 0.36)
SILVER = (0.80, 0.80, 0.81)
GOLD = (0.85, 0.72, 0.52)


def _m(name, label, brand, year, size, mass_g, colours, roughness, bump, logo, bezel, end_bezel, notch, top_panel=0.0):
    return PhoneModel(name=name, label=label, brand=brand, year=year, size_mm=size, mass_kg=mass_g / 1000.0,
                      back_colour=colours[0], back_colours=tuple(colours), back_roughness=roughness, bump=bump,
                      logo=logo, logo_light=sum(colours[0]) < 1.5, bezel_mm=bezel, end_bezel_mm=end_bezel,
                      notch=notch, top_panel=top_panel)


# Body sizes (L, W, T) in mm, named so the bump helpers can read them.
_IPHONE_4 = (115.2, 58.6, 9.3)
_IPHONE_6 = (138.1, 67.0, 6.9)
_IPHONE_X = (143.6, 70.9, 7.7)
_IPHONE_11 = (150.9, 75.7, 8.3)
_GALAXY_S2 = (125.3, 66.1, 8.5)
_GALAXY_S5 = (142.0, 72.5, 8.1)
_GALAXY_S8 = (148.9, 68.1, 8.0)
_GALAXY_S20 = (151.7, 69.1, 7.9)
_NEXUS_5 = (137.9, 69.2, 8.6)
_PIXEL = (143.8, 69.5, 8.5)
_PIXEL_3 = (145.6, 68.2, 7.9)
_PIXEL_4A = (144.0, 69.4, 8.2)
_DROID_RAZR = (130.7, 68.9, 7.1)
_MOTO_G = (129.9, 65.9, 11.6)
_MOTO_G5_PLUS = (150.2, 74.0, 7.7)
_MOTO_G_POWER = (159.9, 75.8, 9.6)
_LUMIA_920 = (130.3, 70.8, 10.7)
_ONE_M8 = (146.4, 70.6, 9.4)
_LG_G4 = (148.9, 76.1, 9.8)
_ONEPLUS_7T = (160.9, 74.4, 8.1)

CATALOGUE = [
    # ---- Apple: glass or aluminium backs, apple mark centred, corner camera, round home button until the X
    # iPhone 4 (2010): 115.2 x 58.6 x 9.3 mm, 137 g; Apple tech specs / GSMArena. Glass back, single lens + flash.
    _m("iphone_4", "iPhone 4", "apple", 2010, _IPHONE_4, 137, [BLACK, WHITE], 0.20,
       single(_IPHONE_4, 8.0, 8.5, 6.0, flash="right"), "apple", 4.5, 20.4, "home-round"),
    # iPhone 6 (2014): 138.1 x 67.0 x 6.9 mm, 129 g; Apple tech specs / GSMArena. Aluminium, round lens, flash beside.
    _m("iphone_6", "iPhone 6", "apple", 2014, _IPHONE_6, 129, [SPACE_GREY, SILVER, GOLD], 0.45,
       single(_IPHONE_6, 10.0, 10.0, 8.0, flash="right"), "apple", 4.2, 17.0, "home-round"),
    # iPhone X (2017): 143.6 x 70.9 x 7.7 mm, 174 g; Apple tech specs / GSMArena. Glass, vertical dual pill, notch.
    _m("iphone_x", "iPhone X", "apple", 2017, _IPHONE_X, 174, [(0.25, 0.26, 0.28), (0.85, 0.85, 0.86)], 0.20,
       dual_vertical(_IPHONE_X, 15.0, 10.0, 25.0, 11.0), "apple", 4.1, 3.9, "notch"),
    # iPhone 11 (2019): 150.9 x 75.7 x 8.3 mm, 194 g; Apple tech specs / GSMArena. Glass, square module, two lenses on the diagonal.
    _m("iphone_11", "iPhone 11", "apple", 2019, _IPHONE_11, 194,
       [BLACK, WHITE, (0.70, 0.85, 0.75), (0.95, 0.85, 0.40), (0.80, 0.75, 0.90), (0.75, 0.10, 0.12)], 0.25,
       square_module(_IPHONE_11, 20.5, 20.5, 32.0, lenses=2), "apple", 5.5, 5.5, "notch"),

    # ---- Samsung: wordmark across the width, camera top centre, pill home button until the S8
    # Galaxy S II (2011): 125.3 x 66.1 x 8.5 mm, 116 g; Samsung spec sheet / GSMArena. Textured plastic, lens + flash top centre.
    _m("galaxy_s2", "Galaxy S II", "samsung", 2011, _GALAXY_S2, 116, [(0.08, 0.08, 0.09), WHITE], 0.60,
       single(_GALAXY_S2, 12.0, 33.0, 8.0, flash="right"), "samsung", 6.2, 15.0, "home-pill"),
    # Galaxy S5 (2014): 142.0 x 72.5 x 8.1 mm, 145 g; Samsung spec sheet / GSMArena. Dimpled plastic, flash and sensor below the lens.
    _m("galaxy_s5", "Galaxy S5", "samsung", 2014, _GALAXY_S5, 145,
       [(0.10, 0.10, 0.11), WHITE, (0.15, 0.35, 0.75), (0.78, 0.60, 0.40)], 0.60,
       single(_GALAXY_S5, 12.0, 36.2, 8.0, flash="below"), "samsung", 4.5, 14.5, "home-pill"),
    # Galaxy S8 (2017): 148.9 x 68.1 x 8.0 mm, 155 g; Samsung spec sheet / GSMArena. Glass, lens top centre, no home button.
    _m("galaxy_s8", "Galaxy S8", "samsung", 2017, _GALAXY_S8, 155,
       [(0.06, 0.06, 0.08), (0.45, 0.42, 0.52), (0.75, 0.77, 0.80), (0.25, 0.50, 0.75)], 0.20,
       single(_GALAXY_S8, 11.0, 34.0, 8.0, flash="right"), "samsung", 1.4, 7.4, "none"),
    # Galaxy S20 (2020): 151.7 x 69.1 x 7.9 mm, 163 g; Samsung spec sheet / GSMArena. Glass, triple vertical module top left, centre hole.
    _m("galaxy_s20", "Galaxy S20", "samsung", 2020, _GALAXY_S20, 163,
       [(0.40, 0.42, 0.45), (0.65, 0.75, 0.88), (0.90, 0.75, 0.78)], 0.25,
       triple(_GALAXY_S20, 17.0, 11.0, 28.0, 13.0), "samsung", 2.2, 4.0, "hole"),

    # ---- Google: G mark low on the back, single lens top left, two-tone glass panel on the first Pixels
    # Nexus 5 (2013, LG for Google): 137.9 x 69.2 x 8.6 mm, 130 g; Google/LG spec sheet / GSMArena. Soft-touch back, big lens ring.
    # (The real back carries a "nexus" wordmark, not a G; a bar stands in for it.)
    _m("nexus_5", "Nexus 5", "google", 2013, _NEXUS_5, 130, [(0.08, 0.08, 0.08), WHITE, (0.80, 0.10, 0.10)], 0.65,
       single(_NEXUS_5, 12.0, 14.0, 10.0, flash="below"), "bar", 3.8, 14.0, "none"),
    # Pixel (2016): 143.8 x 69.5 x 7.3-8.5 mm, 143 g; Google spec sheet / GSMArena. Aluminium with a glass panel over the top third.
    _m("pixel", "Pixel", "google", 2016, _PIXEL, 143, [(0.08, 0.08, 0.09), SILVER, (0.15, 0.35, 0.80)], 0.45,
       single(_PIXEL, 10.0, 12.0, 7.0, flash="right"), "google", 3.6, 16.5, "none", top_panel=0.33),
    # Pixel 3 (2018): 145.6 x 68.2 x 7.9 mm, 148 g; Google spec sheet / GSMArena. Glass, glossy top panel over frosted glass.
    _m("pixel_3", "Pixel 3", "google", 2018, _PIXEL_3, 148, [(0.08, 0.08, 0.09), WHITE, (0.95, 0.78, 0.72)], 0.40,
       single(_PIXEL_3, 10.0, 12.0, 7.0, flash="right"), "google", 2.9, 10.0, "none", top_panel=0.30),
    # Pixel 4a (2020): 144.0 x 69.4 x 8.2 mm, 143 g; Google spec sheet / GSMArena. Matte polycarbonate, square module, hole top left.
    _m("pixel_4a", "Pixel 4a", "google", 2020, _PIXEL_4A, 143, [(0.09, 0.09, 0.10)], 0.65,
       single(_PIXEL_4A, 14.0, 14.0, 8.0, flash="none", module_mm=22.0), "google", 3.3, 4.0, "hole-left"),

    # ---- Motorola: batwing in a dimple at the centre, camera top centre
    # Droid RAZR XT912 (2011): 130.7 x 68.9 x 7.1 mm, 127 g; Motorola spec sheet / GSMArena. Kevlar back, lens + flash, capacitive keys.
    _m("droid_razr", "Droid RAZR", "motorola", 2011, _DROID_RAZR, 127, [(0.07, 0.07, 0.08), WHITE, (0.35, 0.20, 0.45)], 0.60,
       single(_DROID_RAZR, 10.0, 34.4, 7.0, flash="right"), "motorola", 7.6, 17.7, "keys"),
    # Moto G, 1st gen (2013): 129.9 x 65.9 x 11.6 mm, 143 g; Motorola spec sheet / GSMArena. Curved plastic shells in many colours.
    _m("moto_g", "Moto G", "motorola", 2013, _MOTO_G, 143,
       [(0.08, 0.08, 0.09), (0.75, 0.12, 0.12), (0.15, 0.60, 0.60), (0.95, 0.80, 0.20)], 0.55,
       single(_MOTO_G, 12.0, 32.9, 7.0, flash="below"), "motorola", 5.0, 15.0, "none"),
    # Moto G5 Plus (2017): 150.2 x 74.0 x 7.7 mm, 155 g; Motorola spec sheet / GSMArena. Metal back, round camera module, pill fingerprint key.
    _m("moto_g5_plus", "Moto G5 Plus", "motorola", 2017, _MOTO_G5_PLUS, 155, [(0.45, 0.46, 0.48), (0.82, 0.70, 0.50)], 0.45,
       single(_MOTO_G5_PLUS, 14.0, 37.0, 8.0, flash="none", module_mm=14.0), "motorola", 4.6, 17.6, "home-pill"),
    # Moto G Power (2020): 159.9 x 75.8 x 9.6 mm, 199 g; Motorola spec sheet / GSMArena. Plastic, triple vertical module top left, hole top left.
    _m("moto_g_power", "Moto G Power", "motorola", 2020, _MOTO_G_POWER, 199, [(0.10, 0.10, 0.12)], 0.35,
       triple(_MOTO_G_POWER, 20.0, 12.0, 30.0, 13.0), "motorola", 3.0, 6.5, "hole-left"),

    # ---- Other: one each from Nokia, HTC, LG and OnePlus, with generic marks (no shared logo, on purpose)
    # Nokia Lumia 920 (2012): 130.3 x 70.8 x 10.7 mm, 185 g; Nokia spec sheet / GSMArena. Polycarbonate, lens + dual flash, capacitive keys.
    _m("lumia_920", "Lumia 920", "other", 2012, _LUMIA_920, 185,
       [(0.95, 0.80, 0.10), (0.80, 0.10, 0.10), BLACK, WHITE, (0.10, 0.60, 0.80)], 0.50,
       single(_LUMIA_920, 14.0, 35.4, 9.0, flash="right"), "bar", 6.2, 16.6, "keys"),
    # HTC One M8 (2014): 146.4 x 70.6 x 9.4 mm, 160 g; HTC spec sheet / GSMArena. Aluminium, Duo camera stacked along the length.
    _m("htc_one_m8", "HTC One M8", "other", 2014, _ONE_M8, 160, [(0.35, 0.35, 0.37), (0.75, 0.75, 0.76), (0.80, 0.65, 0.40)], 0.45,
       dual_vertical(_ONE_M8, 16.0, 35.3, 26.0, 11.0, flash="right"), "chevron", 4.2, 17.9, "none"),
    # LG G4 (2015): 148.9 x 76.1 x 6.3-9.8 mm, 155 g; LG spec sheet / GSMArena. Leather or ceramic back, lens with flash and laser beside.
    _m("lg_g4", "LG G4", "other", 2015, _LG_G4, 155, [(0.40, 0.22, 0.12), (0.08, 0.07, 0.07), (0.45, 0.45, 0.47)], 0.70,
       single(_LG_G4, 14.0, 38.0, 9.0, flash="right"), "ring", 3.8, 13.5, "none"),
    # OnePlus 7T (2019): 160.9 x 74.4 x 8.1 mm, 190 g; OnePlus spec sheet / GSMArena. Frosted glass, round triple module, waterdrop notch.
    _m("oneplus_7t", "OnePlus 7T", "other", 2019, _ONEPLUS_7T, 190, [(0.45, 0.65, 0.85), (0.70, 0.72, 0.75)], 0.30,
       triple(_ONEPLUS_7T, 20.0, 37.2, 30.0, 30.0, across=True, round_module=True), "square", 3.0, 4.5, "notch"),
]
CATALOGUE_BY_NAME = {m.name: m for m in CATALOGUE}


def by_brand():
    """{brand: [PhoneModel, ...]} in BRANDS order."""
    return {b: [m for m in CATALOGUE if m.brand == b] for b in BRANDS}

# Aliases other modules expect (cell/perception.py, sort-brand-v1.py)
MODELS = CATALOGUE
MODEL_BY_NAME = CATALOGUE_BY_NAME
