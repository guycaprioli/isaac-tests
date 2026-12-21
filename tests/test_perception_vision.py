"""Camera geometry in cell/perception_vision.py without a stage: CameraModel built
from an explicit camera-to-world matrix, pixel <-> world round trips, a plane fitted
to synthetic depth, and mask_pose on a rotated rectangle. Run in the Isaac venv:
    source ~/env_isaacsim/bin/activate && python -m pytest tests/test_perception_vision.py -q
"""
import math
import os
import sys

import numpy as np
import pytest
from pxr import Gf

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import geometry as G  # noqa: E402
from cell.perception_vision import CameraModel, fit_plane, mask_pose  # noqa: E402


def pose(translation, rotation=None):
    """Camera-to-world matrix in USD's row-vector convention: rotate, then translate."""
    M = Gf.Matrix4d(1.0) if rotation is None else Gf.Matrix4d().SetRotate(rotation)
    return M * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*translation))


@pytest.fixture
def overhead():
    # Looking straight down from the cam1 height: a USD camera looks along its -Z, so with no
    # rotation the optical axis points down the world's -Z and the image's up (+Y) is world +Y.
    return CameraModel.from_matrix(pose((0.0, 0.0, G.OVERHEAD_CAMERA_Z)), G.D435_HFOV_DEG)


@pytest.fixture
def tilted():
    rot = Gf.Rotation(Gf.Vec3d(1, 0, 0), 25.0) * Gf.Rotation(Gf.Vec3d(0, 0, 1), 40.0)
    return CameraModel.from_matrix(pose((0.30, -0.20, 0.90), rot), G.D405_HFOV_DEG)


def forward(model):
    return np.array(model.world_matrix().TransformDir(Gf.Vec3d(0, 0, -1)))


def position(model):
    return np.array(model.world_matrix().ExtractTranslation())


# --- construction ---------------------------------------------------------------
def test_from_matrix_keeps_intrinsics_and_pose(overhead):
    assert (overhead.W, overhead.H) == G.CAMERA_RES
    assert overhead.cx == pytest.approx((G.CAMERA_RES[0] - 1) / 2)
    assert overhead.cy == pytest.approx((G.CAMERA_RES[1] - 1) / 2)
    assert overhead.f == pytest.approx(G.CAMERA_RES[0] / 2 / math.tan(math.radians(G.D435_HFOV_DEG) / 2))
    assert position(overhead) == pytest.approx([0.0, 0.0, G.OVERHEAD_CAMERA_Z])
    assert forward(overhead) == pytest.approx([0.0, 0.0, -1.0])


def test_from_matrix_copies_the_matrix():
    m = pose((0.0, 0.0, 1.0))
    model = CameraModel.from_matrix(m, 60.0, res=(640, 480))
    m.SetTranslateOnly(Gf.Vec3d(5, 5, 5))
    assert position(model) == pytest.approx([0.0, 0.0, 1.0])
    assert (model.W, model.H) == (640, 480)


# --- image layout ------------------------------------------------------------------
def test_image_axes_straight_down(overhead):
    u0, v0, d0 = overhead.world_to_pixel((0.0, 0.0, 0.0))
    assert (u0, v0) == pytest.approx((overhead.cx, overhead.cy))
    assert d0 == pytest.approx(G.OVERHEAD_CAMERA_Z)
    u, v, _ = overhead.world_to_pixel((0.5, 0.0, 0.0))
    assert u > u0 and v == pytest.approx(v0)          # +x is to the right
    u, v, _ = overhead.world_to_pixel((0.0, 0.3, 0.0))
    assert v < v0 and u == pytest.approx(u0)          # +y is up the image (row 0 at the top)
    _, _, d = overhead.world_to_pixel((0.0, 0.0, 0.2))
    assert d == pytest.approx(G.OVERHEAD_CAMERA_Z - 0.2)


def test_footprint_agrees_with_geometry(overhead):
    # The outer pixel centres at table depth span the footprint less one pixel.
    left = overhead.pixels_to_world(0, overhead.cy, G.OVERHEAD_CAMERA_Z)
    right = overhead.pixels_to_world(overhead.W - 1, overhead.cy, G.OVERHEAD_CAMERA_Z)
    top = overhead.pixels_to_world(overhead.cx, 0, G.OVERHEAD_CAMERA_Z)
    bottom = overhead.pixels_to_world(overhead.cx, overhead.H - 1, G.OVERHEAD_CAMERA_Z)
    w, h = G.footprint(G.D435_HFOV_DEG, G.OVERHEAD_CAMERA_Z)
    assert right[0] - left[0] == pytest.approx(w * (overhead.W - 1) / overhead.W, rel=1e-9)
    assert top[1] - bottom[1] == pytest.approx(h * (overhead.H - 1) / overhead.H, rel=1e-9)
    assert left[2] == pytest.approx(0.0, abs=1e-12) and top[2] == pytest.approx(0.0, abs=1e-12)


def test_point_behind_the_camera_is_none(overhead, tilted):
    assert overhead.world_to_pixel((0.0, 0.0, G.OVERHEAD_CAMERA_Z + 0.1)) is None
    assert tilted.world_to_pixel(position(tilted) - 0.5 * forward(tilted)) is None


# --- round trips --------------------------------------------------------------------
@pytest.mark.parametrize("model_name", ["overhead", "tilted"])
def test_world_to_pixel_to_world_round_trip(model_name, request):
    model = request.getfixturevalue(model_name)
    rng = np.random.default_rng(1)
    c, f = position(model), forward(model)
    for _ in range(50):
        # a point in front of the camera, well inside the view
        p = c + f * rng.uniform(0.2, 1.6) + rng.uniform(-0.15, 0.15, 3)
        res = model.world_to_pixel(p)
        assert res is not None
        u, v, d = res
        back = model.pixels_to_world(u, v, d)
        assert back == pytest.approx(p, abs=1e-9)
        assert d == pytest.approx(float(np.dot(p - c, f)))   # depth is along the optical axis


@pytest.mark.parametrize("model_name", ["overhead", "tilted"])
def test_pixel_to_world_to_pixel_round_trip(model_name, request):
    model = request.getfixturevalue(model_name)
    rng = np.random.default_rng(2)
    u = rng.uniform(0, model.W - 1, 200)
    v = rng.uniform(0, model.H - 1, 200)
    d = rng.uniform(0.1, 2.0, 200)
    pts = model.pixels_to_world(u, v, d)
    assert pts.shape == (200, 3)
    for i in range(200):
        uu, vv, dd = model.world_to_pixel(pts[i])
        assert (uu, vv, dd) == pytest.approx((u[i], v[i], d[i]), abs=1e-8)


def test_pixels_to_world_broadcasts_image_shapes(tilted):
    vv, uu = np.mgrid[0:6, 0:9]
    d = np.full(vv.shape, 0.4)
    pts = tilted.pixels_to_world(uu, vv, d)
    assert pts.shape == (6, 9, 3)
    assert pts[2, 3] == pytest.approx(tilted.pixels_to_world(3, 2, 0.4))


def test_tilted_camera_pixel_ray_passes_through_the_depth_plane(tilted):
    # Depth is the distance along the optical axis, so every pixel at depth d lies on the
    # plane d in front of the camera, whatever the tilt.
    c, f = position(tilted), forward(tilted)
    pts = tilted.pixels_to_world([0, tilted.W - 1, tilted.cx], [0, tilted.H - 1, tilted.cy], [0.5, 0.5, 0.5])
    along = (pts - c) @ f
    assert along == pytest.approx([0.5, 0.5, 0.5])
    assert pts[2] == pytest.approx(c + 0.5 * f)


# --- fit_plane on synthetic depth ---------------------------------------------------
def synthetic_depth(model, normal, point, patch_px=120, noise_m=0.0003, seed=3):
    """Depth image (along the optical axis) of the plane through `point` with unit `normal`,
    over a central patch, with Gaussian noise. Returns (u, v, depth) arrays."""
    rng = np.random.default_rng(seed)
    r = patch_px // 2
    vv, uu = np.mgrid[int(model.cy) - r:int(model.cy) + r, int(model.cx) - r:int(model.cx) + r]
    u, v = uu.ravel().astype(float), vv.ravel().astype(float)
    # unit-depth rays in world space: pixels at depth 1 minus the camera position
    c = position(model)
    rays = model.pixels_to_world(u, v, np.ones_like(u)) - c
    denom = rays @ normal
    t = ((np.asarray(point) - c) @ normal) / denom          # depth where the ray meets the plane
    return u, v, t + rng.normal(0.0, noise_m, t.shape)


@pytest.mark.parametrize("tilt_deg,azimuth_deg", [(0.0, 0.0), (8.0, 30.0), (15.0, 200.0)])
def test_fit_plane_recovers_a_tilted_face_from_wrist_depth(tilt_deg, azimuth_deg):
    # The wrist camera at its 0.25 m hover, looking straight down at a phone face tilted
    # tilt_deg about an axis at azimuth_deg, depth noise 0.3 mm.
    wrist = CameraModel.from_matrix(pose((0.40, 0.10, 0.25 + 0.008)), G.D405_HFOV_DEG)
    t, a = math.radians(tilt_deg), math.radians(azimuth_deg)
    normal = np.array([math.sin(t) * math.cos(a), math.sin(t) * math.sin(a), math.cos(t)])
    point = np.array([0.40, 0.10, 0.008])
    u, v, d = synthetic_depth(wrist, normal, point)
    pts = wrist.pixels_to_world(u, v, d)
    centre, n = fit_plane(pts)
    assert n[2] > 0 and np.linalg.norm(n) == pytest.approx(1.0)
    angle = math.degrees(math.acos(min(1.0, abs(float(n @ normal)))))
    assert angle < 0.1
    assert abs(float((centre - point) @ normal)) < 0.001     # the centroid lies on the plane


def test_fit_plane_from_the_overhead_camera(overhead):
    normal = np.array([0.0, 0.0, 1.0])
    u, v, d = synthetic_depth(overhead, normal, np.array([0.0, 0.0, 0.008]), patch_px=80, noise_m=0.001)
    centre, n = fit_plane(overhead.pixels_to_world(u, v, d))
    assert math.degrees(math.acos(min(1.0, float(n[2])))) < 0.1
    assert centre[2] == pytest.approx(0.008, abs=0.0005)


def test_fit_plane_normal_points_up():
    rng = np.random.default_rng(4)
    xy = rng.uniform(-0.1, 0.1, (500, 2))
    z = 0.3 - 0.2 * xy[:, 0] + 0.1 * xy[:, 1]
    _, n = fit_plane(np.column_stack([xy, z]))
    assert n[2] > 0
    assert n == pytest.approx(np.array([0.2, -0.1, 1.0]) / math.sqrt(1.05), abs=1e-9)


# --- mask_pose ---------------------------------------------------------------------
def rectangle_points(centre, length, width, yaw_deg, spacing=0.001):
    """Pixel-like samples filling a length x width rectangle at yaw_deg (long side along yaw)."""
    xs = np.arange(-length / 2 + spacing / 2, length / 2, spacing)
    ys = np.arange(-width / 2 + spacing / 2, width / 2, spacing)
    gx, gy = np.meshgrid(xs, ys)
    local = np.column_stack([gx.ravel(), gy.ravel()])
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    R = np.array([[c, -s], [s, c]])
    return local @ R.T + np.asarray(centre)


def yaw_error(a, b):
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


@pytest.mark.parametrize("yaw", [0.0, 30.0, 90.0, 123.4, 170.0])
def test_mask_pose_recovers_a_rotated_phone(yaw):
    L, W = G.PHONE_SIZE[0], G.PHONE_SIZE[1]
    centre = (0.52, 0.15)
    pts = rectangle_points(centre, L, W, yaw)
    c, got_yaw, length, width = mask_pose(pts)
    assert c == pytest.approx(centre, abs=0.001)
    assert 0.0 <= got_yaw < 180.0
    assert yaw_error(got_yaw, yaw) < 0.5
    # Extents are the 2nd to 98th percentile span, so a uniformly filled rectangle reads 96
    # percent of its true size: 144 mm for the 150 mm phone, 72 mm for its 75 mm width.
    assert length == pytest.approx(0.96 * L, abs=0.001)
    assert width == pytest.approx(0.96 * W, abs=0.001)
    assert length < L + 0.001 and width < W + 0.001
    assert length > width


def test_mask_pose_is_robust_to_pixel_noise():
    rng = np.random.default_rng(5)
    pts = rectangle_points((-0.3, 0.6), 0.15, 0.075, 60.0, spacing=0.002)
    pts = pts + rng.normal(0.0, 0.0003, pts.shape)
    c, yaw, length, width = mask_pose(pts)
    assert c == pytest.approx((-0.3, 0.6), abs=0.001)
    assert yaw_error(yaw, 60.0) < 0.5
    assert length == pytest.approx(0.96 * 0.15, abs=0.0015)
    assert width == pytest.approx(0.96 * 0.075, abs=0.0015)


def test_mask_pose_through_the_overhead_camera(overhead):
    # Project a phone's footprint to the overhead image, pick its pixels off the image grid at
    # the table depth, lift them back and measure: the pose survives the pixel quantisation.
    L, W = G.PHONE_SIZE[0], G.PHONE_SIZE[1]
    centre, yaw = (0.45, 0.20), 35.0
    corners = rectangle_points(centre, L, W, yaw, spacing=0.0005)
    uv = np.array([overhead.world_to_pixel((x, y, 0.0))[:2] for x, y in corners[::7]])
    # every pixel whose centre falls inside the projected footprint
    u0, u1 = int(uv[:, 0].min()) - 1, int(uv[:, 0].max()) + 2
    v0, v1 = int(uv[:, 1].min()) - 1, int(uv[:, 1].max()) + 2
    vv, uu = np.mgrid[v0:v1, u0:u1]
    depth = np.full(uu.size, G.OVERHEAD_CAMERA_Z)      # depth must match u and v in shape, as depth[mask] does
    world = overhead.pixels_to_world(uu.ravel(), vv.ravel(), depth)[:, :2]
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    local = (world - centre) @ np.array([[c, s], [-s, c]]).T
    inside = (np.abs(local[:, 0]) <= L / 2) & (np.abs(local[:, 1]) <= W / 2)
    assert inside.sum() > 2500                       # about 0.56 px/mm: 84 x 42 px
    got_c, got_yaw, length, width = mask_pose(world[inside])
    px = 1000 / 0.56 / 1000                           # one pixel at the table, in metres
    assert got_c == pytest.approx(centre, abs=px)
    assert yaw_error(got_yaw, yaw) < 1.0
    assert length == pytest.approx(0.96 * L, abs=2 * px)
    assert width == pytest.approx(0.96 * W, abs=2 * px)


# --- from_intrinsics (no USD needed) ---------------------------------------------------
def test_from_intrinsics_matches_from_matrix(tilted):
    M = tilted.world_matrix()
    flat = [float(M[i][j]) for i in range(4) for j in range(4)]       # as dataset-v1.py writes camera_world
    twin = CameraModel.from_intrinsics(tilted.f, tilted.f, tilted.cx, tilted.cy, flat, res=(tilted.W, tilted.H))
    u, v, d = np.array([3.0, 600.0, 1000.0]), np.array([10.0, 300.0, 700.0]), np.array([0.3, 0.5, 0.9])
    assert twin.pixels_to_world(u, v, d) == pytest.approx(tilted.pixels_to_world(u, v, d), abs=1e-9)
    assert twin.world_to_pixel((0.3, -0.2, 0.0)) == pytest.approx(tilted.world_to_pixel((0.3, -0.2, 0.0)), abs=1e-9)
    assert twin.position() == pytest.approx(position(tilted))
    assert twin.world_matrix() == M

# --- brand views: the projected footprint box and the fused record ----------------
class _FakeClassifier:
    """Stands in for cell.brand.BrandClassifier: a fixed probability vector per call."""
    brands = ["apple", "samsung", "google", "motorola", "other"]
    threshold = 0.826

    def __init__(self, vectors):
        self.vectors, self.calls = list(vectors), 0

    def probabilities(self, crops):
        out = []
        for _ in crops:
            out.append(self.vectors[min(self.calls, len(self.vectors) - 1)]); self.calls += 1
        return np.asarray(out, dtype=float)

    def fuse(self, views, weights=None, view_names=None):
        from cell.brand import fuse
        return fuse(views, self.threshold, self.brands, weights)


def test_footprint_box_of_a_phone_under_the_overhead_camera(overhead):
    from cell.perception_vision import footprint_box
    box = footprint_box(overhead, 0.0, 0.0, 0.008, 0.0, 0.15, 0.075)
    x, y, w, h = box
    px_per_m = overhead.f / (G.OVERHEAD_CAMERA_Z - 0.008)
    assert w == pytest.approx(0.15 * px_per_m, rel=1e-6) and h == pytest.approx(0.075 * px_per_m, rel=1e-6)
    assert x + w / 2 == pytest.approx(overhead.cx) and y + h / 2 == pytest.approx(overhead.cy)
    turned = footprint_box(overhead, 0.0, 0.0, 0.008, 90.0, 0.15, 0.075)
    assert turned[2] == pytest.approx(h) and turned[3] == pytest.approx(w)


def test_footprint_box_from_the_station_camera_looking_up():
    from cell.perception_vision import footprint_box
    from cell import build  # noqa: F401  (pxr only; the station camera pose is built here by hand)
    roll = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 180.0))
    cam = CameraModel.from_matrix(roll * Gf.Matrix4d().SetTranslate(Gf.Vec3d(G.STATION[0], G.STATION[1], G.STATION_CAMERA_Z)),
                                  G.STATION_CAMERA_HFOV_DEG)
    z = G.STATION_HOVER_Z - 0.012
    box = footprint_box(cam, G.STATION[0], G.STATION[1], z, 30.0, 0.15, 0.075)
    assert box is not None
    x, y, w, h = box
    assert x + w / 2 == pytest.approx(cam.cx, abs=1e-6) and y + h / 2 == pytest.approx(cam.cy, abs=1e-6)
    assert 150 < w < 500 and 100 < h < 400                      # a phone fills a usable crop, not the frame
    assert footprint_box(cam, G.STATION[0], G.STATION[1], -0.5, 0.0, 0.15, 0.075) is None   # behind the lens


def test_brand_from_crops_records_views_and_fuses():
    from cell.perception import Detection
    from cell.perception_vision import brand_from_crops
    rgb = np.zeros((720, 1280, 4), dtype=np.uint8)
    det = Detection("/World/phones/p0", None, 0.5, 0.0, 0.008, 0.004, 0.0, True)
    clf = _FakeClassifier([[0.55, 0.25, 0.1, 0.05, 0.05], [0.97, 0.01, 0.01, 0.005, 0.005]])
    brand_from_crops(clf, rgb, [det], [(600, 300, 80, 40)], "cam1")
    assert det.brand == "apple" and det.brand_confidence == pytest.approx(0.55) and det.brand_views == ["cam1"]
    brand_from_crops(clf, rgb, [det], [(600, 300, 80, 40)], "station")
    assert det.brand == "apple" and det.brand_confidence > 0.95 and det.brand_views == ["cam1", "station"]
    assert len(det.brand_probs) == 2
    # a border-cut box adds no view
    brand_from_crops(clf, rgb, [det], [(0, 300, 80, 40)], "wrist")
    assert det.brand_views == ["cam1", "station"]


def test_brand_from_crops_names_a_screen_view_screen_until_a_back_view_decides():
    from cell.perception import Detection
    from cell.perception_vision import brand_from_crops
    rgb = np.zeros((720, 1280, 4), dtype=np.uint8)
    det = Detection("/World/phones/p0", None, 0.5, 0.0, 0.008, 0.004, 0.0, True)
    clf = _FakeClassifier([[0.01, 0.01, 0.01, 0.01, 0.01, 0.95], [0.02, 0.0, 0.0, 0.0, 0.0, 0.98], [0.97, 0.01, 0.01, 0.005, 0.005, 0.0]])
    clf.brands, clf.threshold = ["apple", "samsung", "google", "motorola", "other", "screen"], 0.95
    brand_from_crops(clf, rgb, [det], [(600, 300, 80, 40)], "cam1")
    assert det.brand == "screen" and det.brand_confidence == pytest.approx(0.2, abs=0.01)   # the log line, not a 0.20 argmax brand
    brand_from_crops(clf, rgb, [det], [(600, 300, 80, 40)], "wrist")
    assert det.brand == "screen" and det.brand_views == ["cam1", "wrist"]
    brand_from_crops(clf, rgb, [det], [(600, 300, 80, 40)], "station")
    assert det.brand == "apple" and det.brand_confidence > 0.95 and det.brand_views == ["cam1", "wrist", "station"]


# --- the wrist at the hover: seen, moved, covered, the hang (PLAN-v2 area 3 step 3) --------
from cell.perception import Detection  # noqa: E402
from cell.perception_vision import WristDepthRefiner  # noqa: E402

WRIST_RES = (640, 360)


def wrist_scene(phones, cam=(0.06, 0.0, 0.35), res=WRIST_RES, noise_m=0.0003, seed=1):
    """A straight-down wrist camera over a table at z = 0 with flat phones on it:
    (CameraModel, depth image). phones: (x, y, z_top, yaw_deg, length, width)."""
    model = CameraModel.from_matrix(pose(cam), G.D405_HFOV_DEG, res=res)
    W, H = res
    vv, uu = np.mgrid[0:H, 0:W]
    depth = np.full((H, W), cam[2], dtype=float)
    for (x, y, z, yaw, length, width) in sorted(phones, key=lambda p: p[2]):
        pts = model.pixels_to_world(uu, vv, np.full((H, W), cam[2] - z))
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        dx, dy = pts[..., 0] - x, pts[..., 1] - y
        inside = (np.abs(dx * c + dy * s) <= length / 2) & (np.abs(-dx * s + dy * c) <= width / 2)
        depth[inside] = cam[2] - z
    depth += np.random.default_rng(seed).normal(0.0, noise_m, depth.shape)
    return model, depth


def refiner_over(model, depth, rgb=None, **kw):
    data = {"distance_to_image_plane": depth} if rgb is None else {"distance_to_image_plane": depth, "rgb": rgb}
    return WristDepthRefiner(None, None, None, model=model, source=lambda: data, **kw)


def wrist_rgb(model, phones, colours, cam_z=0.35, table=(205, 182, 150)):
    """An RGB image to go with wrist_scene: each phone's footprint in its colour, the table elsewhere."""
    W, H = model.W, model.H
    vv, uu = np.mgrid[0:H, 0:W]
    rgb = np.empty((H, W, 3), dtype=np.uint8)
    rgb[:] = table
    for (x, y, z, yaw, length, width), colour in zip(phones, colours):
        pts = model.pixels_to_world(uu, vv, np.full((H, W), cam_z - z))
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        dx, dy = pts[..., 0] - x, pts[..., 1] - y
        inside = (np.abs(dx * c + dy * s) <= length / 2) & (np.abs(-dx * s + dy * c) <= width / 2)
        rgb[inside] = colour
    return rgb


def _estimate(x, y, z_top=0.008, yaw=0.0):
    return Detection("cam1:box0", None, x, y, z_top, z_top - 0.004, yaw, None)


def test_wrist_sees_a_flat_phone_and_reads_its_height():
    model, depth = wrist_scene([(0.0, 0.0, 0.008, 20.0, 0.15, 0.075)])
    det = refiner_over(model, depth).refine(_estimate(0.002, -0.001))
    assert det.wrist_seen is True and det.covered is False and det.face_from_seed is False
    assert det.z_top == pytest.approx(0.008, abs=0.001)
    assert det.tilt_deg < 1.0 and det.wrist_shift_mm < 6.0
    assert abs((det.yaw_deg - 20.0 + 90) % 180 - 90) < 3.0


def test_wrist_reports_how_far_the_phone_moved_and_follows_it():
    model, depth = wrist_scene([(0.03, 0.0, 0.008, 0.0, 0.15, 0.075)])
    ref = refiner_over(model, depth)
    det = ref.refine(_estimate(0.0, 0.0))        # the overhead said 30 mm to the west
    assert det.wrist_seen is True
    # The face is gathered within the phone's half-diagonal of the estimate, so the first look
    # under-reads a big shift (the far end is cut off); it is still well over the 15 mm the loop
    # acts on, and the centre moves towards the phone.
    assert det.wrist_shift_mm > 15.0 and 0.015 < det.x < 0.035 and abs(det.y) < 0.005
    again = ref.refine(det)                       # the loop re-hovers over the wrist's centre and looks again
    assert again.wrist_seen is True and again.wrist_shift_mm < 10.0
    # within 10 mm the overhead's (here: the first look's) centre is kept, as in sort-v4; the cup
    # (15 mm radius) covers the rest
    assert again.x == pytest.approx(0.03, abs=0.012) and again.y == pytest.approx(0.0, abs=0.005)


def test_wrist_sees_nothing_over_bare_table():
    model, depth = wrist_scene([(0.20, 0.10, 0.008, 0.0, 0.15, 0.075)])        # the phone is elsewhere
    ref = refiner_over(model, depth)
    det = ref.refine(_estimate(0.0, 0.0))
    assert det.wrist_seen is False and "table" in ref.last_reason


def test_wrist_covered_by_a_piece_over_the_middle_or_a_corner_under_the_cup():
    # The face at the hover is the highest surface near the estimate, so a whole phone lying
    # across becomes the face itself (and is picked first); what "covered" catches is a piece
    # of another phone on this one's face that is too small to be the face.
    phone = (0.0, 0.0, 0.008, 0.0, 0.15, 0.075)
    piece = (0.0, 0.01, 0.016, 90.0, 0.05, 0.04)                    # a 50 x 40 mm end of another phone over the middle
    model, depth = wrist_scene([phone, piece])
    ref = refiner_over(model, depth)
    det = ref.refine(_estimate(0.0, 0.0))
    assert det.wrist_seen is True and det.z_top == pytest.approx(0.008, abs=0.001) and det.covered is True
    above, inside, near_above, near = ref.last_cover
    assert above > 0.15 * inside and near_above > 0.02 * near
    under_cup = (0.01, 0.0, 0.016, 0.0, 0.03, 0.03)                 # a 30 mm corner right where the cup lands
    model, depth = wrist_scene([phone, under_cup])
    ref = refiner_over(model, depth)
    assert ref.refine(_estimate(0.0, 0.0)).covered is True
    above, inside, near_above, near = ref.last_cover
    assert above <= 0.15 * inside and near_above > 0.02 * near      # the near rule alone
    # the same scene without anything on the phone is not covered
    model, depth = wrist_scene([phone])
    assert refiner_over(model, depth).refine(_estimate(0.0, 0.0)).covered is False


def test_wrist_does_not_call_a_corner_on_the_far_rim_covered():
    # A neighbour's end resting on the phone's rim, 60 mm from the centre: the cup lands clear of
    # it and the phone lifts from under it (sort-v5 picked such a phone); 40 x 30 mm is 11
    # percent of the face.
    phone = (0.0, 0.0, 0.008, 0.0, 0.15, 0.075)
    corner = (0.06, 0.02, 0.016, 0.0, 0.04, 0.03)
    model, depth = wrist_scene([phone, corner])
    ref = refiner_over(model, depth)
    det = ref.refine(_estimate(0.0, 0.0))
    assert det.wrist_seen is True and det.covered is False
    above, inside, near_above, near = ref.last_cover
    assert 0.05 * inside < above < 0.15 * inside and near_above <= 0.02 * near


def test_wrist_covered_check_can_be_switched_off():
    phone = (0.0, 0.0, 0.008, 0.0, 0.15, 0.075)
    corner = (0.01, 0.0, 0.016, 0.0, 0.03, 0.03)
    model, depth = wrist_scene([phone, corner])
    det = refiner_over(model, depth, check_covered=False).refine(_estimate(0.0, 0.0))
    assert det.wrist_seen is True and det.covered is False


def test_wrist_capture_applies_the_d405_noise_profile():
    model, depth = wrist_scene([(0.0, 0.0, 0.008, 0.0, 0.15, 0.075)], noise_m=0.0)
    ref = refiner_over(model, depth, depth_noise="D405")
    noisy = np.asarray(ref.capture()["distance_to_image_plane"])
    valid = noisy > 0
    assert (~valid).sum() > 0                                       # the profile's holes
    assert 0.0002 < np.std((noisy - depth)[valid]) < 0.002           # about 0.4 mm at 0.35 m
    det = ref.refine(_estimate(0.0, 0.0))
    assert det.wrist_seen is True and det.z_top == pytest.approx(0.008, abs=0.0015) and det.covered is False


def test_held_phone_gives_the_top_under_the_cup():
    # After the lift: the cup tip (TCP) at 150 mm, the phone hanging 6 mm under it, seen from the
    # wrist camera 200 mm above the cup (the tool length) and 60 mm off the tool axis.
    tcp = (0.0, 0.0, 0.150)
    model, depth = wrist_scene([(0.0, 0.0, 0.144, 0.0, 0.15, 0.075)], cam=(0.06, 0.0, 0.35))
    held = refiner_over(model, depth).held_phone((0.0, 0.0, 150.0))
    assert held is not None and held.path == "held"
    assert held.z_top == pytest.approx(0.144, abs=0.001)
    assert tcp[2] - (held.z_centre + held.thickness / 2) == pytest.approx(0.006, abs=0.001)   # the loop's hang


def test_held_phone_is_none_with_nothing_under_the_cup():
    model, depth = wrist_scene([], cam=(0.06, 0.0, 0.35))
    assert refiner_over(model, depth).held_phone((0.0, 0.0, 150.0)) is None


def test_seed_face_flag_defaults_to_false_on_a_detection():
    assert _estimate(0.0, 0.0).face_from_seed is False
# --- the split at the wrist (Area 3 step 5 at the hover) ----------------------------------
def tool_shadow(model, depth, cup_xy=(0.0, 0.0), cup_r=0.015, stalk_half=0.010, cam_z=0.35, tool_z=0.15):
    """Paint the tool into a wrist depth image: a cup of radius cup_r at cup_xy (the TCP, over the
    target), tool_z above the table, with the stalk running from it towards the flange, which sits
    beside the camera on its -x side, so the stalk leaves the image on that side; both are 200 mm
    under the camera. On the face the cup's shadow lands about 45 mm off the target towards -x and
    the stalk's shadow runs on from there, 17 mm wide (what the real view shows at the hover)."""
    H, W = depth.shape
    vv, uu = np.mgrid[0:H, 0:W]
    w = model.pixels_to_world(uu, vv, np.full((H, W), cam_z - tool_z))
    cup = np.hypot(w[..., 0] - cup_xy[0], w[..., 1] - cup_xy[1]) < cup_r
    stalk = (np.abs(w[..., 1] - cup_xy[1]) < stalk_half) & (w[..., 0] < cup_xy[0])
    out = depth.copy()
    out[cup | stalk] = cam_z - tool_z
    return out


SIDE_A = (0.0, 0.0, 0.008, 0.0, 0.15, 0.075)
SIDE_B = (0.0, 0.075, 0.008, 0.0, 0.15, 0.075)          # long sides touching: the seam at y = 37.5 mm
END_C = (0.15, 0.0, 0.008, 0.0, 0.15, 0.075)             # end to end with A: the seam at x = 75 mm


def test_wrist_split_two_touching_phones_under_the_cup_keeps_the_aimed_one():
    # Two coplanar phones side by side (a dark one and a white one, as the sim's phones differ),
    # aimed at A's centre as the overhead would (2 mm off): the plain face is pulled towards B by
    # over 20 mm; the split keeps A and reports B's centre.
    model, depth = wrist_scene([SIDE_A, SIDE_B])
    rgb = wrist_rgb(model, [SIDE_A, SIDE_B], [(40, 40, 45), (230, 230, 225)])
    plain = refiner_over(model, depth, rgb).refine(_estimate(0.002, 0.001))
    assert plain.wrist_shift_mm > 15.0 and abs(plain.y) > 0.015            # the pull
    ref = refiner_over(model, depth, rgb, split=True)
    det = ref.refine(_estimate(0.002, 0.001))
    assert det.wrist_seen is True and det.wrist_split_applied is True
    assert math.hypot(det.x, det.y) < 0.003 and det.z_top == pytest.approx(0.008, abs=0.001)
    assert abs((det.yaw_deg + 90) % 180 - 90) < 2.0
    assert det.wrist_neighbour is not None and det.wrist_neighbour[1] == pytest.approx(0.075, abs=0.004)
    assert det.wrist_seam_straddle is False and det.wrist_pick_shift_mm == 0.0 and det.covered is False
    assert ref.last_split["neighbours"] == 1 and ref.splits == 1
    # aimed at B, with the tool in view and D405 noise, the kept piece is B
    from cell.depth_noise import realsense_like
    noisy = realsense_like(tool_shadow(model, depth, cup_xy=(-0.003, 0.072)), "D405", np.random.default_rng(4))
    det = refiner_over(model, noisy, rgb, split=True).refine(_estimate(-0.003, 0.072))
    assert det.wrist_split_applied is True and det.y == pytest.approx(0.075, abs=0.005) and abs(det.x) < 0.003   # the noise's edge holes erode the far edge
    assert det.wrist_neighbour[1] == pytest.approx(0.0, abs=0.005)
    # the same pair in one colour on exact depth: the shape, the aim and the 5 mm cells place the seam
    det = refiner_over(model, depth, split=True).refine(_estimate(-0.003, 0.072))
    assert det.wrist_split_applied is True and det.y == pytest.approx(0.075, abs=0.003)


def test_wrist_split_at_the_seam_recentres_on_one_phone():
    # The overhead boxed both phones as one and aimed at the seam (the merged-box case): the
    # pick lands on one whole phone, not on the seam, and the other is the neighbour.
    model, depth = wrist_scene([SIDE_A, END_C])
    det = refiner_over(model, depth, split=True).refine(_estimate(0.075, 0.0))
    assert det.wrist_split_applied is True
    assert min(abs(det.x), abs(det.x - 0.15)) < 0.003 and abs(det.y) < 0.003
    assert det.wrist_shift_mm > 70.0                      # the loop's moved handler re-hovers over it
    other = 0.15 if abs(det.x) < 0.01 else 0.0
    assert det.wrist_neighbour[0] == pytest.approx(other, abs=0.03)


def test_wrist_split_leaves_one_phone_alone_unchanged():
    model, depth = wrist_scene([(0.0, 0.0, 0.008, 20.0, 0.15, 0.075)])
    plain = refiner_over(model, depth).refine(_estimate(0.002, -0.001))
    ref = refiner_over(model, depth, split=True)
    det = ref.refine(_estimate(0.002, -0.001))
    assert det.wrist_split_applied is False and det.wrist_neighbour is None
    assert ref.last_split["reason"] == "one phone under the cup" and ref.splits == 0 and ref.split_looks == 1
    assert (det.x, det.y, det.z_top, det.yaw_deg, det.tilt_deg) == (plain.x, plain.y, plain.z_top, plain.yaw_deg, plain.tilt_deg)
    # a phone the tool hides a band of is still one phone: the strip beyond the cup is merged back
    shadow = tool_shadow(model, depth)
    det = refiner_over(model, shadow, split=True).refine(_estimate(0.002, -0.001))
    assert det.wrist_split_applied is False and math.hypot(det.x - 0.002, det.y + 0.001) < 0.004


def test_wrist_split_merges_the_strip_the_tool_hides_but_not_two_phones_with_a_gap():
    # The stalk's shadow crossing A lengthwise (a tool parked beyond A's end; at the hover the
    # shadow only bites the side) cuts A into two strips. Aimed at the lower strip: the upper one
    # comes back to A, because the gap between them is blind (under the tool), and A's centre holds.
    model, depth = wrist_scene([SIDE_A])
    shadow = tool_shadow(model, depth, cup_xy=(0.13, 0.0))
    ref = refiner_over(model, shadow, split=True)
    det = ref.refine(_estimate(0.002, -0.026))
    assert math.hypot(det.x, det.y) < 0.004, (det.x, det.y)
    assert ref.last_split["merged"] == 1 and det.wrist_split_applied is False
    assert ref.last_split["kept_size_mm"][1] == pytest.approx(75.0, abs=6.0)
    # the same two strips with the table showing between them are two phones, not one
    model, depth = wrist_scene([(0.0, -0.028, 0.008, 0.0, 0.15, 0.019), (0.0, 0.028, 0.008, 0.0, 0.15, 0.019)])
    ref = refiner_over(model, depth, split=True)
    det = ref.refine(_estimate(0.002, -0.026))
    assert ref.last_split.get("merged", 0) == 0 and det.y == pytest.approx(-0.028, abs=0.003)


def test_wrist_split_can_be_asked_per_look_and_is_off_by_default():
    model, depth = wrist_scene([SIDE_A, SIDE_B])
    ref = refiner_over(model, depth)
    assert ref.refine(_estimate(0.002, 0.001)).wrist_split_applied is False
    assert ref.refine(_estimate(0.002, 0.001), split=True).wrist_split_applied is True
    assert refiner_over(model, depth, split=True).refine(_estimate(0.002, 0.001), split=False).wrist_split_applied is False


def test_wrist_seam_check_flags_a_cup_over_a_seam_and_moves_along_the_long_axis():
    from cell.perception_vision import _face_frame
    model, depth = wrist_scene([SIDE_A])
    ref = refiner_over(model, depth, split=True)
    # a whole phone's frame, and a neighbour whose points reach to 8 mm from the pick point
    rng = np.random.default_rng(0)
    face = np.column_stack([rng.uniform(-0.075, 0.075, 4000), rng.uniform(-0.0375, 0.0375, 4000), np.full(4000, 0.008)])
    frame = _face_frame(face)
    far = np.column_stack([rng.uniform(0.09, 0.12, 500), rng.uniform(-0.03, 0.03, 500), np.full(500, 0.008)])
    assert ref._seam_check([far], frame)[0] is False
    near = np.column_stack([rng.uniform(0.008, 0.03, 500), rng.uniform(-0.01, 0.01, 500), np.full(500, 0.008)])
    straddle, clearance, (dx, dy) = ref._seam_check([near], frame)
    assert straddle is True and clearance < 0.015
    assert dx == pytest.approx(-0.015, abs=2e-4) and dy == pytest.approx(0.0, abs=2e-4)   # 15 mm along the long axis, away from the seam
    # a seam running along the long axis: the move goes across, as far as the cup still fits
    beside = np.column_stack([rng.uniform(-0.02, 0.02, 500), rng.uniform(0.008, 0.03, 500), np.full(500, 0.008)])
    straddle, clearance, (dx, dy) = ref._seam_check([beside], frame)
    assert straddle is True and abs(dx) < 2e-4 and dy == pytest.approx(-0.015, abs=2e-4)
    # a narrow kept piece: nothing fits, no move
    strip = _face_frame(np.column_stack([rng.uniform(0.05, 0.075, 2000), rng.uniform(-0.0375, 0.0375, 2000), np.full(2000, 0.008)]))
    straddle, clearance, shift = ref._seam_check([np.column_stack([rng.uniform(0.076, 0.1, 500), rng.uniform(-0.03, 0.03, 500), np.full(500, 0.008)])], strip)
    assert straddle is True and shift == (0.0, 0.0)


@pytest.mark.parametrize("x,y", [(1.5, 0.0), (-1.5, 0.0), (0.0, 1.5), (0.0, -1.5), (1.5, 1.5)])
def test_wrist_estimate_outside_the_image_is_skipped_and_counted(x, y):
    """A phone spilled off the pile patch projects outside the wrist image: np.mgrid used to get
    a negative size (ValueError: negative dimensions are not allowed) in the dump40 recording."""
    model, depth = wrist_scene([(0.0, 0.0, 0.008, 0.0, 0.15, 0.075)])
    ref = refiner_over(model, depth)
    det = ref.refine(_estimate(x, y))
    assert det.wrist_seen is False and "outside" in ref.last_reason
    assert ref.out_of_frame == 1
    ref.refine(_estimate(x, y))
    assert ref.out_of_frame == 2


def test_region_points_off_the_frame_is_empty():
    from cell.perception_cloud import region_points
    model, depth = wrist_scene([(0.0, 0.0, 0.008, 0.0, 0.15, 0.075)])
    H, W = depth.shape
    pts, valid, _ = region_points(depth, model, (W + 50, W + 100, -80, -20))
    assert valid.sum() == 0


def test_cover_height_grows_with_the_depth_noise():
    """noise_x4: sigma of the D405 at 0.25 m is 1.7 mm, the fixed 3 mm cover height sat at 1.8 sigma and every face read covered."""
    from cell import depth_noise as DN
    from cell.perception_vision import WristDepthRefiner
    r = WristDepthRefiner.__new__(WristDepthRefiner)
    r.cover_height, r.depth_noise = 0.003, "D405"
    assert r.effective_cover_height(0.25) == 0.003                       # the benchmark's noise: unchanged
    r.depth_noise = "none"
    assert r.effective_cover_height(0.25) == 0.003
    saved = {k: dict(v) for k, v in DN.PROFILES.items() if v}
    try:
        for k in ("a", "b"):
            DN.PROFILES["D405"][k] *= 4
        r.depth_noise = "D405"
        assert r.effective_cover_height(0.25) > 0.0055
    finally:
        DN.PROFILES.update(saved)


def test_wrist_reads_the_face_width_and_keeps_its_cloud_for_the_jaw_check():
    """issue #167: the wrist face's width and length (the jaws open for the width) and the cloud round it (the pre-check)."""
    from cell import jaw_check as J
    from cell import tools as T
    model, depth = wrist_scene([(0.0, 0.0, 0.008, 20.0, 0.15, 0.075)])
    ref = refiner_over(model, depth)
    det = ref.refine(_estimate(0.002, -0.001))
    assert det.wrist_width == pytest.approx(0.075, abs=0.0005) and det.wrist_length == pytest.approx(0.15, abs=0.003)
    assert ref.last_cloud is not None and len(ref.last_cloud) > 1000
    assert ref.last_cloud[:, 2].max() < 0.008 + 0.06 + 1e-6
    acc = J.jaw_access(ref.last_cloud, (det.x, det.y), det.yaw_deg, det.wrist_width, det.z_top, 0.008, T.FINGERS)
    assert acc.ok and all(s.seen for s in acc.sides), acc.reason
    ref.refine(_estimate(0.30, 0.30))                                 # nothing there: no cloud kept
    assert ref.last_cloud is None
