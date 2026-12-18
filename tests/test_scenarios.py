"""Tests for cell.scenarios: the pile builders, the clutter objects, the lamp, the perception perturbations and the
accounting. Geometry and data only (usd-core and numpy); no Isaac Sim, no renderer, no GPU."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cell import geometry as G  # noqa: E402
from cell import phones as P  # noqa: E402
from cell import scenarios as S  # noqa: E402
from cell.catalogue import CATALOGUE  # noqa: E402


def _new_stage():
    st = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    return st


def _layout(name, n=None, seed=100):
    sc = S.SCENARIOS[name]
    return sc.layout(n or sc.default_n, seed, S.models_for(sc))


def test_every_scenario_builds_and_is_named():
    assert len(S.ORDER) == 19
    for name in S.ORDER:
        sc = S.SCENARIOS[name]
        L = sc.layout(sc.default_n, 100, S.models_for(sc))
        assert len(L.phones) == sc.default_n, name
        assert sc.summary and sc.expect
        names = [p.name for p in L.phones]
        assert len(set(names)) == len(names)
        for p in L.phones:
            assert p.z > 0 and math.isfinite(p.x) and math.isfinite(p.y)


def test_standard_pile_is_random_pile_as_data():
    """The same seed gives random_pile's positions, models and faces."""
    stage = _new_stage()
    rng = np.random.default_rng(100)
    prims = P.random_pile(stage, 10, G.PILE_SIZE, rng, centre=G.PILE_CENTRE, models=CATALOGUE, asset_dir=None) if False else None
    specs = S.standard(10, 100, CATALOGUE).phones
    rng = np.random.default_rng(100)
    models = list(CATALOGUE)
    for i, s in enumerate(specs):
        m = models[int(rng.integers(0, len(models) - 1 + 1))]
        seed = (0, 1, 2)[int(rng.integers(0, 3))]
        x = G.PILE_CENTRE[0] + float(rng.uniform(-G.PILE_SIZE / 2, G.PILE_SIZE / 2))
        y = G.PILE_CENTRE[1] + float(rng.uniform(-G.PILE_SIZE / 2, G.PILE_SIZE / 2))
        yaw = float(rng.uniform(0, 360))
        face_up = bool(rng.uniform(0, 1) < 0.5)
        assert (s.model, s.seed) == (m.name, seed)
        assert (s.x, s.y, s.yaw) == (x, y, yaw)
        assert s.face_up == face_up
        assert s.z == pytest.approx(m.size_m[2] / 2 + 0.03 + i * 0.012)


def test_screens_up_and_backs_up_keep_the_benchmark_positions():
    base = S.standard(10, 7, CATALOGUE).phones
    up, down = S.screens_up(10, 7, CATALOGUE).phones, S.backs_up(10, 7, CATALOGUE).phones
    assert all(p.face_up for p in up) and not any(p.face_up for p in down)
    assert [(p.x, p.y, p.model) for p in up] == [(p.x, p.y, p.model) for p in base] == [(p.x, p.y, p.model) for p in down]
    assert {p.roll for p in up} == {0.0} and {p.roll for p in down} == {180.0}


def test_on_edge_a_third_stand_or_lean():
    L = S.on_edge(12, 100, CATALOGUE)
    tilted = [p for p in L.phones if p.tag]
    assert len(tilted) == 4 and {p.tag for p in tilted} <= {"edge", "lean"}
    assert any(p.tag == "edge" for p in tilted)
    for p in tilted:
        r = abs(p.roll)
        assert 79.0 <= r <= 90.0
        m = P.get_model(p.model)
        assert p.z >= m.size_m[1] / 2 * math.sin(math.radians(r)) - 1e-9      # clear of the table
    flat = [p for p in L.phones if not p.tag]
    assert all(p.roll in (0.0, 180.0) for p in flat)


def test_tight_stack_is_one_small_patch():
    L = S.tight_stack(12, 100, CATALOGUE)
    xs = [p.x for p in L.phones]; ys = [p.y for p in L.phones]
    assert max(xs) - min(xs) <= 0.10 + 1e-9 and max(ys) - min(ys) <= 0.10 + 1e-9
    zs = [p.z for p in L.phones]
    assert zs == sorted(zs)                                                   # each later phone starts higher


def test_reach_edge_has_phones_inside_at_and_outside_the_reach():
    L = S.reach_edge(13, 100, CATALOGUE)
    r = [math.hypot(p.x, p.y) for p in L.phones]
    inside = [v for v in r if S.REACH_NEAR_M + 0.04 < v < S.REACH_FAR_M - 0.01]
    outside = [v for v in r if v > S.REACH_FAR_M + 0.02]
    assert len(inside) >= 4 and len(outside) >= 3, (inside, outside)
    assert any(v > 1.2 for v in r)                                            # the one by the upright
    assert any("near the base" in p.tag for p in L.phones)
    # every one is on a table, and none sits on a pad or the station
    for p in L.phones:
        assert abs(p.x) < G.TABLE_HALF_LENGTH and abs(p.y) < G.TABLE_HALF_SPAN
        assert p.x > -0.10
    fx, fh = G.footprint(G.D435_HFOV_DEG, G.OVERHEAD_CAMERA_Z)
    cy = G.OVERHEAD_CAMERAS["cam1"][1]
    assert all(cy - fh / 2 + 0.05 < p.y < cy + fh / 2 - 0.05 for p in L.phones)   # in the overhead's view
    for i, a in enumerate(L.phones):
        for b in L.phones[i + 1:]:
            assert math.hypot(a.x - b.x, a.y - b.y) > 0.15                       # none touching


def test_off_camera_phones_are_outside_the_footprint_and_inside_reach():
    L = S.off_camera(9, 100, CATALOGUE)
    off = [p for p in L.phones if p.tag == "off camera"]
    assert len(off) == 3 and len(L.phones) == 9
    fx, fh = G.footprint(G.D435_HFOV_DEG, G.OVERHEAD_CAMERA_Z)
    ymin = G.OVERHEAD_CAMERAS["cam1"][1] - fh / 2                           # about -0.18 m
    for p in off:
        assert p.y < ymin - 0.10                                              # clear of the straight-down footprint's edge, phone width included
        assert math.hypot(p.x, p.y) < S.REACH_FAR_M
        assert pad_clear(p.x, p.y)
    others = [p for p in L.phones if p.tag != "off camera"]
    assert all(ymin < p.y - 0.03 for p in others)


def pad_clear(x, y):
    zones = G.brand_zones()
    return all(math.hypot(x - zx, y - zy) > 0.2 for zx, zy, _ in zones.values())


def test_stuck_pair_welds_two_phones_side_by_side():
    L = S.stuck_pair(8, 100, CATALOGUE)
    welded = [i for i, p in enumerate(L.phones) if p.weld_to is not None]
    assert len(welded) == 2
    for i in welded:
        b = L.phones[i]
        a = L.phones[b.weld_to]
        assert b.weld_to < i and a.tag == b.tag == "welded pair" and a.yaw == b.yaw
        ma, mb = P.get_model(a.model), P.get_model(b.model)
        assert math.hypot(a.x - b.x, a.y - b.y) == pytest.approx((ma.size_m[1] + mb.size_m[1]) / 2 + 0.0015)
        (a0, a1, a2), (b0, b1, b2) = b.weld_local
        # the anchors are one world point: in a's frame it is at +y half a's width plus half the gap, in b's at -y half b's width
        assert a1 == pytest.approx(ma.size_m[1] / 2 + 0.00075) and b1 == pytest.approx(-mb.size_m[1] / 2 - 0.00075)
        assert a2 + (a.z) == pytest.approx(b.z + b2)               # same height in the world
    # welded phones are side by side: their long axes are parallel and the pair is about 0.15 m wide
    assert max(P.get_model(p.model).size_m[1] for p in L.phones) < 0.08


def test_welds_become_fixed_joints_on_a_stage(tmp_path):
    stage = _new_stage()
    L = S.stuck_pair(6, 100, CATALOGUE)
    prims = S.spawn_layout(stage, L, prefix="/World/phones", asset_root=tmp_path)
    joints = [p for p in stage.Traverse() if p.IsA(UsdPhysics.FixedJoint)]
    assert len(joints) == sum(1 for p in L.phones if p.weld_to is not None) == 2
    j = UsdPhysics.FixedJoint(joints[0])
    b0, b1 = j.GetBody0Rel().GetTargets()[0], j.GetBody1Rel().GetTargets()[0]
    assert str(b0).startswith("/World/phones/") and str(b1).startswith("/World/phones/") and b0 != b1
    assert len(prims) == 6


def test_pads_full_is_one_brand_and_sixty_is_sixty():
    sc = S.SCENARIOS["pads_full"]
    ms = S.models_for(sc)
    assert {m.brand for m in ms} == {"apple"}
    L = sc.layout(24, 100, ms)
    assert len(L.phones) == 24 and {P.get_model(p.model).brand for p in L.phones} == {"apple"}
    assert len(S.SCENARIOS["sixty"].layout(60, 100, CATALOGUE).phones) == 60


def test_clutter_layout_has_one_of_each_and_they_do_not_overlap():
    L = _layout("clutter")
    assert [c.kind for c in L.clutter] == list(S.CLUTTER_ORDER)
    for i, a in enumerate(L.clutter):
        for b in L.clutter[i + 1:]:
            assert math.hypot(a.x - b.x, a.y - b.y) > 0.10


@pytest.mark.parametrize("kind", list(S.CLUTTER))
def test_clutter_objects_are_rigid_bodies_with_collision_and_the_stated_size(kind):
    stage = _new_stage()
    builder, size, mass, _ = S.CLUTTER[kind]
    prim = S.spawn_clutter(stage, S.ClutterSpec(kind, kind, 0.4, 0.1, 0.05, 0.0))
    assert prim.HasAPI(UsdPhysics.RigidBodyAPI)
    assert UsdPhysics.MassAPI(prim).GetMassAttr().Get() == pytest.approx(mass)
    colliders = [c for c in Usd.PrimRange(prim) if c.HasAPI(UsdPhysics.CollisionAPI)]
    assert colliders
    rng = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]).ComputeWorldBound(prim).ComputeAlignedRange()
    got = [rng.GetMax()[i] - rng.GetMin()[i] for i in range(3)]
    for g, s in zip(got, size):
        assert g == pytest.approx(s, rel=0.12, abs=0.0035)


def test_flat_box_is_phone_sized_and_the_case_is_hollow():
    stage = _new_stage()
    S.spawn_clutter(stage, S.ClutterSpec("flat_box", "b", 0, 0, 0.01))
    S.spawn_clutter(stage, S.ClutterSpec("phone_case", "c", 0.3, 0, 0.01))
    box = UsdGeom.Xformable(stage.GetPrimAtPath("/World/clutter/b/body")).GetOrderedXformOps()[-1].Get()
    assert tuple(round(v, 3) for v in box) == (0.150, 0.075, 0.008)
    walls = [p.GetName() for p in stage.GetPrimAtPath("/World/clutter/c").GetChildren()]
    assert sorted(walls) == ["floor", "wall_e", "wall_n", "wall_s", "wall_w"]       # a tray, no lid
    floor = UsdGeom.Xformable(stage.GetPrimAtPath("/World/clutter/c/floor")).GetOrderedXformOps()[-1].Get()
    assert floor[2] <= 0.0021                                                       # a thin shell


def test_torus_mesh_is_closed_and_the_right_size():
    pts, counts, idx = S.torus_mesh(0.032, 0.008)
    assert len(counts) == 32 * 12 and len(idx) == 4 * len(counts) and max(idx) == len(pts) - 1
    r = [math.hypot(p[0], p[1]) for p in pts]
    assert max(r) == pytest.approx(0.040, abs=1e-6) and min(r) == pytest.approx(0.024, abs=1e-6)
    assert max(p[2] for p in pts) == pytest.approx(0.008, abs=1e-6)
    # every vertex is used by exactly four quads (a closed grid)
    from collections import Counter
    assert set(Counter(idx).values()) == {4}


def test_coin_is_a_quarter():
    stage = _new_stage()
    S.spawn_clutter(stage, S.ClutterSpec("coin", "q", 0, 0, 0.01))
    cyl = UsdGeom.Cylinder(stage.GetPrimAtPath("/World/clutter/q/coin"))
    assert cyl.GetRadiusAttr().Get() == pytest.approx(0.01213) and cyl.GetHeightAttr().Get() == pytest.approx(0.00175)


def test_lamp_is_one_directional_light_leaning_off_vertical():
    stage = _new_stage()
    light = S.add_lamp(stage, intensity=5000.0, tilt_deg=6.0)
    assert light.GetPrim().IsA(UsdLux.DistantLight) and light.GetIntensityAttr().Get() == 5000.0
    m = UsdGeom.Xformable(light.GetPrim()).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    shine = m.TransformDir(Gf.Vec3d(0, 0, -1))                                    # a distant light shines along -Z
    off = math.degrees(math.acos(-shine[2]))
    assert off == pytest.approx(6.0, abs=1e-6)


def test_dark_back_asset_has_a_plain_dark_back(tmp_path):
    from PIL import Image
    d = S.ensure_dark_asset("iphone_11", 1, tmp_path)
    img = np.array(Image.open(Path(d) / "iphone_11_s1" / "back.png").convert("L")).astype(float)
    assert img.mean() < 40 and img.std() < 3.0
    # the phone asset and its other faces are the generator's
    assert (Path(d) / "iphone_11_s1" / "phone.usda").exists() and (Path(d) / "iphone_11_s1" / "screen.png").exists()


def test_spawn_layout_places_tilted_phones_with_the_roll(tmp_path):
    stage = _new_stage()
    L = _layout("on_edge")
    S.spawn_layout(stage, L, asset_root=tmp_path)
    for spec in L.phones:
        prim = stage.GetPrimAtPath(f"/World/phones/{spec.name}")
        m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        zaxis = m.TransformDir(Gf.Vec3d(0, 0, 1))
        tilt = math.degrees(math.acos(max(-1, min(1, abs(zaxis[2])))))
        want = abs(((spec.roll + 180) % 360) - 180)
        want = min(want, 180 - want)
        assert tilt == pytest.approx(want, abs=0.5)
        t = m.ExtractTranslation()
        assert (t[0], t[1]) == pytest.approx((spec.x, spec.y), abs=1e-6)


def test_spawn_layout_with_clutter_keeps_it_out_of_the_phones_prefix(tmp_path):
    stage = _new_stage()
    S.spawn_layout(stage, _layout("clutter"), asset_root=tmp_path)
    assert len(stage.GetPrimAtPath("/World/phones").GetChildren()) == 10
    assert len(stage.GetPrimAtPath(S.CLUTTER_PREFIX).GetChildren()) == 5


def test_perturb_matrix_moves_the_pose_by_the_stated_amounts():
    M = np.eye(4)
    M[:3, :3] = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1.0]])
    M[3, :3] = (0.0, 0.18, 1.64)
    for az in (0.0, 37.0, 200.0):
        M2 = S.perturb_matrix(M, 5.0, 1.0, az)
        dt, da = S.pose_error(M, M2)
        assert dt == pytest.approx(5.0, abs=1e-6) and da == pytest.approx(1.0, abs=1e-6)
        assert np.allclose(M2[:3, :3] @ M2[:3, :3].T, np.eye(3), atol=1e-12)         # still a rotation
    assert np.allclose(S.perturb_matrix(M, 0.0, 0.0), M)


def test_perturbed_pose_shifts_a_floor_point_by_about_30_mm():
    """One degree at 1.64 m is about 29 mm on the table: the scenario's effect size."""
    M = np.eye(4); M[3, :3] = (0.0, 0.18, 1.64)
    bad = S.perturb_matrix(M, 0.0, 1.0, 0.0)
    def floor_hit(Mc, ray_cam):
        d = np.array(ray_cam) @ Mc[:3, :3]
        t = -Mc[3, 2] / d[2]
        return Mc[3, :3] + t * d
    ray = (0.0, 0.0, -1.0)
    shift = np.linalg.norm(floor_hit(bad, ray)[:2] - floor_hit(M, ray)[:2]) * 1000
    assert shift == pytest.approx(1.64 * math.tan(math.radians(1.0)) * 1000, rel=0.02)


def test_noise_scaling_multiplies_sigma_and_restores():
    from cell import depth_noise as DN
    z = np.array([0.25, 1.0, 1.64])
    s0 = {k: DN.sigma(z, k).copy() for k in ("D435", "D405")}
    restore = S.scale_noise_profiles(2.0)
    try:
        for k in s0:
            assert np.allclose(DN.sigma(z, k), 2.0 * s0[k])
    finally:
        restore()
    for k in s0:
        assert np.allclose(DN.sigma(z, k), s0[k])
    restore = S.scale_noise_profiles(4.0)
    assert np.allclose(DN.sigma(z, "D435"), 4.0 * s0["D435"])
    restore()


def test_classify_final_states():
    zones = G.brand_zones()
    ax, ay, _ = zones["apple"]
    assert S.classify_final(ax, ay, 0.01, (0.5, 0.15), zones) == "pad:apple"
    assert S.classify_final(0.5, 0.15, 0.004, (0.5, 0.15), zones) == "left"
    assert S.classify_final(0.2, -0.9, 0.004, (0.5, 0.15), zones) == "stray"
    assert S.classify_final(0.2, -0.9, -2.0, (0.5, 0.15), zones) == "fell"
    assert S.classify_final(0.3, 0.0, 0.2, (0.5, 0.15), zones) == "held"
    assert S.classify_final(0.4, -0.58, 0.004, (0.4, -0.58), zones) == "left"        # an off-camera phone never taken
    assert S.classify_final(0.4, -0.40, 0.004, (0.4, -0.58), zones) == "stray"       # moved 18 cm and left outside the pile
    assert S.classify_final(ax, ay, 0.17, (0.5, 0.15), zones) == "pad:apple"          # a tall stack on a pad is still the pad


def test_summarize_outcome_counts_what_an_operator_has_to_handle():
    zones = G.brand_zones()
    rows = [S.PickRow(1, "a", "m", "apple", "ok", 12.0), S.PickRow(2, "b", "m", "samsung", "ok", 14.0),
            S.PickRow(3, "c", "m", "", "skipped", 3.0, "skipped: covered"), S.PickRow(4, "d", "m", "apple", "failed", 10.0, "grip")]
    finals = {"a": {"state": "pad:apple", "brand": "apple", "model": "iphone_x"},
              "b": {"state": "pad:apple", "brand": "samsung", "model": "galaxy_s8"},             # wrong pad
              "c": {"state": "left", "brand": "google", "model": "pixel"},
              "d": {"state": "stray", "brand": "apple", "model": "iphone_4"},
              "e": {"state": "pad:unknown", "brand": "other", "model": "lg_g4"},
              "f": {"state": "held", "brand": "apple", "model": "iphone_6"}}
    s = S.summarize_outcome(rows, finals, zones, held_ever=["d", "f"], clutter_finals={"coin": {"state": "pad:other"}, "coil": {"state": "left"}}, clutter_gripped=1)
    assert (s["picks_ok"], s["picks_attempted"], s["skipped"]) == (2, 3, 1)
    assert s["wrong_pad"] == 1 and s["unknown"] == 1 and s["strays"] == 1 and s["held"] == 1 and s["left"] == 1
    assert s["drops"] == 2                                   # d ended a stray and f is still held, both were gripped
    assert s["operator_items"] == 1 + 1 + 1 + 1 + 1          # unknown, stray, held, left, the coin on a pad
    assert s["cycle_s"] == pytest.approx(13.0)
    causes = S.failure_causes(rows, s, ["extra"])
    assert "grip 1" in causes and "wrong pad 1" in causes and "skipped (covered)" in causes and causes.endswith("extra")
    line = S.result_line("x", 100, s, 1.5, causes)
    assert line.startswith("RESULT scenario: x seed 100: picks_ok 2/3, skipped 1, unknown 1, wrong_pad 1, drops 2, strays 1, operator_items 5, cycle_s 13.0, wall_min 1.5, failures: ")


def test_parse_pick_line_reads_the_loops_own_lines():
    ok = "RESULT pick 3: /World/phones/phone_02 (galaxy_s8) -> samsung: OK, 11.9 s, 12 mm off centre, stack 2"
    r = S.parse_pick_line(ok)
    assert (r.n, r.path, r.model, r.zone, r.status, r.cycle_s) == (3, "/World/phones/phone_02", "galaxy_s8", "samsung", "ok", 11.9)
    swapped = "RESULT pick 4: /World/phones/phone_05 (pixel) (aimed at /World/phones/phone_01) -> google: FAILED, 9.0 s, codes [100], stack 1"
    assert S.parse_pick_line(swapped).status == "failed"
    sk = "RESULT pick 5: det_3 (unknown) -> unknown: SKIPPED at the hover, 4.2 s, covered"
    assert S.parse_pick_line(sk).status == "skipped"
    st = "RESULT pick 6: p (m) -> apple: STOPPED, 3.1 s, controller code 1"
    assert S.parse_pick_line(st).status == "stopped"
    assert S.parse_pick_line("RESULT try 1: foo") is None


def test_row_text_has_the_table_columns():
    d = {"scenario": "dim", "seed": 100, "n_phones": 10, "wall_min": 7.25, "failure_causes": "none",
         "summary": {"picks_ok": 9, "picks_attempted": 10, "skipped": 1, "unknown": 2, "wrong_pad": 0, "drops": 0, "strays": 0, "operator_items": 3, "cycle_s": 12.34}}
    row = S.row_text(d, "scenario-dim-100.log")
    assert row == "| dim | 100 | 10 | 9/10 | 1 | 2 | 0 | 0 | 0 | 3 | 12.3 | 7.2 | none | scenario-dim-100.log |"
    assert row.count("|") == 15
    skip = S.row_text({"scenario": "drop_30", "seed": 100, "skipped_reason": "no knob"}, "l.log")
    assert skip.count("|") == 15 and "skipped: no knob" in skip


def test_sim_arm_seal_leak_draws_only_for_a_grip_that_holds_something():
    """SimArm._maybe_leak without Isaac: a stub with the pieces the method touches."""
    from cell.arm_sim import SimArm
    arm = SimArm.__new__(SimArm)
    calls, held = [], ["/World/phones/phone_00"]
    arm.gripper = type("G", (), {"apply_gripper_action": lambda self, v: calls.append(v)})()
    arm.gripper_paths = ["a", "b"]
    arm._step = lambda: None
    arm.gripped_object = lambda: held[0]
    assert arm._maybe_leak() is False and calls == []                      # rate 0: never, and no draw
    arm.set_seal_failures(1.0, seed=3)
    assert arm._maybe_leak() is True and calls == [[-0.5, -0.5]] and arm.seal_leaks == 1
    held[0] = None
    assert arm._maybe_leak() is False and arm.seal_leaks == 1              # nothing held: no leak, no draw
    arm.set_seal_failures(0.25, seed=3)
    held[0] = "/World/phones/phone_01"
    n = sum(arm._maybe_leak() for _ in range(2000))
    assert 400 < n < 600                                                   # about a quarter
    arm.set_seal_failures(0.25, seed=3)
    again = sum(arm._maybe_leak() for _ in range(2000))
    assert again == n                                                      # seeded
