"""GroundTruthPerception on a plain USD stage (no Isaac Sim)."""
import math

import numpy as np
from pxr import Usd, UsdGeom

from cell import phones as P
from cell.perception import GroundTruthPerception


def make_stage():
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, "/World/phones")
    return stage


def test_single_phone_pose_and_label():
    stage = make_stage()
    P.spawn_phone(stage, "/World/phones/a", "bravo", (0.40, -0.20, 0.004), yaw_deg=30, face_up=True, seed=0)
    dets = GroundTruthPerception(stage).find_phones()
    assert len(dets) == 1
    d = dets[0]
    assert d.model == "bravo"
    assert abs(d.x - 0.40) < 1e-6 and abs(d.y + 0.20) < 1e-6
    assert abs(d.yaw_deg - 30) < 0.5
    assert d.face_up is True
    assert 0.004 < d.z_top < 0.013          # centre at 4 mm, half thickness above it
    assert d.tilt_deg < 0.5 and not d.covered


def test_face_down_and_yaw_wrap():
    stage = make_stage()
    P.spawn_phone(stage, "/World/phones/a", "alpha", (0.0, 0.0, 0.004), yaw_deg=200, face_up=False, seed=1)
    d = GroundTruthPerception(stage).find_phones()[0]
    assert d.face_up is False
    assert abs(d.yaw_deg - 20) < 0.5         # 200 deg is the same long axis as 20 deg


def test_covered_phone_is_picked_last():
    stage = make_stage()
    P.spawn_phone(stage, "/World/phones/low", "charlie", (0.30, 0.00, 0.004), yaw_deg=0, seed=0)
    P.spawn_phone(stage, "/World/phones/high", "delta", (0.33, 0.02, 0.012), yaw_deg=40, seed=0)  # lying on 'low'
    P.spawn_phone(stage, "/World/phones/free", "echo", (0.60, 0.30, 0.004), yaw_deg=90, seed=0)
    per = GroundTruthPerception(stage)
    by_path = {d.path.split("/")[-1]: d for d in per.find_phones()}
    assert by_path["low"].covered is True
    assert by_path["high"].covered is False and by_path["free"].covered is False
    order = [d.path.split("/")[-1] for d in per.pick_order()]
    assert order[0] == "high"                # highest uncovered first
    assert "low" not in order                # covered phones wait for the next pass


def test_pick_point_is_top_centre():
    stage = make_stage()
    P.spawn_phone(stage, "/World/phones/a", "golf", (0.1, 0.2, 0.004), yaw_deg=0, seed=2)
    d = GroundTruthPerception(stage).find_phones()[0]
    x, y, z = d.pick_point()
    assert (x, y) == (d.x, d.y) and z == d.z_top


def test_ground_truth_brand_defaults_to_other_for_the_stand_ins():
    stage = make_stage()
    P.spawn_phone(stage, "/World/phones/a", "bravo", (0.40, -0.20, 0.004), yaw_deg=0, face_up=True, seed=0)
    d = GroundTruthPerception(stage).find_phones()[0]
    assert d.brand == ("other" if not hasattr(P.get_model("bravo"), "brand") else P.get_model("bravo").brand)
    assert d.brand_confidence is None      # ground truth is not scored


def test_ground_truth_brand_prefers_the_prim_attribute():
    from pxr import Sdf
    stage = make_stage()
    prim = P.spawn_phone(stage, "/World/phones/a", "alpha", (0.0, 0.0, 0.004), yaw_deg=0, face_up=True, seed=0)
    prim.CreateAttribute("phone:brand", Sdf.ValueTypeNames.String).Set("google")
    d = GroundTruthPerception(stage).find_phones()[0]
    assert d.brand == "google"


def test_brand_of_model_unknown_name_is_none():
    from cell.perception import brand_of_model
    assert brand_of_model("no_such_phone") is None
    assert brand_of_model(None) is None
    assert brand_of_model("alpha") == getattr(P.get_model("alpha"), "brand", "other")
