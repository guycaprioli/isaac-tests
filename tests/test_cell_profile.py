"""The cell profile (issue #184): load and validation, unset-field refusal, hash stability, the environment
refusal and the environment-switch registry. CPU only, standard library plus pytest."""
import hashlib
import json
import os
import re
import shutil
import sys

import pytest

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)

from cell import cell_profile as CP          # noqa: E402
from cell import env_switches as ES          # noqa: E402

PROFILE = os.path.join(HERE, "profiles", "cell-v1.toml")

# The camera file of PR #195 (profiles/cell-profile-cameras-v1.json), trimmed to the fields the profile checks.
CAMERAS = {
    "unexpected_devices": "refuse", "calibration_dir": "calib",
    "cameras": {
        "cam1": {"role": "overhead", "serial": "000000000001", "model": "D455", "width": 1280, "height": 800,
                 "depth_width": 1280, "depth_height": 720, "fps": 30, "crop": [1280, 720], "min_usb": 3.0},
        "cam2": {"role": "overhead", "serial": "000000000002", "model": "D455", "width": 1280, "height": 800,
                 "depth_width": 1280, "depth_height": 720, "fps": 30, "crop": [1280, 720], "min_usb": 3.0},
        "wrist": {"role": "wrist", "serial": "243322071016", "model": "D435", "width": 848, "height": 480, "fps": 30},
        "station": {"role": "station", "serial": "000000000003", "model": "D405", "width": 640, "height": 480,
                    "fps": 30, "depth": False},
    },
}


def text():
    with open(PROFILE, encoding="utf-8") as fh:
        return fh.read()


def root_with(tmp_path, cameras=CAMERAS, models=True):
    """A repo-like root holding the camera file and (optionally) fake model files matching a rewritten profile."""
    (tmp_path / "profiles").mkdir(exist_ok=True)
    if cameras is not None:
        (tmp_path / "profiles" / "cell-profile-cameras-v1.json").write_text(json.dumps(cameras))
    return str(tmp_path)


def filled(tmp_path, serials=True):
    """The shipped profile with every unset field filled by a test value, and the files it names faked under a
    temporary root, so that a real run is allowed: the base for the refusal tests."""
    t = text()
    det = tmp_path / "runs" / "det.pt"
    det.parent.mkdir(parents=True, exist_ok=True)
    det.write_bytes(b"detector")
    cl = tmp_path / "runs" / "clf"
    cl.mkdir(exist_ok=True)
    (cl / "brand-resnet18.pt").write_bytes(b"weights")
    (cl / "brand-calibration.json").write_bytes(b"{}")
    sha = lambda b: hashlib.sha256(b).hexdigest()
    t = t.replace('path = "runs/phone-detector-v2/weights/best.pt"', 'path = "runs/det.pt"')
    t = t.replace("8f74432e3b476b323ef350dc3444c36511559fa8d019b973c5315096419cd9d8", sha(b"detector"))
    fills = {
        "tool.ft_sensor_height_m_caliper": "0.0616", "tcp_touch_off_mm": "[0.0, 0.0, 191.1, 0.0, 0.0, 0.0]",
        "payload_kg": "1.3", "payload_cog_mm": "[0.0, 0.0, 80.0]", "collision_sensitivity": "3",
        "ft_collision_threshold_n": "50.0", "setdown_force_limit_n": "20.0", "survey": '"test"',
        "run_dir": '"runs/clf"', "classifier.sha256": f'"{sha(b"weights")}"',
        "calibration_sha256": f'"{sha(b"{}")}"', "threshold": "0.9", "station_threshold": "0.9",
        "transit_tcp_mm_s": "200.0", "floor_z_m": "0.01",
    }
    out = []
    for line in t.splitlines():
        if "{ unset =" in line and not line.lstrip().startswith("#"):
            key = line.split("=", 1)[0].strip()
            line = f"{key} = 1000.0"
            for k, v in fills.items():
                if key == k.split(".")[-1] or key.startswith(k):
                    line = f"{key} = {v}"
            if key == "sha256":
                line = f'sha256 = "{sha(b"weights")}"'
        out.append(line)
    cams = json.loads(json.dumps(CAMERAS))
    if serials:
        for i, c in enumerate(cams["cameras"].values()):
            c["serial"] = f"12345678{i}"
    root = root_with(tmp_path, cams)
    return "\n".join(out) + "\n", root


# ----- load and validation ---------------------------------------------------------------------------------------
def test_shipped_profile_loads_and_is_the_real_stack():
    p = CP.load(PROFILE)
    assert p.get("format") == "cell-profile-v1"
    assert p.get("tool.stack") == "stand"                     # not cell/tools.py DEFAULT_STACK
    assert p.get("tool.tools.vacuum5.tcp_offset_mm")[2] == pytest.approx(191.1)
    assert p.get("limits.ceiling_z_m") == pytest.approx(1.12)
    assert p.get("cameras.overhead_lens_z_m") == pytest.approx(1.2)
    assert p.get("cameras.overhead_stream") == {"model": "D455", "width": 1280, "height": 800, "depth_width": 1280, "depth_height": 720, "crop": [1280, 720], "fps": 30}
    assert p.get("batch.phones") == 40


def test_tcp_is_tool_plus_stack():
    p = CP.load(PROFILE)
    stack_mm = (p.get("tool.ft_sensor_height_m_vendor_step") + p.get("tool.stand_plate_m")) * 1000
    own_mm = p.get("tool.tools.vacuum5.own_length_m") * 1000
    assert p.get("tool.tools.vacuum5.tcp_offset_mm")[2] == pytest.approx(own_mm + stack_mm)


def test_pads_match_geometry():
    from cell import geometry as G
    p = CP.load(PROFILE)
    layout = p.get("pads.layout")
    ref = G.pad_layout()
    assert set(layout) == set(ref) and len(layout) == 19      # 18 pads and the reject area
    for name, (x, y, yaw) in ref.items():
        assert layout[name][0] == pytest.approx(x, abs=1e-4)
        assert layout[name][1] == pytest.approx(y, abs=1e-4)
        assert layout[name][2] == pytest.approx(yaw, abs=0.01)
    assert tuple(p.get("pads.size_m")) == pytest.approx(G.PAD_SIZE)
    assert tuple(p.get("pads.reject_size_m")) == pytest.approx(G.REJECT_SIZE)
    assert p.get("pads.reject_capacity") == G.REJECT_CAPACITY
    assert tuple(p.get("pads.station_xy_m")) == pytest.approx(G.STATION)


def test_ceiling_matches_code():
    from cell import arm
    assert CP.load(PROFILE).get("limits.ceiling_z_m") == pytest.approx(arm.DEFAULT_CEILING_Z_M)


def test_classifier_left_unset_with_both_candidates():
    p = CP.load(PROFILE)
    with pytest.raises(CP.ProfileError, match="unset"):
        p.get("models.classifier.threshold")
    cands = p.data["models"]["classifier"]["candidates"]
    assert {c["run_dir"] for c in cands} == {"runs/classify-v1", "runs/classify-v2"}
    assert {round(c["threshold"], 3) for c in cands} == {0.826, 0.95}


@pytest.mark.parametrize("edit, match", [
    (('format = "cell-profile-v1"', 'format = "cell-profile-v0"'), "format"),
    (('stack = "stand"', 'stack = "quad"'), "tool.stack"),
    (("ceiling_z_m = 1.12", 'ceiling_z_m = "high"'), "ceiling_z_m"),
    (("max_stack = 8 ", "max_stack = 8.5 "), "max_stack"),
    (("ceiling_z_m = 1.12", "# ceiling gone"), "ceiling_z_m missing"),
    (('payload_kg = { unset = "', 'payload_kg = { unsett = "'), "payload_kg"),
    (("guard_required = true", "guard_required = 1"), "guard_required"),
    (("apple-1 = [-0.4555, -0.0640, 8.0]", "apple-1 = [-0.4555, -0.0640]"), "apple-1"),
    (('format = "cell-profile-v1"', 'format = "cell-profile-v1"\nextra = 1'), "unknown top-level"),
    (('active = "vacuum5"', 'active = "fingers"'), "active tool"),
])
def test_validation_rejects(edit, match):
    t = text()
    assert edit[0] in t
    with pytest.raises(CP.ProfileError, match=match):
        CP.loads(t.replace(edit[0], edit[1], 1))


def test_get_never_returns_an_unset_marker():
    p = CP.load(PROFILE)
    with pytest.raises(CP.ProfileError, match="caliper"):
        p.get("tool.ft_sensor_height_m_caliper")
    with pytest.raises(KeyError):
        p.get("tool.no_such_field")


def test_camera_file_mismatch_is_an_error(tmp_path):
    bad = json.loads(json.dumps(CAMERAS))
    bad["cameras"]["cam1"]["fps"] = 15
    with pytest.raises(CP.ProfileError, match="cam1 stream"):
        CP.loads(text(), root=root_with(tmp_path, bad))
    bad = json.loads(json.dumps(CAMERAS))
    del bad["cameras"]["station"]
    with pytest.raises(CP.ProfileError, match="roles"):
        CP.loads(text(), root=root_with(tmp_path, bad))


# ----- unset-field refusal ---------------------------------------------------------------------------------------
def test_shipped_profile_refuses_a_real_run_listing_unset_fields():
    p = CP.load(PROFILE)
    unset = dict(p.unset_fields())
    for f in ("tool.ft_sensor_height_m_caliper", "models.classifier.threshold", "speeds.carry_acc_cap_mm_s2",
              "limits.floor_z_m.pads", "cameras.cam1.serial"):
        assert f in unset
    with pytest.raises(CP.RealRunRefused) as e:
        CP.check_real_run(p, environ={}, check_models=False)
    assert any("ft_sensor_height_m_caliper" in r for r in e.value.reasons)
    assert len(e.value.reasons) == len(unset)


def test_placeholder_serials_are_unset(tmp_path):
    p = CP.loads(text(), root=root_with(tmp_path))
    unset = dict(p.unset_fields())
    assert "cameras.file" not in unset
    assert {"cameras.cam1.serial", "cameras.cam2.serial", "cameras.station.serial"} <= set(unset)
    assert "cameras.wrist.serial" not in unset


def test_filled_profile_allows_a_real_run(tmp_path):
    t, root = filled(tmp_path)
    p = CP.loads(t, root=root)
    assert p.unset_fields() == []
    CP.check_real_run(p, environ={})                          # no exception


def test_one_unset_field_refuses(tmp_path):
    t, root = filled(tmp_path)
    t = t.replace("payload_kg = 1.3", 'payload_kg = { unset = "arm day" }')
    with pytest.raises(CP.RealRunRefused, match="payload_kg"):
        CP.check_real_run(CP.loads(t, root=root), environ={})


def test_placeholder_serial_refuses(tmp_path):
    t, root = filled(tmp_path, serials=False)
    with pytest.raises(CP.RealRunRefused, match="cameras.cam1.serial"):
        CP.check_real_run(CP.loads(t, root=root), environ={})


def test_changed_model_file_refuses(tmp_path):
    t, root = filled(tmp_path)
    (tmp_path / "runs" / "det.pt").write_bytes(b"another detector")
    with pytest.raises(CP.RealRunRefused, match="det.pt sha256"):
        CP.check_real_run(CP.loads(t, root=root), environ={})
    os.remove(tmp_path / "runs" / "det.pt")
    with pytest.raises(CP.RealRunRefused, match="det.pt missing"):
        CP.check_real_run(CP.loads(t, root=root), environ={})


# ----- hash stability --------------------------------------------------------------------------------------------
def test_hash_is_stable_and_short():
    a, b = CP.load(PROFILE), CP.load(PROFILE)
    assert CP.profile_hash(a) == CP.profile_hash(b) == a.hash
    assert len(a.hash) == CP.SHA_PREFIX and int(a.hash, 16) >= 0
    assert CP.profile_hash() == a.hash                        # the default profile


def test_hash_ignores_comments_whitespace_and_key_order():
    t = text()
    base = CP.loads(t).hash
    no_comments = "\n".join("" if l.lstrip().startswith("#") else re.split(r"\s{2,}#", l)[0].rstrip() for l in t.splitlines())
    assert no_comments.count("#") < t.count("#")
    assert CP.loads(no_comments).hash == base
    assert CP.loads(t.replace("\n[speeds]", "\n# another comment\n[speeds]")).hash == base
    # swap two keys inside [batch] and add blank lines
    swapped = t.replace("phones = 40", "PLACEHOLDER").replace("operator_clear_limit_s = 300", "phones = 40") \
               .replace("PLACEHOLDER", "operator_clear_limit_s = 300")
    assert swapped != t
    assert CP.loads(swapped.replace("\n[speeds]", "\n\n\n[speeds]")).hash == base


def test_hash_changes_with_any_value():
    t = text()
    base = CP.loads(t).hash
    assert CP.loads(t.replace("ceiling_z_m = 1.12", "ceiling_z_m = 1.13")).hash != base
    assert CP.loads(t.replace('stack = "stand"', 'stack = "legacy"')).hash != base
    assert CP.loads(t.replace('{ unset = "bench B: the weakest', '{ unset = "bench B:  the weakest')).hash != base


def test_hash_covers_the_camera_file(tmp_path):
    t = text()
    missing = CP.loads(t, root=str(tmp_path)).hash
    with_file = CP.loads(t, root=root_with(tmp_path)).hash
    assert with_file != missing
    cams = json.loads(json.dumps(CAMERAS))
    cams["cameras"]["wrist"]["serial"] = "999999999999"
    assert CP.loads(t, root=root_with(tmp_path, cams)).hash != with_file


def test_manifest_record_fits_the_recorder_shape():
    p = CP.load(PROFILE)
    rec = CP.manifest_record(p)
    assert {"source", "hash", "settings"} <= set(rec)          # cell/recorder.py settings_record keys (PR #194)
    assert rec["hash"] == p.hash and rec["source"] == "profiles/cell-v1.toml"
    assert "tool.ft_sensor_height_m_caliper" in rec["unset"]
    json.dumps(rec)                                           # JSON-safe


# ----- the environment refusal -----------------------------------------------------------------------------------
def test_environment_refusal_names_the_switches():
    with pytest.raises(CP.RealRunRefused) as e:
        CP.check_environment({"STACK": "stand", "SEED": "3", "PATH": "/usr/bin", "HOME": "/home/x"})
    msg = str(e.value)
    assert "STACK" in msg and "SEED" in msg and "PATH" not in msg
    assert len(e.value.reasons) == 2
    CP.check_environment({"PATH": "/usr/bin"})                # unrelated variables pass


def test_environment_refusal_even_when_empty_value():
    assert CP.switches_set({"HEADLESS": ""}) == ["HEADLESS"]


def test_real_run_refused_by_a_switch_on_a_filled_profile(tmp_path):
    t, root = filled(tmp_path)
    p = CP.loads(t, root=root)
    with pytest.raises(CP.RealRunRefused, match="THRESHOLD"):
        CP.check_real_run(p, environ={"THRESHOLD": "0.5"})


def test_every_registered_switch_is_refused():
    for name in ES.SWITCHES:
        assert CP.switches_set({name: "1"}) == [name]


# ----- the registry ----------------------------------------------------------------------------------------------
def test_registry_matches_the_code():
    found, unresolved = ES.scan()
    assert not unresolved, f"environment reads with a key the scanner cannot resolve: {unresolved}"
    new = sorted(set(found) - set(ES.SWITCHES))
    gone = sorted(set(ES.SWITCHES) - set(found))
    assert not new, f"switches read but not in cell/env_switches.py SWITCHES: {[(n, found[n]) for n in new]}"
    assert not gone, f"switches in SWITCHES no longer read anywhere: {gone}"


def test_scanner_finds_every_form():
    src = '''
import os
NAME = "BY_CONST"
a = os.environ.get("A", "1")
b = os.environ["B"]
c = __import__("os").environ.get("C", "0")
d = os.getenv("D")
e = os.environ.get(NAME)
f = "F" in os.environ
g = os.environ.get(some_variable)
'''
    found, unresolved = ES.scan_source(src, "x.py")
    assert set(found) == {"A", "B", "C", "D", "BY_CONST", "F"}
    assert unresolved == ["x.py:10"]


def test_scanner_catches_a_new_switch(tmp_path):
    (tmp_path / "cell").mkdir()
    shutil.copy(os.path.join(HERE, "cell", "tools.py"), tmp_path / "cell" / "tools.py")
    (tmp_path / "cell" / "new.py").write_text('import os\nX = os.environ.get("BRAND_NEW_SWITCH", "1")\n')
    found, _ = ES.scan(str(tmp_path))
    assert "BRAND_NEW_SWITCH" in found and "BRAND_NEW_SWITCH" not in ES.SWITCHES
    assert "STACK" in found                                   # through cell/tools.py STACK_ENV
