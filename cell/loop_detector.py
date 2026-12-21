"""The detector-based perception wired for the Isaac sorting loop (PLAN-v2 area 3 step 3).

Everything sort-v5.py and sort-bench-v1.py (PERCEPTION=detector) put round
cell.perception_detector.DetectorPerception, in one place:

- the detector worker (cell.detector_worker in the gputest venv, over pipes),
- the overhead frames with optional overhead-camera noise (D435 or D455, G.OVERHEAD_CAMERA_MODEL; RigFrames), the detections kept to the
  pickup area, the brand classifier on the box crops,
- the wrist camera at the hover (WristDepthRefiner with optional D405 noise, the covered
  check and, with wrist_split, the split of the face under the cup from a coplanar touching
  neighbour, Area 3 step 5 at the wrist; WristBrandRefiner for the brand), as one `refine`
  hook that takes one capture for both,
- `identify`: the simulator reports which prim the cup holds; the detections carry no stage
  path, so the held prim's true position picks the detection within 50 mm (the real arm will
  only know that the cup holds something, which is the `intended` fallback),
- `live`: the hang of the held phone under the cup, measured by the wrist camera
  (WristDepthRefiner.held_phone), not read from the simulator,
- the settings the loop needs for detections numbered per frame (match_mm).

With noise the overhead is trusted for the centre and a height rank only (noisy_policy
"locate", box-interior mask); the wrist decides height, tilt and covered
(results/area-3-perception.md).
"""
from __future__ import annotations

import math
import os

import numpy as np
from typing import Callable, Dict, Optional

from cell import geometry as G
from cell import pile_top as PT
from cell.perception_detector import DetectorPerception, RigFrames, SubprocessBoxes
from cell.perception_vision import WristBrandRefiner, WristDepthRefiner

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_DETECTOR = "runs/phone-detector-v2/weights/best.pt"


class DetectorLoop:
    def __init__(self, stage, rig, step, arm, truth, classifier=None, weights: str = DEFAULT_DETECTOR, conf: float = 0.25,
                 device: str = "cpu", noise: bool = False, seed: int = 0, noisy_mask: str = "box",
                 pile_centre=G.PILE_CENTRE, pile_radius: float = G.PILE_SIZE, log: Callable = print,
                 moved_mm: float = 15.0, wrist_split: bool = True):
        self.arm, self.truth, self.classifier, self.log = arm, truth, classifier, log
        self.noise, self.moved_mm, self.wrist_split = noise, moved_mm, wrist_split
        self.boxes = SubprocessBoxes(weights if os.path.isabs(weights) else os.path.join(HERE, weights), conf=conf, imgsz=1280, device=device).start()
        self.frames = RigFrames(stage, rig, step, depth_noise=G.overhead_depth_profile() if noise else "none", seed=seed)
        cx, cy = pile_centre
        self.pile_centre = tuple(pile_centre)
        self.prescan = None                              # a cell.topness.WristPrescan once use_prescan wired it
        # The pile top from every overhead frame (issues #114, #161, cell.pile_top): SortSettings.pile_top_fn, and the height
        # above which the overhead's filters call a thing the arm, not a phone: 0.10 m as before, the measured top plus
        # PT.PILE_FILTER_SLACK_M on a tall pile (else the upper phones of an 8 or 12 in pile are never offered).
        self.pile_top = PT.PileTopSource(pile_centre, clock=lambda: float(getattr(arm, "sim_time", 0.0) or 0.0))
        self.z_keep = 0.10
        self.in_pile = lambda det: math.hypot(det.x - cx, det.y - cy) < pile_radius and det.z_top < self.z_keep
        self.perception = DetectorPerception(self.boxes, frames=self._overhead_frame, keep=self.in_pile, brand_classifier=classifier,
                                             noisy_mask=noisy_mask, noisy_policy="locate")
        self._max_height0 = self.perception.max_height
        self._cloud_max0 = self.perception.cloud_settings.max_height
        self.depth_refiner = WristDepthRefiner(stage, rig, step, depth_noise="D405" if noise else "none", seed=seed + 1, split=wrist_split)
        self.brand_refiner = WristBrandRefiner(stage, rig, step, classifier) if classifier is not None else None
        # The clean-up scan (cell.sorting clean-up pass): the same detector on wrist frames, no pile filter.
        self.scan_perception = DetectorPerception(self.boxes, frames=None, keep=lambda det: det.z_top < self.z_keep, brand_classifier=classifier,
                                                  noisy_mask="box", noisy_policy="full")
        self.events: Dict[str, int] = {"wrist_looks": 0, "not_seen": 0, "moved": 0, "wrist_covered": 0, "wrong_phone": 0,
                                       "identify_far": 0, "hang_unseen": 0, "wrist_split": 0, "seam_straddle": 0}
        self.before_refine: Optional[Callable] = None     # test hook, called with the detection before the wrist looks

    def _overhead_frame(self):
        """The overhead frame source: RigFrames, then the pile top from the same (noisy) depth and the filters set from it."""
        rgb, depth, model, name = self.frames()
        est = self.pile_top.update(depth, model, occluded=PT.arm_over_patch(self.arm, self.pile_top.centre))
        z = self.pile_top.filter_height_m()
        if z != self.z_keep:
            self.log(f"RESULT   overhead filters: phones up to {z:.3f} m (pile top {est.describe()})")
        self.z_keep = z
        self.z_keep_max = max(getattr(self, "z_keep_max", 0.10), z)
        self.perception.max_height = max(self._max_height0, z)
        if self.perception.cloud_settings.max_height != max(self._cloud_max0, z):
            from dataclasses import replace
            self.perception.cloud_settings = replace(self.perception.cloud_settings, max_height=max(self._cloud_max0, z))
        return rgb, depth, model, name

    def prescan_top(self, ranked) -> Optional[float]:
        """The pre-scan's mound top: the highest phone the overhead detected (as before); before the overhead has detected
        any, the depth's pile top instead of the 0.10 m default; on a tall pile the higher of the two (a support's or a
        hidden phone's top counts)."""
        est = self.pile_top()
        last = ranked.last_top
        if est.valid and est.z_m > PT.PILE_TOP_ASSUMED_M:
            return max(last or 0.0, est.z_m)
        if last is None:
            return est.z_m if est.valid else None
        return last

    def use_prescan(self, settings, sim_time: Optional[Callable] = None):
        """Wire SortSettings.prescan: the wrist pre-scan (cell.topness.WristPrescan, carried by the arm through the
        loop's joint-space transits at the settings' transit speeds, then to park_mm) replaces settings.prescan, and the
        returned perception (a cell.topness.RankedPerception round self.perception) ranks with its fused D405 cloud.
        Pass the returned perception to sort_pile. With the pre-scan off (cell.sorting.prescan_mode: prescan_mode "off", or
        None with prescan False) it returns self.perception unchanged; "every_round" and "triggered" both wire it."""
        from cell.sorting import prescan_mode
        if prescan_mode(settings) == "off":
            return self.perception
        from cell import topness as TP
        from cell.depth_noise import sigma as depth_sigma
        from cell.sorting import tool_of
        ranked = TP.RankedPerception(self.perception, lambda: self.prescan.points() if self.prescan else None,
                                     sigma_m=1.12 * float(depth_sigma(TP.PRESCAN_RANGE_M, "D405")) if self.noise else 0.0)
        self.prescan = TP.WristPrescan(self.arm, self.depth_refiner.capture, self.depth_refiner.model, self.pile_centre,
                                       tool_of(self.arm).tool_length, n_poses=getattr(settings, "prescan_poses", 3),
                                       speed_deg_s=settings.transit_deg_s, acc_deg_s2=settings.transit_deg_s2, park_mm=settings.park_mm,
                                       top_fn=lambda: self.prescan_top(ranked), sim_time=sim_time, log=self.log)
        settings.prescan = self.prescan
        self.ranked = ranked
        return ranked

    # --- hooks for cell.sorting.sort_pile ---------------------------------------------------
    def refine(self, det, wrist_split: Optional[bool] = None):
        """One wrist capture for both refiners: depth for the pick (height, tilt, yaw, centre,
        covered, and the split of a touching neighbour when `wrist_split`, the loop's
        SortSettings.wrist_split; None keeps the refiner's own setting), RGB for the brand."""
        if self.before_refine is not None:
            self.before_refine(det)
        data = self.depth_refiner.capture()
        self.events["wrist_looks"] += 1
        det = self.depth_refiner.refine(det, data=data, split=wrist_split)
        if det.wrist_seen is False:
            self.events["not_seen"] += 1
            self.log(f"RESULT   wrist: nothing at the hover ({self.depth_refiner.last_reason})")
            return det
        if det.wrist_split_applied:
            self.events["wrist_split"] += 1
            self.events["seam_straddle"] += bool(det.wrist_seam_straddle)
            i = self.depth_refiner.last_split
            self.log(f"RESULT   wrist split: {i.get('reason')}; {i.get('candidates')} candidates, {i.get('coplanar')} on the face plane, "
                     f"{i.get('merged')} strips merged back, kept piece {i.get('kept_area_cm2', 0):.0f} cm2 "
                     f"{i.get('kept_size_mm', (0, 0))[0]:.0f} x {i.get('kept_size_mm', (0, 0))[1]:.0f} mm, clearance to the seam {i.get('clearance_mm', float('inf')):.0f} mm, {i.get('ms', 0):.0f} ms")
        elif self.depth_refiner.last_split:
            i = self.depth_refiner.last_split
            self.log(f"RESULT   wrist split: not applied ({i.get('reason')}; {i.get('candidates')} candidates, {i.get('ms', 0):.0f} ms)")
        if det.wrist_shift_mm > self.moved_mm:
            self.events["moved"] += 1
        if det.covered:
            self.events["wrist_covered"] += 1
            above, inside, near_above, near = self.depth_refiner.last_cover
            self.log(f"RESULT   wrist: covered, {above} of {inside} footprint points above the face, {near_above} of {near} within 40 mm of the centre")
        if self.brand_refiner is not None:
            before = det.brand_confidence
            det = self.brand_refiner.refine_brand_from_wrist(det, data=data)
            self.log(f"RESULT   wrist brand: {'+'.join(det.brand_views or [])} -> {det.brand} "
                     f"{'?' if det.brand_confidence is None else f'{det.brand_confidence:.2f}'} (overhead alone {'?' if before is None else f'{before:.2f}'}; "
                     f"shift {det.wrist_shift_mm:.0f} mm)")
        return det

    def identify(self, held, current, intended):
        if held is None or not str(held).startswith("/World/phones/"):
            return None
        t = next((d for d in self.truth.find_phones() if d.path == held), None)
        if t is None:
            return None
        # The intended detection carries the wrist's view and refinements: when the held phone is
        # the one aimed at (within the match radius), keep it rather than the frame's own record.
        if math.hypot(intended.x - t.x, intended.y - t.y) < 0.025:
            return intended
        best, bd = None, 1e9
        for d in current.values():
            dd = math.hypot(d.x - t.x, d.y - t.y)
            if dd < bd:
                best, bd = d, dd
        if best is not None and bd < 0.05:
            self.events["wrong_phone"] += 1
            return best
        self.events["identify_far"] += 1
        return intended

    def live(self, path):
        code, tcp = self.arm.get_position()
        d = None
        if code == 0:
            data = self.depth_refiner.capture()
            d = self.depth_refiner.held_phone(tcp, data=data)
            if d is not None:      # the one-phone test after the lift (cell.unit_check) reads it off the same frame
                d.held_unit = self.depth_refiner.held_unit(tcp, data=data)
        if d is None:
            self.events["hang_unseen"] += 1
        return d

    def scan_frame(self):
        """Clean-up scan: one wrist frame at the pose the arm is at, the detector on it, the boxes
        projected to the table through the wrist camera model (detections in the base frame)."""
        data = self.depth_refiner.capture()
        rgb = np.ascontiguousarray(np.asarray(data["rgb"])[:, :, :3])
        depth = np.asarray(data["distance_to_image_plane"], dtype=float)
        dets = self.scan_perception.find_phones_in(rgb, depth, self.depth_refiner.model, key="wrist")
        self.events["scan_frames"] = self.events.get("scan_frames", 0) + 1
        return dets

    def overhead_all(self):
        """Clean-up: the overhead camera's detections over the whole table, not only the pile."""
        keep, self.perception.keep = self.perception.keep, (lambda det: det.z_top < self.z_keep)
        try:
            return self.perception.find_phones()
        finally:
            self.perception.keep = keep

    def scan_hooks(self) -> dict:
        return {"scan_frame": self.scan_frame, "overhead_all": self.overhead_all}

    def settings_kwargs(self) -> dict:
        hx, hy, hz = G.station_hover()        # clear of the pile and of the pads' approach
        return {"match_mm": 25.0, "moved_mm": self.moved_mm, "park_mm": (hx * 1000, hy * 1000, hz * 1000), "final_looks": 2,
                "wrist_split": self.wrist_split, "pile_top_fn": self.pile_top}

    def jaw_access(self, det, tool, width_m, unseen="allow", tool_yaw=None):
        """SortSettings.jaw_access_hook (issue #167): the jaw pre-check (cell.jaw_check.jaw_access) on the wrist cloud of
        the last hover look, for the face the wrist found there; None when that look kept no cloud."""
        from cell import jaw_check as JC
        pts = getattr(self.depth_refiner, "last_cloud", None)
        if pts is None or len(pts) == 0 or not getattr(det, "wrist_seen", False):
            return None
        return JC.jaw_access(pts, (det.x, det.y), det.yaw_deg, width_m, det.z_top, det.thickness, tool, unseen=unseen,
                             tool_yaw_deg=tool_yaw)

    def hooks(self) -> dict:
        return {"refine": self.refine, "identify": self.identify, "live": self.live}

    def describe(self) -> str:
        return (f"detector {os.path.relpath(self.boxes.weights, HERE)} conf {self.boxes.conf} on {self.boxes.worker_device}; "
                f"depth noise {G.overhead_depth_profile() + ' overhead, D405 wrist (overhead mask ' + self.perception.noisy_mask + ', policy locate)' if self.noise else 'none'}; "
                f"wrist split {'on' if self.wrist_split else 'off'}")

    def stats(self) -> str:
        p, b = self.perception, self.boxes
        return (f"{p.frames_seen} overhead frames, {b.calls} detector calls at {b.ms_total / max(1, b.calls):.0f} ms, "
                f"{p.noisy_boxes} boxes on noisy depth, {p.dropped} detections dropped outside the pile; "
                f"wrist captures {self.depth_refiner.captures}, split looks {self.depth_refiner.split_looks} ({self.depth_refiner.splits} applied, "
                f"{self.depth_refiner.split_ms / max(1, self.depth_refiner.split_looks):.0f} ms each); events {self.events}")

    def nearest_truth(self, x, y):
        best, bd = None, 1e9
        for t in self.truth.find_phones():
            dd = math.hypot(t.x - x, t.y - y)
            if dd < bd:
                best, bd = t, dd
        return best, bd

    def first_frame_report(self, dets, n_phones: int):
        """Lines about the first overhead frame against truth (the detector perception before
        anything moves). Returns (lines, summary line or None)."""
        import numpy as np
        lines, errs, n_match = [], [], 0
        for d in sorted(dets, key=lambda d: -d.z_top):
            t, dist = self.nearest_truth(d.x, d.y)
            hit = t is not None and dist < 0.05
            tag = (f"{t.model} truth {t.brand} {'face up' if t.face_up else 'face down'}{' covered' if t.covered else ''}"
                   if hit else "no phone within 50 mm")
            if hit:
                n_match += 1
                errs.append((1000 * dist, abs(d.z_top - t.z_top) * 1000, abs((d.yaw_deg - t.yaw_deg + 90) % 180 - 90)))
            lines.append(f"RESULT   overhead: {d.path} at ({d.x:.3f}, {d.y:.3f}) top {d.z_top * 1000:.1f} mm yaw {d.yaw_deg:.0f} tilt {d.tilt_deg:.1f}"
                         f"{' covered' if d.covered else ''} conf {d.confidence:.2f}: {tag}; brand {d.brand} "
                         f"{d.brand_confidence if d.brand_confidence is None else round(d.brand_confidence, 2)}")
        noisy = sum(1 for r in self.perception.last if r.get("noisy"))
        summary = None
        if errs:
            e = np.array(errs)
            summary = (f"RESULT first frame: {len(dets)} detections for {n_phones} phones, {n_match} within 50 mm of a phone; "
                       f"centre {e[:, 0].mean():.1f} mm mean (max {e[:, 0].max():.1f}), top height {e[:, 1].mean():.1f} mm, "
                       f"yaw {e[:, 2].mean():.1f} deg; {noisy} of {len(self.perception.last)} boxes on noisy depth; "
                       f"detector {self.boxes.last_ms:.0f} ms")
        return lines, summary

    def close(self):
        self.boxes.close()
