"""Analysis side of view-fusion-v2.py: v1's metrics (cell.view_fusion) on the new camera sets, plus table and
pick-strip coverage and the quad's overlap disagreement.

Everything that scores topness is cell.view_fusion unchanged (run_set, score, face_visibility, the same noise draws
keyed by camera name and seed); this module adds the sets, the coverage of the whole table and of the pick strip,
the per-cell spread between the quad's cameras, the per-scene JSON and the six-scene summary.
"""
from __future__ import annotations

import json
import os
import time

import numpy as np

from cell import geometry as G
from cell import view_fusion as VF

OBL = ["obl_ne", "obl_nw", "obl_n"]
# PROFILE_MAP="D435=D455" re-analyses the stored exact renders with another noise profile for cameras recorded with the
# first one (the D455 shares the D435's depth FOV and resolution, so the renders stand; issue #150). RESULTS_TAG keeps
# such a run's per-seed json, summary and figure apart from the D435 results (results/view-fusion-v2-<tag>/).
PROFILE_MAP = dict(kv.split("=", 1) for kv in os.environ.get("PROFILE_MAP", "").split(",") if kv.strip())
RESULTS_TAG = os.environ.get("RESULTS_TAG", "").strip()
RESULTS_NAME = "view-fusion-v2" + (f"-{RESULTS_TAG}" if RESULTS_TAG else "")

SETS = {
    "a": ("down 69 at 1.64", ["cam1"]),
    "a87": ("down 87 at 1.64", ["d87_164"]),
    "h120": ("down 87 at 1.2", ["d87_120"]),
    "h100": ("down 87 at 1.0", ["d87_100"]),
    "h120_69": ("down 69 at 1.2", ["d69_120"]),
    "h100_69": ("down 69 at 1.0", ["d69_100"]),
    "h120+obl": ("down 87 at 1.2 + 3 obliques", ["d87_120"] + OBL),
    "c": ("down 87 at 1.64 + 3 obliques", ["d87_164"] + OBL),
    "q164": ("quad at 1.64", ["q164_ne", "q164_nw", "q164_se", "q164_sw"]),
    "q120": ("quad at 1.2", ["q120_ne", "q120_nw", "q120_se", "q120_sw"]),
    "oak": ("OAK down at 1.64", ["oak_down"]),
    "oak+obl": ("OAK down + 3 OAK obliques", ["oak_down", "oak_ne", "oak_nw", "oak_n"]),
    "e": ("down 69 at 1.64 + wrist pre-scan", ["cam1", "wrist_0", "wrist_1", "wrist_2"]),
}
QUADS = ("q164", "q120")
TABLE_X, TABLE_Y = (-1.2, 1.2), (-0.9, 0.9)
METRICS = ("p1", "p5", "p10", "recall", "covered_top10", "wrong_free", "n_patches", "n_judged_free")


def say(m):
    print(m, flush=True)


def camera_cells(depth, M, hfov, grid, zmax):
    """One camera's points in `grid` (z between -0.01 and zmax, as run_set keeps them): (cell ids, cell median z)."""
    p, _, _ = VF.backproject(depth, M, hfov)
    ix, iy, ok = grid.index(p[:, 0], p[:, 1])
    ok &= (p[:, 2] > -0.01) & (p[:, 2] < zmax)
    cid = (iy * grid.nx + ix)[ok]
    z = p[ok, 2]
    if cid.size == 0:
        return cid, z
    o = np.lexsort((z, cid))
    g, med, _ = VF._group_quantile(cid[o], z[o], np.ones(cid.size), 0.5)
    return g, med


def overlap_spread(cells, n_cells):
    """cells: list of (cell ids, median z) per camera. Per cell seen by at least two cameras: max - min of the
    cameras' cell medians. Returns (spread per overlap cell, their cell ids, count of cameras per cell)."""
    lo = np.full(n_cells, np.inf)
    hi = np.full(n_cells, -np.inf)
    cnt = np.zeros(n_cells, int)
    for g, z in cells:
        np.minimum.at(lo, g, z)
        np.maximum.at(hi, g, z)
        cnt[g] += 1
    ov = np.nonzero(cnt >= 2)[0]
    return hi[ov] - lo[ov], ov, cnt


def coarse(cells, grid, k):
    """Re-bin per-camera 5 mm cell medians into k x k blocks (mean of the cell medians): (block ids, mean z)."""
    out = []
    nbx = grid.nx // k
    for g, z in cells:
        iy, ix = np.divmod(g, grid.nx)
        b = (iy // k) * nbx + (ix // k)
        s = np.bincount(b, weights=z, minlength=(grid.ny // k + 1) * nbx)
        n = np.bincount(b, minlength=s.size)
        keep = n >= max(1, (k * k) // 2)
        out.append((np.nonzero(keep)[0], (s[keep] / n[keep])))
    return out, (grid.ny // k + 1) * nbx


def main(path, out_dir):
    t0 = time.time()
    z, meta, phones, phones_h = VF.load(path)
    seed = int(meta["seed"])
    say(f"RESULT view-fusion-v2 analysis of {path}: seed {seed}, {meta['n_phones']} phones, mound top {meta['mound_top'] * 1000:.0f} mm, "
        f"hover TCP z {meta['tcp_hover_mm'][2]:.0f} mm, {VF.NOISE_DRAWS} noise draws")
    if PROFILE_MAP:
        meta["profile"] = {n: PROFILE_MAP.get(p, p) for n, p in meta["profile"].items()}
        say("RESULT profile override: " + ", ".join(f"{a} -> {b}" for a, b in PROFILE_MAP.items()) + f"; results tag {RESULTS_TAG or '(none)'}")
    for n in meta["cams"]:
        M = z[f"{n}_M"]; pos = M[3, :3]
        say(f"RESULT camera {n}: {meta['profile'][n]} {meta['hfov'][n]} deg x {G.vfov_deg(meta['hfov'][n]):.1f} deg at ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) m, "
            f"elevation {VF.elevation_deg(pos, (G.PILE_CENTRE[0], G.PILE_CENTRE[1], 0.03)):.0f} deg, range to the pile centre "
            f"{np.linalg.norm(pos - np.array([G.PILE_CENTRE[0], G.PILE_CENTRE[1], 0.03])):.2f} m")
    grid = VF.Grid()
    tgrid = VF.Grid(xlim=TABLE_X, ylim=TABLE_Y)
    sx0, sx1 = int(round((VF.ROI_X[0] - TABLE_X[0]) / tgrid.cell)), int(round((VF.ROI_X[1] - TABLE_X[0]) / tgrid.cell))
    sy0, sy1 = int(round((VF.ROI_Y[0] - TABLE_Y[0]) / tgrid.cell)), int(round((VF.ROI_Y[1] - TABLE_Y[0]) / tgrid.cell))
    out = {"seed": seed, "n_phones": meta["n_phones"], "mound_top": meta["mound_top"], "noise_draws": VF.NOISE_DRAWS,
           "sets": {k: v[0] for k, v in SETS.items()}, "scores": {}, "overlap": {}}
    for mode, ph in (("parked", phones), ("hover", phones_h)):
        truth = VF.truth_topness(ph)
        label, th = VF.truth_surface(ph, grid)
        tlabel, _ = VF.truth_surface(ph, tgrid)
        free_ids = [i for i, t in enumerate(truth) if t["free"]]
        if mode == "parked":
            out["n_free"] = len(free_ids)
            say(f"RESULT truth: {len(free_ids)} of {len(truth)} phones free; free tops {sorted(round(truth[i]['top_z'] * 1000) for i in free_ids)} mm")
        pre = "" if mode == "parked" else "hover_"
        frames = {}
        for n in meta["cams"]:
            src = pre if f"{pre}{n}_depth" in z.files else ""
            frames[n] = (z[f"{src}{n}_depth"], z[f"{src}{n}_M"], meta["hfov"][n], meta["profile"][n], f"{src}{n}")
        zmax = 0.45 if mode == "parked" else meta["tcp_hover_mm"][2] / 1000.0 - 0.03
        cache, noise_caches = {}, {}
        for key, (label_txt, names) in SETS.items():
            r = VF.run_set(names, frames, meta, grid, label, zmax, seed, cache)
            sc = VF.score(r["ranked"], truth)
            vis, per = VF.face_visibility(truth, [(frames[n][0], frames[n][1], frames[n][2]) for n in names], free_ids)
            draws = [sc]
            for d in range(1, VF.NOISE_DRAWS):
                rd = VF.run_set(names, frames, meta, grid, label, zmax, (seed, d), noise_caches.setdefault(d, {}))
                draws.append(VF.score(rd["ranked"], truth))
            mean = {k: float(np.mean([x[k] for x in draws])) for k in METRICS}
            sd = {k: float(np.std([x[k] for x in draws])) for k in METRICS}
            mean["coverage"] = vis
            # Coverage of the table and the pick strip: cells with at least one kept point, noise draw 0.
            cells = [camera_cells(cache[frames[n][4]], frames[n][1], frames[n][2], tgrid, zmax) for n in names]
            valid = np.zeros(tgrid.nx * tgrid.ny, bool)
            for g, _ in cells:
                valid[g] = True
            valid = valid.reshape(tgrid.shape)
            mean["table_cov"] = float(valid.mean())
            mean["strip_cov"] = float(valid[sy0:sy1, sx0:sx1].mean())
            known = r["known"] & (label >= 0)
            errs = np.abs(r["S"][known] - th[known])
            mean["err_med_mm"] = float(np.median(errs) * 1000) if errs.size else float("nan")
            mean["err_p90_mm"] = float(np.percentile(errs, 90) * 1000) if errs.size else float("nan")
            mean["cell_scatter_mm"] = r["sigma_raw"] * 1000
            out["scores"][f"{mode}/{key}"] = {"mean": mean, "sd": sd}
            say(f"RESULT {mode} set ({key}) {label_txt} over {VF.NOISE_DRAWS} draws: first pick free {mean['p1']:.2f} +- {sd['p1']:.2f}, "
                f"P@5 {mean['p5']:.2f} +- {sd['p5']:.2f}, P@10 {mean['p10']:.2f}, recall {mean['recall']:.2f} +- {sd['recall']:.2f}, "
                f"covered in top 10 {mean['covered_top10']:.1f}, judged free but covered {mean['wrong_free']:.2f}, candidates {mean['n_patches']:.1f}; "
                f"free-face coverage {vis:.3f}, table {mean['table_cov']:.3f}, pick strip {mean['strip_cov']:.3f}; draw 0: height error "
                f"median {mean['err_med_mm']:.1f} mm p90 {mean['err_p90_mm']:.1f} mm, cell scatter {mean['cell_scatter_mm']:.1f} mm, "
                f"planarity {r['planar_t'] * 1000:.1f} mm")
            if key in QUADS:
                ov = {}
                for kind, imgs in (("noisy", [cache[frames[n][4]] for n in names]), ("exact", [np.where(np.isfinite(frames[n][0]), frames[n][0], 0.0) for n in names])):
                    cc = [camera_cells(im, frames[n][1], frames[n][2], tgrid, zmax) for im, n in zip(imgs, names)]
                    spread, ids, cnt = overlap_spread(cc, tgrid.nx * tgrid.ny)
                    tl = tlabel.ravel()[ids]
                    on_table, on_phone = spread[tl < 0], spread[tl >= 0]
                    cb, nb = coarse(cc, tgrid, 4)
                    sp20, _, _ = overlap_spread(cb, nb)
                    q = lambda a, p: float(np.percentile(a, p) * 1000) if a.size else float("nan")
                    ov[kind] = {"overlap_share": float(ids.size / (tgrid.nx * tgrid.ny)), "n2": int((cnt == 2).sum()), "n3": int((cnt == 3).sum()),
                                "n4": int((cnt == 4).sum()), "all_med": q(spread, 50), "all_p90": q(spread, 90),
                                "table_med": q(on_table, 50), "table_p90": q(on_table, 90), "phone_med": q(on_phone, 50), "phone_p90": q(on_phone, 90),
                                "c20_med": q(sp20, 50), "c20_p90": q(sp20, 90)}
                    o = ov[kind]
                    say(f"RESULT {mode} quad ({key}) overlap, {kind} depth: {o['overlap_share']:.3f} of the table seen by 2+ cameras "
                        f"(2: {o['n2']}, 3: {o['n3']}, 4: {o['n4']} cells); per-cell spread median {o['all_med']:.1f} mm p90 {o['all_p90']:.1f} mm; "
                        f"table cells {o['table_med']:.1f} / {o['table_p90']:.1f} mm; phone cells {o['phone_med']:.1f} / {o['phone_p90']:.1f} mm; "
                        f"20 mm blocks {o['c20_med']:.1f} / {o['c20_p90']:.1f} mm")
                out["overlap"][f"{mode}/{key}"] = ov
    # (a) against v1's own scores for this scene
    v1 = os.path.join(out_dir, "results", "view-fusion", f"seed{seed}.json")
    if os.path.exists(v1):
        ref = json.load(open(v1))["scores"]
        for mode in ("parked", "hover"):
            a, b = out["scores"][f"{mode}/a"]["mean"], ref[f"{mode}/a"]["mean"]
            diffs = {k: a[k] - b[k] for k in METRICS + ("coverage",)}
            say(f"RESULT (a) vs v1 seed {seed} {mode}: max |difference| over the metrics {max(abs(v) for v in diffs.values()):.4f} "
                f"(" + ", ".join(f"{k} {v:+.3f}" for k, v in diffs.items()) + ")")
            out.setdefault("a_vs_v1", {})[mode] = diffs
    d = os.path.join(out_dir, "results", RESULTS_NAME)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, f"seed{seed}.json"), "w") as fh:
        json.dump(out, fh, indent=1)
    say(f"RESULT analysis took {time.time() - t0:.0f} s")
    return out


def summary(out_dir):
    d = os.path.join(out_dir, "results", RESULTS_NAME)
    runs = [json.load(open(os.path.join(d, f))) for f in sorted(os.listdir(d)) if f.startswith("seed") and f.endswith(".json")]
    say(f"RESULT view-fusion-v2 summary over {len(runs)} scenes: seeds {[r['seed'] for r in runs]}; mean over scenes of each scene's "
        f"{runs[0]['noise_draws']}-draw mean, +- scene-to-scene sd [min, max]")
    agg = {}
    for mode in ("parked", "hover"):
        say(f"RESULT {mode}: set | first pick free | P@5 | P@10 | covered in top 10 | judged free but covered | recall | free-face coverage | "
            f"table cov | strip cov | height err median / p90 mm")
        for key, (label, _) in SETS.items():
            vals = {k: np.array([r["scores"][f"{mode}/{key}"]["mean"][k] for r in runs])
                    for k in METRICS + ("coverage", "table_cov", "strip_cov", "err_med_mm", "err_p90_mm")}
            agg[(mode, key)] = {k: (float(v.mean()), float(v.std()), float(v.min()), float(v.max())) for k, v in vals.items()}
            f = lambda k, p=2: f"{vals[k].mean():.{p}f} +- {vals[k].std():.{p}f}"
            say(f"RESULT {mode} ({key}) {label:34s} | {f('p1')} [{vals['p1'].min():.2f}, {vals['p1'].max():.2f}] | {f('p5')} "
                f"[{vals['p5'].min():.2f}, {vals['p5'].max():.2f}] | {f('p10')} | {f('covered_top10', 1)} | {f('wrong_free')} | {f('recall')} | "
                f"{f('coverage', 3)} | {f('table_cov', 3)} | {f('strip_cov', 3)} | {vals['err_med_mm'].mean():.1f} / {vals['err_p90_mm'].mean():.1f}")
    for mode in ("parked", "hover"):
        for key in QUADS:
            for kind in ("exact", "noisy"):
                rows = [r["overlap"][f"{mode}/{key}"][kind] for r in runs]
                m = {k: float(np.mean([x[k] for x in rows])) for k in rows[0]}
                say(f"RESULT overlap {mode} ({key}) {kind}: share of table seen by 2+ {m['overlap_share']:.3f}; per-cell spread median "
                    f"{m['all_med']:.1f} p90 {m['all_p90']:.1f} mm; table cells {m['table_med']:.1f} / {m['table_p90']:.1f}; phone cells "
                    f"{m['phone_med']:.1f} / {m['phone_p90']:.1f}; 20 mm blocks {m['c20_med']:.1f} / {m['c20_p90']:.1f} (mean over scenes)")
    for mode in ("parked", "hover"):
        dd = np.array([max(abs(v) for v in r["a_vs_v1"][mode].values()) for r in runs if "a_vs_v1" in r])
        say(f"RESULT (a) vs v1 {mode}: max |metric difference| per scene {np.round(dd, 4).tolist()}")
    figure(agg, out_dir, len(runs))
    return agg


def figure(agg, out_dir, n):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    BLUE, ORANGE, INK, INK2, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"
    keys = list(SETS)
    fig, axes = plt.subplots(1, 3, figsize=(19, 8.5), sharey=True, gridspec_kw={"wspace": 0.08})
    y = np.arange(len(keys))[::-1]
    panels = (("p1", "first pick truly free"), ("p5", "P@5 (top five truly free)"), (None, "coverage with a valid fused height (parked)"))
    for ax, (metric, title) in zip(axes, panels):
        ax.set_facecolor("white")
        ax.grid(axis="x", color=GRID, lw=0.8); ax.set_axisbelow(True)
        for s in ("top", "right", "left"):
            ax.spines[s].set_visible(False)
        ax.spines["bottom"].set_color(INK2)
        ax.tick_params(colors=INK2, labelsize=11)
        if metric:
            for mode, col, off in (("parked", BLUE, 0.15), ("hover", ORANGE, -0.15)):
                m = np.array([agg[(mode, k)][metric][0] for k in keys]); s = np.array([agg[(mode, k)][metric][1] for k in keys])
                ax.errorbar(m, y + off, xerr=s, fmt="o", ms=8, color=col, ecolor=col, elinewidth=2, capsize=0, label=f"arm {mode}" if mode == "parked" else "arm at the hover",
                            markeredgecolor="white", markeredgewidth=2)
            ax.set_xlim(0, 1.05)
        else:
            for met, col, off, lab in (("strip_cov", BLUE, 0.15, "pick strip"), ("table_cov", ORANGE, -0.15, "whole table")):
                m = np.array([agg[("parked", k)][met][0] for k in keys])
                ax.plot(m, y + off, "o", ms=8, color=col, label=lab, markeredgecolor="white", markeredgewidth=2)
            ax.set_xlim(0, 1.05)
        ax.set_title(title, fontsize=13, color=INK, loc="left")
        ax.legend(frameon=False, fontsize=11, loc="upper center", bbox_to_anchor=(0.5, -0.05), ncol=2, labelcolor=INK)
    axes[0].set_yticks(y)
    axes[0].set_yticklabels([f"({k}) {SETS[k][0]}" for k in keys], fontsize=11, color=INK)
    fig.suptitle(f"view-fusion-v2: {n} scenes (PILE=high, 40 phones, seeds 11 to 16), mean of each scene's 10 noise draws; whiskers: scene-to-scene sd",
                 fontsize=13, color=INK, x=0.01, ha="left")
    fig.savefig(os.path.join(out_dir, f"{RESULTS_NAME}.png"), dpi=110, bbox_inches="tight", facecolor="white")
    plt.close(fig)


# --- The quad in the sorting loop (results/area-3-quad-low.md) -------------------------------------------------------
QUAD_HEIGHT_M = 1.2
LOOP_ZMAX_PARKED = 0.45     # run_set's z cap with the arm parked: the arm's self-filter of the study


def fuse_cloud(frames, grid, zmax: float = LOOP_ZMAX_PARKED, rng_seed=0):
    """One fused world cloud from several depth cameras, as run_set fuses them: each exact depth image gets the
    RealSense noise model (cell.depth_noise.realsense_like, its own draw keyed by `rng_seed` and the camera key), is
    back-projected, kept inside `grid` and between -0.01 m and `zmax` (the arm's self-filter), and the points of all
    cameras go into one robust height map (cell.view_fusion.height_map, 5 mm cells, per-point sigma from the profile).
    frames: list of (exact depth, M camera-to-world row layout, hfov deg, profile, key).
    Returns (N x 3 points: the centres of the cells with a height and that height, the map's cell scatter sigma_raw in
    m as run_set measures it, the number of raw points)."""
    from cell.depth_noise import realsense_like, sigma as dsigma
    pts, sig = [], []
    for depth, M, hfov, prof, key in frames:
        rng = np.random.default_rng([*np.atleast_1d(rng_seed).tolist(), sum(map(ord, key))])
        nd = realsense_like(np.where(np.isfinite(depth), depth, 0.0), prof, rng)
        p, d, _ = VF.backproject(nd, M, hfov)
        ix, iy, ok = grid.index(p[:, 0], p[:, 1])
        ok &= (p[:, 2] > -0.01) & (p[:, 2] < zmax)
        pts.append(p[ok]); sig.append(dsigma(d[ok], prof))
    P, Sg = np.vstack(pts), np.concatenate(sig)
    if len(P) == 0:
        return np.zeros((0, 3)), 0.0, 0
    H, _ = VF.height_map(P, Sg, grid)
    S, _, known = VF.fill_smooth(H)
    fin = np.isfinite(H) & known
    sigma_raw = float(1.4826 * np.median(np.abs(H[fin] - S[fin]))) if fin.any() else 0.0
    iy, ix = np.nonzero(np.isfinite(H))
    x0, y0 = grid.extent()[0], grid.extent()[2]
    cloud = np.c_[x0 + (ix + 0.5) * grid.cell, y0 + (iy + 0.5) * grid.cell, H[iy, ix]]
    return cloud, sigma_raw, len(P)
