"""
Perfect communication vs each impairment ALONE vs all together, swept over traffic scale
(same sweep as perfect_comm_graphs.py).  Runs every (traffic level, scenario, seed) in parallel.

  1. Perfect comm        - no loss, no delay, same-step delivery
  2. Delay only          - constant base latency; no loss, no random variation
  3. Burst loss only     - Gilbert-Elliott burst loss; zero latency
  4. Jitter only         - random latency variation; no base delay, no loss
  5. All impairments     - burst + distance + collision loss, base delay, jitter

Place next to real_comm_run_sim.py (in src/).
Usage:  python compare_perfect_vs_lossy.py --workers 4
        python compare_perfect_vs_lossy.py --workers 4 --resume
"""
import argparse
import csv
import os
import random
import time
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor, as_completed

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from real_comm_run_sim import run, DEFAULT_CONFIG, DT

# --- Directory configuration (same as perfect_comm_graphs.py) ---
SRC_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.abspath(os.path.join(SRC_DIR, ".."))
ROUTE_FILE = os.path.join(PROJECT_ROOT, "routes", "merge.route.xml")
OUTPUT_DIR = os.path.join(SRC_DIR, "impairment_comparison_graphs")

SEEDS = [42, 101, 202, 303, 404]

highway_vph = np.linspace(900, 1800, 10, dtype=int)
ramp_vph = np.linspace(600, 1500, 10, dtype=int)
vph_pairs = list(zip(highway_vph, ramp_vph))

# once=True : the scenario has no randomness, so every seed gives the same result -> run it once per
#             traffic level and reuse the result for all seeds.
SCENARIOS = {
    "Perfect comm":    dict(once=True,  kw=dict(perfect=True)),
    "Delay only":      dict(once=True,  kw=dict(perfect=False, loss_scale=0.0, delay_scale=1.0, jitter_scale=0.0)),
    "Burst loss only": dict(once=False, kw=dict(perfect=False, loss_scale=1.0, delay_scale=0.0, jitter_scale=0.0,
                                                loss_components=("burst",))),
    "Jitter only":     dict(once=False, kw=dict(perfect=False, loss_scale=0.0, delay_scale=0.0, jitter_scale=1.0)),
    "All impairments": dict(once=False, kw=dict(perfect=False, loss_scale=1.0, delay_scale=1.0, jitter_scale=1.0)),
}
STYLE = {   # colour, marker
    "Perfect comm": ("black", "o"), "Delay only": ("tab:blue", "s"), "Burst loss only": ("tab:red", "^"),
    "Jitter only": ("tab:green", "D"), "All impairments": ("tab:purple", "v"),
}

CSV_HEADER = ["hw_vph", "ramp_vph", "scenario", "seed", "collisions", "min_gap",
              "loss_v2v", "loss_v2i", "loss_i2v", "lat_v2v_ms", "lat_v2i_ms", "lat_i2v_ms"]
COL = {name: i for i, name in enumerate(CSV_HEADER)}


# ------------------------------------------------------------------ per-level SUMO config
# Each traffic level gets its OWN temporary route file + config, so levels can run at the same time.
# The original merge.route.xml is never modified.
def write_level_route(src, dst, hw_vph, r_vph):
    tree = ET.parse(src)
    for flow in tree.getroot().findall('flow'):
        flow_id = flow.get('id', '').lower()
        if 'main' in flow_id or 'highway' in flow_id:
            flow.set('vehsPerHour', str(hw_vph))
        elif 'ramp' in flow_id:
            flow.set('vehsPerHour', str(r_vph))
    tree.write(dst)


def make_level_config(base_cfg, hw, rp, tmp_dir):
    cfg_dir = os.path.dirname(base_cfg)
    tmp_route = os.path.join(tmp_dir, f"merge_{hw}_{rp}.route.xml")
    write_level_route(ROUTE_FILE, tmp_route, hw, rp)

    tree = ET.parse(base_cfg)
    target = os.path.normcase(os.path.abspath(ROUTE_FILE))
    replaced = False
    for el in tree.getroot().iter('route-files'):
        parts = []
        for v in el.get('value', '').split(','):
            v = v.strip()
            if v and os.path.normcase(os.path.abspath(os.path.join(cfg_dir, v))) == target:
                parts.append(tmp_route)
                replaced = True
            elif v:
                parts.append(v)
        el.set('value', ','.join(parts))
    if not replaced:
        raise RuntimeError(f"{base_cfg} has no <route-files> entry pointing to {ROUTE_FILE}")

    tmp_cfg = os.path.join(cfg_dir, f".tmp_level_{hw}_{rp}.sumocfg")   # next to the original config
    tree.write(tmp_cfg)
    return tmp_cfg, tmp_route


# ------------------------------------------------------------------ worker (one process per run)
def worker(task):
    hw, rp, name, seed, cfg, kw, sim_time = task
    time.sleep(random.uniform(0, 3))            # stagger starts: avoids two SUMOs grabbing the same TraCI port
    for attempt in range(3):
        try:
            m = run(gui=False, sim_time=sim_time, config_path=cfg, seed=seed,
                    return_metrics=True, **kw)
            return [int(hw), int(rp), name, seed, m["collisions"], m["min_gap"],
                    m["loss"]["v2v"], m["loss"]["v2i"], m["loss"]["i2v"],
                    m["latency_ms"]["v2v"], m["latency_ms"]["v2i"], m["latency_ms"]["i2v"]]
        except Exception as e:
            if attempt == 2:
                raise
            print(f"[retry] {name} {hw},{rp} seed {seed}: {e!r}")
            time.sleep(random.uniform(1, 4))


def load_done(raw_csv):
    rows = []
    if os.path.isfile(raw_csv):
        with open(raw_csv, newline="") as f:
            for r in csv.DictReader(f):
                rows.append([int(r["hw_vph"]), int(r["ramp_vph"]), r["scenario"], int(r["seed"]),
                             int(float(r["collisions"]))] + [float(r[k]) for k in CSV_HEADER[5:]])
    return rows


def run_study(args, raw_csv):
    base_cfg = os.environ.get("SUMO_CONFIG_PATH") or DEFAULT_CONFIG
    if not os.path.isabs(base_cfg):
        base_cfg = os.path.normpath(os.path.join(PROJECT_ROOT, base_cfg))

    channel_kw = dict(v2v_preset=args.v2v_preset, infra_preset=args.infra_preset,
                      deliver_slack=args.slack)

    rows = load_done(raw_csv) if args.resume else []
    done = {(r[0], r[1], r[2], r[3]) for r in rows}

    tmp_dir = os.path.join(OUTPUT_DIR, "tmp_routes")
    os.makedirs(tmp_dir, exist_ok=True)
    tmp_files, tasks = [], []                    # tasks: (task tuple, seeds that share its result)
    try:
        for hw, rp in vph_pairs:
            cfg, route = make_level_config(base_cfg, hw, rp, tmp_dir)
            tmp_files += [cfg, route]
            for name, spec in SCENARIOS.items():
                kw = dict(spec["kw"])
                if not kw.get("perfect"):
                    kw.update(channel_kw)
                share_all = spec["once"] and not args.no_once
                run_seeds = SEEDS[:1] if share_all else SEEDS
                for seed in run_seeds:
                    if (int(hw), int(rp), name, seed) in done:
                        continue
                    tasks.append(((hw, rp, name, seed, cfg, kw, args.time),
                                  list(SEEDS) if share_all else [seed]))

        total = len(tasks)
        print(f"{total} runs to do with {args.workers} parallel workers ({len(rows)} rows already finished)")
        fresh = not (args.resume and rows)
        with open(raw_csv, "w" if fresh else "a", newline="") as f:
            w = csv.writer(f)
            if fresh:
                w.writerow(CSV_HEADER)
            if total:
                with ProcessPoolExecutor(max_workers=max(1, min(args.workers, total))) as ex:
                    futures = {ex.submit(worker, t): shared for t, shared in tasks}
                    for k, fut in enumerate(as_completed(futures), 1):
                        row = fut.result()
                        for s in futures[fut]:       # copy to every seed that shares this result
                            r = list(row)
                            r[3] = s
                            rows.append(r)
                            w.writerow(r)
                        f.flush()                    # keep partial results if something crashes later
                        print(f"[{k}/{total}] {row[2]} VPH {row[0]},{row[1]} seed {row[3]}: "
                              f"collisions={row[4]} min_gap={row[5]:.2f} loss_v2v={row[6]:.3f} lat_v2v={row[9]:.1f} ms")
    finally:
        for p in tmp_files:
            try:
                os.remove(p)
            except OSError:
                pass
    return rows


# ------------------------------------------------------------------ plots
def stats(rows, name, hw, rp, col):
    v = np.array([r[COL[col]] for r in rows if r[2] == name and r[0] == hw and r[1] == rp], float)
    v = v[np.isfinite(v)]                       # min_gap is inf if no leader was ever seen
    return (v.mean(), v.std()) if len(v) else (np.nan, np.nan)


def plot_main(rows):
    labels = [f"{hw},{rp}" for hw, rp in vph_pairs]
    x = np.arange(len(labels))
    n = len(SCENARIOS)
    fig, axes = plt.subplots(1, 2, figsize=(14, 5.5))
    for i, name in enumerate(SCENARIOS):
        colr, mk = STYLE[name]
        dx = (i - (n - 1) / 2) * 0.07           # small horizontal offset so error bars do not overlap
        for ax, col in zip(axes, ("min_gap", "collisions")):
            ms = [stats(rows, name, hw, rp, col) for hw, rp in vph_pairs]
            ax.errorbar(x + dx, [m[0] for m in ms], yerr=[m[1] for m in ms], color=colr, marker=mk,
                        markersize=5, capsize=2, linewidth=1.4, label=name)
    axes[0].set_ylabel("Minimum bumper-to-bumper gap [m] (mean over seeds)")
    axes[0].set_title("Minimum distance between vehicles")
    axes[1].set_ylabel("Collisions per run (mean over seeds)")
    axes[1].set_title("Number of collisions")
    for ax in axes:
        ax.set_xticks(x)
        ax.set_xticklabels(labels, rotation=45)
        ax.set_xlabel("Vehicles Per Hour (Highway, On-Ramp)")
        ax.grid(True, linestyle="--", alpha=0.6)
        ax.legend(fontsize=8)
    fig.tight_layout()
    out = os.path.join(OUTPUT_DIR, "impairments_vs_perfect.png")
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print(f"[SUCCESS] {out}")


def plot_channel_check(rows):
    """What each scenario actually did to the V2V link (averaged over all runs): confirms the isolation worked."""
    names = list(SCENARIOS)
    loss = [100 * np.nanmean([r[COL["loss_v2v"]] for r in rows if r[2] == nm]) for nm in names]
    lat = [np.nanmean([r[COL["lat_v2v_ms"]] for r in rows if r[2] == nm]) for nm in names]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5))
    colors = [STYLE[nm][0] for nm in names]
    axes[0].bar(names, loss, color=colors)
    axes[0].set_ylabel("Measured V2V packet loss [%]")
    axes[1].bar(names, lat, color=colors)
    axes[1].set_ylabel("Measured mean V2V latency [ms]")
    for ax in axes:
        ax.tick_params(axis="x", rotation=30)
        ax.grid(axis="y", linestyle="--", alpha=0.6)
    fig.suptitle("What each scenario did to the V2V link (mean over all traffic levels and seeds)")
    fig.tight_layout()
    out = os.path.join(OUTPUT_DIR, "channel_check.png")
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print(f"[SUCCESS] {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1),
                    help="parallel SUMO processes (default: CPU cores - 1; use 4 on a 4-core laptop)")
    ap.add_argument("--time", type=float, default=900, help="simulated seconds per run")
    ap.add_argument("--resume", action="store_true", help="skip runs already in raw_results.csv")
    ap.add_argument("--no-once", action="store_true",
                    help="run deterministic scenarios (perfect, delay only) for every seed too")
    ap.add_argument("--v2v-preset", default="dsrc_v2v")
    ap.add_argument("--infra-preset", default="dsrc_v2i")
    ap.add_argument("--slack", type=float, default=DT / 2,
                    help="delivery slack [s]: DT/2 (default) rounds latency to the NEAREST step; 0 rounds it UP")
    args = ap.parse_args()

    os.makedirs(OUTPUT_DIR, exist_ok=True)
    data = run_study(args, os.path.join(OUTPUT_DIR, "raw_results.csv"))
    plot_main(data)
    plot_channel_check(data)