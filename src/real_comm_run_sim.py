import argparse
import csv
import math
import os
import sys

# Compute paths relative to project root
HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(HERE)
DEFAULT_CONFIG = os.path.join(PROJECT_ROOT, "config", "merge.config.xml")

# Load environment variables from .env if present
try:
    from dotenv import load_dotenv
    load_dotenv(os.path.join(PROJECT_ROOT, ".env"))
except ImportError:
    pass

# Ensure SUMO_HOME binaries and tools are in PATH and sys.path if specified
sumo_home = os.environ.get("SUMO_HOME")
if sumo_home and os.path.isdir(sumo_home):
    tools = os.path.join(sumo_home, "tools")
    bin_dir = os.path.join(sumo_home, "bin")
    if tools not in sys.path:
        sys.path.append(tools)
    if bin_dir not in os.environ.get("PATH", ""):
        os.environ["PATH"] = bin_dir + os.pathsep + os.environ.get("PATH", "")

import traci

from real_comm.agent import VehicleAgent
from real_comm.infrastructure import InfrastructureCoordinator
from real_comm.channel import RealisticChannel                      # CHANGED

DT = 0.1
SORT_PERIOD = 2.0          # [s] infrastructure sorting period (0.5 Hz, paper: "low frequency" vs 10 Hz control)
LEADER_LOOKAHEAD = 150.0   # [m] radar range used by the TTC fail-safe
COMM_RANGE = 300.0         # [m] radius used to count "neighbours" for the density-dependent loss   # NEW

LOG_HEADER = ["t", "id", "origin", "lane", "dist_to_merge", "speed", "accel", "a_cmd",
              "seq", "pred", "failsafe", "pred_age", "v_m_known"]


# def save_log(log, log_path):
#     with open(log_path, "w", newline="") as f:
#         w = csv.writer(f)
#         w.writerow(LOG_HEADER)
#         w.writerows(log)
#     print(f"Log saved to {log_path} ({len(log)} rows)")


class PerfectChannel:
    """Ideal link: no loss, zero delay, delivered in the SAME step (same as the old Channel(0, 0, 0))."""
    effective_loss = 0.0
    mean_latency = 0.0

    def __init__(self):
        self.queue = []
        self.sent = self.dropped = self.bursts = 0

    def send(self, msg, now, **_):
        self.sent += 1
        self.queue.append(msg)

    def receive(self, now):
        out, self.queue = self.queue, []
        return out


def neighbour_counts(positions, radius):
    """Number of OTHER vehicles within `radius` metres of each vehicle (Euclidean, from SUMO x/y)."""
    ids = list(positions)
    r2 = radius * radius
    counts = {v: 0 for v in ids}
    for i in range(len(ids)):
        xi, yi = positions[ids[i]]
        for j in range(i + 1, len(ids)):
            xj, yj = positions[ids[j]]
            if (xi - xj) ** 2 + (yi - yj) ** 2 <= r2:
                counts[ids[i]] += 1
                counts[ids[j]] += 1
    return counts


def run(
    gui=True,
    sim_time=None,
    log_path=None,
    config_path=None,
    loss_scale=1.0,            # CHANGED: multiplies all loss sources (0 = no loss, 1 = preset)
    delay_scale=1.0,           # CHANGED: multiplies the base latency
    jitter_scale=1.0,          # CHANGED: multiplies the random (log-normal) latency part
    seed=1,
    v2v_preset="dsrc",         # NEW: radio for vehicle <-> vehicle
    infra_preset="dsrc",       # NEW: radio for V2I / I2V ("dsrc", "cv2x" or "cellular")
    in_order=False,            # NEW: True = a link never reorders packets
    comm_range=COMM_RANGE,
    loss_components=("burst", "distance", "collision"),   # NEW: which loss sources are active
    deliver_slack=0.0,         # NEW: deliver packets due within this many seconds AFTER the current step.
                               #      0 = round latency UP to the next step; DT/2 = round to the NEAREST step
    perfect=False,             # NEW: True = ideal channels (no loss/delay), ignores the scales/presets
    return_metrics=False,      # NEW: True = return a dict (collisions, min_gap, channel stats)
):

    cfg = config_path or os.environ.get("SUMO_CONFIG_PATH") or DEFAULT_CONFIG
    if not os.path.isabs(cfg):
        cfg = os.path.normpath(os.path.join(PROJECT_ROOT, cfg))

    if not os.path.isfile(cfg):
        raise FileNotFoundError(f"SUMO config file not found: {cfg}")

    sumo_binary = "sumo-gui" if gui else "sumo"
    traci.start([sumo_binary, "-c", cfg, "--step-length", str(DT),
                 "--collision.check-junctions", "true",
                 "--collision.action", "warn"]
                + (["--start", "--quit-on-end"] if gui else []))

    ramp_len = traci.lane.getLength("ramp_in_0")
    coordinator = InfrastructureCoordinator(ramp_len=ramp_len)

    knobs = dict(loss_scale=loss_scale, delay_scale=delay_scale,
                 jitter_scale=jitter_scale, in_order=in_order,
                 loss_components=loss_components)
    if perfect:
        v2i, i2v, v2v = PerfectChannel(), PerfectChannel(), PerfectChannel()
    else:
        v2i = RealisticChannel(infra_preset, seed=seed,     **knobs)   # vehicle -> RSU
        i2v = RealisticChannel(infra_preset, seed=seed + 1, **knobs)   # RSU -> vehicle
        v2v = RealisticChannel(v2v_preset,   seed=seed + 2, **knobs)   # vehicle -> vehicle

    agents = {}
    collisions = 0
    min_gap = float("inf")     # NEW: smallest bumper-to-bumper gap to a leader seen in the whole run [m]
    log = []
    sort_steps = int(round(SORT_PERIOD / DT))
    seen_collisions = set()
    step = 0
    t = 0.0
    try:
        while traci.simulation.getMinExpectedNumber() > 0 and (sim_time is None or step * DT < sim_time):
            traci.simulationStep()
            step += 1
            t = traci.simulation.getTime()
            # (channel.step() is no longer needed: burst state is time-based and advanced lazily)

            #Collision Check
            for c in traci.simulation.getCollisions():
                key = (c.collider, c.victim)
                if key not in seen_collisions:
                    seen_collisions.add(key)
                    print(f"[COLLISION t={t:.1f}] collider={c.collider} "
                          f"victim={c.victim} type={c.type} lane={c.lane} pos={c.pos:.1f}")
            collisions = len(seen_collisions)

            # ---- 1a. read own state (local sensors, perfect) ---------------------------------
            states = {}
            positions = {}
            for vid in traci.vehicle.getIDList():
                if vid not in agents:
                    agents[vid] = VehicleAgent(vid, DT)
                    traci.vehicle.setSpeedMode(vid, 0)
                ag = agents[vid]
                st = ag.update_state()
                states[vid] = st
                positions[vid] = traci.vehicle.getPosition(vid)          # NEW: for distance / density

            # NEW: channel load seen by each sender, and by the RSU (RSU assumed at the merge point)
            nbrs = neighbour_counts(positions, comm_range)
            rsu_load = sum(1 for s in states.values()
                           if s["dist_to_merge"] is not None and abs(s["dist_to_merge"]) <= comm_range)

            # ---- 1b. SEND messages -----------------------------------------------------------
            for vid, ag in agents.items():
                st = states.get(vid)
                if st is None:
                    continue
                # V2I uplink: keep reporting every step until the first downlink arrives (= implicit ack)
                if st["lane"] in ("main", "ramp") and not ag.sequenced:
                    v2i.send({"id": vid, "lane": st["lane"], "speed": st["speed"],
                              "dist": st["dist_to_merge"], "ts": t}, t,
                             src=vid, dst="rsu",
                             distance=abs(st["dist_to_merge"]),
                             n_neighbors=rsu_load)

            # V2V beacons: the predecessor's state is sent to the follower that needs it.
            for vid, ag in agents.items():
                p = states.get(ag.pred_id) if ag.pred_id else None
                if p:
                    (x1, y1), (x2, y2) = positions[ag.pred_id], positions[vid]
                    v2v.send({"to": vid, "from": ag.pred_id, "ts": t, "speed": p["speed"],
                              "dist_to_merge": p["dist_to_merge"], "length": p["length"]}, t,
                             src=ag.pred_id, dst=vid,
                             distance=math.hypot(x1 - x2, y1 - y2),
                             n_neighbors=nbrs.get(ag.pred_id, 0))

            # ---- 2. clean up vehicles that left the network ----------------------------------
            for vid in traci.simulation.getArrivedIDList():
                agents.pop(vid, None)
                states.pop(vid, None)
                coordinator.remove_vehicle(vid)

            # ---- 2b. DELIVER messages whose delivery time has arrived ------------------------
            # (the 'in agents' checks stop a late packet from reviving a vehicle that already left)
            for m in v2i.receive(t + deliver_slack):
                if m["id"] in agents:
                    coordinator.receive_vehicle_data(m["id"], m["lane"], m["speed"], m["dist"], m["ts"])
            for m in i2v.receive(t + deliver_slack):
                if m["to"] in agents:
                    agents[m["to"]].on_downlink(m)
            for m in v2v.receive(t + deliver_slack):
                if m["to"] in agents:
                    agents[m["to"]].on_v2v(m)

            # ---- 3. low-frequency sequencing, then broadcast the result over I2V -------------
            if step % sort_steps == 0:
                coordinator.run_sorting_algorithm(t)
                for m in coordinator.downlink_messages(t):
                    tgt = states.get(m["to"])
                    i2v.send(m, t, src="rsu", dst=m["to"],
                             distance=abs(tgt["dist_to_merge"]) if tgt else None,
                             n_neighbors=rsu_load)

            # ---- 4. 10 Hz longitudinal control: each vehicle uses ONLY what it knows ---------
            for vid, ego in states.items():
                ag = agents[vid]
                pred_id = ag.pred_id                      # as last told by the RSU
                pred = ag.predecessor_estimate(t)         # last V2V snapshot, extrapolated; None if missing/stale
                pred_age = (t - ag.pred_msg["ts"]) if ag.pred_msg else float("nan")

                # Physical leader from onboard radar (perfect), used only by the TTC check
                leader = None
                info = traci.vehicle.getLeader(vid, LEADER_LOOKAHEAD)
                if info:
                    lid, gap = info
                    min_gap = min(min_gap, gap)
                    if lid in states:
                        leader = {"speed": states[lid]["speed"], "gap": gap}

                ctrl = ag.controller                      # each vehicle owns its controller
                if ctrl.failsafe_active(ego, leader):
                    # TTC fail-safe: our own controller brakes at its comfort-deceleration limit.

                    a_cmd = ctrl.a_comf_min
                    ctrl.prev_a = a_cmd
                else:
                    a_cmd = ctrl.compute_acceleration(ego, pred, ag.v_m)   # ag.v_m = last RECEIVED v_m
                traci.vehicle.setSpeed(vid, max(0.0, ego["speed"] + a_cmd * DT))

                log.append((round(t, 1), vid, ego["origin"], ego["lane"], round(ego["dist_to_merge"], 2),
                            round(ego["speed"], 3), round(ego["accel"], 3), a_cmd,
                            coordinator.get_sequence_id(vid), pred_id, int(ctrl.failsafe),
                            round(pred_age, 2), round(ag.v_m, 2)))

                # if step % 20 == 0:
                #     d_pred = f"{pred['dist_to_merge']:.1f}" if pred else "-"
                #     print(f"[{t:6.1f}s] {vid:<14}({ego['lane']:<8}) v={ego['speed']:5.1f} "
                #           f"d2m={ego['dist_to_merge']:7.1f} pred={pred_id} (d={d_pred}, age={pred_age:.2f}) "
                #           f"a={a_cmd:5.2f} v_m={ag.v_m:.1f}")

    except KeyboardInterrupt:
        print("\nInterrupted by user.")

    finally:
        # Runs on normal end, Ctrl+C, or a crash: always close SUMO quietly and save the log.
        try:
            traci.close()
        except Exception:
            pass      # SUMO may already be gone (it receives the same Ctrl+C)

        print(f"\nDone. t={t:.0f}s  collisions={collisions}")
        for name, ch in (("v2i", v2i), ("i2v", i2v), ("v2v", v2v)):
            print(f"  {name}: sent={ch.sent} dropped={ch.dropped} ({ch.effective_loss:.1%}) "
                  f"bursts={ch.bursts} mean_latency={ch.mean_latency * 1000:.1f} ms")

        # if log_path:
        #     save_log(log, log_path)

    if return_metrics:
        return {"collisions": collisions, "min_gap": min_gap,
                "loss": {n: c.effective_loss for n, c in (("v2i", v2i), ("i2v", i2v), ("v2v", v2v))},
                "latency_ms": {n: c.mean_latency * 1000.0 for n, c in (("v2i", v2i), ("i2v", i2v), ("v2v", v2v))}}
    return collisions


if __name__ == "__main__":
    env_gui = os.environ.get("SUMO_GUI", "true").lower() in ("true", "1", "yes")
    env_time = os.environ.get("SIM_TIME")
    default_time = float(env_time) if env_time else None
    default_log = os.environ.get("SIM_LOG_PATH", os.path.join(PROJECT_ROOT, "sim_log.csv"))

    ap = argparse.ArgumentParser(description="Run CAV cooperative merge simulation.")
    ap.add_argument("--nogui", action="store_true", help="run headless (much faster)")
    ap.add_argument("--gui", action="store_true", help="force run with GUI")
    ap.add_argument("--time", type=float, default=default_time, help="stop after this many sim seconds")
    ap.add_argument("--config", type=str, default=None, help="path to custom SUMO config file")
    ap.add_argument("--log", default=default_log, help="CSV output log path")
    ap.add_argument("--loss-scale", type=float, default=1.0,
                    help="multiplier on all loss sources (0 = lossless, 1 = preset value)")
    ap.add_argument("--delay-scale", type=float, default=1.0, help="multiplier on the base latency")
    ap.add_argument("--jitter-scale", type=float, default=1.0,
                    help="multiplier on the random (log-normal) latency component")
    ap.add_argument("--v2v-preset", choices=["dsrc", "cv2x", "cellular"], default="dsrc",
                    help="radio model for vehicle-to-vehicle")
    ap.add_argument("--infra-preset", choices=["dsrc", "cv2x", "cellular"], default="dsrc",
                    help="radio model for V2I / I2V")
    ap.add_argument("--in-order", action="store_true", help="never reorder packets within a link")
    ap.add_argument("--loss-components", default="burst,distance,collision",
                    help="comma list of active loss sources: burst, distance, collision")
    ap.add_argument("--deliver-slack", type=float, default=0.0,
                    help="seconds; 0.05 rounds latency to the nearest 0.1 s step instead of up")
    ap.add_argument("--comm-range", type=float, default=COMM_RANGE,
                    help="radius [m] used to count neighbours for the density-dependent loss")
    ap.add_argument("--seed", type=int, default=1, help="base RNG seed for the channels")
    args = ap.parse_args()

    use_gui = True if args.gui else (False if args.nogui else env_gui)
    run(gui=use_gui, sim_time=args.time, log_path=args.log, config_path=args.config,
        loss_scale=args.loss_scale, delay_scale=args.delay_scale, jitter_scale=args.jitter_scale,
        seed=args.seed, v2v_preset=args.v2v_preset, infra_preset=args.infra_preset,
        in_order=args.in_order, comm_range=args.comm_range,
        loss_components=tuple(args.loss_components.split(",")), deliver_slack=args.deliver_slack)