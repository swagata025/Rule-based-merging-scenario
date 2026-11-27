import argparse
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))          # .../src
PROJECT_ROOT = os.path.dirname(HERE)
DEFAULT_CONFIG = os.path.join(PROJECT_ROOT, "config", "merge.config.xml")
OUTPUT_DIR = os.path.join(HERE, "output", "event_based_real_comm", "run-1")

try:
    from dotenv import load_dotenv
    load_dotenv(os.path.join(PROJECT_ROOT, ".env"))
except ImportError:
    pass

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
from real_comm.channel import Channel

DT = 0.1
SORT_PERIOD = 2.0
LEADER_LOOKAHEAD = 150.0

# ---- Event-based V2V defaults (same as the perfect-comm event-based run) ----
DEFAULT_V_TH = 0.3          # [m/s]
DEFAULT_D_TH = 0.5          # [m]
DEFAULT_MAX_SILENCE = 1.0   # [s]

# Payload sizes [B] (same as the perfect-comm runs, so cost is comparable)
PKT_BYTES_V2I = 64
PKT_BYTES_I2V = 48
PKT_BYTES_V2V = 64

LOG_HEADER = ["t", "id", "origin", "lane", "dist_to_merge", "speed", "accel", "a_cmd",
              "seq", "pred", "failsafe", "pred_age", "v_m_known", "v2v_tx"]


def save_outputs(out_dir, tag, log, metrics, save_logs):
    os.makedirs(out_dir, exist_ok=True)
    suffix = f"_{tag}" if tag else ""
    summary_path = os.path.join(out_dir, f"metrics_summary{suffix}.csv")
    with open(summary_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Metric", "Value", "Unit"])
        for k, (val, unit) in metrics.items():
            w.writerow([k, val, unit])
    print(f"[SAVED] Metrics Summary -> {summary_path}")
    if save_logs:
        log_path = os.path.join(out_dir, f"sim_log{suffix}.csv")
        with open(log_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(LOG_HEADER)
            w.writerows(log)
        print(f"[SAVED] Vehicle Log     -> {log_path}")


def run(gui=True, sim_time=None, out_dir=OUTPUT_DIR, tag="", config_path=None,
        v_th=DEFAULT_V_TH, d_th=DEFAULT_D_TH, max_silence=DEFAULT_MAX_SILENCE,
        loss=0.0, delay=0.0, jitter=0.0, seed=1, sumo_seed=None,
        burst_min_steps=1, burst_max_steps=10, save_logs=False):

    cfg = config_path or os.environ.get("SUMO_CONFIG_PATH") or DEFAULT_CONFIG
    if not os.path.isabs(cfg):
        cfg = os.path.normpath(os.path.join(PROJECT_ROOT, cfg))
    if not os.path.isfile(cfg):
        raise FileNotFoundError(f"SUMO config file not found: {cfg}")

    sumo_binary = "sumo-gui" if gui else "sumo"
    traci.start([sumo_binary, "-c", cfg, "--step-length", str(DT),
                 "--collision.check-junctions", "true",
                 "--collision.action", "warn"]
                + (["--seed", str(sumo_seed)] if sumo_seed is not None else [])
                + (["--start", "--quit-on-end"] if gui else []))

    ramp_len = traci.lane.getLength("ramp_in_0")
    coordinator = InfrastructureCoordinator(ramp_len=ramp_len)

    ch_kw = dict(loss=loss, base_delay=delay, jitter=jitter,
                 burst_min_steps=burst_min_steps, burst_max_steps=burst_max_steps)
    v2i = Channel(seed=seed, **ch_kw)
    i2v = Channel(seed=seed + 1, **ch_kw)
    v2v = Channel(seed=seed + 2, **ch_kw)

    agents = {}
    log = []
    sort_steps = int(round(SORT_PERIOD / DT))
    seen_collisions = set()
    collisions = 0

    # Event-trigger state, one entry per V2V link (keyed by FOLLOWER id).
    # Stores what the sender last TRANSMITTED (not what was received), because
    # the sender has no way of knowing whether the packet was dropped.
    v2v_links = {}
    trig_counts = {"init": 0, "speed": 0, "dist": 0, "heartbeat": 0}

    conflict_events = 0
    conflict_steps = 0
    prev_failsafe_set = set()

    step = 0
    t = 0.0
    metrics = None
    try:
        while traci.simulation.getMinExpectedNumber() > 0 and (sim_time is None or step * DT < sim_time):
            traci.simulationStep()
            step += 1
            t = traci.simulation.getTime()
            for ch in (v2i, i2v, v2v):
                ch.step()

            # Collision check
            for c in traci.simulation.getCollisions():
                key = (c.collider, c.victim)
                if key not in seen_collisions:
                    seen_collisions.add(key)
                    print(f"[COLLISION t={t:.1f}] collider={c.collider} "
                          f"victim={c.victim} type={c.type} lane={c.lane} pos={c.pos:.1f}")
            collisions = len(seen_collisions)

            # ---- 1. read own state and SEND V2I uplink ----------------------------------
            states = {}
            for vid in traci.vehicle.getIDList():
                if vid not in agents:
                    agents[vid] = VehicleAgent(vid, DT)
                    traci.vehicle.setSpeedMode(vid, 0)
                ag = agents[vid]
                st = ag.update_state()
                states[vid] = st

                # V2I: report every step until the first downlink arrives (implicit ack)
                if st["lane"] in ("main", "ramp") and not ag.sequenced:
                    v2i.send({"id": vid, "lane": st["lane"], "speed": st["speed"],
                              "dist": st["dist_to_merge"], "ts": t}, t)

            # ---- 1b. EVENT-TRIGGERED V2V: predecessor -> follower ------------------------
            v2v_tx_flags = {}
            for vid, ag in agents.items():
                pid = ag.pred_id
                p = states.get(pid) if pid else None
                if not p:
                    continue

                link = v2v_links.get(vid)
                reason = None
                if link is None or link["pred"] != pid:
                    reason = "init"                      # new predecessor -> send immediately
                else:
                    age = t - link["ts"]
                    # what the follower's dead-reckoning currently believes
                    d_hat = link["d"] - link["v"] * age
                    if abs(p["speed"] - link["v"]) > v_th:
                        reason = "speed"
                    elif abs(p["dist_to_merge"] - d_hat) > d_th:
                        reason = "dist"
                    elif age >= max_silence - 1e-9:
                        reason = "heartbeat"

                if reason:
                    v2v.send({"to": vid, "from": pid, "ts": t, "speed": p["speed"],
                              "dist_to_merge": p["dist_to_merge"], "length": p["length"]}, t)
                    v2v_links[vid] = {"pred": pid, "v": p["speed"],
                                      "d": p["dist_to_merge"], "ts": t}
                    trig_counts[reason] += 1
                    v2v_tx_flags[vid] = 1

            # ---- 2. clean up vehicles that left the network -----------------------------
            for vid in traci.simulation.getArrivedIDList():
                agents.pop(vid, None)
                states.pop(vid, None)
                coordinator.remove_vehicle(vid)
                v2v_links.pop(vid, None)
                prev_failsafe_set.discard(vid)

            # ---- 2b. DELIVER messages whose delivery time has arrived -------------------
            for m in v2i.receive(t):
                if m["id"] in agents:
                    coordinator.receive_vehicle_data(m["id"], m["lane"], m["speed"], m["dist"], m["ts"])
            for m in i2v.receive(t):
                if m["to"] in agents:
                    agents[m["to"]].on_downlink(m)
            for m in v2v.receive(t):
                if m["to"] in agents:
                    agents[m["to"]].on_v2v(m)

            # ---- 3. low-frequency sequencing + I2V broadcast ----------------------------
            if step % sort_steps == 0:
                coordinator.run_sorting_algorithm(t)
                for m in coordinator.downlink_messages(t):
                    i2v.send(m, t)

            # ---- 4. 10 Hz control using ONLY delivered information ----------------------
            for vid, ego in states.items():
                ag = agents[vid]
                pred_id = ag.pred_id
                pred = ag.predecessor_estimate(t)
                pred_age = (t - ag.pred_msg["ts"]) if ag.pred_msg else float("nan")

                leader = None
                info = traci.vehicle.getLeader(vid, LEADER_LOOKAHEAD)
                if info:
                    lid, gap = info
                    if lid in states:
                        leader = {"speed": states[lid]["speed"], "gap": gap}

                ctrl = ag.controller
                if ctrl.failsafe_active(ego, leader):
                    conflict_steps += 1
                    if vid not in prev_failsafe_set:
                        conflict_events += 1
                        prev_failsafe_set.add(vid)
                    a_cmd = ctrl.a_comf_min
                    ctrl.prev_a = a_cmd
                else:
                    prev_failsafe_set.discard(vid)
                    a_cmd = ctrl.compute_acceleration(ego, pred, ag.v_m)
                traci.vehicle.setSpeed(vid, max(0.0, ego["speed"] + a_cmd * DT))

                if save_logs:
                    log.append((round(t, 1), vid, ego["origin"], ego["lane"],
                                round(ego["dist_to_merge"], 2), round(ego["speed"], 3),
                                round(ego["accel"], 3), a_cmd, coordinator.get_sequence_id(vid),
                                pred_id, int(ctrl.failsafe), round(pred_age, 2),
                                round(ag.v_m, 2), v2v_tx_flags.get(vid, 0)))

                if step % 600 == 0:
                    d_pred = f"{pred['dist_to_merge']:.1f}" if pred else "-"
                    print(f"[{t:6.1f}s] {vid:<14}({ego['lane']:<8}) v={ego['speed']:5.1f} "
                          f"d2m={ego['dist_to_merge']:7.1f} pred={pred_id} (d={d_pred}, age={pred_age:.2f}) "
                          f"a={a_cmd:5.2f} v_m={ag.v_m:.1f}")

    except KeyboardInterrupt:
        print("\nInterrupted by user.")

    finally:
        try:
            traci.close()
        except Exception:
            pass

        total_msgs = v2i.sent + i2v.sent + v2v.sent
        total_dropped = v2i.dropped + i2v.dropped + v2v.dropped
        total_bytes = (v2i.sent * PKT_BYTES_V2I + i2v.sent * PKT_BYTES_I2V
                       + v2v.sent * PKT_BYTES_V2V)
        total_kb = total_bytes / 1024.0
        bitrate_kbps = (total_bytes * 8.0 / 1000.0) / max(t, DT)
        v2v_loss = v2v.dropped / v2v.sent if v2v.sent else 0.0

        metrics = {
            "Param_V_Th_mps": (v_th, "m/s"),
            "Param_D_Th_m": (d_th, "m"),
            "Param_Max_Silence_s": (max_silence, "s"),
            "Param_Loss": (loss, "burst-start prob/step"),
            "Param_Delay_s": (delay, "s"),
            "Param_Jitter_s": (jitter, "s"),
            "Param_Burst_Min_Steps": (burst_min_steps, "steps"),
            "Param_Burst_Max_Steps": (burst_max_steps, "steps"),
            "Param_Channel_Seed": (seed, ""),
            "Duration_s": (round(t, 1), "s"),
            "Collisions": (collisions, "count"),
            "TTC_Conflict_Events": (conflict_events, "count"),
            "TTC_Conflict_Steps": (conflict_steps, "steps"),
            "Messages_V2I_Sent": (v2i.sent, "packets"),
            "Messages_I2V_Sent": (i2v.sent, "packets"),
            "Messages_V2V_Sent": (v2v.sent, "packets"),
            "Messages_Total_Sent": (total_msgs, "packets"),
            "Messages_Total_Dropped": (total_dropped, "packets"),
            "V2I_Drop_Rate": (round(v2i.dropped / v2i.sent, 4) if v2i.sent else 0.0, "fraction"),
            "I2V_Drop_Rate": (round(i2v.dropped / i2v.sent, 4) if i2v.sent else 0.0, "fraction"),
            "V2V_Drop_Rate": (round(v2v_loss, 4), "fraction"),
            "V2V_Trig_Init": (trig_counts["init"], "events"),
            "V2V_Trig_Speed": (trig_counts["speed"], "events"),
            "V2V_Trig_Dist": (trig_counts["dist"], "events"),
            "V2V_Trig_Heartbeat": (trig_counts["heartbeat"], "events"),
            "Comm_Cost_Total_Bytes": (total_bytes, "B"),
            "Comm_Cost_Total_KB": (round(total_kb, 3), "KB"),
            "Comm_Cost_Bitrate_kbps": (round(bitrate_kbps, 3), "kbps"),
        }

        print(f"\nDone (Event-Based + Realistic Channel). t={t:.1f}s | "
              f"Collisions={collisions} | TTC Conflicts={conflict_events}")
        print(f"Messages: Total={total_msgs} (V2I={v2i.sent}, I2V={i2v.sent}, V2V={v2v.sent}) "
              f"| dropped={total_dropped}")
        print(f"V2V triggers: {trig_counts}")
        print(f"Comm Cost: {total_kb:.2f} KB ({bitrate_kbps:.2f} kbps)")
        for name, ch in (("v2i", v2i), ("i2v", i2v), ("v2v", v2v)):
            rate = ch.dropped / ch.sent if ch.sent else 0.0
            print(f"  {name}: sent={ch.sent} dropped={ch.dropped} ({rate:.1%}) bursts={ch.bursts}")

        if out_dir:
            save_outputs(out_dir, tag, log, metrics, save_logs)

    return metrics


if __name__ == "__main__":
    env_gui = os.environ.get("SUMO_GUI", "true").lower() in ("true", "1", "yes")
    env_time = os.environ.get("SIM_TIME")
    default_time = float(env_time) if env_time else None

    ap = argparse.ArgumentParser(description="Event-triggered V2V merge sim over a realistic channel.")
    ap.add_argument("--nogui", action="store_true")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--time", type=float, default=default_time)
    ap.add_argument("--config", type=str, default=None)
    ap.add_argument("--out-dir", default=OUTPUT_DIR)
    ap.add_argument("--tag", default="")
    ap.add_argument("--save-log", action="store_true", help="write per-step sim_log.csv")
    ap.add_argument("--sumo-seed", type=int, default=None, help="SUMO traffic seed")
    # event triggers
    ap.add_argument("--v-th", type=float, default=DEFAULT_V_TH)
    ap.add_argument("--d-th", type=float, default=DEFAULT_D_TH)
    ap.add_argument("--max-silence", type=float, default=DEFAULT_MAX_SILENCE)
    # channel
    ap.add_argument("--loss", type=float, default=0.0, help="burst-start probability per step (0-1)")
    ap.add_argument("--burst-min-steps", type=int, default=1)
    ap.add_argument("--burst-max-steps", type=int, default=10)
    ap.add_argument("--delay", type=float, default=0.0)
    ap.add_argument("--jitter", type=float, default=0.0)
    ap.add_argument("--seed", type=int, default=1, help="base RNG seed for the channels")
    args = ap.parse_args()

    use_gui = True if args.gui else (False if args.nogui else env_gui)
    run(gui=use_gui, sim_time=args.time, out_dir=args.out_dir, tag=args.tag,
        config_path=args.config, v_th=args.v_th, d_th=args.d_th,
        max_silence=args.max_silence, loss=args.loss, delay=args.delay,
        jitter=args.jitter, seed=args.seed, sumo_seed=args.sumo_seed,
        burst_min_steps=args.burst_min_steps, burst_max_steps=args.burst_max_steps,
        save_logs=args.save_log)