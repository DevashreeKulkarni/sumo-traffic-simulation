# #!/usr/bin/env python3
# """
# Simple actuated TLS controller using lane occupancy (no inductionLoop detectors).
# Uses traci.lane.getLastStepVehicleNumber(laneID) to decide whether to extend green.
# Configured for your network IDs (J1,J2,J5,J6) and the lane names from testt.net.xml.
# """

# import traci
# import traci.exceptions
# import sys


# SUMO_BINARY = "sumo-gui"   
# SUMO_CONFIG = "testt.sumocfg"  
# TLS_IDS = ["J1","J2","J5","J6"]  


# MIN_GREEN = 8      # min green time bef phase can change
# MAX_GREEN = 40     # max green time (forces phase change after )
# YELLOW_DUR = 3     # dur of yellow phase
# MAX_SIM_SECONDS = 3600  # end simulation after this many seconds
# # ----------------------------

# # Each TLS (traffic light signal) has multiple lanes connected.
# # we define which lanes are relevant for phase 0 (North-South green) and phase 2 (East-West green).
# # lane IDs must match the ones in your testt.net.xml network file.
# PHASE_LANES = {
#     "J1": {
#         0: ["-E1_0","-E1_1","-E2_0","-E2_1"],   # incom lanes for NS direction
#         2: ["E0_0","E0_1","-E3_0","-E3_1"],     # incom lanes for EW direction
#     },
#     "J2": {
#         0: ["E7_0","E7_1","-E10_0","-E10_1"],
#         2: ["-E11_0","-E11_1","E1_0","E1_1"],
#     },
#     "J5": {
#         0: ["-E6_0","-E6_1","-E4_0","-E4_1"],
#         2: ["E3_0","E3_1","-E5_0","-E5_1"],
#     },
#     "J6": {
#         0: ["-E9_0","-E9_1","-E7_0","-E7_1"],
#         2: ["E4_0","E4_1","-E8_0","-E8_1"],
#     },
# }

#!/usr/bin/env python3
"""
Aggressive, real-time TLS controller with small extensibility hooks and metrics.

Light additions (non-invasive):
 - CONTROL_MODE (local/auction/negotiation) and stubs for future integration
 - per-vehicle waiting-time tracking (simple speed-based heuristic)
 - per-step metrics collection -> saved to metrics.csv at end
 - small startup dump of controlled lanes to help mapping
 - DEBUG logging toggle
 - CLI option --mode to pick control mode
"""

import sys
import os
import time
import argparse
import csv
import logging

import traci
import traci.exceptions
from collections import defaultdict

# ---------- CONFIG ----------
SUMO_BINARY = "sumo-gui"   # or "sumo" (can be overridden by --sumo-binary)
SUMO_CONFIG = "testt.sumocfg"
TLS_IDS = ["J1","J2","J5","J6"]

# Timing (you said you wanted these faster)
MIN_GREEN = 5
MAX_GREEN = 25
YELLOW_DUR = 2
MAX_SIM_SECONDS = 3600
PREEMPT_COOLDOWN = 2

# Operation mode: "local" uses the local heuristic controller,
# "auction" and "negotiation" will call stubs where you can add logic later.
CONTROL_MODE = "local"  # overridden by CLI --mode

# Small debug toggle (also controlled by --no-debug)
DEBUG = True

# Output metric file
METRICS_CSV = "metrics.csv"
# ----------------------------

PHASE_LANES = {
    "J1": {
        0: ["-E1_0","-E1_1","-E2_0","-E2_1"],
        2: ["E0_0","E0_1","-E3_0","-E3_1"],
    },
    "J2": {
        0: ["E7_0","E7_1","-E10_0","-E10_1"],
        2: ["-E11_0","-E11_1","E1_0","E1_1"],
    },
    "J5": {
        0: ["-E6_0","-E6_1","-E4_0","-E4_1"],
        2: ["E3_0","E3_1","-E5_0","-E5_1"],
    },
    "J6": {
        0: ["-E9_0","-E9_1","-E7_0","-E7_1"],
        2: ["E4_0","E4_1","-E8_0","-E8_1"],
    },
}

# ---------------- Helpers / Stubs ----------------

def setup_logging():
    """Configure python logging according to DEBUG flag."""
    level = logging.DEBUG if DEBUG else logging.INFO
    logging.basicConfig(level=level, format="[%(levelname)s] %(message)s")


def dbg(*args, **kwargs):
    """Compatibility wrapper used across file for debug printing.

    We keep a thin wrapper so older debug statements remain unchanged.
    """
    if DEBUG:
        logging.debug(" " .join(str(a) for a in args))

def count_vehicles_on_lanes(lane_list):
    """Return total number of vehicles across lane_list. Missing lanes -> 0."""
    total = 0
    for lane in lane_list:
        try:
            total += traci.lane.getLastStepVehicleNumber(lane)
        except traci.exceptions.TraCIException:
            dbg(f"Warning: lane '{lane}' not found in network.")
    return total

def vehicles_on_lanes_ids(lane_list):
    """Return list of vehicle IDs on these lanes (may be empty)."""
    vids = []
    for lane in lane_list:
        try:
            vids.extend(traci.lane.getLastStepVehicleIDs(lane))
        except traci.exceptions.TraCIException:
            pass
    return vids

# -- Prediction / Messaging stubs (to be implemented later) --

def predict_outflow(tls):
    """
    Stub for outgoing-flow prediction for TLS 'tls'.
    Return a dict of neighbor_id -> predicted_count or a single scalar.
    TODO: replace with your predictive model (UniComm style).
    """
    # simple placeholder: return zeros (no predicted outflow)
    return {}


def _is_emergency_vehicle(vid):
    """Return True if vehicle vid has type 'emergency' according to SUMO routes."""
    try:
        vtype = traci.vehicle.getTypeID(vid)
        return vtype == "emergency"
    except traci.exceptions.TraCIException:
        return False

def send_msg(peer_id, payload):
    """
    Stub to send a message to peer intersection.
    Replace with network/MQTT/etc logic in future.
    """
    dbg(f"[MSG_SEND] to {peer_id}: {payload}")

def receive_msgs():
    """
    Stub to receive messages from neighbors.
    Replace with actual message handling; return list of messages.
    """
    # placeholder: no messages
    return []

# ---------------- Metrics tracking ----------------

class MetricsCollector:
    def __init__(self, tls_ids):
        self.tls_ids = tls_ids
        # list of per-step rows (dicts)
        self.rows = []
        # per-vehicle wait bookkeeping
        self.wait_start = {}       # vid -> sim_time when started waiting
        self.wait_accum = defaultdict(float)  # vid -> total waited seconds
        # throughput: count arrivals this step (arrived vehicles)
        self.total_arrived = 0
        # preempt event count
        self.preempt_events = defaultdict(int)

    def record_step(self, sim_time, tls_status):
        """
        tls_status: dict tls -> {"phase":int, "count0":int, "count2":int}
        """
        row = {"time": sim_time}
        for tls in self.tls_ids:
            st = tls_status.get(tls, {})
            row[f"{tls}_phase"] = st.get("phase", -1)
            row[f"{tls}_q0"] = st.get("count0", 0)
            row[f"{tls}_q2"] = st.get("count2", 0)
        row["arrived_total"] = self.total_arrived
        # reset arrived counter for next step accumulation
        self.total_arrived = 0
        self.rows.append(row)

    def mark_preempt(self, tls):
        self.preempt_events[tls] += 1

    def vehicle_seen(self, vid, sim_time):
        """Called when vehicle is observed this step. Manage waiting tracking using speed."""
        try:
            speed = traci.vehicle.getSpeed(vid)
        except traci.exceptions.TraCIException:
            return
        # speed < 0.1 m/s considered stopped/waiting
        if speed < 0.1:
            if vid not in self.wait_start:
                self.wait_start[vid] = sim_time
        else:
            if vid in self.wait_start:
                waited = sim_time - self.wait_start.pop(vid)
                self.wait_accum[vid] += waited

    def mark_arrived(self, vid):
        """A vehicle arrived/finished route in this step."""
        # if a vehicle is still in wait_start, finalize its wait
        if vid in self.wait_start:
            waited = 0.0  # arrived while stopped -> consider zero additional
            self.wait_accum[vid] += waited
            self.wait_start.pop(vid, None)
        self.total_arrived += 1

    def finalize(self):
        """Write metrics to CSV and print summary stats."""
        if not self.rows:
            dbg("No metrics collected.")
            return
        # write CSV
        keys = sorted(self.rows[0].keys())
        with open(METRICS_CSV, "w", newline="") as f:
            w = csv.DictWriter(f, keys)
            w.writeheader()
            w.writerows(self.rows)
        dbg(f"Metrics written to {METRICS_CSV}")

        # compute average waiting across vehicles
        total_wait = sum(self.wait_accum.values())
        vehicles = len(self.wait_accum)
        avg_wait = (total_wait / vehicles) if vehicles > 0 else 0.0
        dbg(f"Vehicles tracked for waiting: {vehicles}, avg wait secs: {avg_wait:.2f}")
        # preempt summary
        dbg("Preempt events per TLS:", dict(self.preempt_events))

#  Controller (main) 

def run_controller(mode):
    dbg(f"Starting controller in mode='{mode}'")
    # Human-friendly startup summary (printed to terminal)
    logging.info("--- TLS Controller startup ---")
    logging.info(f"Mode: {mode}")
    logging.info("Behaviour: local heuristic with emergency preemption, vehicle-wait tracking, and per-step metrics (written to CSV).")
    logging.info(f"Controlled intersections: {', '.join(TLS_IDS)}")
    logging.info(f"Metrics CSV file: {METRICS_CSV}")
    logging.info("Will print preemption events and a brief human-readable trace during the run.")
    # start SUMO (binary chosen by CLI or environment)
    dbg(f"Using SUMO binary: {SUMO_BINARY}, config: {SUMO_CONFIG}")
    traci.start([SUMO_BINARY, "-c", SUMO_CONFIG])
    sim_time = 0

    metrics = MetricsCollector(TLS_IDS)

    # state per TLS
    state = {}
    for tls in TLS_IDS:
        try:
            traci.trafficlight.setPhase(tls, 0)
        except traci.exceptions.TraCIException:
            dbg(f"Warning: TLS {tls} not found in network.")
        state[tls] = {
            "phase": 0,
            "elapsed": 0,
            "last_preempt_simtime": -9999
        }

    # startup dump of controlled lanes to help mapping
    dbg("Startup: controlled lanes for TLSs (use to verify PHASE_LANES):")
    for tls in TLS_IDS:
        try:
            controlled = traci.trafficlight.getControlledLanes(tls)
            dbg(f"  {tls}: {controlled}")
        except traci.exceptions.TraCIException:
            dbg(f"  {tls}: <no controlled lanes or TLS missing>")

    # verify that lanes referenced in PHASE_LANES exist in network
    missing_lanes = []
    for tls, mapping in PHASE_LANES.items():
        for phase, lanes in mapping.items():
            for lane in lanes:
                try:
                    # ask SUMO for last step number to check existence
                    traci.lane.getLastStepVehicleNumber(lane)
                except traci.exceptions.TraCIException:
                    missing_lanes.append((tls, phase, lane))
    if missing_lanes:
        dbg("Warning: some PHASE_LANES entries were not found in the network:")
        for tls, phase, lane in missing_lanes:
            dbg(f"  TLS {tls} phase {phase} missing lane id: {lane}")

    try:
        while sim_time < MAX_SIM_SECONDS:
            traci.simulationStep()
            sim_time += 1

            # handle incoming messages (stub)
            messages = receive_msgs()
            if messages:
                dbg(f"[{sim_time}] Received messages:", messages)
                # TODO: process messages to adjust bids / predictions

            # get arrived vehicles this step for throughput metric
            try:
                arrived = traci.simulation.getArrivedIDList()
            except Exception:
                arrived = []
            for vid in arrived:
                metrics.mark_arrived(vid)

            # --- Emergency vehicle handling (preemption) ---
            # If any emergency vehicle is detected on incoming lanes for a TLS,
            # we attempt to preempt immediately (start yellow -> switch green to that direction).
            # Emergency detection is based on vehicle type id == 'emergency' (from routes file).
            emergency_detected = {}
            for tls in TLS_IDS:
                lanes0 = PHASE_LANES.get(tls, {}).get(0, [])
                lanes2 = PHASE_LANES.get(tls, {}).get(2, [])
                vids0 = vehicles_on_lanes_ids(lanes0)
                vids2 = vehicles_on_lanes_ids(lanes2)
                # find any emergency vehicle ids
                em0 = [v for v in vids0 if _is_emergency_vehicle(v)]
                em2 = [v for v in vids2 if _is_emergency_vehicle(v)]
                if em0:
                    emergency_detected[tls] = (0, em0[0])
                elif em2:
                    emergency_detected[tls] = (2, em2[0])


            tls_status = {}
            for tls in TLS_IDS:
                st = state[tls]
                phase = st["phase"]
                elapsed = st["elapsed"]

                lanes0 = PHASE_LANES.get(tls, {}).get(0, [])
                lanes2 = PHASE_LANES.get(tls, {}).get(2, [])
                count0 = count_vehicles_on_lanes(lanes0)
                count2 = count_vehicles_on_lanes(lanes2)

                # collect vehicle ids for wait-tracking
                vids = vehicles_on_lanes_ids(lanes0 + lanes2)
                for vid in vids:
                    metrics.vehicle_seen(vid, sim_time)

                # controlled lanes and internal lanes (intersection)
                try:
                    controlled_lanes = traci.trafficlight.getControlledLanes(tls)
                except traci.exceptions.TraCIException:
                    controlled_lanes = list(set(lanes0 + lanes2))
                incoming_set = set(lanes0 + lanes2)
                internal_lanes = [l for l in controlled_lanes if l not in incoming_set]
                internal_count = len(vehicles_on_lanes_ids(internal_lanes))

                # --- Choose behavior according to mode ---
                # Emergency preemption has highest priority
                if tls in emergency_detected:
                    desired_phase, vid = emergency_detected[tls]
                    # emergency detection — inform user and act
                    if phase in (0, 2) and phase == desired_phase:
                        logging.info(f"[t={sim_time}] {tls}: emergency vehicle {vid} detected on phase {desired_phase} — green already set, extending green.")
                    else:
                        logging.info(f"[t={sim_time}] {tls}: emergency vehicle {vid} detected — preempting to serve phase {desired_phase}.")
                    # If currently showing the desired green, extend safely
                    if phase in (0, 2) and phase == desired_phase:
                        # let it continue (extend within max green)
                        if elapsed < MAX_GREEN:
                            st["elapsed"] += 1
                        else:
                            # force phase change normally after MAX_GREEN
                            next_phase = phase + 1
                            traci.trafficlight.setPhase(tls, next_phase)
                            st["phase"] = next_phase
                            st["elapsed"] = 0
                    else:
                        # initiate immediate yellow to switch to desired phase
                        if phase in (0, 2):
                            # switch to yellow (phase+1)
                            next_phase = phase + 1
                            traci.trafficlight.setPhase(tls, next_phase)
                            st["phase"] = next_phase
                            st["elapsed"] = 0
                            st["last_preempt_simtime"] = sim_time
                            metrics.mark_preempt(tls)
                            logging.info(f"[t={sim_time}] EMERGENCY PREEMPT applied on {tls}: {phase} -> yellow to serve {vid}")
                        elif phase in (1, 3):
                            # already in yellow; wait for yellow to finish (handled below)
                            pass
                    # skip normal control branches for this TLS this step
                    tls_status[tls] = {"phase": state[tls]["phase"], "count0": count0, "count2": count2}
                    continue

                if mode == "local":
                    # original aggressive controller logic (non-invasive)
                    if phase in (0, 2):
                        current_count = count0 if phase == 0 else count2
                        other_count = count2 if phase == 0 else count0

                        if elapsed < MIN_GREEN:
                            st["elapsed"] += 1
                        else:
                            cooldown_ok = (sim_time - st["last_preempt_simtime"]) >= PREEMPT_COOLDOWN
                            if current_count == 0 and other_count > 0 and internal_count == 0 and cooldown_ok:
                                next_phase = phase + 1
                                traci.trafficlight.setPhase(tls, next_phase)
                                st["phase"] = next_phase
                                st["elapsed"] = 0
                                st["last_preempt_simtime"] = sim_time
                                metrics.mark_preempt(tls)
                                logging.info(f"[t={sim_time}] PREEMPT applied on {tls}: {phase} -> yellow (no vehicles in current direction)")
                            elif other_count >= 3 and current_count <= 1 and internal_count == 0 and cooldown_ok:
                                next_phase = phase + 1
                                traci.trafficlight.setPhase(tls, next_phase)
                                st["phase"] = next_phase
                                st["elapsed"] = 0
                                st["last_preempt_simtime"] = sim_time
                                metrics.mark_preempt(tls)
                                logging.info(f"[t={sim_time}] HEURISTIC PREEMPT applied on {tls}: switching due to queue imbalance")
                            elif current_count > 0 and elapsed < MAX_GREEN:
                                st["elapsed"] += 1
                            else:
                                next_phase = phase + 1
                                traci.trafficlight.setPhase(tls, next_phase)
                                st["phase"] = next_phase
                                st["elapsed"] = 0
                    elif phase in (1, 3):
                        if elapsed < YELLOW_DUR:
                            st["elapsed"] += 1
                        else:
                            next_phase = (phase + 1) % 4
                            traci.trafficlight.setPhase(tls, next_phase)
                            st["phase"] = next_phase
                            st["elapsed"] = 0

                elif mode == "auction":
                    # Hook: you can implement auction logic here.
                    # For now, fallback to local logic (so simulation continues)
                    # TODO: compute bids, run auction, choose phase -> use traci.trafficlight.setPhase
                    # (auction-mode placeholder) - no extra terminal prints to reduce noise
                    # reuse local fallback (to keep things safe for now)
                    # (copy-paste local branch or factor into function in future)
                    if phase in (0, 2):
                        if elapsed < MIN_GREEN:
                            st["elapsed"] += 1
                        else:
                            if (count0 if phase==0 else count2) > 0 and elapsed < MAX_GREEN:
                                st["elapsed"] += 1
                            else:
                                next_phase = phase + 1
                                traci.trafficlight.setPhase(tls, next_phase)
                                st["phase"] = next_phase
                                st["elapsed"] = 0
                    elif phase in (1, 3):
                        if elapsed < YELLOW_DUR:
                            st["elapsed"] += 1
                        else:
                            next_phase = (phase + 1) % 4
                            traci.trafficlight.setPhase(tls, next_phase)
                            st["phase"] = next_phase
                            st["elapsed"] = 0

                elif mode == "negotiation":
                    # Hook: you can implement negotiation-based decision here.
                    # For now: call predict_outflow(tls), and fallback to local behavior.
                    preds = predict_outflow(tls)
                    # (negotiation-mode placeholder) - no extra terminal prints to reduce noise
                    # fallback safety behavior (same as auction fallback)
                    if phase in (0, 2):
                        if elapsed < MIN_GREEN:
                            st["elapsed"] += 1
                        else:
                            if (count0 if phase==0 else count2) > 0 and elapsed < MAX_GREEN:
                                st["elapsed"] += 1
                            else:
                                next_phase = phase + 1
                                traci.trafficlight.setPhase(tls, next_phase)
                                st["phase"] = next_phase
                                st["elapsed"] = 0
                    elif phase in (1, 3):
                        if elapsed < YELLOW_DUR:
                            st["elapsed"] += 1
                        else:
                            next_phase = (phase + 1) % 4
                            traci.trafficlight.setPhase(tls, next_phase)
                            st["phase"] = next_phase
                            st["elapsed"] = 0

                # save per-tls simple status for metrics
                tls_status[tls] = {"phase": state[tls]["phase"], "count0": count0, "count2": count2}

            # record metrics row
            metrics.record_step(sim_time, tls_status)

            # end early if no vehicles expected
            if traci.simulation.getMinExpectedNumber() <= 0:
                dbg("No vehicles expected -> finishing early.")
                break

    finally:
        # finalize metrics and close traci gracefully
        try:
            metrics.finalize()
        except Exception as e:
            dbg("Metrics finalize error:", e)
        traci.close()

#  CLI & Entrypoint 

def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--mode", choices=["local","auction","negotiation"], default="local",
                   help="Controller mode (local/auction/negotiation).")
    p.add_argument("--sumo-binary", default=None, help="Override SUMO binary.")
    p.add_argument("--sumo-config", default=None, help="Override SUMO config file.")
    p.add_argument("--metrics-file", default=None, help="Write metrics to this CSV file (overrides default).")
    p.add_argument("--no-debug", action="store_true", help="Disable debug prints.")
    return p.parse_args()

if __name__ == "__main__":
    args = parse_args()
    if args.sumo_binary:
        SUMO_BINARY = args.sumo_binary
    if args.sumo_config:
        SUMO_CONFIG = args.sumo_config
    if args.metrics_file:
        METRICS_CSV = args.metrics_file
    if args.no_debug:
        DEBUG = False
    CONTROL_MODE = args.mode
    setup_logging()
    run_controller(CONTROL_MODE)
