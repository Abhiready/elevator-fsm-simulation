"""
elevator_fsm_sim.py

Simple event-driven simulation of a multi-elevator system using Finite State Machines
matching your hand-drawn transition diagram:
States: IDLE, MOVING_UP, MOVING_DOWN, DOOR_OPEN
Dispatcher policies: naive, nearest

Outputs:
 - Console summary (avg, median, p95, max wait)
 - Histogram window (matplotlib)
 - CSVs: waits_naive.csv and/or waits_nearest.csv (depending on run)

"""
import random
import math
import heapq
import argparse
from collections import deque
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# ------------------- Simulation Parameters (defaults) -------------------
DEFAULT_FLOORS = 20
DEFAULT_ELEVATORS = 3
DEFAULT_MINUTES = 60     # simulation time in minutes
DEFAULT_RATE = 10        # average requests per minute building-wide
SPEED_SEC_PER_FLOOR = 3.0  # seconds per floor travel
DOOR_TIME = 5.0            # seconds doors remain open (boarding/unboarding)
# ----------------------------------------------------------------------

def travel_time(f1, f2):
    return abs(f1 - f2) * SPEED_SEC_PER_FLOOR

class ElevatorFSM:
    """
    Elevator model:
      - States: IDLE, MOVING_UP, MOVING_DOWN, DOOR_OPEN
      - Has a simple FIFO 'assigned stops' queue and a timeline used by dispatcher to estimate arrival times.
    """
    def __init__(self, eid, initial_floor=1):
        self.eid = eid
        self.floor = initial_floor
        self.state = "IDLE"
        self.queue = deque()     # floors assigned to this elevator (FIFO)
        self.timeline = []       # list of (arrival_time, floor) representing scheduled stops

    def add_stop(self, floor, assign_time):
        """
        Appends a stop to elevator timeline + internal queue.
        Timeline used for dispatch arrival estimates.
        """
        if not self.timeline:
            last_time = max(assign_time, 0.0)
            last_floor = self.floor
        else:
            last_time, last_floor = self.timeline[-1]
        arrival = last_time + travel_time(last_floor, floor) + DOOR_TIME
        self.timeline.append((arrival, floor))
        self.queue.append(floor)

    def estimate_arrival(self, floor, current_time):
        """
        Estimate the absolute time this elevator would reach 'floor' if assigned now.
        """
        if not self.timeline:
            last_time = max(current_time, 0.0)
            last_floor = self.floor
        else:
            last_time, last_floor = self.timeline[-1]
        return last_time + travel_time(last_floor, floor) + DOOR_TIME

# Poisson process request generator
def generate_requests(sim_seconds, lam_per_sec):
    t = 0.0
    reqs = []
    rid = 0
    while t < sim_seconds:
        u = random.random()
        if u == 0:
            u = 1e-9
        inter = -math.log(u) / lam_per_sec
        t += inter
        if t >= sim_seconds:
            break
        floor = random.randint(1, NUM_FLOORS)
        reqs.append((t, floor, rid))
        rid += 1
    return reqs

def run_event_simulation(policy="nearest", verbose=False):
    """
    Event-driven simulation:
      - Events: 'request' (at request time), 'arrival' (elevator arrives at a floor; doors open)
      - Pending requests tracked to compute waiting times (served_time - request_time).
    Returns: (waits_array, summary_dict)
    """
    # Setup elevators and generated requests
    elevators = [ElevatorFSM(i, initial_floor=1) for i in range(NUM_ELEVATORS)]
    requests = generate_requests(SIM_SECONDS, REQUEST_LAMBDA)

    # pending: rid -> [req_time, floor, assigned_eid (or None), served_time (or None)]
    pending = {rid: [t, f, None, None] for (t,f,rid) in requests}

    # event queue (min-heap): (time, type, data)
    events = []
    for (t,f,rid) in requests:
        heapq.heappush(events, (t, 'request', rid))

    # Process events
    while events:
        current_time, etype, data = heapq.heappop(events)
        # safety break (in case of bad scheduling)
        if current_time > SIM_SECONDS + 600:
            break

        if etype == 'request':
            rid = data
            t_req, floor, _, _ = pending[rid]

            # choose elevator based on policy
            if policy == "naive":
                idle_elevs = [ev for ev in elevators if not ev.timeline]
                if idle_elevs:
                    chosen = idle_elevs[0]
                else:
                    chosen = random.choice(elevators)
            elif policy == "nearest":
                best = None
                best_arrival = float('inf')
                for ev in elevators:
                    est = ev.estimate_arrival(floor, current_time)
                    if est < best_arrival:
                        best_arrival = est
                        best = ev
                chosen = best
            else:
                raise ValueError("Unknown policy: " + str(policy))

            # assign request to chosen elevator
            pending[rid][2] = chosen.eid
            chosen.add_stop(floor, current_time)
            # schedule arrival event (when elevator reaches floor; we use arrival - DOOR_TIME to represent travel finish)
            arrival_time = chosen.timeline[-1][0] - DOOR_TIME
            heapq.heappush(events, (arrival_time, 'arrival', (chosen.eid, floor)))

        elif etype == 'arrival':
            eid, floor = data
            # mark pending requests that match this elevator+floor as served (first-come matching)
            for rid, info in pending.items():
                t_req, f, assigned_eid, served_time = info
                # Conditions: not yet served, assigned to this elevator, same floor, request_time <= current_time (should hold)
                if served_time is None and assigned_eid == eid and f == floor and t_req <= current_time + 1e-6:
                    pending[rid][3] = current_time  # served at door opening time

    # compute waiting times (served_time - request_time)
    waits = []
    for rid, info in pending.items():
        t_req, f, assigned_eid, served_time = info
        if served_time is None:
            # not served during simulation window: treat as simulation end (conservative)
            served_time = SIM_SECONDS + 0.0
        waits.append(served_time - t_req)

    waits = np.array(waits)
    summary = {
        "policy": policy,
        "num_requests": len(waits),
        "avg_wait": float(np.mean(waits)),
        "median_wait": float(np.median(waits)),
        "p95_wait": float(np.percentile(waits, 95)),
        "max_wait": float(np.max(waits))
    }
    if verbose:
        print("Policy:", policy, "requests:", summary["num_requests"],
              "avg:", round(summary["avg_wait"],2),
              "median:", round(summary["median_wait"],2),
              "p95:", round(summary["p95_wait"],2),
              "max:", round(summary["max_wait"],2))
    return waits, summary

# ---------------------- Main entrypoint ----------------------
if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Elevator FSM simulation (event-driven).")
    parser.add_argument("--floors", "-F", type=int, default=DEFAULT_FLOORS, help="Number of floors")
    parser.add_argument("--elevators", "-E", type=int, default=DEFAULT_ELEVATORS, help="Number of elevators")
    parser.add_argument("--minutes", "-T", type=int, default=DEFAULT_MINUTES, help="Simulation duration (minutes)")
    parser.add_argument("--rate", "-R", type=float, default=DEFAULT_RATE, help="Avg requests per minute (building-wide)")
    parser.add_argument("--policy", "-P", type=str, default="both", choices=["naive","nearest","both"],
                        help="Dispatcher policy to run: naive, nearest or both")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    args = parser.parse_args()

    random.seed(args.seed)
    np.random.seed(args.seed)

    # set globals from args
    NUM_FLOORS = args.floors
    NUM_ELEVATORS = args.elevators
    SIM_SECONDS = args.minutes * 60
    REQUEST_RATE_PER_MIN = args.rate
    REQUEST_LAMBDA = REQUEST_RATE_PER_MIN / 60.0

    policies = [args.policy] if args.policy in ("naive","nearest") else ["naive","nearest"]

    summaries = []
    waits_store = {}

    for p in policies:
        waits, summary = run_event_simulation(policy=p, verbose=True)
        summaries.append(summary)
        waits_store[p] = waits
        # save CSV for each policy
        out_csv = f"waits_{p}.csv"
        pd.DataFrame({f"wait_{p}": waits}).to_csv(out_csv, index=False)
        print(f"Saved {out_csv}")

    # show table
    summary_df = pd.DataFrame(summaries)
    print("\nSummary:")
    print(summary_df.to_string(index=False))

    # plot histogram overlay if both policies run
    if len(policies) == 2:
        plt.figure(figsize=(9,5))
        bins = 60
        plt.hist(waits_store["naive"], bins=bins, alpha=0.6, label="naive")
        plt.hist(waits_store["nearest"], bins=bins, alpha=0.6, label="nearest")
        plt.xlabel("Waiting time (s)")
        plt.ylabel("Count")
        plt.title(f"Waiting time distribution: naive vs nearest ({NUM_FLOORS} floors, {NUM_ELEVATORS} elevators)")
        plt.legend()
        plt.tight_layout()
        plt.show()
    else:
        p = policies[0]
        plt.figure(figsize=(8,4))
        plt.hist(waits_store[p], bins=50, alpha=0.8)
        plt.xlabel("Waiting time (s)")
        plt.ylabel("Count")
        plt.title(f"Waiting time distribution: {p} policy")
        plt.tight_layout()
        plt.show()
