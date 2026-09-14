# elevator-fsm-simulation
# Elevator FSM Simulation

An event-driven simulation of a multi-elevator dispatch system, modeling each elevator
as a finite state machine (`IDLE`, `MOVING_UP`, `MOVING_DOWN`, `DOOR_OPEN`) and comparing
two dispatcher policies — **naive** and **nearest** — on passenger waiting time.

## How it works

- **Request generation**: passenger requests arrive as a Poisson process across the
  simulation window, each tagged with a random origin floor.
- **Elevator model** (`ElevatorFSM`): each elevator tracks its current floor, state, a
  FIFO queue of assigned stops, and a timeline of estimated arrival times used for
  dispatch decisions.
- **Event loop**: a min-heap of `(time, event_type, data)` events drives the simulation.
  Two event types are processed — `request` (a new passenger appears and is assigned to
  an elevator) and `arrival` (an elevator reaches an assigned floor and "serves" any
  matching pending requests).
- **Dispatcher policies**:
  - `naive` — sends an idle elevator if one exists, otherwise picks a random elevator.
  - `nearest` — estimates each elevator's arrival time at the requested floor (based on
    its current timeline) and assigns the request to whichever elevator gets there
    soonest.
- **Wait time** for each request is `served_time - request_time`. Requests still pending
  at the end of the simulation window are counted against the full window as a
  conservative penalty.

## Running the simulation

```bash
python elevator_fsm_sim.py --floors 20 --elevators 3 --minutes 60 --rate 10 --policy both --seed 42
```

Arguments:

| Flag | Default | Meaning |
|---|---|---|
| `--floors, -F` | 20 | Number of floors in the building |
| `--elevators, -E` | 3 | Number of elevators |
| `--minutes, -T` | 60 | Simulation duration (minutes) |
| `--rate, -R` | 10 | Average requests per minute, building-wide |
| `--policy, -P` | both | `naive`, `nearest`, or `both` |
| `--seed` | 42 | Random seed for reproducibility |

Each run prints a console summary, saves per-policy wait times to `waits_<policy>.csv`,
and pops up a matplotlib histogram comparing the wait-time distributions.

## Output files

- `waits_naive.csv` — one `wait_naive` column, one row per served request under the naive policy.
- `waits_nearest.csv` — one `wait_nearest` column, one row per served request under the nearest policy.

> These two CSVs are regenerated here from the wait-time values you had already produced
> (the originals were deleted locally); running the script again with the same seed and
> parameters will reproduce them from scratch.

## Results (this run, seed=42)

| Policy | Requests served | Avg wait (s) | Median wait (s) | P95 wait (s) | Max wait (s) |
|---|---|---|---|---|---|
| naive | 628 | 337.3 | 265.9 | 920.2 | 1350.0 |
| nearest | 601 | 272.1 | 127.0 | 1002.2 | 1914.5 |

**Takeaways:**

- `nearest` cuts the **average wait by ~19%** and the **median wait by ~52%** compared to
  `naive` — most requests are served noticeably faster.
- However, `nearest` has a **higher tail**: its P95 and max wait times are *worse* than
  naive's (max ~1915s vs ~1350s). This is a classic dispatch trade-off — greedily sending
  the closest elevator to every new request improves the typical case but can strand a
  request behind a growing queue on a heavily-used elevator, or a starved elevator can end
  up serving fewer total requests (601 vs 628 here) while others idle. Fairness/starvation
  bounds would need to be added on top of `nearest` for consistent tail performance.

## Requirements

```
numpy
pandas
matplotlib
```

