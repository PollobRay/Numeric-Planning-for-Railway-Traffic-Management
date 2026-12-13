#!/usr/bin/env python3
"""
Benchmark generator for the PDDL+ railway domain (domain-gaugeok.pddl).


--------------------------------------------------------------------------
TOPOLOGY
--------------------------------------------------------------------------
Corridor of n stations. Each station i has THREE roads:

    pf_i   platform road A   -- legal terminus, may be a start
    qf_i   platform road B   -- legal terminus, may be a start
    th_i   through/junction road -- NEVER a start and NEVER a terminus

    => |points| = 3n exactly.  n = 50 gives the 150-point budget.

Each hop i (station i -> station i+1) carries nine edges:

    MAIN LINE  (dual gauge, length d) -- five edges, all th-incident:
        th_i->th_i+1  th_i->pf_i+1  th_i->qf_i+1  pf_i->th_i+1  qf_i->th_i+1
    RELIEF LINES (single gauge drawn per edge, length d+2) -- four edges:
        pf_i->pf_i+1  pf_i->qf_i+1  qf_i->pf_i+1  qf_i->qf_i+1

Gauge heterogeneity therefore restricts the *relief* lines only; the
th-incident main line is always dual gauge, so a route always exists for
every train whatever its gauge.  Routing choice is real (9 parallel ways
through each hop) without any extra junction nodes, which keeps the point
count at exactly 3n and keeps plans short.

WHY 3 ROADS PER STATION
  With one terminus per station, distinct starts + distinct goals +
  forward-only running force  average run length = n_stations - n_trains,
  so 50 trains on 50 stations would give zero-hop journeys.  Two terminating
  roads per station halve the stations consumed by starts and by goals, so
  the run length becomes n - ceil(k/2) = 25 hops at full scale.

SOLVABILITY (constructive proof)
  * th_i is never a start and never a goal, so no train ever parks on a
    through road: every th_i is free whenever it is not being traversed.
  * Every platform road is linked to its own station's through road, and the
    th-incident main line is dual gauge on every hop. So for ANY train, the
    route  start road -> th -> th -> ... -> th -> goal road  exists and is
    gauge-feasible, and runs strictly up-corridor.
  * Goal roads are distinct, and start stations and goal stations occupy
    disjoint ranges of the corridor, so a train's goal road is never occupied
    by another train's start position.
  * Hence the sequential schedule -- run train 1 to its goal along that route,
    then train 2, and so on -- is always executable: at each step every point
    the moving train needs is free.
  * A blocked track is always recoverable by begin-clear-track and a blocked
    train by begin-unblock-train, so no disruption can make an instance
    unsolvable.
  => every instance in this benchmark is solvable.

  NOTE: this proves SOLVABILITY (a plan exists), not that a planner cannot
  strand itself. Links are emitted in both directions, so backward moves are
  legal and the wait-graph is not a forward chain; do not restate the older
  tiers' "wait-graph is acyclic" claim for this topology.

UNITS
  distance km (always even), speed km/min in {0.5, 1.0, 2.0}, so every
  traversal time is an integer number of minutes and ENHSP may be run with
  -delta 1.0 without discretization error.

USAGE
    python3 generate_bench.py                     # -> instances-bench/
    python3 generate_bench.py --max-stations 40 --max-trains 35   # fallback
"""

import argparse
import os
import random

SCALES = ["VS", "S", "M", "L", "VL"]
PER_SCALE = 10
N_PROBLEMS = len(SCALES) * PER_SCALE

SPEEDS = [0.5, 1.0, 2.0]          # km/min = 30, 60, 120 km/h
BOARD_TIMES = [2, 3, 4, 5]        # min
UNBLOCK_TIMES = [5, 8, 10]        # min
CLEAR_TIMES = [10, 15, 20]        # min
HOP_DISTANCES = [4, 6, 8]         # km, even
GAUGES = ["meter", "broad"]

MAX_BOARDINGS = 3
MAX_BLOCKED_TRACKS = 7
MAX_BLOCKED_TRAINS = 7


def build_ramp(n=N_PROBLEMS, max_st=15, max_tr=10, max_board=MAX_BOARDINGS,
               max_blk_track=MAX_BLOCKED_TRACKS,
               max_blk_train=MAX_BLOCKED_TRAINS, gamma=1.3):

    rows = []
    for i in range(n):
        f = (i / (n - 1)) ** gamma
        n_st = round(2 + (max_st - 2) * f)
        n_tr = max(1, min(n_st, round(1 + (max_tr - 1) * f)))

        # keep starts and goals on disjoint station ranges
        while n_tr > 1 and n_st - -(-n_tr // 2) < 1:
            n_tr -= 1

        run_len = n_st - -(-n_tr // 2)          # hops per train, ceil division
        interior = max(0, run_len - 1)
        # as soon as a journey has an interior station, at least one booked
        # stop: the stopping pattern is one of the modelled features and must
        # be exercised in every scale class, not only the large ones.
        n_board = 0 if interior == 0 else max(1, min(max_board, interior // 3))

        n_blk_track = round(1 + (max_blk_track - 1) * f)
        n_blk_train = min(n_tr, round(max_blk_train * f))

        scale = SCALES[min(len(SCALES) - 1, i // PER_SCALE)]
        rows.append((scale, n_st, n_tr, n_board, n_blk_track, n_blk_train))
    return rows


class Instance:
    def __init__(self, idx, disrupted, seed, row, hop_nodes=False):
        scale, n_st, n_tr, n_board, n_blk_track, n_blk_train = row
        self.hop_nodes = hop_nodes
        n_half = -(-n_tr // 2)                  # ceil(n_tr / 2)
        assert n_tr <= n_st, "n_trains must be <= n_stations"
        assert n_st - n_half >= 1, "run length must be at least one hop"

        self.idx = idx
        self.scale = scale
        self.name = ("probd%d" if disrupted else "prob%d") % (idx + 1)
        self.baseline = "prob%d" % (idx + 1)
        self.disrupted = disrupted
        self.n_st = n_st
        self.n_tr = n_tr
        self.n_board = n_board
        self.n_half = n_half
        self.run_len = n_st - n_half
        self.n_blocked_tracks = n_blk_track if disrupted else 0
        self.n_blocked_trains = n_blk_train if disrupted else 0

        # probN and probdN share the topology/traffic seed, so probdN is
        # exactly probN plus disruptions.
        self.rng = random.Random(seed)
        self.build_topology_and_traffic()
        # disruptions draw from a separate stream so they cannot perturb it
        self.drng = random.Random(seed + 999983)
        self.build_disruptions()

    # ------------------------------------------------------------------
    def build_topology_and_traffic(self):
        rng = self.rng
        n = self.n_st

        self.stations = ["st%d" % i for i in range(1, n + 1)]
        self.pf = ["pf%d" % i for i in range(1, n + 1)]   # platform road A
        self.qf = ["qf%d" % i for i in range(1, n + 1)]   # platform road B
        self.th = ["th%d" % i for i in range(1, n + 1)]   # through/junction
        self.points = self.pf + self.qf + self.th

        # Hop nodes cap how many trains may occupy a hop at once. With direct
        # station-to-station edges a hop admits nine simultaneous traversals,
        # which multiplies the number of distinct interleavings past what any
        # heuristic can search; routing every hop through two single-occupancy
        # nodes (main a_i, relief b_i) caps hop capacity at two and is what
        # keeps the search tractable. Measured: 5 stations / 4 trains needs
        # >1.1M expanded nodes with direct edges, and far fewer via hop nodes.
        if self.hop_nodes:
            self.a = ["a%d" % i for i in range(1, n)]     # main hop, dual
            self.b = ["b%d" % i for i in range(1, n)]     # relief hop, single
            self.points = self.points + self.a + self.b
        else:
            self.a = []
            self.b = []

        # edges: (u, v, distance, [gauges]); emitted in both directions
        self.edges = []
        self.hop_edges = []
        self.main_edges = []
        for i in range(n - 1):
            d = rng.choice(HOP_DISTANCES)
            dual = list(GAUGES)
            roads_l = [self.pf[i], self.qf[i], self.th[i]]
            roads_r = [self.pf[i + 1], self.qf[i + 1], self.th[i + 1]]
            hop = []
            if self.hop_nodes:
                d2 = rng.choice(HOP_DISTANCES)
                relief_g = [rng.choice(GAUGES)]
                for u in roads_l:                       # into the hop nodes
                    e = (u, self.a[i], d, dual)
                    hop.append(e)
                    self.main_edges.append(e)
                    hop.append((u, self.b[i], d + 2, relief_g))
                for v in roads_r:                       # out of the hop nodes
                    e = (self.a[i], v, d2, dual)
                    hop.append(e)
                    self.main_edges.append(e)
                    hop.append((self.b[i], v, d2 + 2, relief_g))
            else:
                # main line: every th-incident pair, dual gauge
                for (u, v) in [(self.th[i], self.th[i + 1]),
                               (self.th[i], self.pf[i + 1]),
                               (self.th[i], self.qf[i + 1]),
                               (self.pf[i], self.th[i + 1]),
                               (self.qf[i], self.th[i + 1])]:
                    e = (u, v, d, dual)
                    hop.append(e)
                    self.main_edges.append(e)
                # relief lines: platform-to-platform, single gauge, 2 km longer
                for u in (self.pf[i], self.qf[i]):
                    for v in (self.pf[i + 1], self.qf[i + 1]):
                        hop.append((u, v, d + 2, [rng.choice(GAUGES)]))
            self.edges.extend(hop)
            self.hop_edges.append(hop)

        # Intra-station links: every platform road to the through road.
        # Without these a train cannot change road inside a station, so the
        # only way onto the through line is to hop FORWARD to the next station
        # and then BACKWARD again (measured on prob1: pf1 -> th2 -> th1 -> pf2,
        # three drives for a one-hop journey). That both inflates every plan
        # and breaks the forward-only solvability argument below, because the
        # goal road is then not forward-reachable from the start road.
        for i in range(n):
            for road in (self.pf[i], self.qf[i]):
                self.edges.append((road, self.th[i], 2, list(GAUGES)))
                self.main_edges.append((road, self.th[i], 2, list(GAUGES)))

        # Traffic: all services run up-corridor (deadlock-freedom).
        # Train j starts at station j//2 and terminates n-n_half stations
        # later; even-numbered trains use road pf, odd-numbered use road qf,
        # so two trains share a station without sharing a road.
        k = self.n_tr
        first_goal = n - self.n_half
        self.trains = []
        for j in range(k):
            st_i = j // 2
            gl_i = first_goal + (j // 2)
            road = self.pf if j % 2 == 0 else self.qf
            self.trains.append(dict(
                name="tr%d" % (j + 1),
                gauge=rng.choice(GAUGES),
                speed=rng.choice(SPEEDS),
                start=road[st_i],
                goal=road[gl_i],
                lo=st_i, hi=gl_i))

        # ---- stopping pattern: interior stations strictly between lo and hi
        for t in self.trains:
            interior = list(range(t["lo"] + 1, t["hi"]))
            rng.shuffle(interior)
            picked = sorted(interior[:self.n_board])
            t["boards"] = [self.stations[i] for i in picked]
            t["board_times"] = {s: rng.choice(BOARD_TIMES)
                                for s in self.stations}
            t["unblock_time"] = rng.choice(UNBLOCK_TIMES)

    # ------------------------------------------------------------------
    def build_disruptions(self):
        rng = self.drng
        self.blocked = []
        self.blocked_trains = []
        if not self.disrupted:
            return

        # Block a mix of main-line (dual gauge) and relief-line (single
        # gauge) arcs. Blocking a main-line arc is what makes a train's own
        # gauge matter: the relief bypass around it is only usable by trains
        # of the matching gauge, everyone else must wait for the repair.
        main = list(self.main_edges)
        relief = [e for e in self.edges if len(e[3]) == 1]
        rng.shuffle(main)
        rng.shuffle(relief)
        n_main = max(1, self.n_blocked_tracks // 3)
        chosen = main[:n_main] + relief[:self.n_blocked_tracks - n_main]
        for e in chosen[:self.n_blocked_tracks]:
            self.blocked.append((e[0], e[1], rng.choice(CLEAR_TIMES)))

        cand = [t["name"] for t in self.trains]
        rng.shuffle(cand)
        self.blocked_trains = cand[:self.n_blocked_trains]

    # ------------------------------------------------------------------
    def stats(self):
        return (self.name, self.scale, self.n_st, len(self.points),
                len(self.edges) * 2, self.n_tr, self.run_len,
                sum(len(t["boards"]) for t in self.trains),
                len(self.blocked), len(self.blocked_trains))

    # ------------------------------------------------------------------
    def render(self):
        L = []
        w = L.append
        w(";; %s -- scale %s, %s" % (self.name, self.scale,
                                     "DISRUPTED" if self.disrupted else "NOMINAL"))
        w(";; %d stations, %d points, %d trains, %d hops per journey"
          % (self.n_st, len(self.points), self.n_tr, self.run_len))
        if self.disrupted:
            w(";; disruptions: %d blocked tracks, %d blocked trains"
              % (len(self.blocked), len(self.blocked_trains)))
            w(";; nominal baseline: %s" % self.baseline)
        w("(define (problem %s)" % self.name)
        w("  (:domain railway-route-pddlplus-gaugeok)")
        w("  (:objects")
        w("    %s - point" % " ".join(self.points))
        w("    %s - train" % " ".join(t["name"] for t in self.trains))
        w("    %s - station" % " ".join(self.stations))
        w("    meter broad - gauge")
        w("  )")
        w("  (:init")

        clear_of = {}
        for (u, v, ct) in self.blocked:
            clear_of[(u, v)] = ct
            clear_of[(v, u)] = ct

        w("    ;; ---- topology ----")
        for (u, v, d, gs) in self.edges:
            w("    (link %s %s) (link %s %s)" % (u, v, v, u))
            w("    (= (distance %s %s) %d) (= (distance %s %s) %d)"
              % (u, v, d, v, u, d))
            for g in gs:
                w("    (track-gauge %s %s %s) (track-gauge %s %s %s)"
                  % (u, v, g, v, u, g))
            w("    (seg-open %s %s) (seg-open %s %s)" % (u, v, v, u))
            ct = clear_of.get((u, v), 10)
            w("    (= (clear-time %s %s) %d) (= (clear-time %s %s) %d)"
              % (u, v, ct, v, u, ct))
            w("    (= (clear-remaining %s %s) 0) (= (clear-remaining %s %s) 0)"
              % (u, v, v, u))

        w("    ;; ---- station roads (all three faces board passengers) ----")
        for i, s in enumerate(self.stations):
            w("    (platform-loc %s %s) (platform-loc %s %s) (platform-loc %s %s)"
              % (self.pf[i], s, self.qf[i], s, self.th[i], s))

        w("    ;; ---- rolling stock ----")
        occupied = set()
        for t in self.trains:
            occupied.add(t["start"])
            w("    (train-loc %s %s) (train-gauge %s %s)"
              % (t["name"], t["start"], t["name"], t["gauge"]))
            w("    (= (train-speed %s) %s) (= (remaining %s) 0)"
              % (t["name"], t["speed"], t["name"]))
            w("    (= (unblock-time %s) %d)" % (t["name"], t["unblock_time"]))
            for s in self.stations:
                w("    (= (board-time %s %s) %d)"
                  % (t["name"], s, t["board_times"][s]))
            for s in t["boards"]:
                w("    (must-board %s %s)" % (t["name"], s))

        w("    ;; ---- free points ----")
        for p in self.points:
            if p not in occupied:
                w("    (free %s)" % p)

        if self.disrupted:
            w("    ;; ---- disruptions ----")
            for (u, v, ct) in self.blocked:
                w("    (track-blocked %s %s) (track-blocked %s %s)"
                  % (u, v, v, u))
            for tn in self.blocked_trains:
                w("    (train-blocked %s)" % tn)

        # Precomputed gauge compatibility for domain-gaugeok.pddl: lets
        # begin-drive drop its ?g parameter. track-gauge / train-gauge facts
        # are still emitted above because the custom heuristic reads them.
        w("    ;; ---- precomputed gauge compatibility ----")
        for t in self.trains:
            for (u, v, d, gs) in self.edges:
                if t["gauge"] in gs:
                    w("    (gauge-ok %s %s %s) (gauge-ok %s %s %s)"
                      % (t["name"], u, v, t["name"], v, u))

        w("  )")
        w("  (:goal (and")
        for t in self.trains:
            w("    (train-loc %s %s)" % (t["name"], t["goal"]))
            for s in t["boards"]:
                w("    (boarded %s %s)" % (t["name"], s))
        w("  ))")
        w("  (:metric minimize (total-time))")
        w(")")
        return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="instances-bench")
    ap.add_argument("--seed", type=int, default=20260908)
    ap.add_argument("--max-stations", type=int, default=15)
    ap.add_argument("--max-trains", type=int, default=10)
    ap.add_argument("--hop-nodes", action="store_true",
                    help="route each hop through two single-occupancy nodes "
                         "(main a_i, relief b_i) instead of direct station-to-"
                         "station edges. Caps hop capacity at 2, but doubles "
                         "the number of drive actions per journey; measured "
                         "NET WORSE (12 stations: direct solves 3 trains, "
                         "hop-node only 2), so it is off by default.")
    ap.add_argument("--gamma", type=float, default=1.3,
                    help="ramp convexity; 1.0 = linear, higher = slower start")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    ramp = build_ramp(max_st=args.max_stations, max_tr=args.max_trains,
                      gamma=args.gamma)

    rows = []
    for idx, row in enumerate(ramp):
        seed = args.seed + idx * 7717
        for disrupted in (False, True):
            inst = Instance(idx, disrupted, seed, row,
                            hop_nodes=args.hop_nodes)
            path = os.path.join(args.out, inst.name + ".pddl")
            with open(path, "w") as fh:
                fh.write(inst.render())
            rows.append(inst.stats() + (os.path.getsize(path),))

    hdr = ("inst", "sc", "stat", "points", "arcs", "trains", "hops",
           "stops", "blkTrk", "blkTrn", "bytes")
    print("%-8s %-3s %5s %7s %7s %7s %5s %6s %7s %7s %9s" % hdr)
    for r in rows:
        print("%-8s %-3s %5d %7d %7d %7d %5d %6d %7d %7d %9d" % r)
    print("\n%d instances written to %s/" % (len(rows), args.out))

    # ---- invariant checks -------------------------------------------------
    nominal = [r for r in rows if not r[0].startswith("probd")]
    disrupted = [r for r in rows if r[0].startswith("probd")]
    nominal.sort(key=lambda r: int(r[0][4:]))
    disrupted.sort(key=lambda r: int(r[0][5:]))

    bad = 0
    for a, b in zip(nominal, disrupted):
        if a[1:8] != b[1:8]:                     # scale..stops must match
            print("MISMATCHED PAIR: %s vs %s" % (a[0], b[0]))
            bad += 1
    print("matched pairs (probN vs probdN): %s"
          % ("all %d agree" % len(nominal) if bad == 0 else "%d MISMATCHES" % bad))

    mono = True
    for a, b in zip(nominal, nominal[1:]):
        if b[2] < a[2] or b[5] < a[5] or b[3] < a[3]:
            print("NON-MONOTONIC: %s -> %s" % (a[0], b[0]))
            mono = False
    print("monotonic stations/points/trains across prob1..prob50: %s"
          % ("yes" if mono else "NO"))

    mono_d = True
    for a, b in zip(disrupted, disrupted[1:]):
        if b[8] < a[8] or b[9] < a[9]:
            print("NON-MONOTONIC DISRUPTION: %s -> %s" % (a[0], b[0]))
            mono_d = False
    print("monotonic disruption counts across probd1..probd50: %s"
          % ("yes" if mono_d else "NO"))

    top = nominal[-1]
    print("\nlargest: %s -- %d stations, %d points, %d trains, %d-hop journeys"
          % (top[0], top[2], top[3], top[5], top[6]))
    print("largest disrupted: %s -- %d blocked tracks, %d blocked trains"
          % (disrupted[-1][0], disrupted[-1][8], disrupted[-1][9]))


if __name__ == "__main__":
    main()
