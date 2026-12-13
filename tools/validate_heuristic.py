#!/usr/bin/env python3
"""
Reference simulator + admissibility checker for the PDDL+ railway domain.

WHY THIS EXISTS
    The custom heuristic ships as Java (RailwayMakespanHeuristic.java) for
    ENHSP. Before trusting it inside a planner, the *algorithm* is validated
    here against ground truth:

      1. a faithful re-implementation of the PDDL+ semantics of domain.pddl
         (instantaneous actions, per-object countdown fluents, processes that
         advance time, events that fire at countdown <= 0),
      2. an exhaustive construction of the reachable state space of a small
         instance,
      3. a backward Dijkstra from the goal states giving the TRUE optimal
         cost-to-go h*(s) for every reachable state s,
      4. the assertion  h(s) <= h*(s)  for every state -> admissibility,
         and  h(s) <= h(s') + c(s,s')  -> consistency, checked separately.

    Time advances to the next event (adaptive delta), exactly as ENHSP does
    when the delta divides every countdown; all durations in the generated
    instances are integers, so -delta 1.0 is exact.

USAGE
    python3 validate_heuristic.py instances/p01.pddl
    python3 validate_heuristic.py instances/p26.pddl --max-nodes 400000
"""

import argparse
import heapq
import re
import sys
from collections import defaultdict

INF = float("inf")

# ---------------------------------------------------------------------------
# parsing
# ---------------------------------------------------------------------------


class Problem:
    def __init__(self, path):
        s = open(path).read()
        self.name = re.search(r"\(problem (\S+)\)", s).group(1)
        init, goal = s.split("(:goal")
        goal = goal.split("(:metric")[0]

        pts = sorted(set(re.findall(r"\(link (\S+) (\S+)\)", init)[0]) |
                     set(x for pair in re.findall(r"\(link (\S+) (\S+)\)", init)
                         for x in pair))
        self.points = pts
        self.pid = {p: i for i, p in enumerate(pts)}
        n = len(pts)

        self.links = set()
        for u, v in re.findall(r"\(link (\S+) (\S+)\)", init):
            self.links.add((self.pid[u], self.pid[v]))

        self.dist = {}
        for u, v, d in re.findall(r"\(= \(distance (\S+) (\S+)\) (\S+)\)", init):
            self.dist[(self.pid[u], self.pid[v])] = float(d)

        self.gauges = ["meter", "broad"]
        self.gid = {g: i for i, g in enumerate(self.gauges)}
        self.arc_gauge = defaultdict(set)
        for u, v, g in re.findall(r"\(track-gauge (\S+) (\S+) (\S+)\)", init):
            self.arc_gauge[(self.pid[u], self.pid[v])].add(self.gid[g])

        self.stations = sorted(set(re.findall(r"\(platform-loc \S+ (\S+)\)",
                                              init)))
        self.sid = {s: i for i, s in enumerate(self.stations)}
        self.station_points = defaultdict(list)
        for p, st in re.findall(r"\(platform-loc (\S+) (\S+)\)", init):
            self.station_points[self.sid[st]].append(self.pid[p])

        self.trains = sorted(set(re.findall(r"\(train-loc (\S+) \S+\)", init)))
        self.tid = {t: i for i, t in enumerate(self.trains)}
        k = len(self.trains)

        self.train_gauge = [0] * k
        for t, g in re.findall(r"\(train-gauge (\S+) (\S+)\)", init):
            self.train_gauge[self.tid[t]] = self.gid[g]
        self.speed = [1.0] * k
        for t, v in re.findall(r"\(= \(train-speed (\S+)\) (\S+)\)", init):
            self.speed[self.tid[t]] = float(v)
        self.unblock_time = [0.0] * k
        for t, v in re.findall(r"\(= \(unblock-time (\S+)\) (\S+)\)", init):
            self.unblock_time[self.tid[t]] = float(v)
        self.board_time = [[0.0] * len(self.stations) for _ in range(k)]
        for t, st, v in re.findall(
                r"\(= \(board-time (\S+) (\S+)\) (\S+)\)", init):
            self.board_time[self.tid[t]][self.sid[st]] = float(v)

        self.must_board = [set() for _ in range(k)]
        for t, st in re.findall(r"\(must-board (\S+) (\S+)\)", init):
            self.must_board[self.tid[t]].add(self.sid[st])

        self.clear_time = {}
        for u, v, c in re.findall(r"\(= \(clear-time (\S+) (\S+)\) (\S+)\)",
                                  init):
            self.clear_time[(self.pid[u], self.pid[v])] = float(c)

        # ---- initial state components
        self.init_loc = [0] * k
        for t, p in re.findall(r"\(train-loc (\S+) (\S+)\)", init):
            self.init_loc[self.tid[t]] = self.pid[p]
        self.init_blocked_train = [False] * k
        for t in re.findall(r"\(train-blocked (\S+)\)", init):
            self.init_blocked_train[self.tid[t]] = True
        self.init_blocked_track = set()
        for u, v in re.findall(r"\(track-blocked (\S+) (\S+)\)", init):
            self.init_blocked_track.add((self.pid[u], self.pid[v]))

        # ---- goal
        self.goal_loc = [None] * k
        for t, p in re.findall(r"\(train-loc (\S+) (\S+)\)", goal):
            self.goal_loc[self.tid[t]] = self.pid[p]
        self.goal_board = [set() for _ in range(k)]
        for t, st in re.findall(r"\(boarded (\S+) (\S+)\)", goal):
            self.goal_board[self.tid[t]].add(self.sid[st])

        self.n_points, self.n_trains = n, k
        self._shortest_paths()

    # -- all-pairs shortest distance per gauge, ignoring blocked status -----
    def _shortest_paths(self):
        n = self.n_points
        self.sp = []
        for g in range(len(self.gauges)):
            d = [[INF] * n for _ in range(n)]
            for i in range(n):
                d[i][i] = 0.0
            for (u, v) in self.links:
                if g in self.arc_gauge[(u, v)]:
                    w = self.dist[(u, v)]
                    if w < d[u][v]:
                        d[u][v] = w
            for kk in range(n):
                dk = d[kk]
                for i in range(n):
                    dik = d[i][kk]
                    if dik == INF:
                        continue
                    di = d[i]
                    for j in range(n):
                        nv = dik + dk[j]
                        if nv < di[j]:
                            di[j] = nv
            self.sp.append(d)
        self.hop_sp = [self._all_pairs(g, unit=True, blocked=frozenset())
                       for g in range(len(self.gauges))]
        self._free_cache = {}

    def _all_pairs(self, g, unit, blocked):
        """Shortest paths for gauge g, deleting every arc in `blocked`.

        `unit=True` measures the path in ARCS instead of kilometres, which is
        the lower bound on the number of begin-drive actions still owed."""
        n = self.n_points
        d = [[INF] * n for _ in range(n)]
        for i in range(n):
            d[i][i] = 0.0
        for (u, v) in self.links:
            if g not in self.arc_gauge[(u, v)] or (u, v) in blocked:
                continue
            w = 1.0 if unit else self.dist[(u, v)]
            if w < d[u][v]:
                d[u][v] = w
        for kk in range(n):
            dk = d[kk]
            for i in range(n):
                dik = d[i][kk]
                if dik == INF:
                    continue
                di = d[i]
                for j in range(n):
                    nv = dik + dk[j]
                    if nv < di[j]:
                        di[j] = nv
        return d

    def free_sp(self, blocked):
        """Distances over the sub-network avoiding every currently blocked arc.

        Cached: blockages are only ever removed along a plan, so the search
        meets very few distinct blocked sets."""
        key = frozenset(blocked)
        if key not in self._free_cache:
            self._free_cache[key] = [
                self._all_pairs(g, unit=False, blocked=key)
                for g in range(len(self.gauges))]
        return self._free_cache[key]

    def dist_to_station(self, g, frm, st, sp=None):
        sp = sp or self.sp
        return min(sp[g][frm][p] for p in self.station_points[st])

    def dist_from_station(self, g, st, to, sp=None):
        sp = sp or self.sp
        return min(sp[g][p][to] for p in self.station_points[st])

    def hop_to_station(self, g, frm, st):
        return min(self.hop_sp[g][frm][p] for p in self.station_points[st])

    def hop_from_station(self, g, st, to):
        return min(self.hop_sp[g][p][to] for p in self.station_points[st])


# ---------------------------------------------------------------------------
# state
# ---------------------------------------------------------------------------
# mode: 0 idle, 1 drive, 2 board, 3 unblock
#
# State tuple:
#   loc          : tuple[int]      per train, last reached point
#   mode         : tuple[int]
#   heading      : tuple[int]      -1 if none ; for board, encodes station id
#   remaining    : tuple[float]
#   tblocked     : tuple[bool]
#   boarded      : tuple[frozenset]
#   occupied     : frozenset[int]  points not free
#   segclosed    : frozenset[(u,v)] closed segments (both dirs stored)
#   trkblocked   : frozenset[(u,v)]
#   clearing     : tuple[((u,v), remaining), ...] sorted


def initial_state(P):
    k = P.n_trains
    occupied = frozenset(P.init_loc)
    return (tuple(P.init_loc), (0,) * k, (-1,) * k, (0.0,) * k,
            tuple(P.init_blocked_train), tuple(frozenset() for _ in range(k)),
            occupied, frozenset(), frozenset(P.init_blocked_track), ())


def is_goal(P, s):
    loc, mode, _, _, _, boarded, _, _, _, clearing = s
    for t in range(P.n_trains):
        if mode[t] != 0:
            return False
        if P.goal_loc[t] is not None and loc[t] != P.goal_loc[t]:
            return False
        if not P.goal_board[t] <= boarded[t]:
            return False
    return True


def fire_events(P, s):
    """Apply the event closure (zero time). Events are mandatory."""
    changed = True
    while changed:
        changed = False
        loc, mode, head, rem, tbl, brd, occ, segc, trkb, clr = s
        loc = list(loc); mode = list(mode); head = list(head)
        rem = list(rem); tbl = list(tbl); brd = list(brd)
        occ = set(occ); segc = set(segc); trkb = set(trkb); clr = list(clr)

        for t in range(P.n_trains):
            if mode[t] != 0 and rem[t] <= 1e-9:
                if mode[t] == 1:                       # complete-drive
                    frm, to = loc[t], head[t]
                    loc[t] = to
                    occ.discard(frm)
                    segc.discard((frm, to)); segc.discard((to, frm))
                elif mode[t] == 2:                     # complete-board
                    brd[t] = brd[t] | {head[t]}
                elif mode[t] == 3:                     # complete-unblock
                    tbl[t] = False
                mode[t] = 0; head[t] = -1; rem[t] = 0.0
                changed = True

        newclr = []
        for (arc, r) in clr:
            if r <= 1e-9:                              # complete-clear-track
                u, v = arc
                trkb.discard((u, v)); trkb.discard((v, u))
                changed = True
            else:
                newclr.append((arc, r))

        s = (tuple(loc), tuple(mode), tuple(head), tuple(rem), tuple(tbl),
             tuple(frozenset(x) for x in brd), frozenset(occ),
             frozenset(segc), frozenset(trkb), tuple(sorted(newclr)))
    return s


# ENHSP's search metric under (:metric minimize (total-time)) is NOT the
# makespan alone: measured across this benchmark it is
#     metric = makespan + (number of instantaneous actions applied).
# ACTION_COST selects which of the two h* is computed against, so the
# heuristic can be validated against the quantity the planner really
# minimizes rather than against makespan alone.
ACTION_COST = 1.0


def successors(P, s):
    """Yield (cost, next_state). Actions cost ACTION_COST; a time advance dt."""
    loc, mode, head, rem, tbl, brd, occ, segc, trkb, clr = s

    # ---- instantaneous actions ------------------------------------------
    for t in range(P.n_trains):
        if mode[t] != 0:
            continue
        g = P.train_gauge[t]

        if tbl[t]:                                     # begin-unblock-train
            m = list(mode); h = list(head); r = list(rem)
            m[t] = 3; r[t] = P.unblock_time[t]
            yield ACTION_COST, fire_events(P, (loc, tuple(m), tuple(h), tuple(r),
                                       tbl, brd, occ, segc, trkb, clr))
            continue                                   # blocked => nothing else

        # begin-board
        for st, pts in P.station_points.items():
            if loc[t] in pts and st in P.must_board[t] and st not in brd[t]:
                m = list(mode); h = list(head); r = list(rem)
                m[t] = 2; h[t] = st; r[t] = P.board_time[t][st]
                yield ACTION_COST, fire_events(P, (loc, tuple(m), tuple(h), tuple(r),
                                           tbl, brd, occ, segc, trkb, clr))

        # begin-drive
        frm = loc[t]
        for (u, v) in P.links:
            if u != frm:
                continue
            if g not in P.arc_gauge[(u, v)]:
                continue
            if (u, v) in segc or v in occ or (u, v) in trkb:
                continue
            m = list(mode); h = list(head); r = list(rem)
            m[t] = 1; h[t] = v
            r[t] = P.dist[(u, v)] / P.speed[t]
            yield ACTION_COST, fire_events(
                P, (loc, tuple(m), tuple(h), tuple(r), tbl, brd,
                    occ | {v}, segc | {(u, v), (v, u)}, trkb, clr))

    # ---- begin-clear-track ----------------------------------------------
    active = {a for (a, _) in clr}
    for (u, v) in sorted(trkb):
        if (u, v) in active or (v, u) in active:
            continue
        ct = P.clear_time.get((u, v), 10.0)
        yield ACTION_COST, fire_events(
            P, (loc, mode, head, rem, tbl, brd, occ, segc, trkb,
                tuple(sorted(list(clr) + [((u, v), ct)]))))

    # ---- time advance (all processes run simultaneously) -----------------
    cands = [rem[t] for t in range(P.n_trains) if mode[t] != 0 and rem[t] > 0]
    cands += [r for (_, r) in clr if r > 0]
    if cands:
        dt = min(cands)
        r = list(rem)
        for t in range(P.n_trains):
            if mode[t] != 0:
                r[t] = max(0.0, r[t] - dt)
        nclr = tuple(sorted((a, max(0.0, x - dt)) for (a, x) in clr))
        yield dt, fire_events(P, (loc, mode, head, tuple(r), tbl, brd,
                                  occ, segc, trkb, nclr))


# ---------------------------------------------------------------------------
# THE HEURISTIC  (identical logic to RailwayMakespanHeuristic.java)
# ---------------------------------------------------------------------------

AGG_MAXSUM, AGG_MAX, AGG_SUM = 0, 1, 2


def heuristic(P, s, agg=AGG_MAXSUM):
    
    loc, mode, head, rem, tbl, brd, occ, segc, trkb, clr = s

    free_sp = P.free_sp(trkb) if trkb else None
    clearance = 0.0
    if trkb:
        active = dict(clr)
        waits = []
        for e in trkb:
            if e in active:
                waits.append(active[e])
            elif (e[1], e[0]) in active:
                waits.append(active[(e[1], e[0])])
            else:
                waits.append(P.clear_time.get(e, 10.0))
        clearance = min(waits) if waits else 0.0

    max_time = sum_time = sum_actions = max_combined = 0.0

    for t in range(P.n_trains):
        g = P.train_gauge[t]
        pending = set(P.goal_board[t] - brd[t])
        # a dwell already in progress is paid for by remaining[t]; counting
        # board-time for it again would over-estimate and break admissibility
        if mode[t] == 2:
            pending.discard(head[t])
        pending = sorted(pending)
        goal = P.goal_loc[t]

        # 1. the current activity must run to completion
        time = rem[t] if mode[t] != 0 else 0.0
        actions = 0.0

        # 2. anchor: if driving, the train is committed to its heading point
        anchor = head[t] if mode[t] == 1 else loc[t]

        # 3. an immobilized train must still be recovered
        if tbl[t] and mode[t] != 3:
            time += P.unblock_time[t]
            actions += 1.0

        # 4. every outstanding dwell must still be served, and one train
        #    cannot serve two stations at once -> the dwells are serial
        for st in pending:
            time += P.board_time[t][st]
            actions += 1.0

        # 5. travel: the train must reach every pending station and then its
        #    destination. max_r d(anchor,r)+d(r,goal) lower-bounds any tour.
        free_reachable = True
        if goal is None:
            travel_all = travel_free = hops = 0.0
        elif pending:
            travel_all = max(P.dist_to_station(g, anchor, st) +
                             P.dist_from_station(g, st, goal) for st in pending)
            hops = max(P.hop_to_station(g, anchor, st) +
                       P.hop_from_station(g, st, goal) for st in pending)
            if free_sp is not None:
                vals = [P.dist_to_station(g, anchor, st, free_sp) +
                        P.dist_from_station(g, st, goal, free_sp)
                        for st in pending]
                free_reachable = all(v != INF for v in vals)
                travel_free = max(vals) if free_reachable else INF
            else:
                travel_free = 0.0
        else:
            travel_all = P.sp[g][anchor][goal]
            hops = P.hop_sp[g][anchor][goal]
            if free_sp is not None:
                travel_free = free_sp[g][anchor][goal]
                free_reachable = travel_free != INF
            else:
                travel_free = 0.0

        if travel_all == INF:
            travel_all = 0.0                  # unreachable: stay admissible
        if hops == INF:
            hops = 0.0

        # 6. a blocked arc is passable only after its repair, so any plan
        #    either detours around every blockage (>= the unblocked shortest
        #    path) or crosses one, which cannot finish before that repair does
        # The clearance bound constrains the train's WHOLE remaining time, not
        # its travel component: a repair runs concurrently with whatever else
        # the train is doing, so it combines with max() against the complete
        # per-train total. Adding it on top of an in-progress dwell instead
        # over-estimates (27 admissibility violations on probd5).
        time_over_blockage = time + travel_all / P.speed[t]
        if free_sp is not None:
            time_over_blockage = max(time_over_blockage, clearance)
            time = (min(time + travel_free / P.speed[t], time_over_blockage)
                    if free_reachable else time_over_blockage)
        else:
            time = time_over_blockage

        # 7. every remaining begin-drive traverses exactly one arc
        actions += hops

        max_combined = max(max_combined, time + actions)
        max_time = max(max_time, time)
        sum_time += time
        sum_actions += actions

    if agg == AGG_MAX:
        return max_combined
    if agg == AGG_SUM:
        return sum_time + sum_actions
    return max_time + sum_actions


# ---------------------------------------------------------------------------
# exhaustive validation
# ---------------------------------------------------------------------------

def explore(P, max_nodes):
    s0 = fire_events(P, initial_state(P))
    seen = {s0: 0}
    order = [s0]
    edges = defaultdict(list)
    stack = [s0]
    while stack:
        s = stack.pop()
        if len(seen) > max_nodes:
            return None, None, None
        for c, ns in successors(P, s):
            edges[s].append((c, ns))
            if ns not in seen:
                seen[ns] = len(order)
                order.append(ns)
                stack.append(ns)
    return order, edges, s0


def backward_dijkstra(P, order, edges):
    rev = defaultdict(list)
    for s, outs in edges.items():
        for c, ns in outs:
            rev[ns].append((c, s))
    hstar = {s: INF for s in order}
    pq = []
    for s in order:
        if is_goal(P, s):
            hstar[s] = 0.0
            heapq.heappush(pq, (0.0, id(s), s))
    while pq:
        d, _, s = heapq.heappop(pq)
        if d > hstar[s] + 1e-9:
            continue
        for c, ps in rev[s]:
            nd = d + c
            if nd < hstar[ps] - 1e-9:
                hstar[ps] = nd
                heapq.heappush(pq, (nd, id(ps), ps))
    return hstar


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("problem")
    ap.add_argument("--max-nodes", type=int, default=200000)
    ap.add_argument("--agg", choices=["maxsum", "max", "sum"], default="maxsum",
                    help="aggregation across trains (maxsum = h_rail)")
    ap.add_argument("--metric", choices=["enhsp", "makespan"], default="enhsp",
                    help="what h* is measured in: ENHSP's search metric "
                         "(makespan + action count) or makespan alone")
    args = ap.parse_args()

    global ACTION_COST
    ACTION_COST = 1.0 if args.metric == "enhsp" else 0.0
    agg = {"maxsum": AGG_MAXSUM, "max": AGG_MAX, "sum": AGG_SUM}[args.agg]

    P = Problem(args.problem)
    print("problem %s : %d points, %d trains, %d stations"
          % (P.name, P.n_points, P.n_trains, len(P.stations)))

    order, edges, s0 = explore(P, args.max_nodes)
    if order is None:
        print("state space above --max-nodes; use a smaller instance")
        sys.exit(2)
    print("reachable states : %d" % len(order))

    hstar = backward_dijkstra(P, order, edges)
    reach = [s for s in order if hstar[s] < INF]
    print("states that can still reach the goal : %d" % len(reach))
    print("aggregation = %s   h* measured in = %s"
          % (args.agg, "ENHSP metric (makespan + actions)"
             if args.metric == "enhsp" else "makespan"))
    print("OPTIMAL cost-to-go from the initial state : %.3f" % hstar[s0])

    worst_ratio, worst = 1.0, None
    viol = 0
    for s in reach:
        h = heuristic(P, s, agg)
        if h > hstar[s] + 1e-6:
            viol += 1
            if worst is None:
                worst = (h, hstar[s])
        if hstar[s] > 1e-9:
            worst_ratio = min(worst_ratio, h / hstar[s]) if False else worst_ratio

    inconsistent = 0
    for s in reach:
        hs = heuristic(P, s, agg)
        for c, ns in edges[s]:
            if hstar[ns] == INF:
                continue
            if hs > c + heuristic(P, ns, agg) + 1e-6:
                inconsistent += 1

    tot = sum(heuristic(P, s, agg) for s in reach)
    totstar = sum(hstar[s] for s in reach)
    print("ADMISSIBILITY  : %d violations of h(s) <= h*(s) out of %d states"
          % (viol, len(reach)))
    print("CONSISTENCY    : %d violations of h(s) <= c + h(s') out of %d edges"
          % (inconsistent, sum(len(edges[s]) for s in reach)))
    print("informativeness: mean h / mean h* = %.3f"
          % (tot / totstar if totstar else 0.0))
    print("h(initial) = %.3f   h*(initial) = %.3f"
          % (heuristic(P, s0, agg), hstar[s0]))
    sys.exit(0 if viol == 0 else 1)


if __name__ == "__main__":
    main()
