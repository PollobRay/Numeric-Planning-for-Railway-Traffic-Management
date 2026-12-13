package com.hstairs.ppmajal.heuristics.railway;

import java.util.Arrays;

/**
 * This class is deliberately free of any planner types so that it can be
 * unit-tested standalone. RailwayMakespanHeuristic is the thin ENHSP
 * binding on top of it.
 *
 * What it estimates
 * The plan metric is (:metric minimize (total-time)), i.e. MAKESPAN.
 *
 *   h(s) = max over unfinished trains t of
 *              remaining(t)                       // finish current activity
 *            + unblockTime(t)   if blocked and not already recovering
 *            + SUM over pending stops r of boardTime(t, r)
 *            + travelLB(t) / speed(t)
 *
 *   travelLB(t) = max over pending stops r of  d_g(anchor, r) + d_g(r, goal)
 *                 or d_g(anchor, goal) when no stop is pending
 *
 *   anchor(t)   = heading(t) if t is currently driving, else loc(t)
 *   d_g         = shortest path over gauge-g-compatible arcs, IGNORING
 *                 whether an arc is currently blocked
 *
 */
public final class RailwayHeuristicCore {

    public static final double INF = Double.POSITIVE_INFINITY;

    public static final int MODE_IDLE = 0;
    public static final int MODE_DRIVE = 1;
    public static final int MODE_BOARD = 2;
    public static final int MODE_UNBLOCK = 3;

    public static final int AGG_MAXSUM = 0;

    public static final int AGG_MAX = 1;

    public static final int AGG_SUM = 2;

    private RailwayHeuristicCore() { }

    // ---------------------------------------------------------------------
    // static problem description, built once when the heuristic is created
    // ---------------------------------------------------------------------
    public static final class Problem {

        public final int nPoints;
        public final int nTrains;
        public final int nStations;
        public final int nGauges;

        /** adj[gauge][from][to] = arc length, INF if no compatible arc. */
        private final double[][][] adj;

        /** sp[gauge][from][to] = shortest gauge-compatible distance. */
        public double[][][] sp;

        /** dTo[gauge][point][station], dFrom[gauge][station][point]. */
        public double[][][] dTo;
        public double[][][] dFrom;

        public double[][][] hopSp;
        public double[][][] hopTo;
        public double[][][] hopFrom;

        public final int[] trainGauge;
        public final double[] speed;
        /** goal point of each train, or -1 when the train has no location goal. */
        public final int[] goalPoint;
        public final double[] unblockTime;
        /** boardTime[train][station]. */
        public final double[][] boardTime;
        /** goalStations[train] = stations the train must serve. */
        public int[][] goalStations;
        /** stationPoints[station] = platform points of that station. */
        public int[][] stationPoints;

        public Problem(int nPoints, int nTrains, int nStations, int nGauges) {
            this.nPoints = nPoints;
            this.nTrains = nTrains;
            this.nStations = nStations;
            this.nGauges = nGauges;
            this.adj = new double[nGauges][nPoints][nPoints];
            for (double[][] m : adj) {
                for (double[] row : m) {
                    Arrays.fill(row, INF);
                }
            }
            this.trainGauge = new int[nTrains];
            this.speed = new double[nTrains];
            this.goalPoint = new int[nTrains];
            Arrays.fill(this.goalPoint, -1);
            this.unblockTime = new double[nTrains];
            this.boardTime = new double[nTrains][nStations];
            this.goalStations = new int[nTrains][0];
            this.stationPoints = new int[nStations][0];
        }

        /** Register one directed, gauge-compatible arc. */
        public void addArc(int gauge, int from, int to, double length) {
            if (length < adj[gauge][from][to]) {
                adj[gauge][from][to] = length;
            }
        }

        private double[][] allPairs(int g, boolean unitWeights) {
            double[][] d = new double[nPoints][nPoints];
            for (int i = 0; i < nPoints; i++) {
                for (int j = 0; j < nPoints; j++) {
                    double w = adj[g][i][j];
                    d[i][j] = (unitWeights && w != INF) ? 1.0 : w;
                }
                d[i][i] = 0.0;
            }
            for (int k = 0; k < nPoints; k++) {
                for (int i = 0; i < nPoints; i++) {
                    double dik = d[i][k];
                    if (dik == INF) {
                        continue;
                    }
                    for (int j = 0; j < nPoints; j++) {
                        double nv = dik + d[k][j];
                        if (nv < d[i][j]) {
                            d[i][j] = nv;
                        }
                    }
                }
            }
            return d;
        }

        /** Nearest platform point of each station, in whatever metric d is. */
        private void stationTables(double[][][] d, double[][][] to,
                                   double[][][] from, int g) {
            for (int st = 0; st < nStations; st++) {
                int[] pts = stationPoints[st];
                for (int p = 0; p < nPoints; p++) {
                    double bestTo = INF;
                    double bestFrom = INF;
                    for (int q : pts) {
                        if (d[g][p][q] < bestTo) {
                            bestTo = d[g][p][q];
                        }
                        if (d[g][q][p] < bestFrom) {
                            bestFrom = d[g][q][p];
                        }
                    }
                    to[g][p][st] = bestTo;
                    from[g][st][p] = bestFrom;
                }
            }
        }

        /** Floyd-Warshall per gauge, in kilometres and in arcs. */
        public void precompute() {
            sp = new double[nGauges][][];
            hopSp = new double[nGauges][][];
            for (int g = 0; g < nGauges; g++) {
                sp[g] = allPairs(g, false);
                hopSp[g] = allPairs(g, true);
            }

            dTo = new double[nGauges][nPoints][nStations];
            dFrom = new double[nGauges][nStations][nPoints];
            hopTo = new double[nGauges][nPoints][nStations];
            hopFrom = new double[nGauges][nStations][nPoints];
            for (int g = 0; g < nGauges; g++) {
                stationTables(sp, dTo, dFrom, g);
                stationTables(hopSp, hopTo, hopFrom, g);
            }
        }

        // -----------------------------------------------------------------
        // blocked-arc awareness
        // -----------------------------------------------------------------

        public int[] blockableFrom = new int[0];
        public int[] blockableTo = new int[0];

        /** (from*nPoints + to) -> index into blockableFrom / blockableTo. */
        private final java.util.HashMap<Integer, Integer> blockableId =
                new java.util.HashMap<>();

        /** Shortest-path tables for a sub-network with some arcs deleted. */
        public static final class Dist {
            public double[][][] sp;
            public double[][][] dTo;
            public double[][][] dFrom;
        }

        /** blocked-set mask -> tables for the network without those arcs. */
        private final java.util.HashMap<Long, Dist> freeCache =
                new java.util.HashMap<>();

        public void setBlockableArcs(int[] from, int[] to) {
            this.blockableFrom = from;
            this.blockableTo = to;
            blockableId.clear();
            for (int i = 0; i < from.length && i < 64; i++) {
                blockableId.put(from[i] * nPoints + to[i], i);
            }
        }

        public int blockableIndex(int from, int to) {
            Integer i = blockableId.get(from * nPoints + to);
            return i == null ? -1 : i;
        }

        /** Masks only address 64 arcs; beyond that the refinement is skipped. */
        public boolean hasBlockableArcs() {
            return blockableFrom.length > 0 && blockableFrom.length <= 64;
        }


        public Dist freeDist(long mask) {
            Dist d = freeCache.get(mask);
            if (d != null) {
                return d;
            }
            d = new Dist();
            d.sp = new double[nGauges][][];
            for (int g = 0; g < nGauges; g++) {
                d.sp[g] = allPairsMasked(g, mask);
            }
            d.dTo = new double[nGauges][nPoints][nStations];
            d.dFrom = new double[nGauges][nStations][nPoints];
            for (int g = 0; g < nGauges; g++) {
                stationTables(d.sp, d.dTo, d.dFrom, g);
            }
            freeCache.put(mask, d);
            return d;
        }

        private double[][] allPairsMasked(int g, long mask) {
            double[][] d = new double[nPoints][nPoints];
            for (int i = 0; i < nPoints; i++) {
                for (int j = 0; j < nPoints; j++) {
                    double w = adj[g][i][j];
                    if (w != INF) {
                        int b = blockableIndex(i, j);
                        if (b >= 0 && (mask & (1L << b)) != 0L) {
                            w = INF;
                        }
                    }
                    d[i][j] = w;
                }
                d[i][i] = 0.0;
            }
            for (int k = 0; k < nPoints; k++) {
                for (int i = 0; i < nPoints; i++) {
                    double dik = d[i][k];
                    if (dik == INF) {
                        continue;
                    }
                    for (int j = 0; j < nPoints; j++) {
                        double nv = dik + d[k][j];
                        if (nv < d[i][j]) {
                            d[i][j] = nv;
                        }
                    }
                }
            }
            return d;
        }
    }

    // ---------------------------------------------------------------------
    // per-state snapshot, filled from the planner state on every evaluation
    // ---------------------------------------------------------------------
    public static final class Snapshot {
        public final int[] loc;
        public final int[] mode;
        /** heading point when driving; station id when boarding; else -1. */
        public final int[] heading;
        public final double[] remaining;
        public final boolean[] trainBlocked;
        /** boarded[train][station]. */
        public final boolean[][] boarded;

        /** Bitmask over Problem.blockableFrom/To of arcs blocked right now. */
        public long blockedMask;

        /**
         * Lower bound, over all currently blocked arcs, on the time before
         * that arc becomes passable: clear-remaining when the repair is
         * already running, clear-time otherwise. INF when nothing is blocked.
         */
        public double minClearRemaining = INF;

        public Snapshot(int nTrains, int nStations) {
            loc = new int[nTrains];
            mode = new int[nTrains];
            heading = new int[nTrains];
            remaining = new double[nTrains];
            trainBlocked = new boolean[nTrains];
            boarded = new boolean[nTrains][nStations];
            Arrays.fill(heading, -1);
        }
    }

    // ---------------------------------------------------------------------
    // the estimate
    // ---------------------------------------------------------------------
    public static double estimate(Problem p, Snapshot s) {
        return estimate(p, s, AGG_MAXSUM);
    }

    /** @deprecated use the {@code int} aggregation-mode overload. */
    @Deprecated
    public static double estimate(Problem p, Snapshot s, boolean additive) {
        return estimate(p, s, additive ? AGG_SUM : AGG_MAXSUM);
    }

    /**
     * The estimate
     * For every train t, its own remaining work is serial - one busy
     * flag means it cannot drive while boarding - so both its remaining
     * elapsed time and its remaining action count are sums over its own
     * outstanding activities:
     *
     *   time(t)    = remaining(t)
     *              + unblockTime(t)      if immobilized and not recovering
     *              + SUM over pending stops r of boardTime(t, r)
     *              + travelLB(t) / speed(t)
     *
     *   actions(t) = [immobilized and not recovering]
     *              + |pending stops|
     *              + hopLB(t)
     *
     * These two are then aggregated differently, which is the whole
     * point. ENHSP's search metric under (:metric minimize
     * (total-time)) is not the makespan alone; measured across this
     * benchmark it is
     *
     *   metric = makespan + (number of instantaneous actions applied)
     *
     * The makespan is a MAX over concurrently running trains, but the action
     * count is a SUM of per-train work that no two trains share - every
     * begin-drive, begin-board and begin-unblock-train names exactly one
     * train. Hence
     *
     *    h(s) = MAX over t of time(t)  +  SUM over t of actions(t)
     *
     * Both halves lower-bound disjoint components of the remaining metric,
     * so h is admissible; and because it dominates MAX over t of
     * (time(t) + actions(t)) term by term, it is never weaker than the pure
     * max form. The practical difference is guidance: under pure MAX only the
     * bottleneck train's progress can lower h, so a greedy search sees a flat
     * landscape across every other train's choices and degenerates towards
     * brute force. Under this aggregation every train's every useful action
     * lowers h by at least one, while the time half still refuses to
     * double-count concurrency.
     *
     * begin-clear-track is deliberately NOT counted: it names no
     * train, so two trains crossing the same blocked arc share one clear
     * action, and charging it per train would break the sum's admissibility.
     *
     * Blocked arcs
     * A blocked arc is passable only after a repair. Any plan therefore
     * either routes the train around every blocked arc - costing at least
     * the shortest path in the unblocked sub-network, or drives over one,
     * which cannot complete before that arc's repair does. So
     *
     *   travelLB = min( d_free(anchor, goal),
     *                   max( d_all(anchor, goal), earliestClearance ) )
     *
     */
    public static double estimate(Problem p, Snapshot s, int agg) {
        double maxTime = 0.0;
        double sumTime = 0.0;
        double sumActions = 0.0;
        double maxCombined = 0.0;

        Problem.Dist free = null;
        double clearance = 0.0;
        if (s.blockedMask != 0L && p.hasBlockableArcs()) {
            free = p.freeDist(s.blockedMask);
            if (s.minClearRemaining != INF && s.minClearRemaining > 0.0) {
                clearance = s.minClearRemaining;
            }
        }

        for (int t = 0; t < p.nTrains; t++) {
            int g = p.trainGauge[t];
            int mode = s.mode[t];

            // 1. the activity in progress must run to completion
            double time = (mode == MODE_IDLE) ? 0.0 : Math.max(0.0, s.remaining[t]);
            double actions = 0.0;

            // 2. a driving train is committed to its heading point
            int anchor = (mode == MODE_DRIVE) ? s.heading[t] : s.loc[t];

            // 3. an immobilized train must still be recovered, unless the
            //    recovery is already running (then remaining[t] covers it)
            if (s.trainBlocked[t] && mode != MODE_UNBLOCK) {
                time += p.unblockTime[t];
                actions += 1.0;
            }

            // 4. outstanding dwells. A dwell in progress is excluded to avoid
            //    double counting against remaining[t].
            int inProgressStation = (mode == MODE_BOARD) ? s.heading[t] : -1;
            double travelAll = 0.0;
            double travelFree = 0.0;
            double hops = 0.0;
            boolean anyPending = false;
            boolean freeReachable = true;

            int goal = p.goalPoint[t];
            for (int st : p.goalStations[t]) {
                if (s.boarded[t][st] || st == inProgressStation) {
                    continue;
                }
                time += p.boardTime[t][st];
                actions += 1.0;

                // 5. the train must physically reach this station and then its
                //    destination; the largest such detour is a valid lower
                //    bound on any tour serving all pending stations
                if (goal >= 0) {
                    double via = p.dTo[g][anchor][st] + p.dFrom[g][st][goal];
                    if (via != INF && via > travelAll) {
                        travelAll = via;
                    }
                    double viaHops = p.hopTo[g][anchor][st]
                            + p.hopFrom[g][st][goal];
                    if (viaHops != INF && viaHops > hops) {
                        hops = viaHops;
                    }
                    if (free != null) {
                        double viaFree = free.dTo[g][anchor][st]
                                + free.dFrom[g][st][goal];
                        if (viaFree == INF) {
                            freeReachable = false;
                        } else if (viaFree > travelFree) {
                            travelFree = viaFree;
                        }
                    }
                }
                anyPending = true;
            }

            if (!anyPending && goal >= 0) {
                double direct = p.sp[g][anchor][goal];
                if (direct != INF) {
                    travelAll = direct;
                }
                double directHops = p.hopSp[g][anchor][goal];
                if (directHops != INF) {
                    hops = directHops;
                }
                if (free != null) {
                    double directFree = free.sp[g][anchor][goal];
                    if (directFree == INF) {
                        freeReachable = false;
                    } else {
                        travelFree = directFree;
                    }
                }
            }

            double timeOverBlockage = time + travelAll / p.speed[t];
            if (free != null) {
                timeOverBlockage = Math.max(timeOverBlockage, clearance);
                time = freeReachable
                        ? Math.min(time + travelFree / p.speed[t], timeOverBlockage)
                        : timeOverBlockage;
            } else {
                time = timeOverBlockage;
            }

            // 6. every remaining begin-drive traverses exactly one arc
            actions += hops;

            double combined = time + actions;
            if (combined > maxCombined) {
                maxCombined = combined;
            }
            if (time > maxTime) {
                maxTime = time;
            }
            sumTime += time;
            sumActions += actions;
        }

        switch (agg) {
            case AGG_MAX:
                return maxCombined;
            case AGG_SUM:
                return sumTime + sumActions;
            default:
                return maxTime + sumActions;
        }
    }
}
