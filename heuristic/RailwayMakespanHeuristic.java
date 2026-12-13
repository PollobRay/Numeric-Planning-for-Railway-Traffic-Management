package com.hstairs.ppmajal.heuristics.railway;

import com.hstairs.ppmajal.PDDLProblem.PDDLProblem;
import com.hstairs.ppmajal.conditions.BoolPredicate;
import com.hstairs.ppmajal.conditions.PDDLObject;
import com.hstairs.ppmajal.expressions.NumFluent;
import com.hstairs.ppmajal.problem.State;
import com.hstairs.ppmajal.search.SearchHeuristic;
import com.hstairs.ppmajal.transition.TransitionGround;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

public class RailwayMakespanHeuristic implements SearchHeuristic {

    private static final String P_TRAIN_LOC = "train-loc";
    private static final String P_LINK = "link";
    private static final String P_TRACK_GAUGE = "track-gauge";
    private static final String P_TRAIN_GAUGE = "train-gauge";
    private static final String P_PLATFORM_LOC = "platform-loc";
    private static final String P_MUST_BOARD = "must-board";
    private static final String P_BOARDED = "boarded";
    private static final String P_BUSY = "busy";
    private static final String P_MODE_DRIVE = "mode-drive";
    private static final String P_MODE_BOARD = "mode-board";
    private static final String P_MODE_UNBLOCK = "mode-unblock";
    private static final String P_HEADING = "heading";
    private static final String P_BOARDING_AT = "boarding-at";
    private static final String P_TRAIN_BLOCKED = "train-blocked";
    private static final String P_TRACK_BLOCKED = "track-blocked";
    private static final String P_CLEARING = "clearing";

    private static final String F_DISTANCE = "distance";
    private static final String F_TRAIN_SPEED = "train-speed";
    private static final String F_BOARD_TIME = "board-time";
    private static final String F_UNBLOCK_TIME = "unblock-time";
    private static final String F_REMAINING = "remaining";
    private static final String F_CLEAR_REMAINING = "clear-remaining";
    private static final String F_CLEAR_TIME = "clear-time";

    private final PDDLProblem problem;
    private final RailwayHeuristicCore.Problem model;
    
    private final int agg;

    private PDDLObject[] blockedArcFrom = new PDDLObject[0];
    private PDDLObject[] blockedArcTo = new PDDLObject[0];
    
    private double[] blockedArcClearTime = new double[0];

    private final List<PDDLObject> points = new ArrayList<>();
    private final List<PDDLObject> trains = new ArrayList<>();
    private final List<PDDLObject> stations = new ArrayList<>();
    private final List<PDDLObject> gauges = new ArrayList<>();
    private final Map<String, Integer> pointId = new HashMap<>();
    private final Map<String, Integer> trainId = new HashMap<>();
    private final Map<String, Integer> stationId = new HashMap<>();
    private final Map<String, Integer> gaugeId = new HashMap<>();

    private Collection<TransitionGround> allTransitions;

    private final Map<String, Double> staticNumValues = new HashMap<>();
    private final Set<String> staticTrueFacts = new HashSet<>();

    public RailwayMakespanHeuristic(PDDLProblem problem) {
        this(problem, RailwayHeuristicCore.AGG_MAXSUM);
    }

    public RailwayMakespanHeuristic(PDDLProblem problem, boolean additive) {
        this(problem, additive ? RailwayHeuristicCore.AGG_SUM
                               : RailwayHeuristicCore.AGG_MAXSUM);
    }

    public RailwayMakespanHeuristic(PDDLProblem problem, int agg) {
        this.agg = agg;
        this.problem = problem;
        indexObjects();
        indexStaticFacts();
        this.model = buildModel();
        indexBlockableArcs();
    }

 
    private void indexBlockableArcs() {
        List<PDDLObject> from = new ArrayList<>();
        List<PDDLObject> to = new ArrayList<>();
        List<Double> clear = new ArrayList<>();
        String prefix = P_TRACK_BLOCKED + "|";
        for (String fact : staticTrueFacts) {
            if (!fact.startsWith(prefix)) {
                continue;
            }
            String[] parts = fact.split("\\|");
            if (parts.length != 3) {
                continue;
            }
            Integer u = pointId.get(parts[1]);
            Integer v = pointId.get(parts[2]);
            if (u == null || v == null || from.size() >= 64) {
                continue;
            }
            from.add(points.get(u));
            to.add(points.get(v));
            Double ct = staticNumValues.get(key(F_CLEAR_TIME, points.get(u),
                                                points.get(v)));
            clear.add(ct == null ? 0.0 : ct);
        }
        int n = from.size();
        blockedArcFrom = from.toArray(new PDDLObject[0]);
        blockedArcTo = to.toArray(new PDDLObject[0]);
        blockedArcClearTime = new double[n];
        int[] fi = new int[n];
        int[] ti = new int[n];
        for (int i = 0; i < n; i++) {
            blockedArcClearTime[i] = clear.get(i);
            fi[i] = pointId.get(blockedArcFrom[i].getName());
            ti[i] = pointId.get(blockedArcTo[i].getName());
        }
        model.setBlockableArcs(fi, ti);
    }

    // =====================================================================
    // SearchHeuristic
    // =====================================================================

    @Override
    public float computeEstimate(State s) {
        RailwayHeuristicCore.Snapshot snap =
                new RailwayHeuristicCore.Snapshot(model.nTrains, model.nStations);

        for (int t = 0; t < model.nTrains; t++) {
            PDDLObject tn = trains.get(t);

            for (int p = 0; p < model.nPoints; p++) {
                if (holds(s, P_TRAIN_LOC, tn, points.get(p))) {
                    snap.loc[t] = p;
                    break;
                }
            }

            snap.trainBlocked[t] = holds(s, P_TRAIN_BLOCKED, tn);
            snap.remaining[t] = value(s, F_REMAINING, tn);

            if (holds(s, P_BUSY, tn)) {
                if (holds(s, P_MODE_DRIVE, tn)) {
                    snap.mode[t] = RailwayHeuristicCore.MODE_DRIVE;
                    for (int p = 0; p < model.nPoints; p++) {
                        if (holds(s, P_HEADING, tn, points.get(p))) {
                            snap.heading[t] = p;
                            break;
                        }
                    }
                    if (snap.heading[t] < 0) {          // defensive fallback
                        snap.mode[t] = RailwayHeuristicCore.MODE_IDLE;
                    }
                } else if (holds(s, P_MODE_BOARD, tn)) {
                    snap.mode[t] = RailwayHeuristicCore.MODE_BOARD;
                    for (int st = 0; st < model.nStations; st++) {
                        if (holds(s, P_BOARDING_AT, tn, stations.get(st))) {
                            snap.heading[t] = st;
                            break;
                        }
                    }
                } else if (holds(s, P_MODE_UNBLOCK, tn)) {
                    snap.mode[t] = RailwayHeuristicCore.MODE_UNBLOCK;
                }
            }

            for (int st = 0; st < model.nStations; st++) {
                snap.boarded[t][st] = holds(s, P_BOARDED, tn, stations.get(st));
            }
        }

        // blocking situation: only the initially blocked arcs can be blocked
        long mask = 0L;
        double minClear = RailwayHeuristicCore.INF;
        for (int i = 0; i < blockedArcFrom.length; i++) {
            if (!holds(s, P_TRACK_BLOCKED, blockedArcFrom[i], blockedArcTo[i])) {
                continue;
            }
            mask |= 1L << i;
            // a repair already under way is nearer to done than a fresh one
            double left = holds(s, P_CLEARING, blockedArcFrom[i], blockedArcTo[i])
                    ? value(s, F_CLEAR_REMAINING, blockedArcFrom[i], blockedArcTo[i])
                    : blockedArcClearTime[i];
            if (left < minClear) {
                minClear = left;
            }
        }
        snap.blockedMask = mask;
        snap.minClearRemaining = minClear;

        return (float) RailwayHeuristicCore.estimate(model, snap, agg);
    }

    @Override
    public Collection<TransitionGround> getAllTransitions() {
        if (allTransitions == null) {
            allTransitions = new LinkedHashSet<>(problem.getTransitions());
        }
        return allTransitions;
    }


    @Override
    public Object[] getTransitions(boolean helpful) {
        return getAllTransitions().toArray();
    }

    // =====================================================================
    // model construction (once, from the grounded problem)
    // =====================================================================

    private void indexObjects() {
        for (PDDLObject o : objectsOfType("point")) {
            pointId.put(o.getName(), points.size());
            points.add(o);
        }
        for (PDDLObject o : objectsOfType("train")) {
            trainId.put(o.getName(), trains.size());
            trains.add(o);
        }
        for (PDDLObject o : objectsOfType("station")) {
            stationId.put(o.getName(), stations.size());
            stations.add(o);
        }
        for (PDDLObject o : objectsOfType("gauge")) {
            gaugeId.put(o.getName(), gauges.size());
            gauges.add(o);
        }
    }

    private static String key(String name, List<?> terms) {
        StringBuilder k = new StringBuilder(name);
        for (Object term : terms) {
            k.append('|').append(((PDDLObject) term).getName());
        }
        return k.toString();
    }

    private static String key(String name, PDDLObject... args) {
        StringBuilder k = new StringBuilder(name);
        for (PDDLObject a : args) {
            k.append('|').append(a.getName());
        }
        return k.toString();
    }

    private void indexStaticFacts() {
        for (Map.Entry<com.hstairs.ppmajal.expressions.NumFluent, com.hstairs.ppmajal.expressions.PDDLNumber> e
                : problem.getInitNumFluentsValues().entrySet()) {
            staticNumValues.put(key(e.getKey().getName(), e.getKey().getTerms()),
                    e.getValue().getNumber().doubleValue());
        }
        for (Map.Entry<BoolPredicate, Boolean> e : problem.getInitBoolFluentsValues().entrySet()) {
            if (Boolean.TRUE.equals(e.getValue())) {
                staticTrueFacts.add(key(e.getKey().getName(), e.getKey().getTerms()));
            }
        }
    }

    /** Value of a read-only numeric fact (never an effect target). */
    private double staticValue(String name, PDDLObject... args) {
        String k = key(name, args);
        Double v = staticNumValues.get(k);
        if (v == null) {
            throw new IllegalStateException("no static value found for " + k
                    + " -- was this fact actually present in the problem's :init?");
        }
        return v;
    }

    /** Truth of a read-only predicate (never an effect target). */
    private boolean staticHolds(String name, PDDLObject... args) {
        return staticTrueFacts.contains(key(name, args));
    }

    private RailwayHeuristicCore.Problem buildModel() {
        RailwayHeuristicCore.Problem m = new RailwayHeuristicCore.Problem(
                points.size(), trains.size(), stations.size(), gauges.size());

        //  station platform points
        List<List<Integer>> stPts = new ArrayList<>();
        for (int i = 0; i < stations.size(); i++) {
            stPts.add(new ArrayList<>());
        }
        for (int p = 0; p < points.size(); p++) {
            for (int st = 0; st < stations.size(); st++) {
                if (staticHolds(P_PLATFORM_LOC, points.get(p), stations.get(st))) {
                    stPts.get(st).add(p);
                }
            }
        }
        for (int st = 0; st < stations.size(); st++) {
            m.stationPoints[st] = toIntArray(stPts.get(st));
        }

        // arcs, per gauge. Blocked status is deliberately ignored: a
        //      blocked track can always be recovered, so it stays passable.
        for (int u = 0; u < points.size(); u++) {
            for (int v = 0; v < points.size(); v++) {
                if (u == v || !staticHolds(P_LINK, points.get(u), points.get(v))) {
                    continue;
                }
                double d = staticValue(F_DISTANCE, points.get(u), points.get(v));
                for (int g = 0; g < gauges.size(); g++) {
                    if (staticHolds(P_TRACK_GAUGE, points.get(u), points.get(v),
                                    gauges.get(g))) {
                        m.addArc(g, u, v, d);
                    }
                }
            }
        }

        // trains
        for (int t = 0; t < trains.size(); t++) {
            PDDLObject tn = trains.get(t);
            for (int g = 0; g < gauges.size(); g++) {
                if (staticHolds(P_TRAIN_GAUGE, tn, gauges.get(g))) {
                    m.trainGauge[t] = g;
                    break;
                }
            }
            m.speed[t] = staticValue(F_TRAIN_SPEED, tn);
            m.unblockTime[t] = staticValue(F_UNBLOCK_TIME, tn);
            for (int st = 0; st < stations.size(); st++) {
                m.boardTime[t][st] = staticValue(F_BOARD_TIME, tn, stations.get(st));
            }
        }

        // goals
        m.goalStations = new int[trains.size()][];
        List<List<Integer>> goalSt = new ArrayList<>();
        for (int t = 0; t < trains.size(); t++) {
            goalSt.add(new ArrayList<>());
        }
        for (String[] g : goalAtoms()) {
            if (P_TRAIN_LOC.equals(g[0])) {
                Integer t = trainId.get(g[1]);
                Integer p = pointId.get(g[2]);
                if (t != null && p != null) {
                    m.goalPoint[t] = p;
                }
            } else if (P_BOARDED.equals(g[0])) {
                Integer t = trainId.get(g[1]);
                Integer st = stationId.get(g[2]);
                if (t != null && st != null) {
                    goalSt.get(t).add(st);
                }
            }
        }
        for (int t = 0; t < trains.size(); t++) {
            // a must-board station without an explicit (boarded ...) goal is
            // still work the train owes, so fold those in too
            for (int st = 0; st < stations.size(); st++) {
                if (staticHolds(P_MUST_BOARD, trains.get(t), stations.get(st))
                        && !goalSt.get(t).contains(st)) {
                    goalSt.get(t).add(st);
                }
            }
            m.goalStations[t] = toIntArray(goalSt.get(t));
        }

        m.precompute();
        return m;
    }

    private static int[] toIntArray(List<Integer> l) {
        int[] a = new int[l.size()];
        for (int i = 0; i < a.length; i++) {
            a[i] = l.get(i);
        }
        return a;
    }

    // =====================================================================
    // ===================        ADAPTER REGION        ====================
    // The methods below are the ONLY planner-coupled code, verified by
    // javap-decompiling the enhsp-20 JPddl_.jar and by instrumented runs
    // (no source is shipped for that jar). Re-verify against the branch you
    // compile against.
    // =====================================================================

    private boolean holds(State s, String name, PDDLObject... args) {
        return BoolPredicate.getPredicate(name, Arrays.asList(args)).eval(s);
    }

    private double value(State s, String name, PDDLObject... args) {
        return NumFluent.getNumFluent(name, Arrays.asList(args)).eval(s);
    }

    /** The initial state, used to read the static part of the problem. */
    private State initState() {
        return problem.getInit();
    }

    /** All objects declared with the given PDDL type. */
    private List<PDDLObject> objectsOfType(String typeName) {
        List<PDDLObject> out = new ArrayList<>();
        for (PDDLObject o : problem.getObjects()) {
            if (typeName.equals(o.getType().getName())) {
                out.add(o);
            }
        }
        return out;
    }

    /** Goal conjuncts as {predicateName, arg1Name, arg2Name}. */
    private List<String[]> goalAtoms() {
        List<String[]> out = new ArrayList<>();
        for (BoolPredicate pr : problem.getGoals().getInvolvedPredicates()) {
            List terms = pr.getTerms();
            String[] row = new String[terms.size() + 1];
            row[0] = pr.getName();
            for (int i = 0; i < terms.size(); i++) {
                row[i + 1] = ((PDDLObject) terms.get(i)).getName();
            }
            out.add(row);
        }
        return out;
    }
}
