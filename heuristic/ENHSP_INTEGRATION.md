# Registering h_rail in ENHSP-20

The heuristic is written against **ENHSP-20** (https://gitlab.com/enricos83/ENHSP-Public, branch `enhsp-20`) and is tested with JDK 17.

## 1. Copy the sources

```
mkdir -p <enhsp>/src/com/hstairs/ppmajal/heuristics/railway
cp RailwayHeuristicCore.java RailwayMakespanHeuristic.java \
   <enhsp>/src/com/hstairs/ppmajal/heuristics/railway/
```

## 2. Register the `-h` names

In `src/planners/ENHSP.java`, at the start of the heuristic-selection branch of `setHeuristic()` (just before the call to the library's `PDDLHeuristic.getHeuristic(...)` factory), add:

```java
if ("hrail".equals(heuristic)) {
    h = new com.hstairs.ppmajal.heuristics.railway.RailwayMakespanHeuristic(heuristicProblem);
    return;
}
```

Optional variants, used only for ablation:

```java
if ("hrailmax".equals(heuristic)) {   // max of (time + actions), admissible, weaker
    h = new com.hstairs.ppmajal.heuristics.railway.RailwayMakespanHeuristic(
            heuristicProblem, com.hstairs.ppmajal.heuristics.railway.RailwayHeuristicCore.AGG_MAX);
    return;
}
if ("hrailsum".equals(heuristic)) {   // sum over trains, NOT admissible
    h = new com.hstairs.ppmajal.heuristics.railway.RailwayMakespanHeuristic(
            heuristicProblem, com.hstairs.ppmajal.heuristics.railway.RailwayHeuristicCore.AGG_SUM);
    return;
}
```

## 3. Compile the new package

In the `compile` script, append the new package to the `javac` line:

```
javac -encoding utf8 -d out -classpath "libs/*" src/planners/*.java src/*.java \
      src/com/hstairs/ppmajal/heuristics/railway/*.java
```

then run `./compile`. The jar is written to `enhsp-dist/enhsp.jar`.

## 4. Run

```
java -Xmx8g -jar enhsp-dist/enhsp.jar -o domain/domain.pddl -f instances/disrupted/probd7.pddl \
     -s gbfs -h hrail -ties smaller_g -delta 1.0
```

**Do not combine `-planner` with `-h hrail`.** A `-planner` preset overwrites the heuristic choice, and ENHSP then silently runs `hadd` instead.

A quick sanity check: the log line `h(I)` should be a positive number (for example 26 on `examples/E1-running-example.pddl`), never `0.0` or `NaN`.
