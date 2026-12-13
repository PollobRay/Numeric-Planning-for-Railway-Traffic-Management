(define (domain railway-route-pddlplus-gaugeok)

  (:requirements :typing :fluents :negative-preconditions :equality :time)

  (:types
    point       
    train
    station
    gauge       ; meter | broad
    - object
  )

  (:predicates
    ;; ---- topology (static) -------------------------------------------------
    (link        ?p1 - point ?p2 - point)                 ; directed adjacency
    (track-gauge ?p1 - point ?p2 - point ?g - gauge)      ; dual => both facts
    (platform-loc ?p - point ?s - station)
    (train-gauge ?t - train ?g - gauge)
    ;; precomputed: train ?t may run over arc (?p1,?p2)
    (gauge-ok ?t - train ?p1 - point ?p2 - point)

    ;; ---- occupancy / resources (dynamic) -----------------------------------
    (train-loc ?t - train ?p - point)   ; last point actually reached
    (free      ?p - point)              ; point not occupied nor reserved
    (seg-open  ?p1 - point ?p2 - point) ; segment not currently traversed

    ;; ---- activity state machine (dynamic) ----------------------------------
    (busy        ?t - train)
    (mode-drive  ?t - train)
    (mode-board  ?t - train)
    (mode-unblock ?t - train)
    (heading     ?t - train ?p - point)   ; target of the current move
    (came-from   ?t - train ?p - point)   ; source of the current move
    (boarding-at ?t - train ?s - station)

    ;; ---- stopping pattern --------------------------------------------------
    (must-board ?t - train ?s - station)
    (boarded    ?t - train ?s - station)

    ;; ---- disruptions -------------------------------------------------------
    (track-blocked ?p1 - point ?p2 - point)
    (clearing      ?p1 - point ?p2 - point)
    (train-blocked ?t - train)
  )

  (:functions
    (distance    ?p1 - point ?p2 - point)   ; km
    (train-speed ?t - train)                ; km / time-unit
    (board-time  ?t - train ?s - station)   ; time-units
    (unblock-time ?t - train)               ; time-units
    (clear-time  ?p1 - point ?p2 - point)   ; time-units

    (remaining       ?t - train)                    ; countdown, current activity
    (clear-remaining ?p1 - point ?p2 - point)       ; countdown, track recovery
  )

  ;; ==========================================================================
  ;; PROCESSES -- these are what make the plan genuinely concurrent
  ;; ==========================================================================

  (:process advance-train
    :parameters (?t - train)
    :precondition (and (busy ?t) (> (remaining ?t) 0))
    :effect (decrease (remaining ?t) (* #t 1.0))
  )

  (:process advance-track-recovery
    :parameters (?p1 - point ?p2 - point)
    :precondition (and (clearing ?p1 ?p2) (> (clear-remaining ?p1 ?p2) 0))
    :effect (decrease (clear-remaining ?p1 ?p2) (* #t 1.0))
  )

  ;; ==========================================================================
  ;; MOVEMENT
  ;; ==========================================================================
  
  (:action begin-drive
    :parameters (?t - train ?from - point ?to - point)
    :precondition (and
      (train-loc ?t ?from)
      (link ?from ?to)
      (gauge-ok ?t ?from ?to)             ; gauge compatibility, precomputed
      (seg-open ?from ?to)
      (free ?to)
      (not (busy ?t))
      (not (train-blocked ?t))
      (not (track-blocked ?from ?to))     ; block-track disruption
    )
    :effect (and
      (busy ?t)
      (mode-drive ?t)
      (heading ?t ?to)
      (came-from ?t ?from)
      (not (free ?to))
      (not (seg-open ?from ?to))
      (not (seg-open ?to ?from))
      (assign (remaining ?t) (/ (distance ?from ?to) (train-speed ?t)))
    )
  )

  (:event complete-drive
    :parameters (?t - train ?from - point ?to - point)
    :precondition (and
      (busy ?t)
      (mode-drive ?t)
      (came-from ?t ?from)
      (heading ?t ?to)
      (<= (remaining ?t) 0)
    )
    :effect (and
      (not (busy ?t))
      (not (mode-drive ?t))
      (not (heading ?t ?to))
      (not (came-from ?t ?from))
      (not (train-loc ?t ?from))
      (train-loc ?t ?to)
      (free ?from)
      (seg-open ?from ?to)
      (seg-open ?to ?from)
      (assign (remaining ?t) 0)
    )
  )

  ;; ==========================================================================
  ;; BOARDING (stopping pattern, per-train per-station dwell)
  ;; ==========================================================================

  (:action begin-board
    :parameters (?t - train ?p - point ?s - station)
    :precondition (and
      (train-loc ?t ?p)
      (platform-loc ?p ?s)
      (must-board ?t ?s)
      (not (boarded ?t ?s))
      (not (busy ?t))
      (not (train-blocked ?t))
    )
    :effect (and
      (busy ?t)
      (mode-board ?t)
      (boarding-at ?t ?s)
      (assign (remaining ?t) (board-time ?t ?s))
    )
  )

  (:event complete-board
    :parameters (?t - train ?s - station)
    :precondition (and
      (busy ?t)
      (mode-board ?t)
      (boarding-at ?t ?s)
      (<= (remaining ?t) 0)
    )
    :effect (and
      (not (busy ?t))
      (not (mode-board ?t))
      (not (boarding-at ?t ?s))
      (boarded ?t ?s)
      (assign (remaining ?t) 0)
    )
  )

  ;; ==========================================================================
  ;; DISRUPTION 1 : BLOCK-TRAIN  (train immobilised at its current point)
  ;; ==========================================================================

  (:action begin-unblock-train
    :parameters (?t - train)
    :precondition (and
      (train-blocked ?t)
      (not (busy ?t))
    )
    :effect (and
      (busy ?t)
      (mode-unblock ?t)
      (assign (remaining ?t) (unblock-time ?t))
    )
  )

  (:event complete-unblock-train
    :parameters (?t - train)
    :precondition (and
      (busy ?t)
      (mode-unblock ?t)
      (<= (remaining ?t) 0)
    )
    :effect (and
      (not (busy ?t))
      (not (mode-unblock ?t))
      (not (train-blocked ?t))
      (assign (remaining ?t) 0)
    )
  )

  ;; ==========================================================================
  ;; DISRUPTION 2 : BLOCK-TRACK  (segment unusable until recovered)
  ;; Recovery is a track-side activity: it does NOT consume a train, so it
  ;; runs fully in parallel with every train movement.
  ;; ==========================================================================

  (:action begin-clear-track
    :parameters (?p1 - point ?p2 - point)
    :precondition (and
      (track-blocked ?p1 ?p2)
      (not (clearing ?p1 ?p2))
      (not (clearing ?p2 ?p1))
    )
    :effect (and
      (clearing ?p1 ?p2)
      (assign (clear-remaining ?p1 ?p2) (clear-time ?p1 ?p2))
    )
  )

  (:event complete-clear-track
    :parameters (?p1 - point ?p2 - point)
    :precondition (and
      (clearing ?p1 ?p2)
      (<= (clear-remaining ?p1 ?p2) 0)
    )
    :effect (and
      (not (clearing ?p1 ?p2))
      (not (track-blocked ?p1 ?p2))
      (not (track-blocked ?p2 ?p1))
      (assign (clear-remaining ?p1 ?p2) 0)
    )
  )
)
