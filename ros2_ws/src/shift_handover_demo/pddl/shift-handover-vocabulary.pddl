;; THE SHIFT HANDOVER: the executor's vocabulary under an epistemic policy.
;; Written by tools/make_pddl.py. What decides the policy is in the EPDDL.
(define (domain shift-handover)
(:requirements :strips :typing :durative-actions)
(:types robot pump)
(:predicates (robot_ok ?r - robot) (day))

(:durative-action stow
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r)) (at end (day))))

(:durative-action write
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action leave
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action meet
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action tell
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action answer
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action round
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action trip
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action arrive
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)) (at start (day)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action inspect
  :parameters (?r - robot ?p - pump)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action start
  :parameters (?r - robot ?p - pump)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))
)
