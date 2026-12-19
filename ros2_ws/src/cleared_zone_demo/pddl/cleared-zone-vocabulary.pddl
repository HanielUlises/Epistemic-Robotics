;; THE CLEARED ZONE: the executor's vocabulary under an epistemic policy.
;; Written by tools/make_pddl.py. What decides the policy is in the EPDDL.
(define (domain cleared-zone)
(:requirements :strips :typing :durative-actions)
(:types robot leg)
(:predicates (robot_ok ?r - robot))

(:durative-action drive
  :parameters (?r - robot ?l - leg)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action see_out
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action start
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))

(:durative-action refuse
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))
)
