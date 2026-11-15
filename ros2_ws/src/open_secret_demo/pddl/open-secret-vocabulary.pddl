;; A SECRET TOLD IN THE OPEN: the executor's vocabulary under an epistemic policy.
;; Written by tools/make_pddl.py. What decides the policy is in the EPDDL.
(define (domain open-secret)
(:requirements :strips :typing :durative-actions)
(:types robot tour bay)
(:predicates (robot_ok ?r - robot) (hall))

(:durative-action tour
  :parameters (?r - robot ?t - tour)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)) (at start (hall)))
  :effect (and (at end (robot_ok ?r)) (at end (hall))))

(:durative-action reply
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)) (at start (hall)))
  :effect (and (at end (robot_ok ?r)) (at end (hall))))

(:durative-action leave
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)) (at start (hall)))
  :effect (and (at end (robot_ok ?r)) (at end (hall))))

(:durative-action fetch
  :parameters (?r - robot ?k - bay)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)) (at start (hall)))
  :effect (and (at end (robot_ok ?r))))
)
