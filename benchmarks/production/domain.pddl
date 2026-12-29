;; Hayyan Helal (hian4m@gmail.com)
;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;
;;; Production domain, version 2
;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;
;;; A company buys raw materials at the market, drives them to its factory and produces there. The truck holds one unit of each raw material, so production can only be repeated after another trip. Supplies are ordered at the market and delivered.

(define (domain production2)
  (:requirements :fluents :typing)
  (:types raw product supply)

  (:predicates
    (formula ?p - product ?r1 ?r2 - raw) ;; r1 and r2 produce p
    (at-market) (at-factory)             ;; Place of the truck
    (loaded ?r - raw) (unloaded ?r - raw)
  )

  (:functions
    (capital)                  ;; Current capital
    (quantity ?p - product)    ;; Current quantity of product p
    (stock ?s - supply)        ;; Current stock of supply s
    (buy_price ?r - raw)
    (order_price ?s - supply)
    (sell_price ?p - product)
    (distance)                 ;; Cost of one drive between market and factory
    (total_cost)
  )

  ;; Buy raw material r and load it
  (:action buy
    :parameters (?r - raw)
    :precondition (and (at-market) (unloaded ?r) (>= (capital) (buy_price ?r)))
    :effect (and (not (unloaded ?r)) (loaded ?r)
                 (decrease (capital) (buy_price ?r))
                 (increase (total_cost) 1))
  )

  ;; Order one unit of supply s
  (:action order
    :parameters (?s - supply)
    :precondition (and (at-market) (>= (capital) (order_price ?s)))
    :effect (and (increase (stock ?s) 1)
                 (decrease (capital) (order_price ?s))
                 (increase (total_cost) 1))
  )

  ;; Produce p from the loaded raw materials r1 and r2
  (:action produce
    :parameters (?p - product ?r1 ?r2 - raw)
    :precondition (and (formula ?p ?r1 ?r2) (at-factory) (loaded ?r1) (loaded ?r2))
    :effect (and (not (loaded ?r1)) (unloaded ?r1) (not (loaded ?r2)) (unloaded ?r2)
                 (increase (quantity ?p) 1)
                 (increase (total_cost) 2))
  )

  ;; Sell product p
  (:action sell
    :parameters (?p - product)
    :precondition (and (at-market) (>= (quantity ?p) 1))
    :effect (and (decrease (quantity ?p) 1)
                 (increase (capital) (sell_price ?p))
                 (increase (total_cost) 1))
  )

  (:action drive-to-factory
    :parameters ()
    :precondition (at-market)
    :effect (and (not (at-market)) (at-factory) (increase (total_cost) (distance)))
  )

  (:action drive-to-market
    :parameters ()
    :precondition (at-factory)
    :effect (and (not (at-factory)) (at-market) (increase (total_cost) (distance)))
  )
)
