;; Hayyan Helal (hian4m@gmail.com)
;;; Production domain, version 2: 10 units of 4 products, 270 units of 3 supplies

(define (problem instance_16)
  (:domain production2)

  (:objects
    r1 r2 r3 r4 - raw
    p1 p2 p3 p4 - product
    s1 s2 s3 - supply
  )

  (:init
    (at-market)
    (= (capital) 10000)
    (= (distance) 3)
    (= (total_cost) 0)
    (unloaded r1) (= (buy_price r1) 2)
    (unloaded r2) (= (buy_price r2) 2)
    (unloaded r3) (= (buy_price r3) 2)
    (unloaded r4) (= (buy_price r4) 2)
    (= (quantity p1) 0) (= (sell_price p1) 7) (formula p1 r1 r2)
    (= (quantity p2) 0) (= (sell_price p2) 7) (formula p2 r2 r3)
    (= (quantity p3) 0) (= (sell_price p3) 7) (formula p3 r3 r4)
    (= (quantity p4) 0) (= (sell_price p4) 7) (formula p4 r1 r4)
    (= (stock s1) 0) (= (order_price s1) 1)
    (= (stock s2) 0) (= (order_price s2) 1)
    (= (stock s3) 0) (= (order_price s3) 1)
  )

  (:goal (and
    (>= (quantity p1) 3)
    (>= (quantity p2) 2)
    (>= (quantity p3) 3)
    (>= (quantity p4) 2)
    (>= (stock s1) 90)
    (>= (stock s2) 90)
    (>= (stock s3) 90)
  ))

  (:metric minimize (total_cost))
)
