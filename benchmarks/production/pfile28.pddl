;; Hayyan Helal (hian4m@gmail.com)
;;; Production domain, version 2: 24 units of 8 products, 90 units of 3 supplies

(define (problem instance_28)
  (:domain production2)

  (:objects
    r1 r2 r3 r4 r5 - raw
    p1 p2 p3 p4 p5 p6 p7 p8 - product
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
    (unloaded r5) (= (buy_price r5) 2)
    (= (quantity p1) 0) (= (sell_price p1) 7) (formula p1 r1 r2)
    (= (quantity p2) 0) (= (sell_price p2) 7) (formula p2 r2 r3)
    (= (quantity p3) 0) (= (sell_price p3) 7) (formula p3 r3 r4)
    (= (quantity p4) 0) (= (sell_price p4) 7) (formula p4 r4 r5)
    (= (quantity p5) 0) (= (sell_price p5) 7) (formula p5 r1 r5)
    (= (quantity p6) 0) (= (sell_price p6) 7) (formula p6 r1 r3)
    (= (quantity p7) 0) (= (sell_price p7) 7) (formula p7 r2 r4)
    (= (quantity p8) 0) (= (sell_price p8) 7) (formula p8 r3 r5)
    (= (stock s1) 0) (= (order_price s1) 1)
    (= (stock s2) 0) (= (order_price s2) 1)
    (= (stock s3) 0) (= (order_price s3) 1)
  )

  (:goal (and
    (>= (quantity p1) 3)
    (>= (quantity p2) 3)
    (>= (quantity p3) 3)
    (>= (quantity p4) 3)
    (>= (quantity p5) 3)
    (>= (quantity p6) 3)
    (>= (quantity p7) 3)
    (>= (quantity p8) 3)
    (>= (stock s1) 30)
    (>= (stock s2) 30)
    (>= (stock s3) 30)
  ))

  (:metric minimize (total_cost))
)
