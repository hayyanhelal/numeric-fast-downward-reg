;; Hayyan Helal (hian4m@gmail.com)
;;; Production domain, version 2: 60 units of 6 products, 200 units of 4 supplies

(define (problem instance_30)
  (:domain production2)

  (:objects
    r1 r2 r3 r4 - raw
    p1 p2 p3 p4 p5 p6 - product
    s1 s2 s3 s4 - supply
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
    (= (quantity p5) 0) (= (sell_price p5) 7) (formula p5 r1 r3)
    (= (quantity p6) 0) (= (sell_price p6) 7) (formula p6 r2 r4)
    (= (stock s1) 0) (= (order_price s1) 1)
    (= (stock s2) 0) (= (order_price s2) 1)
    (= (stock s3) 0) (= (order_price s3) 1)
    (= (stock s4) 0) (= (order_price s4) 1)
  )

  (:goal (and
    (>= (quantity p1) 10)
    (>= (quantity p2) 10)
    (>= (quantity p3) 10)
    (>= (quantity p4) 10)
    (>= (quantity p5) 10)
    (>= (quantity p6) 10)
    (>= (stock s1) 50)
    (>= (stock s2) 50)
    (>= (stock s3) 50)
    (>= (stock s4) 50)
  ))

  (:metric minimize (total_cost))
)
