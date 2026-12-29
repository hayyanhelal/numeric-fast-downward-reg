;; Hayyan Helal (hian4m@gmail.com)
;;; Production domain, version 2: 5 units of 2 products, 260 units of 4 supplies

(define (problem instance_6)
  (:domain production2)

  (:objects
    r1 r2 r3 - raw
    p1 p2 - product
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
    (= (quantity p1) 0) (= (sell_price p1) 7) (formula p1 r1 r2)
    (= (quantity p2) 0) (= (sell_price p2) 7) (formula p2 r2 r3)
    (= (stock s1) 0) (= (order_price s1) 1)
    (= (stock s2) 0) (= (order_price s2) 1)
    (= (stock s3) 0) (= (order_price s3) 1)
    (= (stock s4) 0) (= (order_price s4) 1)
  )

  (:goal (and
    (>= (quantity p1) 3)
    (>= (quantity p2) 2)
    (>= (stock s1) 65)
    (>= (stock s2) 65)
    (>= (stock s3) 65)
    (>= (stock s4) 65)
  ))

  (:metric minimize (total_cost))
)
