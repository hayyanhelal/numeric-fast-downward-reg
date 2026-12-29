#ifndef REGULAR_STATE_EQUATION_H
#define REGULAR_STATE_EQUATION_H

#include "../task_proxy.h"

#include <utility>
#include <vector>

namespace regular_heuristic {
/*
  Constraint of operator counting, with its dependence on the state S kept explicit:

      lower - value(S) <= sum_a effect[a] #[a] <= upper - value(S)

  Numeric state equation: value(S) = sum of coefficient * numeric variable.
  State equation of a fact: value(S) = 1 if the fact holds in S, else 0.
*/
struct StateConstraint {
    double lower;
    double upper;
    std::vector<std::pair<int, double>> coefficients;   // numeric variable -> coefficient
    std::vector<std::pair<int, double>> effects;        // operator -> coefficient
    int fact_var;                                       // -1: numeric constraint
    int fact_value;

    double get_value(const State &state) const;
};

/*
  - Numeric goals and known bounds of numeric variables (numeric state equation, Piacentini et al. 2018). Conditions with variables
    that are changed by anything else than adding a constant are left out.
  - Facts (state equation, van den Briel et al. 2007).
*/
std::vector<StateConstraint> create_state_constraints(const TaskProxy &task_proxy);
}

#endif
