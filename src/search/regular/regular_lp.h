#ifndef REGULAR_REGULAR_LP_H
#define REGULAR_REGULAR_LP_H

#include "state_equation.h"

#include "../lp/lp_solver.h"
#include "../task_proxy.h"

#include <memory>
#include <utility>
#include <vector>

class OsiSolverInterface;

namespace numeric_lm_cut_heuristic {
class LandmarkCutLandmarks;
}

namespace regular_heuristic {
class CegarAbstraction;
class TimeMemoryBudget;

/*
  The LP of operator counting, or the regular LP: operator counting together with the flow through an abstraction.

  Only the right-hand side of the LP depends on the state S. A solution of the dual LP therefore stays feasible for every state, and by
  weak duality its value is an admissible estimate for every state:

      h(S) = constant + sum of weight * numeric variable + sum of the weights of the facts of S + weight of the abstract state of S.

  It is equal to the value of the LP for the state that the LP was solved for. These dual functions are kept, and the value of a state
  is their maximum.
*/
class RegularLP {
    struct DualFunction {
        double constant;
        std::vector<std::pair<int, double>> numeric_weights;             // numeric variable -> weight
        std::vector<std::pair<int, std::vector<double>>> fact_weights;   // variable -> weight of each of its values
        std::vector<double> abstract_state_weights;                      // only with an abstraction
        std::vector<double> reduced_costs;                               // only with an abstraction, per operator
        double goal_weight;                                              // largest weight of an abstract goal state
    };

    const TaskProxy &task_proxy;
    const std::vector<StateConstraint> &constraints;      // the first rows of the LP
    const CegarAbstraction *const abstraction;            // null: operator counting without an abstraction
    const lp::LPSolverType solver_type;
    TimeMemoryBudget &budget;

    std::unique_ptr<OsiSolverInterface> solver;
    bool has_basis;                          // the LP was solved before
    std::vector<int> flow_rows;              // per abstract state, -1 if it is on no abstract plan
    int sink_row;
    std::vector<std::vector<int>> incoming;  // transitions between different abstract states, by target
    std::vector<DualFunction> functions;
    std::vector<double> solution;            // of the last LP solved by solve_exactly

    int num_lps;
    double lp_seconds;
    double expected_seconds;                 // of the next LP
    bool stopped;                            // the last LP was stopped at its time limit

    /*
      LPs that do not help become rarer: after an LP that used the share x of the time, the search has to use the share wait * x of the
      memory before the next one. wait is doubled after a useless LP and halved after a useful one.
    */
    long long wait;
    double wait_until;                       // share of the memory

    // Raises the weights of the abstract states as far as possible, for fixed weights of the state constraints.
    void complete(DualFunction &function) const;
    void set_state(const State &state, int abstract_state);
public:
    RegularLP(const TaskProxy &task_proxy, const std::vector<StateConstraint> &constraints, const CegarAbstraction *abstraction,
              lp::LPSolverType solver_type, TimeMemoryBudget &budget);
    ~RegularLP();

    // Builds the LP, again after every refinement of the abstraction.
    void build();
    bool is_built() const {return solver != nullptr; }
    // Frees the memory of the solver. The dual functions are kept.
    void release_solver();
    bool is_optimal() const;

    // The function without weights of the state constraints: the goal distance in the abstraction.
    void add_goal_distance_function();
    // Solves the LP for a state and adds its dual function. max_seconds < 0: no limit. Returns false if it was not solved.
    bool solve(const State &state, int abstract_state, double max_seconds);
    // The same, but the function is only kept if it raises the value. Returns whether it does.
    bool raise_value(const State &state, int abstract_state, double max_seconds, double &value);
    // Maximum of the dual functions, at least 0.
    double get_value(const State &state, int abstract_state) const;
    /*
      After a refinement: both parts of a split abstract state inherit its weight, so all functions stay admissible. Then the LP is
      built again, and all functions are completed again. origin: see CegarAbstraction::refine.
    */
    void update_after_refinement(const std::vector<int> &origin);

    /*
      Optimal value of the LP for a state, without dual functions; with landmarks, these are additional constraints.
      Infinity: no solution (dead end), -1: the solver failed.
    */
    double solve_exactly(const State &state, int abstract_state, numeric_lm_cut_heuristic::LandmarkCutLandmarks *landmarks);

    // The path with the largest flow in the last solution: pairs of operator and next abstract state, empty if it reaches no goal.
    std::vector<std::pair<int, int>> get_largest_flow_path(int abstract_state) const;

    bool has_flow(int abstract_state) const {return flow_rows[abstract_state] >= 0; }
    int get_num_functions() const {return functions.size(); }
    int get_num_lps() const {return num_lps; }
    double get_seconds() const {return lp_seconds; }
    double get_expected_seconds() const {return expected_seconds; }
    bool was_stopped() const {return stopped; }

    bool has_waited_enough() const;
    void update_wait(bool useful, double seconds);
};
}

#endif
