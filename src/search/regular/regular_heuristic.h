#ifndef REGULAR_REGULAR_HEURISTIC_H
#define REGULAR_REGULAR_HEURISTIC_H

#include "regular_lp.h"
#include "time_memory_budget.h"

#include "../heuristic.h"

#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

namespace regular_heuristic {
class CegarAbstraction;

/*
  The regular heuristic, its parts and their maximum, with the space-time tradeoff (SpT). See doc/regular_heuristics.pdf.

    (1) abstraction: goal distance in a Cartesian abstraction that is refined during the search
    (2) operator counting: dual functions of the LP of operator counting
    (3) operator counting, one LP per state
    (4) operator counting with the landmarks of LM-cut, one LP per state

  REG[1,2]: dual functions of the regular LP, which combines the abstraction and operator counting in one LP
  MAX[1,2]: maximum of (1) and (2)
  REG[1,3], REG[1,4]: the regular LP, solved for every state taken from the open list

  (3) and (4) alone are operatorcounting(...).

  The heuristic needs astar(..., lazy=true): a state is evaluated again when it is taken from the open list. LPs and refinements are
  only used for these states. New states get the maximum of the existing functions.
*/
enum class Variant {REG_1_2, REG_1_3, REG_1_4, MAX_1_2, CEGAR_SPT, OC_SPT};

class RegularHeuristic : public Heuristic {
    const Variant variant;
    const int initial_states;            // of the abstraction
    const double initial_seconds;        // for the abstraction
    const double growth;                 // of the abstraction in one refinement
    const lp::LPSolverType solver_type;

    TimeMemoryBudget budget;
    bool has_integer_costs;              // values are rounded up
    std::unique_ptr<CegarAbstraction> abstraction;
    std::vector<StateConstraint> constraints;
    std::unique_ptr<RegularLP> counting_lp;   // operator counting without the abstraction
    std::unique_ptr<RegularLP> regular_lp;
    std::unique_ptr<numeric_lm_cut_heuristic::LandmarkCutLandmarks> landmarks;
    // REG[1,3], REG[1,4]: state -> (number of refinements when its LP was solved, value)
    std::unordered_map<int, std::pair<int, double>> solved_states;

    ap_float evaluation_bound;           // value of the state in the open list, infinity for a new state
    long long num_evaluations;
    long long num_popped;                // states taken from the open list

    // Refinements of the abstraction
    int num_refinements;
    int num_useful_refinements;
    long long refinement_interval;       // useless attempts between two refinements
    long long useless_since_refinement;
    double refinement_seconds;           // without the LPs after them
    double refinement_seconds_with_lps;  // REG[1,3], REG[1,4]
    double last_refinement_seconds;
    double expected_refinement_seconds;

    bool has_abstraction() const {return variant != Variant::OC_SPT; }
    bool uses_counting_lp() const {
        return variant == Variant::REG_1_2 || variant == Variant::MAX_1_2 || variant == Variant::OC_SPT;
    }
    bool solves_lp_per_state() const {return variant == Variant::REG_1_3 || variant == Variant::REG_1_4; }

    // Rounds up if all costs are integers, with a safety margin for the precision of the LP solver.
    double round_value(double value) const;
    double get_goal_distance(int abstract_state) const;
    double get_value(const State &state, int abstract_state) const;
    bool is_early_state() const;         // number 1, 2, 4, 8, ... taken from the open list
    void print_progress() const;

    // Doubles the abstraction for the state. Returns false if no refinement is possible.
    bool refine_abstraction(const State &state, int abstract_state);
    bool may_refine(double seconds);
    void update_refinement_interval(bool useful);
    void update_expected_refinement_seconds(double seconds);

    ap_float compute_new_value(const State &state, int abstract_state);
    ap_float compute_with_lp_per_state(const State &state, int state_id, int abstract_state);

protected:
    virtual void initialize() override;
    virtual ap_float compute_heuristic(const GlobalState &global_state) override;

public:
    explicit RegularHeuristic(const options::Options &opts);
    virtual ~RegularHeuristic() override;

    virtual void set_evaluation_bound(ap_float bound) override {evaluation_bound = bound; }
};
}

#endif
