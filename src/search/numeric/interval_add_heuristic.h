#ifndef INTERVAL_ADD_HEURISTIC_H
#define INTERVAL_ADD_HEURISTIC_H

#include "interval_relaxation_heuristic.h"

namespace interval_add_heuristic {
using interval_relaxation_heuristic::Proposition;
using interval_relaxation_heuristic::UnaryOperator;
using interval_relaxation_heuristic::NumericState;

class IntervalAddHeuristic : public interval_relaxation_heuristic::IntervalRelaxationHeuristic {
protected:
    virtual void initialize();
    virtual ap_float compute_heuristic(const GlobalState &global_state);
	virtual ap_float compute_heuristic(const State &state);
    virtual ap_float update_cost(ap_float old_cost, ap_float new_cost) {return old_cost + new_cost;}


public:
    IntervalAddHeuristic(const options::Options &options);
    ~IntervalAddHeuristic();

    void initialize_and_compute_heuristic_for_cegar(const State &state);

    int get_cost_for_cegar(int var, int value) const {
        assert(utils::in_bounds(var, propositions));
        assert(utils::in_bounds(value, propositions[var]));
        return propositions[var][value].cost;
    }
};
}

#endif
