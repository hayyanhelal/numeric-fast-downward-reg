#include "utils.h"

#include "../option_parser.h"
#include "../task_proxy.h"
#include "../task_tools.h"

#include "../heuristics/additive_heuristic.h"
#include "../numeric/interval_add_heuristic.h"

#include "../utils/memory.h"

#include <algorithm>
#include <cassert>
#include <unordered_map>

using namespace std;
using namespace numeric_pdb_helper;

namespace cegar {
unique_ptr<additive_heuristic::AdditiveHeuristic> create_additive_heuristic(
    const shared_ptr<AbstractTask> &task) {
    Options opts;
    opts.set<shared_ptr<AbstractTask>>("transform", task);
    opts.set<int>("cost_type", NORMAL);
    opts.set<bool>("cache_estimates", false);
    opts.set<bool>("redundant_constraints", true);
    opts.set<bool>("rounding_up", false);
    return utils::make_unique_ptr<additive_heuristic::AdditiveHeuristic>(opts);
}

unique_ptr<interval_add_heuristic::IntervalAddHeuristic> create_numeric_additive_heuristic(
    const shared_ptr<AbstractTask> &task) {
    Options opts;
    opts.set<shared_ptr<AbstractTask>>("transform", task);
    opts.set<int>("cost_type", NORMAL);
    opts.set<bool>("cache_estimates", false);
    opts.set<bool>("redundant_constraints", true);
    opts.set<bool>("rounding_up", false);
    return utils::make_unique_ptr<interval_add_heuristic::IntervalAddHeuristic>(opts);
}

static bool operator_applicable(
    const OperatorProxy &op, const unordered_set<FactProxy> &facts) {
    for (FactProxy precondition : op.get_preconditions()) {
        if (facts.count(precondition) == 0)
            return false;
    }
    return true;
}

static bool operator_achieves_fact(
    const OperatorProxy &op, const FactProxy &fact) {
    for (EffectProxy effect : op.get_effects()) {
        if (effect.get_fact() == fact)
            return true;
    }
    return false;
}

static unordered_set<FactProxy> compute_possibly_before_facts(
    const TaskProxy &task, const FactProxy &last_fact) {
    unordered_set<FactProxy> pb_facts;

    // Add facts from initial state.
    for (FactProxy fact : task.get_initial_state())
        pb_facts.insert(fact);

    // Until no more facts can be added:
    size_t last_num_reached = 0;
    /*
      Note: This can be done more efficiently by maintaining the number
      of unsatisfied preconditions for each operator and a queue of
      unhandled effects.

      TODO: Find out if this code is time critical, and change it if it
      is.
    */
    while (last_num_reached != pb_facts.size()) {
        last_num_reached = pb_facts.size();
        for (OperatorProxy op : task.get_operators()) {
            // Ignore operators that achieve last_fact.
            if (operator_achieves_fact(op, last_fact))
                continue;
            // Add all facts that are achieved by an applicable operator.
            if (operator_applicable(op, pb_facts)) {
                for (EffectProxy effect : op.get_effects()) {
                    pb_facts.insert(effect.get_fact());
                }
            }
        }
    }
    return pb_facts;
}

unordered_set<FactProxy> get_relaxed_possible_before(
    const TaskProxy &task, const FactProxy &fact) {
    unordered_set<FactProxy> reachable_facts =
        compute_possibly_before_facts(task, fact);
    reachable_facts.insert(fact);
    return reachable_facts;
}

vector<int> get_domain_sizes(const TaskProxy &task) {
    vector<int> domain_sizes;
    for (VariableProxy var : task.get_variables())
        domain_sizes.push_back(var.get_domain_size());
    return domain_sizes;
}

vector<int> get_operator_costs(const TaskProxy &task) {
    vector<int> costs;
    for (OperatorProxy op : task.get_operators())
        costs.push_back(op.get_cost());
    return costs;
}

int get_pre(const OperatorProxy &op, int var_id) {
    for (FactProxy precondition : op.get_preconditions()) {
        if (precondition.get_variable().get_id() == var_id)
            return precondition.get_value();
    }
    return UNDEFINED_VALUE;
}

int get_eff(const OperatorProxy &op, int var_id) {
    for (EffectProxy effect : op.get_effects()) {
        if (effect.get_fact().get_variable().get_id() == var_id)
            return effect.get_fact().get_value();
    }
    return UNDEFINED_VALUE;
}

int get_post(const OperatorProxy &op, int var_id) {
    int eff = get_eff(op, var_id);
    if (eff != UNDEFINED_VALUE)
        return eff;
    return get_pre(op, var_id);
}

Interval get_numeric_pre(const numeric_pdb_helper::NumericOperatorProxy &op, int var_id) {
    Interval interval(-::INF, ::INF);
    for (shared_ptr<numeric_condition::RegularNumericCondition> precondition : op.get_numeric_preconditions()) {
        if (precondition->get_var_id() == var_id) {
            ap_float constant = precondition->get_constant();
            assert(fabs(constant - std::round(constant)) < 1e-9);
            switch (precondition->get_compare_operator()) {
            case comp_operator::eq:
                interval = interval && Interval(constant);
                break;
            case comp_operator::gt:
                interval = interval && Interval(constant + 1, ::INF);
                break;
            case comp_operator::ge:
                interval = interval && Interval(constant, ::INF);
                break;
            case comp_operator::lt:
                interval = interval && Interval(-::INF, constant - 1);
                break;
            case comp_operator::le:
                interval = interval && Interval(-::INF, constant);
                break;
            case comp_operator::ue:
                cerr << "Error: Unsupported comparison operator (ue) in numeric precondition." << endl;
                utils::exit_with(utils::ExitCode::CRITICAL_ERROR);
            default:
                cerr << "Error: Unsupported comparison operator in numeric precondition." << endl;
                utils::exit_with(utils::ExitCode::CRITICAL_ERROR);
            }
        }
    }
    assert(interval.defined());
    return interval;
}

Interval get_interval(const numeric_condition::RegularNumericCondition &condition)
{
    ap_float constant = condition.get_constant();
    assert(fabs(constant - std::round(constant)) < 1e-9);
    switch (condition.get_compare_operator())
    {
    case comp_operator::eq:
        return Interval(constant);
    case comp_operator::gt:
        return Interval(constant + 1, ::INF);
    case comp_operator::ge:
        return Interval(constant, ::INF);
    case comp_operator::lt:
        return Interval(-::INF, constant - 1);
    case comp_operator::le:
        return Interval(-::INF, constant);
    case comp_operator::ue:
        cerr << "Error: Unsupported comparison operator (ue) in numeric precondition." << endl;
        utils::exit_with(utils::ExitCode::CRITICAL_ERROR);
    default:
        cerr << "Error: Unsupported comparison operator in numeric precondition." << endl;
        utils::exit_with(utils::ExitCode::CRITICAL_ERROR);
    }
    return Interval();
}

// return undefined interval if not applicable
// return current_interval if no restriction after application
Interval get_numeric_post(const numeric_pdb_helper::NumericOperatorProxy &op, int var_id, const Interval &current_interval) {
    Interval applicable_interval = current_interval && get_numeric_pre(op, var_id);
    if (!applicable_interval.defined())
        return applicable_interval;

    for (const pair<int, ap_float> &effect : op.get_assign_effects()) {
        if (effect.first == var_id) {
            assert(fabs(effect.second - std::round(effect.second)) < 1e-9);
            return Interval(effect.second);
        }
    }

    for (const pair<int, ap_float> &effect : op.get_additive_effects()) {
        if (effect.first == var_id) {
            assert(fabs(effect.second - std::round(effect.second)) < 1e-9);
            return Interval(
                applicable_interval.left + effect.second,
                applicable_interval.right + effect.second);
        }
    }
    assert(fabs(applicable_interval.left - std::round(applicable_interval.left)) < 1e-9);
    assert(fabs(applicable_interval.right - std::round(applicable_interval.right)) < 1e-9);
    return applicable_interval;
}
}
