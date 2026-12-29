#include "state_equation.h"

#include "../numeric_operator_counting/numeric_helper.h"
#include "../operator_counting/goal_facts.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <map>

using namespace std;

namespace regular_heuristic {
static const double INF = numeric_limits<double>::infinity();
static const double PRECISION = 0.000001;

double StateConstraint::get_value(const State &state) const {
    double value = 0;
    for (const auto &term : coefficients)
        value += term.second * state.nval(term.first);
    if (fact_var >= 0 && state[fact_var].get_value() == fact_value)
        value += 1;
    return value;
}

static void add_numeric_constraints(const TaskProxy &task_proxy, vector<StateConstraint> &constraints) {
    const double big = 1e30;
    numeric_helper::NumericTaskProxy numeric_task(task_proxy, false, true, 0, PRECISION, big);
    const size_t num_vars = numeric_task.get_n_numeric_variables();
    const size_t num_ops = numeric_task.get_n_actions();

    // Variables that some action changes by anything else than adding a constant.
    vector<bool> non_simple(num_vars, false);
    for (size_t op = 0; op < num_ops; ++op) {
        for (int var : numeric_task.get_action_linear_lhs(op))
            if (var >= 0)
                non_simple[var] = true;
        for (const auto &effect : numeric_task.get_action_conditional_eff_list(op))
            if (effect.first >= 0)
                non_simple[effect.first] = true;
        const vector<bool> &is_assignment = numeric_task.get_action_is_assignment(op);
        for (size_t var = 0; var < is_assignment.size(); ++var)
            if (is_assignment[var])
                non_simple[var] = true;
    }

    auto add_constraint = [&](double lower, double upper, const vector<pair<int, double>> &terms) {
        StateConstraint constraint {lower, upper, {}, {}, -1, -1};
        for (const auto &term : terms)
            constraint.coefficients.emplace_back(numeric_task.get_numeric_variable(term.first).id_abstract_task, term.second);
        for (size_t op = 0; op < num_ops; ++op) {
            double effect = 0;
            for (const auto &term : terms)
                effect += term.second * numeric_task.get_action_eff_list(op)[term.first];
            if (effect != 0)
                constraint.effects.emplace_back(op, effect);
        }
        if (!constraint.effects.empty())
            constraints.push_back(constraint);
    };

    // Goal conditions: sum of coefficient * variable + constant >= 0 in the last state of a plan.
    for (size_t goal = 0; goal < numeric_task.get_n_numeric_goals(); ++goal) {
        for (int condition_id : numeric_task.get_numeric_goals(goal)) {
            const auto &condition = numeric_task.get_condition(condition_id);
            vector<pair<int, double>> terms;
            bool is_sound = true;
            for (size_t var = 0; var < num_vars; ++var) {
                if (condition.coefficients[var] != 0)
                    terms.emplace_back(var, condition.coefficients[var]);
                if (non_simple[var] && fabs(condition.coefficients[var]) > PRECISION)
                    is_sound = false;
            }
            if (is_sound)
                add_constraint(-condition.constant + numeric_task.get_epsilon(condition_id), INF, terms);
        }
    }

    // Bounds of the variables, which hold in the last state as well.
    for (size_t var = 0; var < num_vars; ++var) {
        const auto &variable = numeric_task.get_numeric_variable(var);
        if (non_simple[var] || variable.upper_bound - variable.lower_bound < PRECISION)
            continue;
        double lower = variable.lower_bound > -big ? double(variable.lower_bound) : -INF;
        double upper = variable.upper_bound < big ? double(variable.upper_bound) : INF;
        if (lower > -INF || upper < INF)
            add_constraint(lower, upper, {{static_cast<int>(var), 1.0}});
    }
}

static void add_fact_constraints(const TaskProxy &task_proxy, vector<StateConstraint> &constraints) {
    /*
      An action adds a fact if it has such an effect (also a conditional one, and also if the fact may already hold). It removes a fact
      only if this is certain: the fact is its precondition, and an effect without conditions changes the variable. So the left-hand side
      is never too small, and the constraints hold for every plan. Derived variables have no such actions and get no constraints.
    */
    VariablesProxy variables = task_proxy.get_variables();
    vector<int> goal(variables.size(), -1);
    for (const auto &fact : operator_counting::get_goal_facts(task_proxy))
        goal[fact.first] = fact.second;
    vector<vector<map<int, double>>> change(variables.size());
    for (VariableProxy var : variables)
        change[var.get_id()].resize(var.get_domain_size());
    vector<int> precondition(variables.size(), -1);
    for (OperatorProxy op : task_proxy.get_operators()) {
        for (FactProxy fact : op.get_preconditions())
            precondition[fact.get_variable().get_id()] = fact.get_value();
        map<int, bool> is_certain;     // changed variable -> no conditional effect
        for (EffectProxy effect : op.get_effects()) {
            int var = effect.get_fact().get_variable().get_id();
            int value = effect.get_fact().get_value();
            if (value != precondition[var])
                change[var][value][op.get_id()] = 1;
            bool unconditional = effect.get_conditions().empty() && value != precondition[var];
            auto it = is_certain.emplace(var, true).first;
            it->second = it->second && unconditional;
        }
        for (const auto &entry : is_certain)
            if (entry.second && precondition[entry.first] >= 0)
                change[entry.first][precondition[entry.first]][op.get_id()] = -1;
        for (FactProxy fact : op.get_preconditions())
            precondition[fact.get_variable().get_id()] = -1;
    }
    for (size_t var = 0; var < change.size(); ++var) {
        for (size_t value = 0; value < change[var].size(); ++value) {
            if (change[var][value].empty())
                continue;
            StateConstraint constraint {goal[var] == static_cast<int>(value) ? 1.0 : 0.0, INF, {}, {},
                                        static_cast<int>(var), static_cast<int>(value)};
            constraint.effects.assign(change[var][value].begin(), change[var][value].end());
            constraints.push_back(constraint);
        }
    }
}

vector<StateConstraint> create_state_constraints(const TaskProxy &task_proxy) {
    vector<StateConstraint> constraints;
    add_numeric_constraints(task_proxy, constraints);
    size_t num_numeric = constraints.size();
    add_fact_constraints(task_proxy, constraints);
    cout << "Operator counting: " << num_numeric << " numeric constraints, " << constraints.size() - num_numeric
         << " constraints for facts" << endl;
    return constraints;
}
}
