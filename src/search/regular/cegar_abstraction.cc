#include "cegar_abstraction.h"

#include "../cegar/abstract_state.h"
#include "../cegar/abstraction.h"

#include "../numeric_pdbs/numeric_helper.h"
#include "../task_proxy.h"

#include "../utils/memory.h"

#include <algorithm>
#include <cassert>
#include <deque>
#include <functional>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>

using namespace std;

namespace regular_heuristic {
// See cegar/additive_cartesian_heuristic.cc.
static const int memory_padding_in_mb = 75;

/*
  The numeric CEGAR supports effects that add or assign constants and linear
  conditions; it aborts otherwise. Check this up front so that we can fall back
  to the trivial abstraction (one abstract state with a self-loop for every
  action), with which the regular LP equals plain operator counting. Non-integer numbers
  are supported if they can be scaled to integers (NumericTaskProxy).
*/
static bool cegar_supports_task(
    const shared_ptr<AbstractTask> &task, string &reason,
    shared_ptr<const numeric_pdb_helper::NumericTaskProxy> &numeric_task) {
    TaskProxy task_proxy(*task);
    NumericVariablesProxy num_vars = task_proxy.get_numeric_variables();
    struct Definition {
        int left = -1;
        int right = -1;
        cal_operator op = cal_operator::sum;
    };
    vector<Definition> definitions(num_vars.size());
    for (AssignmentAxiomProxy ax : task_proxy.get_assignment_axioms()) {
        Definition &d = definitions[ax.get_assignment_variable().get_id()];
        d.left = ax.get_left_variable().get_id();
        d.right = ax.get_right_variable().get_id();
        d.op = ax.get_arithmetic_operator_type();
    }
    // A derived variable is constant if all leaves of its expression are constants.
    vector<int> constant_cache(num_vars.size(), -1); // -1 unknown, 0 no, 1 yes
    function<bool(int)> is_constant = [&](int var) -> bool {
        if (constant_cache[var] == -1) {
            numType type = num_vars[var].get_var_type();
            const Definition &d = definitions[var];
            constant_cache[var] =
                type == constant ||
                (type == derived && d.left >= 0 && is_constant(d.left) && is_constant(d.right));
        }
        return constant_cache[var] == 1;
    };

    string assignment_effect;
    for (OperatorProxy op : task_proxy.get_operators()) {
        for (const AssEffectProxy &eff : op.get_ass_effects()) {
            int lhs = eff.get_assignment().get_affected_variable().get_id();
            if (num_vars[lhs].get_var_type() == instrumentation)
                continue;
            if (!is_constant(eff.get_assignment().get_assigned_variable().get_id())) {
                reason = "effect of " + op.get_name() + " is not a constant";
                return false;
            }
            f_operator type = eff.get_assignment().get_assigment_operator_type();
            if (type == assign) {
                assignment_effect = op.get_name();
            } else if (type != increase && type != decrease) {
                reason = "effect of " + op.get_name() + " is not linear";
                return false;
            }
        }
    }

    /*
      For a condition over several variables, CEGAR introduces an auxiliary
      variable (see NumericTaskProxy::parse_arithmetic_expression). It does not
      support them together with actions that assign variables.
    */
    unordered_map<int, ComparisonAxiomProxy> comparisons;
    for (ComparisonAxiomProxy ax : task_proxy.get_comparison_axioms())
        comparisons.emplace(ax.get_true_fact().get_variable().get_id(), ax);
    bool linear = true;
    bool several_variables = false;
    vector<bool> checked(num_vars.size(), false);
    function<void(int)> check_expression = [&](int var) {
        const Definition &d = definitions[var];
        if (checked[var] || is_constant(var) || num_vars[var].get_var_type() != derived)
            return;
        checked[var] = true;
        bool left = is_constant(d.left), right = is_constant(d.right);
        if (!left && !right)
            several_variables = true;
        if ((d.op == cal_operator::mult && !left && !right) ||
            (d.op == cal_operator::divi && !right))
            linear = false;
        check_expression(d.left);
        check_expression(d.right);
    };
    auto check_condition = [&](const FactProxy &fact) {
        auto it = comparisons.find(fact.get_variable().get_id());
        if (it == comparisons.end())
            return;
        int left = it->second.get_left_variable().get_id();
        int right = it->second.get_right_variable().get_id();
        if (!is_constant(left) && !is_constant(right))
            several_variables = true;
        if (it->second.get_comparison_operator_type() == comp_operator::ue)
            linear = false;
        check_expression(left);
        check_expression(right);
    };
    for (OperatorProxy op : task_proxy.get_operators())
        for (FactProxy fact : op.get_preconditions())
            check_condition(fact);
    for (FactProxy fact : task_proxy.get_goals())
        check_condition(fact);
    for (OperatorProxy ax : task_proxy.get_axioms())
        for (FactProxy fact : ax.get_preconditions())
            check_condition(fact);
    if (!linear) {
        reason = "a numeric condition is not linear";
        return false;
    }
    if (several_variables && !assignment_effect.empty()) {
        reason = "condition over several variables, and " + assignment_effect +
            " has an assignment effect";
        return false;
    }

    auto proxy = make_shared<const numeric_pdb_helper::NumericTaskProxy>(task, true);
    if (!proxy->can_be_scaled()) {
        reason = "the numbers cannot be scaled to integers";
        return false;
    }
    numeric_task = move(proxy);
    return true;
}

CegarAbstraction::CegarAbstraction(const shared_ptr<AbstractTask> &task, int max_states, double max_time)
    : task(task), num_states(0) {
    TaskProxy task_proxy(*task);
    string reason;
    shared_ptr<const numeric_pdb_helper::NumericTaskProxy> numeric_task;
    if (cegar_supports_task(task, reason, numeric_task)) {
        // CEGAR stops refining immediately if no memory padding is reserved.
        utils::reserve_extra_memory_padding(memory_padding_in_mb);
        cegar_abstraction = utils::make_unique_ptr<cegar::Abstraction>(
            task, max_states, max_time, false, cegar::PickSplit::MIN_UNWANTED, false, move(numeric_task));
        if (utils::extra_memory_padding_is_reserved())
            utils::release_extra_memory_padding();
        extract();
    } else {
        cout << "Warning: abstraction with one state, because CEGAR does not support this task: " << reason << endl;
        num_states = 1;
        vector<Transition> loops;
        for (OperatorProxy op : task_proxy.get_operators())
            loops.push_back({0, op.get_id(), 0});
        finalize(move(loops), {0}, 0);
    }
    compute_goal_distances();
    cout << "Abstraction: " << num_states << " states, " << transitions.size() << " transitions" << endl;
}

CegarAbstraction::~CegarAbstraction() {
}

void CegarAbstraction::extract() {
    /*
      Number the abstract states and tag the leaves of the hierarchy. The states
      are kept in a set of pointers, so they are sorted by their creation first:
      otherwise their numbers would depend on memory addresses.
    */
    abstract_states.assign(cegar_abstraction->get_states().begin(),
                           cegar_abstraction->get_states().end());
    sort(abstract_states.begin(), abstract_states.end(),
         [](const cegar::AbstractState *a, const cegar::AbstractState *b) {
             return a->get_creation_id() < b->get_creation_id();
         });
    num_states = static_cast<int>(abstract_states.size());
    size_t num_transitions = 0;
    for (int id = 0; id < num_states; ++id) {
        cegar::AbstractState *state = abstract_states[id];
        state->get_node()->set_abstract_state_id(id);
        num_transitions += state->get_outgoing_arcs().size() + state->get_loops().size();
    }
    auto id_of = [](const cegar::AbstractState *state) {
        return state->get_node()->get_abstract_state_id();
    };
    int initial_abstract_state = id_of(cegar_abstraction->get_initial_state());
    vector<int> goal_states;
    for (cegar::AbstractState *state : cegar_abstraction->get_goals())
        goal_states.push_back(id_of(state));
    sort(goal_states.begin(), goal_states.end());
    vector<Transition> all_transitions;
    all_transitions.reserve(num_transitions);
    for (cegar::AbstractState *state : abstract_states) {
        int from = id_of(state);
        for (const cegar::Arc &arc : state->get_outgoing_arcs())
            all_transitions.push_back({from, arc.op_id, id_of(arc.target)});
        for (int op_id : state->get_loops())
            all_transitions.push_back({from, op_id, from});
    }
    finalize(move(all_transitions), goal_states, initial_abstract_state);
}

void CegarAbstraction::finalize(vector<Transition> &&all_transitions, const vector<int> &goal_states,
                                int initial_abstract_state) {
    goal.assign(num_states, false);
    for (int q : goal_states)
        goal[q] = true;

    vector<vector<int>> succ(num_states), pred(num_states);
    for (const Transition &t : all_transitions) {
        if (t.from == t.to)
            continue;
        succ[t.from].push_back(t.to);
        pred[t.to].push_back(t.from);
    }

    auto bfs = [&](const vector<int> &sources, const vector<vector<int>> &adj) {
        vector<bool> reached(num_states, false);
        deque<int> queue;
        for (int q : sources) {
            if (q >= 0 && !reached[q]) {
                reached[q] = true;
                queue.push_back(q);
            }
        }
        while (!queue.empty()) {
            int q = queue.front();
            queue.pop_front();
            for (int r : adj[q]) {
                if (!reached[r]) {
                    reached[r] = true;
                    queue.push_back(r);
                }
            }
        }
        return reached;
    };

    /*
      Every abstract state on a walk from [S] for a reachable S is reachable
      from [S_init], so we can drop all other states. States that cannot
      reach a goal state are useless for the flow as well.
    */
    vector<bool> forward = bfs({initial_abstract_state}, succ);
    vector<bool> backward = bfs(goal_states, pred);
    alive.assign(num_states, false);
    for (int q = 0; q < num_states; ++q)
        alive[q] = forward[q] && backward[q];

    transitions.clear();
    for (const Transition &t : all_transitions) {
        if (alive[t.from] && alive[t.to])
            transitions.push_back(t);
    }
}

void CegarAbstraction::compute_goal_distances() {
    const double INF = numeric_limits<double>::infinity();
    vector<double> cost;
    for (OperatorProxy op : TaskProxy(*task).get_operators())
        cost.push_back(op.get_cost());
    vector<vector<int>> incoming(num_states);
    for (size_t i = 0; i < transitions.size(); ++i)
        if (transitions[i].from != transitions[i].to)
            incoming[transitions[i].to].push_back(i);
    goal_distances.assign(num_states, INF);
    using Entry = pair<double, int>;
    priority_queue<Entry, vector<Entry>, greater<Entry>> queue;
    for (int q = 0; q < num_states; ++q) {
        if (is_goal(q)) {
            goal_distances[q] = 0;
            queue.emplace(0, q);
        }
    }
    while (!queue.empty()) {
        Entry entry = queue.top();
        queue.pop();
        if (entry.first > goal_distances[entry.second])
            continue;
        for (int i : incoming[entry.second]) {
            double d = entry.first + cost[transitions[i].op];
            if (d < goal_distances[transitions[i].from]) {
                goal_distances[transitions[i].from] = d;
                queue.emplace(d, transitions[i].from);
            }
        }
    }
}

int CegarAbstraction::get_abstract_state(const State &state) const {
    if (!cegar_abstraction)
        return 0;
    return cegar_abstraction->get_hierarchy().get_node(state)->get_abstract_state_id();
}

int CegarAbstraction::refine(
    const State &state, const vector<pair<int, int>> &path, int max_num_states, vector<int> &origin) {
    if (!cegar_abstraction)
        return 0;
    cegar::Solution solution;
    for (const pair<int, int> &step : path)
        solution.emplace_back(step.first, abstract_states.at(step.second));
    // origin_of[id]: abstract state before this call. During the batch, the first part of a
    // split state keeps its id and the second part gets a new one.
    vector<int> origin_of(num_states);
    for (int q = 0; q < num_states; ++q)
        origin_of[q] = q;
    using Result = cegar::Abstraction::StateRefinement;
    utils::reserve_extra_memory_padding(memory_padding_in_mb);
    int made = 0;
    while (num_states < max_num_states) {
        cegar::AbstractState *abstract_state = abstract_states[get_abstract_state(state)];
        Result result = Result::NO_SPLIT;
        if (made == 0 && !solution.empty())
            result = cegar_abstraction->refine_along(state, abstract_state, solution, max_num_states);
        if (result != Result::REFINED)
            result = cegar_abstraction->refine_from_state(state, abstract_state, max_num_states);
        if (result != Result::REFINED)
            break;
        ++made;
        int id = cegar_abstraction->get_last_refined_id();
        const auto &parts = cegar_abstraction->get_last_new_states();
        abstract_states[id] = parts.first;
        parts.first->get_node()->set_abstract_state_id(id);
        abstract_states.push_back(parts.second);
        parts.second->get_node()->set_abstract_state_id(num_states++);
        origin_of.push_back(origin_of[id]);
    }
    if (utils::extra_memory_padding_is_reserved())
        utils::release_extra_memory_padding();
    if (made > 0) {
        unordered_map<const cegar::AbstractState *, int> origin_of_state;
        for (int q = 0; q < num_states; ++q)
            origin_of_state[abstract_states[q]] = origin_of[q];
        extract();
        compute_goal_distances();
        origin.clear();
        for (const cegar::AbstractState *abstract_state : abstract_states)
            origin.push_back(origin_of_state.at(abstract_state));
    }
    return made;
}
}
