#include "abstraction.h"

#include "abstract_state.h"
#include "utils.h"

#include "../globals.h"
#include "../task_tools.h"

#include "../utils/logging.h"
#include "../utils/memory.h"

#include "../numeric_pdbs/numeric_helper.h"

#include <algorithm>
#include <cassert>
#include <iostream>
#include <unordered_map>

using namespace std;
using namespace numeric_pdb_helper;

namespace cegar {
struct Flaw {
    // Last concrete and abstract state reached while tracing solution.
    const State concrete_state;
    // TODO: After conversion to smart pointers, store as unique_ptr?
    AbstractState *current_abstract_state;
    // Hypothetical Cartesian set we would have liked to reach.
    const AbstractState desired_abstract_state;
    // Human-readable reason (for diagnostics only).
    std::string reason;

    Flaw(
        State &&concrete_state,
        AbstractState *current_abstract_state,
        AbstractState &&desired_abstract_state)
        : concrete_state(move(concrete_state)),
          current_abstract_state(current_abstract_state),
          desired_abstract_state(move(desired_abstract_state)) {
    }

    vector<Split> get_possible_splits(const NumericTaskProxy &numeric_task_proxy) const {
        vector<Split> splits;
        /*
          For each fact in the concrete state that is not contained in
          the current abstract state (reason: abstract and concrete
          traces diverged) or the desired abstract state (reason:
          unsatisfied precondition or goal), loop over all values of
          the corresponding variable. The values that are in both the
          current and the desired abstract state are the "wanted" ones.
        */
        // g_log << *current_abstract_state << endl;
        // g_log << desired_abstract_state << endl;
        // string out = "";
        // for (FactProxy cur_fact : concrete_state) {
        //     out += to_string(cur_fact.get_variable().get_id()) + "=" + to_string(cur_fact.get_value()) + " ";
        // }
        // g_log << out << endl;
        for (FactProxy cur_fact : concrete_state) {
            VariableProxy var = cur_fact.get_variable();
            if (!numeric_task_proxy.is_derived_numeric_variable(var)
                && !numeric_task_proxy.is_derived_variable(var)) {
                // FDR Flaw (non-derived)
                if (!current_abstract_state->contains(cur_fact) ||
                    !desired_abstract_state.contains(cur_fact)) {
                    assert(current_abstract_state->contains(cur_fact));
                    vector<int> wanted;
                    for (int value = 0; value < var.get_domain_size(); ++value) {
                        FactProxy fact = var.get_fact(value);
                        if (current_abstract_state->contains(fact) &&
                            desired_abstract_state.contains(fact)) {
                            wanted.push_back(value);
                        }
                    }
                    /*
                      Empty if the current and desired abstract states share
                      no value of var. CEGAR's own abstract solutions never
                      give such flaws, but the paths of refine_along can;
                      splitting with no wanted value would crash.
                    */
                    if (!wanted.empty())
                        splits.emplace_back(var.get_id(), move(wanted));
                }
            }
        }
        for (int nvar = 0; nvar < numeric_task_proxy.get_num_numeric_variables(); ++nvar) {
            ap_float wanted_value = numeric_task_proxy.get_numeric_state_value(concrete_state, nvar);
            const Interval &current_interval = current_abstract_state->get_interval(nvar, true);
            const Interval &desired_interval = desired_abstract_state.get_interval(nvar, true);
            // Same for numeric variables (see above).
            if (!current_interval.contains(wanted_value) ||
                !(current_interval && desired_interval).defined())
                continue;
            if (!desired_interval.contains(wanted_value)) {
                ap_float lower_bound = wanted_value < desired_interval.left ? desired_interval.left : current_interval.left;
                ap_float upper_bound = wanted_value > desired_interval.right ? desired_interval.right : current_interval.right;
                Interval wanted_interval = Interval(lower_bound, upper_bound);
                splits.emplace_back(nvar, move(wanted_interval));
            }
        }
        return splits;
    }
};

Abstraction::Abstraction(
    const shared_ptr<AbstractTask> task,
    int max_states,
    double max_time,
    bool use_general_costs,
    PickSplit pick,
    bool debug,
    shared_ptr<const NumericTaskProxy> numeric_task)
    : owned_numeric_task(numeric_task ? move(numeric_task) :
                         make_shared<const NumericTaskProxy>(task, true)),
      numeric_task_proxy(*owned_numeric_task),
      operators_by_variable(numeric_task_proxy),
      max_states(max_states),
      use_general_costs(use_general_costs),
      abstract_search(get_operator_costs(numeric_task_proxy.get_task_proxy()), states),
      split_selector(task, pick),
      timer(max_time),
      init(nullptr),
      deviations(0),
      unmet_preconditions(0),
      unmet_goals(0),
      refinement_hierarchy(numeric_task_proxy),
      debug(debug) {
    assert(max_states >= 1);
    g_log << "Start building abstraction." << endl;
    cout << "Maximum number of states: " << max_states << endl;
    build();
    g_log << "Done building abstraction." << endl;
    cout << "Time for building abstraction: " << timer << endl;

    /* Even if we found a concrete solution, we might have refined in the
       last iteration, so we should update the distances. */
    update_h_and_g_values();

    print_statistics();
}

Abstraction::~Abstraction() {
    for (AbstractState *state : states)
        delete state;
}

bool Abstraction::is_goal(AbstractState *state) const {
    return goals.count(state) == 1;
}

void Abstraction::separate_facts_unreachable_before_goal() {
    cerr << "separate_facts_unreachable_before_goal currently not supported!" << endl;
    utils::exit_with(utils::ExitCode::UNSUPPORTED);
    assert(goals.size() == 1);
    assert(states.size() == 1);
    assert(numeric_task_proxy.get_task_proxy().get_goals().size() == 1);
    FactProxy goal = numeric_task_proxy.get_task_proxy().get_goals()[0];
    unordered_set<FactProxy> reachable_facts = get_relaxed_possible_before(
        numeric_task_proxy.get_task_proxy(), goal);
    for (VariableProxy var : numeric_task_proxy.get_task_proxy().get_variables()) {
        if (!may_keep_refining())
            break;
        int var_id = var.get_id();
        vector<int> unreachable_values;
        for (int value = 0; value < var.get_domain_size(); ++value) {
            FactProxy fact = var.get_fact(value);
            if (reachable_facts.count(fact) == 0)
                unreachable_values.push_back(value);
        }
        if (!unreachable_values.empty()) {
            pair<AbstractState *, AbstractState *> new_states = init->split_fdr(var_id, unreachable_values, operators_by_variable);
            refine(init, new_states.first, new_states.second);
        }
    }
    goals.clear();
    goals.insert(states.begin(), states.end());
}

void Abstraction::create_trivial_abstraction() {
    init = AbstractState::get_trivial_abstract_state(
        numeric_task_proxy, refinement_hierarchy.get_root());
    goals.insert(init);
    states.insert(init);
}

bool Abstraction::may_keep_refining() const {
    /* TODO: Think about whether we really want to go to the memory limit.
       Without doing so, the algorithm would be more deterministic. */
    return utils::extra_memory_padding_is_reserved() &&
           get_num_states() < max_states &&
           !timer.is_expired();
}

void Abstraction::build() {
    create_trivial_abstraction();
    /*
      For landmark tasks we have to map all states in which the
      landmark might have been achieved to arbitrary abstract goal
      states. For the other types of subtasks our method won't find
      unreachable facts, but calling it unconditionally for subtasks
      with one goal doesn't hurt and simplifies the implementation.
    */
    // if (numeric_task_proxy.get_goals().size() == 1) {
    //     separate_facts_unreachable_before_goal();
    // }
    bool found_concrete_solution = false;
    while (may_keep_refining()) {
        bool found_abstract_solution = abstract_search.find_solution(init, goals);
        if (!found_abstract_solution) {
            cout << "Abstract problem is unsolvable!" << endl;
            break;
        }
        unique_ptr<Flaw> flaw = find_flaw(abstract_search.get_solution());
        if (!flaw) {
            found_concrete_solution = true;
            break;
        }
        AbstractState *abstract_state = flaw->current_abstract_state;
        vector<Split> splits = flaw->get_possible_splits(numeric_task_proxy);
        if (splits.empty()) {
            /*
              The concrete trace fails but no variable separates the
              concrete state from the desired abstract state (e.g. the
              failing condition is only visible through a derived
              variable). Stopping here keeps the abstraction sound
              (it is merely coarser), whereas picking from an empty
              list crashes.
            */
            cout << "WARNING: CEGAR flaw without possible split, "
                 << "stopping refinement." << endl;
            cout << "  reason: " << flaw->reason << endl;
            cout << "  current abstract state: " << *abstract_state << endl;
            cout << "  desired abstract state: " << flaw->desired_abstract_state << endl;
            cout << "  concrete facts:";
            for (FactProxy fact : flaw->concrete_state) {
                VariableProxy var = fact.get_variable();
                cout << endl << "    " << var.get_id() << "=" << fact.get_value()
                     << " [" << fact.get_name() << "]"
                     << (numeric_task_proxy.is_derived_numeric_variable(var) ? " (derived numeric)" : "")
                     << (numeric_task_proxy.is_derived_variable(var) ? " (derived)" : "");
            }
            cout << endl << "  concrete numeric values:";
            for (int nvar = 0; nvar < numeric_task_proxy.get_num_numeric_variables(); ++nvar)
                cout << endl << "    " << nvar << "=" << numeric_task_proxy.get_numeric_state_value(flaw->concrete_state, nvar)
                     << " [" << numeric_task_proxy.get_numeric_variable_name(nvar) << "]";
            cout << endl;
            break;
        }
        const Split &split = split_selector.pick_split(*abstract_state, splits);

        // FDR split refinement
        pair<AbstractState *, AbstractState *> new_states;
        if (split.is_numeric()) {
            if (debug)
                cout << "Refine " << *abstract_state << " for num " << split.var_id << "=" << split.numeric_values << endl;
            new_states = abstract_state->split_numeric(split.var_id, split.numeric_values, operators_by_variable);
        } else {
            if (debug)
                cout << "Refine " << *abstract_state << " for fdr " << split.var_id << "=" << split.values << endl;
            new_states = abstract_state->split_fdr(split.var_id, split.values, operators_by_variable);
        }
        if (debug) {
            cout << "Created states:" << endl;
            cout << " -> " << *new_states.first << endl;
            cout << " -> " << *new_states.second << endl;
        }
        refine(abstract_state, new_states.first, new_states.second);
    }
    cout << "Concrete solution found: " << found_concrete_solution << endl;
}

void Abstraction::refine(AbstractState *state, AbstractState *new_state1, AbstractState *new_state2) {
    // refinement_hierarchy.dump();
    // pair<AbstractState *, AbstractState *> new_states = state->split(var, wanted);

    // refinement_hierarchy.dump();
    // cout << refinement_hierarchy.get_node(numeric_task_proxy.get_task_proxy().get_initial_state()) << endl;
    // exit(0);

    last_refined_id = state->get_node()->get_abstract_state_id();
    last_new_states = make_pair(new_state1, new_state2);
    states.erase(state);
    states.insert(new_state1);
    states.insert(new_state2);

    /* When the search starts from the abstract initial state, v2 is never
       the new initial state and v1 is never a goal state. Online refinement
       (refine_from_state) starts from other states, so the new initial state
       is the one that contains the concrete initial state. */
    if (state == init) {
        State concrete_init = numeric_task_proxy.get_task_proxy().get_initial_state();
        init = new_state1->includes(concrete_init) ? new_state1 : new_state2;
        assert(init->includes(concrete_init));
        if (debug)
            cout << "New init state: " << *init << endl;
    }
    if (is_goal(state)) {
        goals.erase(state);
        goals.insert(new_state2);
        if (debug)
            cout << "New/additional goal state: " << *new_state2 << endl;
    }

    int num_states = get_num_states();
    if (num_states % 1000 == 0) {
        g_log << "Abstract states: " << num_states << "/" << max_states << endl;
        g_log << "Current h-value of initial state: " << get_h_value_of_initial_state() << endl;
    }

    delete state;
}

unique_ptr<Flaw> Abstraction::find_flaw(const Solution &solution) {
    const TaskProxy &task_proxy = numeric_task_proxy.get_task_proxy();
    // TODO: Check that for the initial state the axioms are evaluated!
    return find_flaw_from(solution, init, task_proxy.get_initial_state());
}

unique_ptr<Flaw> Abstraction::find_flaw_from(const Solution &solution,
                                             AbstractState *start_abstract_state,
                                             State start_concrete_state) {
    if (debug)
        cout << endl << "Check solution:" << endl;

    const TaskProxy &task_proxy = numeric_task_proxy.get_task_proxy();
    AbstractState *abstract_state = start_abstract_state;
    State concrete_state = move(start_concrete_state);
    assert(abstract_state->includes(concrete_state));

    if (debug)
        cout << "  Initial abstract state: " << *abstract_state << endl;

    for (const Arc &step : solution) {
        if (!utils::extra_memory_padding_is_reserved())
            break;
        OperatorProxy op = task_proxy.get_operators()[step.op_id];
        NumericOperatorProxy numeric_op = numeric_task_proxy.get_operators()[step.op_id];
        AbstractState *next_abstract_state = step.target;
        if (is_applicable(op, concrete_state)) {
            if (debug)
                cout << "  Move to " << *next_abstract_state << " with "
                     << op.get_name() << endl;
            State next_concrete_state = concrete_state.get_successor(op);
            if (!next_abstract_state->includes(next_concrete_state)) {
                if (debug)
                    cout << "  Paths deviate." << endl;
                ++deviations;
                unique_ptr<Flaw> flaw = utils::make_unique_ptr<Flaw>(
                    move(concrete_state),
                    abstract_state,
                    next_abstract_state->regress(op, numeric_op));     // TODO: regression issue
                flaw->reason = "paths deviate after " + op.get_name();
                return flaw;
            }
            abstract_state = next_abstract_state;
            concrete_state = move(next_concrete_state);
        } else {
            if (debug)
                cout << "  Operator not applicable: " << op.get_name() << endl;
            ++unmet_preconditions;
            unique_ptr<Flaw> flaw = utils::make_unique_ptr<Flaw>(
                move(concrete_state),
                abstract_state,
                AbstractState::get_abstract_state(
                    numeric_task_proxy,
                    op.get_preconditions(),
                    numeric_op.get_numeric_preconditions()));
            flaw->reason = "precondition of " + op.get_name() + " not satisfied";
            return flaw;
        }
    }
    assert(is_goal(abstract_state));
    if (is_goal_state(task_proxy, concrete_state)) {
        // We found a concrete solution.
        return nullptr;
    } else {
        if (debug)
            cout << "  Goal test failed." << endl;
        ++unmet_goals;
        unique_ptr<Flaw> flaw = utils::make_unique_ptr<Flaw>(
            move(concrete_state),
            abstract_state,
            AbstractState::get_abstract_state(
                numeric_task_proxy,
                numeric_task_proxy.get_propositional_goals(),
                numeric_task_proxy.get_numeric_goals()));
        flaw->reason = "goal not satisfied";
        return flaw;
    }
}

Abstraction::StateRefinement Abstraction::refine_from_state(
    const State &concrete_state, AbstractState *abstract_state, int max_num_states) {
    if (get_num_states() >= max_num_states)
        return StateRefinement::LIMIT;
    assert(abstract_state->includes(concrete_state));
    if (!abstract_search.find_solution(abstract_state, goals))
        return StateRefinement::NO_ABSTRACT_PLAN;
    unique_ptr<Flaw> flaw = find_flaw_from(
        abstract_search.get_solution(), abstract_state, concrete_state);
    if (!flaw)
        return StateRefinement::CONCRETE_PLAN;
    return refine_flaw(*flaw) ? StateRefinement::REFINED : StateRefinement::NO_SPLIT;
}

Abstraction::StateRefinement Abstraction::refine_along(
    const State &concrete_state, AbstractState *abstract_state, const Solution &path,
    int max_num_states) {
    if (get_num_states() >= max_num_states)
        return StateRefinement::LIMIT;
    assert(abstract_state->includes(concrete_state));
    unique_ptr<Flaw> flaw = find_flaw_from(path, abstract_state, concrete_state);
    if (!flaw)
        return StateRefinement::CONCRETE_PLAN;
    return refine_flaw(*flaw) ? StateRefinement::REFINED : StateRefinement::NO_SPLIT;
}

bool Abstraction::refine_flaw(Flaw &flaw_ref) {
    Flaw *flaw = &flaw_ref;
    AbstractState *abstract_state = flaw->current_abstract_state;
    vector<Split> splits = flaw->get_possible_splits(numeric_task_proxy);
    if (splits.empty())
        return false;
    const Split &split = split_selector.pick_split(*abstract_state, splits);
    pair<AbstractState *, AbstractState *> new_states;
    if (split.is_numeric())
        new_states = abstract_state->split_numeric(split.var_id, split.numeric_values, operators_by_variable);
    else
        new_states = abstract_state->split_fdr(split.var_id, split.values, operators_by_variable);
    refine(abstract_state, new_states.first, new_states.second);
    return true;
}

void Abstraction::update_h_and_g_values() {
    abstract_search.backwards_dijkstra(goals);
    for (AbstractState *state : states) {
        state->set_h_value(state->get_search_info().get_g_value());
    }
    // Update g values.
    // TODO: updating h values overwrites g values. Find better solution.
    abstract_search.forward_dijkstra(init);
}

int Abstraction::get_h_value_of_initial_state() const {
    return init->get_h_value();
}

vector<int> Abstraction::get_saturated_costs() {
    const int num_ops = numeric_task_proxy.get_operators().size();
    // Use value greater than -INF to avoid arithmetic difficulties.
    const int min_cost = use_general_costs ? -INF : 0;
    vector<int> saturated_costs(num_ops, min_cost);
    for (AbstractState *state : states) {
        const int g = state->get_search_info().get_g_value();
        const int h = state->get_h_value();

        /*
          No need to maintain goal distances of unreachable (g == INF)
          and dead end states (h == INF).

          Note that the "succ_h == INF" test below is sufficient for
          ignoring dead end states. The "h == INF" test is a speed
          optimization.
        */
        if (g == INF || h == INF)
            continue;

        for (const Arc &arc: state->get_outgoing_arcs()) {
            int op_id = arc.op_id;
            AbstractState *successor = arc.target;
            const int succ_h = successor->get_h_value();

            if (succ_h == INF)
                continue;

            int needed = h - succ_h;
            saturated_costs[op_id] = max(saturated_costs[op_id], needed);
        }

        if (use_general_costs) {
            /* To prevent negative cost cycles, all operators inducing
               self-loops must have non-negative costs. */
            for (int op_id : state->get_loops()) {
                saturated_costs[op_id] = max(saturated_costs[op_id], 0);
            }
        }
    }
    return saturated_costs;
}

void Abstraction::print_statistics() {
    int total_incoming_arcs = 0;
    int total_outgoing_arcs = 0;
    int total_loops = 0;
    int dead_ends = 0;
    for (AbstractState *state : states) {
        if (state->get_h_value() == INF)
            ++dead_ends;
        const Arcs &incoming_arcs = state->get_incoming_arcs();
        const Arcs &outgoing_arcs = state->get_outgoing_arcs();
        const Loops &loops = state->get_loops();
        total_incoming_arcs += incoming_arcs.size();
        total_outgoing_arcs += outgoing_arcs.size();
        total_loops += loops.size();
    }
    assert(total_outgoing_arcs == total_incoming_arcs);

    int total_cost = 0;
    for (const auto &op : numeric_task_proxy.get_operators())
        total_cost += op.get_cost();

    cout << "Total operator cost: " << total_cost << endl;
    cout << "States: " << get_num_states() << endl;
    cout << "Dead ends: " << dead_ends << endl;
    cout << "Init h: " << get_h_value_of_initial_state() << endl;

    cout << "Transitions: " << total_incoming_arcs << endl;
    cout << "Self-loops: " << total_loops << endl;

    cout << "Deviations: " << deviations << endl;
    cout << "Unmet preconditions: " << unmet_preconditions << endl;
    cout << "Unmet goals: " << unmet_goals << endl;
    cout << endl;
}
}
