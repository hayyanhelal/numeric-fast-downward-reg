#include "regular_heuristic.h"

#include "cegar_abstraction.h"

#include "../global_state.h"
#include "../numeric_landmarks/numeric_lm_cut_landmarks.h"
#include "../option_parser.h"
#include "../plugin.h"
#include "../task_tools.h"
#include "../utils/timer.h"

#include <OsiSolverInterface.hpp>
#include <malloc.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

using namespace std;

namespace regular_heuristic {
static const double INF = numeric_limits<double>::infinity();

/*
  The numeric task and the LP need about 2 KB + 3 bytes per numeric variable for each operator. In tasks that would need more than
  this limit, no LPs are used.
*/
static const double MAX_LP_DATA_IN_GB = 2.5;

RegularHeuristic::RegularHeuristic(const Options &opts)
    : Heuristic(opts),
      variant(static_cast<Variant>(opts.get_enum("variant"))),
      initial_states(opts.get<int>("initial_states")),
      initial_seconds(opts.get<double>("initial_seconds")),
      growth(opts.get<double>("growth")),
      solver_type(static_cast<lp::LPSolverType>(opts.get_enum("lpsolver"))),
      budget(opts.get<double>("time_share")),
      has_integer_costs(true),
      evaluation_bound(numeric_limits<ap_float>::infinity()),
      num_evaluations(0),
      num_popped(0),
      num_refinements(0),
      num_useful_refinements(0),
      refinement_interval(1),
      useless_since_refinement(0),
      refinement_seconds(0),
      refinement_seconds_with_lps(0),
      last_refinement_seconds(0),
      expected_refinement_seconds(0) {
}

RegularHeuristic::~RegularHeuristic() {
}

void RegularHeuristic::initialize() {
    verify_no_non_numeric_axioms(task_proxy);
    verify_no_conditional_effects(task_proxy);
    for (OperatorProxy op : task_proxy.get_operators())
        if (fabs(op.get_cost() - round(op.get_cost())) > 1e-9)
            has_integer_costs = false;

    const double num_vars = task_proxy.get_numeric_variables().size();
    const double lp_data_in_gb = 1e-9 * task_proxy.get_operators().size() * (2000 + 3 * num_vars);
    // Without LPs, nothing would be left of REG[1,3] and REG[1,4], so they try it in any case.
    const bool use_lps = variant != Variant::CEGAR_SPT && (solves_lp_per_state() || lp_data_in_gb <= MAX_LP_DATA_IN_GB);
    if (use_lps)
        constraints = create_state_constraints(task_proxy);
    else if (variant != Variant::CEGAR_SPT)
        cout << "No LPs, because their data would need about " << lp_data_in_gb << " GB" << endl;

    const State initial_state = task_proxy.get_initial_state();
    if (uses_counting_lp()) {
        counting_lp.reset(new RegularLP(task_proxy, constraints, nullptr, solver_type, budget));
        if (use_lps) {
            counting_lp->build();
            counting_lp->solve(initial_state, 0, -1);
        }
    }
    if (!has_abstraction())
        return;

    abstraction.reset(new CegarAbstraction(task, initial_states, initial_seconds));
    if (!use_lps || variant == Variant::MAX_1_2)
        return;
    regular_lp.reset(new RegularLP(task_proxy, constraints, abstraction.get(), solver_type, budget));
    regular_lp->build();
    if (solves_lp_per_state()) {
        if (variant == Variant::REG_1_4)
            landmarks.reset(new numeric_lm_cut_heuristic::LandmarkCutLandmarks(
                                task_proxy, false, false, false, false, false, false, 0.000001, 0, false, false));
        return;
    }
    regular_lp->add_goal_distance_function();
    int q = abstraction->get_abstract_state(initial_state);
    if (abstraction->get_goal_distance(q) < INF) {
        // This LP may take minutes in tasks with very many operators.
        double max_seconds = budget.get_guaranteed_share() * budget.get_time_limit() - counting_lp->get_seconds();
        regular_lp->solve(initial_state, q, max(1.0, max_seconds));
    }
}

double RegularHeuristic::round_value(double value) const {
    return has_integer_costs ? ceil(value - 0.01) : max(0.0, value - 0.0001 * max(1.0, value));
}

double RegularHeuristic::get_goal_distance(int abstract_state) const {
    return abstraction ? abstraction->get_goal_distance(abstract_state) : 0;
}

double RegularHeuristic::get_value(const State &state, int abstract_state) const {
    // The functions of the regular LP contain the goal distance.
    double value = 0;
    if (counting_lp)
        value = counting_lp->get_value(state, 0);
    if (!regular_lp)
        value = max(value, get_goal_distance(abstract_state));
    else if (regular_lp->has_flow(abstract_state))
        value = max(value, regular_lp->get_value(state, abstract_state));
    return value;
}

bool RegularHeuristic::is_early_state() const {
    return (num_popped & (num_popped - 1)) == 0;
}

void RegularHeuristic::print_progress() const {
    if (num_evaluations < 1024 || (num_evaluations & (num_evaluations - 1)) != 0)
        return;
    cout << "Regular heuristic: " << num_evaluations << " evaluations, " << num_popped << " states taken from the open list";
    if (counting_lp)
        cout << "; operator counting: " << counting_lp->get_num_lps() << " LPs, " << counting_lp->get_num_functions()
             << " functions, " << counting_lp->get_seconds() << "s";
    if (regular_lp)
        cout << "; regular LP: " << regular_lp->get_num_lps() << " LPs, " << regular_lp->get_num_functions() << " functions, "
             << regular_lp->get_seconds() << "s";
    if (abstraction)
        cout << "; abstraction: " << abstraction->get_num_states() << " states, " << num_useful_refinements << " of "
             << num_refinements << " refinements useful, " << refinement_seconds << "s";
    cout << "; used share of the time " << utils::g_timer() / budget.get_time_limit() << ", of the memory "
         << budget.get_memory_share() << " [t=" << utils::g_timer << "]" << endl;
}

bool RegularHeuristic::refine_abstraction(const State &state, int abstract_state) {
    utils::Timer timer;
    int num_states = abstraction->get_num_states();
    double max_num_states = min<double>(numeric_limits<int>::max(), max(num_states + 1.0, ceil(num_states * growth)));
    vector<pair<int, int>> path;
    if (regular_lp)
        path = regular_lp->get_largest_flow_path(abstract_state);
    vector<int> origin;
    if (abstraction->refine(state, path, static_cast<int>(max_num_states), origin) == 0) {
        refinement_seconds += timer();
        return false;
    }
    ++num_refinements;
    if (regular_lp)
        regular_lp->update_after_refinement(origin);
    double seconds = timer();
    refinement_seconds += seconds;
    budget.add_seconds(seconds);
    return true;
}

bool RegularHeuristic::may_refine(double seconds) {
    /*
      A refinement cannot be stopped. So it may not be expected to take longer than allowed, or longer than the whole run so far. After a
      useless refinement, twice as many states without success are needed before the next one, after a useful one half as many.
    */
    return seconds > expected_refinement_seconds && expected_refinement_seconds <= utils::g_timer()
           && budget.fits_into_memory(growth) && ++useless_since_refinement >= refinement_interval;
}

void RegularHeuristic::update_refinement_interval(bool useful) {
    num_useful_refinements += useful;
    refinement_interval = useful ? max(1LL, refinement_interval / 2) : 2 * refinement_interval;
}

void RegularHeuristic::update_expected_refinement_seconds(double seconds) {
    // The time grows faster than the abstraction: expect the same factor as between the last two refinements.
    double factor = last_refinement_seconds > 0.1 ? seconds / last_refinement_seconds : 0;
    expected_refinement_seconds = max(growth, factor) * seconds;
    last_refinement_seconds = seconds;
}

ap_float RegularHeuristic::compute_new_value(const State &state, int q) {
    /*
      REG[1,2], MAX[1,2], (1) and (2). For a state taken from the open list, in this order, until its value rises:
        1. LP of operator counting,
        2. regular LP (only REG[1,2]),
        3. double the abstraction (REG[1,2]: and solve its LP).
      Each of the two parts (operator counting; abstraction with the regular LP) has half of the guaranteed share of the time.
    */
    double value = get_value(state, q);
    double seconds = regular_lp ? budget.seconds_ahead() : 0;
    if (std::isinf(static_cast<double>(evaluation_bound)))
        return round_value(value);        // a new state
    ++num_popped;
    const double old_value = evaluation_bound;
    if (round_value(value) > old_value)
        return round_value(value);        // goes back into the open list

    // REG[1,2] without LPs is only the abstraction.
    const bool only_abstraction = !regular_lp && variant == Variant::REG_1_2;
    const bool has_two_parts = regular_lp || variant == Variant::MAX_1_2;
    const double share = budget.get_guaranteed_share() / (has_two_parts ? 2 : 1);
    const bool is_early = is_early_state() && !only_abstraction;
    auto is_allowed = [&](double expected_seconds, double own_seconds) {
        double all_seconds = refinement_seconds;
        if (counting_lp)
            all_seconds += counting_lp->get_seconds();
        if (regular_lp)
            all_seconds += regular_lp->get_seconds();
        double early_seconds = is_early ? budget.early_seconds(all_seconds) : 0;
        seconds = max(budget.seconds_ahead(), early_seconds);
        seconds = max(seconds, share * utils::g_timer() - own_seconds);
        return seconds > expected_seconds;
    };
    // The first LPs do not have to wait: useful functions are most valuable at the start.
    auto need_not_wait = [&](const RegularLP &lp, double own_seconds) {
        return lp.has_waited_enough() || (is_early && own_seconds < log2(max(1.0, budget.get_time_limit())));
    };

    // 1. LP of operator counting
    if (counting_lp && counting_lp->is_built() && is_allowed(counting_lp->get_expected_seconds(), counting_lp->get_seconds())
        && need_not_wait(*counting_lp, counting_lp->get_seconds())) {
        double start = utils::g_timer();
        bool useful = counting_lp->raise_value(state, 0, seconds, value) && round_value(value) > old_value;
        counting_lp->update_wait(useful, utils::g_timer() - start);
        if (useful)
            return round_value(value);
    }
    if (!abstraction || (regular_lp && (!regular_lp->has_flow(q) || !regular_lp->is_built())))
        return round_value(value);

    // 2. Regular LP
    auto get_own_seconds = [&]() {return (regular_lp ? regular_lp->get_seconds() : 0) + refinement_seconds; };
    // With a single abstract state, it is the LP of operator counting.
    bool may_refine_now = !regular_lp || abstraction->get_num_states() == 1;
    bool has_useless_lp = false;
    const double start_of_lp = utils::g_timer();
    if (!may_refine_now && is_allowed(regular_lp->get_expected_seconds(), get_own_seconds())
        && need_not_wait(*regular_lp, get_own_seconds())) {
        if (!budget.fits_into_memory(1)) {
            // No further regular LPs: the search gets their memory.
            double living_memory = get_living_memory_in_kb();
            regular_lp->release_solver();
            malloc_trim(0);
            budget.add_own_memory(get_living_memory_in_kb() - living_memory);
            cout << "No memory left for regular LPs with " << abstraction->get_num_states() << " abstract states [t="
                 << utils::g_timer << "]" << endl;
            return round_value(value);
        }
        TimeMemoryBudget::Step step(budget);
        if (regular_lp->raise_value(state, q, seconds, value) && round_value(value) > old_value) {
            regular_lp->update_wait(true, utils::g_timer() - start_of_lp);
            return round_value(value);
        }
        has_useless_lp = true;
        may_refine_now = !regular_lp->was_stopped();
    }

    // 3. Refinement
    if (may_refine_now && is_allowed(expected_refinement_seconds, get_own_seconds()) && may_refine(seconds)) {
        TimeMemoryBudget::Step step(budget);
        useless_since_refinement = 0;
        double start = utils::g_timer();
        if (refine_abstraction(state, q)) {
            q = abstraction->get_abstract_state(state);
            if (get_goal_distance(q) == INF)
                return DEAD_END;
            // The refinement can also raise the value of the old functions.
            value = max(value, get_value(state, q));
            bool useful = round_value(value) > old_value;
            if (!useful && regular_lp && regular_lp->has_flow(q) && is_allowed(0, get_own_seconds()))
                useful = regular_lp->raise_value(state, q, seconds, value) && round_value(value) > old_value;
            update_refinement_interval(useful);
            if (useful && regular_lp) {
                regular_lp->update_wait(true, utils::g_timer() - start_of_lp);
                has_useless_lp = false;
            }
        }
        update_expected_refinement_seconds(utils::g_timer() - start);
    }
    if (has_useless_lp)
        regular_lp->update_wait(false, utils::g_timer() - start_of_lp);
    return round_value(value);
}

ap_float RegularHeuristic::compute_with_lp_per_state(const State &state, int state_id, int q) {
    /*
      REG[1,3] and REG[1,4]: one regular LP for every state taken from the open list, without a limit on their number, and no dual
      functions. If the LP does not raise the value, the abstraction may be doubled for this state, and its LP is solved again.
    */
    const bool is_new = std::isinf(static_cast<double>(evaluation_bound));
    auto known = solved_states.find(state_id);
    const double stored_value = known == solved_states.end() ? 0 : known->second.second;
    if (is_new && num_evaluations > 1)
        return stored_value;              // its LP follows if it is taken from the open list
    num_popped += !is_new;
    const double old_value = is_new ? 0 : static_cast<double>(evaluation_bound);
    if (!is_new && stored_value > old_value)
        return stored_value;
    if (known == solved_states.end() || known->second.first != num_refinements) {
        double value = regular_lp->solve_exactly(state, q, landmarks.get());
        if (value == INF)
            return DEAD_END;
        value = max(old_value, round_value(max(value, 0.0)));
        solved_states[state_id] = make_pair(num_refinements, value);
        if (value > old_value || is_new)
            return value;
    }
    double early_seconds = is_early_state() ? budget.early_seconds(refinement_seconds_with_lps) : 0;
    double seconds = max(budget.seconds_ahead(), early_seconds);
    seconds = max(seconds, budget.get_guaranteed_share() * utils::g_timer() - refinement_seconds_with_lps);
    if (!may_refine(seconds))
        return old_value;

    TimeMemoryBudget::Step step(budget);
    useless_since_refinement = 0;
    double start = utils::g_timer();
    double new_value = old_value;
    if (refine_abstraction(state, q)) {
        q = abstraction->get_abstract_state(state);
        double value = get_goal_distance(q) == INF ? INF : regular_lp->solve_exactly(state, q, landmarks.get());
        if (value == INF)
            return DEAD_END;
        new_value = max(old_value, round_value(value));
        solved_states[state_id] = make_pair(num_refinements, new_value);
        update_refinement_interval(new_value > old_value);
    }
    double used_seconds = utils::g_timer() - start;
    refinement_seconds_with_lps += used_seconds;
    update_expected_refinement_seconds(used_seconds);
    return new_value;
}

ap_float RegularHeuristic::compute_heuristic(const GlobalState &global_state) {
    State state = convert_global_state(global_state);
    int q = abstraction ? abstraction->get_abstract_state(state) : 0;
    if (get_goal_distance(q) == INF)
        return DEAD_END;
    ++num_evaluations;
    print_progress();
    if (solves_lp_per_state())
        return compute_with_lp_per_state(state, global_state.get_id().hash(), q);
    return compute_new_value(state, q);
}

static Heuristic *_parse(OptionParser &parser) {
    parser.document_synopsis(
        "Regular heuristic",
        "Combines a Cartesian abstraction and operator counting in one linear program. Its dual functions are used for many states, and "
        "the time for LPs and refinements follows the space-time tradeoff. The defaults are the settings of all published results.");
    parser.document_property("admissible", "yes");
    parser.document_property("consistent", "no");
    parser.document_property("safe", "yes");
    parser.document_property("preferred operators", "no");
    parser.add_enum_option(
        "variant", {"REG_1_2", "REG_1_3", "REG_1_4", "MAX_1_2", "CEGAR_SPT", "OC_SPT"},
        "REG_1_2: dual functions of the regular LP; REG_1_3 and REG_1_4: one regular LP per state, without and with the landmarks of "
        "LM-cut; CEGAR_SPT: only the abstraction (1); OC_SPT: only operator counting (2); MAX_1_2: maximum of (1) and (2)",
        "REG_1_2");
    parser.add_option<int>(
        "initial_states", "maximal number of abstract states before the search", "500", Bounds("1", "infinity"));
    parser.add_option<double>(
        "initial_seconds", "maximal time for the abstraction before the search", "60", Bounds("0", "infinity"));
    parser.add_option<double>(
        "growth", "factor of the number of abstract states in one refinement", "2", Bounds("1", "infinity"));
    parser.add_option<double>(
        "time_share", "share of the time that LPs and refinements may always use", "0.1", Bounds("0", "1"));
    lp::add_lp_solver_option_to_parser(parser);
    Heuristic::add_options_to_parser(parser);
    Options opts = parser.parse();
    // The value of a state can rise during the search.
    opts.set<bool>("cache_estimates", false);
    if (parser.dry_run())
        return nullptr;
    return new RegularHeuristic(opts);
}

static Plugin<Heuristic> _plugin("regular", _parse);
}
