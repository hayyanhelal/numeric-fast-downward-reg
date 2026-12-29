#include "regular_lp.h"

#include "cegar_abstraction.h"
#include "time_memory_budget.h"

#include "../lp/lp_internals.h"
#include "../numeric_landmarks/numeric_lm_cut_landmarks.h"
#include "../utils/timer.h"

#ifdef __GNUG__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wold-style-cast"
#endif
#include <ClpSimplex.hpp>
#include <CoinPackedMatrix.hpp>
#include <CoinPackedVector.hpp>
#include <OsiClpSolverInterface.hpp>
#include <OsiSolverInterface.hpp>
#ifdef __GNUG__
#pragma GCC diagnostic pop
#endif

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <queue>

using namespace std;

namespace regular_heuristic {
static const double INF = numeric_limits<double>::infinity();

RegularLP::RegularLP(const TaskProxy &task_proxy, const vector<StateConstraint> &constraints, const CegarAbstraction *abstraction,
                     lp::LPSolverType solver_type, TimeMemoryBudget &budget)
    : task_proxy(task_proxy), constraints(constraints), abstraction(abstraction), solver_type(solver_type), budget(budget),
      has_basis(false), sink_row(-1), num_lps(0), lp_seconds(0), expected_seconds(0), stopped(false), wait(1), wait_until(0) {
}

RegularLP::~RegularLP() {
}

void RegularLP::build() {
    /*
      Columns: #[a] for every operator, then the flow of every transition between two different abstract states, then one sink for
      every abstract goal state.
      Rows: state constraints; #[a] - flow of its transitions = 0 (>= 0 if a has a self-loop); outflow - inflow + sink of an abstract
      state = [it is the source]; sum of the sinks = 1.
    */
    const int num_ops = task_proxy.get_operators().size();
    solver = lp::create_lp_solver(solver_type);
    has_basis = false;
    solution.clear();
    const double infinity = solver->getInfinity();

    vector<int> rows, cols;
    vector<double> elements;
    auto add = [&](int row, int col, double value) {
        rows.push_back(row);
        cols.push_back(col);
        elements.push_back(value);
    };
    vector<double> row_lower, row_upper, objective;
    for (OperatorProxy op : task_proxy.get_operators())
        objective.push_back(op.get_cost());
    for (const StateConstraint &constraint : constraints) {
        for (const auto &effect : constraint.effects)
            add(row_lower.size(), effect.first, effect.second);
        row_lower.push_back(-infinity);
        row_upper.push_back(infinity);
    }

    if (abstraction) {
        const auto &transitions = abstraction->get_transitions();
        const int num_states = abstraction->get_num_states();
        incoming.assign(num_states, {});
        for (size_t i = 0; i < transitions.size(); ++i)
            if (transitions[i].from != transitions[i].to)
                incoming[transitions[i].to].push_back(i);

        const int first_action_row = row_lower.size();
        for (int op = 0; op < num_ops; ++op) {
            add(row_lower.size(), op, 1);
            row_lower.push_back(0);
            row_upper.push_back(0);
        }
        flow_rows.assign(num_states, -1);
        for (int q = 0; q < num_states; ++q) {
            if (abstraction->is_alive(q)) {
                flow_rows[q] = row_lower.size();
                row_lower.push_back(0);
                row_upper.push_back(0);
            }
        }
        sink_row = row_lower.size();
        row_lower.push_back(1);
        row_upper.push_back(1);

        for (const Transition &t : transitions) {
            if (t.from == t.to) {
                row_upper[first_action_row + t.op] = infinity;
            } else {
                int col = objective.size();
                objective.push_back(0);
                add(first_action_row + t.op, col, -1);
                if (flow_rows[t.from] >= 0)
                    add(flow_rows[t.from], col, 1);
                if (flow_rows[t.to] >= 0)
                    add(flow_rows[t.to], col, -1);
            }
        }
        for (int q = 0; q < num_states; ++q) {
            if (flow_rows[q] >= 0 && abstraction->is_goal(q)) {
                int col = objective.size();
                objective.push_back(0);
                add(flow_rows[q], col, 1);
                add(sink_row, col, 1);
            }
        }
    }

    vector<double> col_lower(objective.size(), 0), col_upper(objective.size(), infinity);
    CoinPackedMatrix matrix(false, rows.data(), cols.data(), elements.data(), elements.size());
    matrix.setDimensions(row_lower.size(), objective.size());
    solver->setObjSense(1);
    solver->loadProblem(matrix, col_lower.data(), col_upper.data(), objective.data(), row_lower.data(), row_upper.data());
}

void RegularLP::release_solver() {
    solver.reset();
}

bool RegularLP::is_optimal() const {
    return solver && solver->isProvenOptimal();
}

void RegularLP::set_state(const State &state, int abstract_state) {
    const double infinity = solver->getInfinity();
    for (size_t r = 0; r < constraints.size(); ++r) {
        const StateConstraint &constraint = constraints[r];
        double value = constraint.get_value(state);
        solver->setRowBounds(r, constraint.lower > -INF ? constraint.lower - value : -infinity,
                             constraint.upper < INF ? constraint.upper - value : infinity);
    }
    for (size_t q = 0; q < flow_rows.size(); ++q) {
        if (flow_rows[q] >= 0) {
            double source = static_cast<int>(q) == abstract_state ? 1 : 0;
            solver->setRowBounds(flow_rows[q], source, source);
        }
    }
}

bool RegularLP::solve(const State &state, int abstract_state, double max_seconds) {
    set_state(state, abstract_state);
    utils::Timer timer;
    OsiClpSolverInterface *clp = max_seconds >= 0 ? dynamic_cast<OsiClpSolverInterface *>(solver.get()) : nullptr;
    if (clp)
        clp->getModelPtr()->setMaximumSeconds(max_seconds);
    if (has_basis)
        solver->resolve();
    else
        solver->initialSolve();
    has_basis = true;
    if (clp)
        clp->getModelPtr()->setMaximumSeconds(-1);
    double seconds = timer();
    stopped = clp && !solver->isProvenOptimal() && seconds >= 0.9 * max_seconds;
    expected_seconds = stopped ? 2 * seconds : seconds;
    lp_seconds += seconds;
    budget.add_seconds(seconds);
    ++num_lps;
    if (!solver->isProvenOptimal())
        return false;

    const double *dual = solver->getRowPrice();
    DualFunction function;
    function.constant = abstraction ? dual[sink_row] : 0;
    function.goal_weight = 0;
    map<int, double> numeric_weights;
    map<int, vector<double>> fact_weights;
    for (size_t r = 0; r < constraints.size(); ++r) {
        const StateConstraint &constraint = constraints[r];
        double bound = dual[r] > 0 ? constraint.lower : constraint.upper;
        if (fabs(dual[r]) < 1e-9 || std::isinf(bound))
            continue;
        function.constant += dual[r] * bound;
        for (const auto &term : constraint.coefficients)
            numeric_weights[term.first] -= dual[r] * term.second;
        if (constraint.fact_var >= 0) {
            vector<double> &weights = fact_weights[constraint.fact_var];
            if (weights.empty())
                weights.resize(task_proxy.get_variables()[constraint.fact_var].get_domain_size(), 0);
            weights[constraint.fact_value] -= dual[r];
        }
    }
    function.numeric_weights.assign(numeric_weights.begin(), numeric_weights.end());
    function.fact_weights.assign(fact_weights.begin(), fact_weights.end());
    if (abstraction) {
        function.abstract_state_weights.assign(flow_rows.size(), 0);
        for (size_t q = 0; q < flow_rows.size(); ++q)
            if (flow_rows[q] >= 0)
                function.abstract_state_weights[q] = dual[flow_rows[q]];
        function.goal_weight = -dual[sink_row];
        for (OperatorProxy op : task_proxy.get_operators())
            function.reduced_costs.push_back(op.get_cost());
        for (size_t r = 0; r < constraints.size(); ++r)
            for (const auto &effect : constraints[r].effects)
                function.reduced_costs[effect.first] -= dual[r] * effect.second;
        complete(function);
    }
    functions.push_back(function);
    return true;
}

bool RegularLP::raise_value(const State &state, int abstract_state, double max_seconds, double &value) {
    stopped = false;
    if (!solve(state, abstract_state, max_seconds))
        return false;
    double new_value = get_value(state, abstract_state);
    if (new_value < value + 0.01) {
        functions.pop_back();
        return false;
    }
    value = max(value, new_value);
    return true;
}

double RegularLP::get_value(const State &state, int abstract_state) const {
    double best = 0;
    for (const DualFunction &function : functions) {
        double value = function.constant + (abstraction ? function.abstract_state_weights[abstract_state] : 0);
        for (const auto &weight : function.numeric_weights)
            value += weight.second * state.nval(weight.first);
        for (const auto &weights : function.fact_weights)
            value += weights.second[state[weights.first].get_value()];
        best = max(best, value);
    }
    return best;
}

void RegularLP::add_goal_distance_function() {
    DualFunction function;
    function.constant = 0;
    function.goal_weight = 0;
    for (OperatorProxy op : task_proxy.get_operators())
        function.reduced_costs.push_back(op.get_cost());
    function.abstract_state_weights.assign(flow_rows.size(), 0);
    complete(function);
    functions.push_back(function);
}

void RegularLP::complete(DualFunction &function) const {
    /*
      For fixed weights of the state constraints, the largest feasible weight of an abstract state is its goal distance with the reduced
      costs of the operators, plus goal_weight. It is computed with Dijkstra's algorithm from the goal states, with the costs
      reduced cost(a) - (weight(q) - weight(q')) of a transition (q, a, q'). They are not negative, because the function is feasible.
    */
    const auto &transitions = abstraction->get_transitions();
    const int num_states = abstraction->get_num_states();
    vector<double> &weights = function.abstract_state_weights;
    vector<double> increase(num_states, INF);
    using Entry = pair<double, int>;
    priority_queue<Entry, vector<Entry>, greater<Entry>> queue;
    for (int q = 0; q < num_states; ++q) {
        if (flow_rows[q] >= 0 && abstraction->is_goal(q)) {
            increase[q] = max(0.0, function.goal_weight - weights[q]);
            queue.emplace(increase[q], q);
        }
    }
    while (!queue.empty()) {
        Entry entry = queue.top();
        queue.pop();
        int to = entry.second;
        if (entry.first > increase[to])
            continue;
        for (int i : incoming[to]) {
            int from = transitions[i].from;
            double cost = max(0.0, function.reduced_costs[transitions[i].op] - weights[from] + weights[to]);
            if (entry.first + cost < increase[from] - 1e-12) {
                increase[from] = entry.first + cost;
                queue.emplace(increase[from], from);
            }
        }
    }
    for (int q = 0; q < num_states; ++q)
        if (increase[q] < INF)
            weights[q] += increase[q];
}

void RegularLP::update_after_refinement(const vector<int> &origin) {
    for (DualFunction &function : functions) {
        vector<double> weights(origin.size());
        for (size_t q = 0; q < origin.size(); ++q)
            weights[q] = function.abstract_state_weights[origin[q]];
        function.abstract_state_weights.swap(weights);
    }
    build();
    for (DualFunction &function : functions)
        complete(function);
}

double RegularLP::solve_exactly(const State &state, int abstract_state,
                                numeric_lm_cut_heuristic::LandmarkCutLandmarks *landmarks) {
    utils::Timer timer;
    vector<CoinPackedVector> cuts;
    if (landmarks) {
        bool dead_end = landmarks->compute_landmarks(
            state, nullptr, [&](const vector<pair<double, int>> &cut, int) {
                // The same operator can be in a cut more than once: one entry with the largest (weakest) coefficient.
                map<int, double> entries;
                for (const auto &op : cut) {
                    auto entry = entries.emplace(op.second, 1. / op.first);
                    if (!entry.second)
                        entry.first->second = max(entry.first->second, 1. / op.first);
                }
                CoinPackedVector row;
                for (const auto &entry : entries)
                    row.insert(entry.first, entry.second);
                cuts.push_back(row);
            });
        if (dead_end)
            return INF;
    }
    set_state(state, abstract_state);
    const int num_rows = solver->getNumRows();
    if (!cuts.empty()) {
        vector<const CoinPackedVectorBase *> rows;
        for (const CoinPackedVector &cut : cuts)
            rows.push_back(&cut);
        vector<double> lower(cuts.size(), 1), upper(cuts.size(), solver->getInfinity());
        solver->addRows(rows.size(), rows.data(), lower.data(), upper.data());
    }
    if (has_basis)
        solver->resolve();
    else
        solver->initialSolve();
    has_basis = true;
    double value = solver->isProvenOptimal() ? solver->getObjValue() : solver->isProvenPrimalInfeasible() ? INF : -1;
    // A copy for get_largest_flow_path, because the solver forgets the solution when rows are deleted.
    if (value >= 0 && value < INF)
        solution.assign(solver->getColSolution(), solver->getColSolution() + solver->getNumCols());
    else
        solution.clear();
    if (!cuts.empty()) {
        vector<int> added(cuts.size());
        for (size_t i = 0; i < cuts.size(); ++i)
            added[i] = num_rows + i;
        solver->deleteRows(added.size(), added.data());
    }
    lp_seconds += timer();
    ++num_lps;
    return value;
}

vector<pair<int, int>> RegularLP::get_largest_flow_path(int abstract_state) const {
    if (solution.empty() && !is_optimal())
        return {};
    const double *values = solution.empty() ? solver->getColSolution() : solution.data();
    const auto &transitions = abstraction->get_transitions();
    int col = task_proxy.get_operators().size();
    vector<vector<pair<double, int>>> outgoing(abstraction->get_num_states());
    for (size_t i = 0; i < transitions.size(); ++i) {
        if (transitions[i].from == transitions[i].to)
            continue;
        double flow = values[col++];
        if (flow > 1e-6)
            outgoing[transitions[i].from].emplace_back(flow, i);
    }
    vector<pair<int, int>> path;
    vector<bool> visited(abstraction->get_num_states(), false);
    int q = abstract_state;
    while (!abstraction->is_goal(q)) {
        visited[q] = true;
        int next = -1;
        double largest = 0;
        for (const auto &entry : outgoing[q]) {
            if (entry.first > largest && !visited[transitions[entry.second].to]) {
                largest = entry.first;
                next = entry.second;
            }
        }
        if (next == -1)
            return {};
        path.emplace_back(transitions[next].op, transitions[next].to);
        q = transitions[next].to;
    }
    return path;
}

bool RegularLP::has_waited_enough() const {
    return budget.get_memory_share() >= wait_until;
}

void RegularLP::update_wait(bool useful, double seconds) {
    wait = useful ? max(1LL, wait / 2) : 2 * wait;
    // At most half of the memory that is left, so that further LPs are tried before the search ends without memory.
    double share = budget.get_memory_share();
    wait_until = share + min(wait * seconds / budget.get_time_limit(), max(0.0, 1 - share) / 2);
}
}
