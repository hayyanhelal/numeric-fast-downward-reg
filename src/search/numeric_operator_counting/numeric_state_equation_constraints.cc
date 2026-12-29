#include "numeric_state_equation_constraints.h"

#include "../globals.h"
#include "../option_parser.h"
#include "../plugin.h"
#include "../task_tools.h"

#include "../lp/lp_solver.h"

#include "../utils/markup.h"

#include <cmath>
#include <iostream>

using namespace std;
using namespace numeric_helper;

namespace operator_counting {


    void NumericStateEquationConstraints::add_numeric_goals_constraints(std::vector<lp::LPConstraint> &constraints, double infinity){
        for (size_t id_goal = 0; id_goal < numeric_task.get_n_numeric_goals(); ++id_goal) {
            list<int> goals = numeric_task.get_numeric_goals(id_goal);
            if (goals.empty()) continue; // this is not a numeric goal
            for (int id_n_con : goals){
                const LinearNumericCondition& lnc = numeric_task.get_condition(id_n_con);
                bool sound = true;
                for (size_t n_id = 0; n_id < numeric_task.get_n_numeric_variables(); ++n_id)
                    if (non_simple_variable[n_id] && fabs(lnc.coefficients[n_id]) > precision)
                        sound = false;
                if (!sound)
                    continue;
                lp::LPConstraint constraint(-infinity, infinity);
                for (size_t op_id = 0; op_id < numeric_task.get_n_actions(); ++op_id){
                    for (size_t n_id = 0; n_id < numeric_task.get_n_numeric_variables(); ++n_id){
                        constraint.insert(op_id, lnc.coefficients[n_id]*numeric_task.get_action_eff_list(op_id)[n_id]);
                    }
                }
                if (!constraint.empty()) {
                    index_constraints_goals[id_n_con] = constraints.size();
                    constraints.push_back(constraint);
                }
            }
        }
    }
    
    void NumericStateEquationConstraints::add_bounds_numeric_variables(std::vector<lp::LPConstraint> &constraints, double infinity){

        for (size_t n_id = 0; n_id < numeric_task.get_n_numeric_variables(); ++n_id){
            if (non_simple_variable[n_id])
                continue;
            lp::LPConstraint constraint(-infinity, infinity);
            for (size_t op_id = 0; op_id < numeric_task.get_n_actions(); ++op_id){
                constraint.insert(op_id, numeric_task.get_action_eff_list(op_id)[n_id]);
            }
            
            if (!constraint.empty()) {
                index_constraints_variables[n_id] = constraints.size();
                constraints.push_back(constraint);
            }
        }
    }
    
void NumericStateEquationConstraints::initialize_constraints(
    const shared_ptr<AbstractTask> task, vector<lp::LPConstraint> &constraints,
    double infinity) {

    TaskProxy task_proxy(*task);
    verify_no_conditional_effects(task_proxy);
    numeric_task = NumericTaskProxy(task_proxy, false, true, epsilon, precision, infinity);
    
    /*
      eff_list only holds unconditional additive constant effects. A variable
      that some action assigns, changes linearly or changes conditionally may
      evolve differently from the state equation, so constraints over it can
      cut off real plans (e.g. zenotravel: refuel assigns the capacity, and
      fuel >= 0 then limited the total flying to the initial fuel).
    */
    non_simple_variable.assign(numeric_task.get_n_numeric_variables(), false);
    int num_non_simple = 0;
    for (size_t op_id = 0; op_id < numeric_task.get_n_actions(); ++op_id) {
        vector<int> vars = numeric_task.get_action_linear_lhs(op_id);
        for (const auto &eff : numeric_task.get_action_conditional_eff_list(op_id))
            vars.push_back(eff.first);
        const vector<bool> &is_assignment = numeric_task.get_action_is_assignment(op_id);
        for (size_t n_id = 0; n_id < is_assignment.size(); ++n_id)
            if (is_assignment[n_id])
                vars.push_back(n_id);
        for (int var : vars) {
            if (var >= 0 && !non_simple_variable[var]) {
                non_simple_variable[var] = true;
                ++num_non_simple;
            }
        }
    }
    if (num_non_simple > 0)
        cout << "numeric state equation: ignoring " << num_non_simple
             << " variable(s) with non-additive effects" << endl;

    index_constraints_variables.assign(
        numeric_task.get_n_numeric_variables(), -1);
    index_constraints_goals.assign(numeric_task.get_n_conditions(), -1);
    add_numeric_goals_constraints(constraints,infinity);
    add_bounds_numeric_variables(constraints,infinity);
}

bool NumericStateEquationConstraints::update_constraints(const State &state,
                                                  lp::LPSolver &lp_solver) {
    
    for (size_t id_goal = 0; id_goal < numeric_task.get_n_numeric_goals(); ++id_goal) {
        list<int> goals = numeric_task.get_numeric_goals(id_goal);
        if (goals.empty()) continue; // this is not a numeric goal
        for (int id_n_con : goals){
            const LinearNumericCondition& lnc = numeric_task.get_condition(id_n_con);
            int goal_index = index_constraints_goals[id_n_con];
            if (goal_index < 0)
                continue;
            //cout << lnc << endl;
            /*
              The goal lnc(s') >= 0 must hold in the final state s' = s + sum_a #a eff(a),
              i.e. sum_a (coeff . eff(a)) #a >= -constant - coeff . s (+ epsilon).
              (Previously small_m was added here, which cancelled the bound.)
            */
            double lower_bound = -lnc.constant + numeric_task.get_epsilon(id_n_con);
            for (size_t n_id = 0; n_id < numeric_task.get_n_numeric_variables(); ++n_id){
                int id_num = numeric_task.get_numeric_variable(n_id).id_abstract_task;
                //cout << "\t" << n_id << " " << lnc.coefficients[n_id] << " " << state.nval(id_num) << endl;
                lower_bound -= (lnc.coefficients[n_id]*state.nval(id_num));
            }
            /*
              A goal condition that already holds keeps its constraint: it must still hold
              in the final state. (Previously the constraint was dropped here, so the
              value was admissible but too low.)
            */
            if (lower_bound <= precision)
                lower_bound = min(lower_bound, 0.0);
            lp_solver.set_constraint_lower_bound(goal_index, lower_bound);
        }
    }
    
    for (size_t n_id = 0; n_id < numeric_task.get_n_numeric_variables(); ++n_id){
        int var_index = index_constraints_variables[n_id];
        if (var_index < 0)
            continue;
        int id_num = numeric_task.get_numeric_variable(n_id).id_abstract_task;
        double state_nval = state.nval(id_num);
        double lower_bound = numeric_task.get_numeric_variable(n_id).lower_bound;
        double upper_bound = numeric_task.get_numeric_variable(n_id).upper_bound;
        double infinity = lp_solver.get_infinity();

        double effective_lower = -infinity;
        double effective_upper = infinity;

        if (upper_bound - lower_bound >= precision) {
            if (lower_bound > -infinity)
                effective_lower = -state_nval + lower_bound;

            if (upper_bound < infinity)
                effective_upper = -state_nval + upper_bound;

            if (effective_lower > effective_upper) {
                effective_lower = -infinity;
                effective_upper = infinity;
            }
        }

        lp_solver.set_constraint_lower_bound(
            var_index, effective_lower);
        lp_solver.set_constraint_upper_bound(
            var_index, effective_upper);
    }

    return false;
}

static shared_ptr<ConstraintGenerator> _parse(OptionParser &parser) {
    parser.document_synopsis(
                             "Delete relaxation constraints",
                             "For details, see" + utils::format_paper_reference(
                                                                                {"Chiara Piacentini", "Margarita P. Castro", "André Augusto Ciré", "J. Christopher Beck"},
                                                                                "Linear and Integer Programming-Based Heuristics for Cost-Optimal Numeric Planning.",
                                                                                "",
                                                                                "AAAI",
                                                                                "6254-6261",
                                                                                "2018"));
    parser.add_option<ap_float>("epsilon", "small value added to strict inequalities", "0");
    parser.add_option<ap_float>("precision", "values less than this value are considered as zero", "0.000001");
    
    if (parser.dry_run())
        return nullptr;

    Options opts = parser.parse();
    return make_shared<NumericStateEquationConstraints>(opts);
}

static PluginShared<ConstraintGenerator> _plugin("numeric_state_equation_constraints", _parse);
}
