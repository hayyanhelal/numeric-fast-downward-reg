#include "abstract_state.h"

#include "operators_by_variable.h"
#include "refinement_hierarchy.h"
#include "utils.h"

#include "../numeric_pdbs/numeric_helper.h"

#include <algorithm>
#include <cassert>
#include <unordered_set>
#include <optional>

using namespace std;
using namespace numeric_pdb_helper;
using namespace numeric_condition;

namespace cegar {
const int AbstractSearchInfo::UNDEFINED_OPERATOR = -1;

static int num_created_states = 0;

AbstractState::AbstractState(const NumericTaskProxy &numeric_task_proxy, const Domains &domains, const NumericDomains &numeric_domains, Node *node)
    :       numeric_task_proxy(numeric_task_proxy),
            creation_id(num_created_states++),
            domains(domains),
            numeric_domains(numeric_domains),
            node(node) {
}

AbstractState::AbstractState(AbstractState &&other)
    : numeric_task_proxy(move(other.numeric_task_proxy)),
      creation_id(other.creation_id),
      domains(move(other.domains)),
      numeric_domains(move(other.numeric_domains)),
      node(move(other.node)),
      incoming_arcs(move(other.incoming_arcs)),
      outgoing_arcs(move(other.outgoing_arcs)),
      loops(move(other.loops)),
      search_info(move(other.search_info)) {
}

int AbstractState::count(int var, bool numeric) const {
    if (numeric) {
        cerr << "AbstractState::count for numeric variables not implemented yet." << endl;
        utils::exit_with(utils::ExitCode::UNSUPPORTED);
    }
    return domains.count(var);
}

const Interval &AbstractState::get_interval(int var, bool numeric) const {
    if (!numeric) {
        cerr << "AbstractState::get_interval for non-numeric variables not implemented yet." << endl;
        utils::exit_with(utils::ExitCode::UNSUPPORTED);
    }
    return numeric_domains.get_interval(var);
}

bool AbstractState::contains(FactProxy fact) const {
    return domains.test(fact.get_variable().get_id(), fact.get_value());
}
bool AbstractState::contains(const Interval &interval, int var) const {
    return numeric_domains.contains(interval, var);
}

void AbstractState::add_arc(int op_id, AbstractState *other) {
    /*
      Experiments showed that keeping the arcs sorted for faster removal
      increases the overall processing time. Out of 30 domains it made no
      difference for 10 domains, 17 domains preferred unsorted arcs and in
      3 domains performance was better with sorted arcs.
      Inlining this method has no effect.
    */
    assert(other != this);
    outgoing_arcs.push_back(Arc(op_id, other));
    other->incoming_arcs.push_back(Arc(op_id, this));
    outgoing_arcs.back().partner = other->incoming_arcs.size() - 1;
    other->incoming_arcs.back().partner = outgoing_arcs.size() - 1;
}

void AbstractState::add_loop(int op_id) {
    loops.push_back(op_id);
}

void AbstractState::remove_incoming_arc(int pos) {
    assert(pos >= 0 && pos < static_cast<int>(incoming_arcs.size()));
    assert(incoming_arcs[pos].target->outgoing_arcs[incoming_arcs[pos].partner].partner == pos);
    int last = incoming_arcs.size() - 1;
    if (pos != last) {
        const Arc &moved = incoming_arcs[pos] = incoming_arcs[last];
        moved.target->outgoing_arcs[moved.partner].partner = pos;
    }
    incoming_arcs.pop_back();
}

void AbstractState::remove_outgoing_arc(int pos) {
    assert(pos >= 0 && pos < static_cast<int>(outgoing_arcs.size()));
    assert(outgoing_arcs[pos].target->incoming_arcs[outgoing_arcs[pos].partner].partner == pos);
    int last = outgoing_arcs.size() - 1;
    if (pos != last) {
        const Arc &moved = outgoing_arcs[pos] = outgoing_arcs[last];
        moved.target->incoming_arcs[moved.partner].partner = pos;
    }
    outgoing_arcs.pop_back();
}

void AbstractState::split_incoming_arcs_fdr(int var, AbstractState *v1, AbstractState *v2,
    OperatorsByVariable &operators) {
    /* Assume that the abstract state v has been split into v1 and v2.
       Now for all transitions u->v we need to add transitions u->v1,
       u->v2, or both. */
    const OperatorsByVariable::Facts &facts = operators.get_facts(var);
    for (const Arc &arc : incoming_arcs) {
        int op_id = arc.op_id;
        AbstractState *u = arc.target;
        assert(u != this);
        int post = facts.post[op_id];
        if (post == UNDEFINED_VALUE) {
            // op has no precondition and no effect on var.
            bool u_and_v1_intersect = u->domains_intersect(v1, var, false);
            if (u_and_v1_intersect) {
                u->add_arc(op_id, v1);
            }
            /* If the domains of u and v1 don't intersect, we must add
               the other arc and can avoid an intersection test. */
            if (!u_and_v1_intersect || u->domains_intersect(v2, var, false)) {
                u->add_arc(op_id, v2);
            }
        } else if (v1->domains.test(var, post)) {
            // op can only end in v1.
            u->add_arc(op_id, v1);
        } else {
            // op can only end in v2.
            assert(v2->domains.test(var, post));
            u->add_arc(op_id, v2);
        }
        u->remove_outgoing_arc(arc.partner);
    }
}

void AbstractState::split_incoming_arcs_numeric(int var, AbstractState *v1, AbstractState *v2,
    OperatorsByVariable &operators) {
    /* Assume that the abstract state v has been split into v1 and v2.
       Now for all transitions u->v we need to add transitions u->v1,
       u->v2, or both. */
    const OperatorsByVariable::Numeric &numeric = operators.get_numeric(var);
    for (const Arc &arc : incoming_arcs) {
        int op_id = arc.op_id;
        AbstractState *u = arc.target;
        assert(u != this);
        const Interval &u_interval = u->numeric_domains.get_interval(var);
        Interval post = numeric.mentions(op_id) ?
            numeric.get_post(op_id, u_interval) : u_interval;
        assert(post.defined());

        if (v1->numeric_domains.test(var, post)) {
            u->add_arc(op_id, v1);
        }
        if (v2->numeric_domains.test(var, post)) {
            u->add_arc(op_id, v2);
        }
        assert((v1->numeric_domains.test(var, post) ||
                v2->numeric_domains.test(var, post)) &&
               "split_incoming_arcs_numeric: operator yields no arc after split");
        u->remove_outgoing_arc(arc.partner);
    }
}

void AbstractState::split_outgoing_arcs_fdr(int var, AbstractState *v1, AbstractState *v2,
    OperatorsByVariable &operators) {
    /* Assume that the abstract state v has been split into v1 and v2.
       Now for all transitions v->w we need to add transitions v1->w,
       v2->w, or both. */
    const OperatorsByVariable::Facts &facts = operators.get_facts(var);
    for (const Arc &arc : outgoing_arcs) {
        int op_id = arc.op_id;
        AbstractState *w = arc.target;
        assert(w != this);
        int pre = facts.pre[op_id];
        int post = facts.post[op_id];
        if (post == UNDEFINED_VALUE) {
            assert(pre == UNDEFINED_VALUE);
            // op has no precondition and no effect on var.
            bool v1_and_w_intersect = v1->domains_intersect(w, var, false);
            if (v1_and_w_intersect) {
                v1->add_arc(op_id, w);
            }
            /* If the domains of v1 and w don't intersect, we must add
               the other arc and can avoid an intersection test. */
            if (!v1_and_w_intersect || v2->domains_intersect(w, var, false)) {
                v2->add_arc(op_id, w);
            }
        } else if (pre == UNDEFINED_VALUE) {
            // op has no precondition, but an effect on var.
            v1->add_arc(op_id, w);
            v2->add_arc(op_id, w);
        } else if (v1->domains.test(var, pre)) {
            // op can only start in v1.
            v1->add_arc(op_id, w);
        } else {
            // op can only start in v2.
            assert(v2->domains.test(var, pre));
            v2->add_arc(op_id, w);
        }
        w->remove_incoming_arc(arc.partner);
    }
}

void AbstractState::split_outgoing_arcs_numeric(int var, AbstractState *v1, AbstractState *v2,
    OperatorsByVariable &operators) {
    /* Assume that the abstract state v has been split into v1 and v2.
       Now for all transitions v->w we need to add transitions v1->w,
       v2->w, both, or none */
    const OperatorsByVariable::Numeric &numeric = operators.get_numeric(var);
    const Interval &v1_interval = v1->numeric_domains.get_interval(var);
    const Interval &v2_interval = v2->numeric_domains.get_interval(var);
    for (const Arc &arc : outgoing_arcs) {
        int op_id = arc.op_id;
        AbstractState *w = arc.target;
        assert(w != this);

        bool mentioned = numeric.mentions(op_id);
        Interval v1_post = mentioned ? numeric.get_post(op_id, v1_interval) : v1_interval;
        Interval v2_post = mentioned ? numeric.get_post(op_id, v2_interval) : v2_interval;

        assert(((v1_post.defined() && w->numeric_domains.test(var, v1_post)) ||
                (v2_post.defined() && w->numeric_domains.test(var, v2_post))) &&
               "split_outgoing_arcs_numeric: operator yields no arc after split");

        if (v1_post.defined() && w->numeric_domains.test(var, v1_post)) {
            v1->add_arc(op_id, w);
        }
        if (v2_post.defined() && w->numeric_domains.test(var, v2_post)) {
            v2->add_arc(op_id, w);
        }

        w->remove_incoming_arc(arc.partner);
    }
}

void AbstractState::split_loops_fdr(int var, AbstractState *v1, AbstractState *v2,
    OperatorsByVariable &operators) {
    /* Assume that the abstract state v has been split into v1 and v2.
       Now for all self-loops v->v we need to add one or two of the
       transitions v1->v1, v1->v2, v2->v1 and v2->v2. */
    const OperatorsByVariable::Facts &facts = operators.get_facts(var);
    for (int op_id : loops) {
        int pre = facts.pre[op_id];
        int post = facts.post[op_id];
        if (pre == UNDEFINED_VALUE) {
            // op has no precondition on var --> it must start in v1 and v2.
            if (post == UNDEFINED_VALUE) {
                // op has no effect on var --> it must end in v1 and v2.
                v1->add_loop(op_id);
                v2->add_loop(op_id);
            } else if (v2->domains.test(var, post)) {
                // op must end in v2.
                v1->add_arc(op_id, v2);
                v2->add_loop(op_id);
            } else {
                // op must end in v1.
                assert(v1->domains.test(var, post));
                v1->add_loop(op_id);
                v2->add_arc(op_id, v1);
            }
        } else if (v1->domains.test(var, pre)) {
            // op must start in v1.
            assert(post != UNDEFINED_VALUE);
            if (v1->domains.test(var, post)) {
                // op must end in v1.
                v1->add_loop(op_id);
            } else {
                // op must end in v2.
                assert(v2->domains.test(var, post));
                v1->add_arc(op_id, v2);
            }
        } else {
            // op must start in v2.
            assert(v2->domains.test(var, pre));
            assert(post != UNDEFINED_VALUE);
            if (v1->domains.test(var, post)) {
                // op must end in v1.
                v2->add_arc(op_id, v1);
            } else {
                // op must end in v2.
                assert(v2->domains.test(var, post));
                v2->add_loop(op_id);
            }
        }
    }
}

void AbstractState::split_loops_numeric(int var, AbstractState *v1, AbstractState *v2,
    OperatorsByVariable &operators) {
    /* Assume that the abstract state v has been split into v1 and v2.
       Now for all self-loops v->v we need to add at least one of the
       transitions v1->v1, v1->v2, v2->v1 and v2->v2. */
    const OperatorsByVariable::Numeric &numeric = operators.get_numeric(var);
    const Interval &v1_interval = v1->numeric_domains.get_interval(var);
    const Interval &v2_interval = v2->numeric_domains.get_interval(var);
    for (int op_id : loops) {
        if (!numeric.mentions(op_id)) {
            // The value stays the same, and v1 and v2 are disjoint in var.
            v1->add_loop(op_id);
            v2->add_loop(op_id);
            continue;
        }
        Interval v1_post = numeric.get_post(op_id, v1_interval);
        Interval v2_post = numeric.get_post(op_id, v2_interval);

        // At least one of the following must be true: v1 gets a loop, v2 gets a loop,
        // v1 can reach v2, or v2 can reach v1.
        bool any_transition =
            (v1_post.defined() && v1->numeric_domains.test(var, v1_post)) ||
            (v2_post.defined() && v2->numeric_domains.test(var, v2_post)) ||
            (v1_post.defined() && v2->numeric_domains.test(var, v1_post)) ||
            (v2_post.defined() && v1->numeric_domains.test(var, v2_post));
        assert(any_transition && "split_loops_numeric: operator yields no loop/arc after split");

        if (v1_post.defined() && v1->numeric_domains.test(var, v1_post)) {
            v1->add_loop(op_id);
        }
        if (v2_post.defined() && v2->numeric_domains.test(var, v2_post)) {
            v2->add_loop(op_id);
        }
        if (v1_post.defined() && v2->numeric_domains.test(var, v1_post)) {
            v1->add_arc(op_id, v2);
        }
        if (v2_post.defined() && v1->numeric_domains.test(var, v2_post)) {
            v2->add_arc(op_id, v1);
        }
    }
}

pair<AbstractState *, AbstractState *> AbstractState::split_fdr(
    int var, const vector<int> &wanted, OperatorsByVariable &operators) {
    int num_wanted = wanted.size();
    utils::unused_variable(num_wanted);
    // We can only split states in the refinement hierarchy (not artificial states).
    assert(node);
    // We can only refine for variables with at least two values.
    assert(num_wanted >= 1);
    assert(domains.count(var) > num_wanted);

    Domains v1_domains(domains);
    Domains v2_domains(domains);

    v2_domains.remove_all(var);
    for (int value : wanted) {
        // The wanted value has to be in the set of possible values.
        assert(domains.test(var, value));

        // In v1 var can have all of the previous values except the wanted ones.
        v1_domains.remove(var, value);

        // In v2 var can only have the wanted values.
        v2_domains.add(var, value);
    }
    assert(v1_domains.count(var) == domains.count(var) - num_wanted);
    assert(v2_domains.count(var) == num_wanted);

    // Update refinement hierarchy.
    pair<Node *, Node *> new_nodes = node->split(var, wanted);
    // pair<Node *, Node *> new_nodes = node->split_numeric(0, 2, 4);

    // TODO: think about this
    AbstractState *v1 = new AbstractState(numeric_task_proxy, v1_domains, numeric_domains, new_nodes.first);
    AbstractState *v2 = new AbstractState(numeric_task_proxy, v2_domains, numeric_domains, new_nodes.second);

    assert(this->is_more_general_than(*v1));
    assert(this->is_more_general_than(*v2));

    // Update transition system.
    split_incoming_arcs_fdr(var, v1, v2, operators);
    split_outgoing_arcs_fdr(var, v1, v2, operators);
    split_loops_fdr(var, v1, v2, operators);

    // Since h-values only increase we can assign the h-value to the children.
    int h = node->get_h_value();
    v1->set_h_value(h);
    v2->set_h_value(h);

    return make_pair(v1, v2);
}

pair<AbstractState *, AbstractState *> AbstractState::split_numeric(
    int var, const Interval &wanted, OperatorsByVariable &operators) {
    assert(node);

    const auto &interval = numeric_domains.get_interval(var);
    assert(interval.contains(wanted));
    assert(wanted.left == interval.left || wanted.right == interval.right);

    NumericDomains v1_numeric_domains(numeric_domains);
    NumericDomains v2_numeric_domains(numeric_domains);

    bool is_lower_bound;
    int bound_value;

    if (wanted.left != interval.left) {
        // Splitting at the lower bound
        assert(wanted.right == interval.right);
        is_lower_bound = true;
        bound_value = wanted.left;

        v2_numeric_domains.set_lower_bound(bound_value, var);
        v1_numeric_domains.set_upper_bound(bound_value - 1, var);
    } else {
        // Splitting at the upper bound
        assert(wanted.left == interval.left);
        is_lower_bound = false;
        bound_value = wanted.right;

        v2_numeric_domains.set_upper_bound(bound_value, var);
        v1_numeric_domains.set_lower_bound(bound_value + 1, var);
    }

    // Ensure both resulting domains are non-empty
    assert(!v1_numeric_domains.empty(var));
    assert(!v2_numeric_domains.empty(var));


    auto new_nodes = node->split_numeric(
        var,
        is_lower_bound ? optional<ap_float>(bound_value) : nullopt,
        !is_lower_bound ? optional<ap_float>(bound_value) : nullopt);

    AbstractState *v1 = new AbstractState(numeric_task_proxy, domains, v1_numeric_domains, new_nodes.first);
    AbstractState *v2 = new AbstractState(numeric_task_proxy, domains, v2_numeric_domains, new_nodes.second);

    assert(this->is_more_general_than(*v1));
    assert(this->is_more_general_than(*v2));

    // Update transition system.
    split_incoming_arcs_numeric(var, v1, v2, operators);
    split_outgoing_arcs_numeric(var, v1, v2, operators);
    split_loops_numeric(var, v1, v2, operators);

    // Since h-values only increase we can assign the h-value to the children.
    int h = node->get_h_value();
    v1->set_h_value(h);
    v2->set_h_value(h);

    return make_pair(v1, v2);
}

AbstractState AbstractState::regress(OperatorProxy op, NumericOperatorProxy numeric_op) const {
    Domains regressed_domains = domains;
    for (EffectProxy effect : op.get_effects()) {
        int var_id = effect.get_fact().get_variable().get_id();
        regressed_domains.add_all(var_id);
    }
    for (FactProxy precondition : op.get_preconditions()) {
        int var_id = precondition.get_variable().get_id();
        regressed_domains.set_single_value(var_id, precondition.get_value());
    }
    NumericDomains regressed_numeric_domains = numeric_domains;
    for (const auto &effect : numeric_op.get_assign_effects()) {
        int var_id = effect.first;
        regressed_numeric_domains.set_interval(Interval(-::INF, ::INF), var_id);
    }
    for (const auto &effect : numeric_op.get_additive_effects()) {
        int var_id = effect.first;
        ap_float add_value = effect.second;
        Interval pre = regressed_numeric_domains.get_interval(var_id) - add_value;
        regressed_numeric_domains.set_interval(pre, var_id);
    }
    for (const auto &precondition : numeric_op.get_numeric_preconditions()) {
        int var_id = precondition->get_var_id();
        Interval pre = cegar::get_interval(*precondition) && regressed_numeric_domains.get_interval(var_id);
        regressed_numeric_domains.set_interval(pre, var_id);
    }
    return AbstractState(numeric_task_proxy, regressed_domains, regressed_numeric_domains, nullptr);
}

bool AbstractState::domains_intersect(const AbstractState *other, int var, bool numeric) const {
    if (numeric) {
        return numeric_domains.intersects(other->numeric_domains, var);
    }
    return domains.intersects(other->domains, var);
}

bool AbstractState::includes(const State &concrete_state) const {
    for (FactProxy fact : concrete_state) {
        if (numeric_task_proxy.is_derived_numeric_variable(fact.get_variable()))
            continue;
        if (!domains.test(fact.get_variable().get_id(), fact.get_value()))
            return false;
    }
    for (int nvar = 0; nvar < numeric_task_proxy.get_num_numeric_variables(); ++nvar) {
        ap_float value = numeric_task_proxy.get_numeric_state_value(concrete_state, nvar);
        if (!numeric_domains.contains(value, nvar))
            return false;
    }
    return true;
}

bool AbstractState::is_more_general_than(const AbstractState &other) const {
    return domains.is_superset_of(other.domains) &&
           numeric_domains.is_superset_of(other.numeric_domains);
}

void AbstractState::set_h_value(int new_h) {
    assert(node);
    node->increase_h_value_to(new_h);
}

int AbstractState::get_h_value() const {
    assert(node);
    return node->get_h_value();
}

AbstractState *AbstractState::get_trivial_abstract_state(
    const NumericTaskProxy &numeric_task_proxy, Node *root_node) {
    AbstractState *abstract_state = new AbstractState(
        numeric_task_proxy, Domains(get_domain_sizes(numeric_task_proxy.get_task_proxy())), NumericDomains(numeric_task_proxy.get_num_numeric_variables()), root_node);
    for (const NumericOperatorProxy &op : numeric_task_proxy.get_operators()) {
        abstract_state->add_loop(op.get_id());
    }
    return abstract_state;
}

AbstractState AbstractState::get_abstract_state(
    const NumericTaskProxy &numeric_task_proxy, const ConditionsProxy &conditions, const vector<RegularNumericCondition> &numeric_conditions) {
    Domains domains(get_domain_sizes(numeric_task_proxy.get_task_proxy()));
    NumericDomains numeric_domains(numeric_task_proxy.get_num_numeric_variables());
    for (FactProxy condition : conditions) {
        domains.set_single_value(condition.get_variable().get_id(), condition.get_value());
    }
    for (const RegularNumericCondition &condition : numeric_conditions) {
        Interval interval = cegar::get_interval(condition) && numeric_domains.get_interval(condition.get_var_id());
        numeric_domains.set_interval(interval, condition.get_var_id());
    }
    return AbstractState(numeric_task_proxy, domains, numeric_domains, nullptr);
}

AbstractState AbstractState::get_abstract_state(
    const NumericTaskProxy &numeric_task_proxy, const vector<FactProxy> &conditions, const vector<RegularNumericCondition> &numeric_conditions) {
    Domains domains(get_domain_sizes(numeric_task_proxy.get_task_proxy()));
    NumericDomains numeric_domains(numeric_task_proxy.get_num_numeric_variables());
    for (FactProxy condition : conditions) {
        domains.set_single_value(condition.get_variable().get_id(), condition.get_value());
    }
    for (const RegularNumericCondition &condition : numeric_conditions) {
        Interval interval = cegar::get_interval(condition) && numeric_domains.get_interval(condition.get_var_id());
        numeric_domains.set_interval(interval, condition.get_var_id());
    }
    return AbstractState(numeric_task_proxy, domains, numeric_domains, nullptr);
}

AbstractState AbstractState::get_abstract_state(
    const NumericTaskProxy &numeric_task_proxy, const ConditionsProxy &conditions, const NumericPreconditionsProxy &numeric_conditions) {
    Domains domains(get_domain_sizes(numeric_task_proxy.get_task_proxy()));
    NumericDomains numeric_domains(numeric_task_proxy.get_num_numeric_variables());
    for (FactProxy condition : conditions) {
        domains.set_single_value(condition.get_variable().get_id(), condition.get_value());
    }
    for (const auto &condition : numeric_conditions) {
        Interval interval = cegar::get_interval(*condition) && numeric_domains.get_interval(condition->get_var_id());
        numeric_domains.set_interval(interval, condition->get_var_id());
    }
    return AbstractState(numeric_task_proxy, domains, numeric_domains, nullptr);
}
}
