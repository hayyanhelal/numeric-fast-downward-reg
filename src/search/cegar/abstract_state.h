#ifndef CEGAR_ABSTRACT_STATE_H
#define CEGAR_ABSTRACT_STATE_H

#include "arc.h"
#include "domains.h"

#include "../task_proxy.h"

#include "../numeric_pdbs/numeric_task_proxy.h"
#include "../numeric_pdbs/numeric_condition.h"

#include <string>
#include <utility>
#include <vector>

namespace numeric_pdb_helper {
class NumericTaskProxy;
}

namespace cegar {
class AbstractState;
class Node;
class OperatorsByVariable;

using Arcs = std::vector<Arc>;

// To save space we store self-loops (operator indices) separately.
using Loops = std::vector<int>;

class AbstractSearchInfo {
    int g;
    Arc incoming_arc;

    static const int UNDEFINED_OPERATOR;

public:
    AbstractSearchInfo()
        : incoming_arc(UNDEFINED_OPERATOR, nullptr) {
        reset();
    }

    ~AbstractSearchInfo() = default;

    void reset() {
        g = std::numeric_limits<int>::max();
        incoming_arc = Arc(UNDEFINED_OPERATOR, nullptr);
    }

    void decrease_g_value_to(int new_g) {
        assert(new_g <= g);
        g = new_g;
    }

    int get_g_value() const {
        return g;
    }

    void set_incoming_arc(const Arc &arc) {
        incoming_arc = arc;
    }

    const Arc &get_incoming_arc() const {
        assert(incoming_arc.op_id != UNDEFINED_OPERATOR && incoming_arc.target);
        return incoming_arc;
    }
};

class AbstractState {
private:
    const numeric_pdb_helper::NumericTaskProxy &numeric_task_proxy;

    // Creation order: identifies states independently of memory addresses.
    int creation_id;

    // Abstract domains for all variables.
    const Domains domains;
    const NumericDomains numeric_domains;

    // This state's node in the refinement hierarchy.
    Node *node;

    // Transitions from and to other abstract states.
    Arcs incoming_arcs;
    Arcs outgoing_arcs;

    // Self-loops.
    Loops loops;

    AbstractSearchInfo search_info;

    // Construct instances with factory methods.
    AbstractState(
        const numeric_pdb_helper::NumericTaskProxy &numeric_task_proxy,
        const Domains &domains, const NumericDomains &numeric_domains, Node *node);

    void add_arc(int op_id, AbstractState *other);
    void add_loop(int op_id);

    // Remove the arc at the given position; the last arc takes its place.
    void remove_incoming_arc(int pos);
    void remove_outgoing_arc(int pos);

    void split_incoming_arcs_fdr(int var, AbstractState *v1, AbstractState *v2,
        OperatorsByVariable &operators);
    void split_outgoing_arcs_fdr(int var, AbstractState *v1, AbstractState *v2,
        OperatorsByVariable &operators);
    void split_loops_fdr(int var, AbstractState *v1, AbstractState *v2,
        OperatorsByVariable &operators);

    void split_incoming_arcs_numeric(int var, AbstractState *v1, AbstractState *v2,
        OperatorsByVariable &operators);
    void split_outgoing_arcs_numeric(int var, AbstractState *v1, AbstractState *v2,
        OperatorsByVariable &operators);
    void split_loops_numeric(int var, AbstractState *v1, AbstractState *v2,
        OperatorsByVariable &operators);

    bool domains_intersect(const AbstractState *other, int var, bool numeric) const;

    bool is_more_general_than(const AbstractState &other) const;

public:
    ~AbstractState() = default;

    AbstractState(const AbstractState &) = delete;
    AbstractState &operator=(const AbstractState &) = delete;

    AbstractState(AbstractState &&other);

    int get_creation_id() const {
        return creation_id;
    }

    // Return the size of var's abstract domain for this state.
    int count(int var, bool numeric) const;

    // Return the interval for the given numeric variable in this state.
    const Interval &get_interval(int var, bool numeric) const;

    bool contains(FactProxy fact) const;
    bool contains(const Interval &interval, int var) const;

    // Return the abstract state in which applying "op" leads to this state.
    AbstractState regress(OperatorProxy op, numeric_pdb_helper::NumericOperatorProxy numeric_op) const;

    /*
      Split this state into two new states by separating the "wanted" values
      from the other values in the abstract domain and return the resulting two
      new states.
    */
    std::pair<AbstractState *, AbstractState *> split_fdr(
        int var, const std::vector<int> &wanted, OperatorsByVariable &operators);

    std::pair<AbstractState *, AbstractState *> split_numeric(
        int var, const Interval &wanted, OperatorsByVariable &operators);

    bool includes(const State &concrete_state) const;

    void set_h_value(int new_h);
    int get_h_value() const;

    const Arcs &get_outgoing_arcs() const {return outgoing_arcs;}
    const Arcs &get_incoming_arcs() const {return incoming_arcs;}
    const Loops &get_loops() const {return loops;}
    Node *get_node() const {return node;}

    AbstractSearchInfo &get_search_info() {return search_info;}

    friend std::ostream &operator<<(std::ostream &os, const AbstractState &state) {
        return os << "[" << state.domains << " " << state.numeric_domains << "]";
    }

    /*
      Create the initial unrefined abstract state on the heap. Must be deleted
      by the caller.

      TODO: Return unique_ptr?
    */
    static AbstractState *get_trivial_abstract_state(
        const numeric_pdb_helper::NumericTaskProxy &task_proxy, Node *root_node);

    // Create the Cartesian set that corresponds to the given fact conditions.
    static AbstractState get_abstract_state(
        const numeric_pdb_helper::NumericTaskProxy &task_proxy,
        const ConditionsProxy &conditions,
        const std::vector<numeric_condition::RegularNumericCondition> &numeric_conditions);

    static AbstractState get_abstract_state(
        const numeric_pdb_helper::NumericTaskProxy &task_proxy,
        const std::vector<FactProxy> &conditions,
        const std::vector<numeric_condition::RegularNumericCondition> &numeric_conditions);

    static AbstractState get_abstract_state(
        const numeric_pdb_helper::NumericTaskProxy &task_proxy,
        const ConditionsProxy &conditions,
        const numeric_pdb_helper::NumericPreconditionsProxy &numeric_conditions);
};
}

#endif
