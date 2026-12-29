#include "refinement_hierarchy.h"

#include "../task_proxy.h"

using namespace std;

namespace cegar {
Node::Node()
    : left_child(nullptr),
      right_child(nullptr),
      var(LEAF_NODE),
      value(LEAF_NODE),
      is_numeric(false),
      is_lower_bound(false),
      h(0),
      abstract_state_id(-1) {
}

Node::~Node() {
    if (is_split()) {
        if (owns_right_child()) {
            delete right_child;
        }
        delete left_child;
    }
}

pair<Node *, Node *> Node::split(int var, const vector<int> &values) {
    Node *helper = this;
    right_child = new Node();
    for (int value : values) {
        Node *new_helper = new Node();
        helper->is_numeric = false;
        helper->var = var;
        helper->value = value;
        helper->left_child = new_helper;
        helper->right_child = right_child;
        assert(helper->is_split());
        helper = new_helper;
    }
    assert(!helper->is_split());
    return make_pair(helper, right_child);
}

// Split for numeric variables
// We split the lower bound first and then with a helper node the upper bound
// If lower = -INF or upper = INF, we only do one split
pair<Node *, Node *> Node::split_numeric(
    int var,
    optional<int> lower_bound,
    optional<int> upper_bound) {
    assert(lower_bound.has_value() || upper_bound.has_value());

    Node *helper = this;
    Node *new_helper = new Node();
    right_child = new Node();

    helper->is_numeric = true;
    helper->var = var;
    helper->value = lower_bound.has_value() ? *lower_bound : *upper_bound;
    helper->is_lower_bound = lower_bound.has_value();
    helper->left_child = new_helper;
    helper->right_child = right_child;
    assert(helper->is_split());

    if (lower_bound.has_value() && upper_bound.has_value()) {
        // Need second split
        helper = new_helper;
        new_helper = new Node();

        helper->is_numeric = true;
        helper->var = var;
        helper->value = *upper_bound;
        helper->is_lower_bound = false;
        helper->left_child = new_helper;
        helper->right_child = right_child;
        assert(helper->is_split());
    }
    assert(!new_helper->is_split());
    return make_pair(new_helper, right_child);
}


Node *Node::get_child(int value) const {
    assert(is_split());

    // FDR split: equality check
    if (!is_numeric) {
        return (value == this->value) ? right_child : left_child;
    }

    // Numeric split: check bound direction
    const bool goes_right =
        (is_lower_bound && value >= this->value) ||
        (!is_lower_bound && value <= this->value);

    return goes_right ? right_child : left_child;
}

RefinementHierarchy::RefinementHierarchy(const numeric_pdb_helper::NumericTaskProxy &numeric_task_proxy)
    : numeric_task_proxy(numeric_task_proxy),
      root(new Node()) {
}

RefinementHierarchy::RefinementHierarchy(RefinementHierarchy &&other)
    : numeric_task_proxy(move(other.numeric_task_proxy)),
      root(move(other.root)) {
        cout << "moved refinement hierarchy" << endl;
}

Node *RefinementHierarchy::get_node(const State &state) const {
    assert(root);
    Node *current = root.get();
    while (current->is_split()) {
        if (current->is_numeric) {
            ap_float value = numeric_task_proxy.get_numeric_state_value(state, current->get_var());
            current = current->get_child(value);
        } else
            current = current->get_child(state[current->get_var()].get_value());
    }
    return current;
}

void RefinementHierarchy::dump() const {
    dump(get_root(), 0);
}

void RefinementHierarchy::dump(const Node *node, int level) const {
    if (node->is_split()) {
        string comparator = "=";
        if (node->is_numeric)
            comparator = node->is_lower_bound ? ">=" : "<=";
        cout << string(level * 2, ' ') << " (v" << node->var << comparator << node->value << ")" << endl;
    } else {
        return;
    }

    // Skip helper nodes.
    const Node *helper = node->left_child;
    while (helper->right_child == node->right_child) {
        string comparator = "=";
        if (node->is_numeric)
            comparator = helper->is_lower_bound ? ">=" : "<=";
        cout << string(level * 2, ' ') << " (v" << helper->var << comparator << helper->value << ")" << endl;
        helper = helper->left_child;
    }

    // Recurse on children.
    ++level;
    dump(helper, level);
    dump(node->right_child, level);
}
}
