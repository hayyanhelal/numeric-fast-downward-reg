#ifndef CEGAR_REFINEMENT_HIERARCHY_H
#define CEGAR_REFINEMENT_HIERARCHY_H

#include <cassert>
#include <memory>
#include <utility>
#include <vector>
#include <optional>

#include "../numeric/interval.h"
#include "../numeric_pdbs/numeric_helper.h"

class State;

namespace cegar {
class Node;

/*
  This class stores the refinement hierarchy of a Cartesian abstraction.

  It is used for efficient lookup of heuristic values during search.

  Inner nodes correspond to abstract states that have been split (or
  helper nodes, see below). Leaf nodes correspond to the current
  (unsplit) states in an abstraction. The use of helper nodes makes
  this structure a directed acyclic graph (instead of a tree).
*/
class RefinementHierarchy {
    numeric_pdb_helper::NumericTaskProxy numeric_task_proxy;

    std::unique_ptr<Node> root;

    void dump(const Node *node, int level) const;

public:
    RefinementHierarchy(const numeric_pdb_helper::NumericTaskProxy& numeric_task_proxy);
    ~RefinementHierarchy() = default;

    RefinementHierarchy(RefinementHierarchy &&other);

    Node *get_node(const State &state) const;

    Node *get_root() const {
        return root.get();
    }

    void dump() const;
};


class Node {
    friend class RefinementHierarchy;

    static const int LEAF_NODE = -std::numeric_limits<int>::max();
    /*
      While right_child is always the node of a (possibly split) abstract
      state, left_child may be a helper node. We add helper nodes to the
      hierarchy to allow for efficient lookup in case more than one fact is
      split off a state.
    */
    // TODO: Use shared_ptr for left_child and unique_ptr for right_child?
    Node *left_child;
    Node *right_child;

    // Save the variable and value for which the corresponding state was split.
    int var;
    int value;

    // For numeric variables
    bool is_numeric : 1;
    bool is_lower_bound : 1;

    // Estimated cost to nearest goal state from this node's state.
    int h;

    // Leaf nodes only: id of the abstract state, set by regular::CegarAbstraction.
    int abstract_state_id;

public:
    Node();
    ~Node();

    Node(const Node &) = delete;
    Node &operator=(const Node &) = delete;

    /*
      Update the split tree for the new split. Additionally to the left and
      right child nodes add |values|-1 helper nodes that all have the right
      child as their right child and the next helper node as their left child.
    */
    std::pair<Node *, Node *> split(int var, const std::vector<int> &values);
    std::pair<Node *, Node *> split_numeric(int var,
                                            std::optional<int> lower_bound,
                                            std::optional<int> upper_bound);

    bool is_split() const {
        assert((!left_child && !right_child &&
                var == LEAF_NODE && value == LEAF_NODE) ||
               (left_child && right_child &&
                var != LEAF_NODE && value != LEAF_NODE));
        return left_child;
    }

    bool owns_right_child() const {
        assert(is_split());
        return !left_child->is_split() || left_child->right_child != right_child;
    }

    int get_var() const {
        assert(is_split());
        return var;
    }

    Node *get_child(int value) const;

    void increase_h_value_to(int new_h) {
        assert(new_h >= h);
        h = new_h;
    }

    int get_h_value() const {
        return h;
    }

    void set_abstract_state_id(int id) {
        abstract_state_id = id;
    }

    int get_abstract_state_id() const {
        return abstract_state_id;
    }
};
}

#endif
