#ifndef REGULAR_CEGAR_ABSTRACTION_H
#define REGULAR_CEGAR_ABSTRACTION_H

#include <memory>
#include <utility>
#include <vector>

class AbstractTask;
class State;

namespace cegar {
class Abstraction;
class AbstractState;
}

namespace regular_heuristic {
struct Transition {
    int from;
    int op;
    int to;
};

/*
  Numeric Cartesian abstraction of the whole task, built by counterexample-guided abstraction refinement (CEGAR). It is a
  transition system with the abstract states 0, 1, ..., and it can be refined for a given state during the search.
*/
class CegarAbstraction {
    std::shared_ptr<AbstractTask> task;
    std::unique_ptr<cegar::Abstraction> cegar_abstraction;   // null: not supported, one abstract state
    std::vector<cegar::AbstractState *> abstract_states;     // by number

    int num_states;
    std::vector<Transition> transitions;    // only between alive states
    std::vector<bool> goal;
    std::vector<bool> alive;
    std::vector<double> goal_distances;

    // Copies the transition system out of cegar_abstraction.
    void extract();
    void finalize(std::vector<Transition> &&all_transitions, const std::vector<int> &goal_states, int initial_abstract_state);
    void compute_goal_distances();
public:
    CegarAbstraction(const std::shared_ptr<AbstractTask> &task, int max_states, double max_time);
    ~CegarAbstraction();

    int get_abstract_state(const State &state) const;
    int get_num_states() const {return num_states; }
    const std::vector<Transition> &get_transitions() const {return transitions; }
    bool is_goal(int abstract_state) const {return goal[abstract_state]; }
    // Reachable from the initial state, and a goal state can be reached.
    bool is_alive(int abstract_state) const {return alive[abstract_state]; }
    // Infinity: no goal state can be reached.
    double get_goal_distance(int abstract_state) const {return goal_distances[abstract_state]; }

    /*
      Several refinements for the state: the first at the first flaw along path (if not empty; pairs of operator and next abstract
      state), the others at flaws of optimal abstract plans, until there are max_num_states abstract states or no flaw is left.
      Returns the number of refinements. origin[q] is the abstract state before this call that contains the new abstract state q.
    */
    int refine(const State &state, const std::vector<std::pair<int, int>> &path, int max_num_states, std::vector<int> &origin);
};
}

#endif
