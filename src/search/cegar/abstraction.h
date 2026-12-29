#ifndef CEGAR_ABSTRACTION_H
#define CEGAR_ABSTRACTION_H

#include "abstract_search.h"
#include "operators_by_variable.h"
#include "refinement_hierarchy.h"
#include "split_selector.h"

#include "../task_proxy.h"

#include "../utils/countdown_timer.h"
#include "../numeric_pdbs/numeric_helper.h"

#include <limits>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace AdditiveHeuristic {
class AdditiveHeuristic;
}

namespace cegar {
class AbstractState;
struct Flaw;

class Abstraction {
    const std::shared_ptr<const numeric_pdb_helper::NumericTaskProxy> owned_numeric_task;
    const numeric_pdb_helper::NumericTaskProxy &numeric_task_proxy;
    OperatorsByVariable operators_by_variable;
    const int max_states;
    const bool use_general_costs;

    AbstractSearch abstract_search;
    SplitSelector split_selector;

    // Limit the time for building the abstraction.
    utils::CountdownTimer timer;

    /*
      Set of all (as of yet unsplit) abstract states.

      TODO: Store states as unique_ptrs. C++11 doesn't really support
      unordered_sets of unique_ptrs, so we should probably use an
      unordered_map<AbstractState *, unique_ptr<AbstractState>> to
      allow for removing elements (see
      https://stackoverflow.com/questions/18939882).
    */
    AbstractStates states;

    // Abstract initial state.
    AbstractState *init;
    /* Abstract goal states. Landmark tasks may have multiple abstract
       goal states. */
    AbstractStates goals;

    // Count the number of times each flaw type is encountered.
    int deviations;
    int unmet_preconditions;
    int unmet_goals;

    /* DAG with inner nodes for all split states and leaves for all
       current states. */
    RefinementHierarchy refinement_hierarchy;

    const bool debug;

    void create_trivial_abstraction();

    /*
      Map all states that can only be reached after reaching the goal
      fact to arbitrary goal states.

      We need this method only for landmark subtasks, but calling it
      for other subtasks with a single goal fact doesn't hurt and
      simplifies the implementation.
    */
    void separate_facts_unreachable_before_goal();

    bool may_keep_refining() const;

    // Build abstraction.
    void build();

    bool is_goal(AbstractState *state) const;

    void refine(AbstractState *state, AbstractState *new_state1, AbstractState *new_state2);

    AbstractState get_cartesian_set(const ConditionsProxy &conditions) const;

    /* Try to convert the abstract solution into a concrete trace. Return the
       first encountered flaw or nullptr if there is no flaw. */
    std::unique_ptr<Flaw> find_flaw(const Solution &solution);
    // As find_flaw, but the trace starts in the given states.
    std::unique_ptr<Flaw> find_flaw_from(const Solution &solution,
                                         AbstractState *start_abstract_state,
                                         State start_concrete_state);
    // Split the flaw's abstract state; false if no split is possible.
    bool refine_flaw(Flaw &flaw);
    // The last refinement: number of the split state in regular_heuristic::CegarAbstraction, and the two new states.
    int last_refined_id = -1;
    std::pair<AbstractState *, AbstractState *> last_new_states;

    // Perform Dijkstra's algorithm from the goal states to update the h-values.
    void update_h_and_g_values();

    void print_statistics();

public:
    explicit Abstraction(
        const std::shared_ptr<AbstractTask> task,
        int max_states,
        double max_time,
        bool use_general_costs,
        PickSplit pick,
        bool debug = false,
        // NumericTaskProxy(task, true) if it has been built already.
        std::shared_ptr<const numeric_pdb_helper::NumericTaskProxy> numeric_task = nullptr);
    ~Abstraction();

    Abstraction(const Abstraction &) = delete;
    Abstraction &operator=(const Abstraction &) = delete;

    RefinementHierarchy && get_refinement_hierarchy() {
        return std::move(refinement_hierarchy);
    }

    int get_num_states() const {
        return states.size();
    }

    /*
      For each operator calculate the mimimum cost that is needed to
      preserve the abstract goal distances of all reachable states.
    */
    std::vector<int> get_saturated_costs();

    int get_h_value_of_initial_state() const;

    // Read access to the abstract transition system (used by regular_heuristic::CegarAbstraction).
    const AbstractStates &get_states() const {
        return states;
    }

    AbstractState *get_initial_state() const {
        return init;
    }

    const AbstractStates &get_goals() const {
        return goals;
    }

    const RefinementHierarchy &get_hierarchy() const {
        return refinement_hierarchy;
    }

    /*
      Online refinement for a concrete state (any state, not only the
      initial state): find an optimal abstract plan from the given abstract
      state of the concrete state, execute it concretely from the concrete
      state and split at the first flaw, as long as the abstraction has
      fewer than max_num_states states. Used by regular_heuristic during
      the search.
    */
    enum class StateRefinement {
        REFINED,         // one state was split
        LIMIT,           // max_num_states reached
        NO_ABSTRACT_PLAN, // no abstract plan from the abstract state
        CONCRETE_PLAN,   // the abstract plan works concretely: no flaw
        NO_SPLIT         // flaw without a possible split
    };
    StateRefinement refine_from_state(const State &concrete_state,
                                      AbstractState *abstract_state,
                                      int max_num_states);
    int get_last_refined_id() const {return last_refined_id; }
    const std::pair<AbstractState *, AbstractState *> &get_last_new_states() const {
        return last_new_states;
    }

    /*
      As refine_from_state, but along the given abstract path (from the given
      abstract state of the concrete state) instead of an optimal abstract plan.
    */
    StateRefinement refine_along(const State &concrete_state,
                                 AbstractState *abstract_state,
                                 const Solution &path,
                                 int max_num_states);
};
}

#endif
