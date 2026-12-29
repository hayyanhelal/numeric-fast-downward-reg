#include "eager_search.h"

#include "search_common.h"

#include "../evaluation_context.h"
#include "../globals.h"
#include "../heuristic.h"
#include "../option_parser.h"
#include "../plugin.h"
#include "../pruning_method.h"
#include "../successor_generator.h"
#include "../symmetries/graph_creator.h"
#include "../utils/timer.h"
#include "../utils/planvis.h"

#include "../open_lists/open_list_factory.h"
#include "../open_lists/tiebreaking_open_list.h"
#include "../evaluators/g_evaluator.h"
#include "../evaluators/sum_evaluator.h"
#include "../evaluation_result.h"
#include "../scalar_evaluator.h"

#include <cassert>
#include <limits>
#include <cstdlib>
#include <algorithm>
#include <map>
#include <memory>
#include <set>
#include <sstream>

using namespace std;

namespace eager_search {
/*
  Open list of lazy A*: keys [f, h], ties by generation order of the states
  (registry index). Eager A* breaks ties among equal [f, h] in insertion
  order, which for new states is generation order; lazy A* re-inserts states
  when they are re-evaluated, which would change that order. Each bucket is a heap of state IDs, so an open state needs a few bytes.
  (With generation order as a third key of a tie-breaking open list, every
  state has its own bucket, which needs almost 800 bytes.)
*/
class LazyAStarOpenList : public OpenList<StateOpenListEntry> {
    map<pair<ap_float, ap_float>, vector<StateOpenListEntry>> buckets;
    int size;
    ScalarEvaluator *f_evaluator;
    ScalarEvaluator *h_evaluator;

    static bool generated_later(const StateOpenListEntry &a,
                                const StateOpenListEntry &b) {
        return a.hash() > b.hash();
    }

protected:
    virtual void do_insertion(EvaluationContext &eval_context,
                              const StateOpenListEntry &entry) override {
        vector<StateOpenListEntry> &bucket = buckets[make_pair(
            eval_context.get_heuristic_value_or_infinity(f_evaluator),
            eval_context.get_heuristic_value_or_infinity(h_evaluator))];
        bucket.push_back(entry);
        push_heap(bucket.begin(), bucket.end(), generated_later);
        ++size;
    }

public:
    LazyAStarOpenList(ScalarEvaluator *f, ScalarEvaluator *h)
        : OpenList<StateOpenListEntry>(false), size(0), f_evaluator(f),
          h_evaluator(h) {}

    virtual StateOpenListEntry remove_min(vector<ap_float> *key) override {
        assert(size > 0);
        auto it = buckets.begin();
        if (key) {
            assert(key->empty());
            key->push_back(it->first.first);
            key->push_back(it->first.second);
        }
        vector<StateOpenListEntry> &bucket = it->second;
        pop_heap(bucket.begin(), bucket.end(), generated_later);
        StateOpenListEntry result = bucket.back();
        bucket.pop_back();
        if (bucket.empty())
            buckets.erase(it);
        --size;
        return result;
    }
    virtual bool empty() const override {return size == 0; }
    virtual void clear() override {
        buckets.clear();
        size = 0;
    }
    virtual void get_involved_heuristics(set<Heuristic *> &hset) override {
        f_evaluator->get_involved_heuristics(hset);
        h_evaluator->get_involved_heuristics(hset);
    }
    virtual bool is_dead_end(EvaluationContext &eval_context) const override {
        return is_reliable_dead_end(eval_context) ||
               (eval_context.is_heuristic_infinite(f_evaluator) &&
                eval_context.is_heuristic_infinite(h_evaluator));
    }
    virtual bool is_reliable_dead_end(
        EvaluationContext &eval_context) const override {
        for (ScalarEvaluator *evaluator : {f_evaluator, h_evaluator})
            if (eval_context.is_heuristic_infinite(evaluator) &&
                evaluator->dead_ends_are_reliable())
                return true;
        return false;
    }
};

class LazyAStarOpenListFactory : public OpenListFactory {
    ScalarEvaluator *f;
    ScalarEvaluator *h;
public:
    LazyAStarOpenListFactory(ScalarEvaluator *f, ScalarEvaluator *h)
        : f(f), h(h) {}
    virtual unique_ptr<StateOpenList> create_state_open_list() override {
        return unique_ptr<StateOpenList>(new LazyAStarOpenList(f, h));
    }
    virtual unique_ptr<EdgeOpenList> create_edge_open_list() override {
        cerr << "lazy A* open list contains states only" << endl;
        utils::exit_with(utils::ExitCode::UNSUPPORTED);
    }
};

EagerSearch::EagerSearch(const Options &opts)
    : SearchEngine(opts),
      reopen_closed_nodes(opts.get<bool>("reopen_closed")),
      use_multi_path_dependence(opts.get<bool>("mpd")),
      open_list(opts.get<shared_ptr<OpenListFactory>>("open")->
                create_state_open_list()),
      f_evaluator(opts.get<ScalarEvaluator *>("f_eval", nullptr)),
      lazy_evaluator(opts.get<Heuristic *>("lazy_evaluator", nullptr)),
      num_lazy_reevaluations(0),
      num_lazy_requeued(0),
      preferred_operator_heuristics(opts.get_list<Heuristic *>("preferred")),
      pruning_method(opts.get<shared_ptr<PruningMethod>>("pruning")),
      use_symmetry(opts.contains("symmetry") &&
                   opts.get<GraphCreator *>("symmetry") != nullptr) {
    if (use_symmetry) {
        // Of a group of symmetric states, only the one reached first is kept
        // (StateRegistry::get_orbit_successor_state). It is a state that was
        // really reached, not a canonical one as in orbit_eager_search.cc:
        // abstractions and dual functions are refined for reached states.
        g_symmetry_graph = opts.get<GraphCreator *>("symmetry");
        g_symmetry_graph->initialize(get_task_from_options(opts));
        if (!g_symmetry_graph->has_symmetries()) {
            cout << "No symmetries: search without them" << endl;
            g_symmetry_graph = nullptr;
            use_symmetry = false;
        }
    }
}

void EagerSearch::initialize() {
    cout << "Conducting best first search"
         << (reopen_closed_nodes ? " with" : " without")
         << " reopening closed nodes, (real) bound = " << bound
         << endl;
    if (use_multi_path_dependence)
        cout << "Using multi-path dependence (LM-A*)" << endl;
    if (lazy_evaluator) {
        cout << "States are evaluated again when they are taken from the open list" << endl;
        if (use_multi_path_dependence) {
            cerr << "lazy=true cannot be combined with mpd=true" << endl;
            utils::exit_with(utils::ExitCode::INPUT_ERROR);
        }
    }
    assert(open_list);
    if (PLAN_VIS_LOG == latex_only) {
    	g_plan_logger->register_latex_var("x");
    	g_plan_logger->register_latex_var("y");
    }

    set<Heuristic *> hset;
    open_list->get_involved_heuristics(hset);

    // add heuristics that are used for preferred operators (in case they are
    // not also used in the open list)
    hset.insert(preferred_operator_heuristics.begin(),
                preferred_operator_heuristics.end());

    // add heuristics that are used in the f_evaluator. They are usually also
    // used in the open list and hence already be included, but we want to be
    // sure.
    if (f_evaluator) {
        f_evaluator->get_involved_heuristics(hset);
    }

    heuristics.assign(hset.begin(), hset.end());
    assert(!heuristics.empty());

    const GlobalState &initial_state = g_initial_state();
    if (use_symmetry)
        g_state_registry->start_orbit_search(initial_state);
    // Note: we consider the initial state as reached by a preferred
    // operator.
    EvaluationContext eval_context(initial_state, 0, true, &statistics);

    statistics.inc_evaluated_states();

    if (open_list->is_dead_end(eval_context)) {
        cout << "Initial state is a dead end." << endl;
    } else {
        if (search_progress.check_progress(eval_context))
            print_checkpoint_line(0);
        start_f_value_statistics(eval_context);
        SearchNode node = search_space.get_node(initial_state);
        node.open_initial();

        open_list->insert(eval_context, initial_state.get_id());
    }

    print_initial_h_values(eval_context);
    if (PLAN_VIS_LOG == plan_vis_log) {
        utils::Timer h_time;
        if (PLAN_VIS_LOG) h_time.reset();
        ap_float h_val = eval_context.get_heuristic_value(heuristics[0]);
        if (PLAN_VIS_LOG) {
        	h_time.stop();
        	g_plan_logger->log_node(
        			initial_state.get_id(),
					initial_state.dump_plan_vis_log(),
					h_val,
					h_time,
					search_space.get_node(initial_state).get_g(),
					initial_state.get_id(),
					test_goal(initial_state),
					true);
        }
    }
}

void EagerSearch::print_checkpoint_line(int g) const {
    cout << "[g=" << g << ", ";
    statistics.print_basic_statistics();
    cout << "]" << endl;
}

void EagerSearch::print_statistics() const {
    if (lazy_evaluator)
        cout << "Lazy re-evaluations: " << num_lazy_reevaluations
             << ", re-queued: " << num_lazy_requeued << endl;
    statistics.print_detailed_statistics();
    search_space.print_statistics();
    pruning_method->print_statistics();
}

SearchStatus EagerSearch::step() {
    pair<SearchNode, bool> n = fetch_next_node();
    if (!n.second) {
        return FAILED;
    }
    SearchNode node = n.first;

    GlobalState s = node.get_state();

	if (PLAN_VIS_LOG == latex_only) {
		g_plan_logger->log_latex_explored(s.get_numeric_state_vals_string());
	}

    if (check_goal_and_set_plan(s))
        return SOLVED;

    vector<const GlobalOperator *> applicable_ops;
    set<const GlobalOperator *> preferred_ops;

    g_successor_generator->generate_applicable_ops(s, applicable_ops);

    /*
      TODO: When preferred operators are in use, a preferred operator will be
      considered by the preferred operator queues even when it is pruned.
    */
    pruning_method->prune_operators(s, applicable_ops);

    // This evaluates the expanded state (again) to get preferred ops
    EvaluationContext eval_context(s, node.get_g(), false, &statistics, true);
    for (Heuristic *heur : preferred_operator_heuristics) {
        /* In an alternation search with unreliable heuristics, it is
           possible that this heuristic considers the state a dead
           end. We only want to ask for preferred operators for
           finite-value heuristics. */
        if (!eval_context.is_heuristic_infinite(heur)) {
            vector<const GlobalOperator *> preferred =
                eval_context.get_preferred_operators(heur);
            preferred_ops.insert(preferred.begin(), preferred.end());
        }
    }

    for (const GlobalOperator *op : applicable_ops) {
        if ((node.get_real_g() + op->get_cost()) >= bound)
            continue;

        GlobalState succ_state = use_symmetry ?
            g_state_registry->get_orbit_successor_state(s, *op) :
            g_state_registry->get_successor_state(s, *op);
        statistics.inc_generated();
        bool is_preferred = (preferred_ops.find(op) != preferred_ops.end());

        SearchNode succ_node = search_space.get_node(succ_state);

        // Previously encountered dead end. Don't re-evaluate.
        if (succ_node.is_dead_end())
            continue;

        // update new path
        if (use_multi_path_dependence || succ_node.is_new()) {
            /*
              Note: we must call reach_state for each heuristic, so
              don't break out of the for loop early.
            */
            for (Heuristic *heuristic : heuristics) {
                heuristic->reach_state(s, *op, succ_state);
            }
        }

        if (succ_node.is_new()) {
            // We have not seen this state before.
            // Evaluate and create a new node.

            // Careful: succ_node.get_g() is not available here yet,
            // hence the stupid computation of succ_g.
            // TODO: Make this less fragile.
            ap_float succ_g = node.get_g() + get_adjusted_cost(*op);

            EvaluationContext eval_context(
                succ_state, succ_g, is_preferred, &statistics);
            statistics.inc_evaluated_states();

            if (open_list->is_dead_end(eval_context)) {
                succ_node.mark_as_dead_end();
                statistics.inc_dead_ends();
                continue;
            }
            utils::Timer h_time;
            if (PLAN_VIS_LOG == plan_vis_log) {h_time.reset();
            assert(false); // todo: code changed here, have to fetch time somewhere else
			}
//            ap_float succ_h = 4;
//  was before:
            ap_float succ_h = eval_context.get_heuristic_value(heuristics[0]);
            if (PLAN_VIS_LOG == plan_vis_log) h_time.stop();

            succ_node.open(node, op);

            open_list->insert(eval_context, succ_state.get_id());
            if (search_progress.check_progress(eval_context)) {
                print_checkpoint_line(succ_node.get_g());
                reward_progress();
            }
            if (PLAN_VIS_LOG == plan_vis_log) {
            	g_plan_logger->log_node(
            			succ_state.get_id(),
						succ_state.dump_plan_vis_log(s),
						succ_h,
    					h_time,
						succ_g,
						s.get_id(),
						test_goal(succ_state),
    					false);
            }
        } else if (succ_node.get_g() > node.get_g() + get_adjusted_cost(*op)) {
            // We found a new cheapest path to an open or closed state.
            if (reopen_closed_nodes) {
                if (succ_node.is_closed()) {
                    /*
                      TODO: It would be nice if we had a way to test
                      that reopening is expected behaviour, i.e., exit
                      with an error when this is something where
                      reopening should not occur (e.g. A* with a
                      consistent heuristic).
                    */
                    statistics.inc_reopened();
                }
                succ_node.reopen(node, op);

                EvaluationContext eval_context(
                    succ_state, succ_node.get_g(), is_preferred, &statistics);

                /*
                  Note: our old code used to retrieve the h value from
                  the search node here. Our new code recomputes it as
                  necessary, thus avoiding the incredible ugliness of
                  the old "set_evaluator_value" approach, which also
                  did not generalize properly to settings with more
                  than one heuristic.

                  Reopening should not happen all that frequently, so
                  the performance impact of this is hopefully not that
                  large. In the medium term, we want the heuristics to
                  remember heuristic values for states themselves if
                  desired by the user, so that such recomputations
                  will just involve a look-up by the Heuristic object
                  rather than a recomputation of the heuristic value
                  from scratch.
                */
                open_list->insert(eval_context, succ_state.get_id());
            } else {
                // If we do not reopen closed nodes, we just update the parent pointers.
                // Note that this could cause an incompatibility between
                // the g-value and the actual path that is traced back.
                succ_node.update_parent(node, op);
            }
            if (PLAN_VIS_LOG == plan_vis_log)
            	g_plan_logger->log_duplicate(succ_state.get_id(),node.get_g() + get_adjusted_cost(*op),s.get_id());
        }
    }

    return IN_PROGRESS;
}

pair<SearchNode, bool> EagerSearch::fetch_next_node() {
    /* TODO: The bulk of this code deals with multi-path dependence,
       which is a bit unfortunate since that is a special case that
       makes the common case look more complicated than it would need
       to be. We could refactor this by implementing multi-path
       dependence as a separate search algorithm that wraps the "usual"
       search algorithm and adds the extra processing in the desired
       places. I think this would lead to much cleaner code. */

    while (true) {
        if (open_list->empty()) {
            cout << "Completely explored state space -- no solution!" << endl;
            // HACK! HACK! we do this because SearchNode has no default/copy constructor
            SearchNode dummy_node = search_space.get_node(g_initial_state());
            return make_pair(dummy_node, false);
        }
        vector<ap_float> last_key_removed;
        StateID id = open_list->remove_min(
            (use_multi_path_dependence || lazy_evaluator) ? &last_key_removed : nullptr);
        // TODO is there a way we can avoid creating the state here and then
        //      recreate it outside of this function with node.get_state()?
        //      One way would be to store GlobalState objects inside SearchNodes
        //      instead of StateIDs
        GlobalState s = g_state_registry->lookup_state(id);
        if (violates_global_constraint(s)) continue;
        SearchNode node = search_space.get_node(s);

        if (node.is_closed())
            continue;

        if (lazy_evaluator) {
            /*
              A* keys are [f, h]: re-evaluate with the queued h as bound;
              if the value rose, queue the state again.
            */
            if (node.is_dead_end())
                continue;
            if (last_key_removed.size() < 2) {
                cerr << "lazy=true needs the A* open list ([f, h] keys)" << endl;
                utils::exit_with(utils::ExitCode::INPUT_ERROR);
            }
            ap_float pushed_h = last_key_removed[1];
            ++num_lazy_reevaluations;
            lazy_evaluator->set_evaluation_bound(pushed_h);
            EvaluationContext eval_context(
                node.get_state(), node.get_g(), false, &statistics);
            bool dead = open_list->is_dead_end(eval_context);
            lazy_evaluator->set_evaluation_bound(
                numeric_limits<ap_float>::infinity());
            ap_float h = dead ? EvaluationResult::INFTY :
                eval_context.get_heuristic_value_or_infinity(lazy_evaluator);
            if (h == EvaluationResult::INFTY) {
                node.mark_as_dead_end();
                statistics.inc_dead_ends();
                continue;
            }
            if (h > pushed_h) {
                ++num_lazy_requeued;
                open_list->insert(eval_context, node.get_state_id());
                continue;
            }
        }

        if (use_multi_path_dependence) {
            assert(last_key_removed.size() == 2);
            if (node.is_dead_end())
                continue;
            ap_float pushed_h = last_key_removed[1];

            if (!node.is_closed()) {
                EvaluationContext eval_context(
                    node.get_state(), node.get_g(), false, &statistics);

                if (open_list->is_dead_end(eval_context)) {
                    node.mark_as_dead_end();
                    statistics.inc_dead_ends();
                    continue;
                }
                if (pushed_h < eval_context.get_result(heuristics[0]).get_h_value()) {
                    assert(node.is_open());
                    open_list->insert(eval_context, node.get_state_id());
                    continue;
                }
            }
        }

        node.close();
        assert(!node.is_dead_end());
        update_f_value_statistics(node);
        statistics.inc_expanded();
        return make_pair(node, true);
    }
}

void EagerSearch::reward_progress() {
    // Boost the "preferred operator" open lists somewhat whenever
    // one of the heuristics finds a state with a new best h value.
    open_list->boost_preferred();
}

void EagerSearch::dump_search_space() const {
    search_space.dump();
}

void EagerSearch::start_f_value_statistics(EvaluationContext &eval_context) {
    if (f_evaluator) {
        ap_float f_value = eval_context.get_heuristic_value(f_evaluator);
        statistics.report_f_value_progress(f_value);
    }
}

/* TODO: HACK! This is very inefficient for simply looking up an h value.
   Also, if h values are not saved it would recompute h for each and every state. */
void EagerSearch::update_f_value_statistics(const SearchNode &node) {
    if (f_evaluator) {
        /*
          TODO: This code doesn't fit the idea of supporting
          an arbitrary f evaluator.
        */
        EvaluationContext eval_context(node.get_state(), node.get_g(), false, &statistics);
        ap_float f_value = eval_context.get_heuristic_value(f_evaluator);
        statistics.report_f_value_progress(f_value);
    }
}

/* TODO: merge this into SearchEngine::add_options_to_parser when all search
         engines support pruning. */
void add_pruning_option(OptionParser &parser) {
    parser.add_option<shared_ptr<PruningMethod>>(
        "pruning",
        "Pruning methods can prune or reorder the set of applicable operators in "
        "each state and thereby influence the number and order of successor states "
        "that are considered.",
        "null()");
}

static SearchEngine *_parse(OptionParser &parser) {
    parser.document_synopsis("Eager best-first search", "");

    parser.add_option<shared_ptr<OpenListFactory>>("open", "open list");
    parser.add_option<bool>("reopen_closed",
                            "reopen closed nodes", "false");
    parser.add_option<ScalarEvaluator *>(
        "f_eval",
        "set evaluator for jump statistics. "
        "(Optional; if no evaluator is used, jump statistics will not be displayed.)",
        OptionParser::NONE);
    parser.add_list_option<Heuristic *>(
        "preferred",
        "use preferred operators of these heuristics", "[]");

    add_pruning_option(parser);
    SearchEngine::add_options_to_parser(parser);
    Options opts = parser.parse();

    EagerSearch *engine = nullptr;
    if (!parser.dry_run()) {
        opts.set<bool>("mpd", false);
        engine = new EagerSearch(opts);
    }

    return engine;
}

static SearchEngine *_parse_astar(OptionParser &parser) {
    parser.document_synopsis(
        "A* search (eager)",
        "A* is a special case of eager best first search that uses g+h "
        "as f-function. "
        "We break ties using the evaluator. Closed nodes are re-opened.");
    parser.document_note(
        "mpd option",
        "This option is currently only present for the A* algorithm and not "
        "for the more general eager search, "
        "because the current implementation of multi-path depedence "
        "does not support general open lists.");
    parser.document_note(
        "Equivalent statements using general eager search",
        "\n```\n--search astar(evaluator)\n```\n"
        "is equivalent to\n"
        "```\n--heuristic h=evaluator\n"
        "--search eager(tiebreaking([sum([g(), h]), h], unsafe_pruning=false),\n"
        "               reopen_closed=true, f_eval=sum([g(), h]))\n"
        "```\n", true);
    parser.add_option<ScalarEvaluator *>("eval", "evaluator for h-value");
    parser.add_option<bool>("mpd",
                            "use multi-path dependence (LM-A*)", "false");
    parser.add_option<bool>(
        "lazy",
        "evaluate a state again when it is taken from the open list, and "
        "put it back if its value has risen; needed by regular(...)",
        "false");
    parser.add_option<GraphCreator *>(
        "symmetry",
        "keep only one of several symmetric states, e.g. "
        "symmetry_state_pruning(symmetries=goal_only)",
        OptionParser::NONE);

    add_pruning_option(parser);
    SearchEngine::add_options_to_parser(parser);
    Options opts = parser.parse();

    EagerSearch *engine = nullptr;
    if (!parser.dry_run()) {
        auto temp = search_common::create_astar_open_list_factory_and_f_eval(opts);
        if (opts.get<bool>("lazy")) {
            temp.first = make_shared<LazyAStarOpenListFactory>(
                temp.second, opts.get<ScalarEvaluator *>("eval"));
        }
        opts.set("open", temp.first);
        opts.set("f_eval", temp.second);
        opts.set("reopen_closed", true);
        if (opts.get<bool>("lazy")) {
            Heuristic *h = dynamic_cast<Heuristic *>(
                opts.get<ScalarEvaluator *>("eval"));
            if (!h) {
                cerr << "astar(lazy=true) needs a heuristic as eval" << endl;
                utils::exit_with(utils::ExitCode::INPUT_ERROR);
            }
            opts.set<Heuristic *>("lazy_evaluator", h);
        }
        vector<Heuristic *> preferred_list;
        opts.set("preferred", preferred_list);
        engine = new EagerSearch(opts);
    }

    return engine;
}

static SearchEngine *_parse_greedy(OptionParser &parser) {
    parser.document_synopsis("Greedy search (eager)", "");
    parser.document_note(
        "Open list",
        "In most cases, eager greedy best first search uses "
        "an alternation open list with one queue for each evaluator. "
        "If preferred operator heuristics are used, it adds an extra queue "
        "for each of these evaluators that includes only the nodes that "
        "are generated with a preferred operator. "
        "If only one evaluator and no preferred operator heuristic is used, "
        "the search does not use an alternation open list but a "
        "standard open list with only one queue.");
    parser.document_note(
        "Closed nodes",
        "Closed node are not re-opened");
    parser.document_note(
        "Equivalent statements using general eager search",
        "\n```\n--heuristic h2=eval2\n"
        "--search eager_greedy([eval1, h2], preferred=h2, boost=100)\n```\n"
        "is equivalent to\n"
        "```\n--heuristic h1=eval1 --heuristic h2=eval2\n"
        "--search eager(alt([single(h1), single(h1, pref_only=true), single(h2), \n"
        "                    single(h2, pref_only=true)], boost=100),\n"
        "               preferred=h2)\n```\n"
        "------------------------------------------------------------\n"
        "```\n--search eager_greedy([eval1, eval2])\n```\n"
        "is equivalent to\n"
        "```\n--search eager(alt([single(eval1), single(eval2)]))\n```\n"
        "------------------------------------------------------------\n"
        "```\n--heuristic h1=eval1\n"
        "--search eager_greedy(h1, preferred=h1)\n```\n"
        "is equivalent to\n"
        "```\n--heuristic h1=eval1\n"
        "--search eager(alt([single(h1), single(h1, pref_only=true)]),\n"
        "               preferred=h1)\n```\n"
        "------------------------------------------------------------\n"
        "```\n--search eager_greedy(eval1)\n```\n"
        "is equivalent to\n"
        "```\n--search eager(single(eval1))\n```\n", true);

    parser.add_list_option<ScalarEvaluator *>("evals", "scalar evaluators");
    parser.add_list_option<Heuristic *>(
        "preferred",
        "use preferred operators of these heuristics", "[]");
    parser.add_option<ap_float>(
        "boost",
        "boost value for preferred operator open lists", "0");

    add_pruning_option(parser);
    SearchEngine::add_options_to_parser(parser);

    Options opts = parser.parse();
    opts.verify_list_non_empty<ScalarEvaluator *>("evals");

    EagerSearch *engine = nullptr;
    if (!parser.dry_run()) {
        opts.set("open", search_common::create_greedy_open_list_factory(opts));
        opts.set("reopen_closed", false);
        opts.set("mpd", false);
        ScalarEvaluator *evaluator = nullptr;
        opts.set("f_eval", evaluator);
        engine = new EagerSearch(opts);
    }
    return engine;
}

static Plugin<SearchEngine> _plugin("eager", _parse);
static Plugin<SearchEngine> _plugin_astar("astar", _parse_astar);
static Plugin<SearchEngine> _plugin_greedy("eager_greedy", _parse_greedy);
}
