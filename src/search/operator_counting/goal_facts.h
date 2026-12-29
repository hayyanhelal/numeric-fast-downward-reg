#ifndef OPERATOR_COUNTING_GOAL_FACTS_H
#define OPERATOR_COUNTING_GOAL_FACTS_H

#include "../globals.h"
#include "../task_proxy.h"

#include <algorithm>
#include <map>
#include <utility>
#include <vector>

namespace operator_counting {
/*
  Facts that hold in every goal state: the goals, and for a derived goal the conditions that all of its axioms have in
  common (a derived fact other than the default holds only if one of its axioms is applied). In drone, for example, the
  only goal is a derived fact whose single axiom has all propositional goals as conditions. Result: variable -> value.
*/
inline std::map<int, int> get_goal_facts(const TaskProxy &task_proxy) {
    std::map<int, int> facts;
    std::vector<std::pair<int, int>> open;
    for (FactProxy goal : task_proxy.get_goals())
        open.emplace_back(goal.get_variable().get_id(), goal.get_value());
    while (!open.empty()) {
        std::pair<int, int> fact = open.back();
        open.pop_back();
        if (!facts.insert(fact).second)
            continue;
        if (g_axiom_layers[fact.first] < 0 || g_default_axiom_values[fact.first] == fact.second)
            continue;
        bool first = true;
        std::vector<std::pair<int, int>> common;
        for (OperatorProxy axiom : task_proxy.get_axioms()) {
            for (EffectProxy effect : axiom.get_effects()) {
                if (effect.get_fact().get_variable().get_id() != fact.first || effect.get_fact().get_value() != fact.second)
                    continue;
                std::vector<std::pair<int, int>> conditions;
                for (FactProxy condition : effect.get_conditions())
                    conditions.emplace_back(condition.get_variable().get_id(), condition.get_value());
                // the precondition of an axiom is the value that its variable has before
                for (FactProxy condition : axiom.get_preconditions())
                    if (condition.get_variable().get_id() != fact.first)
                        conditions.emplace_back(condition.get_variable().get_id(), condition.get_value());
                if (first) {
                    common = conditions;
                } else {
                    common.erase(std::remove_if(common.begin(), common.end(), [&](const std::pair<int, int> &c) {
                        return std::find(conditions.begin(), conditions.end(), c) == conditions.end();
                    }), common.end());
                }
                first = false;
            }
        }
        open.insert(open.end(), common.begin(), common.end());
    }
    return facts;
}
}

#endif
