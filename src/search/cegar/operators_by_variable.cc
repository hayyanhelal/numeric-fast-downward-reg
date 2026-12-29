#include "operators_by_variable.h"

#include "utils.h"

#include "../task_proxy.h"

#include "../numeric_pdbs/numeric_helper.h"

using namespace std;
using namespace numeric_pdb_helper;

namespace cegar {
OperatorsByVariable::OperatorsByVariable(const NumericTaskProxy &numeric_task_proxy)
    : numeric_task_proxy(numeric_task_proxy),
      current_var(-1) {
}

void OperatorsByVariable::build_mentions() {
    const TaskProxy &task_proxy = numeric_task_proxy.get_task_proxy();
    mentions.resize(task_proxy.get_variables().size());
    int op_id = 0;
    for (OperatorProxy op : task_proxy.get_operators()) {
        /*
          The first precondition and the first effect on a variable count, as
          in get_pre and get_eff; without an effect the precondition persists.
        */
        for (EffectProxy effect : op.get_effects()) {
            FactProxy fact = effect.get_fact();
            vector<Mention> &list = mentions[fact.get_variable().get_id()];
            if (list.empty() || list.back().op_id != op_id)
                list.push_back({op_id, UNDEFINED_VALUE, fact.get_value()});
        }
        for (FactProxy fact : op.get_preconditions()) {
            vector<Mention> &list = mentions[fact.get_variable().get_id()];
            if (list.empty() || list.back().op_id != op_id)
                list.push_back({op_id, fact.get_value(), fact.get_value()});
            else if (list.back().pre == UNDEFINED_VALUE)
                list.back().pre = fact.get_value();
        }
        ++op_id;
    }
    facts.pre.assign(op_id, UNDEFINED_VALUE);
    facts.post.assign(op_id, UNDEFINED_VALUE);
}

const OperatorsByVariable::Facts &OperatorsByVariable::get_facts(int var) {
    if (mentions.empty())
        build_mentions();
    if (var != current_var) {
        if (current_var != -1) {
            for (const Mention &m : mentions[current_var]) {
                facts.pre[m.op_id] = UNDEFINED_VALUE;
                facts.post[m.op_id] = UNDEFINED_VALUE;
            }
        }
        for (const Mention &m : mentions[var]) {
            facts.pre[m.op_id] = m.pre;
            facts.post[m.op_id] = m.post;
        }
        current_var = var;
    }
    return facts;
}

const OperatorsByVariable::Numeric &OperatorsByVariable::get_numeric(int var) {
    auto it = numeric.find(var);
    if (it != numeric.end())
        return it->second;
    Numeric &result = numeric[var];
    result.entry_of_op.assign(numeric_task_proxy.get_operators().size(), -1);
    for (const NumericOperatorProxy &op : numeric_task_proxy.get_operators()) {
        bool mentioned = false;
        for (const auto &precondition : op.get_numeric_preconditions())
            mentioned |= precondition->get_var_id() == var;
        char effect = 0;
        ap_float value = 0;
        for (const pair<int, ap_float> &eff : op.get_assign_effects()) {
            if (eff.first == var) {
                effect = 1;
                value = eff.second;
                break;
            }
        }
        if (!effect) {
            for (const pair<int, ap_float> &eff : op.get_additive_effects()) {
                if (eff.first == var) {
                    // Every regular variable is listed, most with "+ 0".
                    if (eff.second != 0) {
                        effect = 2;
                        value = eff.second;
                    }
                    break;
                }
            }
        }
        if (mentioned || effect) {
            result.entry_of_op[op.get_id()] = result.entries.size();
            result.entries.emplace_back(get_numeric_pre(op, var), effect, value);
        }
    }
    return result;
}

Interval OperatorsByVariable::Numeric::get_post(int op_id, const Interval &current) const {
    const Entry &entry = entries[entry_of_op[op_id]];
    Interval applicable = current && entry.pre;
    if (!applicable.defined())
        return applicable;
    if (entry.effect == 1)
        return Interval(entry.value);
    if (entry.effect == 2)
        return Interval(applicable.left + entry.value, applicable.right + entry.value);
    return applicable;
}
}
