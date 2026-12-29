#ifndef CEGAR_OPERATORS_BY_VARIABLE_H
#define CEGAR_OPERATORS_BY_VARIABLE_H

#include "../numeric/interval.h"

#include <unordered_map>
#include <vector>

namespace numeric_pdb_helper {
class NumericTaskProxy;
}

namespace cegar {
/*
  Preconditions and effects of all operators, grouped by variable.

  Splitting an abstract state needs the pre- and postcondition of every
  operator on the split variable. Most operators do not mention the variable,
  so reading them from this index is much faster than searching the
  preconditions and effects of every operator at every split. The values are
  those of get_pre, get_post and get_numeric_post (utils.h).
*/
class OperatorsByVariable {
public:
    struct Facts {
        std::vector<int> pre;  // for every operator, UNDEFINED_VALUE if none
        std::vector<int> post;
    };

    // Precondition and effect of the operators on one numeric variable.
    class Numeric {
        friend class OperatorsByVariable;
        struct Entry {
            Interval pre;
            char effect; // 0: none, 1: assign, 2: add
            ap_float value;
            Entry(const Interval &pre, char effect, ap_float value)
                : pre(pre), effect(effect), value(value) {}
        };
        std::vector<Entry> entries;
        std::vector<int> entry_of_op; // -1: the operator does not mention the variable
public:
        bool mentions(int op_id) const {
            return entry_of_op[op_id] != -1;
        }
        /* As get_numeric_post, only for operators that mention the variable
           (for all others the interval stays the same). */
        Interval get_post(int op_id, const Interval &current) const;
    };

private:
    const numeric_pdb_helper::NumericTaskProxy &numeric_task_proxy;

    struct Mention {
        int op_id;
        int pre;
        int post;
    };
    std::vector<std::vector<Mention>> mentions; // by variable, built on first use
    Facts facts;
    int current_var;

    std::unordered_map<int, Numeric> numeric; // by variable, built on first use

    void build_mentions();

public:
    explicit OperatorsByVariable(const numeric_pdb_helper::NumericTaskProxy &numeric_task_proxy);

    // The result is valid until the next call.
    const Facts &get_facts(int var);
    const Numeric &get_numeric(int var);
};
}

#endif
