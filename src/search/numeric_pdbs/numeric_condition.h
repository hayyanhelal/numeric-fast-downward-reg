#ifndef NUMERIC_PDBS_NUMERIC_CONDITION_H
#define NUMERIC_PDBS_NUMERIC_CONDITION_H

#include "arithmetic_expression.h"

namespace numeric_condition {
class RegularNumericCondition {
    std::shared_ptr<arithmetic_expression::ArithmeticExpression> lhs;
    comp_operator c_op;
    std::shared_ptr<arithmetic_expression::ArithmeticExpression> rhs;
    // see NumericTaskProxy::scale_to_integers
    ap_float scale = 1;
public:
    RegularNumericCondition(const std::shared_ptr<arithmetic_expression::ArithmeticExpression> &lhs,
                            comp_operator c_op,
                            const std::shared_ptr<arithmetic_expression::ArithmeticExpression> &rhs)
        : lhs(lhs->simplify()), c_op(c_op), rhs(rhs->simplify()) {
        // there can be at most one regular numeric variable in the expression
#ifndef NDEBUG
        std::vector<int> var_ids;
        lhs->add_var_ids(var_ids);
        rhs->add_var_ids(var_ids);
        assert(var_ids.size() <= 1);
#endif
    }

    ~RegularNumericCondition() = default;

    int get_var_id() const {
        std::vector<int> var_ids;
        if (rhs->is_constant()) {
            assert(!lhs->is_constant());
            lhs->add_var_ids(var_ids);
        } else {
            rhs->add_var_ids(var_ids);
        }
        assert(var_ids.size() == 1);
        return var_ids[0];
    }

    std::string get_name() const;

    // checks if the condition is satisfied if the variable get_var_id() has this value
    bool satisfied(ap_float value) const;

    void set_scale(ap_float scale_) {
        scale = scale_;
    }

    ap_float get_constant() const {
        ap_float constant = get_unscaled_constant();
        return scale == 1 ? constant : std::round(constant * scale);
    }

    ap_float get_unscaled_constant() const {
        if (!lhs->is_constant()) {
            assert(rhs->is_constant());
            // rhs must be constant
            ap_float c = rhs->evaluate();
            ap_float m = lhs->get_multiplier();
            ap_float s = lhs->get_summand();
            assert(m == 1 || m == -1);
            return c * m - s;
        } else if (!rhs->is_constant()) {
            assert(lhs->is_constant());
            // lhs must be constant
            ap_float c = lhs->evaluate();
            ap_float m = rhs->get_multiplier();
            ap_float s = rhs->get_summand();
            assert(m == 1 || m == -1);
            return c * m - s;
        }
        return 0;
    }

    comp_operator get_compare_operator() const {
        assert(!is_constant());
        assert(c_op != comp_operator::ue);
        bool invert = false;
        if (!lhs->is_constant() && lhs->get_multiplier() < 0) {
            assert(rhs->is_constant());
            invert = true;
        } else if (!rhs->is_constant() && rhs->get_multiplier() < 0) {
            assert(lhs->is_constant());
            invert = true;
        }

        enum comp_operator result = c_op;
        if (invert) {
            if (c_op == comp_operator::lt)
                result = comp_operator::gt;
            else if (c_op == comp_operator::le)
                result = comp_operator::ge;
            else if (c_op == comp_operator::gt)
                result = comp_operator::lt;
            else if (c_op == comp_operator::ge)
                result = comp_operator::le;
        }
        return result;
    }

    bool is_constant() const {
        return lhs->is_constant() && rhs->is_constant();
    }
};
}

#endif
