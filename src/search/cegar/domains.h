#ifndef CEGAR_DOMAINS_H
#define CEGAR_DOMAINS_H

#include "../utils/dynamic_bitset.h"
#include "../numeric/interval.h"

#include <ostream>
#include <vector>

namespace cegar {
using Bitset = utils::DynamicBitset<unsigned short>;

/*
  For each variable store a subset of values.

  The underlying data structure is a vector of bitsets.
*/
class Domains {
    std::vector<Bitset> domain_subsets;

public:
    explicit Domains(const std::vector<int> &domain_sizes);
    ~Domains() = default;

    void add(int var, int value);
    void set_single_value(int var, int value);
    void remove(int var, int value);
    void add_all(int var);
    void remove_all(int var);

    bool test(int var, int value) const {
        return domain_subsets[var][value];
    }

    int count(int var) const;
    bool intersects(const Domains &other, int var) const;
    bool is_superset_of(const Domains &other) const;

    friend std::ostream &operator<<(
        std::ostream &os, const Domains &domain_subsets);
};

std::ostream &operator<<(std::ostream &os, const Domains &domains);

class NumericDomains {
    std::vector<Interval> intervals;

public:
    explicit NumericDomains(int number_of_numeric_variables);
    explicit NumericDomains(const std::vector<Interval> &intervals);
    ~NumericDomains() = default;

    void set_lower_bound(int lower_bound, int var);
    void set_upper_bound(int upper_bound, int var);
    void set_interval(const Interval &interval, int var);

    bool intersects(const NumericDomains &other, int var) const;
    bool is_superset_of(const NumericDomains &other) const;
    bool contains(ap_float value, int var) const;
    bool contains(const Interval& interval, int var) const;

    bool test(int var, const Interval& interval) const {
        return (intervals[var] && interval).defined();
    }

    const Interval& get_interval(int var) const {
        return intervals[var];
    }

    bool empty(int var) const;

    friend std::ostream &operator<<(
        std::ostream &os, const NumericDomains &intervals);
};

std::ostream &operator<<(std::ostream &os, const NumericDomains &intervals);
}

#endif
