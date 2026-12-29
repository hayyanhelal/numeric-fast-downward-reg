#include "domains.h"

#include <sstream>

using namespace std;

namespace cegar {
Domains::Domains(const vector<int> &domain_sizes) {
    domain_subsets.reserve(domain_sizes.size());
    for (int domain_size : domain_sizes) {
        Bitset domain(domain_size);
        domain.set();
        domain_subsets.push_back(move(domain));
    }
}

void Domains::add(int var, int value) {
    domain_subsets[var].set(value);
}

void Domains::remove(int var, int value) {
    domain_subsets[var].reset(value);
}

void Domains::set_single_value(int var, int value) {
    remove_all(var);
    add(var, value);
}

void Domains::add_all(int var) {
    domain_subsets[var].set();
}

void Domains::remove_all(int var) {
    domain_subsets[var].reset();
}

int Domains::count(int var) const {
    return domain_subsets[var].count();
}

bool Domains::intersects(const Domains &other, int var) const {
    return domain_subsets[var].intersects(other.domain_subsets[var]);
}

bool Domains::is_superset_of(const Domains &other) const {
    int num_vars = domain_subsets.size();
    for (int var = 0; var < num_vars; ++var) {
        if (!other.domain_subsets[var].is_subset_of(domain_subsets[var]))
            return false;
    }
    return true;
}

ostream &operator<<(ostream &os, const Domains &domains) {
    int num_vars = domains.domain_subsets.size();
    string var_sep = "";
    os << "<";
    for (int var = 0; var < num_vars; ++var) {
        const Bitset &domain = domains.domain_subsets[var];
        vector<int> values;
        for (size_t value = 0; value < domain.size(); ++value) {
            if (domain[value])
                values.push_back(value);
        }
        assert(!values.empty());
        // if (values.size() < domain.size()) {
        os << var_sep << var << "={";
        string value_sep = "";
        for (int value : values) {
            os << value_sep << value;
            value_sep = ",";
        }
        os << "}";
        var_sep = ",";
        // }
    }
    return os << ">";
}

NumericDomains::NumericDomains(int number_of_numeric_variables)
    : intervals(number_of_numeric_variables, Interval(-::INF, ::INF)) {}

NumericDomains::NumericDomains(const std::vector<Interval> &intervals)
    : intervals(intervals) {
    assert(std::all_of(intervals.begin(), intervals.end(), [](const Interval &interval) {
                           return interval.defined() && !interval.left_open && !interval.right_open;
                       }));
}

void NumericDomains::set_lower_bound(int lower_bound, int var) {
    intervals[var].left = lower_bound;
}

void NumericDomains::set_upper_bound(int upper_bound, int var) {
    intervals[var].right = upper_bound;
}

void NumericDomains::set_interval(const Interval &interval, int var) {
    intervals[var] = interval;
}

bool NumericDomains::intersects(const NumericDomains &other, int var) const {
    return (other.intervals[var] && intervals[var]).defined();
}

bool NumericDomains::is_superset_of(const NumericDomains &other) const {
    for (size_t var = 0; var < intervals.size(); ++var) {
        if (!intervals[var].contains(other.intervals[var]))
            return false;
    }
    return true;
}

bool NumericDomains::contains(ap_float value, int var) const {
    return intervals[var].contains(value);
}

bool NumericDomains::contains(const Interval &interval, int var) const {
    return intervals[var].contains(interval);
}

bool NumericDomains::empty(int var) const {
    return !intervals[var].defined();
}

ostream &operator<<(ostream &os, const NumericDomains &intervals) {
    int num_vars = intervals.intervals.size();
    string var_sep = "";
    os << "<";
    for (int var = 0; var < num_vars; ++var) {
        os << var << "=" << intervals.intervals[var];
        if (var != num_vars - 1)
            os << ", ";
    }
    return os << ">";
}
}
