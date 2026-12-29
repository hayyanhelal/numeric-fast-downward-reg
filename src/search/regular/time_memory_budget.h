#ifndef REGULAR_TIME_MEMORY_BUDGET_H
#define REGULAR_TIME_MEMORY_BUDGET_H

namespace regular_heuristic {
/*
  Space-time tradeoff (SpT): time and memory should be used up together. The search uses memory; LPs and refinements of the
  abstraction only use time. They are allowed while the used share of the time is below the used share of the memory.

  Limits: the environment variable PLANNER_TIME_LIMIT in seconds (default: 1800; the driver sets it if there is a time limit for the
  search), and the limit of the address space of the process (without one, only the guaranteed share of the time is used).
*/
class TimeMemoryBudget {
    // Together, LPs and refinements may always use this share of the time.
    const double guaranteed_share;
    double time_limit;
    double memory_limit;      // KB, 0: none
    double memory_at_start;   // KB, < 0: not measured yet
    double memory;            // KB used by the search, measured now and then
    double own_memory;        // KB of the LPs, abstractions and dual functions, which do not count as used by the search
    double largest_step;      // KB, the most that an LP or refinement needed
    double used_seconds;      // by all LPs and refinements
    long long num_checks;
public:
    explicit TimeMemoryBudget(double guaranteed_share);

    double get_guaranteed_share() const {return guaranteed_share; }
    double get_time_limit() const {return time_limit; }
    double get_memory_share() const;
    void add_seconds(double seconds) {used_seconds += seconds; }
    void add_own_memory(double kb) {own_memory += kb; }

    // Seconds until the used share of the time reaches the used share of the memory.
    double seconds_ahead();
    /*
      For the states number 1, 2, 4, 8, ... taken from the open list, when both shares are still small: half of the time so far plus
      log2(time limit) seconds, and at most the guaranteed share of the whole time limit (own_seconds: used so far).
    */
    double early_seconds(double own_seconds) const;
    // Does a step that needs growth times the memory of the largest one so far fit into the free memory?
    bool fits_into_memory(double growth) const;

    // Measures what an LP or refinement needs, and what it leaves behind.
    class Step {
        TimeMemoryBudget &budget;
        const double living_memory;
        const double address_space;
        const double peak_memory;
    public:
        explicit Step(TimeMemoryBudget &budget);
        ~Step();
    };
};

// Memory of all living objects in KB: the heap without freed memory that waits for reuse.
double get_living_memory_in_kb();
}

#endif
