#include "time_memory_budget.h"

#include "../utils/system.h"
#include "../utils/timer.h"

#include <malloc.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>

using namespace std;

namespace regular_heuristic {
double get_living_memory_in_kb() {
#if defined(__GLIBC__) && __GLIBC_PREREQ(2, 33)
    struct mallinfo2 info = mallinfo2();
    return (static_cast<double>(info.uordblks) + static_cast<double>(info.hblkhd)) / 1024;
#else
    return utils::get_peak_memory_in_kb();
#endif
}

// Address space in use, which the memory limit refers to.
static double get_address_space_in_kb() {
    double pages = 0;
    ifstream("/proc/self/statm") >> pages;
    return pages * sysconf(_SC_PAGESIZE) / 1024;
}

TimeMemoryBudget::TimeMemoryBudget(double guaranteed_share)
    : guaranteed_share(guaranteed_share), time_limit(1800), memory_limit(0), memory_at_start(-1), memory(0), own_memory(0),
      largest_step(0), used_seconds(0), num_checks(0) {
    const char *seconds = getenv("PLANNER_TIME_LIMIT");
    if (seconds && atof(seconds) > 0)
        time_limit = atof(seconds);
    rlimit limit;
    if (getrlimit(RLIMIT_AS, &limit) == 0 && limit.rlim_cur != RLIM_INFINITY)
        memory_limit = limit.rlim_cur / 1024.0;
    cout << "Space-time tradeoff: time limit " << time_limit << "s, memory limit ";
    if (memory_limit > 0)
        cout << memory_limit / 1024 << " MB" << endl;
    else
        cout << "none (only " << 100 * guaranteed_share << "% of the time for LPs and refinements)" << endl;
}

double TimeMemoryBudget::get_memory_share() const {
    double available = memory_limit - memory_at_start - max(0.0, own_memory);
    return available > 0 && memory_at_start >= 0 ? max(0.0, (memory - memory_at_start) / available) : 0;
}

double TimeMemoryBudget::seconds_ahead() {
    if (num_checks++ % 1024 == 0) {
        memory = get_living_memory_in_kb() - own_memory;
        if (memory_at_start < 0)
            memory_at_start = memory;
    }
    return time_limit * get_memory_share() - utils::g_timer();
}

double TimeMemoryBudget::early_seconds(double own_seconds) const {
    return min(utils::g_timer() - 2 * used_seconds + log2(max(1.0, time_limit)), guaranteed_share * time_limit - own_seconds);
}

bool TimeMemoryBudget::fits_into_memory(double growth) const {
    if (memory_limit <= 0)
        return true;
    // Growing: only while the next step needs a small part of the memory. Otherwise a large LP would soon be the last one.
    if (growth > 1 && growth * largest_step > guaranteed_share * memory_limit)
        return false;
    return get_address_space_in_kb() + growth * largest_step <= memory_limit;
}

TimeMemoryBudget::Step::Step(TimeMemoryBudget &budget)
    : budget(budget), living_memory(get_living_memory_in_kb()), address_space(get_address_space_in_kb()),
      peak_memory(utils::get_peak_memory_in_kb()) {
}

TimeMemoryBudget::Step::~Step() {
    double left = get_living_memory_in_kb() - living_memory;
    budget.add_own_memory(left);
    double new_peak = utils::get_peak_memory_in_kb();
    budget.largest_step = max(budget.largest_step, new_peak > peak_memory ? new_peak - address_space : left);
}
}
