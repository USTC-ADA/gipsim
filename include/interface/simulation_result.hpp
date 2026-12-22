#ifndef INTERFACE_SIMULATION_RESULT_HPP
#define INTERFACE_SIMULATION_RESULT_HPP

#include "common/types.hpp"

#if DETAILED_STATS

#include <vector>

#endif // DETAILED_STATS

namespace interface {

#if DETAILED_STATS

struct SimulationResult {
    /**
     * @brief Left-close, right-open interval of time.
     */
    struct TimeInterval {
        common::cycle_t begin, end;
    };

    struct {
        common::cycle_t commit;
        common::cycle_t rob_empty;
        common::cycle_t execution;
        common::cycle_t suspension;
    } cycles;

    std::vector<TimeInterval> suspension_intervals;
};

#else

using SimulationResult = common::cycle_t;

#endif

} // namespace interface

#endif // INTERFACE_SIMULATION_RESULT_HPP
