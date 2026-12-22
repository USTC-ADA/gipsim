#ifndef TRACE_BRANCH_HPP
#define TRACE_BRANCH_HPP

#include <cstdint>

namespace trace {

/**
 * @brief Stores result for each branch operation.
 */
struct BrTarget {
    uint64_t p_addr;
};
static_assert(sizeof(BrTarget) == 8);

} // namespace trace

#endif // TRACE_BRANCH_HPP
