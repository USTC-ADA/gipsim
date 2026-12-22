#ifndef MODULES_PREFETCHER_PREFETCHER_HPP
#define MODULES_PREFETCHER_PREFETCHER_HPP

#include "common/types.hpp"
#include "interface/module.hpp"
#include "modules/memory/memory.hpp"
#include <cstdint>
#include <span>

namespace modules {

class Prefetcher : public interface::Module {
public:
    /**
     * @brief Observe a cache access event, update internal predictor state, and return candidate line addresses.
     *
     * @param pc        Instruction PC triggering the access (0 if unavailable).
     * @param addr      Physical address of the access.
     * @param req_src   Origin of the memory request.
     * @param can_issue Whether the cache currently has capacity (e.g. free MSHR) to issue prefetches;
     *                  when false, the prefetcher still trains its state without generating candidates.
     * @return          Span of line-aligned physical addresses ordered by prediction distance.
     *                  Valid until the next observe() call on this prefetcher instance.
     */
    virtual std::span<const uint64_t> observe(uint64_t pc, uint64_t addr, RequestSource req_src, bool can_issue) = 0;

    /**
     * @brief Latency (in cycles) between triggering the prefetcher and issuing generated candidates.
     */
    virtual common::cycle_t latency() const noexcept = 0;
};

} // namespace modules

#endif // MODULES_PREFETCHER_PREFETCHER_HPP
