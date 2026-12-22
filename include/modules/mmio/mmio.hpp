#ifndef MODULES_MMIO_MMIO_HPP
#define MODULES_MMIO_MMIO_HPP

#include "common/types.hpp"
#include "interface/module.hpp"
#include <cstdint>

namespace modules {

class Mmio : public interface::Module {
public:
    /**
     * @brief Result of Mmio::store.
     *
     * When is_posted is true, the store is accepted at posted_cycle and completes at posted_cycle + write_latency.
     * When is_posted is false, write_latency is 0 and posted_cycle equals the completion cycle.
     */
    struct StoreResult {
        common::cycle_t posted_cycle;
        uint32_t write_latency;
        bool is_posted;

        constexpr common::cycle_t completed_cycle() const noexcept { return posted_cycle + write_latency; }
    };
    static_assert(sizeof(StoreResult) == 16);

    virtual common::cycle_t load(common::cycle_t start, uint64_t addr) = 0;
    virtual StoreResult store(common::cycle_t start, uint64_t addr) = 0;
};

} // namespace modules

#endif // MODULES_MMIO_MMIO_HPP
