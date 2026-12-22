#ifndef MODULES_MEMORY_MEMORY_HPP
#define MODULES_MEMORY_MEMORY_HPP

#include "common/enum.hpp"
#include "common/types.hpp"
#include "interface/module.hpp"
#include <cstdint>
#include <span>

namespace modules {

struct RequestSource : common::EnumBase<uint8_t> {
    INIT_ENUM;

    ADD_ENUM_VALUE(_NONE, -1);
    ADD_ENUM_VALUE(DATA_ACCESS, 0);
    ADD_ENUM_VALUE(INSTR_ACCESS, 1);
    ADD_ENUM_VALUE(PAGE_TABLE_WALK, 2);
    ADD_ENUM_VALUE(PREFETCH, 3);
    ADD_ENUM_VALUE(WRITEBACK, 4);
    ADD_ENUM_VALUE(_COUNT, 5);
};

class Memory : public interface::Module {
public:
    virtual common::cycle_t load(common::cycle_t start_cycle, uint64_t addr, uint64_t pc, RequestSource req_src) = 0;
    virtual common::cycle_t store(common::cycle_t start_cycle, uint64_t addr, uint64_t pc, RequestSource req_src) = 0;
};

class Cache : public Memory {
public:
    struct MaintainFlags : common::EnumBase<uint8_t> {
        INIT_ENUM;

        ADD_ENUM_VALUE(NONE, 0);
        ADD_ENUM_VALUE(CLEAN, 1);
        ADD_ENUM_VALUE(INVALIDATE, 2);
    };

    // maintenance interface for cpu; signal spreads top-down (depth < 0 propagates to PoC)
    virtual common::cycle_t maintain(common::cycle_t start_cycle, MaintainFlags flags, uint64_t addr, int depth) = 0;

    // coherence eviction interface; signal spreads bottom-up
    // `addresses` must be sorted in ascending order and deduplicated
    virtual void evict(std::span<const uint64_t> addresses, bool allow_snoop) = 0;

    // cache hierarchy reverse-link & traversal hooks
    virtual void connect_upper_cache(Cache * upper) = 0;
    virtual void disconnect_upper_cache(Cache * upper) = 0;
    virtual Cache * lower_cache() const noexcept = 0;
};

} // namespace modules

#endif // MODULES_MEMORY_MEMORY_HPP
