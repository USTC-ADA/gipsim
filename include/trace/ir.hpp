#ifndef TRACE_IR_HPP
#define TRACE_IR_HPP

#include "common/enum.hpp"
#include "common/pointer.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <ranges>
#include <span>

namespace trace {

/**
 * @brief A micro-op description with trailing info.
 *
 * | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | A | B | C | D | E | F | (bit)
 * |           op class            | type      | cache maint flags |
 * |IF |SB |SA |RB |WB |NS |SQ |__R|        src end offset         |
 * |        dest end offset        |        succ end offset        |
 * |      source register idx      | ...
 * |   destination register idx    | ...
 * |       successor offset        | ...
 */
class MicroOp {
    friend class IrBuilder;

public:
    struct Type : common::EnumBase<uint8_t> {
        INIT_ENUM;

        ADD_ENUM_VALUE(TRIVIAL, 0);
        ADD_ENUM_VALUE(BRANCH, 1);
        ADD_ENUM_VALUE(LOAD, 2);
        ADD_ENUM_VALUE(STORE, 3);
        ADD_ENUM_VALUE(TRANSLATE, 4);
        ADD_ENUM_VALUE(CACHE_MAINTAIN, 5);
        ADD_ENUM_VALUE(_COUNT, 6);
    };

    struct CacheMaintFlags : common::EnumBase<uint8_t> {
        INIT_ENUM;

        ADD_ENUM_VALUE(NONE, 0);

        ADD_ENUM_VALUE(CLEAN, 1);
        ADD_ENUM_VALUE(INVALIDATE, 2);
        ADD_ENUM_VALUE(STOP_AT_POU, 4);
    };

    struct Flags {
        uint8_t is_final : 1;
        uint8_t serialize_before : 1;
        uint8_t serialize_after : 1;
        uint8_t read_barrier : 1;
        uint8_t write_barrier : 1;
        uint8_t non_speculative : 1;
        uint8_t squash_after : 1;
        uint8_t __reserved : 1 = 0;
    };

private:
    // corresponding to gem5 OpClass, determining execution port using
    uint8_t op_class_;

    // uop type, determining simulation control flow
    Type::underlying_t type_ : 3;
    // cache maintenance flags
    CacheMaintFlags::underlying_t cache_maint_flags_ : 5;

    // flags
    Flags flags_;

    // trailing info layout
    // <micro-op> [<source-register> ...] [<destination-register> ...] [<successor-register> ...]
    uint8_t src_end_offset_;
    uint8_t dest_end_offset_;
    uint8_t succ_end_offset_;

private:
    MicroOp(uint8_t op_class, Type type, CacheMaintFlags cache_maint_flags, Flags flags, std::span<const uint8_t> src_span, std::span<const uint8_t> dest_span,
            std::span<const uint8_t> succ_span)
        : op_class_(op_class),
          type_(type),
          cache_maint_flags_(cache_maint_flags),
          flags_(flags),
          src_end_offset_(sizeof(MicroOp) + std::ranges::size(src_span)),
          dest_end_offset_(src_end_offset_ + std::ranges::size(dest_span)),
          succ_end_offset_(dest_end_offset_ + std::ranges::size(succ_span)) {
        std::ranges::copy(src_span, common::offset_as<uint8_t>(this, sizeof(MicroOp)));
        std::ranges::copy(dest_span, common::offset_as<uint8_t>(this, src_end_offset_));
        std::ranges::copy(succ_span, common::offset_as<uint8_t>(this, dest_end_offset_));
    }
    MicroOp(const MicroOp &) = delete;
    MicroOp(MicroOp &&) = delete;
    MicroOp & operator=(const MicroOp &) = delete;
    MicroOp & operator=(MicroOp &&) = delete;
    ~MicroOp() = default;

    static size_t precompute_size(std::span<const uint8_t> src_span, std::span<const uint8_t> dest_span, std::span<const uint8_t> succ_span) {
        return
            // not aligned in fact
            common::alignup_to<alignof(MicroOp)>(
                // size of structure itself
                sizeof(MicroOp) +
                // source register number
                std::ranges::size(src_span) +
                // destination register number
                std::ranges::size(dest_span) +
                // dependent micro op number
                std::ranges::size(succ_span));
    }

public:
    uint8_t op_class() const noexcept { return op_class_; }

    std::span<const uint8_t> src_regs() const noexcept {
        return { common::offset_as<uint8_t>(this, sizeof(MicroOp)), common::offset_as<uint8_t>(this, src_end_offset_) };
    }
    std::span<const uint8_t> dest_regs() const noexcept {
        return { common::offset_as<uint8_t>(this, src_end_offset_), common::offset_as<uint8_t>(this, dest_end_offset_) };
    }
    std::span<const uint8_t> successors() const noexcept {
        return { common::offset_as<uint8_t>(this, dest_end_offset_), common::offset_as<uint8_t>(this, succ_end_offset_) };
    }

    Type type() const noexcept { return type_; }
    CacheMaintFlags cache_maint_flags() const noexcept { return cache_maint_flags_; }
    Flags flags() const noexcept { return flags_; }

    const MicroOp * next() const noexcept { return flags_.is_final ? nullptr : common::offset_as<const MicroOp>(this, succ_end_offset_); }

    size_t storage_size() const noexcept { return common::alignup_to<alignof(MicroOp)>(succ_end_offset_); }
};
static_assert(sizeof(MicroOp) == 6);

} // namespace trace

#endif // TRACE_IR_HPP
