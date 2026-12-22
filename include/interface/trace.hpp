#ifndef INTERFACE_TRACE_HPP
#define INTERFACE_TRACE_HPP

#include "trace/instr.hpp"
#include "trace/ir.hpp"
#include "trace/mmu.hpp"
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace interface {

/**
 * @brief Translation info for the second page when an instruction fetch or memory access spans a page boundary.
 */
struct CrossPageInfo {
    uint64_t p_addr;       // physical start address (page-aligned) of the second page
    uint32_t ptw_path_idx; // index into ptw_paths() for the second page
    uint8_t page_shift;    // log2(page_size) of the second page (e.g. 12, 21, 30)
    bool is_global;        // global bit of the second page mapping
};

/**
 * @brief Architectural & translation metadata of the instruction owning the current micro-op.
 */
struct InstrInfo {
    uint64_t idx;          // instruction index in the core trace stream
    uint64_t p_addr;       // physical PC
    uint64_t v_addr;       // virtual PC
    uint32_t ptw_path_idx; // index into ptw_paths()
    uint8_t size;          // instruction length in bytes
    uint8_t page_shift;    // log2(page_size) of the instruction page
    trace::Instr::BranchKind branch_kind;
    bool is_global; // global bit of the instruction page mapping
};

/**
 * @brief Complete metadata for one LOAD / STORE micro-op's memory access.
 */
struct MemAccessInfo {
    uint64_t p_addr;       // physical address
    uint64_t v_addr;       // virtual address
    uint32_t ptw_path_idx; // index into ptw_paths()
    uint8_t access_size;   // access width in bytes
    uint8_t page_shift;    // log2(page_size) of the data page
    bool is_global;        // global bit of the data page mapping
    std::optional<CrossPageInfo> cross_page;
};

template <typename Trace>
concept trace_like = requires (Trace & t, const Trace & ct) {
    // Segment-level metadata
    { ct.instr_count() } -> std::same_as<size_t>;
    { ct.ptw_paths() } -> std::same_as<std::span<const trace::PTWPath>>;
    { ct.memory_participation() } -> std::same_as<double>;
    { ct.evict_from() } -> std::same_as<std::string_view>;
    { ct.evict_lines() } -> std::same_as<std::span<const uint64_t>>;

    // Micro-op stream (nullptr indicates end of segment)
    { ct.peek_micro_op() } -> std::same_as<const trace::MicroOp *>;
    { t.pop_micro_op() } -> std::same_as<void>;

    // Current instruction metadata (valid while peek_micro_op() != nullptr)
    { ct.peek_instr() } -> std::same_as<InstrInfo>;
    { ct.peek_instr_cross_page() } -> std::same_as<std::optional<CrossPageInfo>>;

    // Pending MMU invalidation events due at or before the current instruction
    { t.pop_mmu_event() } -> std::same_as<std::optional<trace::MMUEvent>>;

    // Side streams consumed once per BRANCH / LOAD / STORE micro-op
    { t.pop_br_target() } -> std::same_as<uint64_t>;
    { t.pop_mem_access() } -> std::same_as<MemAccessInfo>;
};

} // namespace interface

#endif // INTERFACE_TRACE_HPP
