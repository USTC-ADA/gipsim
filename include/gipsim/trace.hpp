#ifndef GIPSIM_TRACE_HPP
#define GIPSIM_TRACE_HPP

#include "input/trace_reader.hpp"
#include "interface/trace.hpp"
#include "trace/branch.hpp"
#include "trace/checkpoint.hpp"
#include "trace/common.hpp"
#include "trace/instr.hpp"
#include "trace/ir.hpp"
#include "trace/memory_access.hpp"
#include "trace/mmu.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string_view>

namespace gipsim {

class Trace {
public:
    Trace(const trace::PeriodicCheckpoint & start, const trace::PeriodicCheckpoint & end, const input::TraceReader::PerCoreTrace & core_trace,
          std::span<const trace::MicroOp * const> ir_span, double memory_participation = 1.0, std::string_view evict_from = {},
          std::span<const uint64_t> evict_lines = {})
        : ir_span_(ir_span),
          ptw_paths_(core_trace.ptw_path.begin(), core_trace.ptw_path.size()),
          memory_participation_(memory_participation),
          evict_from_(evict_from),
          evict_lines_(evict_lines),
          instr_ptr_(core_trace.instr.begin() + start.idx.instr),
          instr_end_(core_trace.instr.begin() + end.idx.instr),
          instr_idx_(start.idx.instr),
          instr_count_(end.idx.instr - start.idx.instr),
          access_info_(core_trace.access_info.begin() + start.idx.mem_acc),
          ptw_(core_trace.ptw.begin() + start.idx.mem_acc),
          mem_acc_idx_(start.idx.mem_acc),
          br_target_(core_trace.br_target.begin() + start.idx.br_target),
          vpage_end_(core_trace.instr_vpage_update.end()),
          ptw_update_end_(core_trace.instr_ptw_update.end()),
          instr_cross_end_(core_trace.instr_cross_extra_ptw.end()),
          mem_cross_end_(core_trace.cross_extra_ptw.end()),
          mmu_event_end_(core_trace.mmu_event.end()) {
        if (instr_ptr_ >= instr_end_) { return; }

        next_vpage_ = std::ranges::upper_bound(core_trace.instr_vpage_update, start.idx.instr, {}, &trace::InstrVPageUpdate::instr_idx);
        if (next_vpage_ != core_trace.instr_vpage_update.begin()) { current_vpage_ = (next_vpage_ - 1)->v_page_info; }

        next_ptw_update_ = std::ranges::upper_bound(core_trace.instr_ptw_update, start.idx.instr, {}, &trace::InstrPTWUpdate::instr_idx);
        if (next_ptw_update_ != core_trace.instr_ptw_update.begin()) { current_ptw_path_idx_ = (next_ptw_update_ - 1)->ptw_path_idx; }

        instr_cross_ = std::ranges::lower_bound(core_trace.instr_cross_extra_ptw, start.idx.instr, {}, &trace::InstrCrossExtraPTW::instr_idx);
        mem_cross_ = std::ranges::lower_bound(core_trace.cross_extra_ptw, start.idx.mem_acc, {}, &trace::CrossExtraPTW::mem_acc_idx);
        mmu_event_ = std::ranges::lower_bound(core_trace.mmu_event, start.idx.instr, {}, &trace::MMUEvent::instr_idx);

        update_next_instr_event_();

        while (instr_ptr_ < instr_end_) {
            if (const auto idx = instr_ptr_->uops_idx; idx >= 0) {
                current_uop_ = ir_span_[idx];
                return;
            }
            advance_instr_();
        }
    }

    size_t instr_count() const noexcept { return instr_count_; }
    std::span<const trace::PTWPath> ptw_paths() const noexcept { return ptw_paths_; }
    double memory_participation() const noexcept { return memory_participation_; }
    std::string_view evict_from() const noexcept { return evict_from_; }
    std::span<const uint64_t> evict_lines() const noexcept { return evict_lines_; }

    const trace::MicroOp * peek_micro_op() const noexcept { return current_uop_; }

    void pop_micro_op() noexcept {
        current_uop_ = current_uop_->next();
        if (current_uop_ != nullptr) { return; }

        for (advance_instr_(); instr_ptr_ < instr_end_; advance_instr_()) {
            if (const auto idx = instr_ptr_->uops_idx; idx >= 0) {
                current_uop_ = ir_span_[idx];
                return;
            }
        }
    }

    interface::InstrInfo peek_instr() const noexcept {
        const auto shift = static_cast<uint8_t>(current_vpage_.shift());
        return {
            .idx = instr_idx_,
            .p_addr = instr_ptr_->p_addr,
            .v_addr = reconstruct_vaddr_(current_vpage_.base(), instr_ptr_->p_addr, shift),
            .ptw_path_idx = current_ptw_path_idx_,
            .size = instr_ptr_->size,
            .page_shift = shift,
            .branch_kind = instr_ptr_->branch_kind,
            .is_global = current_vpage_.is_global(),
        };
    }

    std::optional<interface::CrossPageInfo> peek_instr_cross_page() const noexcept {
        if (instr_cross_ != instr_cross_end_ && instr_cross_->instr_idx == instr_idx_) [[unlikely]] {
            return interface::CrossPageInfo{
                .p_addr = instr_cross_->p_page_info.base(),
                .ptw_path_idx = instr_cross_->ptw_path_idx,
                .page_shift = static_cast<uint8_t>(instr_cross_->p_page_info.shift()),
                .is_global = instr_cross_->p_page_info.is_global(),
            };
        }
        return std::nullopt;
    }

    std::optional<trace::MMUEvent> pop_mmu_event() noexcept {
        if (mmu_event_ != mmu_event_end_ && mmu_event_->instr_idx() <= instr_idx_) [[unlikely]] { return *mmu_event_++; }
        return std::nullopt;
    }

    uint64_t pop_br_target() noexcept { return (br_target_++)->p_addr; }

    interface::MemAccessInfo pop_mem_access() noexcept {
        const auto & acc = *access_info_++;
        const auto ptw_idx = (ptw_++)->ptw_path_idx;
        std::optional<interface::CrossPageInfo> cross;
        if (mem_cross_ != mem_cross_end_ && mem_cross_->mem_acc_idx == mem_acc_idx_) [[unlikely]] {
            cross = interface::CrossPageInfo{
                .p_addr = mem_cross_->p_page_info.base(),
                .ptw_path_idx = mem_cross_->ptw_path_idx,
                .page_shift = static_cast<uint8_t>(mem_cross_->p_page_info.shift()),
                .is_global = mem_cross_->p_page_info.is_global(),
            };
            ++mem_cross_;
        }
        ++mem_acc_idx_;
        const auto shift = acc.shift();
        return {
            .p_addr = acc.p_addr(),
            .v_addr = reconstruct_vaddr_(acc.v_page_base(), acc.p_addr(), shift),
            .ptw_path_idx = ptw_idx,
            .access_size = acc.access_size(),
            .page_shift = shift,
            .is_global = acc.is_global(),
            .cross_page = cross,
        };
    }

private:
    static constexpr uint64_t no_event_ = std::numeric_limits<uint64_t>::max();

    static constexpr uint64_t reconstruct_vaddr_(uint64_t v_page_base, uint64_t p_addr, uint8_t page_shift) noexcept {
        if (page_shift == 0) { return p_addr; }
        const uint64_t offset_mask = (uint64_t{ 1 } << page_shift) - 1;
        return (v_page_base & ~offset_mask) | (p_addr & offset_mask);
    }

    void update_next_instr_event_() noexcept {
        next_instr_event_ = std::min({
            instr_cross_ != instr_cross_end_ ? instr_cross_->instr_idx : no_event_,
            next_vpage_ != vpage_end_ ? next_vpage_->instr_idx : no_event_,
            next_ptw_update_ != ptw_update_end_ ? next_ptw_update_->instr_idx : no_event_,
        });
    }

    void advance_instr_() noexcept {
        if (instr_idx_ == next_instr_event_ && instr_cross_ != instr_cross_end_ && instr_cross_->instr_idx == instr_idx_) [[unlikely]] {
            ++instr_cross_;
            update_next_instr_event_();
        }
        ++instr_ptr_;
        ++instr_idx_;
        if (instr_idx_ == next_instr_event_) [[unlikely]] {
            if (next_vpage_ != vpage_end_ && next_vpage_->instr_idx == instr_idx_) {
                current_vpage_ = next_vpage_->v_page_info;
                ++next_vpage_;
            }
            if (next_ptw_update_ != ptw_update_end_ && next_ptw_update_->instr_idx == instr_idx_) {
                current_ptw_path_idx_ = next_ptw_update_->ptw_path_idx;
                ++next_ptw_update_;
            }
            update_next_instr_event_();
        }
    }

    std::span<const trace::MicroOp * const> ir_span_{};
    std::span<const trace::PTWPath> ptw_paths_{};
    double memory_participation_ = 1.0;
    std::string_view evict_from_{};
    std::span<const uint64_t> evict_lines_{};

    const trace::MicroOp * current_uop_ = nullptr;
    const trace::Instr * instr_ptr_ = nullptr;
    const trace::Instr * instr_end_ = nullptr;
    uint64_t instr_idx_ = 0;
    size_t instr_count_ = 0;

    const trace::AccessInfo * access_info_ = nullptr;
    const trace::PTW * ptw_ = nullptr;
    uint64_t mem_acc_idx_ = 0;

    const trace::BrTarget * br_target_ = nullptr;

    const trace::InstrVPageUpdate * next_vpage_ = nullptr;
    const trace::InstrVPageUpdate * vpage_end_ = nullptr;
    trace::PageInfo current_vpage_{ 0, trace::PageInfo::min_offset_len, false };

    const trace::InstrPTWUpdate * next_ptw_update_ = nullptr;
    const trace::InstrPTWUpdate * ptw_update_end_ = nullptr;
    uint32_t current_ptw_path_idx_ = 0;

    const trace::InstrCrossExtraPTW * instr_cross_ = nullptr;
    const trace::InstrCrossExtraPTW * instr_cross_end_ = nullptr;

    const trace::CrossExtraPTW * mem_cross_ = nullptr;
    const trace::CrossExtraPTW * mem_cross_end_ = nullptr;

    const trace::MMUEvent * mmu_event_ = nullptr;
    const trace::MMUEvent * mmu_event_end_ = nullptr;

    uint64_t next_instr_event_ = no_event_;
};

static_assert(interface::trace_like<Trace>);

} // namespace gipsim

#endif // GIPSIM_TRACE_HPP
