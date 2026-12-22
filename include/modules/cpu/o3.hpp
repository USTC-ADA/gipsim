#ifndef MODULES_CPU_O3_HPP
#define MODULES_CPU_O3_HPP

#include "common/circular_queue.hpp"
#include "common/log.hpp"
#include "common/types.hpp"
#include "interface/module.hpp"
#include "interface/simulation_result.hpp"
#include "interface/trace.hpp"
#include "modules/branch_predictor/branch_predictor.hpp"
#include "modules/cpu/cpu.hpp"
#include "modules/memory/memory.hpp"
#include "modules/mmio/mmio.hpp"
#include "modules/mmu/mmu.hpp"
#include "trace/ir.hpp"
#include "trace/mmu.hpp"
#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <span>
#include <string>
#include <utility>
#include <vector>

#if DETAILED_STATS

#include "common/moment_accumulator.hpp"
#include "interface/stats.hpp"

#endif // DETAILED_STATS

namespace modules {

namespace _details {

struct RobSlot;

// Inline first-waiter list: avoids heap allocation for the common single-consumer case.
class RobSlotSuccessors {
public:
    void push_back(RobSlot * slot) {
        if (size_ == 0) { first_ = slot; }
        else {
            if (size_ > capacity_) [[unlikely]] {
                const uint32_t next_cap = std::max<uint32_t>(4, 2 * capacity_);
                auto next = std::make_unique<RobSlot *[]>(next_cap);
                std::copy_n(extra_.get(), size_ - 1, next.get());
                extra_ = std::move(next);
                capacity_ = next_cap;
            }
            extra_[size_ - 1] = slot;
        }
        ++size_;
    }

    template <typename F> void visit(F && callback) {
        if (size_ != 0) { callback(first_); }
        for (uint32_t i = 1; i < size_; ++i) { callback(extra_[i - 1]); }
    }

    void clear() noexcept { size_ = 0; }

private:
    RobSlot * first_ = nullptr;
    std::unique_ptr<RobSlot *[]> extra_;
    uint32_t size_ = 0;
    uint32_t capacity_ = 0;
};

// Hot scheduling fields occupy cache line 0; cold memory-access metadata occupies cache line 1.
struct alignas(64) RobSlot {
    static constexpr uint16_t invalid_slot_idx = std::numeric_limits<uint16_t>::max();
    static constexpr uint16_t invalid_store_buffer_entry = std::numeric_limits<uint16_t>::max();
    static constexpr common::cycle_t invalid_cycle = std::numeric_limits<common::cycle_t>::max();

    enum class Status : uint8_t { BEFORE_ISSUE, BEFORE_RETIRE };

    // --- Cache line 0 (64 bytes) ---
    const trace::MicroOp * micro_op_ptr = nullptr;
    uint64_t fetch_idx = 0;
    common::cycle_t result_ready_cycle = 0;
    union {
        common::cycle_t renamed_cycle = 0;
        common::cycle_t committed_cycle;
    };
    RobSlotSuccessors successors;
    Status status = Status::BEFORE_ISSUE;
    MemoryAccessFlags memory_flags = MemoryAccessFlags::NONE;
    uint8_t issue_port = 0;
    uint8_t dependency_countdown = 0;
    bool address_prepared = false;
    bool non_speculative = false;
    uint16_t store_buffer_entry = invalid_store_buffer_entry;

    // --- Cache line 1 (64 bytes) ---
    uint64_t memory_paddr = 0;
    union {
        uint64_t memory_vaddr = 0;
        common::cycle_t memory_execute_ready_cycle;
    };
    uint64_t memory_pc = 0;
    uint64_t memory_vpc = 0;
    uint64_t memory_block = 0;
    union {
        uint64_t memory_next_paddr = 0;
        common::cycle_t store_response_cycle;
    };
    uint32_t memory_ptw_path_idx = 0;
    uint16_t memory_waiter_head = invalid_slot_idx;
    uint16_t memory_waiter_next = invalid_slot_idx;
    uint8_t memory_page_shift = 0;
    uint8_t memory_next_page_shift = 0;
    bool memory_is_global = false;
    bool memory_next_is_global = false;

#if DETAILED_STATS
    common::cycle_t stats_fetched = 0;
    common::cycle_t stats_memory_begin = invalid_cycle;
    common::cycle_t stats_memory_end = invalid_cycle;
#endif
};
#if !DETAILED_STATS
static_assert(sizeof(RobSlot) == 128);
#endif

// Fixed-capacity bucket for ready ROB slots (preallocated to 2 * (rob_size + 1) to avoid hot-path reallocation).
class RobReadyBucket {
public:
    void reserve(size_t capacity) { entries_ = std::make_unique<RobSlot *[]>(capacity); }
    void push_back(RobSlot * slot) noexcept { entries_[size_++] = slot; }
    RobSlot * operator[](size_t index) const noexcept { return entries_[index]; }
    RobSlot *& operator[](size_t index) noexcept { return entries_[index]; }
    RobSlot ** begin() noexcept { return entries_.get(); }
    size_t size() const noexcept { return size_; }
    void erase(RobSlot ** first, RobSlot ** last) noexcept {
        std::move(last, entries_.get() + size_, first);
        size_ -= static_cast<size_t>(last - first);
    }

private:
    std::unique_ptr<RobSlot *[]> entries_;
    size_t size_ = 0;
};

// Bit-tagged register dependency: non-negative => ready cycle; negative => bitwise-inverted pending writer RobSlot*.
struct RegisterDependency {
    uint64_t state = 0;
    static uint64_t encode(RobSlot * writer) noexcept { return ~static_cast<uint64_t>(reinterpret_cast<uintptr_t>(writer)); }
    RobSlot * writer() const noexcept { return reinterpret_cast<RobSlot *>(static_cast<uintptr_t>(~state)); }
    bool pending() const noexcept { return static_cast<int64_t>(state) < 0; }
};

// Hash-indexed store buffer tracking in-flight data-ready stores for store-to-load forwarding.
class StoreBuffer {
public:
    static constexpr uint16_t invalid_entry = std::numeric_limits<uint16_t>::max();
    static constexpr common::cycle_t invalid_cycle = std::numeric_limits<common::cycle_t>::max();

    StoreBuffer(size_t capacity, const std::string & spec_name) : entries_(capacity), heads_(bucket_count_, invalid_entry) {
        if (capacity >= invalid_entry) { LOG_FATAL(R"(O3 "{}" store_queue_size ({}) exceeds store buffer index capacity)", spec_name, capacity); }
        free_.reserve(capacity);
        for (size_t i = capacity; i > 0; --i) { free_.push_back(static_cast<uint16_t>(i - 1)); }
    }

    uint16_t push(uint64_t address, common::cycle_t ready, uint64_t generation, const std::string & spec_name) {
        if (free_.empty()) [[unlikely]] { LOG_FATAL(R"(O3 "{}" store buffer capacity exceeded)", spec_name); }
        const auto index = free_.back();
        free_.pop_back();
        const auto bucket = hash_(address);
        const auto head = heads_[bucket];
        entries_[index] = Entry{
            .address = address,
            .ready = ready,
            .expires = invalid_cycle,
            .generation = generation,
            .previous = invalid_entry,
            .next = head,
            .valid = true,
        };
        if (head != invalid_entry) { entries_[head].previous = index; }
        heads_[bucket] = index;
        return index;
    }

    common::cycle_t forwarding_cycle(uint64_t address, common::cycle_t cycle, uint64_t generation) const noexcept {
        uint16_t selected = invalid_entry;
        for (auto idx = heads_[hash_(address)]; idx != invalid_entry; idx = entries_[idx].next) {
            const auto & entry = entries_[idx];
            if (entry.address == address && entry.generation < generation && entry.expires > cycle
                && (selected == invalid_entry || entry.generation > entries_[selected].generation)) {
                selected = idx;
            }
        }
        return selected == invalid_entry ? invalid_cycle : std::max(cycle, entries_[selected].ready);
    }

    void expire(uint16_t index, uint64_t address, common::cycle_t cycle, uint64_t generation) noexcept {
        if (index >= entries_.size()) { return; }
        auto & entry = entries_[index];
        if (entry.valid && entry.address == address && entry.generation == generation) { entry.expires = cycle; }
    }

    void invalidate(uint16_t index, uint64_t address, uint64_t generation) noexcept {
        if (index >= entries_.size()) { return; }
        auto & entry = entries_[index];
        if (!entry.valid || entry.address != address || entry.generation != generation) { return; }
        if (entry.previous == invalid_entry) { heads_[hash_(address)] = entry.next; }
        else { entries_[entry.previous].next = entry.next; }
        if (entry.next != invalid_entry) { entries_[entry.next].previous = entry.previous; }
        entry.valid = false;
        free_.push_back(index);
    }

private:
    static constexpr size_t bucket_count_ = 1'024;

    struct Entry {
        uint64_t address = 0;
        common::cycle_t ready = 0;
        common::cycle_t expires = invalid_cycle;
        uint64_t generation = 0;
        uint16_t previous = invalid_entry;
        uint16_t next = invalid_entry;
        bool valid = false;
    };

    static size_t hash_(uint64_t address) noexcept { return static_cast<size_t>(((address >> 3) ^ (address >> 13)) & (bucket_count_ - 1)); }

    std::vector<Entry> entries_;
    std::vector<uint16_t> heads_;
    std::vector<uint16_t> free_;
};

// Lightweight Store Set memory-dependence predictor (SSIT + LFST with epoch-based periodic clearing).
class StoreSet {
public:
    StoreSet(size_t entries, size_t lfst_entries, uint64_t clear_period, unsigned dep_shift, unsigned pc_shift, const std::string & spec_name)
        : pcs_(entries),
          last_(entries ? lfst_entries : 0),
          loads_(entries),
          stores_(entries),
          clear_period_(clear_period),
          shift_(dep_shift),
          pc_shift_(pc_shift),
          mask_(entries ? entries - 1 : 0),
          lfst_mask_(last_.empty() ? 0 : last_.size() - 1) {
        if ((entries != 0 && (!std::has_single_bit(entries) || lfst_entries == 0 || !std::has_single_bit(lfst_entries))) || shift_ >= 64 || pc_shift_ >= 64) {
            LOG_FATAL(R"(Invalid StoreSet config for "{}": entries={}, lfst_entries={}, shift={}, pc_shift={})",
                      spec_name,
                      entries,
                      lfst_entries,
                      shift_,
                      pc_shift_);
        }
    }

    unsigned dependency_shift() const noexcept { return shift_; }

    RobSlot * producer(uint64_t vpc, uint64_t sequence) noexcept {
        if (pcs_.empty()) { return nullptr; }
        auto * entry = find_(vpc);
        if (!entry) { return nullptr; }
        const auto ref = last_[entry->id];
        if (ref.sequence < first_sequence_ || !ref.live() || ref.sequence >= sequence) { return nullptr; }
        if (ref.slot->status != RobSlot::Status::BEFORE_ISSUE || ref.slot->address_prepared) { return nullptr; }
        return ref.slot;
    }

    void insert(RobSlot & slot, bool is_store) noexcept {
        if (pcs_.empty()) { return; }
        if (++operations_ > clear_period_) {
            operations_ = 0;
            first_sequence_ = slot.fetch_idx;
            ++revision_;
            if (++epoch_ == 0) {
                std::ranges::fill(pcs_, PcEntry{});
                epoch_ = 1;
            }
        }
        if (is_store) {
            if (auto * entry = find_(slot.memory_vpc)) { last_[entry->id] = { &slot, slot.fetch_idx }; }
        }
    }

    // Returns true when an alias triggers a training event.
    bool observe_load(RobSlot & slot) noexcept {
        if (pcs_.empty()) { return false; }
        bool trained = false;
        const auto store = stores_[slot.memory_block & mask_];
        if (store.live() && store.sequence < slot.fetch_idx && store.slot->memory_block == slot.memory_block
            && (store.slot->memory_paddr >> shift_) == (slot.memory_paddr >> shift_)) {
            train_(store.slot->memory_vpc, slot.memory_vpc);
            trained = true;
        }
        loads_[slot.memory_block & mask_] = { &slot, slot.fetch_idx };
        return trained;
    }

    bool observe_store(RobSlot & slot) noexcept {
        if (pcs_.empty()) { return false; }
        bool trained = false;
        const auto load = loads_[slot.memory_block & mask_];
        if (load.live() && load.sequence > slot.fetch_idx && load.slot->memory_block == slot.memory_block
            && (load.slot->memory_paddr >> shift_) == (slot.memory_paddr >> shift_)) {
            train_(slot.memory_vpc, load.slot->memory_vpc);
            trained = true;
        }
        stores_[slot.memory_block & mask_] = { &slot, slot.fetch_idx };
        return trained;
    }

private:
    struct PcEntry {
        uint64_t pc = 0;
        uint32_t id = 0;
        uint32_t epoch = 0;
    };

    struct Reference {
        RobSlot * slot = nullptr;
        uint64_t sequence = 0;
        bool live() const noexcept { return slot != nullptr && slot->fetch_idx == sequence; }
    };

    struct TrainingMemo {
        uint64_t store_pc = 0;
        uint64_t load_pc = 0;
        uint64_t revision = 0;
    };

    PcEntry * find_(uint64_t pc) noexcept {
        const auto key = pc >> pc_shift_;
        auto & entry = pcs_[key & mask_];
        return (entry.epoch == epoch_ && entry.pc == key) ? &entry : nullptr;
    }

    void assign_(uint64_t pc, size_t id) noexcept {
        const auto key = pc >> pc_shift_;
        pcs_[key & mask_] = { key, static_cast<uint32_t>(id), epoch_ };
        ++revision_;
    }

    void train_(uint64_t store_pc, uint64_t load_pc) noexcept {
        auto & memo = training_memo_[((store_pc >> 2) ^ (load_pc >> 4)) & 63];
        if (memo.revision == revision_ && memo.store_pc == store_pc && memo.load_pc == load_pc) { return; }
        auto * store = find_(store_pc);
        auto * load = find_(load_pc);
        const size_t id = (store && load) ? std::min(store->id, load->id) : store ? store->id : load ? load->id : ((load_pc ^ (load_pc >> 10)) & lfst_mask_);
        if (!(store && load && store->id == load->id)) {
            assign_(load_pc, id);
            assign_(store_pc, id);
        }
        memo = { store_pc, load_pc, revision_ };
    }

    std::vector<PcEntry> pcs_;
    std::vector<Reference> last_;
    std::vector<Reference> loads_;
    std::vector<Reference> stores_;
    uint64_t operations_ = 0;
    const uint64_t clear_period_;
    const unsigned shift_;
    const unsigned pc_shift_;
    const size_t mask_;
    const size_t lfst_mask_;
    uint32_t epoch_ = 1;
    uint64_t first_sequence_ = 0;
    std::array<TrainingMemo, 64> training_memo_{};
    uint64_t revision_ = 1;
};

#if DETAILED_STATS
// Partitions every cycle in a segment into {commit, rob_empty, execution, suspension}
// and records relative uncacheable/IO suspension intervals.
class CycleBreakdownTracker {
public:
    using TimeInterval = interface::SimulationResult::TimeInterval;
    static constexpr common::cycle_t invalid_cycle = std::numeric_limits<common::cycle_t>::max();

    void begin(common::cycle_t start) {
        origin_ = start;
        cursor_ = start;
        last_commit_ = invalid_cycle;
        branch_recovery_rob_empty_ = 0;
        empty_.clear();
        recovery_.clear();
        result_ = {};
    }

    void record_recovery(common::cycle_t begin, common::cycle_t end) { append_interval_(recovery_, begin, end); }

    void retire(common::cycle_t ready, common::cycle_t rob_entered, common::cycle_t execution_ready, common::cycle_t memory_begin, common::cycle_t memory_end,
                bool is_suspension_io, common::cycle_t non_spec_begin, common::cycle_t non_spec_end) {
        const auto at = std::max(ready, last_commit_ == invalid_cycle ? origin_ : last_commit_);
        auto first = cursor_;
        const auto front_end = std::min(at, std::max(first, rob_entered));
        append_interval_(empty_, first, front_end);
        first = front_end;

        const bool has_mem = (memory_begin != invalid_cycle);
        const auto mem_begin = std::clamp(has_mem ? memory_begin : execution_ready, first, at);
        const auto mem_end = has_mem ? std::clamp(memory_end, mem_begin, at) : mem_begin;
        const auto non_spec_wait = (non_spec_begin == invalid_cycle)
                                       ? common::cycle_t{ 0 }
                                       : (std::min(mem_begin, std::max(first, non_spec_end)) - std::min(mem_begin, std::max(first, non_spec_begin)));

        const auto exec_stall = (mem_begin - first) - non_spec_wait;
        const auto mem_stall = mem_end - mem_begin;
        const auto tail_stall = at - mem_end;

        result_.cycles.execution += exec_stall + (is_suspension_io ? common::cycle_t{ 0 } : mem_stall);
        result_.cycles.suspension += non_spec_wait + (is_suspension_io ? mem_stall : common::cycle_t{ 0 }) + tail_stall;
        if (is_suspension_io && mem_end > mem_begin) { append_interval_(result_.suspension_intervals, mem_begin - origin_, mem_end - origin_); }

        if (last_commit_ != at) { ++result_.cycles.commit; }
        last_commit_ = at;
        cursor_ = at + 1;
    }

    interface::SimulationResult finish(common::cycle_t end) {
        size_t next = 0;
        for (const auto & gap : empty_) {
            common::cycle_t branch = 0;
            common::cycle_t prev = gap.begin;
            while (next < recovery_.size() && recovery_[next].end <= gap.begin) { ++next; }
            for (size_t i = next; i < recovery_.size() && recovery_[i].begin < gap.end; ++i) {
                const auto a = std::max(prev, recovery_[i].begin);
                const auto b = std::min(gap.end, recovery_[i].end);
                if (a < b) {
                    branch += b - a;
                    prev = b;
                }
            }
            branch_recovery_rob_empty_ += branch;
            result_.cycles.rob_empty += gap.end - gap.begin;
        }
        if (end > cursor_) { result_.cycles.suspension += end - cursor_; }
        return std::move(result_);
    }

    uint64_t branch_recovery_rob_empty() const noexcept { return branch_recovery_rob_empty_; }

private:
    static void append_interval_(std::vector<TimeInterval> & out, common::cycle_t begin, common::cycle_t end) {
        if (begin >= end) { return; }
        if (!out.empty() && out.back().end >= begin) { out.back().end = std::max(out.back().end, end); }
        else { out.push_back({ .begin = begin, .end = end }); }
    }

    common::cycle_t origin_ = 0;
    common::cycle_t cursor_ = 0;
    common::cycle_t last_commit_ = invalid_cycle;
    uint64_t branch_recovery_rob_empty_ = 0;
    std::vector<TimeInterval> empty_;
    std::vector<TimeInterval> recovery_;
    interface::SimulationResult result_{};
};
#endif

} // namespace _details

#if DETAILED_STATS

class O3Stats final : public interface::Stats {
    template <interface::trace_like Trace> friend class O3;

private:
    static size_t total_port_count_(const nlohmann::json & configs) {
        size_t total = 0;
        for (const auto & [_, count] : configs.at("ports").items()) { total += count.get<size_t>(); }
        return total;
    }

    uint64_t instructions_ = 0;
    common::MomentAccumulator<0> uops_;
    common::MomentAccumulator<0> translate_uops_;
    common::MomentAccumulator<0> cache_maintain_uops_;

    uint64_t cycles_commit_ = 0;
    uint64_t cycles_rob_empty_ = 0;
    uint64_t cycles_execution_ = 0;
    uint64_t cycles_suspension_ = 0;
    uint64_t branch_recovery_rob_empty_cycles_ = 0;

    uint64_t branch_wait_cycles_ = 0;
    common::MomentAccumulator<0> fetch_overlapped_;
    common::MomentAccumulator<0> mmu_invalidations_;

    common::MomentAccumulator<0> store_buffer_forwards_;
    common::MomentAccumulator<0> store_set_training_;
    common::MomentAccumulator<0> store_set_predictions_;
    common::MomentAccumulator<0> mmio_loads_;
    common::MomentAccumulator<0> mmio_stores_;

    std::vector<common::MomentAccumulator<0>> uop_per_port_;
    std::vector<common::MomentAccumulator<0>> uop_per_op_class_;

public:
    explicit O3Stats(const nlohmann::json & configs) : uop_per_port_(total_port_count_(configs)), uop_per_op_class_(configs.at("ops").size()) {}

    nlohmann::json dump_json() const override final {
        const auto instrs = instructions_;
        const auto total_cycles = cycles_commit_ + cycles_rob_empty_ + cycles_execution_ + cycles_suspension_;
        const double ipc = total_cycles ? static_cast<double>(instrs) / static_cast<double>(total_cycles) : 0.0;
        const double cpi = instrs ? static_cast<double>(total_cycles) / static_cast<double>(instrs) : 0.0;

        auto port_counts = nlohmann::json::array();
        for (const auto & acc : uop_per_port_) { port_counts.push_back(acc.count()); }

        auto op_class_counts = nlohmann::json::array();
        for (const auto & acc : uop_per_op_class_) { op_class_counts.push_back(acc.count()); }

        // clang-format off
        return nlohmann::json{
            { "instructions", instrs                                   },
            {         "uops", uops_.count()                            },
            {          "ipc", ipc                                      },
            {          "cpi", cpi                                      },
            {       "cycles", {
                {      "total", total_cycles      },
                {     "commit", cycles_commit_    },
                {  "rob_empty", cycles_rob_empty_ },
                {  "execution", cycles_execution_ },
                { "suspension", cycles_suspension_ },
            } },
            {     "frontend", {
                {                 "fetch_overlapped", fetch_overlapped_.count()         },
                {               "branch_wait_cycles", branch_wait_cycles_               },
                { "branch_recovery_rob_empty_cycles", branch_recovery_rob_empty_cycles_ },
                {                "mmu_invalidations", mmu_invalidations_.count()        },
            } },
            {    "execution", {
                {      "translate_uops", translate_uops_.count()      },
                { "cache_maintain_uops", cache_maintain_uops_.count() },
                {        "uop_per_port", port_counts                  },
                {    "uop_per_op_class", op_class_counts              },
            } },
            {       "memory", {
                { "store_buffer_forwards", store_buffer_forwards_.count() },
                {    "store_set_training", store_set_training_.count()    },
                { "store_set_predictions", store_set_predictions_.count() },
                {            "mmio_loads", mmio_loads_.count()            },
                {           "mmio_stores", mmio_stores_.count()           },
            } },
        };
        // clang-format on
    }

    Stats & operator+=(const Stats & rhs) override final {
        const auto & other = dynamic_cast<const O3Stats &>(rhs);
        instructions_ += other.instructions_;
        uops_ += other.uops_;
        translate_uops_ += other.translate_uops_;
        cache_maintain_uops_ += other.cache_maintain_uops_;
        cycles_commit_ += other.cycles_commit_;
        cycles_rob_empty_ += other.cycles_rob_empty_;
        cycles_execution_ += other.cycles_execution_;
        cycles_suspension_ += other.cycles_suspension_;
        branch_recovery_rob_empty_cycles_ += other.branch_recovery_rob_empty_cycles_;
        branch_wait_cycles_ += other.branch_wait_cycles_;
        fetch_overlapped_ += other.fetch_overlapped_;
        mmu_invalidations_ += other.mmu_invalidations_;
        store_buffer_forwards_ += other.store_buffer_forwards_;
        store_set_training_ += other.store_set_training_;
        store_set_predictions_ += other.store_set_predictions_;
        mmio_loads_ += other.mmio_loads_;
        mmio_stores_ += other.mmio_stores_;
        for (size_t i = 0; i < uop_per_port_.size(); ++i) { uop_per_port_[i] += other.uop_per_port_[i]; }
        for (size_t i = 0; i < uop_per_op_class_.size(); ++i) { uop_per_op_class_[i] += other.uop_per_op_class_[i]; }
        return *this;
    }

    void reset() override final {
        instructions_ = 0;
        uops_.reset();
        translate_uops_.reset();
        cache_maintain_uops_.reset();
        cycles_commit_ = 0;
        cycles_rob_empty_ = 0;
        cycles_execution_ = 0;
        cycles_suspension_ = 0;
        branch_recovery_rob_empty_cycles_ = 0;
        branch_wait_cycles_ = 0;
        fetch_overlapped_.reset();
        mmu_invalidations_.reset();
        store_buffer_forwards_.reset();
        store_set_training_.reset();
        store_set_predictions_.reset();
        mmio_loads_.reset();
        mmio_stores_.reset();
        std::ranges::for_each(uop_per_port_, &common::MomentAccumulator<0>::reset);
        std::ranges::for_each(uop_per_op_class_, &common::MomentAccumulator<0>::reset);
    }
};

#endif // DETAILED_STATS

/**
 * @brief Out-of-order superscalar core model implementing Cpu.
 *
 * @note Connects external subcomponents: "icache" (Memory/Cache), "dcache" (Memory/Cache),
 *       "immu" (Mmu), "dmmu" (Mmu), "mmio" (Mmio, for uncacheable accesses), and
 *       "branch_predictor" (BranchPredictor). Embeds StoreBuffer (store-to-load forwarding)
 *       and StoreSet (memory-dependence prediction).
 */
template <interface::trace_like Trace> class O3 final : public Cpu<Trace> {
public:
    O3(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name)),
          fetch_width_(spec_configs.at("fetch_width").get<size_t>()),
          issue_width_(spec_configs.at("issue_width").get<size_t>()),
          commit_width_(spec_configs.at("commit_width").get<size_t>()),
          commit_slot_shift_(std::has_single_bit(commit_width_) ? static_cast<unsigned>(std::countr_zero(commit_width_)) : 64),
          fetch_buffer_size_(spec_configs.at("fetch_buffer_size").get<uint64_t>()),
          fetch_buffer_mask_(~(fetch_buffer_size_ - uint64_t{ 1 })),
          pipelined_fetch_(spec_configs.at("pipelined_fetch").get<bool>()),
          rob_size_(spec_configs.at("rob_size").get<size_t>()),
          load_queue_size_(spec_configs.at("load_queue_size").get<size_t>()),
          store_queue_size_(spec_configs.at("store_queue_size").get<size_t>()),
          rename_latency_(spec_configs.at("rename_latency").get<common::cycle_t>()),
          write_latency_(spec_configs.at("write_latency").get<common::cycle_t>()),
          commit_latency_(spec_configs.at("commit_latency").get<common::cycle_t>()),
          store_buffer_forward_latency_(spec_configs.at("store_buffer_forward_latency").get<common::cycle_t>()),
          store_writeback_latency_(spec_configs.at("store_writeback_latency").get<common::cycle_t>()),
          branch_mispredict_penalty_(spec_configs.at("branch_mispredict_penalty").get<common::cycle_t>()),
          squash_to_fetch_latency_(spec_configs.at("squash_to_fetch_latency").get<common::cycle_t>()),
          serialize_issue_delay_(spec_configs.at("serialize_issue_delay").get<common::cycle_t>()),
          non_speculative_issue_delay_(spec_configs.at("non_speculative_issue_delay").get<common::cycle_t>()),
          needs_tso_(spec_configs.at("needs_tso").get<bool>()),
          pou_depth_(spec_configs.at("pou_depth").get<int>()),
          mmu_pou_depth_(spec_configs.at("mmu_pou_depth").get<int>()),
          rob_slots_(rob_size_),
          next_page_ptw_paths_(rob_size_ + 1, 0),
          store_responses_(store_queue_size_),
          store_buffer_(store_queue_size_, component_name_),
          store_sets_(spec_configs.at("store_set_entries").get<size_t>(), spec_configs.at("store_set_lfst_entries").get<size_t>(),
                      spec_configs.at("store_set_clear_period").get<uint64_t>(), spec_configs.at("memory_dependency_shift").get<unsigned>(),
                      spec_configs.at("store_set_pc_shift").get<unsigned>(), component_name_),
          op_class_info_list_(build_op_class_table_(spec_configs, issue_width_, component_name_))
#if DETAILED_STATS
          ,
          rob_entry_latency_(spec_configs.at("rob_entry_latency").get<common::cycle_t>()),
          stats_(spec_configs)
#endif
    {
        if (fetch_width_ == 0 || issue_width_ == 0 || commit_width_ == 0) { LOG_FATAL(R"(O3 "{}" pipeline widths must be positive)", component_name_); }
        if (fetch_buffer_size_ == 0 || !std::has_single_bit(fetch_buffer_size_)) {
            LOG_FATAL(R"(O3 "{}" fetch_buffer_size must be a power of two)", component_name_);
        }
        if (rob_size_ == 0 || rob_size_ >= invalid_slot_idx_) { LOG_FATAL(R"(O3 "{}" invalid rob_size {})", component_name_, rob_size_); }
        if (load_queue_size_ == 0 || store_queue_size_ == 0) { LOG_FATAL(R"(O3 "{}" load/store queue sizes must be positive)", component_name_); }

        for (size_t i = 0; i < best_ports_.size(); ++i) { best_ports_[i] = static_cast<uint8_t>(i); }
        for (auto & bucket : rob_ready_buckets_) { bucket.reserve(2 * (rob_size_ + 1)); }
        barriers_.reserve(rob_size_);
    }

    void connect(const std::string & subcomponent_type, interface::Module * subcomponent) override final {
        if (subcomponent_type == "icache") {
            icache_ = dynamic_cast<Memory *>(subcomponent);
            if (!icache_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not a Memory instance)", subcomponent_type, component_name_); }
            return;
        }
        if (subcomponent_type == "dcache") {
            dcache_ = dynamic_cast<Memory *>(subcomponent);
            if (!dcache_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not a Memory instance)", subcomponent_type, component_name_); }
            dcache_cache_ = dynamic_cast<Cache *>(subcomponent);
            return;
        }
        if (subcomponent_type == "immu") {
            immu_ = dynamic_cast<Mmu *>(subcomponent);
            if (!immu_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not an Mmu instance)", subcomponent_type, component_name_); }
            return;
        }
        if (subcomponent_type == "dmmu") {
            dmmu_ = dynamic_cast<Mmu *>(subcomponent);
            if (!dmmu_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not an Mmu instance)", subcomponent_type, component_name_); }
            return;
        }
        if (subcomponent_type == "mmio") {
            mmio_ = dynamic_cast<Mmio *>(subcomponent);
            if (!mmio_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not an Mmio instance)", subcomponent_type, component_name_); }
            return;
        }
        if (subcomponent_type == "branch_predictor") {
            branch_predictor_ = dynamic_cast<BranchPredictor *>(subcomponent);
            if (!branch_predictor_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not a BranchPredictor instance)", subcomponent_type, component_name_); }
            return;
        }
        LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
    }

    void disconnect() override final {
        icache_ = nullptr;
        dcache_ = nullptr;
        dcache_cache_ = nullptr;
        immu_ = nullptr;
        dmmu_ = nullptr;
        mmio_ = nullptr;
        branch_predictor_ = nullptr;
    }

    const std::string & class_name() const override final { return class_name_; }
    const std::string & spec_name() const override final { return spec_name_; }
    const std::string & component_name() const override final { return component_name_; }

    interface::SimulationResult simulate(Trace & trace) override final {
        validate_connections_();
        ptw_paths_ = trace.ptw_paths();
        last_cross_fetch_ = invalid_addr_;

        const auto start_cycle = fetch_cycle_;
#if DETAILED_STATS
        stats_.instructions_ += trace.instr_count();
        breakdown_.begin(start_cycle);
#endif
        return run_simulation_loop_(trace, start_cycle);
    }

#if DETAILED_STATS

    const interface::Stats & stats() const override final { return stats_; }
    void reset_stats() override final { stats_.reset(); }

#endif // DETAILED_STATS

private:
    using RobSlot = _details::RobSlot;
    using ReadyBucket = _details::RobReadyBucket;
    using RegisterDependency = _details::RegisterDependency;
    using StoreBuffer = _details::StoreBuffer;
    using StoreSet = _details::StoreSet;
#if DETAILED_STATS
    using CycleBreakdownTracker = _details::CycleBreakdownTracker;
#endif

    static constexpr uint16_t invalid_slot_idx_ = RobSlot::invalid_slot_idx;
    static constexpr uint16_t invalid_store_buffer_entry_ = StoreBuffer::invalid_entry;
    static constexpr uint64_t invalid_addr_ = std::numeric_limits<uint64_t>::max();
    static constexpr common::cycle_t invalid_cycle_ = RobSlot::invalid_cycle;
    static constexpr trace::PTWPath empty_ptw_path_{};

    static constexpr size_t rob_ready_bucket_num_ = 128;
    static constexpr size_t uop_dependency_bucket_num_ = 64;

    struct OpClassInfo {
        std::pair<uint8_t, uint8_t> port_range{};
        uint8_t latency = 0;
        bool pipelined : 1 = false;
        uint8_t group_kind : 2 = 0; // 0: mixed FU, 1: pipelined with width < issue_width, 2: pipelined with width >= issue_width
    };

    struct Barrier {
        uint64_t sequence = 0;
        common::cycle_t ready = invalid_cycle_;
        RobSlot * producer = nullptr;
        bool blocks_loads = false;
        bool blocks_stores = false;
    };

    struct StoreResponse {
        common::cycle_t completed_cycle = 0;
        uint64_t address = 0;
        uint16_t buffer_entry = invalid_store_buffer_entry_;
        uint64_t generation = 0;
    };

    static std::array<OpClassInfo, 256> build_op_class_table_(const nlohmann::json & configs, size_t issue_width, const std::string & spec_name) {
        std::map<std::string, std::pair<uint8_t, uint8_t>> port_range_map;
        size_t total_ports = 0;
        for (const auto & [name, count_json] : configs.at("ports").items()) {
            const auto count = count_json.get<size_t>();
            if (count == 0 || total_ports + count > 256) { LOG_FATAL(R"(O3 "{}" invalid port count for "{}")", spec_name, name); }
            port_range_map[name] = { static_cast<uint8_t>(total_ports), static_cast<uint8_t>(total_ports + count) };
            total_ports += count;
        }

        std::map<std::string, bool> pipelined_groups;
        const auto & ops = configs.at("ops");
        if (ops.size() > 256) { LOG_FATAL(R"(O3 "{}" op class count ({}) exceeds 256)", spec_name, ops.size()); }
        for (const auto & op : ops) {
            const auto port = op.at("port").get<std::string>();
            const bool pipelined = op.at("pipelined").get<bool>();
            auto [it, inserted] = pipelined_groups.emplace(port, pipelined);
            if (!inserted) { it->second = it->second && pipelined; }
        }

        std::array<OpClassInfo, 256> result{};
        size_t index = 0;
        for (const auto & op : ops) {
            const auto port = op.at("port").get<std::string>();
            const auto range = port_range_map.at(port);
            const uint8_t width = static_cast<uint8_t>(range.second - range.first);
            const uint8_t group_kind = !pipelined_groups.at(port) ? 0 : (width >= issue_width ? 2 : 1);
            result[index++] = OpClassInfo{
                .port_range = range,
                .latency = op.at("latency").get<uint8_t>(),
                .pipelined = op.at("pipelined").get<bool>(),
                .group_kind = group_kind,
            };
        }
        return result;
    }

    void validate_connections_() const {
        if (!icache_) [[unlikely]] { LOG_FATAL(R"(O3 "{}" icache is not connected)", component_name_); }
        if (!dcache_) [[unlikely]] { LOG_FATAL(R"(O3 "{}" dcache is not connected)", component_name_); }
        if (!immu_) [[unlikely]] { LOG_FATAL(R"(O3 "{}" immu is not connected)", component_name_); }
        if (!dmmu_) [[unlikely]] { LOG_FATAL(R"(O3 "{}" dmmu is not connected)", component_name_); }
        if (!branch_predictor_) [[unlikely]] { LOG_FATAL(R"(O3 "{}" branch_predictor is not connected)", component_name_); }
    }

    void require_mmio_() const {
        if (!mmio_) [[unlikely]] { LOG_FATAL(R"(O3 "{}" mmio is not connected for uncacheable access)", component_name_); }
    }

    const trace::PTWPath & ptw_path_at_(uint32_t idx) const noexcept { return idx < ptw_paths_.size() ? ptw_paths_[idx] : empty_ptw_path_; }

    static bool is_same_hugepage_(uint64_t v_addr, uint64_t p_addr, uint8_t shift, uint64_t next_v_page_base, uint64_t next_p_addr,
                                  uint8_t next_shift) noexcept {
        return shift == next_shift && (next_v_page_base >> shift) == (v_addr >> shift) && next_p_addr == ((p_addr & ~uint64_t{ 0xfff }) + 0x1000);
    }

    static MemoryAccessFlags combine_cross_page_flags_(MemoryAccessFlags first, MemoryAccessFlags second) noexcept {
        const bool cacheable = ((first & MemoryAccessFlags::CACHEABLE) != 0) && ((second & MemoryAccessFlags::CACHEABLE) != 0);
        const bool strict_order = ((first & MemoryAccessFlags::STRICT_ORDER) != 0) || ((second & MemoryAccessFlags::STRICT_ORDER) != 0);
        uint8_t raw = MemoryAccessFlags::NONE;
        if (cacheable) { raw |= MemoryAccessFlags::CACHEABLE; }
        if (strict_order) { raw |= MemoryAccessFlags::STRICT_ORDER; }
        return MemoryAccessFlags(raw);
    }

    static bool requires_non_speculative_issue_(const trace::MicroOp * op) noexcept {
        const auto flags = op->flags();
        const auto type = op->type();
        const bool is_mem = (type == trace::MicroOp::Type::LOAD || type == trace::MicroOp::Type::STORE);
        return flags.non_speculative || ((flags.read_barrier || flags.write_barrier) && !is_mem);
    }

    interface::SimulationResult run_simulation_loop_(Trace & trace, [[maybe_unused]] common::cycle_t start_cycle) {

        bool block_fetch = false;

        while (trace.peek_micro_op()) {
            while (!(block_fetch || rob_slots_.full())) [[likely]] {
                const auto * micro_op_ptr = trace.peek_micro_op();
                if (!micro_op_ptr) [[unlikely]] { break; }

                const auto flags = micro_op_ptr->flags();
                if (flags.serialize_before || serialize_after_ || squash_after_) {
                    const bool occupied = !rob_slots_.empty();
                    drain_all_in_flight_();
                    if (occupied) {
                        const auto resume_issue = retired_cycle_ + (squash_after_ ? (squash_to_fetch_latency_ + rename_latency_) : serialize_issue_delay_);
                        fetch_cycle_ = std::max(fetch_cycle_, resume_issue > rename_latency_ ? resume_issue - rename_latency_ : common::cycle_t{ 0 });
                        current_cycle_fetch_count_ = 0;
                    }
                    serialize_after_ = false;
                    squash_after_ = false;
                }

                while (const auto mmu_event = trace.pop_mmu_event()) {
                    drain_for_mmu_invalidation_();
                    const Mmu::InvalidateRequest req{
                        .v_page_base = mmu_event->v_page_base(),
                        .clear_all = mmu_event->clear_all(),
                        .include_global = mmu_event->include_global(),
                    };
                    immu_->invalidate(req, mmu_pou_depth_);
                    dmmu_->invalidate(req, -1);
                    fetch_buffer_base_ = invalid_addr_;
#if DETAILED_STATS
                    stats_.mmu_invalidations_.add_sample();
#endif
                }

                const auto type = micro_op_ptr->type();
                if (type == trace::MicroOp::Type::STORE && active_stores_ == store_queue_size_) { release_stores_(fetch_cycle_); }
                if ((type == trace::MicroOp::Type::LOAD && active_loads_ == load_queue_size_)
                    || (type == trace::MicroOp::Type::STORE && active_stores_ == store_queue_size_)) {
                    break;
                }

                const auto instr = trace.peek_instr();
                fetch_one_(micro_op_ptr, instr, trace);

                if (type == trace::MicroOp::Type::BRANCH) {
                    const auto branch_target = trace.pop_br_target();
                    const auto fallthrough_pc = instr.p_addr + instr.size;
                    const auto outcome = branch_predictor_->predict(instr.p_addr, instr.branch_kind, branch_target, fallthrough_pc);

                    block_fetch = (outcome != BranchPredictor::Outcome::CORRECT);
                    previous_branch_correct_ = !block_fetch;
                    previous_branch_target_ = branch_target;

                    if (branch_target != fallthrough_pc && current_cycle_fetch_count_ != 0) {
                        current_cycle_fetch_count_ = 0;
                        ++fetch_cycle_;
                    }
                }

                serialize_after_ = flags.serialize_after;
                squash_after_ = flags.squash_after;
                trace.pop_micro_op();
            }

            if (block_fetch) {
                auto * branch = &rob_slots_.tail();
                while (branch->status == RobSlot::Status::BEFORE_ISSUE) {
                    issue_current_cycle_();
                    ++issue_cycle_;
                }
#if DETAILED_STATS
                const auto recovery_begin = fetch_cycle_;
#endif
                fetch_cycle_ = std::max(fetch_cycle_, branch->result_ready_cycle + branch_mispredict_penalty_);
#if DETAILED_STATS
                stats_.branch_wait_cycles_ += fetch_cycle_ - recovery_begin;
                breakdown_.record_recovery(recovery_begin, fetch_cycle_);
#endif
                block_fetch = false;
            }

            // Issue ready uops up to the rename horizon of the current fetch cycle.
            while (issue_cycle_ < fetch_cycle_ + rename_latency_) {
                issue_current_cycle_(fetch_cycle_ + rename_latency_);
                ++issue_cycle_;
            }

            // Retire ROB entries whose in-order commit time has already passed.
            while (!rob_slots_.empty() && rob_slots_.front().status == RobSlot::Status::BEFORE_RETIRE
                   && next_commit_cycle_(rob_slots_.front()) < fetch_cycle_) {
                retire_one_();
            }

            // Advance pipeline if blocked by ROB, load queue, or store queue capacity.
            const auto * next_uop = trace.peek_micro_op();
            const bool blocked_by_queues = rob_slots_.full()
                                           || (next_uop && next_uop->type() == trace::MicroOp::Type::LOAD && active_loads_ == load_queue_size_)
                                           || (next_uop && next_uop->type() == trace::MicroOp::Type::STORE && active_stores_ == store_queue_size_);
            if (blocked_by_queues) [[unlikely]] {
                if (rob_slots_.empty()) {
                    fetch_cycle_ = std::max(fetch_cycle_, store_responses_[store_response_head_].completed_cycle + 1);
                    issue_cycle_ = std::max(issue_cycle_, fetch_cycle_);
                    release_stores_(fetch_cycle_);
                    continue;
                }
                while (rob_slots_.front().status != RobSlot::Status::BEFORE_RETIRE) {
                    issue_current_cycle_();
                    ++issue_cycle_;
                }
                fetch_cycle_ = std::max(fetch_cycle_, next_commit_cycle_(rob_slots_.front()) + 1);
                retire_one_();
            }
        }

        // Drain remaining in-flight micro-ops at segment boundary.
        while (issue_count_ != fetch_count_) {
            issue_current_cycle_();
            ++issue_cycle_;
        }
        while (!rob_slots_.empty()) {
            fetch_cycle_ = std::max(fetch_cycle_, next_commit_cycle_(rob_slots_.front()) + 1);
            retire_one_();
        }
        issue_cycle_ = fetch_cycle_;

#if DETAILED_STATS
        auto result = breakdown_.finish(fetch_cycle_);
        stats_.cycles_commit_ += result.cycles.commit;
        stats_.cycles_rob_empty_ += result.cycles.rob_empty;
        stats_.cycles_execution_ += result.cycles.execution;
        stats_.cycles_suspension_ += result.cycles.suspension;
        stats_.branch_recovery_rob_empty_cycles_ += breakdown_.branch_recovery_rob_empty();
        return result;
#else
        return fetch_cycle_ - start_cycle;
#endif
    }

    void drain_all_in_flight_() {
        while (issue_count_ != fetch_count_) {
            issue_current_cycle_();
            ++issue_cycle_;
        }
        while (!rob_slots_.empty()) { retire_one_(); }
    }

    void drain_for_mmu_invalidation_() {
        while (issue_count_ != fetch_count_) {
            issue_current_cycle_();
            ++issue_cycle_;
        }
        while (!rob_slots_.empty()) {
            fetch_cycle_ = std::max(fetch_cycle_, next_commit_cycle_(rob_slots_.front()) + 1);
            retire_one_();
        }
        issue_cycle_ = std::max(issue_cycle_, fetch_cycle_);
        current_cycle_fetch_count_ = 0;
    }

    Mmu::TranslateResult translate_data_(common::cycle_t cycle, const RobSlot & slot) {
        const auto first_req = Mmu::TranslateRequest(slot.memory_vaddr, slot.memory_paddr, slot.memory_page_shift, slot.memory_is_global);
        const auto first = dmmu_->translate(cycle, first_req, ptw_path_at_(slot.memory_ptw_path_idx));
        if (slot.memory_next_page_shift == 0) { return first; }

        const auto next_v_page_base = (slot.memory_vaddr & ~uint64_t{ 0xfff }) + 0x1000;
        if (is_same_hugepage_(slot.memory_vaddr,
                              slot.memory_paddr,
                              slot.memory_page_shift,
                              next_v_page_base,
                              slot.memory_next_paddr,
                              slot.memory_next_page_shift)) {
            return first;
        }

        const auto slot_idx = static_cast<size_t>(&slot - rob_slots_.storage_data());
        const auto second_req = Mmu::TranslateRequest(next_v_page_base, slot.memory_next_paddr, slot.memory_next_page_shift, slot.memory_next_is_global);
        const auto second = dmmu_->translate(cycle, second_req, ptw_path_at_(next_page_ptw_paths_[slot_idx]));
        return {
            .completed_cycle = std::max(first.completed_cycle, second.completed_cycle),
            .flags = combine_cross_page_flags_(first.flags, second.flags),
        };
    }

    [[gnu::always_inline]] void fetch_one_(const trace::MicroOp * micro_op_ptr, const interface::InstrInfo & instr, Trace & trace) {
        const auto type = micro_op_ptr->type();
#if DETAILED_STATS
        stats_.uops_.add_sample();
        if (type == trace::MicroOp::Type::TRANSLATE) { stats_.translate_uops_.add_sample(); }
        else if (type == trace::MicroOp::Type::CACHE_MAINTAIN) { stats_.cache_maintain_uops_.add_sample(); }
#endif

        auto fetched_cycle = fetch_cycle_;
        if (const auto new_base = instr.p_addr & fetch_buffer_mask_; new_base != fetch_buffer_base_ && instr.idx != last_cross_fetch_) {
            const bool predicted_next = (!previous_fetch_branch_ && new_base == fetch_buffer_base_ + fetch_buffer_size_ && previous_fetch_end_ == instr.v_addr)
                                        || (previous_fetch_branch_ && previous_branch_correct_ && previous_branch_target_ == instr.p_addr);
            const auto request_cycle = (pipelined_fetch_ && current_cycle_fetch_count_ == 0 && fetch_buffer_base_ != invalid_addr_ && predicted_next
                                        && previous_fetch_cycle_ + 1 == fetch_cycle_)
                                           ? previous_fetch_cycle_
                                           : fetch_cycle_;
#if DETAILED_STATS
            if (request_cycle < fetch_cycle_) { stats_.fetch_overlapped_.add_sample(); }
#endif
            const auto req = Mmu::TranslateRequest(instr.v_addr, instr.p_addr, instr.page_shift, instr.is_global);
            const auto trans = immu_->translate(request_cycle, req, ptw_path_at_(instr.ptw_path_idx));
            fetched_cycle = std::max(fetch_cycle_, icache_->load(trans.completed_cycle, instr.p_addr, instr.p_addr, RequestSource::INSTR_ACCESS));

            fetch_buffer_base_ = new_base;
            fetch_cycle_ = std::max(fetch_cycle_, fetched_cycle);
            current_cycle_fetch_count_ = 0;
        }

        if (instr.idx != last_cross_fetch_) {
            if (const auto cross = trace.peek_instr_cross_page()) {
                const auto next_v_page_base = (instr.v_addr & ~uint64_t{ 0xfff }) + 0x1000;
                auto trans_cycle = fetch_cycle_;
                if (!is_same_hugepage_(instr.v_addr, instr.p_addr, instr.page_shift, next_v_page_base, cross->p_addr, cross->page_shift)) {
                    const auto cross_req = Mmu::TranslateRequest(next_v_page_base, cross->p_addr, cross->page_shift, cross->is_global);
                    trans_cycle = immu_->translate(fetch_cycle_, cross_req, ptw_path_at_(cross->ptw_path_idx)).completed_cycle;
                }
                fetched_cycle = std::max(fetched_cycle, icache_->load(trans_cycle, cross->p_addr, instr.p_addr, RequestSource::INSTR_ACCESS));
                fetch_cycle_ = std::max(fetch_cycle_, fetched_cycle);
                fetch_buffer_base_ = cross->p_addr & fetch_buffer_mask_;
                last_cross_fetch_ = instr.idx;
            }
        }

        auto & rob_slot = *rob_slots_.push();
        rob_slot.micro_op_ptr = micro_op_ptr;
        rob_slot.fetch_idx = fetch_count_;
        rob_slot.status = RobSlot::Status::BEFORE_ISSUE;
        rob_slot.memory_flags = MemoryAccessFlags::NONE;
        rob_slot.address_prepared = false;
        rob_slot.dependency_countdown = 0;
        rob_slot.store_buffer_entry = invalid_store_buffer_entry_;
        rob_slot.renamed_cycle = fetched_cycle + rename_latency_;
        rob_slot.non_speculative = requires_non_speculative_issue_(micro_op_ptr);
        if (rob_slot.non_speculative) { rob_slot.renamed_cycle += write_latency_ + non_speculative_issue_delay_; }
#if DETAILED_STATS
        rob_slot.stats_fetched = fetched_cycle;
        rob_slot.stats_memory_begin = invalid_cycle_;
        rob_slot.stats_memory_end = invalid_cycle_;
#endif

        // Register dependencies.
        RobSlot * last_writer = nullptr;
        for (const auto src_reg : micro_op_ptr->src_regs()) {
            const auto & dep = register_dependencies_[src_reg];
            if (dep.pending()) {
                if (dep.writer() == last_writer) { continue; }
                last_writer = dep.writer();
                ++rob_slot.dependency_countdown;
                dep.writer()->successors.push_back(&rob_slot);
            }
            else { rob_slot.renamed_cycle = std::max(rob_slot.renamed_cycle, dep.state); }
        }
        for (const auto dst_reg : micro_op_ptr->dest_regs()) { register_dependencies_[dst_reg].state = RegisterDependency::encode(&rob_slot); }

        // Direct micro-op dependencies.
        std::erase_if(uop_dependency_buckets_[fetch_count_ % uop_dependency_bucket_num_], [this, &rob_slot](const std::pair<uint64_t, RobSlot *> & entry) {
            const auto [registered_idx, producer] = entry;
            if (registered_idx != fetch_count_) { return false; }
            if (producer->fetch_idx < rob_slot.fetch_idx) {
                if (producer->status == RobSlot::Status::BEFORE_ISSUE) [[likely]] {
                    producer->successors.push_back(&rob_slot);
                    ++rob_slot.dependency_countdown;
                }
                else { rob_slot.renamed_cycle = std::max(rob_slot.renamed_cycle, producer->result_ready_cycle); }
            }
            return true;
        });

        // Memory access metadata & Store Set prediction.
        const bool is_load = (type == trace::MicroOp::Type::LOAD);
        const bool is_store = (type == trace::MicroOp::Type::STORE);
        const bool has_mem_access = is_load || is_store || type == trace::MicroOp::Type::TRANSLATE || type == trace::MicroOp::Type::CACHE_MAINTAIN;
        active_loads_ += is_load;
        active_stores_ += is_store;

        if (has_mem_access) {
            const auto mem = trace.pop_mem_access();
            rob_slot.memory_paddr = mem.p_addr;
            rob_slot.memory_vaddr = mem.v_addr;
            rob_slot.memory_pc = instr.p_addr;
            rob_slot.memory_vpc = instr.v_addr;
            rob_slot.memory_ptw_path_idx = mem.ptw_path_idx;
            rob_slot.memory_page_shift = mem.page_shift;
            rob_slot.memory_is_global = mem.is_global;
            if (mem.cross_page) {
                const auto slot_idx = static_cast<size_t>(&rob_slot - rob_slots_.storage_data());
                rob_slot.memory_next_paddr = mem.cross_page->p_addr;
                rob_slot.memory_next_page_shift = mem.cross_page->page_shift;
                rob_slot.memory_next_is_global = mem.cross_page->is_global;
                next_page_ptw_paths_[slot_idx] = mem.cross_page->ptw_path_idx;
            }
            else {
                rob_slot.memory_next_paddr = 0;
                rob_slot.memory_next_page_shift = 0;
                rob_slot.memory_next_is_global = false;
            }
        }

        if (is_load || is_store) {
            if (is_store) { rob_slot.memory_waiter_head = invalid_slot_idx_; }
            rob_slot.memory_block = rob_slot.memory_vaddr >> store_sets_.dependency_shift();
            if (auto * producer = store_sets_.producer(rob_slot.memory_vpc, rob_slot.fetch_idx)) {
                ++rob_slot.dependency_countdown;
                rob_slot.memory_waiter_next = producer->memory_waiter_head;
                producer->memory_waiter_head = static_cast<uint16_t>(&rob_slot - rob_slots_.storage_data());
#if DETAILED_STATS
                stats_.store_set_predictions_.add_sample();
#endif
            }
            store_sets_.insert(rob_slot, is_store);
        }

        // Memory ordering barriers.
        const auto flags = micro_op_ptr->flags();
        if (flags.read_barrier || flags.write_barrier) {
            if (barriers_.size() >= rob_size_) {
                std::erase_if(barriers_, [this](const Barrier & b) { return b.ready <= issue_cycle_; });
            }
            barriers_.push_back(Barrier{
                .sequence = rob_slot.fetch_idx,
                .ready = invalid_cycle_,
                .producer = &rob_slot,
                .blocks_loads = static_cast<bool>(flags.read_barrier),
                .blocks_stores = static_cast<bool>(flags.write_barrier),
            });
        }

        if (rob_slot.dependency_countdown == 0) [[unlikely]] { enqueue_ready_(&rob_slot); }

        for (const auto successor_offset : micro_op_ptr->successors()) {
            const auto successor_idx = fetch_count_ + successor_offset;
            uop_dependency_buckets_[successor_idx % uop_dependency_bucket_num_].emplace_back(successor_idx, &rob_slot);
        }

        previous_fetch_end_ = instr.v_addr + instr.size;
        previous_fetch_cycle_ = fetched_cycle;
        previous_fetch_branch_ = (type == trace::MicroOp::Type::BRANCH);
        current_cycle_fetch_count_ = (current_cycle_fetch_count_ + 1 == fetch_width_) ? 0 : (current_cycle_fetch_count_ + 1);
        fetch_cycle_ += (current_cycle_fetch_count_ == 0);
        ++fetch_count_;
    }

    template <trace::MicroOp::Type::underlying_t Type> common::cycle_t execute_(RobSlot * slot) {
        const auto op_class = slot->micro_op_ptr->op_class();
        const auto & info = op_class_info_list_[op_class];

#if DETAILED_STATS
        const auto selected_port = slot->issue_port;
        stats_.uop_per_port_[selected_port].add_sample();
        stats_.uop_per_op_class_[op_class].add_sample();
#endif

        const auto execute_start = issue_cycle_;
        const auto executed_cycle = execute_start + info.latency;

        if constexpr (Type == trace::MicroOp::Type::LOAD) {
            const bool trained = store_sets_.observe_load(*slot);
#if DETAILED_STATS
            if (trained) { stats_.store_set_training_.add_sample(); }
#else
            (void)trained;
#endif
        }
        else if constexpr (Type == trace::MicroOp::Type::STORE) {
            const bool trained = store_sets_.observe_store(*slot);
#if DETAILED_STATS
            if (trained) { stats_.store_set_training_.add_sample(); }
#else
            (void)trained;
#endif
        }

#if !DETAILED_STATS
        if (info.group_kind != 0) {
            if (info.group_kind == 2) { return executed_cycle; }
            auto & group = pipelined_groups_[info.port_range.first];
            if (group.cycle != issue_cycle_) {
                group.cycle = issue_cycle_;
                group.count = 0;
            }
            ++group.count;
            return executed_cycle;
        }
        const auto selected_port = slot->issue_port;
#endif
        port_cycles_[selected_port] = info.pipelined ? (execute_start + 1) : executed_cycle;
        uint8_t best = info.port_range.first;
        for (uint8_t port = static_cast<uint8_t>(best + 1); port < info.port_range.second; ++port) {
            if (port_cycles_[port] < port_cycles_[best]) { best = port; }
        }
        best_ports_[info.port_range.first] = best;
        return executed_cycle;
    }

    // Executes AGU + DMMU translation once for LOAD/STORE so MemoryAccessFlags (CACHEABLE, STRICT_ORDER)
    // are known before deciding whether ROB-head serialization is required.
    void prepare_memory_access_(RobSlot * slot) {
        const auto executed = (slot->micro_op_ptr->type() == trace::MicroOp::Type::LOAD) ? execute_<trace::MicroOp::Type::LOAD>(slot)
                                                                                         : execute_<trace::MicroOp::Type::STORE>(slot);
        const auto trans = translate_data_(executed, *slot);
#if DETAILED_STATS
        slot->stats_memory_begin = executed;
#endif
        slot->memory_flags = trans.flags;
        slot->memory_execute_ready_cycle = executed;
        slot->result_ready_cycle = trans.completed_cycle;
        slot->address_prepared = true;
    }

    void wake_register_and_uop_dependents_(RobSlot * slot, common::cycle_t forwarded_cycle) {
        slot->result_ready_cycle = forwarded_cycle;
        for (const auto reg_id : slot->micro_op_ptr->dest_regs()) {
            auto & state = register_dependencies_[reg_id].state;
            if (state == RegisterDependency::encode(slot)) [[unlikely]] { state = forwarded_cycle; }
        }
        slot->successors.visit([this, forwarded_cycle](RobSlot * waiter) {
            --waiter->dependency_countdown;
            waiter->renamed_cycle = std::max(waiter->renamed_cycle, forwarded_cycle);
            if (waiter->dependency_countdown == 0) { enqueue_ready_(waiter); }
        });
        slot->successors.clear();
    }

    void wake_memory_waiters_(RobSlot * store_slot, common::cycle_t ready_cycle) {
        auto waiter_idx = store_slot->memory_waiter_head;
        while (waiter_idx != invalid_slot_idx_) {
            auto * waiter = rob_slots_.storage_data() + waiter_idx;
            const auto next = waiter->memory_waiter_next;
            --waiter->dependency_countdown;
            waiter->renamed_cycle = std::max(waiter->renamed_cycle, ready_cycle);
            if (waiter->dependency_countdown == 0) { enqueue_ready_(waiter); }
            waiter->memory_waiter_next = invalid_slot_idx_;
            waiter_idx = next;
        }
        store_slot->memory_waiter_head = invalid_slot_idx_;
    }

    template <trace::MicroOp::Type::underlying_t Type> void issue_one_(RobSlot * slot) {
        const auto * micro_op_ptr = slot->micro_op_ptr;

        if constexpr (Type == trace::MicroOp::Type::LOAD) {
            auto ready = std::max(issue_cycle_, slot->result_ready_cycle);
            if ((slot->memory_flags & MemoryAccessFlags::STRICT_ORDER) != 0) { ready = std::max(ready, ordered_store_ready_cycle_); }

            if ((slot->memory_flags & MemoryAccessFlags::CACHEABLE) != 0) {
                const auto forwarded = store_buffer_.forwarding_cycle(slot->memory_paddr, ready, slot->fetch_idx);
                if (forwarded != invalid_cycle_) {
                    ready = forwarded + store_buffer_forward_latency_;
#if DETAILED_STATS
                    stats_.store_buffer_forwards_.add_sample();
#endif
                }
                else {
                    const auto start = ready;
                    ready = dcache_->load(start, slot->memory_paddr, slot->memory_pc, RequestSource::DATA_ACCESS);
                    if (slot->memory_next_page_shift != 0) {
                        ready = std::max(ready, dcache_->load(start, slot->memory_next_paddr, slot->memory_pc, RequestSource::DATA_ACCESS));
                    }
                }
            }
            else {
                require_mmio_();
                const auto start = ready;
                ready = mmio_->load(start, slot->memory_paddr);
                if (slot->memory_next_page_shift != 0) { ready = std::max(ready, mmio_->load(start, slot->memory_next_paddr)); }
#if DETAILED_STATS
                stats_.mmio_loads_.add_sample();
#endif
            }

#if DETAILED_STATS
            slot->stats_memory_end = ready;
#endif
            wake_register_and_uop_dependents_(slot, ready);
            complete_barrier_(*slot, ready);
            slot->committed_cycle = ready + write_latency_ + commit_latency_;
        }
        else if constexpr (Type == trace::MicroOp::Type::STORE) {
            const auto executed_cycle = std::max(issue_cycle_, slot->memory_execute_ready_cycle);
            const auto request_ready = std::max(issue_cycle_, slot->result_ready_cycle);

            // Wake register dependents (e.g. post-indexed address update) at AGU completion.
            wake_register_and_uop_dependents_(slot, executed_cycle);

            common::cycle_t store_accepted_cycle = request_ready;
            if ((slot->memory_flags & MemoryAccessFlags::CACHEABLE) != 0) {
                // Cacheable stores commit to cache upon retirement; buffer for store-to-load forwarding now.
                slot->store_buffer_entry = store_buffer_.push(slot->memory_paddr, store_accepted_cycle, slot->fetch_idx, component_name_);
            }
            else {
                require_mmio_();
                auto start = request_ready;
                if (needs_tso_) { start = std::max(start, store_response_bound_); }
                const auto result = mmio_->store(start, slot->memory_paddr);
                auto posted_cycle = result.posted_cycle;
                auto completed_cycle = result.completed_cycle();
                if (slot->memory_next_page_shift != 0) {
                    const auto next = mmio_->store(start, slot->memory_next_paddr);
                    posted_cycle = std::max(posted_cycle, next.posted_cycle);
                    completed_cycle = std::max(completed_cycle, next.completed_cycle());
                }
                store_accepted_cycle = posted_cycle;
                slot->store_response_cycle = completed_cycle;
                store_response_bound_ = std::max(store_response_bound_, completed_cycle);
                if ((slot->memory_flags & MemoryAccessFlags::STRICT_ORDER) != 0) {
                    ordered_store_ready_cycle_ = std::max(ordered_store_ready_cycle_, completed_cycle);
                }
#if DETAILED_STATS
                stats_.mmio_stores_.add_sample();
#endif
            }

#if DETAILED_STATS
            slot->stats_memory_end = store_accepted_cycle;
#endif
            complete_barrier_(*slot, store_accepted_cycle);
            wake_memory_waiters_(slot, store_accepted_cycle);
            slot->committed_cycle = store_accepted_cycle + write_latency_ + commit_latency_;
        }
        else if constexpr (Type == trace::MicroOp::Type::TRANSLATE) {
            const auto executed = execute_<trace::MicroOp::Type::TRANSLATE>(slot);
#if DETAILED_STATS
            slot->stats_memory_begin = executed;
#endif
            const auto trans = translate_data_(executed, *slot);
#if DETAILED_STATS
            slot->stats_memory_end = trans.completed_cycle;
#endif
            wake_register_and_uop_dependents_(slot, trans.completed_cycle);
            complete_barrier_(*slot, trans.completed_cycle);
            slot->committed_cycle = trans.completed_cycle + write_latency_ + commit_latency_;
        }
        else if constexpr (Type == trace::MicroOp::Type::CACHE_MAINTAIN) {
            const auto executed = execute_<trace::MicroOp::Type::CACHE_MAINTAIN>(slot);
#if DETAILED_STATS
            slot->stats_memory_begin = executed;
#endif
            const auto trans = translate_data_(executed, *slot);
            auto start = trans.completed_cycle;
            if (needs_tso_) { start = std::max(start, store_response_bound_); }

            const auto maint_flags = micro_op_ptr->cache_maint_flags();
            uint8_t cache_ops = Cache::MaintainFlags::NONE;
            if ((maint_flags & trace::MicroOp::CacheMaintFlags::CLEAN) != 0) { cache_ops |= Cache::MaintainFlags::CLEAN; }
            if ((maint_flags & trace::MicroOp::CacheMaintFlags::INVALIDATE) != 0) { cache_ops |= Cache::MaintainFlags::INVALIDATE; }
            const int depth = (maint_flags & trace::MicroOp::CacheMaintFlags::STOP_AT_POU) ? pou_depth_ : -1;
            const auto done = dcache_cache_ ? dcache_cache_->maintain(start, Cache::MaintainFlags(cache_ops), slot->memory_paddr, depth) : start;
#if DETAILED_STATS
            slot->stats_memory_end = done;
#endif
            wake_register_and_uop_dependents_(slot, done);
            complete_barrier_(*slot, done);
            slot->committed_cycle = done + write_latency_ + commit_latency_;
        }
        else {
            // TRIVIAL or BRANCH
            const auto executed = execute_<Type>(slot);
            wake_register_and_uop_dependents_(slot, executed);
            complete_barrier_(*slot, executed);
            slot->committed_cycle = executed + write_latency_ + commit_latency_;
        }

        slot->status = RobSlot::Status::BEFORE_RETIRE;
        ++issue_count_;
    }

    void push_store_response_(common::cycle_t completed_cycle, uint64_t address, uint16_t buffer_entry, uint64_t generation) noexcept {
        store_responses_[store_response_tail_] = StoreResponse{
            .completed_cycle = completed_cycle,
            .address = address,
            .buffer_entry = buffer_entry,
            .generation = generation,
        };
        store_response_tail_ = (store_response_tail_ + 1 == store_queue_size_) ? 0 : (store_response_tail_ + 1);
        ++store_response_count_;
    }

    void release_stores_(common::cycle_t cycle) noexcept {
        while (store_response_count_ != 0 && store_responses_[store_response_head_].completed_cycle <= cycle) {
            const auto & entry = store_responses_[store_response_head_];
            store_buffer_.invalidate(entry.buffer_entry, entry.address, entry.generation);
            store_response_head_ = (store_response_head_ + 1 == store_queue_size_) ? 0 : (store_response_head_ + 1);
            --store_response_count_;
            --active_stores_;
        }
    }

    common::cycle_t next_commit_cycle_(const RobSlot & slot) const noexcept {
        if (commit_slot_shift_ != 64) {
            const auto ticket = std::max(slot.committed_cycle << commit_slot_shift_, next_commit_slot_);
            return ticket >> commit_slot_shift_;
        }
        auto at = std::max(retired_cycle_, slot.committed_cycle);
        if (at == commit_cycle_ && commits_in_cycle_ == commit_width_) { ++at; }
        return at;
    }

    [[gnu::always_inline]] void retire_one_() {
        auto & slot = rob_slots_.front();
        common::cycle_t at;
        if (commit_slot_shift_ != 64) {
            const auto ticket = std::max(slot.committed_cycle << commit_slot_shift_, next_commit_slot_);
            next_commit_slot_ = ticket + 1;
            at = ticket >> commit_slot_shift_;
        }
        else {
            at = next_commit_cycle_(slot);
            if (at != commit_cycle_) {
                commit_cycle_ = at;
                commits_in_cycle_ = 0;
            }
            ++commits_in_cycle_;
        }
        retired_cycle_ = at;

        const auto type = slot.micro_op_ptr->type();
#if DETAILED_STATS
        const auto flags = slot.micro_op_ptr->flags();
        const bool is_mem = (type == trace::MicroOp::Type::LOAD || type == trace::MicroOp::Type::STORE);
        const bool is_non_spec_ctrl = (flags.non_speculative || flags.read_barrier || flags.write_barrier) && !is_mem;
        const bool is_suspension_io = is_mem && ((slot.memory_flags & MemoryAccessFlags::CACHEABLE) == 0);
        const auto op_latency = op_class_info_list_[slot.micro_op_ptr->op_class()].latency;
        breakdown_.retire(at,
                          slot.stats_fetched + rob_entry_latency_,
                          slot.result_ready_cycle,
                          slot.stats_memory_begin,
                          slot.stats_memory_end,
                          is_suspension_io,
                          is_non_spec_ctrl ? (slot.stats_fetched + rename_latency_ + write_latency_) : invalid_cycle_,
                          is_non_spec_ctrl ? (slot.result_ready_cycle - op_latency) : invalid_cycle_);
#endif

        if (type == trace::MicroOp::Type::LOAD) { --active_loads_; }
        else if (type == trace::MicroOp::Type::STORE) {
            if ((slot.memory_flags & MemoryAccessFlags::CACHEABLE) != 0) {
                auto start = std::max(retired_cycle_ + store_writeback_latency_, slot.committed_cycle);
                if (needs_tso_) { start = std::max(start, store_response_bound_); }
                auto completed = dcache_->store(start, slot.memory_paddr, slot.memory_pc, RequestSource::DATA_ACCESS);
                if (slot.memory_next_page_shift != 0) {
                    completed = std::max(completed, dcache_->store(start, slot.memory_next_paddr, slot.memory_pc, RequestSource::DATA_ACCESS));
                }
                store_response_bound_ = std::max(store_response_bound_, completed);
                store_buffer_.expire(slot.store_buffer_entry, slot.memory_paddr, completed, slot.fetch_idx);
                push_store_response_(completed, slot.memory_paddr, slot.store_buffer_entry, slot.fetch_idx);
            }
            else {
                // Uncacheable/MMIO store was already issued; retain SQ slot until completion response arrives.
                push_store_response_(slot.store_response_cycle, slot.memory_paddr, invalid_store_buffer_entry_, slot.fetch_idx);
            }
        }
        rob_slots_.pop();
    }

    common::cycle_t barrier_ready_(const RobSlot & slot) {
        if (barriers_.empty()) { return issue_cycle_; }
        std::erase_if(barriers_, [this](const Barrier & b) { return b.ready <= issue_cycle_; });
        const auto type = slot.micro_op_ptr->type();
        const bool check_read = (type == trace::MicroOp::Type::LOAD || type == trace::MicroOp::Type::CACHE_MAINTAIN);
        const bool check_write = (type == trace::MicroOp::Type::STORE || type == trace::MicroOp::Type::CACHE_MAINTAIN);
        auto ready = issue_cycle_;
        for (const auto & b : barriers_) {
            if (b.sequence >= slot.fetch_idx) { continue; }
            if (!((check_read && b.blocks_loads) || (check_write && b.blocks_stores))) { continue; }
            ready = std::max(ready, b.ready == invalid_cycle_ ? std::max(issue_cycle_ + 1, b.producer->renamed_cycle) : b.ready);
        }
        return ready;
    }

    void complete_barrier_(const RobSlot & slot, common::cycle_t cycle) {
        const auto flags = slot.micro_op_ptr->flags();
        if (!flags.read_barrier && !flags.write_barrier) { return; }
        auto found = std::ranges::lower_bound(barriers_, slot.fetch_idx, {}, &Barrier::sequence);
        if (found == barriers_.end() || found->sequence != slot.fetch_idx) { LOG_FATAL(R"(O3 "{}" missing in-flight memory barrier)", component_name_); }
        found->ready = cycle;
    }

    [[gnu::always_inline]] void enqueue_ready_(RobSlot * slot) noexcept {
        const auto index = slot->renamed_cycle % rob_ready_bucket_num_;
        rob_ready_buckets_[index].push_back(slot);
        rob_bucket_ready_[index] = std::min(rob_bucket_ready_[index], slot->renamed_cycle);
    }

    common::cycle_t check_port_and_issue_budget_(RobSlot * slot) noexcept {
        const auto & info = op_class_info_list_[slot->micro_op_ptr->op_class()];
        uint8_t selected;
        common::cycle_t available;
#if !DETAILED_STATS
        if (info.group_kind != 0) {
            selected = info.port_range.first;
            const auto & group = pipelined_groups_[selected];
            const bool saturated =
                (info.group_kind == 1 && group.cycle == issue_cycle_ && group.count == static_cast<unsigned>(info.port_range.second - info.port_range.first));
            available = issue_cycle_ + saturated;
        }
        else
#endif
        {
            selected = best_ports_[info.port_range.first];
            available = port_cycles_[selected];
        }

        auto ready = std::max(issue_cycle_, available);
        if (issue_budget_cycle_ != issue_cycle_) {
            issue_budget_cycle_ = issue_cycle_;
            issues_this_cycle_ = 0;
        }
        if (ready == issue_cycle_ && issues_this_cycle_ == issue_width_) { ++ready; }
        if (ready == issue_cycle_) {
            ++issues_this_cycle_;
            slot->issue_port = selected;
        }
        return ready;
    }

    common::cycle_t check_strict_order_ready_(RobSlot * slot) {
        auto ready = std::max(issue_cycle_, slot->result_ready_cycle);
        for (const auto & older : rob_slots_) {
            if (&older == slot) { break; }
            if (older.status == RobSlot::Status::BEFORE_ISSUE) {
                ready = std::max(ready, issue_cycle_ + 1);
                continue;
            }
            ready = std::max(ready, older.committed_cycle + 1);
        }
        if (ready <= issue_cycle_) {
            while (&rob_slots_.front() != slot) { retire_one_(); }
            fetch_cycle_ = std::max(fetch_cycle_, retired_cycle_ + 1);
            ready = std::max(ready, retired_cycle_ + 1);
            if (needs_tso_ || slot->micro_op_ptr->type() == trace::MicroOp::Type::LOAD) { ready = std::max(ready, store_response_bound_); }
        }
        return ready;
    }

    void issue_current_cycle_(common::cycle_t advance_limit = invalid_cycle_) {
        if (issue_count_ == fetch_count_ && advance_limit != invalid_cycle_ && advance_limit > issue_cycle_) {
            issue_cycle_ = advance_limit - 1;
            return;
        }

        const auto bucket_index = issue_cycle_ % rob_ready_bucket_num_;
        if (rob_bucket_ready_[bucket_index] > issue_cycle_) {
            if (++empty_issue_cycles_ == 32) {
                empty_issue_cycles_ = 0;
                common::cycle_t next = invalid_cycle_;
                for (const auto time : rob_bucket_ready_) { next = std::min(next, time); }
                const auto target = std::min(next, advance_limit);
                if (target != invalid_cycle_ && target > issue_cycle_) { issue_cycle_ = target - 1; }
            }
            return;
        }
        empty_issue_cycles_ = 0;

        do {
            auto & bucket = rob_ready_buckets_[bucket_index];
            rob_bucket_ready_[bucket_index] = invalid_cycle_;
            size_t idx = 0;
            const size_t end_idx = bucket.size();
            size_t current_end_idx = end_idx;

            auto defer_slot = [&](RobSlot * slot, common::cycle_t next_cycle) {
                slot->renamed_cycle = next_cycle;
                enqueue_ready_(slot);
                --current_end_idx;
                bucket[idx] = bucket[current_end_idx];
            };

            while (idx < current_end_idx) {
                auto * slot = bucket[idx];
                if (slot->renamed_cycle != issue_cycle_) {
                    rob_bucket_ready_[bucket_index] = std::min(rob_bucket_ready_[bucket_index], slot->renamed_cycle);
                    ++idx;
                    continue;
                }

                const auto type = slot->micro_op_ptr->type();
                const bool is_mem = (type == trace::MicroOp::Type::LOAD || type == trace::MicroOp::Type::STORE);

                if (!barriers_.empty()) [[unlikely]] {
                    if (is_mem || type == trace::MicroOp::Type::CACHE_MAINTAIN) {
                        if (const auto ready = barrier_ready_(*slot); ready > issue_cycle_) {
                            defer_slot(slot, ready);
                            continue;
                        }
                    }
                }

                if (slot->non_speculative) [[unlikely]] {
                    auto ready = issue_cycle_;
                    for (const auto & older : rob_slots_) {
                        if (&older == slot) { break; }
                        ready = std::max(ready,
                                         older.status == RobSlot::Status::BEFORE_ISSUE ? (issue_cycle_ + 1)
                                                                                       : (older.committed_cycle + non_speculative_issue_delay_));
                    }
                    if (ready <= issue_cycle_) {
                        while (&rob_slots_.front() != slot) { retire_one_(); }
                        ready = std::max(ready, retired_cycle_ + non_speculative_issue_delay_);
                        ready = std::max(ready, store_response_bound_ + non_speculative_issue_delay_);
                    }
                    if (ready > issue_cycle_) {
                        defer_slot(slot, ready);
                        continue;
                    }
                }

                if (!slot->address_prepared) {
                    if (const auto ready = check_port_and_issue_budget_(slot); ready > issue_cycle_) {
                        defer_slot(slot, ready);
                        continue;
                    }
                    if (is_mem) { prepare_memory_access_(slot); }
                }

                if ((slot->memory_flags & MemoryAccessFlags::STRICT_ORDER) != 0) [[unlikely]] {
                    if (const auto ready = check_strict_order_ready_(slot); ready > issue_cycle_) {
                        defer_slot(slot, ready);
                        continue;
                    }
                }

                switch (type) {
                case trace::MicroOp::Type::TRIVIAL:
                    issue_one_<trace::MicroOp::Type::TRIVIAL>(slot);
                    break;
                case trace::MicroOp::Type::BRANCH:
                    issue_one_<trace::MicroOp::Type::BRANCH>(slot);
                    break;
                case trace::MicroOp::Type::LOAD:
                    issue_one_<trace::MicroOp::Type::LOAD>(slot);
                    break;
                case trace::MicroOp::Type::STORE:
                    issue_one_<trace::MicroOp::Type::STORE>(slot);
                    break;
                case trace::MicroOp::Type::TRANSLATE:
                    issue_one_<trace::MicroOp::Type::TRANSLATE>(slot);
                    break;
                case trace::MicroOp::Type::CACHE_MAINTAIN:
                    issue_one_<trace::MicroOp::Type::CACHE_MAINTAIN>(slot);
                    break;
                default:
                    std::unreachable();
                }

                --current_end_idx;
                bucket[idx] = bucket[current_end_idx];
            }

            auto * begin = bucket.begin();
            bucket.erase(begin + idx, begin + end_idx);
        } while (rob_bucket_ready_[bucket_index] == issue_cycle_);
    }

    inline static const std::string class_name_ = "O3";

    // Static hardware configuration.
    const std::string spec_name_;
    const std::string component_name_;
    const size_t fetch_width_;
    const size_t issue_width_;
    const size_t commit_width_;
    const unsigned commit_slot_shift_;
    const uint64_t fetch_buffer_size_;
    const uint64_t fetch_buffer_mask_;
    const bool pipelined_fetch_;

    const size_t rob_size_;
    const size_t load_queue_size_;
    const size_t store_queue_size_;

    const common::cycle_t rename_latency_;
    const common::cycle_t write_latency_;
    const common::cycle_t commit_latency_;
    const common::cycle_t store_buffer_forward_latency_;
    const common::cycle_t store_writeback_latency_;
    const common::cycle_t branch_mispredict_penalty_;
    const common::cycle_t squash_to_fetch_latency_;
    const common::cycle_t serialize_issue_delay_;
    const common::cycle_t non_speculative_issue_delay_;

    const bool needs_tso_;
    const int pou_depth_;
    const int mmu_pou_depth_;

    // Frontend fetch & branch state.
    uint64_t fetch_buffer_base_ = invalid_addr_;
    uint64_t last_cross_fetch_ = invalid_addr_;
    common::cycle_t fetch_cycle_ = 0;
    common::cycle_t issue_cycle_ = 0;
    size_t current_cycle_fetch_count_ = 0;
    uint8_t empty_issue_cycles_ = 0;
    uint64_t fetch_count_ = 0;
    uint64_t issue_count_ = 0;
    bool serialize_after_ = false;
    bool squash_after_ = false;
    uint64_t previous_fetch_end_ = invalid_addr_;
    common::cycle_t previous_fetch_cycle_ = 0;
    bool previous_fetch_branch_ = false;
    bool previous_branch_correct_ = false;
    uint64_t previous_branch_target_ = 0;

    // Issue & commit bandwidth calendars.
    common::cycle_t next_commit_slot_ = 0;
    common::cycle_t commit_cycle_ = 0;
    size_t commits_in_cycle_ = 0;
    size_t issues_this_cycle_ = 0;
    common::cycle_t issue_budget_cycle_ = invalid_cycle_;

    // ROB, ready buckets, and dependency tables.
    common::CircularQueue<RobSlot> rob_slots_;
    std::vector<uint32_t> next_page_ptw_paths_;
    std::array<ReadyBucket, rob_ready_bucket_num_> rob_ready_buckets_;
    std::array<common::cycle_t, rob_ready_bucket_num_> rob_bucket_ready_ = [] {
        std::array<common::cycle_t, rob_ready_bucket_num_> times;
        times.fill(invalid_cycle_);
        return times;
    }();
    std::array<RegisterDependency, 256> register_dependencies_{};
    std::array<std::vector<std::pair<uint64_t, RobSlot *>>, uop_dependency_bucket_num_> uop_dependency_buckets_;
    std::vector<Barrier> barriers_;

    // LSQ, store buffer, and store set predictor.
    size_t active_loads_ = 0;
    size_t active_stores_ = 0;
    std::vector<StoreResponse> store_responses_;
    size_t store_response_head_ = 0;
    size_t store_response_tail_ = 0;
    size_t store_response_count_ = 0;
    common::cycle_t store_response_bound_ = 0;
    common::cycle_t ordered_store_ready_cycle_ = 0;
    common::cycle_t retired_cycle_ = 0;
    StoreBuffer store_buffer_;
    StoreSet store_sets_;

    // Execution ports.
    const std::array<OpClassInfo, 256> op_class_info_list_;
    std::array<common::cycle_t, 256> port_cycles_{};
    std::array<uint8_t, 256> best_ports_{};
#if !DETAILED_STATS
    struct PipelinedGroup {
        common::cycle_t cycle = invalid_cycle_;
        unsigned count = 0;
    };
    std::array<PipelinedGroup, 256> pipelined_groups_{};
#endif

    // Active segment PTW dictionary view.
    std::span<const trace::PTWPath> ptw_paths_{};

    // Connected external subcomponents.
    Memory * icache_ = nullptr;
    Memory * dcache_ = nullptr;
    Cache * dcache_cache_ = nullptr;
    Mmu * immu_ = nullptr;
    Mmu * dmmu_ = nullptr;
    Mmio * mmio_ = nullptr;
    BranchPredictor * branch_predictor_ = nullptr;

#if DETAILED_STATS
    const common::cycle_t rob_entry_latency_;
    CycleBreakdownTracker breakdown_;
    O3Stats stats_;
#endif
};

} // namespace modules

#endif // MODULES_CPU_O3_HPP
