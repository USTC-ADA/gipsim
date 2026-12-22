#ifndef MODULES_MEMORY_DRAM_HPP
#define MODULES_MEMORY_DRAM_HPP

#include "common/log.hpp"
#include "common/types.hpp"
#include "interface/module.hpp"
#include "modules/memory/memory.hpp"
#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <vector>

#if DETAILED_STATS

#include "common/enum.hpp"
#include "common/moment_accumulator.hpp"
#include "interface/stats.hpp"
#include <array>

#endif // DETAILED_STATS

namespace modules {

#if DETAILED_STATS

namespace _details {

struct DramRowOutcome : common::EnumBase<uint8_t> {
    INIT_ENUM;

    ADD_ENUM_VALUE(ROW_HIT, 0);
    ADD_ENUM_VALUE(ROW_CLOSED, 1);
    ADD_ENUM_VALUE(ROW_CONFLICT, 2);
    ADD_ENUM_VALUE(_COUNT, 3);
};

} // namespace _details

class DramStats final : public interface::Stats {
    friend class Dram;

private:
    std::array<common::MomentAccumulator<1>, _details::DramRowOutcome::_COUNT> load_outcomes_;
    std::array<common::MomentAccumulator<1>, _details::DramRowOutcome::_COUNT> store_outcomes_;
    std::array<common::MomentAccumulator<1>, RequestSource::_COUNT> source_stats_;
    common::MomentAccumulator<0> buffered_writes_;
    common::MomentAccumulator<0> write_batches_;

    void record_access_(bool is_store, RequestSource req_src, _details::DramRowOutcome outcome, common::cycle_t latency) noexcept {
        auto & outcomes = is_store ? store_outcomes_ : load_outcomes_;
        outcomes[outcome].add_sample(latency);
        if (req_src < RequestSource::_COUNT) { source_stats_[req_src].add_sample(latency); }
    }

public:
    explicit DramStats(const nlohmann::json &) {}

    nlohmann::json dump_json() const override final {
        using RowOutcome = _details::DramRowOutcome;

        auto make_op = [](const std::array<common::MomentAccumulator<1>, RowOutcome::_COUNT> & outcomes) {
            common::MomentAccumulator<1> total;
            for (const auto & acc : outcomes) { total += acc; }
            const auto count = total.count();

            auto make_outcome = [count](const common::MomentAccumulator<1> & acc) {
                const auto n = acc.count();
                return nlohmann::json{
                    {           "count",                                                                 n },
                    {            "rate", count ? static_cast<double>(n) / static_cast<double>(count) : 0.0 },
                    { "average_latency",                                              n ? acc.mean() : 0.0 },
                };
            };

            // clang-format off
            return nlohmann::json{
                {           "count", count                      },
                { "average_latency", count ? total.mean() : 0.0 },
                {         "outcome", {
                    {      "row_hit", make_outcome(outcomes[RowOutcome::ROW_HIT])      },
                    {   "row_closed", make_outcome(outcomes[RowOutcome::ROW_CLOSED])   },
                    { "row_conflict", make_outcome(outcomes[RowOutcome::ROW_CONFLICT]) },
                } },
            };
            // clang-format on
        };

        auto make_source = [this](RequestSource::underlying_t src) {
            const auto & acc = source_stats_[src];
            const auto count = acc.count();
            return nlohmann::json{
                {           "count",                    count },
                { "average_latency", count ? acc.mean() : 0.0 },
            };
        };

        // clang-format off
        return nlohmann::json{
            { "buffered_writes", buffered_writes_.count() },
            {   "write_batches", write_batches_.count()   },
            {            "load", make_op(load_outcomes_)  },
            {           "store", make_op(store_outcomes_) },
            {       "by_source", {
                {     "data_access", make_source(RequestSource::DATA_ACCESS)     },
                {    "instr_access", make_source(RequestSource::INSTR_ACCESS)    },
                { "page_table_walk", make_source(RequestSource::PAGE_TABLE_WALK) },
                {        "prefetch", make_source(RequestSource::PREFETCH)        },
                {       "writeback", make_source(RequestSource::WRITEBACK)       },
            } },
        };
        // clang-format on
    }

    Stats & operator+=(const Stats & rhs) override final {
        const auto & other = dynamic_cast<const DramStats &>(rhs);
        for (size_t i = 0; i < _details::DramRowOutcome::_COUNT; ++i) {
            load_outcomes_[i] += other.load_outcomes_[i];
            store_outcomes_[i] += other.store_outcomes_[i];
        }
        for (size_t i = 0; i < RequestSource::_COUNT; ++i) { source_stats_[i] += other.source_stats_[i]; }
        buffered_writes_ += other.buffered_writes_;
        write_batches_ += other.write_batches_;
        return *this;
    }

    void reset() override final {
        std::ranges::for_each(load_outcomes_, &common::MomentAccumulator<1>::reset);
        std::ranges::for_each(store_outcomes_, &common::MomentAccumulator<1>::reset);
        std::ranges::for_each(source_stats_, &common::MomentAccumulator<1>::reset);
        buffered_writes_.reset();
        write_batches_.reset();
    }
};

#endif // DETAILED_STATS

/**
 * @brief Open-row single-channel DRAM timing model implementing the Memory interface.
 *
 * @note Physical addresses decode LSB-to-MSB as [column offset | rank/bank | row].
 *       Models per-bank open rows, row-hit / activate / precharge timing (tRAS, tRTP, tWR),
 *       bank-group column spacing (tCCD_L), shared channel burst reservations supporting
 *       out-of-order arrivals, batched writeback buffering with read/write turnaround (tRTW, tWTR),
 *       and an optional M/D/1 statistical shared-queue approximation across concurrent units.
 */
class Dram final : public Memory {
public:
    Dram(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name)),
          row_size_(spec_configs.at("row_size").get<uint64_t>()),
          banks_per_rank_(spec_configs.at("banks_per_rank").get<uint32_t>()),
          ranks_(spec_configs.at("ranks").get<uint32_t>()),
          max_accesses_per_row_(spec_configs.at("max_accesses_per_row").get<uint32_t>()),
          row_hit_latency_(spec_configs.at("row_hit_latency").get<common::cycle_t>()),
          activate_latency_(spec_configs.at("activate_latency").get<common::cycle_t>()),
          precharge_latency_(spec_configs.at("precharge_latency").get<common::cycle_t>()),
          burst_interval_(spec_configs.at("burst_interval").get<common::cycle_t>()),
          minimum_active_time_(spec_configs.at("minimum_active_time").get<common::cycle_t>()),
          read_to_precharge_(spec_configs.at("read_to_precharge").get<common::cycle_t>()),
          write_to_precharge_(spec_configs.at("write_to_precharge").get<common::cycle_t>()),
          read_to_write_(spec_configs.at("read_to_write").get<common::cycle_t>()),
          write_to_read_(spec_configs.at("write_to_read").get<common::cycle_t>()),
          min_reads_per_switch_(spec_configs.at("min_reads_per_switch").get<size_t>()),
          write_head_scheduling_(spec_configs.at("write_head_scheduling").get<bool>()),
          write_buffer_entries_(spec_configs.at("write_buffer_entries").get<size_t>()),
          write_batch_size_(spec_configs.at("write_batch_size").get<size_t>()),
          write_high_thresh_perc_(spec_configs.at("write_high_thresh_perc").get<size_t>()),
          write_low_thresh_perc_(spec_configs.at("write_low_thresh_perc").get<size_t>()),
          write_high_watermark_(write_buffer_entries_ * write_high_thresh_perc_ / 100),
          write_low_watermark_(write_buffer_entries_ * write_low_thresh_perc_ / 100),
          bank_groups_per_rank_(spec_configs.at("bank_groups_per_rank").get<size_t>()),
          bank_group_interval_(spec_configs.at("bank_group_interval").get<common::cycle_t>()),
          shared_queue_(spec_configs.at("shared_queue").get<bool>()),
          shared_queue_entries_(spec_configs.at("shared_queue_entries").get<size_t>()),
          banks_(static_cast<size_t>(banks_per_rank_) * ranks_),
          group_ready_(bank_groups_per_rank_ * ranks_, 0),
          queue_group_counts_(bank_groups_per_rank_ * ranks_, 0),
          row_shift_(static_cast<unsigned>(std::countr_zero(row_size_))),
          bank_shift_(static_cast<unsigned>(std::countr_zero(banks_.size()))),
          bank_mask_(banks_.size() - 1),
          banks_per_rank_shift_(static_cast<unsigned>(std::countr_zero(banks_per_rank_))),
          bank_group_mask_(bank_groups_per_rank_ ? bank_groups_per_rank_ - 1 : 0)
#if DETAILED_STATS
          ,
          stats_(spec_configs)
#endif
    {
        validate_configs_();
        writes_.reserve(write_buffer_entries_);
    }

    common::cycle_t load(common::cycle_t start_cycle, uint64_t addr, uint64_t, RequestSource req_src) override final {
        advance_writes_(start_cycle);
        const auto completed = access_(start_cycle, addr, false, req_src, start_cycle);
        ++reads_since_batch_;
        schedule_writes_(start_cycle);
        if (write_to_read_ != 0 && writes_.size() >= write_high_watermark_ && writes_.size() >= write_batch_size_
            && reads_since_batch_ >= min_reads_per_switch_) {
            drain_write_batch_(pending_write_cycle_);
        }
        return completed;
    }

    common::cycle_t store(common::cycle_t start_cycle, uint64_t addr, uint64_t, RequestSource req_src) override final {
        advance_writes_(start_cycle);
        if (write_buffer_entries_ == 0 || req_src != RequestSource::WRITEBACK) { return access_(start_cycle, addr, true, req_src, start_cycle); }

        enqueue_write_(start_cycle, addr, req_src);
#if DETAILED_STATS
        stats_.buffered_writes_.add_sample();
#endif

        if (write_to_read_ == 0) {
            if (writes_.size() >= write_high_watermark_) { drain_write_batch_(start_cycle); }
        }
        else {
            schedule_writes_(start_cycle);
            if (writes_.size() >= write_buffer_entries_ || (writes_.size() >= write_high_watermark_ && reads_since_batch_ >= min_reads_per_switch_)) {
                drain_write_batch_(pending_write_cycle_);
            }
            advance_writes_(start_cycle);
        }
        return start_cycle + row_hit_latency_;
    }

    void connect(const std::string & subcomponent_type, Module *) override final {
        LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
    }

    void disconnect() override final {}

    const std::string & class_name() const override final { return class_name_; }
    const std::string & spec_name() const override final { return spec_name_; }
    const std::string & component_name() const override final { return component_name_; }

    // Per-worker active-unit estimate for the shared-queue M/D/1 model; updated before each segment replay.
    static void set_memory_participation(double participation) noexcept { memory_participation_ = participation; }

#if DETAILED_STATS

    const interface::Stats & stats() const override final { return stats_; }
    void reset_stats() override final { stats_.reset(); }

#endif // DETAILED_STATS

private:
    static constexpr uint64_t no_row_ = std::numeric_limits<uint64_t>::max();
    static constexpr common::cycle_t no_pending_write_ = std::numeric_limits<common::cycle_t>::max();
    static constexpr uint32_t prune_interval_ = 1'024;

    struct Bank {
        uint64_t open_row = no_row_;
        common::cycle_t precharge_ready_cycle = 0;
        common::cycle_t next_ready_cycle = 0;
        uint32_t accesses_to_open_row = 0;
    };

    struct Write {
        common::cycle_t cycle = 0;
        uint64_t addr = 0;
        RequestSource req_src = RequestSource::WRITEBACK;
    };

    struct Interval {
        common::cycle_t begin = 0;
        common::cycle_t end = 0;
    };

    void validate_configs_() const {
        if (row_size_ < 64 || !std::has_single_bit(row_size_) || banks_per_rank_ == 0 || ranks_ == 0 || !std::has_single_bit(banks_.size())
            || max_accesses_per_row_ == 0 || burst_interval_ == 0 || row_hit_latency_ < burst_interval_ || row_shift_ + bank_shift_ >= 64) {
            LOG_FATAL(R"(Invalid DRAM geometry or timing configuration for "{}")", component_name_);
        }
        if (write_high_thresh_perc_ > 100 || write_low_thresh_perc_ > write_high_thresh_perc_) {
            LOG_FATAL(R"(Invalid DRAM write thresholds for "{}")", component_name_);
        }
        if (write_buffer_entries_ > 0
            && (write_high_thresh_perc_ == 0 || write_low_watermark_ >= write_high_watermark_ || write_batch_size_ == 0
                || write_batch_size_ > write_high_watermark_)) {
            LOG_FATAL(R"(Invalid DRAM write buffer configuration for "{}")", component_name_);
        }
        if (shared_queue_ && shared_queue_entries_ == 0) { LOG_FATAL(R"(Dram "{}" shared_queue_entries must be positive)", component_name_); }
        if (bank_groups_per_rank_ > 0
            && (!std::has_single_bit(bank_groups_per_rank_) || bank_groups_per_rank_ > banks_per_rank_ || !std::has_single_bit(banks_per_rank_))) {
            LOG_FATAL(R"(Invalid DRAM bank group configuration for "{}")", component_name_);
        }
    }

    size_t bank_of_(uint64_t addr) const noexcept { return static_cast<size_t>((addr >> row_shift_) & bank_mask_); }
    uint64_t row_of_(uint64_t addr) const noexcept { return addr >> (row_shift_ + bank_shift_); }

    size_t bank_group_of_(size_t bank_index) const noexcept {
        return (bank_index >> banks_per_rank_shift_) * bank_groups_per_rank_ + (bank_index & bank_group_mask_);
    }

    void enqueue_write_(common::cycle_t cycle, uint64_t addr, RequestSource req_src) {
        const Write incoming{ .cycle = cycle, .addr = addr, .req_src = req_src };
        if (write_to_read_ == 0 || writes_.empty() || writes_.back().cycle <= cycle) { writes_.push_back(incoming); }
        else {
            const auto pos = std::ranges::upper_bound(writes_, cycle, {}, &Write::cycle);
            writes_.insert(pos, incoming);
        }
    }

    common::cycle_t statistical_queue_delay_(common::cycle_t cycle, size_t bank_index) {
        const double clients = shared_queue_ ? memory_participation_ : 1.0;
        if (clients <= 1.0) { return 0; }

        const auto window = shared_queue_entries_ * burst_interval_;
        const auto now = std::max(cycle, queue_last_cycle_);
        queue_last_cycle_ = now;

        if (now - queue_window_start_ >= window) {
            const double elapsed = static_cast<double>(now - queue_window_start_);
            double service = static_cast<double>(burst_interval_);
            if (queue_arrivals_ > 0 && !queue_group_counts_.empty()) {
                const auto busiest = *std::ranges::max_element(queue_group_counts_);
                const double concentration = static_cast<double>(busiest) / static_cast<double>(queue_arrivals_);
                service = std::max(service, static_cast<double>(bank_group_interval_) * concentration);
            }
            const double own_util = static_cast<double>(queue_arrivals_) * service / elapsed;
            queue_utilization_ = (elapsed > 4.0 * static_cast<double>(window)) ? own_util : (0.75 * queue_utilization_ + 0.25 * own_util);

            const double cap = static_cast<double>(shared_queue_entries_) * service;
            auto waiting = [cap, service](double rho) {
                if (rho >= 1.0) { return cap; }
                return std::min(cap, service * rho / (2.0 * (1.0 - rho)));
            };
            const double extra = waiting(queue_utilization_ * clients) - waiting(queue_utilization_);
            queue_delay_ = static_cast<common::cycle_t>(std::max(0.0, extra));

            queue_arrivals_ = 0;
            std::ranges::fill(queue_group_counts_, 0);
            queue_window_start_ = now;
        }

        ++queue_arrivals_;
        if (!queue_group_counts_.empty()) { ++queue_group_counts_[bank_group_of_(bank_index)]; }
        return queue_delay_;
    }

    void schedule_writes_(common::cycle_t cycle) noexcept {
        if (write_to_read_ == 0) { return; }
        if (writes_.size() <= write_low_watermark_ || writes_.size() < write_batch_size_) {
            pending_write_cycle_ = no_pending_write_;
            return;
        }
        const auto read_turnaround = reads_seen_ ? (last_read_command_ + read_to_write_) : common::cycle_t{ 0 };
        pending_write_cycle_ = std::max({ cycle, writes_[write_batch_size_ - 1].cycle, last_write_batch_end_, read_turnaround });
    }

    void advance_writes_(common::cycle_t cycle) {
        if (write_to_read_ == 0) { return; }
        while (pending_write_cycle_ <= cycle) { drain_write_batch_(pending_write_cycle_); }
    }

    void prepare_write_bank_queues_() {
        constexpr auto absent = std::numeric_limits<size_t>::max();
        write_next_.assign(writes_.size(), absent);
        write_selected_.assign(writes_.size(), false);
        write_heads_.assign(banks_.size(), absent);
        write_tails_.assign(banks_.size(), absent);
        write_active_.clear();

        for (size_t i = 0; i < writes_.size(); ++i) {
            const auto bank = bank_of_(writes_[i].addr);
            if (write_heads_[bank] == absent) {
                write_heads_[bank] = i;
                write_active_.push_back(bank);
            }
            else { write_next_[write_tails_[bank]] = i; }
            write_tails_[bank] = i;
        }
    }

    size_t select_next_write_(common::cycle_t start) {
        constexpr auto absent = std::numeric_limits<size_t>::max();
        auto best_ready = std::numeric_limits<common::cycle_t>::max();
        size_t selected = 0;
        size_t active_idx = 0;

        for (size_t j = 0; j < write_active_.size(); ++j) {
            const auto bank_index = write_active_[j];
            const auto index = write_heads_[bank_index];
            const auto & request = writes_[index];
            const auto & bank = banks_[bank_index];

            auto ready = std::max({ start, request.cycle, bank.next_ready_cycle });
            if (row_of_(request.addr) != bank.open_row) {
                if (bank.open_row != no_row_) { ready = std::max(ready, bank.precharge_ready_cycle) + precharge_latency_; }
                ready += activate_latency_;
            }
            if (bank_groups_per_rank_ > 0) { ready = std::max(ready, group_ready_[bank_group_of_(bank_index)]); }

            if (ready < best_ready || (ready == best_ready && index < selected)) {
                best_ready = ready;
                selected = index;
                active_idx = j;
            }
        }

        const auto bank_index = write_active_[active_idx];
        write_heads_[bank_index] = write_next_[selected];
        write_selected_[selected] = true;
        if (write_heads_[bank_index] == absent) {
            write_active_[active_idx] = write_active_.back();
            write_active_.pop_back();
        }
        return selected;
    }

    void drain_write_batch_(common::cycle_t access_cycle) {
        const size_t batch_count = std::min(write_batch_size_, writes_.size());
        if (batch_count == 0) {
            pending_write_cycle_ = no_pending_write_;
            return;
        }

        auto batch_begin = write_to_read_ ? access_cycle : std::numeric_limits<common::cycle_t>::max();
        common::cycle_t batch_end = 0;
        const auto read_turnaround = reads_seen_ ? (last_read_command_ + read_to_write_) : common::cycle_t{ 0 };
        const auto start = write_to_read_ ? std::max({ access_cycle, read_turnaround, last_write_batch_end_ }) : access_cycle;
        const bool reorder = (write_to_read_ != 0) && write_head_scheduling_;

        if (reorder) { prepare_write_bank_queues_(); }

        for (size_t i = 0; i < batch_count; ++i) {
            const size_t selected = reorder ? select_next_write_(start) : i;
            const auto & request = writes_[selected];
            const auto done = access_(std::max(start, request.cycle), request.addr, true, request.req_src, request.cycle);
            const auto command = done - row_hit_latency_;
            batch_begin = std::min(batch_begin, command);
            batch_end = std::max(batch_end, command + write_to_read_);
        }

        if (write_to_read_ != 0) { add_write_period_(batch_begin, batch_end); }
        last_write_batch_end_ = batch_end;
        reads_since_batch_ = 0;

        if (reorder) {
            size_t kept = 0;
            for (size_t j = 0; j < writes_.size(); ++j) {
                if (!write_selected_[j]) { writes_[kept++] = writes_[j]; }
            }
            writes_.resize(kept);
        }
        else { writes_.erase(writes_.begin(), writes_.begin() + static_cast<std::ptrdiff_t>(batch_count)); }

#if DETAILED_STATS
        stats_.write_batches_.add_sample();
#endif
        schedule_writes_(last_write_batch_end_);
    }

    void add_write_period_(common::cycle_t begin, common::cycle_t end) {
        auto first = std::ranges::lower_bound(write_periods_, begin, {}, &Interval::end);
        auto last = first;
        while (last != write_periods_.end() && last->begin <= end) {
            begin = std::min(begin, last->begin);
            end = std::max(end, last->end);
            ++last;
        }
        const auto pos = first - write_periods_.begin();
        write_periods_.erase(first, last);
        write_periods_.insert(write_periods_.begin() + pos, Interval{ .begin = begin, .end = end });
    }

    common::cycle_t read_after_batch_(common::cycle_t cycle) const noexcept {
        if (write_to_read_ == 0) { return cycle; }
        auto it = std::ranges::upper_bound(write_periods_, cycle, {}, &Interval::end);
        for (; it != write_periods_.end() && cycle + read_to_write_ > it->begin; ++it) { cycle = std::max(cycle, it->end); }
        return cycle;
    }

    void prune_intervals_() {
        common::cycle_t earliest = std::numeric_limits<common::cycle_t>::max();
        if (bank_groups_per_rank_ > 0) {
            for (size_t i = 0; i < banks_.size(); ++i) { earliest = std::min(earliest, std::max(banks_[i].next_ready_cycle, group_ready_[bank_group_of_(i)])); }
        }
        else {
            for (const auto & bank : banks_) { earliest = std::min(earliest, bank.next_ready_cycle); }
        }

        const auto chan_first = std::ranges::upper_bound(channel_intervals_, earliest, {}, &Interval::end);
        channel_intervals_.erase(channel_intervals_.begin(), chan_first);
        const auto write_first = std::ranges::upper_bound(write_periods_, earliest, {}, &Interval::end);
        write_periods_.erase(write_periods_.begin(), write_first);
        requests_since_prune_ = 0;
    }

    common::cycle_t reserve_channel_(common::cycle_t command_cycle, bool is_store) {
        size_t next = 0;
        while (true) {
            if (!is_store) { command_cycle = read_after_batch_(command_cycle); }
            next = static_cast<size_t>(std::ranges::upper_bound(channel_intervals_, command_cycle, {}, &Interval::begin) - channel_intervals_.begin());
            if (next != 0) { command_cycle = std::max(command_cycle, channel_intervals_[next - 1].end); }
            while (next != channel_intervals_.size() && command_cycle + burst_interval_ > channel_intervals_[next].begin) {
                command_cycle = std::max(command_cycle, channel_intervals_[next].end);
                ++next;
            }
            if (!is_store) {
                const auto after_write = read_after_batch_(command_cycle);
                if (after_write > command_cycle) {
                    command_cycle = after_write;
                    continue;
                }
            }
            break;
        }

        const auto begin = command_cycle;
        auto end = command_cycle + burst_interval_;
        if (next != 0 && channel_intervals_[next - 1].end == begin) {
            if (next != channel_intervals_.size() && channel_intervals_[next].begin == end) {
                end = channel_intervals_[next].end;
                channel_intervals_.erase(channel_intervals_.begin() + static_cast<std::ptrdiff_t>(next));
            }
            channel_intervals_[next - 1].end = end;
        }
        else if (next != channel_intervals_.size() && channel_intervals_[next].begin == end) { channel_intervals_[next].begin = begin; }
        else { channel_intervals_.insert(channel_intervals_.begin() + static_cast<std::ptrdiff_t>(next), Interval{ .begin = begin, .end = end }); }

        return command_cycle;
    }

    common::cycle_t access_(common::cycle_t access_cycle, uint64_t addr, bool is_store, [[maybe_unused]] RequestSource req_src,
                            [[maybe_unused]] common::cycle_t stats_start_cycle) {
        if (++requests_since_prune_ == prune_interval_) { prune_intervals_(); }

        const auto bank_index = bank_of_(addr);
        const auto row = row_of_(addr);
        auto & bank = banks_[bank_index];

        auto bank_cycle = std::max(access_cycle + statistical_queue_delay_(access_cycle, bank_index), bank.next_ready_cycle);
#if DETAILED_STATS
        const auto row_outcome = (bank.open_row == row)       ? _details::DramRowOutcome::ROW_HIT
                                 : (bank.open_row == no_row_) ? _details::DramRowOutcome::ROW_CLOSED
                                                              : _details::DramRowOutcome::ROW_CONFLICT;
#endif
        if (bank.open_row != row) {
            if (bank.open_row != no_row_) { bank_cycle = std::max(bank_cycle, bank.precharge_ready_cycle) + precharge_latency_; }
            bank.precharge_ready_cycle = bank_cycle + minimum_active_time_;
            bank_cycle += activate_latency_;
            bank.open_row = row;
            bank.accesses_to_open_row = 0;
        }

        auto earliest_cmd = bank_cycle;
        const size_t group = bank_groups_per_rank_ ? bank_group_of_(bank_index) : 0;
        if (bank_groups_per_rank_ > 0) { earliest_cmd = std::max(earliest_cmd, group_ready_[group]); }

        const auto command_cycle = reserve_channel_(earliest_cmd, is_store);

        bank.precharge_ready_cycle = std::max(bank.precharge_ready_cycle, command_cycle + (is_store ? write_to_precharge_ : read_to_precharge_));
        ++bank.accesses_to_open_row;
        if (bank_groups_per_rank_ > 0) { group_ready_[group] = command_cycle + bank_group_interval_; }
        bank.next_ready_cycle = command_cycle + burst_interval_;

        if (!is_store) {
            last_read_command_ = std::max(last_read_command_, command_cycle);
            reads_seen_ = true;
        }

        const auto ready_cycle = command_cycle + row_hit_latency_;
        if (bank.accesses_to_open_row == max_accesses_per_row_) {
            bank.open_row = no_row_;
            bank.next_ready_cycle = std::max(bank.next_ready_cycle, bank.precharge_ready_cycle) + precharge_latency_;
        }

#if DETAILED_STATS
        stats_.record_access_(is_store, req_src, row_outcome, ready_cycle - stats_start_cycle);
#endif
        return ready_cycle;
    }

    inline static const std::string class_name_ = "Dram";
    inline static thread_local double memory_participation_ = 1.0;

    const std::string spec_name_;
    const std::string component_name_;

    // Geometry & timing parameters (all latencies in CPU cycles).
    const uint64_t row_size_;
    const uint32_t banks_per_rank_;
    const uint32_t ranks_;
    const uint32_t max_accesses_per_row_;

    const common::cycle_t row_hit_latency_;
    const common::cycle_t activate_latency_;
    const common::cycle_t precharge_latency_;
    const common::cycle_t burst_interval_;
    const common::cycle_t minimum_active_time_;
    const common::cycle_t read_to_precharge_;
    const common::cycle_t write_to_precharge_;
    const common::cycle_t read_to_write_;
    const common::cycle_t write_to_read_;

    // Write-buffer & turnaround configuration.
    const size_t min_reads_per_switch_;
    const bool write_head_scheduling_;
    const size_t write_buffer_entries_;
    const size_t write_batch_size_;
    const size_t write_high_thresh_perc_;
    const size_t write_low_thresh_perc_;
    const size_t write_high_watermark_;
    const size_t write_low_watermark_;

    // Bank-group & shared-queue configuration.
    const size_t bank_groups_per_rank_;
    const common::cycle_t bank_group_interval_;
    const bool shared_queue_;
    const size_t shared_queue_entries_;

    // Runtime bank & channel state.
    std::vector<Bank> banks_;
    std::vector<common::cycle_t> group_ready_;
    std::vector<uint64_t> queue_group_counts_;

    // Precomputed bit-decoding constants.
    const unsigned row_shift_;
    const unsigned bank_shift_;
    const size_t bank_mask_;
    const unsigned banks_per_rank_shift_;
    const size_t bank_group_mask_;

    // Write-batch & turnaround runtime state.
    common::cycle_t last_read_command_ = 0;
    common::cycle_t last_write_batch_end_ = 0;
    common::cycle_t pending_write_cycle_ = no_pending_write_;
    size_t reads_since_batch_ = 0;
    bool reads_seen_ = false;
    std::vector<Write> writes_;
    std::vector<size_t> write_next_;
    std::vector<size_t> write_heads_;
    std::vector<size_t> write_tails_;
    std::vector<size_t> write_active_;
    std::vector<bool> write_selected_;

    // Statistical shared-queue runtime state.
    double queue_utilization_ = 0.0;
    common::cycle_t queue_delay_ = 0;
    common::cycle_t queue_window_start_ = 0;
    common::cycle_t queue_last_cycle_ = 0;
    uint64_t queue_arrivals_ = 0;

    // Channel & write-mode interval calendars.
    std::vector<Interval> channel_intervals_;
    std::vector<Interval> write_periods_;
    uint32_t requests_since_prune_ = 0;

#if DETAILED_STATS

    DramStats stats_;

#endif // DETAILED_STATS
};

} // namespace modules

#endif // MODULES_MEMORY_DRAM_HPP
