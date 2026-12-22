#ifndef MODULES_BRANCH_PREDICTOR_TOURNAMENT_PREDICTOR_HPP
#define MODULES_BRANCH_PREDICTOR_TOURNAMENT_PREDICTOR_HPP

#include "common/log.hpp"
#include "interface/module.hpp"
#include "modules/branch_predictor/branch_predictor.hpp"
#include "trace/instr.hpp"
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <vector>

#if DETAILED_STATS

#include "common/moment_accumulator.hpp"
#include "interface/stats.hpp"
#include <algorithm>

#endif // DETAILED_STATS

namespace modules {

namespace _details {

template <typename T> class NbitOperator {
private:
    T mask_;
    T msb_mask_;

    static size_t validate_width_(size_t width) {
        if (width == 0 || width > sizeof(T) * 8) { LOG_FATAL("Invalid NbitOperator width {} (must be in 1..{})", width, sizeof(T) * 8); }
        return width;
    }

public:
    explicit NbitOperator(size_t width)
        : mask_(validate_width_(width) == sizeof(T) * 8 ? ~T{ 0 } : static_cast<T>((T{ 1 } << width) - 1)),
          msb_mask_(static_cast<T>(T{ 1 } << (width - 1))) {}

    void increase(T & ref) const noexcept {
        if (ref < mask_) { ++ref; }
    }
    void decrease(T & ref) const noexcept {
        if (ref > 0) { --ref; }
    }
    void assign(T & ref, T value) const noexcept { ref = value; }
    void shift_in(T & ref, bool bit) const noexcept { ref = ((ref << 1) | bit) & mask_; }

    T value(T value) const noexcept { return value & mask_; }
    T msb(T value) const noexcept { return value & msb_mask_; }
};

} // namespace _details

#if DETAILED_STATS

class TournamentPredictorStats final : public interface::Stats {
    friend class TournamentPredictor;

private:
    std::array<common::MomentAccumulator<0>, BranchPredictor::Outcome::_COUNT> stats_by_outcome_;
    // sample value: 1 for incorrect prediction, 0 for correct prediction.
    std::array<common::MomentAccumulator<1>, trace::Instr::BranchKind::_COUNT> stats_by_branch_kind_;

public:
    TournamentPredictorStats(const nlohmann::json &) {}

    nlohmann::json dump_json() const override final {
        using Outcome = BranchPredictor::Outcome;
        using BranchKind = trace::Instr::BranchKind;

        uint64_t branch_count = 0;
        for (const auto & acc : stats_by_outcome_) { branch_count += acc.count(); }

        auto make_outcome = [this, branch_count](Outcome::underlying_t outcome) {
            const auto count = stats_by_outcome_[outcome].count();
            const auto rate = branch_count ? static_cast<double>(count) / static_cast<double>(branch_count) : 0.0;
            return nlohmann::json{
                { "count", count },
                {  "rate",  rate },
            };
        };

        auto make_kind = [this](BranchKind::underlying_t kind) {
            const auto total = stats_by_branch_kind_[kind].count();
            const auto incorrect = stats_by_branch_kind_[kind].raw_moment<1>();
            const auto correct = total - incorrect;
            return nlohmann::json{
                {     "total",     total },
                {   "correct",   correct },
                { "incorrect", incorrect },
            };
        };

        // clang-format off
        return nlohmann::json{
            { "branch_count", branch_count },
            {      "outcome", {
                {         "correct", make_outcome(Outcome::CORRECT)         },
                { "direction_error", make_outcome(Outcome::DIRECTION_ERROR) },
                {    "target_error", make_outcome(Outcome::TARGET_ERROR)    },
            } },
            {         "kind", {
                { "conditional_branch", make_kind(BranchKind::CONDITIONAL_BRANCH) },
                {        "direct_jump", make_kind(BranchKind::DIRECT_JUMP)        },
                {      "indirect_jump", make_kind(BranchKind::INDIRECT_JUMP)      },
                {        "direct_call", make_kind(BranchKind::DIRECT_CALL)        },
                {      "indirect_call", make_kind(BranchKind::INDIRECT_CALL)      },
                {             "return", make_kind(BranchKind::RETURN)             },
            } },
        };
        // clang-format on
    }

    Stats & operator+=(const Stats & rhs) override final {
        const auto & other = dynamic_cast<const TournamentPredictorStats &>(rhs);
        for (size_t i = 0; i < stats_by_outcome_.size(); ++i) { stats_by_outcome_[i] += other.stats_by_outcome_[i]; }
        for (size_t i = 0; i < stats_by_branch_kind_.size(); ++i) { stats_by_branch_kind_[i] += other.stats_by_branch_kind_[i]; }
        return *this;
    }

    void reset() override final {
        std::ranges::for_each(stats_by_outcome_, &common::MomentAccumulator<0>::reset);
        std::ranges::for_each(stats_by_branch_kind_, &common::MomentAccumulator<1>::reset);
    }
};

#endif // DETAILED_STATS

/**
 * @brief gem5-like TournamentPredictor
 *
 * @note Use global history pattern to find the chooser, and then use the result to choose between global predictor and local predictor (not selected by
 * instruction)
 * @note If using global predictor, use the same method as the previous step to find the global predictor, and get the prediction result
 * @note If using local predictor, use the index segment of the instruction PC to find the history table, and then use the local history to find the local
 * predictor and get the prediction result
 * @note BTB, RAS, IBTB are also modeled
 */
class TournamentPredictor final : public BranchPredictor {
public:
    TournamentPredictor(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name)),
          pc_offset_width_(spec_configs.at("pc_offset_width").get<size_t>()),
          global_history_(0),
          global_history_operator_(validate_table_bits_(spec_configs.at("global_history_length").get<size_t>(), "global_history_length", component_name_)),
          global_counters_(1uz << spec_configs.at("global_history_length").get<size_t>()),
          global_counter_operator_(spec_configs.at("global_counter_bits").get<size_t>()),
          local_history_table_(1uz << validate_table_bits_(spec_configs.at("pc_index_width").get<size_t>(), "pc_index_width", component_name_)),
          local_history_index_mask_(local_history_table_.size() - 1),
          local_history_operator_(validate_table_bits_(spec_configs.at("local_history_length").get<size_t>(), "local_history_length", component_name_)),
          local_counters_(1uz << spec_configs.at("local_history_length").get<size_t>()),
          local_counter_operator_(spec_configs.at("local_counter_bits").get<size_t>()),
          chooser_counters_(1uz << spec_configs.at("global_history_length").get<size_t>()),
          chooser_counter_operator_(spec_configs.at("choice_counter_bits").get<size_t>()),
          btb_entries_(spec_configs.at("btb_entries").get<size_t>()),
          btb_index_mask_(btb_entries_.size() - 1),
          ras_(spec_configs.at("ras_entries").get<size_t>()),
          ras_index_mask_(ras_.size() - 1),
          ras_top_(0),
          ras_bottom_(0),
          indirect_sets_(spec_configs.at("indirect_sets").get<size_t>()),
          indirect_set_index_mask_(indirect_sets_.size() - 1)
#if DETAILED_STATS
          ,
          stats_(spec_configs)
#endif
    {
        if (pc_offset_width_ >= 64) { LOG_FATAL(R"(TournamentPredictor "{}" pc_offset_width ({}) must be < 64)", component_name_, pc_offset_width_); }
        if (!std::has_single_bit(btb_entries_.size()) || !std::has_single_bit(ras_.size()) || !std::has_single_bit(indirect_sets_.size())) {
            LOG_FATAL(R"(TournamentPredictor "{}" btb_entries, ras_entries and indirect_sets must be powers of 2)", component_name_);
        }
    }

    Outcome predict(uint64_t pc, trace::Instr::BranchKind kind, uint64_t target_pc, uint64_t fallthrough_pc) override final {
        using BranchKind = trace::Instr::BranchKind;
        Outcome outcome = Outcome::_UNDEFINED;
        switch (kind) {
        case BranchKind::CONDITIONAL_BRANCH:
            outcome = predict_conditional_branch_(pc, target_pc, fallthrough_pc);
            break;
        case BranchKind::DIRECT_JUMP:
            outcome = predict_direct_jump_(pc, target_pc);
            break;
        case BranchKind::INDIRECT_JUMP:
            outcome = predict_indirect_jump_(pc, target_pc);
            break;
        case BranchKind::DIRECT_CALL:
            outcome = predict_direct_call_(pc, target_pc, fallthrough_pc);
            break;
        case BranchKind::INDIRECT_CALL:
            outcome = predict_indirect_call_(pc, target_pc, fallthrough_pc);
            break;
        case BranchKind::RETURN:
            outcome = predict_return_(pc, target_pc);
            break;
        default:
            std::unreachable();
        }

#if DETAILED_STATS

        stats_.stats_by_outcome_[outcome].add_sample();
        stats_.stats_by_branch_kind_[kind].add_sample(outcome != Outcome::CORRECT ? 1 : 0);

#endif

        return outcome;
    }

    void connect(const std::string & subcomponent_type, Module *) override final {
        LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
    }
    void disconnect() override final {}

    inline virtual const std::string & class_name() const override final { return class_name_; }
    inline virtual const std::string & spec_name() const override final { return spec_name_; }
    inline virtual const std::string & component_name() const override final { return component_name_; }

#if DETAILED_STATS

    virtual const interface::Stats & stats() const override final { return stats_; }
    virtual void reset_stats() override final { return stats_.reset(); }

#endif // DETAILED_STATS

private:
    static size_t validate_table_bits_(size_t bits, const char * field, const std::string & component_name) {
        if (bits == 0 || bits >= 32) { LOG_FATAL(R"(TournamentPredictor "{}" {} ({}) must be in 1..31)", component_name, field, bits); }
        return bits;
    }

    Outcome predict_conditional_branch_(uint64_t pc, uint64_t target_pc, uint64_t fallthrough_pc) noexcept {
        const auto global_idx = global_history_;
        const auto local_hist_idx = (pc >> pc_offset_width_) & local_history_index_mask_;
        const auto local_pred_idx = local_history_table_[local_hist_idx];

        const bool local_pred = local_counter_operator_.msb(local_counters_[local_pred_idx]);
        const bool global_pred = global_counter_operator_.msb(global_counters_[global_idx]);
        const bool use_global = chooser_counter_operator_.msb(chooser_counters_[global_idx]);
        const bool pred_taken = use_global ? global_pred : local_pred;
        const bool taken = (target_pc != fallthrough_pc);

        Outcome outcome = Outcome::CORRECT;
        if (pred_taken) {
            const auto pred_target = lookup_btb_(pc);
            if (taken) {
                if (pred_target != target_pc) { outcome = Outcome::TARGET_ERROR; }
            }
            else {
                if (pred_target != 0) { outcome = Outcome::DIRECTION_ERROR; }
            }
        }
        else if (taken) { outcome = Outcome::DIRECTION_ERROR; }

        if (local_pred != global_pred) {
            if (local_pred == taken) { chooser_counter_operator_.decrease(chooser_counters_[global_idx]); }
            else { chooser_counter_operator_.increase(chooser_counters_[global_idx]); }
        }
        if (taken) {
            local_counter_operator_.increase(local_counters_[local_pred_idx]);
            global_counter_operator_.increase(global_counters_[global_idx]);
            update_btb_(pc, target_pc);
        }
        else {
            local_counter_operator_.decrease(local_counters_[local_pred_idx]);
            global_counter_operator_.decrease(global_counters_[global_idx]);
        }
        local_history_operator_.shift_in(local_history_table_[local_hist_idx], taken);
        global_history_operator_.shift_in(global_history_, taken);

        return outcome;
    }

    Outcome predict_direct_jump_(uint64_t pc, uint64_t target_pc) noexcept {
        const auto pred_target = lookup_btb_(pc);
        const auto outcome = (pred_target != 0 && pred_target == target_pc) ? Outcome::CORRECT : Outcome::TARGET_ERROR;

        update_global_unconditional_();
        update_btb_(pc, target_pc);

        return outcome;
    }

    Outcome predict_indirect_jump_(uint64_t pc, uint64_t target_pc) noexcept { return predict_indirect_(pc, target_pc); }

    Outcome predict_direct_call_(uint64_t pc, uint64_t target_pc, uint64_t fallthrough_pc) noexcept {
        const auto pred_target = lookup_btb_(pc);
        const auto outcome = (pred_target != 0 && pred_target == target_pc) ? Outcome::CORRECT : Outcome::TARGET_ERROR;

        push_ras_(fallthrough_pc);
        update_global_unconditional_();
        update_btb_(pc, target_pc);

        return outcome;
    }

    Outcome predict_indirect_call_(uint64_t pc, uint64_t target_pc, uint64_t fallthrough_pc) noexcept {
        push_ras_(fallthrough_pc);
        return predict_indirect_(pc, target_pc);
    }

    Outcome predict_return_(uint64_t pc, uint64_t target_pc) noexcept {
        uint64_t pred_target = 0;
        if (ras_top_ != ras_bottom_) {
            --ras_top_;
            pred_target = ras_[ras_top_ & ras_index_mask_];
        }
        if (pred_target == 0) { pred_target = lookup_btb_(pc); }
        const auto outcome = (pred_target != 0 && pred_target == target_pc) ? Outcome::CORRECT : Outcome::TARGET_ERROR;

        update_global_unconditional_();

        return outcome;
    }

    Outcome predict_indirect_(uint64_t pc, uint64_t target_pc) noexcept {
        auto hash = (pc >> pc_offset_width_) ^ global_history_;
        for (size_t i = 0; i < indirect_history_.size(); ++i) { hash ^= indirect_history_[i] >> (pc_offset_width_ + 2 * i); }
        auto & set = indirect_sets_[hash & indirect_set_index_mask_];
        const auto tag = static_cast<uint16_t>(pc & 0xffff);

        size_t hit_way = set.targets.size();
        size_t empty_way = set.targets.size();
        for (size_t way = 0; way < set.targets.size(); ++way) {
            if (set.targets[way] == 0) {
                if (empty_way == set.targets.size()) { empty_way = way; }
            }
            else if (set.tags[way] == tag) {
                hit_way = way;
                break;
            }
        }

        const bool correct = (hit_way != set.targets.size() && set.targets[hit_way] == target_pc);
        if (!correct) {
            if (hit_way != set.targets.size()) { set.targets[hit_way] = target_pc; }
            else if (empty_way != set.targets.size()) {
                set.tags[empty_way] = tag;
                set.targets[empty_way] = target_pc;
            }
            else {
                set.tags[set.victim] = tag;
                set.targets[set.victim] = target_pc;
                set.victim = static_cast<uint8_t>((set.victim + 1) % set.targets.size());
            }
        }

        std::shift_right(indirect_history_.begin(), indirect_history_.end(), 1);
        indirect_history_.front() = target_pc;
        update_global_unconditional_();

        return correct ? Outcome::CORRECT : Outcome::TARGET_ERROR;
    }

    void update_global_unconditional_() noexcept {
        global_counter_operator_.increase(global_counters_[global_history_]);
        global_history_operator_.shift_in(global_history_, true);
    }

    uint64_t lookup_btb_(uint64_t pc) const noexcept {
        const auto & entry = btb_entries_[(pc >> pc_offset_width_) & btb_index_mask_];
        return entry.pc == pc ? entry.target : 0;
    }

    void update_btb_(uint64_t pc, uint64_t target) noexcept { btb_entries_[(pc >> pc_offset_width_) & btb_index_mask_] = { .pc = pc, .target = target }; }

    void push_ras_(uint64_t addr) noexcept {
        ras_[ras_top_ & ras_index_mask_] = addr;
        ++ras_top_;
        if (ras_top_ - ras_bottom_ > ras_index_mask_ + 1) { ++ras_bottom_; }
    }

private:
    inline static const std::string class_name_ = "TournamentPredictor";

    const std::string spec_name_;
    const std::string component_name_;

    // meta data
    const size_t pc_offset_width_;

    // tournament: global
    uint32_t global_history_;
    const _details::NbitOperator<uint32_t> global_history_operator_;
    std::vector<uint8_t> global_counters_;
    const _details::NbitOperator<uint8_t> global_counter_operator_;

    // tournament: local
    std::vector<uint32_t> local_history_table_;
    const size_t local_history_index_mask_;
    const _details::NbitOperator<uint32_t> local_history_operator_;
    std::vector<uint8_t> local_counters_;
    const _details::NbitOperator<uint8_t> local_counter_operator_;

    // tournament: chooser
    std::vector<uint8_t> chooser_counters_;
    const _details::NbitOperator<uint8_t> chooser_counter_operator_;

    // branch target buffer
    // invalid if target is 0
    struct BtbEntry {
        uint64_t pc = 0;
        uint64_t target = 0;
    };
    std::vector<BtbEntry> btb_entries_;
    const size_t btb_index_mask_;

    // return address stack
    std::vector<uint64_t> ras_;
    const size_t ras_index_mask_;
    size_t ras_top_, ras_bottom_;

    // indirect branch target buffer
    // invalid if target is 0
    struct IndirectSet {
        std::array<uint64_t, 2> targets{};
        std::array<uint16_t, 2> tags{};
        uint8_t victim = 0;
    };
    std::vector<IndirectSet> indirect_sets_;
    const size_t indirect_set_index_mask_;
    std::array<uint64_t, 3> indirect_history_{};

#if DETAILED_STATS

    TournamentPredictorStats stats_;

#endif // DETAILED_STATS
};

} // namespace modules

#endif // MODULES_BRANCH_PREDICTOR_TOURNAMENT_PREDICTOR_HPP
