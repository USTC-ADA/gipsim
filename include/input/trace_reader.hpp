#ifndef INPUT_TRACE_READER_HPP
#define INPUT_TRACE_READER_HPP

#include "common/file.hpp"
#include "common/pointer.hpp"
#include "trace/branch.hpp"
#include "trace/checkpoint.hpp"
#include "trace/instr.hpp"
#include "trace/ir.hpp"
#include "trace/memory_access.hpp"
#include "trace/mmu.hpp"
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <latch>
#include <ranges>
#include <span>
#include <string_view>
#include <sys/mman.h>
#include <thread>
#include <vector>

namespace input {

struct TraceReader {
    struct alignas(256) PerCoreTrace {
        common::FileReader<const trace::Instr> instr;
        common::FileReader<const trace::InstrVPageUpdate> instr_vpage_update;
        common::FileReader<const trace::InstrPTWUpdate> instr_ptw_update;
        common::FileReader<const trace::InstrCrossExtraPTW> instr_cross_extra_ptw;

        common::FileReader<const trace::AccessInfo> access_info;
        common::FileReader<const trace::PTW> ptw;
        common::FileReader<const trace::CrossExtraPTW> cross_extra_ptw;

        common::FileReader<const trace::PTWPath> ptw_path;
        common::FileReader<const trace::MMUEvent> mmu_event;

        common::FileReader<const trace::BrTarget> br_target;

        common::FileReader<const trace::PeriodicCheckpoint> periodic_checkpoint;
        common::FileReader<const trace::DependencyCheckpoint> dependency_checkpoint;
    };

private:
    const common::FileReader<std::byte> ir_raw_;

public:
    const std::span<const trace::MicroOp * const> ir_span;
    const std::vector<PerCoreTrace> per_core_trace;

    TraceReader(std::string_view trace_dir)
        : ir_raw_(std::format("{}/ir", trace_dir)),
          ir_span([this]() {
              auto count = *common::offset_as<uint64_t>(ir_raw_.begin());

              union Relocator {
                  uint64_t offset;
                  const trace::MicroOp * ptr;
              };
              auto buffer = common::offset_as<Relocator>(ir_raw_.begin(), sizeof(uint64_t));
              for (auto & relocator : std::span(buffer, count)) {
                  relocator.ptr = common::offset_as<const trace::MicroOp>(ir_raw_.begin(), relocator.offset + (count + 1) * sizeof(uint64_t));
              }

              return std::span{ common::offset_as<const trace::MicroOp * const>(ir_raw_.begin(), sizeof(uint64_t)), count };
          }()),
          per_core_trace([trace_dir]() {
              size_t num_cores = std::ranges::count_if(std::filesystem::directory_iterator(trace_dir), [](const auto & it) { return it.is_directory(); });

              return std::views::iota(0uz, num_cores) | std::views::transform([trace_dir](size_t core_idx) {
                         return PerCoreTrace{
                             .instr{ std::format("{}/{}/instr", trace_dir, core_idx), true },
                             .instr_vpage_update{ std::format("{}/{}/instr_vpage_update", trace_dir, core_idx), true },
                             .instr_ptw_update{ std::format("{}/{}/instr_ptw_update", trace_dir, core_idx), true },
                             .instr_cross_extra_ptw{ std::format("{}/{}/instr_cross_extra_ptw", trace_dir, core_idx), true },
                             .access_info{ std::format("{}/{}/access_info", trace_dir, core_idx), true },
                             .ptw{ std::format("{}/{}/ptw", trace_dir, core_idx), true },
                             .cross_extra_ptw{ std::format("{}/{}/cross_extra_ptw", trace_dir, core_idx), true },
                             .ptw_path{ std::format("{}/{}/ptw_path", trace_dir, core_idx) },
                             .mmu_event{ std::format("{}/{}/mmu_event", trace_dir, core_idx), true },
                             .br_target{ std::format("{}/{}/br_target", trace_dir, core_idx), true },
                             .periodic_checkpoint{ std::format("{}/{}/periodic_checkpoint", trace_dir, core_idx), true },
                             .dependency_checkpoint{ std::format("{}/{}/dependency_checkpoint", trace_dir, core_idx), true },
                         };
                     })
                     | std::ranges::to<std::vector>();
          }()) {}

    /**
     * @brief cleanup mapped file pages (slow) in parallel with madvise so that
     * munmap (sequential) only needs to free empty page tables and VMAs (fast).
     * DON'T USE THIS OBJECT AFTER CALLING THIS METHOD!
     *
     */
    void parallel_cleanup_pages(uint32_t num_threads) {
        struct MemoryRange {
            const void * begin;
            size_t size;
        };

        // cut up trace mapped file pages into chunks of 256 MiB
        auto cut_up = []<typename T>(const common::FileReader<T> & file) {
            constexpr static size_t chunk_size = 256 * 1'024 * 1'024;
            auto begin = file.begin();
            auto size = file.size() * sizeof(T);

            return std::views::iota(0uz, (size + chunk_size - 1) / chunk_size) | std::views::transform([begin, size](size_t idx) {
                       return MemoryRange{ .begin = common::offset_as<void>(begin, idx * chunk_size), .size = std::min(chunk_size, size - idx * chunk_size) };
                   })
                   | std::ranges::to<std::vector>();
        };
        auto chunks = per_core_trace | std::views::transform([cut_up](const PerCoreTrace & trace) {
                          return std::vector{
                              cut_up(trace.instr),
                              cut_up(trace.instr_vpage_update),
                              cut_up(trace.instr_ptw_update),
                              cut_up(trace.instr_cross_extra_ptw),
                              cut_up(trace.access_info),
                              cut_up(trace.ptw),
                              cut_up(trace.cross_extra_ptw),
                              cut_up(trace.ptw_path),
                              cut_up(trace.mmu_event),
                              cut_up(trace.br_target),
                              cut_up(trace.periodic_checkpoint),
                              cut_up(trace.dependency_checkpoint),
                          };
                      })
                      | std::views::join | std::views::join | std::ranges::to<std::vector>();
        chunks.append_range(cut_up(ir_raw_));

        // spawn workers to discard pages in parallel
        // DON'T SPAWN TOO MANY THREADS
        num_threads = std::min(num_threads, uint32_t(32));
        if (num_threads < 2) return;
        // thread creating also modifies memory spaces, so wait until all thread created
        auto start = std::latch(1);
        auto next_chunk = std::atomic_size_t(0);
        auto threads = std::vector<std::jthread>();
        try {
            threads.reserve(num_threads);
            for (size_t i = 0; i < num_threads; i++) {
                threads.emplace_back([&start, &next_chunk, &chunks]() {
                    start.wait();
                    for (size_t idx = next_chunk.fetch_add(1, std::memory_order_relaxed); idx < chunks.size();
                         idx = next_chunk.fetch_add(1, std::memory_order_relaxed)) {
                        const auto & chunk = chunks[idx];
                        madvise(const_cast<void *>(chunk.begin), chunk.size, MADV_DONTNEED);
                    }
                });
            }
        }
        catch (...) {
        }
        // launch all threads and automatically wait for joining when jthread destructs
        start.count_down();
    }
};

} // namespace input

#endif // INPUT_TRACE_READER_HPP
