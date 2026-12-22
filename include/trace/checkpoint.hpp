#ifndef TRACE_CHECKPOINT_HPP
#define TRACE_CHECKPOINT_HPP

#include <cstdint>

namespace trace {

/**
 * @brief Record a checkpoint every 1000 instructions.
 *
 * |   0   |   1   |   2   |   3   |   4   |   5   |   6   |   7   | (byte)
 * |                        instruction idx                        |
 * |                        instruction idx                        |
 * |                       memory access idx                       |
 * |                       memory access idx                       |
 * |                       branch target idx                       |
 * |                       branch target idx                       |
 */
struct PeriodicCheckpoint {
    struct {
        uint64_t instr;
        uint64_t mem_acc;
        uint64_t br_target;
    } idx;
};
static_assert(sizeof(PeriodicCheckpoint) == 24);

/**
 * @brief Record a checkpoint every 1000 instructions.
 *
 * |   0   |   1   |   2   |   3   |   4   |   5   |   6   |   7   | (byte)
 * |                        instruction idx                        |
 * |                        instruction idx                        |
 * |                       memory access idx                       |
 * |                       memory access idx                       |
 * |                       branch target idx                       |
 * |                       branch target idx                       |
 * | valid |  __R  |   core idx    |        checkpoint idx         |
 */
struct DependencyCheckpoint {
    struct {
        uint64_t instr;
        uint64_t mem_acc;
        uint64_t br_target;
    } idx;
    struct {
        bool valid;
        uint8_t __reserved = 0;
        uint16_t core_idx;
        uint32_t checkpoint_idx;
    } from;
};
static_assert(sizeof(DependencyCheckpoint) == 32);

} // namespace trace

#endif // TRACE_CHECKPOINT_HPP
