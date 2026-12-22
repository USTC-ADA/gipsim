#ifndef TRACE_INSTR_HPP
#define TRACE_INSTR_HPP

#include "common/enum.hpp"
#include "trace/common.hpp"
#include <cstdint>

namespace trace {

/**
 * @brief Record of one executed instruction.
 *
 * |   0   |   1   |   2   |   3   |   4   |   5   |   6   |   7   | (byte)
 * |                       physical address                        |
 * |        decoded ir idx         | size  |br kind|  __reserved   |
 */
struct Instr {
    struct BranchKind : common::EnumBase<uint8_t> {
        INIT_ENUM;

        ADD_ENUM_VALUE(_NONE, -1);
        ADD_ENUM_VALUE(CONDITIONAL_BRANCH, 0);
        ADD_ENUM_VALUE(DIRECT_JUMP, 1);
        ADD_ENUM_VALUE(INDIRECT_JUMP, 2);
        ADD_ENUM_VALUE(DIRECT_CALL, 3);
        ADD_ENUM_VALUE(INDIRECT_CALL, 4);
        ADD_ENUM_VALUE(RETURN, 5);
        ADD_ENUM_VALUE(_COUNT, 6);
    };

    uint64_t p_addr;
    int32_t uops_idx;
    uint8_t size;
    BranchKind branch_kind;
    uint16_t __reserved = 0;
};
static_assert(sizeof(Instr) == 16);

/**
 * @brief Record when instruction fetch from a new virtual page.
 *
 * |   0   |   1   |   2   |   3   |   4   |   5   |   6   |   7   | (byte)
 * |                        instruction idx                        |
 * |                       virtual page info                       |
 * (shift: 6 bits, G: 1 bit, __R: 5 bits)
 */
struct InstrVPageUpdate {
    uint64_t instr_idx;
    PageInfo v_page_info;
};
static_assert(sizeof(InstrVPageUpdate) == 16);

/**
 * @brief Record when instruction page walk path updates.
 *
 * |   0   |   1   |   2   |   3   |   4   |   5   |   6   |   7   | (byte)
 * |                        instruction idx                        |
 * |      page walk path idx       |          __reserved           |
 */
struct InstrPTWUpdate {
    uint64_t instr_idx;
    uint32_t ptw_path_idx;
    uint32_t __reserved = 0;
};
static_assert(sizeof(InstrPTWUpdate) == 16);

/**
 * @brief An access may span across two pages. This stream save the information of the second page.
 *
 * |   0   |   1   |   2   |   3   |   4   |   5   |   6   |   7   | (byte)
 * |                        instruction idx                        |
 * |                      physical page info                       |
 * |      page walk path idx       |          __reserved           |
 */
struct InstrCrossExtraPTW {
    uint64_t instr_idx;
    PageInfo p_page_info;
    uint32_t ptw_path_idx;
    uint32_t __reserved = 0;
};
static_assert(sizeof(InstrCrossExtraPTW) == 24);

} // namespace trace

#endif // TRACE_INSTR_HPP
