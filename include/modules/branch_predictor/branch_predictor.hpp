#ifndef MODULES_BRANCH_PREDICTOR_BRANCH_PREDICTOR_HPP
#define MODULES_BRANCH_PREDICTOR_BRANCH_PREDICTOR_HPP

#include "common/enum.hpp"
#include "interface/module.hpp"
#include "trace/instr.hpp"
#include <cstdint>

namespace modules {

class BranchPredictor : public interface::Module {
public:
    struct Outcome : common::EnumBase<uint8_t> {
        INIT_ENUM;

        ADD_ENUM_VALUE(_UNDEFINED, -1);
        ADD_ENUM_VALUE(CORRECT, 0);
        ADD_ENUM_VALUE(DIRECTION_ERROR, 1);
        ADD_ENUM_VALUE(TARGET_ERROR, 2);
        ADD_ENUM_VALUE(_COUNT, 3);
    };

    /**
     * @brief Predict branch outcome and target, then update internal predictor state.
     *
     * @param pc             PC of the branch instruction
     * @param kind           Type of the branch instruction
     * @param target_pc      Actual next PC executed after the branch (equals fallthrough_pc when a conditional branch is not taken)
     * @param fallthrough_pc Sequential next-instruction PC (pc + instr_size)
     */
    inline virtual Outcome predict(uint64_t pc, trace::Instr::BranchKind kind, uint64_t target_pc, uint64_t fallthrough_pc) = 0;
};

} // namespace modules

#endif // MODULES_BRANCH_PREDICTOR_BRANCH_PREDICTOR_HPP
