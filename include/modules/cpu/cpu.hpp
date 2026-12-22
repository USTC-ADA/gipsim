#ifndef MODULES_CPU_CPU_HPP
#define MODULES_CPU_CPU_HPP

#include "interface/module.hpp"
#include "interface/simulation_result.hpp"
#include "interface/trace.hpp"

namespace modules {

template <interface::trace_like Trace> class Cpu : public interface::Module {
public:
    virtual interface::SimulationResult simulate(Trace &) = 0;
};

} // namespace modules

#endif // MODULES_CPU_CPU_HPP
