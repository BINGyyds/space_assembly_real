#pragma once

#include <memory>
#include <string>

#include "space_assembly_control/controller_profile.h"
#include "space_assembly_control/impedance_algorithm.h"

namespace space_assembly_control {

std::unique_ptr<ImpedanceAlgorithm>
makeImpedanceAlgorithm(const AlgorithmProfile &profile, std::string *detail);

} // namespace space_assembly_control
