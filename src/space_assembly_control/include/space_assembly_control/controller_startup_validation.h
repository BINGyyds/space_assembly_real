#pragma once

#include <string>

namespace space_assembly_control {

bool validateAbsoluteControllerNamespace(const std::string &value,
                                         std::string *detail);

} // namespace space_assembly_control
