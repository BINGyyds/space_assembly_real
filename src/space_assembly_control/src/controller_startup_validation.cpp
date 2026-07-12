#include "space_assembly_control/controller_startup_validation.h"

#include <ros/names.h>

namespace space_assembly_control {
namespace {

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

} // namespace

bool validateAbsoluteControllerNamespace(const std::string &value,
                                         std::string *detail) {
  if (value.size() <= 1 || value.front() != '/' || value.back() == '/') {
    return fail(detail,
                "namespace must be absolute, non-root, and have no trailing "
                "slash");
  }

  std::string ros_error;
  if (!ros::names::validate(value, ros_error)) {
    return fail(detail, "invalid ROS graph name: " + ros_error);
  }

  std::size_t segment_begin = 1;
  while (segment_begin < value.size()) {
    const unsigned char first_character =
        static_cast<unsigned char>(value[segment_begin]);
    const bool is_ascii_letter =
        (first_character >= 'A' && first_character <= 'Z') ||
        (first_character >= 'a' && first_character <= 'z');
    if (!is_ascii_letter) {
      return fail(detail,
                  "every namespace segment must start with an ASCII letter");
    }
    const std::size_t separator = value.find('/', segment_begin);
    if (separator == std::string::npos) {
      break;
    }
    segment_begin = separator + 1;
  }

  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

} // namespace space_assembly_control
