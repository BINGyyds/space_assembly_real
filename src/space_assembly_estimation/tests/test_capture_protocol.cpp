#include <space_assembly_estimation/capture_protocol.h>
#include <iostream>
#include <stdexcept>

using space_assembly_estimation::FinalContactGate;
using space_assembly_estimation::preCapturePose;

static void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

int main() {
  // Strongly tilted frames expose the error of setting the same local z in
  // differently corrected target frames, or using attachment instead of male.
  Eigen::Matrix4d prior = Eigen::Matrix4d::Identity();
  prior.topLeftCorner<3, 3>() = Eigen::AngleAxisd(.4, Eigen::Vector3d(1., 2., 3.).normalized()).toRotationMatrix();
  prior.topRightCorner<3, 1>() << .5, -.2, .3;
  Eigen::Matrix4d offset = Eigen::Matrix4d::Identity();
  offset.topLeftCorner<3, 3>() = Eigen::AngleAxisd(.05, Eigen::Vector3d::UnitX()).toRotationMatrix();
  offset.topRightCorner<3, 1>() << .007, -.006, .002;
  Eigen::Matrix4d corrected = prior * offset;
  for (const Eigen::Matrix4d& adopted : {prior, corrected}) {
    const auto pre = preCapturePose(prior, adopted, .1);
    const auto goal = preCapturePose(prior, adopted, -.003);
    const Eigen::Matrix4d local = prior.inverse() * pre;
    require(std::abs(local(2, 3) - .1) < 1e-12, "common approach plane");
    require((pre.topLeftCorner<3, 3>() - adopted.topLeftCorner<3, 3>()).norm() < 1e-12, "adopted attitude");
    const Eigen::Vector3d travel = prior.topLeftCorner<3, 3>().transpose() *
        (goal.topRightCorner<3, 1>() - pre.topRightCorner<3, 1>());
    require((travel - Eigen::Vector3d(0., 0., -.103)).norm() < 1e-12, "pure common-axis descent");
  }
  require((preCapturePose(prior, prior, .1) - preCapturePose(prior, corrected, .1)).norm() > .001,
          "PCF correction must be applied before contact");
  // Changing the base frame must not change the relative return geometry.
  require((preCapturePose(offset * prior, offset * corrected, .1) -
           offset * preCapturePose(prior, corrected, .1)).norm() < 1e-12, "frame equivariance");

  const auto common = space_assembly_estimation::commonPreCapturePose(prior, .03);
  require((common.topLeftCorner<3,3>() - prior.topLeftCorner<3,3>()).norm() < 1e-12,
          "common prior attitude independent of PCF");
  require(((prior.inverse() * common).topRightCorner<3,1>() - Eigen::Vector3d(0,0,.03)).norm() < 1e-12,
          "common prior position 30mm");
  for (double execute_duration : {13., 18.}) {
    for (double contact_time : {0.3, 3., 5.}) {
      const double active = space_assembly_estimation::remainingCaptureBudget(contact_time, execute_duration);
      require(std::abs(contact_time + active - execute_duration) < 1e-12, "early contact never shifts hold");
    }
    require(space_assembly_estimation::remainingCaptureBudget(execute_duration + 1., execute_duration) == 0.,
            "expired window");
  }
  for (int role = 0; role < 4; ++role) {
    FinalContactGate gate;
    gate.begin(10., .8, .05);
    require(!gate.observe(10.01, 9.99, 9.99, 1, 2.), "exploration contact rejected");
    require(!gate.observe(10.2, 10.01, 10.01, 2, 2.), "stale force rejected");
    require(!gate.observe(10.21, 10.21, 10.21, 3, .9), "first crossing");
    require(!gate.observe(10.28, 10.21, 10.21, 3, .9), "duplicates cannot debounce");
    require(!gate.observe(10.29, 10.29, 10.29, 4, .2), "force drop resets debounce");
    require(!gate.observe(10.30, 10.30, 10.30, 5, .9), "new candidate");
    require(!gate.observe(10.45, 10.45, 10.45, 6, .9), "packet gap resets debounce");
    require(!gate.observe(10.48, 10.48, 10.48, 7, .9), "debounce incomplete");
    require(gate.observe(10.51, 10.51, 10.51, 8, .9), "fresh sustained contact starts capture");
    require(gate.observe(15., 15., 15., 9, 0.), "loss must not reset capture");
    gate.begin(20., .8, .05);
    require(!gate.observe(20.01, 20.01, 20.01, 10, .9), "new descent resets gate");
    require(!gate.observe(20.02, 20.03, 20.03, 11, .9), "future packet rejected");
  }
  std::cout << "final-contact gate and pre-capture geometry passed\n";
}
