#include <space_assembly_estimation/precomputed_capture.h>
#include <iostream>
#include <functional>

int main(int argc, char** argv) {
  try {
    if (argc!=2) throw std::runtime_error("provide packaged inputs.json");
    boost::property_tree::ptree root;
    boost::property_tree::read_json(argv[1],root);
    capture_research::V5 mobility;
    int j=0;
    for (const auto& key : {"force_velocity_gain", "moment_velocity_gain"})
      for (const auto& v : root.get_child(std::string("configuration.experiment.online_contact_manifold.wrench_guided.")+key))
        mobility[j++]=v.second.get_value<double>();
    if(j!=5) throw std::runtime_error("wrong mobility");
    Eigen::Matrix4d goal=Eigen::Matrix4d::Identity();
    goal(2,3)=root.get<double>("configuration.experiment.online_contact_manifold.common.insertion_z");
    int count=0;
    auto rejects=[](const std::function<void()>& fn) {
      try { fn(); } catch (const std::exception&) { return; }
      throw std::runtime_error("invalid fixed capture unexpectedly accepted");
    };
    for (const auto& row : root.get_child("records")) {
      const auto& block=row.second;
      const auto prior=capture_research::readCaptureMatrix<4,4>(block.get_child("prior_row_major"));
      const auto bias=block.get<std::string>("bias_id");
      const auto frame=block.get<std::string>("base_frame");
      for (const std::string method : {"pcf_rac", "cmr_rac"}) {
        const auto result=capture_research::loadPrecomputedCapture(argv[1],row.first,method,bias,frame,prior,goal,mobility);
        const auto expected=capture_research::readCaptureMatrix<4,4>(block.get_child("methods."+method+".target_row_major"));
        if ((result.anchor.applied_target-expected).cwiseAbs().maxCoeff()!=0. || !result.binding.stiffness.allFinite())
          throw std::runtime_error("target changed or invalid RAC binding");
        ++count;
      }
      Eigen::Matrix4d changed=prior;changed(0,3)+=.001;
      rejects([&]{capture_research::loadPrecomputedCapture(argv[1],row.first,"pcf_rac",bias,frame,changed,goal,mobility);});
      rejects([&]{capture_research::loadPrecomputedCapture(argv[1],row.first,"pcf_rac",bias,"other",prior,goal,mobility);});
      rejects([&]{capture_research::loadPrecomputedCapture(argv[1],row.first,"rac_only",bias,frame,prior,goal,mobility);});
    }
    capture_research::M6 bad=-capture_research::M6::Identity();
    rejects([&]{capture_research::bindCaptureAnchor(bad,goal,mobility);});
    bad.setIdentity();bad(0,1)=1.;
    rejects([&]{capture_research::bindCaptureAnchor(bad,goal,mobility);});
    bad.setZero();
    rejects([&]{capture_research::bindCaptureAnchor(bad,goal,mobility);});
    if(count!=78) throw std::runtime_error("expected 78 frozen targets");
    std::cout << "Verified all 78 exact targets and RAC bindings; rejected frame/prior/role and invalid information.\n";
  } catch (const std::exception& e) { std::cerr<<e.what()<<'\n';return 1; }
}
