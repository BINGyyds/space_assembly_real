// Six-DOF target application and unclipped right-frame corrections; no robot connection.
#include <space_assembly_estimation/registration.h>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <iostream>
#include <stdexcept>
namespace est=space_assembly_estimation;
namespace lie=space_assembly_common::lie_group;
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
int main(){
  est::CorrectionOptions options;
  Eigen::Matrix4d prior=Eigen::Matrix4d::Identity();
  prior.topLeftCorner<3,3>()=Eigen::AngleAxisd(.6,Eigen::Vector3d(1,2,3).normalized()).toRotationMatrix();
  prior.topRightCorner<3,1>()<<.5,-.1,.2;
  for(double z:{-.003,.003}){
    lie::Vector6d delta;delta<<.002,-.001,z,.012,-.008,.01;
    est::RegistrationResult reg;reg.transform_base_female=prior*lie::expTransform(delta);
    const auto out=est::applyRegistrationCorrection(prior,reg,options);
    require((out.corrected_transform_base_female.array()==reg.transform_base_female.array()).all(),"raw shared target changed by execution");
    require((out.applied_delta-delta).norm()<1e-12,"right coordinate correction mismatch");
    Eigen::Matrix4d base=lie::expTransform(delta*2.);
    reg.transform_base_female=base*reg.transform_base_female;
    const auto moved=est::applyRegistrationCorrection(base*prior,reg,options);
    require((moved.corrected_transform_base_female-base*out.corrected_transform_base_female).norm()<1e-12,"base-frame equivariance failed");
  }
  lie::Vector6d large;large<<.02,-.01,.03,.08,-.05,.01;
  est::RegistrationResult reg;reg.transform_base_female=prior*lie::expTransform(large);
  const auto out=est::applyRegistrationCorrection(prior,reg,options);
  require((out.applied_delta-large).norm()<1e-12,"large correction was truncated");
  require((out.corrected_transform_base_female-reg.transform_base_female).norm()<1e-12,"full target was not applied");
  options.alpha=.5;
  const auto blended=est::applyRegistrationCorrection(prior,reg,options);
  require((blended.applied_delta-.5*large).norm()<1e-12,"correction alpha mismatch");
  std::cout<<"six-DOF full correction and frame equivariance passed\n";
}
