// Native numerical tests; no ROS nodes, services, devices or robot motion.
#include <space_assembly_estimation/research_anchored_step.h>
#include <space_assembly_estimation/wrench_reference.h>
#include <Eigen/LU>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>

using namespace capture_research;
namespace est = space_assembly_estimation;
namespace lie = space_assembly_common::lie_group;
void require(bool ok, const char* msg) { if (!ok) throw std::runtime_error(msg); }
Config config() {
  Config c;
  c.mobility << .04,.04,5.,5.,5.;
  c.max_body_speed << .001,.001,.00872664625997165,.00872664625997165,.00872664625997165;
  c.correction_box << .01,.01,.03490658503988659,.03490658503988659,.03490658503988659;
  M5 factor=M5::Identity();factor(0,3)=.13;factor(1,2)=-.17;
  c.stiffness=factor.transpose()*factor;c.shape_time_s=1.;return c;
}

void zero_input_and_free_response() {
  auto c=config();AnchoredStep step(c);
  M5 D=c.mobility.cwiseInverse().asDiagonal();D+=c.shape_time_s*c.stiffness;
  V5 q;q<<.001,-.002,.002,-.003,.001;
  V6 w;w<<1e-5,-2e-5,0.,1e-7,2e-7,-1e-7;
  auto r=step.step(Eigen::Matrix3d::Identity(),q,w,.01);
  V5 Q;Q.head<2>()=w.head<2>();Q.tail<3>()=right_jacobian(q.tail<3>()).transpose()*w.tail<3>();
  require((r.coordinate_velocity-D.partialPivLu().solve(Q)).norm()<1e-12,"free damping law mismatch");
  for(int i=0;i<1000;++i){auto z=step.step(exp_so3(Eigen::Vector3d(.2,-.1,.3)),q,V6::Zero(),.01);require((z.q_new-q).norm()==0. && z.body_override.norm()==0.,"zero input pulled correction back");q=z.q_new;}
  auto held=step.step(Eigen::Matrix3d::Identity(),q,w,0.);
  require((held.q_new-q).norm()==0. && held.dissipation_j==0.,"hold changed correction");
  require(held.storage_before_j==0. && held.storage_after_j==0.,"unexpected spring storage");
  require(step.anchorCenter().norm()==0.,"unexpected internal anchor state");
  for(double bad:{0.,-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
    auto invalid=c;invalid.shape_time_s=bad;bool caught=false;
    try{AnchoredStep test(invalid);}catch(const std::invalid_argument&){caught=true;}
    require(caught,"invalid shape scale accepted");
  }
  auto invalid=c;invalid.stiffness(0,0)=-1e4;bool caught=false;
  try{AnchoredStep test(invalid);}catch(const std::invalid_argument&){caught=true;}
  require(caught,"indefinite metric accepted");
}
void constrained_dissipation() {
  auto c=config();AnchoredStep step(c);M5 D=c.mobility.cwiseInverse().asDiagonal();D+=c.shape_time_s*c.stiffness;
  std::mt19937 gen(20260916);std::uniform_real_distribution<double> unit(-1.,1.);int shrunk=0;
  for(int i=0;i<1000;++i){
    V5 q;V6 w;for(int j=0;j<5;++j)q[j]=unit(gen)*c.correction_box[j];for(int j=0;j<6;++j)w[j]=unit(gen)*(j<3?2.:.2);
    if(i%7==0)q[i%5]=c.correction_box[i%5];
    double h=.002+.5*std::abs(unit(gen));auto R=exp_so3(Eigen::Vector3d(.3,-.4,.2));auto r=step.step(R,q,w,h);
    const V5 dq=r.q_new-q;const double dissip=dq.dot(D*dq)/h;
    const double margin=r.generalized_effort.dot(dq)-dissip;
    require(r.solver_success && r.box_violation<1e-10 && r.body_speed_violation<1e-10,"constrained damping failed");
    require(std::abs(margin-r.certificate_margin_j)<1e-12 && margin>=-1e-12,"viscous certificate invalid");
    require(std::abs(dissip-r.dissipation_j)<1e-12,"dissipation diagnostic invalid");
    auto zero=step.step(R,q,V6::Zero(),h);require((zero.q_new-q).norm()==0. && zero.body_override.norm()==0.,"boundary zero-input hold failed");
    shrunk+=r.finite_step_fraction<1.;
  }
  require(shrunk>0,"finite SO3 scaling was not tested");
}
void deadline_roundoff_at_correction_bound() {
  auto c=config();AnchoredStep step(c);
  // Exp/Log round trips can put a saturated correction a few ulps outside
  // the box. A short final timer step must not amplify this into QP failure.
  for (int axis=0;axis<5;++axis) {
    for (double sign : {-1.,1.}) {
      V5 q=V5::Zero();q[axis]=sign*(c.correction_box[axis]+3e-15);
      V6 w=V6::Zero();w[axis<2?axis:axis+1]=sign*.2;
      for (double dt : {.004,1e-5,1e-8}) {
        const auto R=exp_so3(q.tail<3>());
        auto r=step.step(R,q,w,dt);
        require(r.solver_success,"roundoff at deadline rejected feasible zero velocity");
        require(r.box_violation<1e-11 && r.body_speed_violation<1e-10,
                "roundoff recovery violated correction or speed bounds");
        require(r.certificate_margin_j>=-1e-12,"roundoff recovery violated dissipation");
        require(sign*(r.q_new[axis]-q[axis])<1e-12,"roundoff recovery moved outward");
        auto zero=step.step(R,q,V6::Zero(),dt);
        require((zero.q_new-q).norm()==0.,"roundoff recovery changed zero-input hold");
      }
      q[axis]+=sign*1e-8;bool caught=false;
      try{step.step(exp_so3(q.tail<3>()),q,w,.004);}catch(const std::invalid_argument&){caught=true;}
      require(caught,"a genuinely out-of-bounds correction was accepted");
    }
  }
}
void generator_reset_and_deadline() {
  est::WrenchReferenceConfig cfg;cfg.capture_shape_time_s=.7;cfg.target_axial_force=2.;
  cfg.force_sign=-1.;cfg.moment_sign=-1.;
  est::WrenchReferenceGenerator generator(cfg);
  auto c=config();c.shape_time_s=cfg.capture_shape_time_s;
  c.mobility << cfg.force_velocity_gain, cfg.moment_velocity_gain;
  AnchoredStep direct(c);generator.enableResearchRegistrationAnchor(c.stiffness,"test/moving");
  Eigen::Matrix4d I=Eigen::Matrix4d::Identity();Eigen::Matrix4d start=I;start(2,3)=.005;
  for(int round=0;round<2;++round) {
    generator.reset(I,start,I);direct.reset();V5 q=V5::Zero();Eigen::Matrix4d previous=start,held=I;
    for(int i=0;i<=2400;++i) {
      const double t=i*.005;V6 w;w<<.1*std::sin(t),-.07*std::cos(t),2.,.02*std::sin(2*t),.015,-.01;
      const auto r=generator.update(i?.005:0.,t,w,true,t>=.4,std::max(0.,t-.4));
      require(r.correction_backend=="registration_shaped_admittance","moving backend mislabeled");
      if(i<=2000) {
        const auto d=direct.step(previous.topLeftCorner<3,3>(),q,-w,i?.005:0.);
        require(r.has_anchor_diagnostics,"missing active step diagnostics");
        require((d.q_new-r.anchor_diagnostics.q_new).norm()<1e-10,"generator/numerical kernel mismatch");
        require((d.anchor_after-r.anchor_diagnostics.anchor_after).norm()<1e-10,"generator center/reset mismatch");
        if(i==0)require(r.anchor_diagnostics.anchor_before.norm()==0.,"new capture retained old anchor");
        q=d.q_new;previous=r.transform_base_reference_male;
        if(i==2000){held=previous;}
      } else {
        require(!r.has_anchor_diagnostics && r.motion_finished,"hold continued internal updates");
        require((r.transform_base_reference_male-held).norm()==0. && r.reference_male_body_twist.norm()==0.,"hold reference moved");
      }
    }
  }
}
void late_contact_and_timeout() {
  est::WrenchReferenceConfig cfg;
  const Eigen::Matrix4d I=Eigen::Matrix4d::Identity();
  for(double contact_time : {0., .4, 7.63, 9.9, 20.}) {
    est::WrenchReferenceGenerator g(cfg);g.reset(I,I,I);
    V6 w=V6::Zero();w.x()=.001;
    Eigen::Matrix4d held=I;
    for(int i=0;i<=2400;++i) {
      const double t=i*.005;
      auto r=g.update(i?.005:0.,t,w,true,t>=contact_time,std::max(0.,t-contact_time));
      require(r.motion_finished==(i>=2000),"contact time changed capture deadline");
      if(i==2000)held=r.transform_base_reference_male;
      if(i>2000)require((held-r.transform_base_reference_male).norm()==0. &&
                        r.reference_male_body_twist.norm()==0.,"hold did not freeze");
    }
  }
  // A delayed timer must not integrate past 10 seconds, or twice at one time.
  // Checked on the axial force loop, which every role runs.
  est::WrenchReferenceGenerator g(cfg);g.reset(I,I,I);
  V6 w=V6::Zero();w.z()=-.2;
  auto before=g.update(.005,9.999,w,true,true,5.);
  auto duplicate=g.update(.005,9.999,w,true,true,5.);
  require((before.transform_base_reference_male-duplicate.transform_base_reference_male).norm()==0.,
          "duplicate timestamp integrated twice");
  auto end=g.update(.005,10.004,w,true,true,5.);
  require(end.motion_finished,"late timer missed deadline");
  const double axial_velocity=-cfg.axial_force_velocity_gain*(std::abs(w.z())-cfg.axial_force_deadzone);
  require(std::abs(before.transform_base_reference_male(2,3)-.005*axial_velocity)<1e-15,
          "axial loop did not integrate");
  require(std::abs(end.transform_base_reference_male(2,3)-before.transform_base_reference_male(2,3)-
                   .001*axial_velocity)<1e-15,"deadline integration overshot");
}
void direct_insert_is_axial_only() {
  // Without a registration anchor the lateral and rotational reference follow
  // the nominal approach exactly, whatever the lateral force and moments are.
  est::WrenchReferenceConfig cfg;cfg.target_axial_force=-2.;
  Eigen::Matrix4d start=Eigen::Matrix4d::Identity();start(0,3)=.002;start(1,3)=-.001;start(2,3)=.004;
  start.topLeftCorner<3,3>()=exp_so3(Eigen::Vector3d(.01,-.02,.015));
  const Eigen::Matrix4d I=Eigen::Matrix4d::Identity();
  est::WrenchReferenceGenerator g(cfg),nominal(cfg);g.reset(I,start,I);nominal.reset(I,start,I);
  for(int i=0;i<=2400;++i) {
    const double t=i*.005;V6 w;w<<3.*std::sin(t),-2.*std::cos(t),-1.,.4*std::sin(2*t),.3,-.2;
    const auto r=g.update(i?.005:0.,t,w,true,false,0.);
    const auto n=nominal.update(i?.005:0.,t,V6::Zero(),true,false,0.);
    require(r.correction_backend=="axial_only" && !r.has_anchor_diagnostics,"direct insert mislabeled");
    require((r.transform_base_reference_male-n.transform_base_reference_male).norm()==0.,
            "direct insert reacted to lateral force or moment");
    require(r.residual_wrench_reference_male.norm()==0.,"direct insert reported a lateral residual");
  }
}

int main(){try{zero_input_and_free_response();constrained_dissipation();deadline_roundoff_at_correction_bound();generator_reset_and_deadline();late_contact_and_timeout();direct_insert_is_axial_only();std::cout<<"Constrained damping: zero force, bounds, certificate, generator, axial-only direct insert and 10+2 hold passed\n";}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
