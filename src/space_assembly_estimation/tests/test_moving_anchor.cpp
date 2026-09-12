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
  c.stiffness=factor.transpose()*factor;c.relaxation_time_s=1.;return c;
}
void invalid_and_hold() {
  for (double t : {0.,-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
    auto c=config();c.relaxation_time_s=t;bool caught=false;
    try { AnchoredStep step(c); } catch(const std::invalid_argument&) { caught=true; }
    require(caught,"invalid relaxation time accepted");
  }
  auto c=config();AnchoredStep step(c);V5 q=V5::Zero();V6 w;w<<.4,-.3,2.,.02,-.02,.01;
  for(int i=0;i<40;++i)q=step.step(Eigen::Matrix3d::Identity(),q,w,.01).q_new;
  const V5 center=step.anchorCenter();require(center.norm()>0.,"anchor never moved");
  const auto hold=step.step(Eigen::Matrix3d::Identity(),q,w,0.);
  require((hold.q_new-q).norm()==0. && (step.anchorCenter()-center).norm()==0.,"zero dt did not freeze both states");
  require(hold.anchor_dissipation_j==0. && hold.dissipation_j==0.,"hold consumed energy");
  require(std::abs(hold.storage_before_j-.5*(q-center).dot(c.stiffness*(q-center)))<1e-15,"hold stored wrong energy");
  w[0]=std::numeric_limits<double>::quiet_NaN();bool caught=false;
  try { step.step(Eigen::Matrix3d::Identity(),q,w,.01); } catch(const std::invalid_argument&) { caught=true; }
  require(caught && (step.anchorCenter()-center).norm()==0.,"rejected input changed center");
  w.setConstant(1e308);caught=false;
  try { step.step(Eigen::Matrix3d::Identity(),q,w,1e308); } catch(const std::exception&) { caught=true; }
  require(caught && (step.anchorCenter()-center).norm()==0.,"overflow committed center");
  step.reset();require(step.anchorCenter().norm()==0.,"reset retained previous center");
}
void full_joint_equivalence() {
  auto c=config();c.max_body_speed*=100.;AnchoredStep step(c);
  V5 q=V5::Zero();
  for(int i=0;i<60;++i) {
    const double h=.007+.0001*i;
    V6 w;w<<.0002*std::sin(i),-.0003*std::cos(i),1.,.00003,.00001,-.00002;
    const Eigen::Matrix3d R=exp_so3(Eigen::Vector3d(.01,-.02,.005));
    V5 Q;Q.head<2>()=R.topRows<2>()*w.head<3>();Q.tail<3>()=right_jacobian(q.tail<3>()).transpose()*w.tail<3>();
    const V5 a=step.anchorCenter();
    Eigen::Matrix<double,10,10> H;
    M5 d=c.mobility.cwiseInverse().asDiagonal();
    H<<d+h*c.stiffness,-h*c.stiffness,-h*c.stiffness,(c.relaxation_time_s+h)*c.stiffness;
    Eigen::Matrix<double,10,1> b;b<<Q-c.stiffness*(q-a),c.stiffness*(q-a);
    const Eigen::Matrix<double,10,1> v=H.partialPivLu().solve(b);
    const auto r=step.step(R,q,w,h);
    require(r.solver_success && r.finite_step_fraction==1.,"unconstrained fixture unexpectedly limited");
    require((r.q_new-q-h*v.head<5>()).norm()<1e-12,"five-variable elimination differs from joint q solve");
    require((r.anchor_after-a-h*v.tail<5>()).norm()<1e-12,"joint center solve mismatch");
    q=r.q_new;
  }
}
void constrained_storage() {
  auto c=config();AnchoredStep step(c);V5 q=V5::Zero();
  std::mt19937 gen(20260912);std::uniform_real_distribution<double> unit(-1.,1.);
  int shortened=0;
  for(int i=0;i<500;++i) {
    V6 w;for(int j=0;j<6;++j)w[j]=unit(gen)*(j<3?2.:.2);
    const double h=.002+.035*std::abs(unit(gen));
    const Eigen::Matrix3d R=exp_so3(Eigen::Vector3d(.02,-.025,.01))*exp_so3(q.tail<3>());
    const V5 a=step.anchorCenter();const auto r=step.step(R,q,w,h);
    require(r.solver_success,"QP or certificate failure");
    require(r.box_violation<1e-10 && r.body_speed_violation<1e-10,"command bound violation");
    const V5 dq=r.q_new-q,da=r.anchor_after-a,de=dq-da;
    const double U0=.5*(q-a).dot(c.stiffness*(q-a));
    const double U1=.5*(r.q_new-r.anchor_after).dot(c.stiffness*(r.q_new-r.anchor_after));
    const double diss=(dq.array().square()/c.mobility.array()).sum()/h+c.relaxation_time_s*da.dot(c.stiffness*da)/h;
    const double remainder=.5*de.dot(c.stiffness*de);
    const double margin=r.generalized_effort.dot(dq)-(U1-U0)-diss-remainder;
    require(std::abs(margin-r.certificate_margin_j)<1e-12 && margin>=-1e-12,"joint storage identity invalid");
    const V5 expected=h/(c.relaxation_time_s+h)*(r.finite_step_fraction*(q-a)+dq);
    require((da-expected).norm()<1e-12,"center did not use common finite-step scaling");
    require((r.anchor_after.cwiseAbs()-c.correction_box).maxCoeff()<1e-10,"center left convex box");
    shortened+=r.finite_step_fraction<1.;q=r.q_new;
  }
  require(shortened>0,"finite rotation scaling was not exercised");
}
void generator_reset_and_deadline() {
  est::WrenchReferenceConfig cfg;cfg.anchor_relaxation_time_s=.7;cfg.target_axial_force=2.;
  cfg.force_sign=-1.;cfg.moment_sign=-1.;
  est::WrenchReferenceGenerator generator(cfg);
  auto c=config();c.relaxation_time_s=cfg.anchor_relaxation_time_s;
  AnchoredStep direct(c);generator.enableResearchRegistrationAnchor(c.stiffness,"test/moving");
  Eigen::Matrix4d I=Eigen::Matrix4d::Identity();Eigen::Matrix4d start=I;start(2,3)=.005;
  for(int round=0;round<2;++round) {
    generator.reset(I,start,I);direct.reset();V5 q=V5::Zero();Eigen::Matrix4d previous=start,held=I;
    for(int i=0;i<=2400;++i) {
      const double t=i*.005;V6 w;w<<.1*std::sin(t),-.07*std::cos(t),2.,.02*std::sin(2*t),.015,-.01;
      const auto r=generator.update(i?.005:0.,t,w,true,t>=.4,std::max(0.,t-.4));
      require(r.correction_backend=="registration_moving_anchor_proximal","moving backend mislabeled");
      if(i<=2080) {
        const auto d=direct.step(previous.topLeftCorner<3,3>(),q,-w,i?.005:0.);
        require(r.has_anchor_diagnostics,"missing active step diagnostics");
        require((d.q_new-r.anchor_diagnostics.q_new).norm()<1e-10,"generator/numerical kernel mismatch");
        require((d.anchor_after-r.anchor_diagnostics.anchor_after).norm()<1e-10,"generator center/reset mismatch");
        if(i==0)require(r.anchor_diagnostics.anchor_before.norm()==0.,"new capture retained old anchor");
        q=d.q_new;previous=r.transform_base_reference_male;
        if(i==2080){held=previous;}
      } else {
        require(!r.has_anchor_diagnostics && r.motion_finished,"hold continued internal updates");
        require((r.transform_base_reference_male-held).norm()==0. && r.reference_male_body_twist.norm()==0.,"hold reference moved");
      }
    }
  }
}
void late_contact_and_timeout() {
  est::WrenchReferenceConfig cfg;
  est::WrenchReferenceGenerator g(cfg);
  const Eigen::Matrix4d I=Eigen::Matrix4d::Identity();
  g.reset(I,I,I);
  const V6 w=V6::Zero();
  g.update(.005,7.625,w,true,false,0.);
  const auto before=g.update(.005,7.63,w,true,true,0.);
  require(before.transform_base_reference_male.allFinite(),"contact transition invalid");
  require(!g.update(.005,10.,w,true,true,2.37).motion_finished,"late contact cut short");
  require(!g.update(.005,17.62,w,true,true,9.99).motion_finished,"capture ended early");
  require(g.update(.005,17.63,w,true,true,10.).motion_finished,"capture did not finish");
  g.reset(I,I,I);
  bool rejected=false;
  try { g.update(.005,10.,w,true,false,0.); }
  catch(const std::runtime_error&) { rejected=true; }
  require(rejected,"no-contact approach did not time out");
}
int main() {
  try { invalid_and_hold();full_joint_equivalence();constrained_storage();generator_reset_and_deadline();late_contact_and_timeout();
    std::cout<<"Moving anchor: configuration, rollback, joint QP, 500 constrained steps, reset and 10+2 hold passed\n";
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
