#include "AeroSupport25.hh"
#include "AnisotropicDrag.hh"
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/common/Console.hh>
#include <cmath>
#include <chrono>

using namespace custom_drag;

void AnisotropicDrag::Configure(const gz::sim::Entity &_entity,
                                 const std::shared_ptr<const sdf::Element> &_sdf,
                                 gz::sim::EntityComponentManager &_ecm,
                                 gz::sim::EventManager &)
{
  gz::sim::Model model(_entity);
// T022_AUDIT_BEGIN
  this->audit.Open(model.Name(_ecm)+"_body_drag", "vx_flu,vy_flu,vz_flu,fx_flu_N,fy_flu_N,fz_flu_N,fx_world_N,fy_world_N,fz_world_N,tx_about_com_world_Nm,ty_about_com_world_Nm,tz_about_com_world_Nm", 12);
// T022_AUDIT_END
  auto linkName = _sdf->Get<std::string>("link_name", "base_link").first;
  this->link = gz::sim::Link(model.LinkByName(_ecm, linkName));

  // [변경] 기본값을 실기체 식별값으로. 횡방향은 축대칭이므로 하나로 취급.
  this->cdaX = _sdf->Get<double>("cda_x", 0.095).first;
  this->cdaY = _sdf->Get<double>("cda_y", 0.095).first;
  this->cdaZ = _sdf->Get<double>("cda_z", 0.0109).first;
  this->rho  = _sdf->Get<double>("air_density", 1.21).first;

  // [추가] 압력중심(CP) — link 프레임 기준. CoM보다 노즈쪽에 있으면 불안정 모멘트 발생.
  this->cpX  = _sdf->Get<double>("cp_x", 0.002).first;
  this->cpY  = _sdf->Get<double>("cp_y", 0.025).first;
  this->cpZ  = _sdf->Get<double>("cp_z", -0.048).first;

  this->link.EnableVelocityChecks(_ecm, true);
  gzmsg << "[Support25] perpendicular aerodynamic force scale=0.25; parallel force unchanged\n";
  gzmsg << "[진단] [AnisotropicDrag] cda=(" << this->cdaX << ", " << this->cdaY << ", "
         << this->cdaZ << ") rho=" << this->rho << " cp_z=" << this->cpZ << "\n";
}

void AnisotropicDrag::PreUpdate(const gz::sim::UpdateInfo &_info,
                                 gz::sim::EntityComponentManager &_ecm)
{
  if (_info.paused) return;

  auto poseOpt = this->link.WorldPose(_ecm);
  auto velOpt  = this->link.WorldLinearVelocity(_ecm);
  auto angOpt  = this->link.WorldAngularVelocity(_ecm);
  auto inertial= _ecm.Component<gz::sim::components::Inertial>(this->link.Entity());
  if (!poseOpt || !velOpt || !inertial) return;

  const gz::math::Quaterniond q = poseOpt->Rot();
  const gz::math::Vector3d comL = inertial->Data().Pose().Pos();   // link frame
  const gz::math::Vector3d cpL(this->cpX, this->cpY, this->cpZ);   // link frame
  const gz::math::Vector3d rCoM2CP_L = cpL - comL;                 // CoM -> CP (link frame)

  // [수정] CP 지점의 속도 = 링크 원점 속도 + omega x r
  gz::math::Vector3d v_world = *velOpt;
  if (angOpt)
    v_world += (*angOpt).Cross(q.RotateVector(cpL));

  const gz::math::Vector3d v_body = q.RotateVectorReverse(v_world);

  // [수정] 횡류는 축대칭 물체이므로 성분별 |v|v가 아니라 |v_n|을 써야 한다.
  //  기존 코드는 45deg 방위각에서 횡력을 sqrt(2)배 과소평가했다.
  const double vn = std::hypot(v_body.X(), v_body.Y());
  const double cdaN = 0.5 * (this->cdaX + this->cdaY);

  const double qbar = 0.5 * this->rho;
  gz::math::Vector3d F_body(
    -qbar * cdaN * vn * v_body.X(),
    -qbar * cdaN * vn * v_body.Y(),
    -qbar * this->cdaZ * std::abs(v_body.Z()) * v_body.Z());

  const gz::math::Vector3d F_world = t022_support25::apply(q.RotateVector(F_body), v_world);
  F_body = q.RotateVectorReverse(F_world); // audit records the force actually applied

  // [수정] AddWorldForce는 CoM에 작용 -> 모멘트가 0이 되어 풍향계 안정성/텀블 경향이 사라진다.
  //  CP 오프셋에 의한 토크를 명시적으로 더해준다. (gz 버전별 오버로드 차이를 피하는 안전한 방법)
  const gz::math::Vector3d torque_world = q.RotateVector(rCoM2CP_L).Cross(F_world);
  this->link.AddWorldForce(_ecm, F_world, rCoM2CP_L);
// T022_AUDIT_BEGIN
  const double auditTime = std::chrono::duration<double>(_info.simTime).count();
  if (this->audit.Due(auditTime)) {
    t022_audit::Row row; row.sim_s=auditTime;
    row.dt_s=std::chrono::duration<double>(_info.dt).count(); row.iteration=_info.iterations;
    row.values={v_body.X(),v_body.Y(),v_body.Z(),F_body.X(),F_body.Y(),F_body.Z(),
      F_world.X(),F_world.Y(),F_world.Z(),torque_world.X(),torque_world.Y(),torque_world.Z()};
    this->audit.Push(row);
  }
// T022_AUDIT_END

  // [계측] PX4 ULog 에는 시뮬레이터가 실제로 준 공력이 하나도 남지 않는다.
  // (esc_status 의 rpm 은 PX4 자신의 명령을 선형 환산한 에코일 뿐이다.)
  // 실기체 BBL 과 같은 물리량으로 비교하려면 여기서 찍어야 한다.
  {
    // [수정] 부호를 ThrottleSchedulerPX4 와 통일한다.
    //  추력축은 조인트 axis 가 0 0 1 이므로 body +Z.
    //  v_ax > 0  = 추력 방향으로 전진 = 프로펠러 정상 유입.
    //  AoA = 속도와 추력축이 이루는 각 (0 = 추력 방향으로 곧장 전진).
    //  실기체 BBL 에서 쓴 정의와 같아야 바로 비교된다.
    const double vax = v_body.Z();
    const double Fax = std::abs(F_body.Z());
    const double Fn  = std::hypot(F_body.X(), F_body.Y());
    const double V   = v_body.Length();
    const double aoa = std::atan2(vn, vax) * 180.0 / GZ_PI;
    const double nowSec = std::chrono::duration<double>(_info.simTime).count();
    if (nowSec - this->lastLogSec > 1.0)
    {
      this->lastLogSec = nowSec;
      // gzerr << "[진단][공력] V=" << V << " v_ax=" << vax << " v_n=" << vn
      //       << " AoA=" << aoa << " F_ax=" << Fax << " F_n=" << Fn << "\n";
    }
  }
}

GZ_ADD_PLUGIN(custom_drag::AnisotropicDrag,
              gz::sim::System,
              custom_drag::AnisotropicDrag::ISystemConfigure,
              custom_drag::AnisotropicDrag::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(custom_drag::AnisotropicDrag, "custom_drag::AnisotropicDrag")
