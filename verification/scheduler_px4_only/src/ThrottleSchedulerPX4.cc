#include "ThrottleSchedulerPX4.hh"

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/math/Pose3.hh>
#include <gz/common/Console.hh>

#include <chrono>
#include <cmath>
#include <algorithm>
#include <sstream>
#include <string>

using namespace throttle_scheduler_px4;

//////////////////////////////////////////////////
// [추가] 전진비(J)에 따른 추력 감소율: CT(J)/CT0
//  310km/h 비행 로그에서 축방향 힘 수지로 직접 역산한 구간선형 테이블.
//  실제 프로펠러는 J~0.5까지 거의 평탄하다가 급격히 꺾인다. 직선 근사를 쓰면
//  상승 구간(J~0.5)에서 추력을 과하게 깎아 기체가 뜨지 못한다.
//  정지추력모델(J 무시)은 J=1.4에서 실제의 약 4배를 낸다.
//////////////////////////////////////////////////
double ThrottleSchedulerPX4::CtRatio(double J) const
{
  if (J <= 0.0) return 1.0;
  // zeroThrustJ로 J축을 늘리거나 줄인다 (테이블 기본 끝점 1.6 기준).
  const double Js = J * (1.6 / std::max(this->zeroThrustJ, 0.1));
  const auto &jt = this->ctJ;
  const auto &ft = this->ctF;
  if (Js >= jt.back()) return 0.0;
  for (size_t i = 0; i + 1 < jt.size(); ++i)
  {
    if (Js < jt[i+1])
      return std::clamp(ft[i] + (ft[i+1]-ft[i]) * (Js-jt[i]) / (jt[i+1]-jt[i]), 0.0, 1.0);
  }
  return 0.0;
}

//////////////////////////////////////////////////
void ThrottleSchedulerPX4::Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager & /*_eventMgr*/)
{
  // ---- 기본 물리 파라미터 ----
  if (_sdf->HasElement("mass")) this->mass = _sdf->Get<double>("mass");
  if (_sdf->HasElement("gravity")) this->gravity = _sdf->Get<double>("gravity");
  if (_sdf->HasElement("num_motors")) this->numMotors = _sdf->Get<int>("num_motors");
  if (_sdf->HasElement("motor_constant")) this->motorConstant = _sdf->Get<double>("motor_constant");
  if (_sdf->HasElement("max_rot_velocity")) this->maxRotVelocity = _sdf->Get<double>("max_rot_velocity");
  if (_sdf->HasElement("min_rot_velocity")) this->minRotVelocity = _sdf->Get<double>("min_rot_velocity");
  if (_sdf->HasElement("hover_pitch_deg")) this->hoverPitchDeg = _sdf->Get<double>("hover_pitch_deg");
  if (_sdf->HasElement("max_tilt_comp_deg")) this->maxTiltCompDeg = _sdf->Get<double>("max_tilt_comp_deg");
  if (_sdf->HasElement("feedforward_gain")) this->feedforwardGain = _sdf->Get<double>("feedforward_gain");
  if (_sdf->HasElement("collective_headroom_ratio")) this->collectiveHeadroomRatio = _sdf->Get<double>("collective_headroom_ratio");
  // CAP85_OVERLAY: preserve original SDF, CT(J), motor mapping and individual motor limit.
  this->collectiveHeadroomRatio = std::min(this->collectiveHeadroomRatio, 0.85);
  if (_sdf->HasElement("slew_rate_limit")) this->slewRateLimit = _sdf->Get<double>("slew_rate_limit");
  if (_sdf->HasElement("link_name")) this->linkName = _sdf->Get<std::string>("link_name");
  if (_sdf->HasElement("input_topic")) this->inputTopic = _sdf->Get<std::string>("input_topic");
  if (_sdf->HasElement("output_topic")) this->outputTopic = _sdf->Get<std::string>("output_topic");

  // ---- PX4 모터 커브 파라미터 ----
  if (_sdf->HasElement("enable_thrust_curve_correction"))
    this->enableThrustCurveCorrection = _sdf->Get<bool>("enable_thrust_curve_correction");
  if (_sdf->HasElement("thrust_model_factor")) this->thrustModelFactor = _sdf->Get<double>("thrust_model_factor");
  if (_sdf->HasElement("hover_thrust")) this->hoverThrust = _sdf->Get<double>("hover_thrust");
  if (_sdf->HasElement("actuator_min")) this->actuatorMin = _sdf->Get<double>("actuator_min");
  if (_sdf->HasElement("actuator_max")) this->actuatorMax = _sdf->Get<double>("actuator_max");

  // ---- [추가] 전진비 추력 보정 파라미터 ----
  if (_sdf->HasElement("enable_advance_ratio_correction"))
    this->enableAdvanceRatioCorrection = _sdf->Get<bool>("enable_advance_ratio_correction");
  if (_sdf->HasElement("prop_diameter")) this->propDiameter = _sdf->Get<double>("prop_diameter");
  if (_sdf->HasElement("zero_thrust_advance_ratio")) this->zeroThrustJ = _sdf->Get<double>("zero_thrust_advance_ratio");
  if (_sdf->HasElement("ct_j_table"))
  {
    // "J:f J:f ..." 형식. 예) "0:1.0 0.5:0.99 0.9:0.75 1.3:0.40 1.6:0.0"
    std::vector<double> nj, nf;
    std::istringstream iss(_sdf->Get<std::string>("ct_j_table"));
    std::string tok;
    while (iss >> tok)
    {
      auto c = tok.find(':');
      if (c == std::string::npos) continue;
      nj.push_back(std::stod(tok.substr(0, c)));
      nf.push_back(std::stod(tok.substr(c + 1)));
    }
    if (nj.size() >= 2) { this->ctJ = nj; this->ctF = nf; }
    else gzwarn << "[ThrottleSchedulerPX4] ct_j_table 파싱 실패, 기본 테이블을 씁니다.\n";
  }

  // ---- 호버 각속도 (물리 계산, 참고/로깅용) ----
  double thrustPerMotor = (this->mass * this->gravity) / this->numMotors;
  this->omegaHover = std::sqrt(std::max(0.0, thrustPerMotor / this->motorConstant));

  // ---- PX4 선형모델 기준 T_max/motor 역산 ----
  double weight = this->mass * this->gravity;
  this->tMaxPerMotor = (weight / std::max(this->hoverThrust, 1e-6)) / this->numMotors;

  gzmsg << "[진단] [ThrottleSchedulerPX4] mass=" << this->mass << "kg, "
        << "thrust/motor(hover)=" << thrustPerMotor << "N, "
        << "omega_hover=" << this->omegaHover << "rad/s ("
        << (this->omegaHover / this->maxRotVelocity * 100.0) << "% of max)\n";
  gzmsg << "[ThrottleSchedulerPX4] thrust-curve correction "
        << (this->enableThrustCurveCorrection ? "ENABLED" : "disabled")
        << " (THR_MDL_FAC=" << this->thrustModelFactor
        << ", MPC_THR_HOVER=" << this->hoverThrust
        << ", T_max/motor=" << this->tMaxPerMotor << "N)\n";
  if (this->thrustModelFactor <= 0.0 && this->enableThrustCurveCorrection)
  {
    gzwarn << "[ThrottleSchedulerPX4] thrust_model_factor가 0입니다. "
           << "PX4 기본값(보정없음)일 수 있으니, 대상 기체에서 "
           << "'param show THR_MDL_FAC' 로 실제 값을 확인하세요.\n";
  }
  // 정상 설정 진단은 정보 수준으로 출력한다.
  // 낮은 verbosity에서 숨겨져도 오류 수준으로 올리지 않는다.
  gzmsg << "[진단] [ThrottleSchedulerPX4] advance-ratio correction "
        << (this->enableAdvanceRatioCorrection ? "ENABLED" : "disabled")
        << " (D=" << this->propDiameter << "m, J0=" << this->zeroThrustJ << ")\n";
  if (this->feedforwardGain > 0.0 && this->maxTiltCompDeg > 45.0)
  {
    gzwarn << "[ThrottleSchedulerPX4] max_tilt_comp_deg=" << this->maxTiltCompDeg
           << ", feedforward_gain=" << this->feedforwardGain
           << " 조합은 큰 기울기에서 collective를 포화시킵니다. "
           << "아크로 모드에는 고도제어가 없으므로 gain=0 권장.\n";
  }

  gz::sim::Model model(_entity);
  this->linkEntity = model.LinkByName(_ecm, this->linkName);
  if (this->linkEntity == gz::sim::kNullEntity)
  {
    gzerr << "[ThrottleSchedulerPX4] link '" << this->linkName
          << "' 을 찾을 수 없습니다. 기울기 보상과 전진비 보정이 비활성화됩니다.\n";
  }
  else
  {
    // [수정] 월드 자세/속도를 읽으려면 반드시 활성화해야 한다.
    this->link = gz::sim::Link(this->linkEntity);
    this->link.EnableVelocityChecks(_ecm, true);
  }

  // ---- 모델 네임스페이스로 토픽 스코핑 ----
  std::string modelName = model.Name(_ecm);
// T022_AUDIT_BEGIN
  this->audit.Open(modelName+"_scheduler", "raw0,raw1,raw2,raw3,pre_j0_rad_s,pre_j1_rad_s,pre_j2_rad_s,pre_j3_rad_s,post_j0_rad_s,post_j1_rad_s,post_j2_rad_s,post_j3_rad_s,output0_rad_s,output1_rad_s,output2_rad_s,output3_rad_s,J,ct_ratio,axial_m_s,tilt_deg", 20);
// T022_AUDIT_END

  auto scopeTopic = [&modelName](const std::string &topic) -> std::string
  {
    if (!topic.empty() && topic.front() == '/')
      return topic;
    return "/" + modelName + "/" + topic;
  };

  this->inputTopic  = scopeTopic(this->inputTopic);
  this->outputTopic = scopeTopic(this->outputTopic);

  gzmsg << "[ThrottleSchedulerPX4] resolved input_topic=" << this->inputTopic
        << ", output_topic=" << this->outputTopic << "\n";

  this->rawCmd.assign(this->numMotors, 0.0);
  this->prevOutput.assign(this->numMotors, 0.0);

  this->pub = this->node.Advertise<gz::msgs::Actuators>(this->outputTopic);
  this->node.Subscribe(this->inputTopic, &ThrottleSchedulerPX4::OnRawCommand, this);

  gzmsg << "[ThrottleSchedulerPX4] subscribe: " << this->inputTopic
        << " -> publish: " << this->outputTopic << "\n";
}

//////////////////////////////////////////////////
// [1단계] 추력커브(THR_MDL_FAC) 역보정만 수행: output(post-curve, 0~1) -> 선형 추력비 c(0~1)
// output = (1-f)*c + f*c^2 의 역함수 (근의공식)
//////////////////////////////////////////////////
double ThrottleSchedulerPX4::InvertThrustCurve(double outputNorm) const
{
  if (!this->enableThrustCurveCorrection || this->thrustModelFactor <= 1e-4)
    return std::clamp(outputNorm, 0.0, 1.0);

  double output = (outputNorm - this->actuatorMin) /
                  std::max(this->actuatorMax - this->actuatorMin, 1e-6);
  output = std::clamp(output, 0.0, 1.0);

  double f = this->thrustModelFactor;
  double disc = (1.0 - f) * (1.0 - f) + 4.0 * f * output;
  double c = (-(1.0 - f) + std::sqrt(std::max(disc, 0.0))) / (2.0 * f);
  return std::clamp(c, 0.0, 1.0);
}

//////////////////////////////////////////////////
// [2단계] 선형 추력비 c(0~1) -> 물리적 각속도(rad/s)
// thrust = c * T_max_per_motor,  thrust = motorConstant * omega^2  이므로 omega = sqrt(thrust/motorConstant)
//////////////////////////////////////////////////
double ThrottleSchedulerPX4::LinearToOmega(double c) const
{
  double intendedThrust = std::clamp(c, 0.0, 1.0) * this->tMaxPerMotor;
  return std::sqrt(std::max(intendedThrust, 0.0) / this->motorConstant);
}

//////////////////////////////////////////////////
void ThrottleSchedulerPX4::OnRawCommand(const gz::msgs::Actuators &_msg)
{
  std::lock_guard<std::mutex> lock(this->cmdMutex);
  int n = std::min(this->numMotors, _msg.velocity_size());
  for (int i = 0; i < n; ++i)
    this->rawCmd[i] = _msg.velocity(i);
  this->haveRawCmd = (n > 0);   // n==0인 빈 메시지는 유효한 명령으로 취급하지 않음
}

//////////////////////////////////////////////////
void ThrottleSchedulerPX4::PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm)
{
  if (_info.paused)
    return;

  std::vector<double> cmd;
  {
    std::lock_guard<std::mutex> lock(this->cmdMutex);
    if (!this->haveRawCmd)
      return;
    cmd = this->rawCmd;
  }

  // ---- 0) 정규화 + 추력커브 역보정: 각 모터별로 "선형 추력비 c" 복원 ----
  std::vector<double> c(cmd.size());
  for (size_t i = 0; i < cmd.size(); ++i)
  {
    double normCmd = std::clamp(cmd[i] / this->maxRotVelocity, 0.0, 1.0);
    c[i] = this->InvertThrustCurve(normCmd);
  }

  // ---- [수정] 월드 자세/속도를 한 번만 조회 ----
  // 기존 코드는 _ecm.Component<components::Pose>(linkEntity) 를 썼는데, gz-sim에서
  // 링크의 components::Pose는 "모델 기준 상대 자세"라 항상 상수(대개 단위자세)다.
  // 따라서 tiltDeg가 늘 0으로 계산되어 기울기 보상이 사실상 동작하지 않았다.
  // 월드 자세는 Link::WorldPose()로 읽어야 한다.
  std::optional<gz::math::Pose3d> worldPose;
  std::optional<gz::math::Vector3d> worldVel;
  if (this->linkEntity != gz::sim::kNullEntity)
  {
    worldPose = this->link.WorldPose(_ecm);
    worldVel  = this->link.WorldLinearVelocity(_ecm);
  }

  // ---- 1) 실제 기울기 획득 (롤+피치를 합친 총 기울기) ----
  double tiltDeg = 0.0;
  if (worldPose)
  {
    gz::math::Vector3d bodyUp =
        worldPose->Rot().RotateVector(gz::math::Vector3d(0, 0, 1));
    double cosTiltActual = std::clamp(bodyUp.Z(), -1.0, 1.0);
    tiltDeg = std::acos(cosTiltActual) * 180.0 / GZ_PI;
  }
  double tiltForComp = std::min(tiltDeg, this->maxTiltCompDeg);
  double tiltRad = tiltForComp * GZ_PI / 180.0;
  double cosTilt = std::max(std::cos(tiltRad), 0.15);

  // ---- 2) collective / differential 분리 (선형 추력비 c 도메인에서) ----
  double mean = 0.0;
  for (double v : c) mean += v;
  mean /= c.size();

  std::vector<double> diff(c.size());
  for (size_t i = 0; i < c.size(); ++i)
    diff[i] = c[i] - mean;

  // ---- 3) 기울기 보상 ----
  // 주의: 아크로 모드에는 고도 제어가 없다. 스로틀 스틱이 곧 추력이므로
  // 이 보상은 조종 입력을 덮어쓴다. 아크로 검증 시 feedforward_gain=0 으로 둘 것.
  double meanFF = mean * (1.0 + (1.0 / cosTilt - 1.0) * this->feedforwardGain);
  meanFF = std::clamp(meanFF, 0.0, 1.0);

  double collectiveCapC = this->collectiveHeadroomRatio;
  meanFF = std::min(meanFF, std::clamp(collectiveCapC, 0.0, 1.0));

  // ---- 4) 포화 방지 배분 (c 도메인, 0~1 기준) ----
  // 주의: PX4 control allocator가 airmode로 같은 일을 한다. 이중 적용이 되므로
  // 실기체 로그와 비교할 때는 한 번쯤 이 루프를 꺼놓고 PX4에만 맡겨볼 것.
#if !T022_DISABLE_REDISTRIBUTION
  for (int iter = 0; iter < 3; ++iter)
  {
    double maxVal = -1e9, minVal = 1e9;
    for (size_t i = 0; i < diff.size(); ++i)
    {
      double v = meanFF + diff[i];
      maxVal = std::max(maxVal, v);
      minVal = std::min(minVal, v);
    }
    double overHigh = maxVal - 1.0;
    double overLow  = 0.0 - minVal;

    if (overHigh > 0.0)
      meanFF -= overHigh;
    else if (overLow > 0.0)
      meanFF += overLow;
    else
      break;
  }
#endif

  std::vector<double> targetC(c.size());
  for (size_t i = 0; i < diff.size(); ++i)
    targetC[i] = std::clamp(meanFF + diff[i], 0.0, 1.0);

  // ---- 5) 물리 변환: 선형 c -> 실제 각속도(omega) ----
  std::vector<double> target(targetC.size());
  for (size_t i = 0; i < targetC.size(); ++i)
    target[i] = std::clamp(this->LinearToOmega(targetC[i]),
                            this->minRotVelocity, this->maxRotVelocity);

// T022_AUDIT_BEGIN
  const double auditTime=std::chrono::duration<double>(_info.simTime).count();
  const bool auditDue=this->audit.Due(auditTime);
  t022_audit::Row auditRow; auditRow.sim_s=auditTime;
  auditRow.dt_s=std::chrono::duration<double>(_info.dt).count(); auditRow.iteration=_info.iterations;
  if (auditDue && target.size()==4) for (size_t i=0;i<4;++i) { auditRow.values[i]=cmd[i]; auditRow.values[4+i]=target[i]; }
// T022_AUDIT_END
  // ---- 5.5) 전진비(J) 추력 보정 ----
  // MulticopterMotorModel은 T = k*omega^2 (정지 추력)만 낸다. 실제 프로펠러는
  // 축방향 유입속도가 커지면 추력이 급감하므로, T(w,J) = k*w^2 * CT(J)/CT0 이
  // 되도록 omega' = omega * sqrt(CT(J)/CT0) 로 보낸다.
  //
  // [하드닝] 이 보정이 조용히 꺼져 있어도 시뮬은 멀쩡히 날아간다. 실제로
  // 06_57_10 로그에서 10 m/s 상승과 52.5 m/s 순항의 로터 속도가 0.9% 밖에
  // 차이나지 않았다(보정이 걸렸다면 순항에서 omega가 1/3 이하로 떨어져야 한다).
  // 그래서 아래는 조건과 무관하게 1초마다 상태를 반드시 찍는다.
  {
    double vAxialRaw = 0.0, jLog = 0.0, rLog = 1.0;
    const char *why = "ok";

    if (!this->enableAdvanceRatioCorrection)
    {
      why = "DISABLED(sdf)";
    }
    else if (!worldPose || !worldVel)
    {
      why = "NO_POSE_OR_VEL";
      if (!this->warnedNoPose)
      {
        gzerr << "[ThrottleSchedulerPX4] link '" << this->linkName
              << "' 의 WorldPose/WorldLinearVelocity를 읽을 수 없어 "
              << "전진비(J) 추력 보정이 완전히 비활성입니다.\n";
        this->warnedNoPose = true;
      }
    }
    else
    {
      // 추력축(+Z, 조인트 axis 0 0 1) 방향 유입속도
      vAxialRaw = worldPose->Rot().RotateVectorReverse(*worldVel).Z();
      double vAxial = std::max(vAxialRaw, 0.0);   // 역유입(하강)은 보정 대상 아님
      if (vAxial <= 0.5)
      {
        why = "V_AXIAL_TOO_LOW";
      }
      else
      {
        // [수정 2026-09-30] 보정을 '모터별'이 아니라 '집합적(collective)'으로 건다.
        //
        //  기존: 각 모터의 자기 omega 로 J 를 구해 개별 보정
        //    -> J 곡선이 가파른 구간에서 작은 차동명령이 거대한 추력차가 된다.
        //       v_ax=77 m/s 예: 명령 7.1% 차이 -> omega 26.8% -> 추력 60.8% 차이.
        //       PX4 배분기는 추력이 명령에 선형이라 가정하고 모멘트를 나누므로
        //       이 비선형이 배분을 깨뜨린다. 한 모터가 1.0 에 물리면 airmode 가
        //       collective 를 낮추고, 추력이 MPC_THR_MIN 으로 잘려 제어권을 잃는다.
        //       (05_28_07 로그 t=39.0->39.5: 모터 0.401~0.955 -> thr 0.629->0.160,
        //        미배분 토크 -1.46, 요레이트 298 deg/s)
        //
        //  수정: 평균 omega 하나로 J 와 r 을 구해 네 모터에 같은 배율을 건다.
        //        총추력은 r 배로 줄고 모멘트도 r 배로 줄어든다 (고J 에서 조종력이
        //        실제로 약해지는 것도 물리적으로 맞다). 배분 선형성은 보존된다.
        double wMean = 0.0;
        for (double w : target) wMean += w;
        wMean /= static_cast<double>(target.size());

        const double nMean = wMean / (2.0 * GZ_PI);          // rev/s
        if (nMean >= 1.0)
        {
          const double J = vAxial / (nMean * this->propDiameter);
          const double rC = std::max(this->CtRatio(J), 0.0);
          const double k  = std::sqrt(rC);
          jLog = J; rLog = rC;
          for (size_t i = 0; i < target.size(); ++i)
            target[i] = std::clamp(target[i] * k,
                                   this->minRotVelocity, this->maxRotVelocity);
        }
        else
        {
          why = "N_TOO_LOW";
        }
      }
    }

    auto nowSec = std::chrono::duration<double>(_info.simTime).count();
// T022_AUDIT_BEGIN
    if (auditDue) { auditRow.values[16]=jLog; auditRow.values[17]=rLog; auditRow.values[18]=vAxialRaw; auditRow.values[19]=tiltDeg; }
// T022_AUDIT_END
    if (nowSec - this->lastJLogSec > 1.0)
    {
      this->lastJLogSec = nowSec;
      // gzerr << "[진단][J보정] state=" << why
      //       << " v_axial=" << vAxialRaw
      //       << " J=" << jLog << " CT(J)/CT0=" << rLog
      //       << " omega0=" << target[0] << "\n";
    }
  }

  // ---- 6) 슬루레이트 제한 (omega 도메인) ----
  // [수정] 벽시계(steady_clock) 대신 심 시간을 쓴다. PX4 SITL은 lockstep이라
  // 벽시계 기준이면 실시간배속/호스트 부하에 따라 결과가 달라져 재현성이 깨진다.
  double dt = std::chrono::duration<double>(_info.dt).count();
  dt = std::clamp(dt, 1e-4, 0.05);

  std::vector<double> finalCmd(target.size());
  if (!this->prevOutputInit)
  {
    finalCmd = target;
    this->prevOutputInit = true;
  }
  else
  {
    double maxDelta = this->slewRateLimit * dt;
    for (size_t i = 0; i < target.size(); ++i)
    {
      double delta = target[i] - this->prevOutput[i];
      delta = std::clamp(delta, -maxDelta, maxDelta);
      finalCmd[i] = this->prevOutput[i] + delta;
    }
  }
  this->prevOutput = finalCmd;

  // ---- 7) 발행 ----
  gz::msgs::Actuators outMsg;
  for (double v : finalCmd)
    outMsg.add_velocity(v);
  this->pub.Publish(outMsg);
// T022_AUDIT_BEGIN
  if (auditDue && finalCmd.size()==4) {
    for (size_t i=0;i<4;++i) { auditRow.values[8+i]=target[i]; auditRow.values[12+i]=finalCmd[i]; }
    this->audit.Push(auditRow);
  }
// T022_AUDIT_END
}

GZ_ADD_PLUGIN(
    ThrottleSchedulerPX4,
    gz::sim::System,
    ThrottleSchedulerPX4::ISystemConfigure,
    ThrottleSchedulerPX4::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(ThrottleSchedulerPX4, "throttle_scheduler_px4::ThrottleSchedulerPX4")
