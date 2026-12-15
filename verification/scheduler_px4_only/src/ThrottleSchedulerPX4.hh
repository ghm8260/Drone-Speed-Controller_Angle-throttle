// ThrottleSchedulerPX4.hh
//
// T022 (무날개 쿼드콥터, 테일시터형 피치전환) — PX4 SITL 전용 스로틀 스케줄러.
//
// ArduPilot판(ThrottleScheduler)과 로직 뼈대(피치 feedforward, 포화보존 배분,
// 슬루레이트 제한)는 동일하지만, 아래 부분이 PX4에 맞게 다시 작성됨:
//
//   1) PX4는 PWM(1000~2000)이 아니라 이미 0~1로 정규화된 제어값을
//      `actuator_motors`로 직접 내보낸다 (SPIN_MIN/MAX, PWM_MIN/MAX 개념 없음).
//      => spin_frac 재계산 단계를 제거하고, 입력값을 그대로 정규화 명령으로 사용.
//   2) 모터 추력 커브 보정 파라미터가 ArduPilot의 MOT_THST_EXPO/MOT_THST_HOVER
//      대신 PX4의 THR_MDL_FAC / MPC_THR_HOVER 로 바뀐다.
//      (수식 형태는 동일한 "선형-제곱 블렌드"이므로 계산 로직은 재사용 가능.)
//   3) Gazebo 연결은 PX4 내장 gz_bridge 모듈이 담당하며, 토픽 이름은
//      PX4_GZ_MODEL_NAME / PX4_SIM_MODEL 환경변수와 SDF 설정에 따라 달라짐.
//
// [2026-09 개정] 310km/h 실비행 로그 식별 결과 반영:
//   - 전진비(J) 추력 보정 추가. 정지추력모델 T=k*w^2 는 J=1.4에서 실제의 약 4배를
//     내므로, 고속 구간을 cda_z로 흡수하려 하면 저속 거동이 망가진다.
//     CT(J)/CT0 는 구간선형 테이블. J~0.5까지 평탄하다가 급락한다.
//   - 기울기 보상은 아크로 모드 검증 중에는 꺼야 한다(고도제어가 없으므로
//     조종 입력을 덮어씀). 기본값을 gain=0 / max_tilt=0 으로 변경.
//   - 기울기 산출을 Link::WorldPose()로 정정. 기존의
//     _ecm.Component<components::Pose>(linkEntity)는 "모델 기준 상대 자세"라
//     base_link에서 항상 단위자세 -> tilt가 늘 0으로 계산되던 잠복 버그.
//   - 슬루레이트 dt를 벽시계(steady_clock) 대신 심 시간(_info.dt)으로 변경.
//     PX4 SITL은 lockstep이라 벽시계 기준이면 재현성이 깨진다.
//
// 데이터 흐름:
//   PX4 SITL(gz_bridge) --(정규화 명령 4개, 0~1)--> [이 플러그인: 커브보정 ->
//   기울기보상 -> 포화방지 -> 전진비보정 -> 슬루제한] --> MulticopterMotorModel

#ifndef THROTTLE_SCHEDULER_PX4_HH_
#define THROTTLE_SCHEDULER_PX4_HH_

#include <gz/sim/System.hh>
// T022_AUDIT_BEGIN
#include "T022Audit.hh"
// T022_AUDIT_END
#include <gz/sim/Link.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/actuators.pb.h>
#include <mutex>
#include <vector>
#include <string>
#include <optional>

namespace throttle_scheduler_px4
{
  class ThrottleSchedulerPX4:
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
  {
    public: ThrottleSchedulerPX4() = default;
    public: ~ThrottleSchedulerPX4() override = default;

    public: void Configure(
        const gz::sim::Entity &_entity,
        const std::shared_ptr<const sdf::Element> &_sdf,
        gz::sim::EntityComponentManager &_ecm,
        gz::sim::EventManager &_eventMgr) override;

    public: void PreUpdate(
        const gz::sim::UpdateInfo &_info,
        gz::sim::EntityComponentManager &_ecm) override;

    // PX4 gz_bridge가 발행하는 원시(정규화 0~1) 모터 명령 콜백
    private: void OnRawCommand(const gz::msgs::Actuators &_msg);

    private:
      double InvertThrustCurve(double outputNorm) const;   // 추력커브 역보정: output(0~1) -> 선형 추력비 c(0~1)
      double LinearToOmega(double c) const;                 // 선형 추력비 c -> 물리적 각속도(rad/s)
      double CtRatio(double J) const;                       // 전진비 J에서의 추력 감소율 CT(J)/CT0 (0~1)

    // ---- 기체 물리 파라미터 ----
    private: double mass{5.0};                     // [kg]
    private: double gravity{9.80665};              // [m/s^2]
    private: int numMotors{4};
    private: double motorConstant{0.00001781};     // Ct, thrust = Ct * omega^2
                                                   //  (로그 식별: 호버 7,923rpm @ 5kg)
    private: double maxRotVelocity{1915.85};       // [rad/s] = 18,295rpm (무부하 상한)
                                                   //  ※ 실비행 최대는 15,738rpm(1,648rad/s).
                                                   //     전압강하/부하 때문. 최고속 재현 시 참고.
    private: double minRotVelocity{0.0};           // [rad/s]

    // ---- 기울기 보상 ----
    // 아크로 모드에는 고도 제어가 없다. 스로틀 스틱 = 직접 추력이므로 이 보상은
    // 조종 입력을 덮어쓴다. 포지션 모드를 쓸 때만 켜고, 그때도 30~45deg로 제한할 것.
    // (gain=1.0 + max_tilt=180 조합은 70deg에서 collective를 3.9배로 밀어 포화시킨다)
    private: double hoverPitchDeg{0.0};
    private: double maxTiltCompDeg{0.0};
    private: double feedforwardGain{0.0};
    private: double collectiveHeadroomRatio{1.0};
    private: double slewRateLimit{8000.0};         // [rad/s^2]
                                                   //  실기체 모터 각가속도 p99=4,900 / peak=7,900
    private: std::string linkName{"base_link"};

    // ---- 토픽 (PX4 gz_bridge 연동) ----
    // ※ SDF의 <input_topic>/<output_topic>이 이 기본값을 덮어쓴다.
    //    현재 SDF 배선: PX4 -> command/motor_speed -> [본 플러그인]
    //                       -> command/motor_speed_scheduled -> MulticopterMotorModel
    private: std::string inputTopic{"command/motor_speed"};
    private: std::string outputTopic{"command/motor_speed_scheduled"};

    // ---- PX4 모터 추력 커브 파라미터 ----
    // 본 플러그인이 c -> T를 선형으로 주므로 PX4쪽 THR_MDL_FAC=0 이 맞다.
    private: bool enableThrustCurveCorrection{true};
    private: double thrustModelFactor{0.0};   // THR_MDL_FAC (0=보정없음)
    private: double hoverThrust{0.188};       // MPC_THR_HOVER. 12.26N / 65.36N.
                                              //  QGC 파라미터와 반드시 동일하게 유지할 것.
    private: double tMaxPerMotor{0.0};        // 파생값: 정규화명령=1일 때 모터당 이론 추력[N]

    private: double actuatorMin{0.0};
    private: double actuatorMax{1.0};

    // ---- 전진비(J) 추력 보정 ----
    private: bool enableAdvanceRatioCorrection{true};
    private: double propDiameter{0.23};       // [m] 3엽
    private: double zeroThrustJ{1.6};         // 테이블 J축 스케일(기본 끝점 1.6). 키우면 곡선이 늘어난다
    // 로그 역산 CT(J)/CT0 구간선형 테이블. J~0.5까지 평탄, 이후 급락.
    // SDF <ct_j_table>"J:f J:f ..."</ct_j_table> 로 덮어쓸 수 있다.
    private: std::vector<double> ctJ{0.0, 0.3, 0.5,  0.7,  0.9,  1.1,  1.3,  1.45, 1.6};
    private: std::vector<double> ctF{1.0, 1.0, 0.99, 0.90, 0.75, 0.60, 0.40, 0.22, 0.0};

    // ---- 내부 상태 ----
    private: gz::transport::Node node;
    private: gz::transport::Node::Publisher pub;
    private: std::mutex cmdMutex;
    private: std::vector<double> rawCmd;
    private: bool haveRawCmd{false};
    private: std::vector<double> prevOutput;
    private: bool prevOutputInit{false};
    private: gz::sim::Entity linkEntity{gz::sim::kNullEntity};
    private: gz::sim::Link link{gz::sim::kNullEntity};   // 월드 자세/속도 조회용
    private: double omegaHover{0.0};
    private: bool   warnedNoPose{false};   // J보정 무력화 경고 1회용
    private: double lastJLogSec{-1e9};     // J보정 상태 출력 스로틀
// T022_AUDIT_BEGIN
  private: t022_audit::Recorder audit;
// T022_AUDIT_END
  };
}

#endif
