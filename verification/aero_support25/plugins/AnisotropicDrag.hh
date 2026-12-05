#ifndef ANISOTROPIC_DRAG_HH_
#define ANISOTROPIC_DRAG_HH_

#include <gz/sim/System.hh>
// T022_AUDIT_BEGIN
#include "T022Audit.hh"
// T022_AUDIT_END
#include <gz/sim/Link.hh>
#include <optional>

namespace custom_drag
{
class AnisotropicDrag :
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  public: void Configure(const gz::sim::Entity &_entity,
                          const std::shared_ptr<const sdf::Element> &_sdf,
                          gz::sim::EntityComponentManager &_ecm,
                          gz::sim::EventManager &_eventMgr) override;

  public: void PreUpdate(const gz::sim::UpdateInfo &_info,
                          gz::sim::EntityComponentManager &_ecm) override;

  private: gz::sim::Link link{gz::sim::kNullEntity};

  // 항력계수 (CdA, m^2). 기본값 = 310km/h 로그 식별값.
  // 기존 기본값(2.906 / 0.558)은 측면적 0.101m^2 기준 Cd 29에 해당하는 비물리적 값이었음.
  private: double cdaX{0.095}, cdaY{0.095}, cdaZ{0.0109}, rho{1.21};

  // 압력중심 (link 프레임, m). CoM(z=-0.06)보다 노즈쪽에 있으면
  // 고받음각에서 불안정(텀블) 모멘트가 발생한다. 이게 없으면 항력이
  // CoM에 작용해 모멘트가 0이 되고, 시뮬이 실기체보다 훨씬 얌전해진다.
  private: double cpX{0.002}, cpY{0.025}, cpZ{-0.048};

  // [계측] 1초 주기 로깅용
  private: double lastLogSec{-1e9};
// T022_AUDIT_BEGIN
  private: t022_audit::Recorder audit;
// T022_AUDIT_END
};
}
#endif
