#pragma once

#include "QGCCorePlugin.h"
#include "SkySentinelOptions.h"

#include "bridge/SkySentinelBridgeClient.h"
#include "mission/ExplorationHandoverModel.h"
#include "mission/InspectionMissionModel.h"
#include "perception/PerceptionArchiveStore.h"
#include "safety/SafetyGatedCommandController.h"
#include "vehicle/SkySentinelVehicle.h"

#if !defined(SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL) || !SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL
#error "SkySentinel QGC plugin MUST be compiled with SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL=1"
#endif

class QQmlAbstractUrlInterceptor;
class QQmlApplicationEngine;

// Global namespace class matching QGC v5 CUSTOMCLASS=SkySentinelCorePlugin
class SkySentinelCorePlugin : public QGCCorePlugin {
    Q_OBJECT

    Q_PROPERTY(QObject* bridgeClient READ bridgeClient CONSTANT)
    Q_PROPERTY(QObject* skySentinelVehicle READ skySentinelVehicle CONSTANT)
    Q_PROPERTY(QObject* safetyController READ safetyController CONSTANT)
    Q_PROPERTY(QObject* missionModel READ missionModel CONSTANT)
    Q_PROPERTY(QObject* explorationModel READ explorationModel CONSTANT)
    Q_PROPERTY(QObject* archiveStore READ archiveStore CONSTANT)
    Q_PROPERTY(bool directMavlinkControlDisabled READ directMavlinkControlDisabled CONSTANT)
    Q_PROPERTY(bool enableRealControl READ enableRealControl CONSTANT)

public:
    explicit SkySentinelCorePlugin(QObject* parent = nullptr);
    ~SkySentinelCorePlugin() override;

    static QGCCorePlugin* instance();

    // QGCCorePlugin lifecycle & customization overrides (QGC v5.0.8)
    void init() final;
    void cleanup() final;
    QGCOptions* options() final { return options_; }
    QString brandImageIndoor() const final;
    QString brandImageOutdoor() const final;
    bool overrideSettingsGroupVisibility(const QString& name) final;
    void paletteOverride(const QString& colorName, QGCPalette::PaletteColorInfo_t& colorInfo) final;
    QQmlApplicationEngine* createQmlApplicationEngine(QObject* parent) final;

    // SkySentinel subsystem accessors
    skysentinel::qgc::SkySentinelBridgeClient* bridgeClient() const { return bridgeClient_; }
    skysentinel::qgc::SkySentinelVehicle* skySentinelVehicle() const { return vehicle_; }
    skysentinel::qgc::SafetyGatedCommandController* safetyController() const { return safetyController_; }
    skysentinel::qgc::InspectionMissionModel* missionModel() const { return missionModel_; }
    skysentinel::qgc::ExplorationHandoverModel* explorationModel() const { return explorationModel_; }
    skysentinel::qgc::PerceptionArchiveStore* archiveStore() const { return archiveStore_; }

    bool directMavlinkControlDisabled() const { return true; }
    bool enableRealControl() const { return skysentinel::ipc::v1::kEnableRealControl; }

private:
    void wireSubsystems();

    SkySentinelOptions* options_ = nullptr;
    QQmlApplicationEngine* qmlEngine_ = nullptr;
    QQmlAbstractUrlInterceptor* urlInterceptor_ = nullptr;

    skysentinel::qgc::SkySentinelBridgeClient* bridgeClient_ = nullptr;
    skysentinel::qgc::SkySentinelVehicle* vehicle_ = nullptr;
    skysentinel::qgc::SafetyGatedCommandController* safetyController_ = nullptr;
    skysentinel::qgc::InspectionMissionModel* missionModel_ = nullptr;
    skysentinel::qgc::ExplorationHandoverModel* explorationModel_ = nullptr;
    skysentinel::qgc::PerceptionArchiveStore* archiveStore_ = nullptr;
};
