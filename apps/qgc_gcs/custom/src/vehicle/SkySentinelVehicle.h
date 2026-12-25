#pragma once

#include <QElapsedTimer>
#include <QJsonObject>
#include <QObject>
#include <QTimer>

#include "skysentinel_ipc/protocol.hpp"

namespace skysentinel::qgc {

class SkySentinelVehicle : public QObject {
    Q_OBJECT

    // Freshness & link authority (never fabricate telemetry when stale/offline)
    Q_PROPERTY(bool telemetryFresh READ telemetryFresh NOTIFY telemetryFreshChanged)
    Q_PROPERTY(qint64 motionAgeMs READ motionAgeMs NOTIFY telemetryUpdated)

    // MotionStatus fields
    Q_PROPERTY(QString frameId READ frameId NOTIFY telemetryUpdated)
    Q_PROPERTY(QString backendMode READ backendMode NOTIFY telemetryUpdated)
    Q_PROPERTY(QString motionState READ motionState NOTIFY telemetryUpdated)
    Q_PROPERTY(QString abortPhase READ abortPhase NOTIFY telemetryUpdated)
    Q_PROPERTY(bool armed READ armed NOTIFY telemetryUpdated)
    Q_PROPERTY(bool offboardActive READ offboardActive NOTIFY telemetryUpdated)
    Q_PROPERTY(bool landed READ landed NOTIFY telemetryUpdated)
    Q_PROPERTY(bool failsafe READ failsafe NOTIFY telemetryUpdated)
    Q_PROPERTY(bool ekfEvActive READ ekfEvActive NOTIFY telemetryUpdated)
    Q_PROPERTY(bool healthOk READ healthOk NOTIFY telemetryUpdated)

    // World ENU pose & kinematics (never fed from GT!)
    Q_PROPERTY(double posX READ posX NOTIFY telemetryUpdated)
    Q_PROPERTY(double posY READ posY NOTIFY telemetryUpdated)
    Q_PROPERTY(double posZ READ posZ NOTIFY telemetryUpdated)
    Q_PROPERTY(double yawRad READ yawRad NOTIFY telemetryUpdated)
    Q_PROPERTY(double velX READ velX NOTIFY telemetryUpdated)
    Q_PROPERTY(double velY READ velY NOTIFY telemetryUpdated)
    Q_PROPERTY(double velZ READ velZ NOTIFY telemetryUpdated)
    Q_PROPERTY(double groundSpeedMps READ groundSpeedMps NOTIFY telemetryUpdated)

    // Path & goal tracking
    Q_PROPERTY(QString activeGoalId READ activeGoalId NOTIFY telemetryUpdated)
    Q_PROPERTY(int activePathRevision READ activePathRevision NOTIFY telemetryUpdated)
    Q_PROPERTY(int activeWaypointIndex READ activeWaypointIndex NOTIFY telemetryUpdated)
    Q_PROPERTY(int totalWaypoints READ totalWaypoints NOTIFY telemetryUpdated)
    Q_PROPERTY(QString goalStatus READ goalStatus NOTIFY telemetryUpdated)
    Q_PROPERTY(double distanceToGoalM READ distanceToGoalM NOTIFY telemetryUpdated)
    Q_PROPERTY(double yawErrorRad READ yawErrorRad NOTIFY telemetryUpdated)
    Q_PROPERTY(QString detail READ detail NOTIFY telemetryUpdated)

    // Active map version from map.slice / bridge.health
    Q_PROPERTY(QString mapRevision READ mapRevision NOTIFY mapRevisionChanged)

public:
    explicit SkySentinelVehicle(QObject* parent = nullptr);

    bool telemetryFresh() const { return telemetryFresh_; }
    qint64 motionAgeMs() const;

    QString frameId() const { return frameId_; }
    QString backendMode() const { return telemetryFresh_ ? backendMode_ : QStringLiteral("UNKNOWN"); }
    QString motionState() const { return telemetryFresh_ ? motionState_ : QStringLiteral("N/A"); }
    QString abortPhase() const { return telemetryFresh_ ? abortPhase_ : QStringLiteral("NONE"); }
    bool armed() const { return telemetryFresh_ && armed_; }
    bool offboardActive() const { return telemetryFresh_ && offboardActive_; }
    bool landed() const { return landed_; }
    bool failsafe() const { return failsafe_; }
    bool ekfEvActive() const { return telemetryFresh_ && ekfEvActive_; }
    bool healthOk() const { return telemetryFresh_ && healthOk_; }

    double posX() const { return posX_; }
    double posY() const { return posY_; }
    double posZ() const { return posZ_; }
    double yawRad() const { return yawRad_; }
    double velX() const { return velX_; }
    double velY() const { return velY_; }
    double velZ() const { return velZ_; }
    double groundSpeedMps() const;

    QString activeGoalId() const { return activeGoalId_; }
    int activePathRevision() const { return activePathRevision_; }
    int activeWaypointIndex() const { return activeWaypointIndex_; }
    int totalWaypoints() const { return totalWaypoints_; }
    QString goalStatus() const { return goalStatus_; }
    double distanceToGoalM() const { return distanceToGoalM_; }
    double yawErrorRad() const { return yawErrorRad_; }
    QString detail() const { return detail_; }
    QString mapRevision() const { return mapRevision_; }

    void setStaleThresholdMsForTest(int staleMs);

public slots:
    void applyMotionStatus(const QJsonObject& params);
    void updateMapRevision(const QString& mapVersion);
    void markOffline();

signals:
    void telemetryUpdated();
    void telemetryFreshChanged();
    void mapRevisionChanged();
    void poseUpdated(double x, double y, double z, double yawRad);

private slots:
    void checkStaleness();

private:
    static double quaternionToYawRad(double x, double y, double z, double w);

    QTimer* staleTimer_ = nullptr;
    QElapsedTimer clock_;
    qint64 lastMotionMs_ = -1;
    int staleThresholdMs_ = static_cast<int>(ipc::v1::kMotionStatusStaleMs);
    bool telemetryFresh_ = false;

    QString frameId_ = QStringLiteral("world");
    QString backendMode_ = QStringLiteral("UNKNOWN");
    QString motionState_ = QStringLiteral("N/A");
    QString abortPhase_ = QStringLiteral("NONE");
    bool armed_ = false;
    bool offboardActive_ = false;
    bool landed_ = true;
    bool failsafe_ = false;
    bool ekfEvActive_ = false;
    bool healthOk_ = false;

    double posX_ = 0.0;
    double posY_ = 0.0;
    double posZ_ = 0.0;
    double yawRad_ = 0.0;
    double velX_ = 0.0;
    double velY_ = 0.0;
    double velZ_ = 0.0;

    QString activeGoalId_;
    int activePathRevision_ = 0;
    int activeWaypointIndex_ = 0;
    int totalWaypoints_ = 0;
    QString goalStatus_;
    double distanceToGoalM_ = 0.0;
    double yawErrorRad_ = 0.0;
    QString detail_;
    QString mapRevision_ = QStringLiteral("N/A");
};

}  // namespace skysentinel::qgc
