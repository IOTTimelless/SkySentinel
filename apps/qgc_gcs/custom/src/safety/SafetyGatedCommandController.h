#pragma once

#include <QJsonArray>
#include <QJsonObject>
#include <QObject>
#include <QString>

#include "bridge/SkySentinelBridgeClient.h"
#include "vehicle/SkySentinelVehicle.h"

#ifndef SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL
#define SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL 1
#endif

namespace skysentinel::qgc {

class SafetyGatedCommandController : public QObject {
    Q_OBJECT

    Q_PROPERTY(bool enableRealControl READ enableRealControl CONSTANT)
    Q_PROPERTY(bool directMavlinkControlDisabled READ directMavlinkControlDisabled CONSTANT)
    Q_PROPERTY(bool readOnlyMode READ isReadOnlyMode NOTIFY gateStateChanged)
    Q_PROPERTY(bool canSendWriteControl READ canSendWriteControl NOTIFY gateStateChanged)
    Q_PROPERTY(bool canSendAbort READ canSendAbort NOTIFY gateStateChanged)
    Q_PROPERTY(bool abortConfirmationPending READ abortConfirmationPending NOTIFY abortConfirmationChanged)
    Q_PROPERTY(QString lastGateReason READ lastGateReason NOTIFY gateFeedbackChanged)
    Q_PROPERTY(QString lastErrorCode READ lastErrorCode NOTIFY gateFeedbackChanged)
    Q_PROPERTY(QString lastCommandMessage READ lastCommandMessage NOTIFY gateFeedbackChanged)

public:
    explicit SafetyGatedCommandController(SkySentinelBridgeClient* bridge,
                                          SkySentinelVehicle* vehicle,
                                          QObject* parent = nullptr);

    // Compile-time + runtime invariants
    bool enableRealControl() const { return ipc::v1::kEnableRealControl; }
    bool directMavlinkControlDisabled() const {
#if SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL
        return true;
#else
        return true;  // Runtime fail-closed lock even if macro overridden
#endif
    }

    bool isReadOnlyMode() const;
    bool canSendWriteControl() const;
    bool canSendAbort() const;
    bool abortConfirmationPending() const { return abortConfirmationPending_; }

    QString lastGateReason() const { return lastGateReason_; }
    QString lastErrorCode() const { return lastErrorCode_; }
    QString lastCommandMessage() const { return lastCommandMessage_; }

    // Two-step ABORT confirmation helpers for QML HUD
    Q_INVOKABLE void requestAbortConfirmation();
    Q_INVOKABLE void cancelAbortConfirmation();
    Q_INVOKABLE bool confirmAndSendAbort(const QString& reason = QStringLiteral("operator_emergency_abort"));

    // Gated motion commands (validates source-truth HOVER, rejects HOLD)
    Q_INVOKABLE bool sendMotionCommand(const QString& command,
                                       double targetZWorld = 0.0,
                                       const QString& reason = QStringLiteral("operator_command"),
                                       bool operatorConfirmed = false);

    // Gated mission trigger
    Q_INVOKABLE bool triggerMission(const QString& command,
                                    const QString& missionId = QString(),
                                    const QString& configPath = QString(),
                                    const QString& expectedMapVersion = QString());

    // Gated Mode A exploration control
    Q_INVOKABLE bool sendExplorationCommand(const QString& command);

    // Gated path execution
    Q_INVOKABLE bool executePath(const QString& goalId,
                                 int pathRevision,
                                 const QString& expectedMapVersion,
                                 const QJsonArray& waypoints);

    // Read-only / utility RPCs
    Q_INVOKABLE bool saveMapSnapshot();

    // Explicit guard against any accidental MAVLink write attempt
    Q_INVOKABLE bool attemptDirectMavlinkControl(const QString& actionName);

signals:
    void gateStateChanged();
    void abortConfirmationChanged();
    void gateFeedbackChanged();
    void commandRejected(const QString& errorCode, const QString& reason);
    void commandResult(const QString& method, bool accepted, const QString& errorCode, const QString& message);
    void snapshotSaved(const QString& snapshotPath, const QString& sha256);

private:
    bool checkWriteGate(bool isAbort, const QString& expectedMapVersion, QString* outErrorCode, QString* outReason) const;
    void recordRejection(const QString& errorCode, const QString& reason);
    void recordResult(const QString& method, bool accepted, const QString& errorCode, const QString& message);

    SkySentinelBridgeClient* bridge_ = nullptr;
    SkySentinelVehicle* vehicle_ = nullptr;
    bool abortConfirmationPending_ = false;
    QString lastGateReason_;
    QString lastErrorCode_ = QStringLiteral("OK");
    QString lastCommandMessage_;
};

}  // namespace skysentinel::qgc
