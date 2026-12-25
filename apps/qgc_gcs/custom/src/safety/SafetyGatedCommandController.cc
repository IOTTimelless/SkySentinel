#include "SafetyGatedCommandController.h"

namespace skysentinel::qgc {

static_assert(!ipc::v1::kEnableRealControl, "Safety invariant violated: enable_real_control must remain false");
static_assert(SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL == 1,
              "Compile-time MAVLink write lock must remain enabled");

SafetyGatedCommandController::SafetyGatedCommandController(SkySentinelBridgeClient* bridge,
                                                           SkySentinelVehicle* vehicle,
                                                           QObject* parent)
    : QObject(parent),
      bridge_(bridge),
      vehicle_(vehicle) {
    if (bridge_) {
        connect(bridge_, &SkySentinelBridgeClient::linkStateChanged,
                this, &SafetyGatedCommandController::gateStateChanged);
    }
    if (vehicle_) {
        connect(vehicle_, &SkySentinelVehicle::telemetryFreshChanged,
                this, &SafetyGatedCommandController::gateStateChanged);
        connect(vehicle_, &SkySentinelVehicle::telemetryUpdated,
                this, &SafetyGatedCommandController::gateStateChanged);
        connect(vehicle_, &SkySentinelVehicle::mapRevisionChanged,
                this, &SafetyGatedCommandController::gateStateChanged);
    }
}

bool SafetyGatedCommandController::isReadOnlyMode() const {
    if (!vehicle_ || !vehicle_->telemetryFresh()) {
        return true;
    }
    const auto mode = ipc::v1::parse_backend_mode(vehicle_->backendMode().toStdString());
    return mode == ipc::v1::BackendMode::OBSERVE_ONLY || mode == ipc::v1::BackendMode::UNKNOWN;
}

bool SafetyGatedCommandController::canSendWriteControl() const {
    QString errCode;
    QString reason;
    return checkWriteGate(false, QString(), &errCode, &reason);
}

bool SafetyGatedCommandController::canSendAbort() const {
    QString errCode;
    QString reason;
    return checkWriteGate(true, QString(), &errCode, &reason);
}

bool SafetyGatedCommandController::checkWriteGate(bool isAbort,
                                                  const QString& expectedMapVersion,
                                                  QString* outErrorCode,
                                                  QString* outReason) const {
    if (!bridge_ || !bridge_->isConnected()) {
        if (outErrorCode) *outErrorCode = QStringLiteral("SERVICE_UNAVAILABLE");
        if (outReason) *outReason = QStringLiteral("Bridge is offline");
        return false;
    }
    if (!vehicle_ || !vehicle_->telemetryFresh()) {
        if (outErrorCode) *outErrorCode = QStringLiteral("STALE_SOURCE");
        if (outReason) *outReason = QStringLiteral("MotionStatus is stale or unavailable (>1500 ms)");
        return false;
    }

    const auto mode = ipc::v1::parse_backend_mode(vehicle_->backendMode().toStdString());
    if (mode == ipc::v1::BackendMode::OBSERVE_ONLY || mode == ipc::v1::BackendMode::UNKNOWN) {
        if (outErrorCode) *outErrorCode = QStringLiteral("REJECTED_READ_ONLY");
        if (outReason) {
            *outReason = QStringLiteral("Write control blocked in %1 mode (read-only)").arg(vehicle_->backendMode());
        }
        return false;
    }

    if (!isAbort && !vehicle_->healthOk()) {
        if (outErrorCode) *outErrorCode = QStringLiteral("REJECTED_READ_ONLY");
        if (outReason) *outReason = QStringLiteral("Motion health_ok is false; only ABORT is permitted");
        return false;
    }

    if (!expectedMapVersion.isEmpty() && vehicle_->mapRevision() != expectedMapVersion) {
        if (outErrorCode) *outErrorCode = QStringLiteral("MAP_VERSION_MISMATCH");
        if (outReason) {
            *outReason = QStringLiteral("Map version mismatch: expected '%1', active '%2'")
                             .arg(expectedMapVersion, vehicle_->mapRevision());
        }
        return false;
    }

    return true;
}

void SafetyGatedCommandController::requestAbortConfirmation() {
    if (!abortConfirmationPending_) {
        abortConfirmationPending_ = true;
        emit abortConfirmationChanged();
    }
}

void SafetyGatedCommandController::cancelAbortConfirmation() {
    if (abortConfirmationPending_) {
        abortConfirmationPending_ = false;
        emit abortConfirmationChanged();
    }
}

bool SafetyGatedCommandController::confirmAndSendAbort(const QString& reason) {
    if (!abortConfirmationPending_) {
        recordRejection(QStringLiteral("INVALID_COMMAND"),
                        QStringLiteral("ABORT requires two-step confirmation via requestAbortConfirmation() first"));
        return false;
    }
    abortConfirmationPending_ = false;
    emit abortConfirmationChanged();
    return sendMotionCommand(QStringLiteral("ABORT"), 0.0, reason, true);
}

bool SafetyGatedCommandController::sendMotionCommand(const QString& command,
                                                     double targetZWorld,
                                                     const QString& reason,
                                                     bool operatorConfirmed) {
    const QString normalized = command.trimmed().toUpper();
    const auto parsed = ipc::v1::parse_motion_command(normalized.toStdString());
    if (!parsed.has_value()) {
        const QString msg = (normalized == QLatin1String("HOLD"))
                                ? QStringLiteral("Invalid motion command 'HOLD': use source-truth enum 'HOVER'")
                                : QStringLiteral("Invalid motion command: '%1'").arg(command);
        recordRejection(QStringLiteral("INVALID_COMMAND"), msg);
        return false;
    }

    const bool isAbort = (*parsed == ipc::v1::MotionCommandType::ABORT);
    if (isAbort && !operatorConfirmed) {
        recordRejection(QStringLiteral("INVALID_COMMAND"),
                        QStringLiteral("ABORT requires explicit operator_confirmed=true"));
        return false;
    }

    QString errCode;
    QString gateReason;
    if (!checkWriteGate(isAbort, QString(), &errCode, &gateReason)) {
        recordRejection(errCode, gateReason);
        return false;
    }

    QJsonObject params;
    params.insert(QStringLiteral("idempotency_key"), SkySentinelBridgeClient::generateIdempotencyKey(QStringLiteral("mot")));
    params.insert(QStringLiteral("command"), normalized);
    params.insert(QStringLiteral("target_z_world"), targetZWorld);
    params.insert(QStringLiteral("reason"), reason);
    params.insert(QStringLiteral("operator_confirmed"), operatorConfirmed);

    bridge_->sendRpc(QStringLiteral("motion.command"), params,
                     [this](bool ok, const QJsonObject& result, const QString& code, const QString& msg) {
                         const bool accepted = ok && result.value(QStringLiteral("accepted")).toBool(false);
                         const QString respCode = ok ? result.value(QStringLiteral("error_code")).toString(QStringLiteral("OK")) : code;
                         const QString respMsg = ok ? result.value(QStringLiteral("message")).toString() : msg;
                         recordResult(QStringLiteral("motion.command"), accepted, respCode, respMsg);
                     });
    return true;
}

bool SafetyGatedCommandController::triggerMission(const QString& command,
                                                  const QString& missionId,
                                                  const QString& configPath,
                                                  const QString& expectedMapVersion) {
    const QString normalized = command.trimmed().toUpper();
    const auto parsed = ipc::v1::parse_mission_command(normalized.toStdString());
    if (!parsed.has_value()) {
        recordRejection(QStringLiteral("INVALID_COMMAND"),
                        QStringLiteral("Invalid mission command: '%1'").arg(command));
        return false;
    }

    QString errCode;
    QString gateReason;
    if (!checkWriteGate(false, expectedMapVersion, &errCode, &gateReason)) {
        recordRejection(errCode, gateReason);
        return false;
    }

    QJsonObject params;
    params.insert(QStringLiteral("idempotency_key"), SkySentinelBridgeClient::generateIdempotencyKey(QStringLiteral("mis")));
    params.insert(QStringLiteral("command"), normalized);
    params.insert(QStringLiteral("mission_id"), missionId);
    params.insert(QStringLiteral("mission_config_path"), configPath);
    params.insert(QStringLiteral("expected_map_version"), expectedMapVersion);

    bridge_->sendRpc(QStringLiteral("mission.trigger"), params,
                     [this](bool ok, const QJsonObject& result, const QString& code, const QString& msg) {
                         const bool accepted = ok && result.value(QStringLiteral("accepted")).toBool(false);
                         const QString respCode = ok ? result.value(QStringLiteral("error_code")).toString(QStringLiteral("OK")) : code;
                         const QString respMsg = ok ? result.value(QStringLiteral("message")).toString() : msg;
                         recordResult(QStringLiteral("mission.trigger"), accepted, respCode, respMsg);
                     });
    return true;
}

bool SafetyGatedCommandController::sendExplorationCommand(const QString& command) {
    const QString normalized = command.trimmed().toUpper();
    const auto parsed = ipc::v1::parse_exploration_command(normalized.toStdString());
    if (!parsed.has_value()) {
        recordRejection(QStringLiteral("INVALID_COMMAND"),
                        QStringLiteral("Invalid exploration command: '%1'").arg(command));
        return false;
    }

    QString errCode;
    QString gateReason;
    if (!checkWriteGate(false, QString(), &errCode, &gateReason)) {
        recordRejection(errCode, gateReason);
        return false;
    }

    QJsonObject params;
    params.insert(QStringLiteral("idempotency_key"), SkySentinelBridgeClient::generateIdempotencyKey(QStringLiteral("exp")));
    params.insert(QStringLiteral("command"), normalized);

    bridge_->sendRpc(QStringLiteral("exploration.command"), params,
                     [this](bool ok, const QJsonObject& result, const QString& code, const QString& msg) {
                         const bool accepted = ok && result.value(QStringLiteral("accepted")).toBool(false);
                         const QString respCode = ok ? result.value(QStringLiteral("error_code")).toString(QStringLiteral("OK")) : code;
                         const QString respMsg = ok ? result.value(QStringLiteral("message")).toString() : msg;
                         recordResult(QStringLiteral("exploration.command"), accepted, respCode, respMsg);
                     });
    return true;
}

bool SafetyGatedCommandController::executePath(const QString& goalId,
                                               int pathRevision,
                                               const QString& expectedMapVersion,
                                               const QJsonArray& waypoints) {
    if (waypoints.isEmpty()) {
        recordRejection(QStringLiteral("INVALID_COMMAND"), QStringLiteral("executePath requires non-empty waypoints"));
        return false;
    }

    QString errCode;
    QString gateReason;
    if (!checkWriteGate(false, expectedMapVersion, &errCode, &gateReason)) {
        recordRejection(errCode, gateReason);
        return false;
    }

    QJsonObject params;
    params.insert(QStringLiteral("idempotency_key"), SkySentinelBridgeClient::generateIdempotencyKey(QStringLiteral("path")));
    params.insert(QStringLiteral("goal_id"), goalId);
    params.insert(QStringLiteral("path_revision"), pathRevision);
    params.insert(QStringLiteral("expected_map_version"), expectedMapVersion);
    params.insert(QStringLiteral("frame_id"), QStringLiteral("world"));
    params.insert(QStringLiteral("waypoints"), waypoints);

    bridge_->sendRpc(QStringLiteral("motion.execute_path"), params,
                     [this](bool ok, const QJsonObject& result, const QString& code, const QString& msg) {
                         const bool accepted = ok && result.value(QStringLiteral("accepted")).toBool(false);
                         const QString respCode = ok ? result.value(QStringLiteral("error_code")).toString(QStringLiteral("OK")) : code;
                         const QString respMsg = ok ? result.value(QStringLiteral("message")).toString() : msg;
                         recordResult(QStringLiteral("motion.execute_path"), accepted, respCode, respMsg);
                     });
    return true;
}

bool SafetyGatedCommandController::saveMapSnapshot() {
    if (!bridge_ || !bridge_->isConnected()) {
        recordRejection(QStringLiteral("SERVICE_UNAVAILABLE"), QStringLiteral("Bridge is offline"));
        return false;
    }

    QJsonObject params;
    params.insert(QStringLiteral("idempotency_key"), SkySentinelBridgeClient::generateIdempotencyKey(QStringLiteral("snap")));
    bridge_->sendRpc(QStringLiteral("mapping.save_snapshot"), params,
                     [this](bool ok, const QJsonObject& result, const QString& code, const QString& msg) {
                         const bool success = ok && result.value(QStringLiteral("success")).toBool(false);
                         const QString respCode = ok ? result.value(QStringLiteral("error_code")).toString(QStringLiteral("OK")) : code;
                         const QString respMsg = ok ? result.value(QStringLiteral("message")).toString() : msg;
                         if (success) {
                             emit snapshotSaved(result.value(QStringLiteral("snapshot_path")).toString(),
                                                result.value(QStringLiteral("sha256")).toString());
                         }
                         recordResult(QStringLiteral("mapping.save_snapshot"), success, respCode, respMsg);
                     });
    return true;
}

bool SafetyGatedCommandController::attemptDirectMavlinkControl(const QString& actionName) {
    recordRejection(QStringLiteral("REJECTED_READ_ONLY"),
                    QStringLiteral("Direct MAVLink write control '%1' is permanently disabled (Motion is the sole control authority)")
                        .arg(actionName));
    return false;
}

void SafetyGatedCommandController::recordRejection(const QString& errorCode, const QString& reason) {
    lastErrorCode_ = errorCode;
    lastGateReason_ = reason;
    lastCommandMessage_ = reason;
    emit gateFeedbackChanged();
    emit commandRejected(errorCode, reason);
}

void SafetyGatedCommandController::recordResult(const QString& method,
                                                bool accepted,
                                                const QString& errorCode,
                                                const QString& message) {
    lastErrorCode_ = errorCode;
    lastCommandMessage_ = message;
    if (!accepted) {
        lastGateReason_ = QStringLiteral("[%1] %2").arg(errorCode, message);
    } else {
        lastGateReason_.clear();
    }
    emit gateFeedbackChanged();
    emit commandResult(method, accepted, errorCode, message);
}

}  // namespace skysentinel::qgc
