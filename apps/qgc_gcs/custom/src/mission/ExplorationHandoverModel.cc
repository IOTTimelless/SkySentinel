#include "ExplorationHandoverModel.h"

#include <QJsonDocument>

namespace skysentinel::qgc {

ExplorationHandoverModel::ExplorationHandoverModel(SafetyGatedCommandController* safetyController,
                                                   QObject* parent)
    : QObject(parent),
      safetyController_(safetyController) {
    if (safetyController_) {
        connect(safetyController_, &SafetyGatedCommandController::snapshotSaved,
                this, &ExplorationHandoverModel::onSnapshotSaved);
    }
}

QJsonObject ExplorationHandoverModel::parseEmbeddedJson(const QJsonObject& params) {
    if (params.contains(QStringLiteral("raw_json"))) {
        const QJsonValue val = params.value(QStringLiteral("raw_json"));
        if (val.isObject()) {
            return val.toObject();
        }
        if (val.isString()) {
            const QJsonDocument doc = QJsonDocument::fromJson(val.toString().toUtf8());
            if (doc.isObject()) {
                return doc.object();
            }
        }
    }
    return params;
}

void ExplorationHandoverModel::applyExplorationStatus(const QJsonObject& params) {
    const QJsonObject payload = parseEmbeddedJson(params);
    explorationState_ = payload.value(QStringLiteral("state")).toString(explorationState_);
    coveragePercent_ = payload.value(QStringLiteral("coverage_percent")).toDouble(coveragePercent_);
    frontierCount_ = payload.value(QStringLiteral("frontier_count")).toInt(frontierCount_);
    terminationReason_ = payload.value(QStringLiteral("termination_reason")).toString(terminationReason_);
    emit explorationChanged();
}

void ExplorationHandoverModel::applyMapHandover(const QJsonObject& params) {
    const QJsonObject payload = parseEmbeddedJson(params);
    handoverState_ = payload.value(QStringLiteral("state")).toString(
        payload.value(QStringLiteral("status")).toString(handoverState_));
    handoverMapVersion_ = payload.value(QStringLiteral("map_version")).toString(handoverMapVersion_);
    handoverZone_ = payload.value(QStringLiteral("zone")).toString(handoverZone_);
    handoverMinClearanceM_ = payload.value(QStringLiteral("min_clearance_m")).toDouble(handoverMinClearanceM_);
    emit handoverChanged();
}

void ExplorationHandoverModel::onSnapshotSaved(const QString& path, const QString& sha256) {
    lastSnapshotPath_ = path;
    lastSnapshotSha256_ = sha256;
    emit snapshotChanged();
}

bool ExplorationHandoverModel::startExploration() {
    return safetyController_ && safetyController_->sendExplorationCommand(QStringLiteral("START"));
}

bool ExplorationHandoverModel::cancelExploration() {
    return safetyController_ && safetyController_->sendExplorationCommand(QStringLiteral("CANCEL"));
}

bool ExplorationHandoverModel::releaseExploration() {
    return safetyController_ && safetyController_->sendExplorationCommand(QStringLiteral("RELEASE"));
}

bool ExplorationHandoverModel::saveSnapshot() {
    return safetyController_ && safetyController_->saveMapSnapshot();
}

bool ExplorationHandoverModel::validateZoneIsolation(const QString& targetZone,
                                                     const QString& mapZone,
                                                     const QString& mapRevision) {
    const QString tz = targetZone.trimmed().toUpper();
    const QString mz = mapZone.trimmed().toUpper();
    if (tz.isEmpty() || mz.isEmpty() || mapRevision.trimmed().isEmpty()) {
        zoneIsolationError_ = QStringLiteral("Zone isolation check failed: targetZone, mapZone, and mapRevision are required");
        emit zoneIsolationChanged();
        return false;
    }
    if (tz != mz) {
        zoneIsolationError_ = QStringLiteral("Zone isolation violation: cannot use %1 map (%2) for %3 mission")
                                  .arg(mz, mapRevision, tz);
        emit zoneIsolationChanged();
        return false;
    }
    zoneIsolationError_.clear();
    emit zoneIsolationChanged();
    return true;
}

}  // namespace skysentinel::qgc
