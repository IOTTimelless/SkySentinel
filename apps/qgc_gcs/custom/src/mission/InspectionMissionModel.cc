#include "InspectionMissionModel.h"

#include <QJsonArray>
#include <QSet>

namespace skysentinel::qgc {

InspectionMissionModel::InspectionMissionModel(SafetyGatedCommandController* safetyController,
                                               QObject* parent)
    : QAbstractListModel(parent),
      safetyController_(safetyController) {}

int InspectionMissionModel::rowCount(const QModelIndex& parent) const {
    return parent.isValid() ? 0 : records_.size();
}

QVariant InspectionMissionModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid() || index.row() < 0 || index.row() >= records_.size()) {
        return {};
    }
    const auto& r = records_.at(index.row());
    switch (role) {
        case DeviceIdRole: return r.deviceId;
        case DeviceTypeRole: return r.deviceType;
        case LifecycleStateRole: return r.lifecycleState;
        case DiagnosticStatusRole: return r.diagnosticStatus;
        case AnomalyTypeRole: return r.anomalyType;
        case ConfidenceRole: return r.confidence;
        case ObsXRole: return r.obsX;
        case ObsYRole: return r.obsY;
        case ObsZRole: return r.obsZ;
        case RetryCountRole: return r.retryCount;
        case FailureReasonRole: return r.failureReason;
        case DurationSecRole: return r.durationSec;
        default: return {};
    }
}

QHash<int, QByteArray> InspectionMissionModel::roleNames() const {
    return {
        {DeviceIdRole, "deviceId"},
        {DeviceTypeRole, "deviceType"},
        {LifecycleStateRole, "lifecycleState"},
        {DiagnosticStatusRole, "diagnosticStatus"},
        {AnomalyTypeRole, "anomalyType"},
        {ConfidenceRole, "confidence"},
        {ObsXRole, "obsX"},
        {ObsYRole, "obsY"},
        {ObsZRole, "obsZ"},
        {RetryCountRole, "retryCount"},
        {FailureReasonRole, "failureReason"},
        {DurationSecRole, "durationSec"},
    };
}

bool InspectionMissionModel::isValidLifecycleState(const QString& state) {
    static const QSet<QString> kStates = {
        QStringLiteral("PENDING"),
        QStringLiteral("NAVIGATING"),
        QStringLiteral("ARRIVED"),
        QStringLiteral("ALIGNING"),
        QStringLiteral("CAPTURING"),
        QStringLiteral("PERCEIVING"),
        QStringLiteral("EVALUATING"),
        QStringLiteral("COMPLETED"),
        QStringLiteral("SKIPPED"),
        QStringLiteral("ABORTED"),
        QStringLiteral("FAILED"),
    };
    return kStates.contains(state);
}

void InspectionMissionModel::applyMissionSummary(const QJsonObject& params) {
    missionId_ = params.value(QStringLiteral("mission_id")).toString();
    missionState_ = params.value(QStringLiteral("mission_state")).toString(QStringLiteral("IDLE"));
    totalDevices_ = params.value(QStringLiteral("total_devices")).toInt(0);
    completedDevices_ = params.value(QStringLiteral("completed_devices")).toInt(0);
    abnormalDevices_ = params.value(QStringLiteral("abnormal_devices")).toInt(0);
    failedDevices_ = params.value(QStringLiteral("failed_devices")).toInt(0);
    skippedDevices_ = params.value(QStringLiteral("skipped_devices")).toInt(0);
    inspectionDuration_ = params.value(QStringLiteral("inspection_duration")).toDouble(0.0);
    reportJsonPath_ = params.value(QStringLiteral("report_json_path")).toString();
    reportMarkdownPath_ = params.value(QStringLiteral("report_markdown_path")).toString();

    const QJsonArray arr = params.value(QStringLiteral("records")).toArray();
    QVector<DeviceRecordItem> nextRecords;
    nextRecords.reserve(arr.size());
    for (const auto& val : arr) {
        const QJsonObject obj = val.toObject();
        const QJsonObject obs = obj.value(QStringLiteral("observation_pose")).toObject();
        const QJsonObject pos = obs.value(QStringLiteral("position")).toObject();
        const QJsonObject perc = obj.value(QStringLiteral("perception")).toObject();

        DeviceRecordItem item;
        item.deviceId = obj.value(QStringLiteral("device_id")).toString();
        item.deviceType = obj.value(QStringLiteral("device_type")).toString();
        item.lifecycleState = obj.value(QStringLiteral("lifecycle_state")).toString(QStringLiteral("PENDING"));
        item.diagnosticStatus = perc.value(QStringLiteral("diagnostic_status")).toString(QStringLiteral("UNKNOWN"));
        item.anomalyType = perc.value(QStringLiteral("anomaly_type")).toString(QStringLiteral("NONE"));
        item.confidence = perc.value(QStringLiteral("confidence")).toDouble(0.0);
        item.obsX = pos.value(QStringLiteral("x")).toDouble(0.0);
        item.obsY = pos.value(QStringLiteral("y")).toDouble(0.0);
        item.obsZ = pos.value(QStringLiteral("z")).toDouble(0.0);
        item.retryCount = obj.value(QStringLiteral("retry_count")).toInt(0);
        item.failureReason = obj.value(QStringLiteral("failure_reason")).toString();
        item.durationSec = obj.value(QStringLiteral("duration_sec")).toDouble(0.0);
        nextRecords.append(item);
    }

    beginResetModel();
    records_ = std::move(nextRecords);
    endResetModel();
    emit summaryChanged();
}

bool InspectionMissionModel::startMission(const QString& missionId,
                                          const QString& configPath,
                                          const QString& expectedMapVersion) {
    if (!safetyController_) return false;
    return safetyController_->triggerMission(QStringLiteral("START"), missionId, configPath, expectedMapVersion);
}

bool InspectionMissionModel::pauseMission() {
    if (!safetyController_) return false;
    return safetyController_->triggerMission(QStringLiteral("PAUSE"), missionId_);
}

bool InspectionMissionModel::resumeMission() {
    if (!safetyController_) return false;
    return safetyController_->triggerMission(QStringLiteral("RESUME"), missionId_);
}

bool InspectionMissionModel::cancelMission() {
    if (!safetyController_) return false;
    return safetyController_->triggerMission(QStringLiteral("CANCEL"), missionId_);
}

}  // namespace skysentinel::qgc
