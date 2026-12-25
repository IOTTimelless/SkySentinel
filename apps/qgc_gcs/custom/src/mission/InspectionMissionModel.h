#pragma once

#include <QAbstractListModel>
#include <QJsonObject>
#include <QVector>

#include "safety/SafetyGatedCommandController.h"

namespace skysentinel::qgc {

struct DeviceRecordItem {
    QString deviceId;
    QString deviceType;
    QString lifecycleState;
    QString diagnosticStatus;
    QString anomalyType;
    double confidence = 0.0;
    double obsX = 0.0;
    double obsY = 0.0;
    double obsZ = 0.0;
    int retryCount = 0;
    QString failureReason;
    double durationSec = 0.0;
};

class InspectionMissionModel : public QAbstractListModel {
    Q_OBJECT

    Q_PROPERTY(QString missionId READ missionId NOTIFY summaryChanged)
    Q_PROPERTY(QString missionState READ missionState NOTIFY summaryChanged)
    Q_PROPERTY(int totalDevices READ totalDevices NOTIFY summaryChanged)
    Q_PROPERTY(int completedDevices READ completedDevices NOTIFY summaryChanged)
    Q_PROPERTY(int abnormalDevices READ abnormalDevices NOTIFY summaryChanged)
    Q_PROPERTY(int failedDevices READ failedDevices NOTIFY summaryChanged)
    Q_PROPERTY(int skippedDevices READ skippedDevices NOTIFY summaryChanged)
    Q_PROPERTY(double inspectionDuration READ inspectionDuration NOTIFY summaryChanged)
    Q_PROPERTY(QString reportJsonPath READ reportJsonPath NOTIFY summaryChanged)
    Q_PROPERTY(QString reportMarkdownPath READ reportMarkdownPath NOTIFY summaryChanged)

public:
    enum Roles {
        DeviceIdRole = Qt::UserRole + 1,
        DeviceTypeRole,
        LifecycleStateRole,
        DiagnosticStatusRole,
        AnomalyTypeRole,
        ConfidenceRole,
        ObsXRole,
        ObsYRole,
        ObsZRole,
        RetryCountRole,
        FailureReasonRole,
        DurationSecRole,
    };
    Q_ENUM(Roles)

    explicit InspectionMissionModel(SafetyGatedCommandController* safetyController,
                                    QObject* parent = nullptr);

    int rowCount(const QModelIndex& parent = QModelIndex()) const override;
    QVariant data(const QModelIndex& index, int role = Qt::DisplayRole) const override;
    QHash<int, QByteArray> roleNames() const override;

    QString missionId() const { return missionId_; }
    QString missionState() const { return missionState_; }
    int totalDevices() const { return totalDevices_; }
    int completedDevices() const { return completedDevices_; }
    int abnormalDevices() const { return abnormalDevices_; }
    int failedDevices() const { return failedDevices_; }
    int skippedDevices() const { return skippedDevices_; }
    double inspectionDuration() const { return inspectionDuration_; }
    QString reportJsonPath() const { return reportJsonPath_; }
    QString reportMarkdownPath() const { return reportMarkdownPath_; }

    Q_INVOKABLE bool startMission(const QString& missionId,
                                  const QString& configPath = QString(),
                                  const QString& expectedMapVersion = QString());
    Q_INVOKABLE bool pauseMission();
    Q_INVOKABLE bool resumeMission();
    Q_INVOKABLE bool cancelMission();

    static bool isValidLifecycleState(const QString& state);

public slots:
    void applyMissionSummary(const QJsonObject& params);

signals:
    void summaryChanged();

private:
    SafetyGatedCommandController* safetyController_ = nullptr;
    QString missionId_;
    QString missionState_ = QStringLiteral("IDLE");
    int totalDevices_ = 0;
    int completedDevices_ = 0;
    int abnormalDevices_ = 0;
    int failedDevices_ = 0;
    int skippedDevices_ = 0;
    double inspectionDuration_ = 0.0;
    QString reportJsonPath_;
    QString reportMarkdownPath_;
    QVector<DeviceRecordItem> records_;
};

}  // namespace skysentinel::qgc
