#pragma once

#include <QJsonObject>
#include <QObject>
#include <QString>

#include "safety/SafetyGatedCommandController.h"

namespace skysentinel::qgc {

class ExplorationHandoverModel : public QObject {
    Q_OBJECT

    Q_PROPERTY(QString explorationState READ explorationState NOTIFY explorationChanged)
    Q_PROPERTY(double coveragePercent READ coveragePercent NOTIFY explorationChanged)
    Q_PROPERTY(int frontierCount READ frontierCount NOTIFY explorationChanged)
    Q_PROPERTY(QString terminationReason READ terminationReason NOTIFY explorationChanged)

    Q_PROPERTY(QString handoverState READ handoverState NOTIFY handoverChanged)
    Q_PROPERTY(QString handoverMapVersion READ handoverMapVersion NOTIFY handoverChanged)
    Q_PROPERTY(QString handoverZone READ handoverZone NOTIFY handoverChanged)
    Q_PROPERTY(double handoverMinClearanceM READ handoverMinClearanceM NOTIFY handoverChanged)

    Q_PROPERTY(QString lastSnapshotPath READ lastSnapshotPath NOTIFY snapshotChanged)
    Q_PROPERTY(QString lastSnapshotSha256 READ lastSnapshotSha256 NOTIFY snapshotChanged)
    Q_PROPERTY(QString zoneIsolationError READ zoneIsolationError NOTIFY zoneIsolationChanged)

public:
    explicit ExplorationHandoverModel(SafetyGatedCommandController* safetyController,
                                      QObject* parent = nullptr);

    QString explorationState() const { return explorationState_; }
    double coveragePercent() const { return coveragePercent_; }
    int frontierCount() const { return frontierCount_; }
    QString terminationReason() const { return terminationReason_; }

    QString handoverState() const { return handoverState_; }
    QString handoverMapVersion() const { return handoverMapVersion_; }
    QString handoverZone() const { return handoverZone_; }
    double handoverMinClearanceM() const { return handoverMinClearanceM_; }

    QString lastSnapshotPath() const { return lastSnapshotPath_; }
    QString lastSnapshotSha256() const { return lastSnapshotSha256_; }
    QString zoneIsolationError() const { return zoneIsolationError_; }

    Q_INVOKABLE bool startExploration();
    Q_INVOKABLE bool cancelExploration();
    Q_INVOKABLE bool releaseExploration();
    Q_INVOKABLE bool saveSnapshot();

    // Enforces Zone A / Zone C binding isolation: Zone A map MUST NOT be used for Zone C inspection!
    Q_INVOKABLE bool validateZoneIsolation(const QString& targetZone,
                                           const QString& mapZone,
                                           const QString& mapRevision);

public slots:
    void applyExplorationStatus(const QJsonObject& params);
    void applyMapHandover(const QJsonObject& params);
    void onSnapshotSaved(const QString& path, const QString& sha256);

signals:
    void explorationChanged();
    void handoverChanged();
    void snapshotChanged();
    void zoneIsolationChanged();

private:
    static QJsonObject parseEmbeddedJson(const QJsonObject& params);

    SafetyGatedCommandController* safetyController_ = nullptr;
    QString explorationState_ = QStringLiteral("IDLE");
    double coveragePercent_ = 0.0;
    int frontierCount_ = 0;
    QString terminationReason_;

    QString handoverState_ = QStringLiteral("NONE");
    QString handoverMapVersion_;
    QString handoverZone_;
    double handoverMinClearanceM_ = 0.0;

    QString lastSnapshotPath_;
    QString lastSnapshotSha256_;
    QString zoneIsolationError_;
};

}  // namespace skysentinel::qgc
