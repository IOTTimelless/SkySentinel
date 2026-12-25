#pragma once

#include <QJsonObject>
#include <QObject>
#include <QSqlDatabase>
#include <QVariantList>

namespace skysentinel::qgc {

class PerceptionArchiveStore : public QObject {
    Q_OBJECT

    Q_PROPERTY(QString databasePath READ databasePath NOTIFY databaseChanged)
    Q_PROPERTY(bool isOpen READ isOpen NOTIFY databaseChanged)
    Q_PROPERTY(int totalRecordCount READ totalRecordCount NOTIFY recordsChanged)
    Q_PROPERTY(int anomalyCount READ anomalyCount NOTIFY recordsChanged)
    Q_PROPERTY(QVariantList recentRecords READ recentRecords NOTIFY recordsChanged)

public:
    explicit PerceptionArchiveStore(QObject* parent = nullptr);
    ~PerceptionArchiveStore() override;

    Q_INVOKABLE bool openDatabase(const QString& dbPath);
    void closeDatabase();

    QString databasePath() const { return databasePath_; }
    bool isOpen() const;
    int totalRecordCount() const { return totalRecordCount_; }
    int anomalyCount() const { return anomalyCount_; }
    QVariantList recentRecords() const { return recentRecords_; }

    Q_INVOKABLE bool recordPerceptionResult(const QJsonObject& params);
    Q_INVOKABLE bool updateReviewStatus(const QString& inspectionId,
                                        const QString& reviewStatus,
                                        const QString& reviewerNote = QString());

    Q_INVOKABLE bool exportJsonReport(const QString& outputPath, const QString& missionId = QString()) const;
    Q_INVOKABLE bool exportHtmlReport(const QString& outputPath, const QString& missionId = QString()) const;

    static QString computeFileSha256(const QString& filePath);

signals:
    void databaseChanged();
    void recordsChanged();
    void archiveError(const QString& message);

private:
    bool ensureSchema();
    void refreshCache();

    QString connectionName_;
    QString databasePath_;
    int totalRecordCount_ = 0;
    int anomalyCount_ = 0;
    QVariantList recentRecords_;
};

}  // namespace skysentinel::qgc
