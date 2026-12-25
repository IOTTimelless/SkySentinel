#include "PerceptionArchiveStore.h"

#include <QCryptographicHash>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSet>
#include <QSqlError>
#include <QSqlQuery>
#include <QTextStream>
#include <QUuid>
#include <QVariantMap>

namespace skysentinel::qgc {

PerceptionArchiveStore::PerceptionArchiveStore(QObject* parent)
    : QObject(parent),
      connectionName_(QStringLiteral("skysentinel_qgc_archive_%1")
                          .arg(QUuid::createUuid().toString(QUuid::WithoutBraces))) {}

PerceptionArchiveStore::~PerceptionArchiveStore() {
    closeDatabase();
}

bool PerceptionArchiveStore::isOpen() const {
    if (!QSqlDatabase::contains(connectionName_)) {
        return false;
    }
    return QSqlDatabase::database(connectionName_, false).isOpen();
}

bool PerceptionArchiveStore::openDatabase(const QString& dbPath) {
    closeDatabase();

    if (dbPath != QLatin1String(":memory:")) {
        QFileInfo fi(dbPath);
        QDir().mkpath(fi.absolutePath());
    }

    QSqlDatabase db = QSqlDatabase::addDatabase(QStringLiteral("QSQLITE"), connectionName_);
    db.setDatabaseName(dbPath);
    if (!db.open()) {
        emit archiveError(QStringLiteral("Failed to open SQLite archive '%1': %2").arg(dbPath, db.lastError().text()));
        return false;
    }

    databasePath_ = dbPath;
    if (!ensureSchema()) {
        closeDatabase();
        return false;
    }

    refreshCache();
    emit databaseChanged();
    return true;
}

void PerceptionArchiveStore::closeDatabase() {
    if (QSqlDatabase::contains(connectionName_)) {
        {
            QSqlDatabase db = QSqlDatabase::database(connectionName_, false);
            if (db.isOpen()) {
                db.close();
            }
        }
        QSqlDatabase::removeDatabase(connectionName_);
    }
}

bool PerceptionArchiveStore::ensureSchema() {
    QSqlDatabase db = QSqlDatabase::database(connectionName_, false);
    QSqlQuery q(db);
    const QString ddl = QStringLiteral(
        "CREATE TABLE IF NOT EXISTS perception_archive ("
        "  inspection_id TEXT PRIMARY KEY,"
        "  mission_id TEXT,"
        "  device_id TEXT,"
        "  device_type TEXT,"
        "  detection_status TEXT,"
        "  device_state TEXT,"
        "  anomaly_type TEXT,"
        "  diagnostic_status TEXT,"
        "  confidence REAL,"
        "  estimated_reading REAL,"
        "  image_path TEXT,"
        "  image_sha256 TEXT,"
        "  annotated_image_path TEXT,"
        "  annotated_sha256 TEXT,"
        "  diagnostic_message TEXT,"
        "  review_status TEXT NOT NULL DEFAULT 'UNREVIEWED',"
        "  reviewer_note TEXT,"
        "  created_utc_ms INTEGER NOT NULL"
        ")");
    if (!q.exec(ddl)) {
        emit archiveError(QStringLiteral("Failed to initialize SQLite schema: %1").arg(q.lastError().text()));
        return false;
    }
    return true;
}

QString PerceptionArchiveStore::computeFileSha256(const QString& filePath) {
    if (filePath.isEmpty()) {
        return {};
    }
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        return {};
    }
    QCryptographicHash hash(QCryptographicHash::Sha256);
    if (!hash.addData(&file)) {
        return {};
    }
    return QString::fromLatin1(hash.result().toHex());
}

bool PerceptionArchiveStore::recordPerceptionResult(const QJsonObject& params) {
    if (!isOpen()) {
        emit archiveError(QStringLiteral("Archive database is not open"));
        return false;
    }

    QString inspectionId = params.value(QStringLiteral("inspection_id")).toString();
    if (inspectionId.isEmpty()) {
        inspectionId = QStringLiteral("insp-%1").arg(QUuid::createUuid().toString(QUuid::WithoutBraces));
    }

    const QString imagePath = params.value(QStringLiteral("image_path")).toString();
    const QString annotatedPath = params.value(QStringLiteral("annotated_image_path")).toString();
    const QString imageSha = computeFileSha256(imagePath);
    const QString annotatedSha = computeFileSha256(annotatedPath);

    QSqlDatabase db = QSqlDatabase::database(connectionName_, false);
    QSqlQuery q(db);
    q.prepare(QStringLiteral(
        "INSERT OR REPLACE INTO perception_archive ("
        "  inspection_id, mission_id, device_id, device_type, detection_status,"
        "  device_state, anomaly_type, diagnostic_status, confidence, estimated_reading,"
        "  image_path, image_sha256, annotated_image_path, annotated_sha256,"
        "  diagnostic_message, review_status, reviewer_note, created_utc_ms"
        ") VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)"));

    q.addBindValue(inspectionId);
    q.addBindValue(params.value(QStringLiteral("mission_id")).toString());
    q.addBindValue(params.value(QStringLiteral("device_id")).toString());
    q.addBindValue(params.value(QStringLiteral("device_type")).toString(QStringLiteral("unknown")));
    q.addBindValue(params.value(QStringLiteral("detection_status")).toString(QStringLiteral("NOT_DETECTED")));
    q.addBindValue(params.value(QStringLiteral("device_state")).toString(QStringLiteral("UNKNOWN")));
    q.addBindValue(params.value(QStringLiteral("anomaly_type")).toString(QStringLiteral("NONE")));
    q.addBindValue(params.value(QStringLiteral("diagnostic_status")).toString(QStringLiteral("UNKNOWN")));
    q.addBindValue(params.value(QStringLiteral("confidence")).toDouble(0.0));
    const QJsonValue readingVal = params.value(QStringLiteral("estimated_reading"));
    q.addBindValue(readingVal.isDouble() ? QVariant(readingVal.toDouble()) : QVariant());
    q.addBindValue(imagePath);
    q.addBindValue(imageSha);
    q.addBindValue(annotatedPath);
    q.addBindValue(annotatedSha);
    q.addBindValue(params.value(QStringLiteral("diagnostic_message")).toString());
    q.addBindValue(QStringLiteral("UNREVIEWED"));
    q.addBindValue(QString());
    q.addBindValue(QDateTime::currentMSecsSinceEpoch());

    if (!q.exec()) {
        emit archiveError(QStringLiteral("Failed to archive perception result: %1").arg(q.lastError().text()));
        return false;
    }

    refreshCache();
    return true;
}

bool PerceptionArchiveStore::updateReviewStatus(const QString& inspectionId,
                                                const QString& reviewStatus,
                                                const QString& reviewerNote) {
    if (!isOpen()) {
        return false;
    }
    static const QSet<QString> kAllowed = {
        QStringLiteral("UNREVIEWED"),
        QStringLiteral("CONFIRMED_ANOMALY"),
        QStringLiteral("FALSE_POSITIVE"),
        QStringLiteral("NEEDS_REINSPECTION"),
    };
    const QString norm = reviewStatus.trimmed().toUpper();
    if (!kAllowed.contains(norm)) {
        emit archiveError(QStringLiteral("Invalid review status: %1").arg(reviewStatus));
        return false;
    }

    QSqlDatabase db = QSqlDatabase::database(connectionName_, false);
    QSqlQuery q(db);
    q.prepare(QStringLiteral("UPDATE perception_archive SET review_status = ?, reviewer_note = ? WHERE inspection_id = ?"));
    q.addBindValue(norm);
    q.addBindValue(reviewerNote);
    q.addBindValue(inspectionId);
    if (!q.exec() || q.numRowsAffected() == 0) {
        return false;
    }
    refreshCache();
    return true;
}

void PerceptionArchiveStore::refreshCache() {
    if (!isOpen()) {
        return;
    }
    QSqlDatabase db = QSqlDatabase::database(connectionName_, false);
    {
        QSqlQuery q(db);
        if (q.exec(QStringLiteral("SELECT COUNT(*), SUM(CASE WHEN diagnostic_status = 'ANOMALY_SUSPECTED' THEN 1 ELSE 0 END) FROM perception_archive")) && q.next()) {
            totalRecordCount_ = q.value(0).toInt();
            anomalyCount_ = q.value(1).toInt();
        }
    }

    QVariantList rows;
    QSqlQuery q(db);
    q.prepare(QStringLiteral(
        "SELECT inspection_id, mission_id, device_id, device_type, detection_status, "
        "       device_state, anomaly_type, diagnostic_status, confidence, image_path, "
        "       image_sha256, annotated_image_path, annotated_sha256, diagnostic_message, "
        "       review_status, reviewer_note, created_utc_ms "
        "FROM perception_archive ORDER BY created_utc_ms DESC LIMIT 100"));
    if (q.exec()) {
        while (q.next()) {
            QVariantMap m;
            m.insert(QStringLiteral("inspection_id"), q.value(0).toString());
            m.insert(QStringLiteral("mission_id"), q.value(1).toString());
            m.insert(QStringLiteral("device_id"), q.value(2).toString());
            m.insert(QStringLiteral("device_type"), q.value(3).toString());
            m.insert(QStringLiteral("detection_status"), q.value(4).toString());
            m.insert(QStringLiteral("device_state"), q.value(5).toString());
            m.insert(QStringLiteral("anomaly_type"), q.value(6).toString());
            m.insert(QStringLiteral("diagnostic_status"), q.value(7).toString());
            m.insert(QStringLiteral("confidence"), q.value(8).toDouble());
            m.insert(QStringLiteral("image_path"), q.value(9).toString());
            m.insert(QStringLiteral("image_sha256"), q.value(10).toString());
            m.insert(QStringLiteral("annotated_image_path"), q.value(11).toString());
            m.insert(QStringLiteral("annotated_sha256"), q.value(12).toString());
            m.insert(QStringLiteral("diagnostic_message"), q.value(13).toString());
            m.insert(QStringLiteral("review_status"), q.value(14).toString());
            m.insert(QStringLiteral("reviewer_note"), q.value(15).toString());
            m.insert(QStringLiteral("created_utc_ms"), q.value(16).toLongLong());
            rows.append(m);
        }
    }
    recentRecords_ = std::move(rows);
    emit recordsChanged();
}

bool PerceptionArchiveStore::exportJsonReport(const QString& outputPath, const QString& missionId) const {
    if (!isOpen()) {
        return false;
    }
    QSqlDatabase db = QSqlDatabase::database(connectionName_, false);
    QSqlQuery q(db);
    if (missionId.isEmpty()) {
        q.prepare(QStringLiteral("SELECT inspection_id, mission_id, device_id, device_type, diagnostic_status, anomaly_type, confidence, image_path, image_sha256, review_status, reviewer_note, created_utc_ms FROM perception_archive ORDER BY created_utc_ms ASC"));
    } else {
        q.prepare(QStringLiteral("SELECT inspection_id, mission_id, device_id, device_type, diagnostic_status, anomaly_type, confidence, image_path, image_sha256, review_status, reviewer_note, created_utc_ms FROM perception_archive WHERE mission_id = ? ORDER BY created_utc_ms ASC"));
        q.addBindValue(missionId);
    }
    if (!q.exec()) {
        return false;
    }

    QJsonArray arr;
    while (q.next()) {
        QJsonObject obj;
        obj.insert(QStringLiteral("inspection_id"), q.value(0).toString());
        obj.insert(QStringLiteral("mission_id"), q.value(1).toString());
        obj.insert(QStringLiteral("device_id"), q.value(2).toString());
        obj.insert(QStringLiteral("device_type"), q.value(3).toString());
        obj.insert(QStringLiteral("diagnostic_status"), q.value(4).toString());
        obj.insert(QStringLiteral("anomaly_type"), q.value(5).toString());
        obj.insert(QStringLiteral("confidence"), q.value(6).toDouble());
        obj.insert(QStringLiteral("image_path"), q.value(7).toString());
        obj.insert(QStringLiteral("image_sha256"), q.value(8).toString());
        obj.insert(QStringLiteral("review_status"), q.value(9).toString());
        obj.insert(QStringLiteral("reviewer_note"), q.value(10).toString());
        obj.insert(QStringLiteral("created_utc_ms"), q.value(11).toLongLong());
        arr.append(obj);
    }

    QJsonObject root;
    root.insert(QStringLiteral("generator"), QStringLiteral("SkySentinel QGC Desktop GCS"));
    root.insert(QStringLiteral("exported_utc"), QDateTime::currentDateTimeUtc().toString(Qt::ISODate));
    root.insert(QStringLiteral("mission_filter"), missionId);
    root.insert(QStringLiteral("record_count"), arr.size());
    root.insert(QStringLiteral("records"), arr);

    QFileInfo fi(outputPath);
    QDir().mkpath(fi.absolutePath());
    QFile out(outputPath);
    if (!out.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        return false;
    }
    out.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    return true;
}

bool PerceptionArchiveStore::exportHtmlReport(const QString& outputPath, const QString& missionId) const {
    if (!isOpen()) {
        return false;
    }
    QSqlDatabase db = QSqlDatabase::database(connectionName_, false);
    QSqlQuery q(db);
    if (missionId.isEmpty()) {
        q.prepare(QStringLiteral("SELECT inspection_id, mission_id, device_id, device_type, diagnostic_status, anomaly_type, confidence, image_sha256, review_status, reviewer_note FROM perception_archive ORDER BY created_utc_ms ASC"));
    } else {
        q.prepare(QStringLiteral("SELECT inspection_id, mission_id, device_id, device_type, diagnostic_status, anomaly_type, confidence, image_sha256, review_status, reviewer_note FROM perception_archive WHERE mission_id = ? ORDER BY created_utc_ms ASC"));
        q.addBindValue(missionId);
    }
    if (!q.exec()) {
        return false;
    }

    QFileInfo fi(outputPath);
    QDir().mkpath(fi.absolutePath());
    QFile out(outputPath);
    if (!out.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        return false;
    }

    QTextStream ts(&out);
    ts << "<!DOCTYPE html><html lang=\"zh-CN\"><head><meta charset=\"utf-8\">"
       << "<title>SkySentinel QGC Inspection Report</title>"
       << "<style>body{font-family:sans-serif;background:#0e131a;color:#e2e8f0;padding:24px;}"
       << "table{border-collapse:collapse;width:100%;margin-top:16px;}"
       << "th,td{border:1px solid #334155;padding:8px;text-align:left;font-size:13px;}"
       << "th{background:#1e293b;color:#38bdf8;}.anom{color:#f87171;font-weight:bold;}</style></head><body>"
       << "<h1>SkySentinel Industrial Corridor Inspection Report</h1>"
       << "<p>Generated UTC: " << QDateTime::currentDateTimeUtc().toString(Qt::ISODate) << "</p>"
       << "<table><thead><tr><th>Inspection ID</th><th>Mission</th><th>Device</th><th>Type</th>"
       << "<th>Diagnostic</th><th>Anomaly</th><th>Confidence</th><th>SHA-256</th><th>Review</th><th>Note</th></tr></thead><tbody>";

    while (q.next()) {
        const QString diag = q.value(4).toString().toHtmlEscaped();
        const QString cls = (diag == QLatin1String("ANOMALY_SUSPECTED")) ? QStringLiteral(" class=\"anom\"") : QString();
        ts << "<tr>"
           << "<td>" << q.value(0).toString().toHtmlEscaped() << "</td>"
           << "<td>" << q.value(1).toString().toHtmlEscaped() << "</td>"
           << "<td>" << q.value(2).toString().toHtmlEscaped() << "</td>"
           << "<td>" << q.value(3).toString().toHtmlEscaped() << "</td>"
           << "<td" << cls << ">" << diag << "</td>"
           << "<td>" << q.value(5).toString().toHtmlEscaped() << "</td>"
           << "<td>" << QString::number(q.value(6).toDouble(), 'f', 2) << "</td>"
           << "<td><code>" << q.value(7).toString().left(16).toHtmlEscaped() << "</code></td>"
           << "<td>" << q.value(8).toString().toHtmlEscaped() << "</td>"
           << "<td>" << q.value(9).toString().toHtmlEscaped() << "</td>"
           << "</tr>";
    }
    ts << "</tbody></table></body></html>";
    return true;
}

}  // namespace skysentinel::qgc
