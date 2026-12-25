#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>
#include <QtTest>

#include "mission/ExplorationHandoverModel.h"
#include "perception/PerceptionArchiveStore.h"

using namespace skysentinel::qgc;

class TestPerceptionArchive : public QObject {
    Q_OBJECT
private slots:
    void testSqliteArchiveSha256ReviewAndExports() {
        QTemporaryDir tmp;
        QVERIFY(tmp.isValid());

        // Create a dummy evidence image to verify real SHA-256 hashing
        const QString imgPath = tmp.filePath(QStringLiteral("valve_01.jpg"));
        QFile imgFile(imgPath);
        QVERIFY(imgFile.open(QIODevice::WriteOnly));
        imgFile.write("skysentinel-mock-image-bytes");
        imgFile.close();

        const QString expectedSha = PerceptionArchiveStore::computeFileSha256(imgPath);
        QCOMPARE(expectedSha.size(), 64);

        PerceptionArchiveStore store;
        QVERIFY(store.openDatabase(tmp.filePath(QStringLiteral("qgc_archive.db"))));
        QVERIFY(store.isOpen());

        QJsonObject perc;
        perc.insert(QStringLiteral("inspection_id"), QStringLiteral("insp-001"));
        perc.insert(QStringLiteral("mission_id"), QStringLiteral("zone_c_m1"));
        perc.insert(QStringLiteral("device_id"), QStringLiteral("valve_01"));
        perc.insert(QStringLiteral("device_type"), QStringLiteral("valve"));
        perc.insert(QStringLiteral("detection_status"), QStringLiteral("DETECTED"));
        perc.insert(QStringLiteral("device_state"), QStringLiteral("ABNORMAL"));
        perc.insert(QStringLiteral("anomaly_type"), QStringLiteral("VALVE_LEAK"));
        perc.insert(QStringLiteral("diagnostic_status"), QStringLiteral("ANOMALY_SUSPECTED"));
        perc.insert(QStringLiteral("confidence"), 0.92);
        perc.insert(QStringLiteral("image_path"), imgPath);
        perc.insert(QStringLiteral("diagnostic_message"), QStringLiteral("Suspected valve leak detected"));

        QVERIFY(store.recordPerceptionResult(perc));
        QCOMPARE(store.totalRecordCount(), 1);
        QCOMPARE(store.anomalyCount(), 1);

        const QVariantMap first = store.recentRecords().first().toMap();
        QCOMPARE(first.value(QStringLiteral("image_sha256")).toString(), expectedSha);
        QCOMPARE(first.value(QStringLiteral("review_status")).toString(), QStringLiteral("UNREVIEWED"));

        // Invalid review status rejected
        QCOMPARE(store.updateReviewStatus(QStringLiteral("insp-001"), QStringLiteral("BOGUS")), false);

        // Valid review status persisted
        QVERIFY(store.updateReviewStatus(QStringLiteral("insp-001"),
                                         QStringLiteral("CONFIRMED_ANOMALY"),
                                         QStringLiteral("Verified by operator")));
        QCOMPARE(store.recentRecords().first().toMap().value(QStringLiteral("review_status")).toString(),
                 QStringLiteral("CONFIRMED_ANOMALY"));

        // Export JSON report
        const QString jsonReport = tmp.filePath(QStringLiteral("report.json"));
        QVERIFY(store.exportJsonReport(jsonReport, QStringLiteral("zone_c_m1")));
        QFile jf(jsonReport);
        QVERIFY(jf.open(QIODevice::ReadOnly));
        const QJsonObject jroot = QJsonDocument::fromJson(jf.readAll()).object();
        QCOMPARE(jroot.value(QStringLiteral("record_count")).toInt(), 1);

        // Export HTML report
        const QString htmlReport = tmp.filePath(QStringLiteral("report.html"));
        QVERIFY(store.exportHtmlReport(htmlReport, QStringLiteral("zone_c_m1")));
        QFile hf(htmlReport);
        QVERIFY(hf.open(QIODevice::ReadOnly));
        const QString htmlText = QString::fromUtf8(hf.readAll());
        QVERIFY(htmlText.contains(QStringLiteral("VALVE_LEAK")));
        QVERIFY(htmlText.contains(QStringLiteral("CONFIRMED_ANOMALY")));
    }

    void testZoneIsolationCheckRejectsZoneAMapForZoneC() {
        ExplorationHandoverModel exp(nullptr);
        QCOMPARE(exp.validateZoneIsolation(QStringLiteral("ZONE_C"), QStringLiteral("ZONE_A"), QStringLiteral("map_a_v1")), false);
        QVERIFY(!exp.zoneIsolationError().isEmpty());

        QCOMPARE(exp.validateZoneIsolation(QStringLiteral("ZONE_C"), QStringLiteral("ZONE_C"), QStringLiteral("map_c_v2")), true);
        QVERIFY(exp.zoneIsolationError().isEmpty());
    }
};

QTEST_MAIN(TestPerceptionArchive)
#include "test_perception_archive.moc"
