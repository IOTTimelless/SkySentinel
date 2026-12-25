#include <QImage>
#include <QJsonArray>
#include <QJsonObject>
#include <QPainter>
#include <QtTest>

#include "map/LocalEnuMapItem.h"

using namespace skysentinel::qgc;

class TestLocalEnuMap : public QObject {
    Q_OBJECT
private slots:
    void testWorldScreenRoundtripAndZoom() {
        LocalEnuMapItem item;
        item.setWidth(800.0);
        item.setHeight(600.0);
        item.setCenterX(2.5);
        item.setCenterY(-1.0);
        item.setPixelsPerMeter(40.0);

        const QPointF s = item.worldToScreen(5.5, 2.0);
        QCOMPARE(s.x(), 400.0 + 3.0 * 40.0);
        QCOMPARE(s.y(), 300.0 - 3.0 * 40.0);

        const QPointF w = item.screenToWorld(s.x(), s.y());
        QVERIFY(qAbs(w.x() - 5.5) < 1e-6);
        QVERIFY(qAbs(w.y() - 2.0) < 1e-6);
    }

    void testOccupancyGridThreeStatesAndDeviceHitTest() {
        LocalEnuMapItem item;
        item.setWidth(640.0);
        item.setHeight(480.0);
        item.setFollowDrone(false);
        item.setCenterX(0.0);
        item.setCenterY(0.0);
        item.setPixelsPerMeter(50.0);

        QJsonObject slice;
        slice.insert(QStringLiteral("map_version"), QStringLiteral("zone_c_v3"));
        slice.insert(QStringLiteral("resolution_m"), 0.5);
        slice.insert(QStringLiteral("width"), 3);
        slice.insert(QStringLiteral("height"), 1);
        QJsonArray cells;
        cells.append(-1);
        cells.append(0);
        cells.append(100);
        slice.insert(QStringLiteral("cells"), cells);
        item.applyMapSlice(slice);

        QCOMPARE(item.mapVersion(), QStringLiteral("zone_c_v3"));
        QCOMPARE(item.gridWidth(), 3);
        QCOMPARE(item.gridHeight(), 1);
        QVERIFY(!item.gridImage().isNull());
        QVERIFY(item.gridImage().pixel(0, 0) != item.gridImage().pixel(1, 0));
        QVERIFY(item.gridImage().pixel(1, 0) != item.gridImage().pixel(2, 0));

        QVector<MapDeviceMarker> markers;
        markers.append(MapDeviceMarker{QStringLiteral("valve_01"), QStringLiteral("valve"),
                                       QStringLiteral("COMPLETED"), QStringLiteral("NORMAL"), 1.0, 2.0});
        item.setDeviceMarkers(markers);

        const QPointF screenPt = item.worldToScreen(1.0, 2.0);
        QCOMPARE(item.hitTestDevice(screenPt.x() + 3.0, screenPt.y() - 2.0), QStringLiteral("valve_01"));
        QCOMPARE(item.hitTestDevice(0.0, 0.0), QString());

        // Smoke-test offscreen paint
        QImage canvas(640, 480, QImage::Format_ARGB32);
        QPainter painter(&canvas);
        item.paint(&painter);
    }

    void testGtOverlayDefaultOffAndStrictlyIsolatedFromDronePose() {
        LocalEnuMapItem item;
        item.setWidth(640.0);
        item.setHeight(480.0);

        // Default OFF
        QCOMPARE(item.gtOverlayEnabled(), false);

        item.setDronePose(1.5, 2.5, 1.2, 0.5);
        QCOMPARE(item.droneX(), 1.5);
        QCOMPARE(item.droneY(), 2.5);

        QJsonObject gt;
        gt.insert(QStringLiteral("evaluation_only"), true);
        QJsonObject pose;
        QJsonObject pos;
        pos.insert(QStringLiteral("x"), 99.0);
        pos.insert(QStringLiteral("y"), -88.0);
        pose.insert(QStringLiteral("position"), pos);
        gt.insert(QStringLiteral("pose"), pose);

        // While OFF, GT pose is ignored
        item.appendGtEvaluationPose(gt);
        QCOMPARE(item.gtTrailCount(), 0);
        QCOMPARE(item.droneX(), 1.5);
        QCOMPARE(item.droneY(), 2.5);

        // When enabled, GT trail records it, but primary drone pose MUST NOT change
        item.setGtOverlayEnabled(true);
        item.appendGtEvaluationPose(gt);
        QCOMPARE(item.gtTrailCount(), 1);
        QCOMPARE(item.droneX(), 1.5);
        QCOMPARE(item.droneY(), 2.5);
    }
};

QTEST_MAIN(TestLocalEnuMap)
#include "test_local_enu_map.moc"
