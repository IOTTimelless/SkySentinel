#include <QJsonArray>
#include <QJsonObject>
#include <QQmlComponent>
#include <QQmlEngine>
#include <QtQml>
#include <QtTest>

#include "bridge/SkySentinelBridgeClient.h"
#include "map/LocalEnuMapItem.h"
#include "mission/ExplorationHandoverModel.h"
#include "mission/InspectionMissionModel.h"
#include "perception/PerceptionArchiveStore.h"
#include "safety/SafetyGatedCommandController.h"
#include "vehicle/SkySentinelVehicle.h"

using namespace skysentinel::qgc;

class TestMissionAndQml : public QObject {
    Q_OBJECT
private slots:
    void testInspectionMissionModelSummaryAndTenStates() {
        SkySentinelBridgeClient bridge;
        SkySentinelVehicle vehicle;
        SafetyGatedCommandController safety(&bridge, &vehicle);
        InspectionMissionModel model(&safety);

        QVERIFY(InspectionMissionModel::isValidLifecycleState(QStringLiteral("PENDING")));
        QVERIFY(InspectionMissionModel::isValidLifecycleState(QStringLiteral("NAVIGATING")));
        QVERIFY(InspectionMissionModel::isValidLifecycleState(QStringLiteral("ARRIVED")));
        QVERIFY(InspectionMissionModel::isValidLifecycleState(QStringLiteral("ALIGNING")));
        QVERIFY(InspectionMissionModel::isValidLifecycleState(QStringLiteral("CAPTURING")));
        QVERIFY(InspectionMissionModel::isValidLifecycleState(QStringLiteral("PERCEIVING")));
        QVERIFY(InspectionMissionModel::isValidLifecycleState(QStringLiteral("EVALUATING")));
        QVERIFY(InspectionMissionModel::isValidLifecycleState(QStringLiteral("COMPLETED")));
        QVERIFY(InspectionMissionModel::isValidLifecycleState(QStringLiteral("SKIPPED")));
        QVERIFY(InspectionMissionModel::isValidLifecycleState(QStringLiteral("ABORTED")));
        QVERIFY(!InspectionMissionModel::isValidLifecycleState(QStringLiteral("NON_EXISTENT")));

        QJsonObject rec1;
        rec1.insert(QStringLiteral("device_id"), QStringLiteral("gauge_01"));
        rec1.insert(QStringLiteral("device_type"), QStringLiteral("gauge"));
        rec1.insert(QStringLiteral("lifecycle_state"), QStringLiteral("COMPLETED"));
        QJsonObject perc1;
        perc1.insert(QStringLiteral("diagnostic_status"), QStringLiteral("ANOMALY_SUSPECTED"));
        perc1.insert(QStringLiteral("anomaly_type"), QStringLiteral("GAUGE_OVERPRESSURE"));
        perc1.insert(QStringLiteral("confidence"), 0.88);
        rec1.insert(QStringLiteral("perception"), perc1);

        QJsonArray records;
        records.append(rec1);

        QJsonObject summary;
        summary.insert(QStringLiteral("mission_id"), QStringLiteral("zone_c_run_01"));
        summary.insert(QStringLiteral("mission_state"), QStringLiteral("INSPECTING"));
        summary.insert(QStringLiteral("total_devices"), 3);
        summary.insert(QStringLiteral("completed_devices"), 1);
        summary.insert(QStringLiteral("abnormal_devices"), 1);
        summary.insert(QStringLiteral("records"), records);

        model.applyMissionSummary(summary);
        QCOMPARE(model.missionId(), QStringLiteral("zone_c_run_01"));
        QCOMPARE(model.missionState(), QStringLiteral("INSPECTING"));
        QCOMPARE(model.totalDevices(), 3);
        QCOMPARE(model.completedDevices(), 1);
        QCOMPARE(model.abnormalDevices(), 1);
        QCOMPARE(model.rowCount(), 1);
        QCOMPARE(model.data(model.index(0, 0), InspectionMissionModel::DeviceIdRole).toString(), QStringLiteral("gauge_01"));
        QCOMPARE(model.data(model.index(0, 0), InspectionMissionModel::AnomalyTypeRole).toString(), QStringLiteral("GAUGE_OVERPRESSURE"));
    }

    void testHudQmlComponentsCompileAndInstantiate() {
        qmlRegisterType<LocalEnuMapItem>("SkySentinel.Map", 1, 0, "LocalEnuMapItem");

        QQmlEngine engine;
        const QString resDir = QStringLiteral(SKYSENTINEL_CUSTOM_RES_DIR);
        engine.addImportPath(resDir);

        auto loadComponent = [&](const QString& qmlFile) -> QQmlComponent* {
            auto* comp = new QQmlComponent(&engine, QUrl::fromLocalFile(resDir + QLatin1Char('/') + qmlFile));
            if (comp->isError()) {
                qWarning() << "QML errors in" << qmlFile << comp->errors();
            }
            return comp;
        };

        std::unique_ptr<QQmlComponent> themeComp(loadComponent(QStringLiteral("SkySentinelTheme.qml")));
        QVERIFY2(themeComp->status() == QQmlComponent::Ready, qPrintable(themeComp->errorString()));
        std::unique_ptr<QObject> themeObj(themeComp->create());
        QVERIFY(themeObj != nullptr);

        SkySentinelBridgeClient bridge;
        SkySentinelVehicle vehicle;
        SafetyGatedCommandController safety(&bridge, &vehicle);
        InspectionMissionModel mission(&safety);
        ExplorationHandoverModel exploration(&safety);
        PerceptionArchiveStore archive;

        // Instantiate TopSafetyBar.qml
        {
            std::unique_ptr<QQmlComponent> comp(loadComponent(QStringLiteral("TopSafetyBar.qml")));
            QVERIFY2(comp->status() == QQmlComponent::Ready, qPrintable(comp->errorString()));
            QVariantMap props{
                {QStringLiteral("bridgeClient"), QVariant::fromValue(&bridge)},
                {QStringLiteral("vehicle"), QVariant::fromValue(&vehicle)},
                {QStringLiteral("safetyController"), QVariant::fromValue(&safety)},
                {QStringLiteral("theme"), QVariant::fromValue(themeObj.get())},
            };
            std::unique_ptr<QObject> obj(comp->createWithInitialProperties(props));
            QVERIFY(obj != nullptr);
        }

        // Instantiate PipVideoOverlay.qml
        {
            std::unique_ptr<QQmlComponent> comp(loadComponent(QStringLiteral("PipVideoOverlay.qml")));
            QVERIFY2(comp->status() == QQmlComponent::Ready, qPrintable(comp->errorString()));
            QVariantMap props{
                {QStringLiteral("bridgeClient"), QVariant::fromValue(&bridge)},
                {QStringLiteral("theme"), QVariant::fromValue(themeObj.get())},
            };
            std::unique_ptr<QObject> obj(comp->createWithInitialProperties(props));
            QVERIFY(obj != nullptr);
        }

        // Instantiate RightMissionDrawer.qml
        {
            std::unique_ptr<QQmlComponent> comp(loadComponent(QStringLiteral("RightMissionDrawer.qml")));
            QVERIFY2(comp->status() == QQmlComponent::Ready, qPrintable(comp->errorString()));
            QVariantMap props{
                {QStringLiteral("missionModel"), QVariant::fromValue(&mission)},
                {QStringLiteral("explorationModel"), QVariant::fromValue(&exploration)},
                {QStringLiteral("archiveStore"), QVariant::fromValue(&archive)},
                {QStringLiteral("safetyController"), QVariant::fromValue(&safety)},
                {QStringLiteral("theme"), QVariant::fromValue(themeObj.get())},
            };
            std::unique_ptr<QObject> obj(comp->createWithInitialProperties(props));
            QVERIFY(obj != nullptr);
        }

        // Instantiate BottomAbortEventBar.qml
        {
            std::unique_ptr<QQmlComponent> comp(loadComponent(QStringLiteral("BottomAbortEventBar.qml")));
            QVERIFY2(comp->status() == QQmlComponent::Ready, qPrintable(comp->errorString()));
            QVariantMap props{
                {QStringLiteral("vehicle"), QVariant::fromValue(&vehicle)},
                {QStringLiteral("safetyController"), QVariant::fromValue(&safety)},
                {QStringLiteral("theme"), QVariant::fromValue(themeObj.get())},
            };
            std::unique_ptr<QObject> obj(comp->createWithInitialProperties(props));
            QVERIFY(obj != nullptr);
        }
    }
};

QTEST_MAIN(TestMissionAndQml)
#include "test_mission_and_qml.moc"
