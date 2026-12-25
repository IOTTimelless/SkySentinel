#include <QJsonDocument>
#include <QJsonObject>
#include <QSignalSpy>
#include <QTcpServer>
#include <QTcpSocket>
#include <QtTest>

#include "bridge/SkySentinelBridgeClient.h"
#include "safety/SafetyGatedCommandController.h"
#include "vehicle/SkySentinelVehicle.h"

using namespace skysentinel::qgc;

namespace {

class MockBridgeServer : public QObject {
    Q_OBJECT
public:
    explicit MockBridgeServer(QObject* parent = nullptr) : QObject(parent) {
        connect(&server_, &QTcpServer::newConnection, this, [this]() {
            socket_ = server_.nextPendingConnection();
            connect(socket_, &QTcpSocket::readyRead, this, &MockBridgeServer::onReadyRead);
        });
    }

    bool start() { return server_.listen(QHostAddress::LocalHost, 0); }
    quint16 port() const { return server_.serverPort(); }
    QList<QJsonObject> receivedRequests() const { return requests_; }

private slots:
    void onReadyRead() {
        buf_.append(socket_->readAll());
        int nl = -1;
        while ((nl = buf_.indexOf('\n')) != -1) {
            QByteArray line = buf_.left(nl);
            buf_.remove(0, nl + 1);
            const QJsonObject req = QJsonDocument::fromJson(line).object();
            requests_.append(req);

            const QString method = req.value(QStringLiteral("method")).toString();
            QJsonObject result;
            if (method == QLatin1String("hello")) {
                result.insert(QStringLiteral("protocol_version"), QStringLiteral("skysentinel.qgc.ipc.v1"));
                result.insert(QStringLiteral("bridge_version"), QStringLiteral("mock-0.1"));
                result.insert(QStringLiteral("enable_real_control"), false);
                result.insert(QStringLiteral("gt_overlay_enabled"), false);
            } else if (method == QLatin1String("motion.command")) {
                result.insert(QStringLiteral("error_code"), QStringLiteral("OK"));
                result.insert(QStringLiteral("accepted"), true);
                result.insert(QStringLiteral("motion_state"), QStringLiteral("READY_HOVER"));
                result.insert(QStringLiteral("message"), QStringLiteral("mock accepted"));
            } else {
                result.insert(QStringLiteral("error_code"), QStringLiteral("OK"));
                result.insert(QStringLiteral("accepted"), true);
            }

            QJsonObject resp;
            resp.insert(QStringLiteral("jsonrpc"), QStringLiteral("2.0"));
            resp.insert(QStringLiteral("id"), req.value(QStringLiteral("id")));
            resp.insert(QStringLiteral("result"), result);
            QByteArray out = QJsonDocument(resp).toJson(QJsonDocument::Compact);
            out.append('\n');
            socket_->write(out);
            socket_->flush();
        }
    }

private:
    QTcpServer server_;
    QTcpSocket* socket_ = nullptr;
    QByteArray buf_;
    QList<QJsonObject> requests_;
};

QJsonObject makeMotionStatus(const QString& mode, bool healthOk) {
    QJsonObject obj;
    obj.insert(QStringLiteral("frame_id"), QStringLiteral("world"));
    obj.insert(QStringLiteral("backend_mode"), mode);
    obj.insert(QStringLiteral("motion_state"), QStringLiteral("READY_HOVER"));
    obj.insert(QStringLiteral("abort_phase"), QStringLiteral("NONE"));
    obj.insert(QStringLiteral("health_ok"), healthOk);
    return obj;
}

}  // namespace

class TestSafetyGate : public QObject {
    Q_OBJECT
private slots:
    void testCompileAndRuntimeSafetyInvariants() {
        SkySentinelBridgeClient bridge;
        SkySentinelVehicle vehicle;
        SafetyGatedCommandController ctrl(&bridge, &vehicle);

        QCOMPARE(ctrl.enableRealControl(), false);
        QCOMPARE(ctrl.directMavlinkControlDisabled(), true);
        QCOMPARE(ctrl.attemptDirectMavlinkControl(QStringLiteral("GuidedTakeoff")), false);
        QCOMPARE(ctrl.lastErrorCode(), QStringLiteral("REJECTED_READ_ONLY"));
    }

    void testObserveOnlyAndStaleRejectWriteControl() {
        MockBridgeServer server;
        QVERIFY(server.start());

        SkySentinelBridgeClient bridge;
        bridge.setHost(QStringLiteral("127.0.0.1"));
        bridge.setPort(server.port());
        bridge.connectToBridge();
        QTRY_VERIFY_WITH_TIMEOUT(bridge.isConnected(), 2000);

        SkySentinelVehicle vehicle;
        SafetyGatedCommandController ctrl(&bridge, &vehicle);

        // 1. Stale / no telemetry -> STALE_SOURCE
        QCOMPARE(ctrl.canSendWriteControl(), false);
        QCOMPARE(ctrl.sendMotionCommand(QStringLiteral("HOVER")), false);
        QCOMPARE(ctrl.lastErrorCode(), QStringLiteral("STALE_SOURCE"));

        // 2. OBSERVE_ONLY -> REJECTED_READ_ONLY even for ABORT
        vehicle.applyMotionStatus(makeMotionStatus(QStringLiteral("OBSERVE_ONLY"), true));
        QCOMPARE(ctrl.isReadOnlyMode(), true);
        QCOMPARE(ctrl.canSendWriteControl(), false);
        QCOMPARE(ctrl.canSendAbort(), false);
        QCOMPARE(ctrl.sendMotionCommand(QStringLiteral("HOVER")), false);
        QCOMPARE(ctrl.lastErrorCode(), QStringLiteral("REJECTED_READ_ONLY"));
        QCOMPARE(ctrl.sendMotionCommand(QStringLiteral("ABORT"), 0.0, QStringLiteral("test"), true), false);
        QCOMPARE(ctrl.lastErrorCode(), QStringLiteral("REJECTED_READ_ONLY"));
    }

    void testHoverEnumAcceptedAndHoldRejected() {
        MockBridgeServer server;
        QVERIFY(server.start());

        SkySentinelBridgeClient bridge;
        bridge.setHost(QStringLiteral("127.0.0.1"));
        bridge.setPort(server.port());
        bridge.connectToBridge();
        QTRY_VERIFY_WITH_TIMEOUT(bridge.isConnected(), 2000);

        SkySentinelVehicle vehicle;
        vehicle.applyMotionStatus(makeMotionStatus(QStringLiteral("KINEMATIC"), true));
        SafetyGatedCommandController ctrl(&bridge, &vehicle);

        // Legacy typo "HOLD" MUST be rejected
        QCOMPARE(ctrl.sendMotionCommand(QStringLiteral("HOLD")), false);
        QCOMPARE(ctrl.lastErrorCode(), QStringLiteral("INVALID_COMMAND"));

        // Source-truth "HOVER" MUST be accepted
        QSignalSpy resultSpy(&ctrl, &SafetyGatedCommandController::commandResult);
        QCOMPARE(ctrl.sendMotionCommand(QStringLiteral("HOVER")), true);
        QTRY_COMPARE_WITH_TIMEOUT(resultSpy.count(), 1, 2000);
        QCOMPARE(resultSpy.at(0).at(1).toBool(), true);
    }

    void testAbortTwoStepConfirmationAndUnhealthyAllowance() {
        MockBridgeServer server;
        QVERIFY(server.start());

        SkySentinelBridgeClient bridge;
        bridge.setHost(QStringLiteral("127.0.0.1"));
        bridge.setPort(server.port());
        bridge.connectToBridge();
        QTRY_VERIFY_WITH_TIMEOUT(bridge.isConnected(), 2000);

        SkySentinelVehicle vehicle;
        vehicle.applyMotionStatus(makeMotionStatus(QStringLiteral("SITL_CONTROL"), false));
        SafetyGatedCommandController ctrl(&bridge, &vehicle);

        // Normal write control blocked when health_ok == false
        QCOMPARE(ctrl.canSendWriteControl(), false);
        QCOMPARE(ctrl.canSendAbort(), true);

        // Direct ABORT without operator_confirmed=true MUST fail
        QCOMPARE(ctrl.sendMotionCommand(QStringLiteral("ABORT"), 0.0, QStringLiteral("test"), false), false);
        QCOMPARE(ctrl.lastErrorCode(), QStringLiteral("INVALID_COMMAND"));

        // confirmAndSendAbort without requestAbortConfirmation MUST fail
        QCOMPARE(ctrl.confirmAndSendAbort(), false);

        // Proper two-step confirmation succeeds even when health_ok == false
        QSignalSpy resultSpy(&ctrl, &SafetyGatedCommandController::commandResult);
        ctrl.requestAbortConfirmation();
        QCOMPARE(ctrl.abortConfirmationPending(), true);
        QCOMPARE(ctrl.confirmAndSendAbort(QStringLiteral("emergency_test")), true);
        QCOMPARE(ctrl.abortConfirmationPending(), false);
        QTRY_COMPARE_WITH_TIMEOUT(resultSpy.count(), 1, 2000);
        QCOMPARE(resultSpy.at(0).at(1).toBool(), true);
    }

    void testMapVersionMismatchBlocksMissionTrigger() {
        MockBridgeServer server;
        QVERIFY(server.start());

        SkySentinelBridgeClient bridge;
        bridge.setHost(QStringLiteral("127.0.0.1"));
        bridge.setPort(server.port());
        bridge.connectToBridge();
        QTRY_VERIFY_WITH_TIMEOUT(bridge.isConnected(), 2000);

        SkySentinelVehicle vehicle;
        vehicle.applyMotionStatus(makeMotionStatus(QStringLiteral("KINEMATIC"), true));
        vehicle.updateMapRevision(QStringLiteral("zone_c_v2"));

        SafetyGatedCommandController ctrl(&bridge, &vehicle);
        QCOMPARE(ctrl.triggerMission(QStringLiteral("START"), QStringLiteral("m1"), QString(), QStringLiteral("zone_a_v1")), false);
        QCOMPARE(ctrl.lastErrorCode(), QStringLiteral("MAP_VERSION_MISMATCH"));
    }
};

QTEST_MAIN(TestSafetyGate)
#include "test_safety_gate.moc"
