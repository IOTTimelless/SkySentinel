#include <QJsonDocument>
#include <QJsonObject>
#include <QSignalSpy>
#include <QTcpServer>
#include <QTcpSocket>
#include <QtTest>

#include "bridge/SkySentinelBridgeClient.h"

using namespace skysentinel::qgc;

class TestBridgeClient : public QObject {
    Q_OBJECT
private slots:
    void testHelloPushEventsAndGtIsolation() {
        QTcpServer server;
        QVERIFY(server.listen(QHostAddress::LocalHost, 0));

        QTcpSocket* serverSock = nullptr;
        QByteArray serverBuf;
        bool respondHeartbeats = true;

        connect(&server, &QTcpServer::newConnection, this, [&]() {
            serverSock = server.nextPendingConnection();
            connect(serverSock, &QTcpSocket::readyRead, this, [&]() {
                serverBuf.append(serverSock->readAll());
                int nl = -1;
                while ((nl = serverBuf.indexOf('\n')) != -1) {
                    const QByteArray line = serverBuf.left(nl);
                    serverBuf.remove(0, nl + 1);
                    const QJsonObject req = QJsonDocument::fromJson(line).object();
                    const QString method = req.value(QStringLiteral("method")).toString();
                    if (method == QLatin1String("heartbeat") && !respondHeartbeats) {
                        continue;
                    }
                    QJsonObject result;
                    if (method == QLatin1String("hello")) {
                        result.insert(QStringLiteral("protocol_version"), QStringLiteral("skysentinel.qgc.ipc.v1"));
                        result.insert(QStringLiteral("bridge_version"), QStringLiteral("test-1.0"));
                        result.insert(QStringLiteral("enable_real_control"), false);
                        result.insert(QStringLiteral("gt_overlay_enabled"), false);
                        result.insert(QStringLiteral("active_video_source"), QStringLiteral("RAW"));
                    } else if (method == QLatin1String("eval.set_gt_overlay")) {
                        result.insert(QStringLiteral("enabled"), req.value(QStringLiteral("params")).toObject().value(QStringLiteral("enabled")).toBool());
                        result.insert(QStringLiteral("evaluation_only"), true);
                    } else {
                        result.insert(QStringLiteral("ok"), true);
                    }
                    QJsonObject resp;
                    resp.insert(QStringLiteral("jsonrpc"), QStringLiteral("2.0"));
                    resp.insert(QStringLiteral("id"), req.value(QStringLiteral("id")));
                    resp.insert(QStringLiteral("result"), result);
                    QByteArray out = QJsonDocument(resp).toJson(QJsonDocument::Compact);
                    out.append('\n');
                    serverSock->write(out);
                    serverSock->flush();
                }
            });
        });

        SkySentinelBridgeClient client;
        client.setAutoReconnect(false);
        client.setWatchdogIntervalsForTest(60, 180, 100);
        client.setHost(QStringLiteral("127.0.0.1"));
        client.setPort(server.serverPort());

        QSignalSpy helloSpy(&client, &SkySentinelBridgeClient::helloCompleted);
        QSignalSpy motionSpy(&client, &SkySentinelBridgeClient::motionStatusReceived);
        QSignalSpy gtSpy(&client, &SkySentinelBridgeClient::gtPoseReceived);

        client.connectToBridge();
        QTRY_COMPARE_WITH_TIMEOUT(helloSpy.count(), 1, 2000);
        QCOMPARE(client.bridgeVersion(), QStringLiteral("test-1.0"));
        QCOMPARE(client.enableRealControl(), false);
        QCOMPARE(client.gtOverlayEnabled(), false);

        // Push telemetry.motion_status
        auto pushEvent = [&](const QString& method, const QJsonObject& params) {
            QJsonObject notif;
            notif.insert(QStringLiteral("jsonrpc"), QStringLiteral("2.0"));
            notif.insert(QStringLiteral("method"), method);
            notif.insert(QStringLiteral("params"), params);
            QByteArray raw = QJsonDocument(notif).toJson(QJsonDocument::Compact);
            raw.append('\n');
            serverSock->write(raw);
            serverSock->flush();
        };

        QJsonObject motion;
        motion.insert(QStringLiteral("backend_mode"), QStringLiteral("OBSERVE_ONLY"));
        pushEvent(QStringLiteral("telemetry.motion_status"), motion);
        QTRY_COMPARE_WITH_TIMEOUT(motionSpy.count(), 1, 2000);

        // Push eval.gt_pose while gtOverlayEnabled == false -> MUST be ignored
        QJsonObject gt;
        gt.insert(QStringLiteral("evaluation_only"), true);
        pushEvent(QStringLiteral("eval.gt_pose"), gt);
        QTest::qWait(80);
        QCOMPARE(gtSpy.count(), 0);

        // Enable GT overlay explicitly -> eval.gt_pose should now be delivered
        client.setGtOverlayEnabled(true);
        QTRY_COMPARE_WITH_TIMEOUT(client.gtOverlayEnabled(), true, 2000);
        pushEvent(QStringLiteral("eval.gt_pose"), gt);
        QTRY_COMPARE_WITH_TIMEOUT(gtSpy.count(), 1, 2000);

        // Verify idempotency key uniqueness
        const QString k1 = SkySentinelBridgeClient::generateIdempotencyKey();
        const QString k2 = SkySentinelBridgeClient::generateIdempotencyKey();
        QVERIFY(!k1.isEmpty());
        QVERIFY(k1 != k2);

        // Stop heartbeat responses -> watchdog MUST transition client to OFFLINE
        respondHeartbeats = false;
        QTRY_COMPARE_WITH_TIMEOUT(client.linkState(), QStringLiteral("OFFLINE"), 2000);
    }
};

QTEST_MAIN(TestBridgeClient)
#include "test_bridge_client.moc"
