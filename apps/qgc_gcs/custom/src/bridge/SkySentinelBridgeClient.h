#pragma once

#include <QElapsedTimer>
#include <QHash>
#include <QJsonObject>
#include <QObject>
#include <QTcpSocket>
#include <QTimer>

#include <cstdint>
#include <functional>

#include "skysentinel_ipc/protocol.hpp"

namespace skysentinel::qgc {

class SkySentinelBridgeClient : public QObject {
    Q_OBJECT

    Q_PROPERTY(QString linkState READ linkState NOTIFY linkStateChanged)
    Q_PROPERTY(bool connected READ isConnected NOTIFY linkStateChanged)
    Q_PROPERTY(QString host READ host WRITE setHost NOTIFY endpointChanged)
    Q_PROPERTY(int port READ port WRITE setPort NOTIFY endpointChanged)
    Q_PROPERTY(QString bridgeVersion READ bridgeVersion NOTIFY helloCompleted)
    Q_PROPERTY(bool enableRealControl READ enableRealControl CONSTANT)
    Q_PROPERTY(bool gtOverlayEnabled READ gtOverlayEnabled NOTIFY gtOverlayEnabledChanged)
    Q_PROPERTY(QString activeVideoSource READ activeVideoSource NOTIFY videoConfigChanged)
    Q_PROPERTY(QString videoStreamUri READ videoStreamUri NOTIFY videoConfigChanged)
    Q_PROPERTY(QString videoCodec READ videoCodec NOTIFY videoConfigChanged)
    Q_PROPERTY(QString lastError READ lastError NOTIFY lastErrorChanged)

public:
    using RpcCallback = std::function<void(bool ok, const QJsonObject& result, const QString& errorCode, const QString& errorMessage)>;

    explicit SkySentinelBridgeClient(QObject* parent = nullptr);
    ~SkySentinelBridgeClient() override;

    QString linkState() const;
    bool isConnected() const;
    QString host() const { return host_; }
    int port() const { return port_; }
    QString bridgeVersion() const { return bridgeVersion_; }
    bool enableRealControl() const { return ipc::v1::kEnableRealControl; }  // Always false (fail-closed)
    bool gtOverlayEnabled() const { return gtOverlayEnabled_; }
    QString activeVideoSource() const { return activeVideoSource_; }
    QString videoStreamUri() const { return videoStreamUri_; }
    QString videoCodec() const { return videoCodec_; }
    QString lastError() const { return lastError_; }

    void setHost(const QString& host);
    void setPort(int port);
    void setWatchdogIntervalsForTest(int heartbeatIntervalMs, int heartbeatTimeoutMs, int reconnectIntervalMs);

    Q_INVOKABLE void connectToBridge();
    Q_INVOKABLE void disconnectFromBridge();
    Q_INVOKABLE void setAutoReconnect(bool enabled);

    Q_INVOKABLE void setVideoSource(const QString& source);
    Q_INVOKABLE void setGtOverlayEnabled(bool enabled);

    QString sendRpc(const QString& method, const QJsonObject& params, RpcCallback callback = nullptr);
    static QString generateIdempotencyKey(const QString& prefix = QStringLiteral("qgc"));

signals:
    void linkStateChanged();
    void endpointChanged();
    void helloCompleted();
    void gtOverlayEnabledChanged();
    void videoConfigChanged();
    void lastErrorChanged();

    // Server -> Client push events
    void motionStatusReceived(const QJsonObject& params);
    void mapSliceReceived(const QJsonObject& params);
    void missionSummaryReceived(const QJsonObject& params);
    void explorationStatusReceived(const QJsonObject& params);
    void mapHandoverReceived(const QJsonObject& params);
    void perceptionResultReceived(const QJsonObject& params);
    void gtPoseReceived(const QJsonObject& params);  // Evaluation-only; gated by gtOverlayEnabled_
    void bridgeHealthReceived(const QJsonObject& params);

    void eventLogged(const QString& level, const QString& message);

private slots:
    void onSocketConnected();
    void onSocketDisconnected();
    void onSocketReadyRead();
    void onSocketError(QAbstractSocket::SocketError socketError);
    void onHeartbeatTimer();
    void onWatchdogTimer();
    void onReconnectTimer();

private:
    struct PendingRpc {
        QString method;
        RpcCallback callback;
        qint64 sentMs = 0;
    };

    void setLinkState(ipc::v1::LinkState state);
    void setLastError(const QString& err);
    void sendHello();
    void processNdjsonLine(const QByteArray& line);
    void handleResponse(const QJsonObject& obj);
    void handleNotification(const QJsonObject& obj);
    void failAllPendingRpcs(const QString& errorCode, const QString& message);
    void writeJsonObject(const QJsonObject& obj);

    QTcpSocket* socket_ = nullptr;
    QTimer* heartbeatTimer_ = nullptr;
    QTimer* watchdogTimer_ = nullptr;
    QTimer* reconnectTimer_ = nullptr;
    QElapsedTimer monotonicClock_;

    QString host_ = QString::fromLatin1(ipc::v1::kDefaultHost.data(), static_cast<int>(ipc::v1::kDefaultHost.size()));
    int port_ = static_cast<int>(ipc::v1::kDefaultPort);
    bool autoReconnect_ = true;
    int heartbeatIntervalMs_ = static_cast<int>(ipc::v1::kHeartbeatIntervalMs);
    int heartbeatTimeoutMs_ = static_cast<int>(ipc::v1::kHeartbeatTimeoutMs);
    int reconnectIntervalMs_ = 2000;

    ipc::v1::LinkState linkState_ = ipc::v1::LinkState::DISCONNECTED;
    QString bridgeVersion_;
    bool gtOverlayEnabled_ = false;
    QString activeVideoSource_ = QStringLiteral("RAW");
    QString videoStreamUri_ = QStringLiteral("udp://127.0.0.1:5600");
    QString videoCodec_ = QStringLiteral("H264_RTP");
    QString lastError_;

    QByteArray readBuffer_;
    std::uint64_t nextRpcSeq_ = 1;
    std::uint64_t heartbeatSeq_ = 0;
    qint64 lastRxMs_ = 0;
    QHash<QString, PendingRpc> pendingRpcs_;
};

}  // namespace skysentinel::qgc
