#include "SkySentinelBridgeClient.h"

#include <QDateTime>
#include <QJsonDocument>
#include <QJsonParseError>
#include <QUuid>

namespace skysentinel::qgc {

namespace {
constexpr int kRpcTimeoutMs = 5000;
}

SkySentinelBridgeClient::SkySentinelBridgeClient(QObject* parent)
    : QObject(parent),
      socket_(new QTcpSocket(this)),
      heartbeatTimer_(new QTimer(this)),
      watchdogTimer_(new QTimer(this)),
      reconnectTimer_(new QTimer(this)) {
    monotonicClock_.start();

    connect(socket_, &QTcpSocket::connected, this, &SkySentinelBridgeClient::onSocketConnected);
    connect(socket_, &QTcpSocket::disconnected, this, &SkySentinelBridgeClient::onSocketDisconnected);
    connect(socket_, &QTcpSocket::readyRead, this, &SkySentinelBridgeClient::onSocketReadyRead);
    connect(socket_, &QTcpSocket::errorOccurred, this, &SkySentinelBridgeClient::onSocketError);

    heartbeatTimer_->setInterval(heartbeatIntervalMs_);
    connect(heartbeatTimer_, &QTimer::timeout, this, &SkySentinelBridgeClient::onHeartbeatTimer);

    watchdogTimer_->setInterval(250);
    connect(watchdogTimer_, &QTimer::timeout, this, &SkySentinelBridgeClient::onWatchdogTimer);

    reconnectTimer_->setSingleShot(true);
    reconnectTimer_->setInterval(reconnectIntervalMs_);
    connect(reconnectTimer_, &QTimer::timeout, this, &SkySentinelBridgeClient::onReconnectTimer);
}

SkySentinelBridgeClient::~SkySentinelBridgeClient() {
    autoReconnect_ = false;
    heartbeatTimer_->stop();
    watchdogTimer_->stop();
    reconnectTimer_->stop();
    if (socket_->state() != QAbstractSocket::UnconnectedState) {
        socket_->abort();
    }
}

QString SkySentinelBridgeClient::linkState() const {
    const auto sv = ipc::v1::to_string(linkState_);
    return QString::fromLatin1(sv.data(), static_cast<int>(sv.size()));
}

bool SkySentinelBridgeClient::isConnected() const {
    return linkState_ == ipc::v1::LinkState::ONLINE;
}

void SkySentinelBridgeClient::setHost(const QString& host) {
    if (host_ == host) return;
    host_ = host;
    emit endpointChanged();
}

void SkySentinelBridgeClient::setPort(int port) {
    if (port_ == port) return;
    port_ = port;
    emit endpointChanged();
}

void SkySentinelBridgeClient::setWatchdogIntervalsForTest(int heartbeatIntervalMs, int heartbeatTimeoutMs, int reconnectIntervalMs) {
    heartbeatIntervalMs_ = qMax(20, heartbeatIntervalMs);
    heartbeatTimeoutMs_ = qMax(50, heartbeatTimeoutMs);
    reconnectIntervalMs_ = qMax(20, reconnectIntervalMs);
    heartbeatTimer_->setInterval(heartbeatIntervalMs_);
    reconnectTimer_->setInterval(reconnectIntervalMs_);
    watchdogTimer_->setInterval(qMax(15, heartbeatTimeoutMs_ / 4));
}

void SkySentinelBridgeClient::setAutoReconnect(bool enabled) {
    autoReconnect_ = enabled;
    if (!autoReconnect_) {
        reconnectTimer_->stop();
    }
}

void SkySentinelBridgeClient::connectToBridge() {
    reconnectTimer_->stop();
    if (socket_->state() == QAbstractSocket::ConnectedState ||
        socket_->state() == QAbstractSocket::ConnectingState) {
        return;
    }
    readBuffer_.clear();
    setLinkState(ipc::v1::LinkState::CONNECTING);
    socket_->connectToHost(host_, static_cast<quint16>(port_));
}

void SkySentinelBridgeClient::disconnectFromBridge() {
    autoReconnect_ = false;
    reconnectTimer_->stop();
    heartbeatTimer_->stop();
    watchdogTimer_->stop();
    if (socket_->state() != QAbstractSocket::UnconnectedState) {
        socket_->disconnectFromHost();
        if (socket_->state() != QAbstractSocket::UnconnectedState) {
            socket_->abort();
        }
    }
    failAllPendingRpcs(QStringLiteral("SERVICE_UNAVAILABLE"), QStringLiteral("Bridge disconnected"));
    setLinkState(ipc::v1::LinkState::DISCONNECTED);
}

QString SkySentinelBridgeClient::generateIdempotencyKey(const QString& prefix) {
    return QStringLiteral("%1-%2").arg(prefix, QUuid::createUuid().toString(QUuid::WithoutBraces));
}

QString SkySentinelBridgeClient::sendRpc(const QString& method, const QJsonObject& params, RpcCallback callback) {
    if (socket_->state() != QAbstractSocket::ConnectedState) {
        if (callback) {
            callback(false, QJsonObject{}, QStringLiteral("SERVICE_UNAVAILABLE"),
                     QStringLiteral("Bridge socket is not connected"));
        }
        return {};
    }

    const QString id = QStringLiteral("rpc-%1").arg(nextRpcSeq_++);
    QJsonObject req;
    req.insert(QStringLiteral("jsonrpc"), QStringLiteral("2.0"));
    req.insert(QStringLiteral("id"), id);
    req.insert(QStringLiteral("method"), method);
    req.insert(QStringLiteral("params"), params);

    if (callback) {
        PendingRpc pending;
        pending.method = method;
        pending.callback = std::move(callback);
        pending.sentMs = monotonicClock_.elapsed();
        pendingRpcs_.insert(id, std::move(pending));
    }

    writeJsonObject(req);
    return id;
}

void SkySentinelBridgeClient::setVideoSource(const QString& source) {
    const QString normalized = source.trimmed().toUpper();
    if (normalized != QStringLiteral("RAW") && normalized != QStringLiteral("ANNOTATED")) {
        setLastError(QStringLiteral("Invalid video source: %1").arg(source));
        return;
    }
    QJsonObject params;
    params.insert(QStringLiteral("source"), normalized);
    sendRpc(QStringLiteral("video.set_source"), params,
            [this](bool ok, const QJsonObject& result, const QString& errCode, const QString& errMsg) {
                if (!ok) {
                    setLastError(QStringLiteral("video.set_source failed (%1): %2").arg(errCode, errMsg));
                    emit eventLogged(QStringLiteral("WARN"), lastError_);
                    return;
                }
                if (result.value(QStringLiteral("accepted")).toBool(false)) {
                    activeVideoSource_ = result.value(QStringLiteral("active_source")).toString(activeVideoSource_);
                    videoStreamUri_ = result.value(QStringLiteral("stream_uri")).toString(videoStreamUri_);
                    videoCodec_ = result.value(QStringLiteral("codec")).toString(videoCodec_);
                    emit videoConfigChanged();
                    emit eventLogged(QStringLiteral("INFO"),
                                     QStringLiteral("Video source switched to %1 (%2)").arg(activeVideoSource_, videoCodec_));
                }
            });
}

void SkySentinelBridgeClient::setGtOverlayEnabled(bool enabled) {
    QJsonObject params;
    params.insert(QStringLiteral("enabled"), enabled);
    sendRpc(QStringLiteral("eval.set_gt_overlay"), params,
            [this, enabled](bool ok, const QJsonObject& result, const QString& errCode, const QString& errMsg) {
                if (!ok) {
                    setLastError(QStringLiteral("eval.set_gt_overlay failed (%1): %2").arg(errCode, errMsg));
                    emit eventLogged(QStringLiteral("WARN"), lastError_);
                    return;
                }
                const bool actual = result.value(QStringLiteral("enabled")).toBool(enabled);
                if (gtOverlayEnabled_ != actual) {
                    gtOverlayEnabled_ = actual;
                    emit gtOverlayEnabledChanged();
                }
                emit eventLogged(QStringLiteral("INFO"),
                                 actual ? QStringLiteral("GT evaluation overlay ENABLED (evaluation-only)")
                                        : QStringLiteral("GT evaluation overlay DISABLED"));
            });
}

void SkySentinelBridgeClient::onSocketConnected() {
    lastRxMs_ = monotonicClock_.elapsed();
    setLastError(QString());
    setLinkState(ipc::v1::LinkState::ONLINE);
    heartbeatTimer_->start();
    watchdogTimer_->start();
    sendHello();
    emit eventLogged(QStringLiteral("INFO"),
                     QStringLiteral("Connected to SkySentinel bridge at %1:%2").arg(host_).arg(port_));
}

void SkySentinelBridgeClient::onSocketDisconnected() {
    heartbeatTimer_->stop();
    watchdogTimer_->stop();
    failAllPendingRpcs(QStringLiteral("SERVICE_UNAVAILABLE"), QStringLiteral("Bridge connection lost"));
    setLinkState(ipc::v1::LinkState::OFFLINE);
    emit eventLogged(QStringLiteral("WARN"), QStringLiteral("Disconnected from SkySentinel bridge"));
    if (autoReconnect_) {
        reconnectTimer_->start();
    }
}

void SkySentinelBridgeClient::onSocketError(QAbstractSocket::SocketError /*socketError*/) {
    setLastError(socket_->errorString());
    if (socket_->state() != QAbstractSocket::ConnectedState) {
        heartbeatTimer_->stop();
        watchdogTimer_->stop();
        setLinkState(ipc::v1::LinkState::OFFLINE);
        if (autoReconnect_ && !reconnectTimer_->isActive()) {
            reconnectTimer_->start();
        }
    }
}

void SkySentinelBridgeClient::onSocketReadyRead() {
    readBuffer_.append(socket_->readAll());
    if (static_cast<std::size_t>(readBuffer_.size()) > ipc::v1::kMaxNdjsonLineBytes * 2U) {
        setLastError(QStringLiteral("NDJSON read buffer exceeded safety limit; dropping connection"));
        emit eventLogged(QStringLiteral("ERROR"), lastError_);
        readBuffer_.clear();
        socket_->abort();
        return;
    }

    int nlIndex = -1;
    while ((nlIndex = readBuffer_.indexOf('\n')) != -1) {
        QByteArray line = readBuffer_.left(nlIndex);
        readBuffer_.remove(0, nlIndex + 1);
        if (!line.isEmpty() && line.endsWith('\r')) {
            line.chop(1);
        }
        if (line.trimmed().isEmpty()) {
            continue;
        }
        if (static_cast<std::size_t>(line.size()) > ipc::v1::kMaxNdjsonLineBytes) {
            setLastError(QStringLiteral("Oversized NDJSON frame ignored"));
            continue;
        }
        processNdjsonLine(line);
    }
}

void SkySentinelBridgeClient::onHeartbeatTimer() {
    if (socket_->state() != QAbstractSocket::ConnectedState) {
        return;
    }
    QJsonObject stamp;
    stamp.insert(QStringLiteral("ros_sim_sec"), 0.0);
    stamp.insert(QStringLiteral("utc_ms"), QDateTime::currentMSecsSinceEpoch());
    stamp.insert(QStringLiteral("monotonic_ms"), monotonicClock_.elapsed());

    QJsonObject params;
    params.insert(QStringLiteral("seq"), static_cast<qint64>(++heartbeatSeq_));
    params.insert(QStringLiteral("stamp"), stamp);

    sendRpc(QStringLiteral("heartbeat"), params,
            [this](bool ok, const QJsonObject& /*result*/, const QString& /*errCode*/, const QString& /*errMsg*/) {
                if (ok && linkState_ == ipc::v1::LinkState::STALE) {
                    setLinkState(ipc::v1::LinkState::ONLINE);
                }
            });
}

void SkySentinelBridgeClient::onWatchdogTimer() {
    if (socket_->state() != QAbstractSocket::ConnectedState) {
        return;
    }
    const qint64 now = monotonicClock_.elapsed();
    const qint64 silenceMs = now - lastRxMs_;

    if (silenceMs >= heartbeatTimeoutMs_) {
        if (linkState_ != ipc::v1::LinkState::OFFLINE) {
            setLinkState(ipc::v1::LinkState::OFFLINE);
            setLastError(QStringLiteral("Bridge heartbeat timeout (%1 ms)").arg(silenceMs));
            emit eventLogged(QStringLiteral("ERROR"), lastError_);
        }
    } else if (silenceMs >= static_cast<qint64>(ipc::v1::kMotionStatusStaleMs) &&
               silenceMs >= heartbeatIntervalMs_) {
        if (linkState_ == ipc::v1::LinkState::ONLINE) {
            setLinkState(ipc::v1::LinkState::STALE);
            emit eventLogged(QStringLiteral("WARN"), QStringLiteral("Bridge stream stale (%1 ms)").arg(silenceMs));
        }
    }

    // Expire timed-out RPCs
    QStringList expiredIds;
    for (auto it = pendingRpcs_.cbegin(); it != pendingRpcs_.cend(); ++it) {
        if (now - it.value().sentMs > kRpcTimeoutMs) {
            expiredIds.append(it.key());
        }
    }
    for (const QString& id : expiredIds) {
        auto pending = pendingRpcs_.take(id);
        if (pending.callback) {
            pending.callback(false, QJsonObject{}, QStringLiteral("TIMEOUT"),
                             QStringLiteral("RPC '%1' timed out").arg(pending.method));
        }
    }
}

void SkySentinelBridgeClient::onReconnectTimer() {
    if (autoReconnect_ && socket_->state() == QAbstractSocket::UnconnectedState) {
        connectToBridge();
    }
}

void SkySentinelBridgeClient::sendHello() {
    QJsonObject params;
    params.insert(QStringLiteral("client_name"), QStringLiteral("skysentinel_qgc"));
    params.insert(QStringLiteral("client_version"), QStringLiteral("0.1.0"));
    params.insert(QStringLiteral("protocol_version"),
                  QString::fromLatin1(ipc::v1::kProtocolVersion.data(), static_cast<int>(ipc::v1::kProtocolVersion.size())));

    sendRpc(QStringLiteral("hello"), params,
            [this](bool ok, const QJsonObject& result, const QString& errCode, const QString& errMsg) {
                if (!ok) {
                    setLastError(QStringLiteral("Handshake failed (%1): %2").arg(errCode, errMsg));
                    emit eventLogged(QStringLiteral("ERROR"), lastError_);
                    return;
                }
                bridgeVersion_ = result.value(QStringLiteral("bridge_version")).toString(QStringLiteral("unknown"));
                const bool gtEnabled = result.value(QStringLiteral("gt_overlay_enabled")).toBool(false);
                if (gtOverlayEnabled_ != gtEnabled) {
                    gtOverlayEnabled_ = gtEnabled;
                    emit gtOverlayEnabledChanged();
                }
                activeVideoSource_ = result.value(QStringLiteral("active_video_source")).toString(QStringLiteral("RAW"));
                videoStreamUri_ = result.value(QStringLiteral("video_stream_uri")).toString(videoStreamUri_);
                videoCodec_ = result.value(QStringLiteral("video_codec")).toString(videoCodec_);
                emit videoConfigChanged();
                emit helloCompleted();
            });
}

void SkySentinelBridgeClient::processNdjsonLine(const QByteArray& line) {
    QJsonParseError parseError{};
    const QJsonDocument doc = QJsonDocument::fromJson(line, &parseError);
    if (parseError.error != QJsonParseError::NoError || !doc.isObject()) {
        setLastError(QStringLiteral("Malformed JSON from bridge: %1").arg(parseError.errorString()));
        return;
    }

    lastRxMs_ = monotonicClock_.elapsed();
    if (linkState_ == ipc::v1::LinkState::STALE || linkState_ == ipc::v1::LinkState::OFFLINE) {
        setLinkState(ipc::v1::LinkState::ONLINE);
    }

    const QJsonObject obj = doc.object();
    if (obj.contains(QStringLiteral("id")) && !obj.value(QStringLiteral("id")).isNull()) {
        handleResponse(obj);
    } else if (obj.contains(QStringLiteral("method"))) {
        handleNotification(obj);
    }
}

void SkySentinelBridgeClient::handleResponse(const QJsonObject& obj) {
    const QJsonValue idVal = obj.value(QStringLiteral("id"));
    const QString id = idVal.isString() ? idVal.toString() : QString::number(idVal.toInteger());
    if (!pendingRpcs_.contains(id)) {
        return;
    }
    PendingRpc pending = pendingRpcs_.take(id);
    if (!pending.callback) {
        return;
    }

    if (obj.contains(QStringLiteral("error")) && obj.value(QStringLiteral("error")).isObject()) {
        const QJsonObject errObj = obj.value(QStringLiteral("error")).toObject();
        const QJsonObject dataObj = errObj.value(QStringLiteral("data")).toObject();
        QString errCode = dataObj.value(QStringLiteral("error_code")).toString();
        if (errCode.isEmpty()) {
            errCode = QString::number(errObj.value(QStringLiteral("code")).toInt(-32603));
        }
        const QString errMsg = errObj.value(QStringLiteral("message")).toString(QStringLiteral("RPC error"));
        pending.callback(false, QJsonObject{}, errCode, errMsg);
        return;
    }

    const QJsonObject result = obj.value(QStringLiteral("result")).toObject();
    pending.callback(true, result, QStringLiteral("OK"), QString());
}

void SkySentinelBridgeClient::handleNotification(const QJsonObject& obj) {
    const QString method = obj.value(QStringLiteral("method")).toString();
    const QJsonObject params = obj.value(QStringLiteral("params")).toObject();

    if (method == QLatin1String("telemetry.motion_status")) {
        emit motionStatusReceived(params);
    } else if (method == QLatin1String("map.slice")) {
        emit mapSliceReceived(params);
    } else if (method == QLatin1String("mission.summary")) {
        emit missionSummaryReceived(params);
    } else if (method == QLatin1String("exploration.status")) {
        emit explorationStatusReceived(params);
    } else if (method == QLatin1String("navigation.map_handover")) {
        emit mapHandoverReceived(params);
    } else if (method == QLatin1String("perception.result")) {
        emit perceptionResultReceived(params);
    } else if (method == QLatin1String("eval.gt_pose")) {
        // Strict GT isolation: ignore unless explicitly opted in AND marked evaluation_only
        if (gtOverlayEnabled_ && params.value(QStringLiteral("evaluation_only")).toBool(false)) {
            emit gtPoseReceived(params);
        }
    } else if (method == QLatin1String("bridge.health")) {
        emit bridgeHealthReceived(params);
    }
}

void SkySentinelBridgeClient::failAllPendingRpcs(const QString& errorCode, const QString& message) {
    auto pendingCopy = pendingRpcs_;
    pendingRpcs_.clear();
    for (auto it = pendingCopy.begin(); it != pendingCopy.end(); ++it) {
        if (it.value().callback) {
            it.value().callback(false, QJsonObject{}, errorCode, message);
        }
    }
}

void SkySentinelBridgeClient::writeJsonObject(const QJsonObject& obj) {
    if (socket_->state() != QAbstractSocket::ConnectedState) {
        return;
    }
    QByteArray payload = QJsonDocument(obj).toJson(QJsonDocument::Compact);
    payload.append('\n');
    socket_->write(payload);
    socket_->flush();
}

void SkySentinelBridgeClient::setLinkState(ipc::v1::LinkState state) {
    if (linkState_ == state) {
        return;
    }
    linkState_ = state;
    emit linkStateChanged();
}

void SkySentinelBridgeClient::setLastError(const QString& err) {
    if (lastError_ == err) {
        return;
    }
    lastError_ = err;
    emit lastErrorChanged();
}

}  // namespace skysentinel::qgc
