#include "SkySentinelCorePlugin.h"
#include "map/LocalEnuMapItem.h"

#include <QtCore/QApplicationStatic>
#include <QtCore/QDir>
#include <QtCore/QSet>
#include <QtCore/QStandardPaths>
#include <QtQml/QQmlAbstractUrlInterceptor>
#include <QtQml/QQmlApplicationEngine>
#include <QtQml/QtQml>

namespace {

class SkySentinelQmlUrlInterceptor : public QQmlAbstractUrlInterceptor {
public:
    QUrl intercept(const QUrl& url, DataType type) final {
        if (type != QQmlAbstractUrlInterceptor::QmlFile) {
            return url;
        }
        const QString s = url.toString();
        if (s.endsWith(QLatin1String("/FlyViewCustomLayer.qml"))) {
            return QUrl(QStringLiteral("qrc:/Custom/qml/FlyViewCustomLayer.qml"));
        }
        if (s.endsWith(QLatin1String("/FlyViewToolStripActionList.qml"))) {
            return QUrl(QStringLiteral("qrc:/Custom/qml/FlyViewToolStripActionList.qml"));
        }
        return url;
    }
};

}  // namespace

Q_APPLICATION_STATIC(SkySentinelCorePlugin, _skySentinelCorePluginInstance);

SkySentinelCorePlugin::SkySentinelCorePlugin(QObject* parent)
    : QGCCorePlugin(parent),
      options_(new SkySentinelOptions(this, this)),
      bridgeClient_(new skysentinel::qgc::SkySentinelBridgeClient(this)),
      vehicle_(new skysentinel::qgc::SkySentinelVehicle(this)),
      safetyController_(new skysentinel::qgc::SafetyGatedCommandController(bridgeClient_, vehicle_, this)),
      missionModel_(new skysentinel::qgc::InspectionMissionModel(safetyController_, this)),
      explorationModel_(new skysentinel::qgc::ExplorationHandoverModel(safetyController_, this)),
      archiveStore_(new skysentinel::qgc::PerceptionArchiveStore(this)) {
    qmlRegisterType<skysentinel::qgc::LocalEnuMapItem>("SkySentinel.Map", 1, 0, "LocalEnuMapItem");
    wireSubsystems();
}

SkySentinelCorePlugin::~SkySentinelCorePlugin() {
    delete urlInterceptor_;
    urlInterceptor_ = nullptr;
}

QGCCorePlugin* SkySentinelCorePlugin::instance() {
    return _skySentinelCorePluginInstance();
}

void SkySentinelCorePlugin::init() {
    // Independent SQLite archive database (completely separate from Web GCS)
    const QString dataDir = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation);
    archiveStore_->openDatabase(QDir(dataDir).filePath(QStringLiteral("skysentinel_qgc_archive.db")));

    bridgeClient_->connectToBridge();
}

void SkySentinelCorePlugin::cleanup() {
    if (bridgeClient_) {
        bridgeClient_->disconnectFromBridge();
    }
    if (archiveStore_) {
        archiveStore_->closeDatabase();
    }
    if (qmlEngine_ && urlInterceptor_) {
        qmlEngine_->removeUrlInterceptor(urlInterceptor_);
    }
    delete urlInterceptor_;
    urlInterceptor_ = nullptr;
}

void SkySentinelCorePlugin::wireSubsystems() {
    using namespace skysentinel::qgc;

    connect(bridgeClient_, &SkySentinelBridgeClient::motionStatusReceived,
            vehicle_, &SkySentinelVehicle::applyMotionStatus);

    connect(bridgeClient_, &SkySentinelBridgeClient::mapSliceReceived,
            this, [this](const QJsonObject& params) {
                vehicle_->updateMapRevision(params.value(QStringLiteral("map_version")).toString());
            });

    connect(bridgeClient_, &SkySentinelBridgeClient::bridgeHealthReceived,
            this, [this](const QJsonObject& params) {
                const QString mapVer = params.value(QStringLiteral("active_map_version")).toString();
                if (!mapVer.isEmpty()) {
                    vehicle_->updateMapRevision(mapVer);
                }
            });

    connect(bridgeClient_, &SkySentinelBridgeClient::linkStateChanged,
            this, [this]() {
                if (!bridgeClient_->isConnected()) {
                    vehicle_->markOffline();
                }
            });

    connect(bridgeClient_, &SkySentinelBridgeClient::missionSummaryReceived,
            missionModel_, &InspectionMissionModel::applyMissionSummary);

    connect(bridgeClient_, &SkySentinelBridgeClient::explorationStatusReceived,
            explorationModel_, &ExplorationHandoverModel::applyExplorationStatus);

    connect(bridgeClient_, &SkySentinelBridgeClient::mapHandoverReceived,
            explorationModel_, &ExplorationHandoverModel::applyMapHandover);

    connect(bridgeClient_, &SkySentinelBridgeClient::perceptionResultReceived,
            archiveStore_, &PerceptionArchiveStore::recordPerceptionResult);
}

QString SkySentinelCorePlugin::brandImageIndoor() const {
    return QString();
}

QString SkySentinelCorePlugin::brandImageOutdoor() const {
    return QString();
}

bool SkySentinelCorePlugin::overrideSettingsGroupVisibility(const QString& name) {
    static const QSet<QString> kHiddenGroups = {
        QStringLiteral("BrandImage"),
        QStringLiteral("ADSBVehicleManager"),
        QStringLiteral("RemoteID"),
        QStringLiteral("APMMavlinkStreamRate"),
        QStringLiteral("AutoConnect"),
        QStringLiteral("FlightMap"),
        QStringLiteral("Joystick"),
    };
    return !kHiddenGroups.contains(name);
}

void SkySentinelCorePlugin::paletteOverride(const QString& colorName, QGCPalette::PaletteColorInfo_t& colorInfo) {
    if (colorName == QLatin1String("window")) {
        colorInfo[QGCPalette::Dark][QGCPalette::ColorGroupEnabled] = QColor(QStringLiteral("#0E131A"));
        colorInfo[QGCPalette::Dark][QGCPalette::ColorGroupDisabled] = QColor(QStringLiteral("#0E131A"));
    } else if (colorName == QLatin1String("windowShade")) {
        colorInfo[QGCPalette::Dark][QGCPalette::ColorGroupEnabled] = QColor(QStringLiteral("#161E29"));
        colorInfo[QGCPalette::Dark][QGCPalette::ColorGroupDisabled] = QColor(QStringLiteral("#161E29"));
    } else if (colorName == QLatin1String("buttonHighlight")) {
        colorInfo[QGCPalette::Dark][QGCPalette::ColorGroupEnabled] = QColor(QStringLiteral("#0EA5E9"));
    }
}

QQmlApplicationEngine* SkySentinelCorePlugin::createQmlApplicationEngine(QObject* parent) {
    qmlEngine_ = QGCCorePlugin::createQmlApplicationEngine(parent);
    if (!urlInterceptor_) {
        urlInterceptor_ = new SkySentinelQmlUrlInterceptor();
    }
    qmlEngine_->addUrlInterceptor(urlInterceptor_);
    qmlEngine_->addImportPath(QStringLiteral("qrc:/Custom/qml"));
    return qmlEngine_;
}
