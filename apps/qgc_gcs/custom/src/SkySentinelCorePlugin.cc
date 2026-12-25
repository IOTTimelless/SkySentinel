#include "SkySentinelCorePlugin.h"
#include "map/LocalEnuMapItem.h"

#include "AppSettings.h"
#include "FlightMapSettings.h"
#include "QGCApplication.h"
#include "QGCMapEngine.h"
#include "QGCMapTasks.h"
#include "SettingsManager.h"
#include "VideoSettings.h"

#include <QtCore/QApplicationStatic>
#include <QtCore/QCoreApplication>
#include <QtCore/QDir>
#include <QtCore/QHash>
#include <QtCore/QLocale>
#include <QtCore/QSet>
#include <QtCore/QSettings>
#include <QtCore/QStandardPaths>
#include <QtCore/QTranslator>
#include <QtQml/QQmlAbstractUrlInterceptor>
#include <QtQml/QQmlApplicationEngine>
#include <QtQml/QtQml>

namespace {

// Supplemental Simplified Chinese translator for QGC v5.0.8 strings not yet covered in upstream zh_CN.qm
class SkySentinelChineseTranslator : public QTranslator {
public:
    explicit SkySentinelChineseTranslator(QObject* parent = nullptr) : QTranslator(parent) {}

    bool isEmpty() const final { return false; }

    QString translate(const char* /*context*/,
                      const char* sourceText,
                      const char* /*disambiguation*/,
                      int /*n*/) const final {
        if (!sourceText) {
            return {};
        }
        static const QHash<QByteArray, QString> kDict = {
            {"Ready To Fly", QStringLiteral("准备就绪")},
            {"Ready to Fly", QStringLiteral("准备就绪")},
            {"Not Ready", QStringLiteral("未就绪")},
            {"Armed", QStringLiteral("已解锁")},
            {"Disarmed", QStringLiteral("已上锁")},
            {"Flying", QStringLiteral("飞行中")},
            {"Landing", QStringLiteral("降落中")},
            {"Communication Lost", QStringLiteral("通信中断")},
            {"Disconnected", QStringLiteral("未连接")},
            {"Plan Flight", QStringLiteral("航线规划")},
            {"Analyze Tools", QStringLiteral("分析工具")},
            {"Vehicle Configuration", QStringLiteral("飞行器配置")},
            {"Application Settings", QStringLiteral("系统设置")},
            {"Vehicle Setup", QStringLiteral("飞行器配置")},
            {"Fly", QStringLiteral("飞行监控")},
            {"Plan", QStringLiteral("航线规划")},
            {"General", QStringLiteral("常规设置")},
            {"Fly View", QStringLiteral("飞行视图")},
            {"Plan View", QStringLiteral("规划视图")},
            {"Video", QStringLiteral("视频设置")},
            {"Telemetry", QStringLiteral("遥测设置")},
            {"Comm Links", QStringLiteral("通信链路")},
            {"Offline Maps", QStringLiteral("离线地图")},
            {"Maps", QStringLiteral("地图设置")},
            {"MAVLink", QStringLiteral("MAVLink 协议")},
            {"Console", QStringLiteral("控制台")},
            {"Log Download", QStringLiteral("日志下载")},
            {"GeoTag Images", QStringLiteral("图像地理标记")},
            {"MAVLink Inspector", QStringLiteral("MAVLink 监视器")},
            {"MAVLink Console", QStringLiteral("MAVLink 控制台")},
            {"Summary", QStringLiteral("概览")},
            {"Sensors", QStringLiteral("传感器")},
            {"Flight Modes", QStringLiteral("飞行模式")},
            {"Power", QStringLiteral("电源配置")},
            {"Safety", QStringLiteral("安全保护")},
            {"Parameters", QStringLiteral("飞控参数")},
            {"Motors", QStringLiteral("电机测试")},
            {"Actuators", QStringLiteral("执行器")},
            {"Camera", QStringLiteral("相机设置")},
            {"Specify Position", QStringLiteral("指定地图坐标")},
            {"Double-click to exit full screen", QStringLiteral("双击退出全屏")},
            {"Close", QStringLiteral("关闭")},
            {"Cancel", QStringLiteral("取消")},
            {"OK", QStringLiteral("确定")},
            {"Ok", QStringLiteral("确定")},
            {"Apply", QStringLiteral("应用")},
            {"Save", QStringLiteral("保存")},
            {"Delete", QStringLiteral("删除")},
            {"Reset", QStringLiteral("重置")},
        };
        const auto it = kDict.constFind(QByteArray(sourceText));
        if (it != kDict.constEnd()) {
            return it.value();
        }
        return {};
    }
};

constexpr double kDefaultChinaLat = 39.9042;
constexpr double kDefaultChinaLon = 116.4074;
constexpr double kDefaultChinaZoom = 15.0;

QString domesticUrlForStyle(const QString& styleId) {
    if (styleId == QLatin1String("amap_satellite")) {
        return QStringLiteral("https://webst01.is.autonavi.com/appmaptile?style=6&x={x}&y={y}&z={z}");
    }
    if (styleId == QLatin1String("amap_road")) {
        return QStringLiteral("https://webrd02.is.autonavi.com/appmaptile?lang=zh_cn&size=1&scale=1&style=7&x={x}&y={y}&z={z}");
    }
    // Default: AMap Chinese standard vector street map
    return QStringLiteral("https://webrd01.is.autonavi.com/appmaptile?lang=zh_cn&size=1&scale=1&style=8&x={x}&y={y}&z={z}");
}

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
    applyChineseLocaleAndDomesticDefaults();

    // Independent SQLite archive database (completely separate from Web GCS)
    const QString dataDir = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation);
    archiveStore_->openDatabase(QDir(dataDir).filePath(QStringLiteral("skysentinel_qgc_archive.db")));

    bridgeClient_->connectToBridge();
}

void SkySentinelCorePlugin::applyChineseLocaleAndDomesticDefaults() {
    auto* settingsMgr = SettingsManager::instance();
    if (!settingsMgr) {
        return;
    }

    // 1. Ensure Simplified Chinese (zh_CN) is saved in QSettings without triggering reboot-required dialog
    {
        QSettings settings;
        if (settings.value(QStringLiteral("qLocaleLanguage"), 0).toInt() != static_cast<int>(QLocale::Chinese)) {
            settings.setValue(QStringLiteral("qLocaleLanguage"), static_cast<int>(QLocale::Chinese));
            if (qgcApp()) {
                qgcApp()->setLanguage();
            }
        }
    }
    if (!chineseTranslator_) {
        chineseTranslator_ = new SkySentinelChineseTranslator(this);
        QCoreApplication::installTranslator(chineseTranslator_);
    }
    if (auto* appSettings = settingsMgr->appSettings()) {
        // Keep dark industrial theme by default
        if (auto* paletteFact = appSettings->indoorPalette()) {
            if (paletteFact->rawValue().toInt() != 1) {
                paletteFact->setRawValue(1);
            }
        }
    }

    // 2. Configure domestic online tile map (AMap China) as default
    auto* flightMapSettings = settingsMgr->flightMapSettings();
    auto* appSettings = settingsMgr->appSettings();
    if (flightMapSettings && appSettings) {
        const QString curUrl = appSettings->customURL()->rawValue().toString();
        if (curUrl.contains(QLatin1String("style=6"))) {
            domesticMapStyle_ = QStringLiteral("amap_satellite");
        } else if (curUrl.contains(QLatin1String("style=7"))) {
            domesticMapStyle_ = QStringLiteral("amap_road");
        } else {
            domesticMapStyle_ = QStringLiteral("amap_street");
        }

        if (!curUrl.contains(QLatin1String("autonavi.com")) &&
            !curUrl.contains(QLatin1String("tianditu.gov.cn"))) {
            appSettings->customURL()->setRawValue(domesticUrlForStyle(domesticMapStyle_));
        }
        if (flightMapSettings->mapProvider()->rawValue().toString() != QLatin1String("CustomURL")) {
            flightMapSettings->mapProvider()->setRawValue(QStringLiteral("CustomURL"));
        }
        if (flightMapSettings->mapType()->rawValue().toString() != QLatin1String("Custom")) {
            flightMapSettings->mapType()->setRawValue(QStringLiteral("Custom"));
        }
    }

    // 3. Reset overseas default coordinates (e.g. Zurich 47.39, 8.54) to China reference location
    {
        QSettings settings;
        settings.beginGroup(QStringLiteral("FlightMapPosition"));
        const double lat = settings.value(QStringLiteral("Latitude"), 0.0).toDouble();
        const double lon = settings.value(QStringLiteral("Longitude"), 0.0).toDouble();
        const bool inChina = (lat >= 3.0 && lat <= 54.0 && lon >= 73.0 && lon <= 136.0);
        if (!inChina) {
            settings.setValue(QStringLiteral("Latitude"), kDefaultChinaLat);
            settings.setValue(QStringLiteral("Longitude"), kDefaultChinaLon);
            settings.setValue(QStringLiteral("FlightMapZoom"), kDefaultChinaZoom);
        }
        settings.endGroup();
    }

    // 4. Default UDP H.264 stream on port 5600 matching ros2_gst_video_bridge
    if (auto* videoSettings = settingsMgr->videoSettings()) {
        const QString curSource = videoSettings->videoSource()->rawValue().toString();
        if (curSource.isEmpty() || curSource == QLatin1String(VideoSettings::videoSourceNoVideo)) {
            videoSettings->videoSource()->setRawValue(QString::fromLatin1(VideoSettings::videoSourceUDPH264));
        }
        if (videoSettings->udpUrl()->rawValue().toString().trimmed().isEmpty()) {
            videoSettings->udpUrl()->setRawValue(QStringLiteral("5600"));
        }
    }
}

QString SkySentinelCorePlugin::domesticMapLabel() const {
    if (domesticMapStyle_ == QLatin1String("amap_satellite")) {
        return QStringLiteral("高德卫星影像");
    }
    if (domesticMapStyle_ == QLatin1String("amap_road")) {
        return QStringLiteral("高德经典路网");
    }
    return QStringLiteral("高德标准地图");
}

void SkySentinelCorePlugin::setDomesticMapStyle(const QString& styleId) {
    QString normalized = styleId.trimmed();
    if (normalized != QLatin1String("amap_satellite") &&
        normalized != QLatin1String("amap_road")) {
        normalized = QStringLiteral("amap_street");
    }

    const bool changed = (domesticMapStyle_ != normalized);
    domesticMapStyle_ = normalized;

    if (auto* settingsMgr = SettingsManager::instance()) {
        if (auto* appSettings = settingsMgr->appSettings()) {
            appSettings->customURL()->setRawValue(domesticUrlForStyle(normalized));
        }
        if (auto* flightMapSettings = settingsMgr->flightMapSettings()) {
            flightMapSettings->mapProvider()->setRawValue(QStringLiteral("CustomURL"));
            flightMapSettings->mapType()->setRawValue(QStringLiteral("Custom"));
        }
    }

    // Reset cached CustomURL tiles so switching between AMap street/satellite takes effect immediately
    if (changed) {
        if (auto* mapEngine = getQGCMapEngine()) {
            mapEngine->addTask(new QGCResetTask());
        }
    }

    emit domesticMapStyleChanged();
}

QGeoCoordinate SkySentinelCorePlugin::defaultChinaCoordinate() const {
    return QGeoCoordinate(kDefaultChinaLat, kDefaultChinaLon);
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
    if (chineseTranslator_) {
        QCoreApplication::removeTranslator(chineseTranslator_);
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
