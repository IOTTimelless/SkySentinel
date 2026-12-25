#pragma once

#include <QImage>
#include <QJsonArray>
#include <QJsonObject>
#include <QPointF>
#include <QQuickPaintedItem>
#include <QVector>

namespace skysentinel::qgc {

struct MapDeviceMarker {
    QString deviceId;
    QString deviceType;
    QString lifecycleState;
    QString diagnosticStatus;
    double x = 0.0;
    double y = 0.0;
};

class LocalEnuMapItem : public QQuickPaintedItem {
    Q_OBJECT

    Q_PROPERTY(double centerX READ centerX WRITE setCenterX NOTIFY viewChanged)
    Q_PROPERTY(double centerY READ centerY WRITE setCenterY NOTIFY viewChanged)
    Q_PROPERTY(double pixelsPerMeter READ pixelsPerMeter WRITE setPixelsPerMeter NOTIFY viewChanged)
    Q_PROPERTY(bool followDrone READ followDrone WRITE setFollowDrone NOTIFY followDroneChanged)
    Q_PROPERTY(bool showOccupancyGrid READ showOccupancyGrid WRITE setShowOccupancyGrid NOTIFY layerVisibilityChanged)
    Q_PROPERTY(bool showPlannedPath READ showPlannedPath WRITE setShowPlannedPath NOTIFY layerVisibilityChanged)
    Q_PROPERTY(bool showDevices READ showDevices WRITE setShowDevices NOTIFY layerVisibilityChanged)
    Q_PROPERTY(bool gtOverlayEnabled READ gtOverlayEnabled WRITE setGtOverlayEnabled NOTIFY gtOverlayEnabledChanged)
    Q_PROPERTY(QString selectedDeviceId READ selectedDeviceId NOTIFY selectedDeviceChanged)
    Q_PROPERTY(QString mapVersion READ mapVersion NOTIFY mapSliceUpdated)

public:
    explicit LocalEnuMapItem(QQuickItem* parent = nullptr);

    void paint(QPainter* painter) override;

    double centerX() const { return centerX_; }
    double centerY() const { return centerY_; }
    double pixelsPerMeter() const { return pixelsPerMeter_; }
    bool followDrone() const { return followDrone_; }
    bool showOccupancyGrid() const { return showOccupancyGrid_; }
    bool showPlannedPath() const { return showPlannedPath_; }
    bool showDevices() const { return showDevices_; }
    bool gtOverlayEnabled() const { return gtOverlayEnabled_; }
    QString selectedDeviceId() const { return selectedDeviceId_; }
    QString mapVersion() const { return mapVersion_; }

    void setCenterX(double x);
    void setCenterY(double y);
    void setPixelsPerMeter(double ppm);
    void setFollowDrone(bool follow);
    void setShowOccupancyGrid(bool show);
    void setShowPlannedPath(bool show);
    void setShowDevices(bool show);
    void setGtOverlayEnabled(bool enabled);

    // Coordinate mapping (World ENU meters <-> Screen pixels)
    Q_INVOKABLE QPointF worldToScreen(double wx, double wy) const;
    Q_INVOKABLE QPointF screenToWorld(double sx, double sy) const;
    Q_INVOKABLE void recenterOnDrone();
    Q_INVOKABLE void clearGtTrail();
    Q_INVOKABLE QString hitTestDevice(double sx, double sy, double radiusPx = 14.0) const;

    // Accessors for unit tests (GT isolation verification)
    double droneX() const { return droneX_; }
    double droneY() const { return droneY_; }
    double droneYawRad() const { return droneYawRad_; }
    int gtTrailCount() const { return gtTrail_.size(); }
    int gridWidth() const { return gridWidth_; }
    int gridHeight() const { return gridHeight_; }
    const QImage& gridImage() const { return gridImage_; }

public slots:
    void setDronePose(double x, double y, double z, double yawRad);
    void applyMapSlice(const QJsonObject& params);
    void setPlannedPath(const QJsonArray& waypoints, int activeIndex = 0);
    void setDeviceMarkers(const QVector<MapDeviceMarker>& markers);
    void applyMissionSummaryMarkers(const QJsonObject& summaryParams);

    // Strictly isolated GT evaluation pose (NEVER touches droneX_/droneY_/droneYawRad_)
    void appendGtEvaluationPose(const QJsonObject& gtParams);

signals:
    void viewChanged();
    void followDroneChanged();
    void layerVisibilityChanged();
    void gtOverlayEnabledChanged();
    void selectedDeviceChanged();
    void deviceSelected(const QString& deviceId);
    void mapSliceUpdated();

protected:
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    void drawGrid(QPainter* painter) const;
    void drawOccupancyGrid(QPainter* painter) const;
    void drawPlannedPath(QPainter* painter) const;
    void drawDevices(QPainter* painter) const;
    void drawDroneAndFov(QPainter* painter) const;
    void drawGtEvaluationOverlay(QPainter* painter) const;
    void drawScaleBarAndHeader(QPainter* painter) const;

    double centerX_ = 0.0;
    double centerY_ = 0.0;
    double pixelsPerMeter_ = 28.0;
    bool followDrone_ = true;

    bool showOccupancyGrid_ = true;
    bool showPlannedPath_ = true;
    bool showDevices_ = true;
    bool gtOverlayEnabled_ = false;  // Default OFF

    // Drone primary pose (from MotionStatus ONLY)
    bool hasDronePose_ = false;
    double droneX_ = 0.0;
    double droneY_ = 0.0;
    double droneZ_ = 0.0;
    double droneYawRad_ = 0.0;
    QVector<QPointF> droneTrail_;

    // Three-state OccupancyGrid cache
    QString mapVersion_;
    double gridResolution_ = 0.1;
    int gridWidth_ = 0;
    int gridHeight_ = 0;
    double gridOriginX_ = 0.0;
    double gridOriginY_ = 0.0;
    QImage gridImage_;

    // Planned path
    QVector<QPointF> plannedPath_;
    int activeWaypointIndex_ = 0;

    // Inspection devices
    QVector<MapDeviceMarker> devices_;
    QString selectedDeviceId_;

    // Strictly isolated GT evaluation trail (never used for primary drone pose)
    QVector<QPointF> gtTrail_;

    // Pointer interaction state
    bool dragging_ = false;
    QPointF lastMousePos_;
    QPointF pressMousePos_;
};

}  // namespace skysentinel::qgc
