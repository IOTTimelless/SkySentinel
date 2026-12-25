#include "LocalEnuMapItem.h"

#include <QColor>
#include <QFont>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>

namespace skysentinel::qgc {

namespace {
constexpr double kMinPixelsPerMeter = 5.0;
constexpr double kMaxPixelsPerMeter = 200.0;
constexpr int kMaxTrailPoints = 600;
}

LocalEnuMapItem::LocalEnuMapItem(QQuickItem* parent)
    : QQuickPaintedItem(parent) {
    setAcceptedMouseButtons(Qt::LeftButton);
    setAntialiasing(true);
    setClip(true);
}

void LocalEnuMapItem::setCenterX(double x) {
    if (qFuzzyCompare(centerX_, x)) return;
    centerX_ = x;
    emit viewChanged();
    update();
}

void LocalEnuMapItem::setCenterY(double y) {
    if (qFuzzyCompare(centerY_, y)) return;
    centerY_ = y;
    emit viewChanged();
    update();
}

void LocalEnuMapItem::setPixelsPerMeter(double ppm) {
    const double clamped = std::clamp(ppm, kMinPixelsPerMeter, kMaxPixelsPerMeter);
    if (qFuzzyCompare(pixelsPerMeter_, clamped)) return;
    pixelsPerMeter_ = clamped;
    emit viewChanged();
    update();
}

void LocalEnuMapItem::setFollowDrone(bool follow) {
    if (followDrone_ == follow) return;
    followDrone_ = follow;
    if (followDrone_ && hasDronePose_) {
        centerX_ = droneX_;
        centerY_ = droneY_;
        emit viewChanged();
    }
    emit followDroneChanged();
    update();
}

void LocalEnuMapItem::setShowOccupancyGrid(bool show) {
    if (showOccupancyGrid_ == show) return;
    showOccupancyGrid_ = show;
    emit layerVisibilityChanged();
    update();
}

void LocalEnuMapItem::setShowPlannedPath(bool show) {
    if (showPlannedPath_ == show) return;
    showPlannedPath_ = show;
    emit layerVisibilityChanged();
    update();
}

void LocalEnuMapItem::setShowDevices(bool show) {
    if (showDevices_ == show) return;
    showDevices_ = show;
    emit layerVisibilityChanged();
    update();
}

void LocalEnuMapItem::setGtOverlayEnabled(bool enabled) {
    if (gtOverlayEnabled_ == enabled) return;
    gtOverlayEnabled_ = enabled;
    if (!gtOverlayEnabled_) {
        gtTrail_.clear();
    }
    emit gtOverlayEnabledChanged();
    update();
}

QPointF LocalEnuMapItem::worldToScreen(double wx, double wy) const {
    const double sx = width() * 0.5 + (wx - centerX_) * pixelsPerMeter_;
    const double sy = height() * 0.5 - (wy - centerY_) * pixelsPerMeter_;
    return {sx, sy};
}

QPointF LocalEnuMapItem::screenToWorld(double sx, double sy) const {
    const double wx = centerX_ + (sx - width() * 0.5) / pixelsPerMeter_;
    const double wy = centerY_ - (sy - height() * 0.5) / pixelsPerMeter_;
    return {wx, wy};
}

void LocalEnuMapItem::recenterOnDrone() {
    if (!hasDronePose_) return;
    centerX_ = droneX_;
    centerY_ = droneY_;
    emit viewChanged();
    update();
}

void LocalEnuMapItem::clearGtTrail() {
    gtTrail_.clear();
    update();
}

QString LocalEnuMapItem::hitTestDevice(double sx, double sy, double radiusPx) const {
    QString bestId;
    double bestDistSq = radiusPx * radiusPx;
    for (const auto& dev : devices_) {
        const QPointF p = worldToScreen(dev.x, dev.y);
        const double dx = p.x() - sx;
        const double dy = p.y() - sy;
        const double d2 = dx * dx + dy * dy;
        if (d2 <= bestDistSq) {
            bestDistSq = d2;
            bestId = dev.deviceId;
        }
    }
    return bestId;
}

void LocalEnuMapItem::setDronePose(double x, double y, double z, double yawRad) {
    hasDronePose_ = true;
    droneX_ = x;
    droneY_ = y;
    droneZ_ = z;
    droneYawRad_ = yawRad;

    if (droneTrail_.isEmpty() ||
        std::hypot(droneTrail_.last().x() - x, droneTrail_.last().y() - y) >= 0.05) {
        droneTrail_.append(QPointF(x, y));
        if (droneTrail_.size() > kMaxTrailPoints) {
            droneTrail_.removeFirst();
        }
    }

    if (followDrone_) {
        centerX_ = droneX_;
        centerY_ = droneY_;
        emit viewChanged();
    }
    update();
}

void LocalEnuMapItem::applyMapSlice(const QJsonObject& params) {
    mapVersion_ = params.value(QStringLiteral("map_version")).toString();
    gridResolution_ = params.value(QStringLiteral("resolution_m")).toDouble(0.1);
    gridWidth_ = params.value(QStringLiteral("width")).toInt(0);
    gridHeight_ = params.value(QStringLiteral("height")).toInt(0);

    const QJsonObject origin = params.value(QStringLiteral("origin")).toObject();
    const QJsonObject pos = origin.value(QStringLiteral("position")).toObject();
    gridOriginX_ = pos.value(QStringLiteral("x")).toDouble(0.0);
    gridOriginY_ = pos.value(QStringLiteral("y")).toDouble(0.0);

    const QJsonArray cells = params.value(QStringLiteral("cells")).toArray();
    if (gridWidth_ <= 0 || gridHeight_ <= 0 || cells.size() < gridWidth_ * gridHeight_) {
        gridImage_ = QImage();
        emit mapSliceUpdated();
        update();
        return;
    }

    // Build 3-state OccupancyGrid QImage (row 0 in OccupancyGrid is min Y, so flip Y for screen coords)
    QImage img(gridWidth_, gridHeight_, QImage::Format_RGBA8888);
    const QRgb cUnknown = qRgba(22, 30, 41, 180);    // -1 unknown
    const QRgb cFree = qRgba(36, 54, 74, 210);       //  0 free
    const QRgb cOccupied = qRgba(224, 90, 71, 240);  // >=50 occupied

    for (int row = 0; row < gridHeight_; ++row) {
        const int imgY = gridHeight_ - 1 - row;
        for (int col = 0; col < gridWidth_; ++col) {
            const int val = cells.at(row * gridWidth_ + col).toInt(-1);
            if (val < 0) {
                img.setPixel(col, imgY, cUnknown);
            } else if (val >= 50) {
                img.setPixel(col, imgY, cOccupied);
            } else {
                img.setPixel(col, imgY, cFree);
            }
        }
    }

    gridImage_ = std::move(img);
    emit mapSliceUpdated();
    update();
}

void LocalEnuMapItem::setPlannedPath(const QJsonArray& waypoints, int activeIndex) {
    plannedPath_.clear();
    plannedPath_.reserve(waypoints.size());
    for (const auto& wpVal : waypoints) {
        const QJsonObject wp = wpVal.toObject();
        const QJsonObject pos = wp.contains(QStringLiteral("position")) ? wp.value(QStringLiteral("position")).toObject() : wp;
        plannedPath_.append(QPointF(pos.value(QStringLiteral("x")).toDouble(),
                                    pos.value(QStringLiteral("y")).toDouble()));
    }
    activeWaypointIndex_ = activeIndex;
    update();
}

void LocalEnuMapItem::setDeviceMarkers(const QVector<MapDeviceMarker>& markers) {
    devices_ = markers;
    update();
}

void LocalEnuMapItem::applyMissionSummaryMarkers(const QJsonObject& summaryParams) {
    const QJsonArray records = summaryParams.value(QStringLiteral("records")).toArray();
    QVector<MapDeviceMarker> parsed;
    parsed.reserve(records.size());
    for (const auto& recVal : records) {
        const QJsonObject rec = recVal.toObject();
        const QJsonObject obs = rec.value(QStringLiteral("observation_pose")).toObject();
        const QJsonObject pos = obs.value(QStringLiteral("position")).toObject();
        const QJsonObject perc = rec.value(QStringLiteral("perception")).toObject();
        MapDeviceMarker m;
        m.deviceId = rec.value(QStringLiteral("device_id")).toString();
        m.deviceType = rec.value(QStringLiteral("device_type")).toString();
        m.lifecycleState = rec.value(QStringLiteral("lifecycle_state")).toString(QStringLiteral("PENDING"));
        m.diagnosticStatus = perc.value(QStringLiteral("diagnostic_status")).toString(QStringLiteral("UNKNOWN"));
        m.x = pos.value(QStringLiteral("x")).toDouble();
        m.y = pos.value(QStringLiteral("y")).toDouble();
        parsed.append(m);
    }
    setDeviceMarkers(parsed);
}

void LocalEnuMapItem::appendGtEvaluationPose(const QJsonObject& gtParams) {
    // STRICT GT ISOLATION: never write to droneX_/droneY_/droneYawRad_!
    if (!gtOverlayEnabled_) {
        return;
    }
    if (!gtParams.value(QStringLiteral("evaluation_only")).toBool(false)) {
        return;
    }
    const QJsonObject pose = gtParams.value(QStringLiteral("pose")).toObject();
    const QJsonObject pos = pose.value(QStringLiteral("position")).toObject();
    const double gx = pos.value(QStringLiteral("x")).toDouble();
    const double gy = pos.value(QStringLiteral("y")).toDouble();

    gtTrail_.append(QPointF(gx, gy));
    if (gtTrail_.size() > kMaxTrailPoints) {
        gtTrail_.removeFirst();
    }
    update();
}

void LocalEnuMapItem::paint(QPainter* painter) {
    painter->fillRect(boundingRect(), QColor(QStringLiteral("#0E131A")));

    if (showOccupancyGrid_ && !gridImage_.isNull()) {
        drawOccupancyGrid(painter);
    }
    drawGrid(painter);
    if (showPlannedPath_) {
        drawPlannedPath(painter);
    }
    if (showDevices_) {
        drawDevices(painter);
    }
    if (gtOverlayEnabled_) {
        drawGtEvaluationOverlay(painter);
    }
    drawDroneAndFov(painter);
    drawScaleBarAndHeader(painter);
}

void LocalEnuMapItem::drawOccupancyGrid(QPainter* painter) const {
    const double worldW = gridWidth_ * gridResolution_;
    const double worldH = gridHeight_ * gridResolution_;
    const QPointF topLeft = worldToScreen(gridOriginX_, gridOriginY_ + worldH);
    const QPointF bottomRight = worldToScreen(gridOriginX_ + worldW, gridOriginY_);
    const QRectF targetRect(topLeft, bottomRight);
    painter->drawImage(targetRect, gridImage_);
}

void LocalEnuMapItem::drawGrid(QPainter* painter) const {
    // Choose clean metric grid step: 0.5, 1, 2, 5, 10 m
    double stepM = 1.0;
    const double targetPx = 60.0;
    const double rawStep = targetPx / pixelsPerMeter_;
    if (rawStep <= 0.5) stepM = 0.5;
    else if (rawStep <= 1.0) stepM = 1.0;
    else if (rawStep <= 2.0) stepM = 2.0;
    else if (rawStep <= 5.0) stepM = 5.0;
    else stepM = 10.0;

    const QPointF wMin = screenToWorld(0.0, height());
    const QPointF wMax = screenToWorld(width(), 0.0);

    const double startX = std::floor(wMin.x() / stepM) * stepM;
    const double startY = std::floor(wMin.y() / stepM) * stepM;

    QPen gridPen(QColor(255, 255, 255, 22), 1.0);
    QPen axisPen(QColor(74, 158, 255, 90), 1.4);
    painter->setFont(QFont(QStringLiteral("Monospace"), 8));

    for (double x = startX; x <= wMax.x(); x += stepM) {
        const QPointF p1 = worldToScreen(x, wMin.y());
        const QPointF p2 = worldToScreen(x, wMax.y());
        const bool isOrigin = std::abs(x) < 1e-6;
        painter->setPen(isOrigin ? axisPen : gridPen);
        painter->drawLine(p1, p2);
        painter->setPen(QColor(150, 168, 188, 140));
        painter->drawText(QPointF(p1.x() + 3.0, height() - 8.0), QStringLiteral("%1m").arg(x, 0, 'f', stepM < 1.0 ? 1 : 0));
    }

    for (double y = startY; y <= wMax.y(); y += stepM) {
        const QPointF p1 = worldToScreen(wMin.x(), y);
        const QPointF p2 = worldToScreen(wMax.x(), y);
        const bool isOrigin = std::abs(y) < 1e-6;
        painter->setPen(isOrigin ? axisPen : gridPen);
        painter->drawLine(p1, p2);
        painter->setPen(QColor(150, 168, 188, 140));
        painter->drawText(QPointF(6.0, p1.y() - 3.0), QStringLiteral("%1m").arg(y, 0, 'f', stepM < 1.0 ? 1 : 0));
    }
}

void LocalEnuMapItem::drawPlannedPath(QPainter* painter) const {
    if (plannedPath_.size() < 2) return;
    QPen pathPen(QColor(QStringLiteral("#38BDF8")), 2.2, Qt::DashLine);
    painter->setPen(pathPen);
    for (int i = 1; i < plannedPath_.size(); ++i) {
        painter->drawLine(worldToScreen(plannedPath_[i - 1].x(), plannedPath_[i - 1].y()),
                          worldToScreen(plannedPath_[i].x(), plannedPath_[i].y()));
    }
    for (int i = 0; i < plannedPath_.size(); ++i) {
        const QPointF p = worldToScreen(plannedPath_[i].x(), plannedPath_[i].y());
        painter->setBrush(i == activeWaypointIndex_ ? QColor(QStringLiteral("#F59E0B")) : QColor(QStringLiteral("#38BDF8")));
        painter->setPen(Qt::NoPen);
        painter->drawEllipse(p, i == activeWaypointIndex_ ? 5.0 : 3.2, i == activeWaypointIndex_ ? 5.0 : 3.2);
    }
}

void LocalEnuMapItem::drawDevices(QPainter* painter) const {
    painter->setFont(QFont(QStringLiteral("Sans"), 8, QFont::DemiBold));
    for (const auto& dev : devices_) {
        const QPointF p = worldToScreen(dev.x, dev.y);
        QColor color(QStringLiteral("#94A3B8"));  // PENDING
        if (dev.diagnosticStatus == QLatin1String("ANOMALY_SUSPECTED")) {
            color = QColor(QStringLiteral("#EF4444"));
        } else if (dev.lifecycleState == QLatin1String("COMPLETED")) {
            color = QColor(QStringLiteral("#22C55E"));
        } else if (dev.lifecycleState == QLatin1String("NAVIGATING") ||
                   dev.lifecycleState == QLatin1String("ALIGNING") ||
                   dev.lifecycleState == QLatin1String("CAPTURING") ||
                   dev.lifecycleState == QLatin1String("PERCEIVING")) {
            color = QColor(QStringLiteral("#F59E0B"));
        } else if (dev.lifecycleState == QLatin1String("ABORTED") || dev.lifecycleState == QLatin1String("FAILED")) {
            color = QColor(QStringLiteral("#DC2626"));
        }

        if (dev.deviceId == selectedDeviceId_) {
            painter->setPen(QPen(QColor(QStringLiteral("#FFFFFF")), 2.0));
            painter->setBrush(Qt::NoBrush);
            painter->drawEllipse(p, 11.0, 11.0);
        }

        painter->setPen(QPen(QColor(QStringLiteral("#0E131A")), 1.5));
        painter->setBrush(color);
        painter->drawRoundedRect(QRectF(p.x() - 6.5, p.y() - 6.5, 13.0, 13.0), 3.0, 3.0);

        painter->setPen(QColor(QStringLiteral("#E2E8F0")));
        painter->drawText(QPointF(p.x() + 10.0, p.y() + 4.0), dev.deviceId);
    }
}

void LocalEnuMapItem::drawDroneAndFov(QPainter* painter) const {
    if (!hasDronePose_) return;

    // Drone trail
    if (droneTrail_.size() >= 2) {
        painter->setPen(QPen(QColor(56, 189, 248, 120), 1.6));
        for (int i = 1; i < droneTrail_.size(); ++i) {
            painter->drawLine(worldToScreen(droneTrail_[i - 1].x(), droneTrail_[i - 1].y()),
                              worldToScreen(droneTrail_[i].x(), droneTrail_[i].y()));
        }
    }

    const QPointF dp = worldToScreen(droneX_, droneY_);
    // Camera FOV cone (±35 deg, 3.5 m)
    const double fovLenPx = 3.5 * pixelsPerMeter_;
    const double halfFov = 35.0 * M_PI / 180.0;
    const QPointF leftTip(dp.x() + fovLenPx * std::cos(droneYawRad_ + halfFov),
                          dp.y() - fovLenPx * std::sin(droneYawRad_ + halfFov));
    const QPointF rightTip(dp.x() + fovLenPx * std::cos(droneYawRad_ - halfFov),
                           dp.y() - fovLenPx * std::sin(droneYawRad_ - halfFov));

    QPainterPath fovPath;
    fovPath.moveTo(dp);
    fovPath.lineTo(leftTip);
    fovPath.lineTo(rightTip);
    fovPath.closeSubpath();
    painter->setPen(QPen(QColor(56, 189, 248, 90), 1.0));
    painter->setBrush(QColor(56, 189, 248, 35));
    painter->drawPath(fovPath);

    // Drone triangle pointing along ENU yawRad_
    painter->save();
    painter->translate(dp);
    painter->rotate(-droneYawRad_ * 180.0 / M_PI);
    QPolygonF arrow;
    arrow << QPointF(12.0, 0.0) << QPointF(-8.0, -7.0) << QPointF(-4.0, 0.0) << QPointF(-8.0, 7.0);
    painter->setPen(QPen(QColor(QStringLiteral("#FFFFFF")), 1.5));
    painter->setBrush(QColor(QStringLiteral("#0EA5E9")));
    painter->drawPolygon(arrow);
    painter->restore();
}

void LocalEnuMapItem::drawGtEvaluationOverlay(QPainter* painter) const {
    if (gtTrail_.size() >= 2) {
        painter->setPen(QPen(QColor(QStringLiteral("#E879F9")), 2.0, Qt::DotLine));
        for (int i = 1; i < gtTrail_.size(); ++i) {
            painter->drawLine(worldToScreen(gtTrail_[i - 1].x(), gtTrail_[i - 1].y()),
                              worldToScreen(gtTrail_[i].x(), gtTrail_[i].y()));
        }
    }
    if (!gtTrail_.isEmpty()) {
        const QPointF gp = worldToScreen(gtTrail_.last().x(), gtTrail_.last().y());
        painter->setPen(QPen(QColor(QStringLiteral("#E879F9")), 2.0));
        painter->setBrush(Qt::NoBrush);
        painter->drawEllipse(gp, 7.0, 7.0);
    }

    // Prominent evaluation-only watermark positioned cleanly below map control bar
    const QRectF wmRect(width() * 0.5 - 220.0, 118.0, 350.0, 26.0);
    painter->setPen(QPen(QColor(QStringLiteral("#E879F9")), 1.2));
    painter->setBrush(QColor(88, 28, 135, 180));
    painter->drawRoundedRect(wmRect, 4.0, 4.0);
    painter->setFont(QFont(QStringLiteral("Sans"), 9, QFont::Bold));
    painter->setPen(QColor(QStringLiteral("#FAE8FF")));
    painter->drawText(wmRect, Qt::AlignCenter, QStringLiteral("仅用于离线评估 / 真值参考轨迹（严禁参与控制）"));
}

void LocalEnuMapItem::drawScaleBarAndHeader(QPainter* painter) const {
    // Dynamic metric scale bar in bottom-right
    double barMeters = 1.0;
    const double targetPx = 90.0;
    const double rawM = targetPx / pixelsPerMeter_;
    if (rawM <= 0.5) barMeters = 0.5;
    else if (rawM <= 1.0) barMeters = 1.0;
    else if (rawM <= 2.0) barMeters = 2.0;
    else if (rawM <= 5.0) barMeters = 5.0;
    else barMeters = 10.0;

    const double barPx = barMeters * pixelsPerMeter_;
    const double xRight = width() - 18.0;
    const double yBase = height() - 22.0;

    painter->setPen(QPen(QColor(QStringLiteral("#CBD5E1")), 2.0));
    painter->drawLine(QPointF(xRight - barPx, yBase), QPointF(xRight, yBase));
    painter->drawLine(QPointF(xRight - barPx, yBase - 5.0), QPointF(xRight - barPx, yBase + 2.0));
    painter->drawLine(QPointF(xRight, yBase - 5.0), QPointF(xRight, yBase + 2.0));

    painter->setFont(QFont(QStringLiteral("Sans"), 8, QFont::Bold));
    painter->drawText(QRectF(xRight - barPx - 20.0, yBase - 22.0, barPx + 40.0, 18.0),
                      Qt::AlignCenter,
                      QStringLiteral("%1 米（局部 ENU 坐标）").arg(barMeters, 0, 'f', barMeters < 1.0 ? 1 : 0));
}

void LocalEnuMapItem::mousePressEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton) {
        dragging_ = true;
        pressMousePos_ = event->position();
        lastMousePos_ = pressMousePos_;
        event->accept();
    }
}

void LocalEnuMapItem::mouseMoveEvent(QMouseEvent* event) {
    if (!dragging_) return;
    const QPointF delta = event->position() - lastMousePos_;
    lastMousePos_ = event->position();
    if (followDrone_) {
        followDrone_ = false;
        emit followDroneChanged();
    }
    centerX_ -= delta.x() / pixelsPerMeter_;
    centerY_ += delta.y() / pixelsPerMeter_;
    emit viewChanged();
    update();
    event->accept();
}

void LocalEnuMapItem::mouseReleaseEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton && dragging_) {
        dragging_ = false;
        const QPointF totalDelta = event->position() - pressMousePos_;
        if (std::hypot(totalDelta.x(), totalDelta.y()) < 5.0) {
            const QString hitId = hitTestDevice(event->position().x(), event->position().y());
            if (!hitId.isEmpty() && hitId != selectedDeviceId_) {
                selectedDeviceId_ = hitId;
                emit selectedDeviceChanged();
                emit deviceSelected(hitId);
                update();
            } else if (!hitId.isEmpty()) {
                emit deviceSelected(hitId);
            }
        }
        event->accept();
    }
}

void LocalEnuMapItem::wheelEvent(QWheelEvent* event) {
    const QPointF mousePos = event->position();
    const QPointF worldBefore = screenToWorld(mousePos.x(), mousePos.y());
    const double factor = (event->angleDelta().y() > 0) ? 1.15 : (1.0 / 1.15);
    setPixelsPerMeter(pixelsPerMeter_ * factor);
    const QPointF worldAfter = screenToWorld(mousePos.x(), mousePos.y());
    centerX_ += (worldBefore.x() - worldAfter.x());
    centerY_ += (worldBefore.y() - worldAfter.y());
    emit viewChanged();
    update();
    event->accept();
}

}  // namespace skysentinel::qgc
