#include "SkySentinelVehicle.h"

#include <cmath>

namespace skysentinel::qgc {

SkySentinelVehicle::SkySentinelVehicle(QObject* parent)
    : QObject(parent),
      staleTimer_(new QTimer(this)) {
    clock_.start();
    staleTimer_->setInterval(250);
    connect(staleTimer_, &QTimer::timeout, this, &SkySentinelVehicle::checkStaleness);
    staleTimer_->start();
}

qint64 SkySentinelVehicle::motionAgeMs() const {
    if (lastMotionMs_ < 0) {
        return -1;
    }
    return clock_.elapsed() - lastMotionMs_;
}

double SkySentinelVehicle::groundSpeedMps() const {
    return std::hypot(velX_, velY_);
}

void SkySentinelVehicle::setStaleThresholdMsForTest(int staleMs) {
    staleThresholdMs_ = qMax(50, staleMs);
    staleTimer_->setInterval(qMax(20, staleThresholdMs_ / 4));
}

void SkySentinelVehicle::applyMotionStatus(const QJsonObject& params) {
    frameId_ = params.value(QStringLiteral("frame_id")).toString(QStringLiteral("world"));
    backendMode_ = params.value(QStringLiteral("backend_mode")).toString(QStringLiteral("UNKNOWN"));
    motionState_ = params.value(QStringLiteral("motion_state")).toString(QStringLiteral("UNKNOWN"));
    abortPhase_ = params.value(QStringLiteral("abort_phase")).toString(QStringLiteral("NONE"));
    armed_ = params.value(QStringLiteral("armed")).toBool(false);
    offboardActive_ = params.value(QStringLiteral("offboard_active")).toBool(false);
    landed_ = params.value(QStringLiteral("landed")).toBool(true);
    failsafe_ = params.value(QStringLiteral("failsafe")).toBool(false);
    ekfEvActive_ = params.value(QStringLiteral("ekf_ev_active")).toBool(false);
    healthOk_ = params.value(QStringLiteral("health_ok")).toBool(false);

    const QJsonObject pose = params.value(QStringLiteral("world_pose")).toObject();
    const QJsonObject pos = pose.value(QStringLiteral("position")).toObject();
    const QJsonObject ori = pose.value(QStringLiteral("orientation")).toObject();
    posX_ = pos.value(QStringLiteral("x")).toDouble(posX_);
    posY_ = pos.value(QStringLiteral("y")).toDouble(posY_);
    posZ_ = pos.value(QStringLiteral("z")).toDouble(posZ_);
    yawRad_ = quaternionToYawRad(
        ori.value(QStringLiteral("x")).toDouble(0.0),
        ori.value(QStringLiteral("y")).toDouble(0.0),
        ori.value(QStringLiteral("z")).toDouble(0.0),
        ori.value(QStringLiteral("w")).toDouble(1.0));

    const QJsonObject vel = params.value(QStringLiteral("velocity_world")).toObject();
    velX_ = vel.value(QStringLiteral("x")).toDouble(0.0);
    velY_ = vel.value(QStringLiteral("y")).toDouble(0.0);
    velZ_ = vel.value(QStringLiteral("z")).toDouble(0.0);

    activeGoalId_ = params.value(QStringLiteral("active_goal_id")).toString();
    activePathRevision_ = params.value(QStringLiteral("active_path_revision")).toInt(0);
    activeWaypointIndex_ = params.value(QStringLiteral("active_waypoint_index")).toInt(0);
    totalWaypoints_ = params.value(QStringLiteral("total_waypoints")).toInt(0);
    goalStatus_ = params.value(QStringLiteral("goal_status")).toString();
    distanceToGoalM_ = params.value(QStringLiteral("distance_to_goal_m")).toDouble(0.0);
    yawErrorRad_ = params.value(QStringLiteral("yaw_error_rad")).toDouble(0.0);
    detail_ = params.value(QStringLiteral("detail")).toString();

    lastMotionMs_ = clock_.elapsed();
    if (!telemetryFresh_) {
        telemetryFresh_ = true;
        emit telemetryFreshChanged();
    }

    emit telemetryUpdated();
    emit poseUpdated(posX_, posY_, posZ_, yawRad_);
}

void SkySentinelVehicle::updateMapRevision(const QString& mapVersion) {
    if (mapVersion.isEmpty() || mapRevision_ == mapVersion) {
        return;
    }
    mapRevision_ = mapVersion;
    emit mapRevisionChanged();
}

void SkySentinelVehicle::markOffline() {
    lastMotionMs_ = -1;
    if (telemetryFresh_) {
        telemetryFresh_ = false;
        emit telemetryFreshChanged();
    }
    emit telemetryUpdated();
}

void SkySentinelVehicle::checkStaleness() {
    if (!telemetryFresh_ || lastMotionMs_ < 0) {
        return;
    }
    if (clock_.elapsed() - lastMotionMs_ > staleThresholdMs_) {
        telemetryFresh_ = false;
        emit telemetryFreshChanged();
        emit telemetryUpdated();
    }
}

double SkySentinelVehicle::quaternionToYawRad(double x, double y, double z, double w) {
    const double sinyCosp = 2.0 * (w * z + x * y);
    const double cosyCosp = 1.0 - 2.0 * (y * y + z * z);
    return std::atan2(sinyCosp, cosyCosp);
}

}  // namespace skysentinel::qgc
