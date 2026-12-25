#pragma once

#include "QGCOptions.h"

class SkySentinelCorePlugin;

class SkySentinelFlyViewOptions : public QGCFlyViewOptions {
    Q_OBJECT

public:
    explicit SkySentinelFlyViewOptions(QGCOptions* options, QObject* parent = nullptr)
        : QGCFlyViewOptions(options, parent) {}

    // Disable native MAVLink Guided bar controls (Motion is the sole control authority)
    bool showInstrumentPanel() const final { return false; }
    bool showMultiVehicleList() const final { return false; }
    bool showMapScale() const final { return false; }
    bool guidedBarShowEmergencyStop() const final { return false; }
    bool guidedBarShowOrbit() const final { return false; }
    bool guidedBarShowROI() const final { return false; }
};

class SkySentinelOptions : public QGCOptions {
    Q_OBJECT

public:
    explicit SkySentinelOptions(SkySentinelCorePlugin* plugin, QObject* parent = nullptr);

    bool combineSettingsAndSetup() const final { return true; }
    bool showFirmwareUpgrade() const final { return false; }
    bool showPX4LogTransferOptions() const final { return false; }
    bool allowJoystickSelection() const final { return false; }
    bool multiVehicleEnabled() const final { return false; }
    bool useMobileFileDialog() const final { return false; }
    bool showSensorCalibrationAccel() const final { return false; }
    bool showSensorCalibrationAirspeed() const final { return false; }
    bool showSensorCalibrationCompass() const final { return false; }
    bool showSensorCalibrationGyro() const final { return false; }
    bool showSensorCalibrationLevel() const final { return false; }
    QGCFlyViewOptions* flyViewOptions() const final { return flyViewOptions_; }

private:
    SkySentinelCorePlugin* plugin_ = nullptr;
    SkySentinelFlyViewOptions* flyViewOptions_ = nullptr;
};
