import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridgeClient
    required property var vehicle
    required property var safetyController
    required property var theme

    implicitHeight: 52
    color: theme.bgPanel
    border.color: theme.borderSubtle
    border.width: 1

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 12
        anchors.rightMargin: 12
        spacing: 12

        // Brand + Real-Control Lock Badge
        ColumnLayout {
            spacing: 0
            Label {
                text: "SKYSENTINEL GCS"
                color: theme.accentCyan
                font.pixelSize: 13
                font.bold: true
            }
            Label {
                text: "real_ctrl=false | MAVLink-TX:LOCKED"
                color: theme.textSecondary
                font.pixelSize: 9
            }
        }

        // Link State Pill
        Rectangle {
            radius: 4
            color: bridgeClient && bridgeClient.connected ? "#14532D" : "#7F1D1D"
            border.color: bridgeClient && bridgeClient.connected ? theme.statusOk : theme.statusDanger
            implicitWidth: linkLbl.implicitWidth + 16
            implicitHeight: 26
            Label {
                id: linkLbl
                anchors.centerIn: parent
                text: bridgeClient ? ("IPC: " + bridgeClient.linkState) : "IPC: OFFLINE"
                color: theme.textPrimary
                font.pixelSize: 11
                font.bold: true
            }
        }

        // Authority Mode Badge
        Rectangle {
            radius: 4
            color: vehicle ? theme.modeColor(vehicle.backendMode, vehicle.telemetryFresh) : theme.modeOffline
            implicitWidth: modeLbl.implicitWidth + 18
            implicitHeight: 28
            Label {
                id: modeLbl
                anchors.centerIn: parent
                text: vehicle && vehicle.telemetryFresh
                      ? (vehicle.backendMode + (vehicle.backendMode === "OBSERVE_ONLY" ? " (READ-ONLY)" : ""))
                      : "N/A / OFFLINE"
                color: "#FFFFFF"
                font.pixelSize: 11
                font.bold: true
            }
        }

        // Health & EKF-EV (No GPS!)
        ColumnLayout {
            spacing: 1
            Label {
                text: vehicle && vehicle.telemetryFresh
                      ? ("STATE: " + vehicle.motionState + " | MAP: " + vehicle.mapRevision)
                      : "STATE: N/A | MAP: N/A"
                color: theme.textPrimary
                font.pixelSize: 11
            }
            Label {
                text: vehicle && vehicle.telemetryFresh
                      ? ("HEALTH: " + (vehicle.healthOk ? "OK" : "FAIL")
                         + " | EKF-EV: " + (vehicle.ekfEvActive ? "ACTIVE" : "OFF")
                         + " | NO-GPS ENU")
                      : "HEALTH: N/A | EKF-EV: N/A"
                color: (vehicle && vehicle.telemetryFresh && vehicle.healthOk) ? theme.statusOk : theme.statusWarn
                font.pixelSize: 10
            }
        }

        // ENU Kinematics
        ColumnLayout {
            spacing: 1
            Layout.fillWidth: true
            Label {
                text: vehicle && vehicle.telemetryFresh
                      ? ("ENU: (" + vehicle.posX.toFixed(2) + ", " + vehicle.posY.toFixed(2) + ", " + vehicle.posZ.toFixed(2) + ") m")
                      : "ENU: N/A"
                color: theme.textPrimary
                font.family: "Monospace"
                font.pixelSize: 11
            }
            Label {
                text: vehicle && vehicle.telemetryFresh
                      ? ("SPD: " + vehicle.groundSpeedMps.toFixed(2) + " m/s | GOAL: "
                         + vehicle.distanceToGoalM.toFixed(2) + " m | YAW_ERR: "
                         + (vehicle.yawErrorRad * 57.2958).toFixed(1) + "°")
                      : "SPD: N/A | GOAL: N/A"
                color: theme.textSecondary
                font.family: "Monospace"
                font.pixelSize: 10
            }
        }

        // Persistent Emergency ABORT (Two-Step Confirmation)
        Button {
            id: abortBtn
            text: safetyController && safetyController.abortConfirmationPending
                  ? "CONFIRM ABORT!"
                  : "E-STOP ABORT"
            enabled: safetyController ? safetyController.canSendAbort : false
            implicitHeight: 34
            implicitWidth: 132
            background: Rectangle {
                radius: 4
                color: !abortBtn.enabled ? "#334155"
                       : (safetyController && safetyController.abortConfirmationPending ? "#991B1B" : "#DC2626")
                border.color: "#FCA5A5"
                border.width: abortBtn.enabled ? 1.5 : 0
            }
            contentItem: Label {
                text: abortBtn.text
                color: abortBtn.enabled ? "#FFFFFF" : "#94A3B8"
                font.bold: true
                font.pixelSize: 12
                horizontalAlignment: Text.AlignHCenter
                verticalAlignment: Text.AlignVCenter
            }
            onClicked: {
                if (!safetyController) return
                if (safetyController.abortConfirmationPending) {
                    safetyController.confirmAndSendAbort("hud_top_bar_estop")
                } else {
                    safetyController.requestAbortConfirmation()
                }
            }
        }

        Button {
            visible: safetyController ? safetyController.abortConfirmationPending : false
            text: "Cancel"
            implicitHeight: 34
            onClicked: if (safetyController) safetyController.cancelAbortConfirmation()
        }
    }
}
