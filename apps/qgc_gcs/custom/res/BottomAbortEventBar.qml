import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var vehicle
    required property var safetyController
    required property var theme

    readonly property var abortStages: [
        "NONE",
        "MISSION_ABORTED",
        "HANDOVER_REQUESTED",
        "AWAITING_PX4_CONFIRMATION",
        "SAFE_EXIT_COMPLETE"
    ]

    implicitHeight: 40
    color: theme.bgPanel
    border.color: theme.borderSubtle
    border.width: 1

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 12
        anchors.rightMargin: 12
        spacing: 10

        Label {
            text: "ABORT PHASE:"
            color: theme.textSecondary
            font.pixelSize: 10
            font.bold: true
        }

        Repeater {
            model: root.abortStages
            delegate: Rectangle {
                readonly property bool active: vehicle && vehicle.abortPhase === modelData
                radius: 3
                implicitHeight: 22
                implicitWidth: stageLbl.implicitWidth + 10
                color: active
                       ? (modelData === "NONE" ? "#1E293B" : (modelData === "SAFE_EXIT_COMPLETE" ? "#14532D" : "#991B1B"))
                       : "#0F172A"
                border.color: active ? theme.accentCyan : theme.borderSubtle

                Label {
                    id: stageLbl
                    anchors.centerIn: parent
                    text: modelData
                    color: active ? "#FFFFFF" : theme.textSecondary
                    font.pixelSize: 9
                    font.bold: active
                }
            }
        }

        Rectangle { width: 1; Layout.fillHeight: true; color: theme.borderSubtle }

        Label {
            Layout.fillWidth: true
            elide: Text.ElideRight
            text: {
                if (safetyController && safetyController.lastGateReason.length > 0) {
                    return "GATE: " + safetyController.lastGateReason
                }
                if (safetyController && safetyController.lastCommandMessage.length > 0) {
                    return "CMD [" + safetyController.lastErrorCode + "]: " + safetyController.lastCommandMessage
                }
                return "Ready — Motion is sole control authority (enable_real_control=false)"
            }
            color: (safetyController && safetyController.lastGateReason.length > 0)
                   ? theme.statusWarn
                   : theme.textSecondary
            font.pixelSize: 11
        }
    }
}
