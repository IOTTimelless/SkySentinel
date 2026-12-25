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
        spacing: 8

        Label {
            text: "安全中止阶段："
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
                implicitWidth: stageLbl.implicitWidth + 12
                color: active
                       ? (modelData === "NONE" ? "#1E293B" : (modelData === "SAFE_EXIT_COMPLETE" ? "#14532D" : "#991B1B"))
                       : "#0F172A"
                border.color: active ? theme.accentCyan : theme.borderSubtle

                Label {
                    id: stageLbl
                    anchors.centerIn: parent
                    text: theme.abortPhaseLabel(modelData)
                    color: active ? "#FFFFFF" : theme.textSecondary
                    font.pixelSize: 10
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
                    return "门禁提示：" + safetyController.lastGateReason
                }
                if (safetyController && safetyController.lastCommandMessage.length > 0) {
                    return "指令回执 [" + theme.errorCodeLabel(safetyController.lastErrorCode) + "]：" + safetyController.lastCommandMessage
                }
                return "系统就绪 — 运动控制模块为唯一控制源（已锁定禁止实机飞行控制）"
            }
            color: (safetyController && safetyController.lastGateReason.length > 0)
                   ? theme.statusWarn
                   : theme.textSecondary
            font.pixelSize: 11
        }
    }
}
