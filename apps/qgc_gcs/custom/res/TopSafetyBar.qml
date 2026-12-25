import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridgeClient
    required property var vehicle
    required property var safetyController
    required property var theme

    implicitHeight: 54
    color: theme.bgPanel
    border.color: theme.borderSubtle
    border.width: 1

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 12
        anchors.rightMargin: 12
        spacing: 12

        // 品牌标识与实机安全锁
        ColumnLayout {
            spacing: 1
            Label {
                text: "天哨工业巡检地面站"
                color: theme.accentCyan
                font.pixelSize: 13
                font.bold: true
            }
            Label {
                text: "实机控权锁定 | 禁止直发 MAVLink"
                color: theme.textSecondary
                font.pixelSize: 9
            }
        }

        // 桥接链路状态胶囊
        Rectangle {
            radius: 4
            color: bridgeClient && bridgeClient.connected ? "#14532D" : "#7F1D1D"
            border.color: bridgeClient && bridgeClient.connected ? theme.statusOk : theme.statusDanger
            implicitWidth: linkLbl.implicitWidth + 16
            implicitHeight: 26
            Label {
                id: linkLbl
                anchors.centerIn: parent
                text: "桥接：" + (bridgeClient ? theme.linkStateLabel(bridgeClient.linkState) : "已断开")
                color: theme.textPrimary
                font.pixelSize: 11
                font.bold: true
            }
        }

        // 运行权限模式徽章
        Rectangle {
            radius: 4
            color: vehicle ? theme.modeColor(vehicle.backendMode, vehicle.telemetryFresh) : theme.modeOffline
            implicitWidth: modeLbl.implicitWidth + 18
            implicitHeight: 28
            Label {
                id: modeLbl
                anchors.centerIn: parent
                text: vehicle ? theme.backendModeLabel(vehicle.backendMode, vehicle.telemetryFresh) : "离线 / 无遥测"
                color: "#FFFFFF"
                font.pixelSize: 11
                font.bold: true
            }
        }

        // 状态、健康与视觉里程计（无 GPS）
        ColumnLayout {
            spacing: 1
            Layout.maximumWidth: 270
            Label {
                readonly property string shortMapRev: (vehicle && vehicle.mapRevision && vehicle.mapRevision.length > 8)
                                                      ? vehicle.mapRevision.slice(0, 8)
                                                      : (vehicle && vehicle.mapRevision ? vehicle.mapRevision : "未知")
                text: vehicle && vehicle.telemetryFresh
                      ? ("状态：" + theme.motionStateLabel(vehicle.motionState) + " | 地图：" + shortMapRev)
                      : "状态：离线 | 地图：未知"
                color: theme.textPrimary
                font.pixelSize: 11
                elide: Text.ElideRight
                Layout.fillWidth: true
            }
            Label {
                text: vehicle && vehicle.telemetryFresh
                      ? ("健康：" + (vehicle.healthOk ? "正常" : "异常")
                         + " | 视觉里程计：" + (vehicle.ekfEvActive ? "激活" : "未激活")
                         + " | 无GPS定位")
                      : "健康：离线 | 视觉里程计：未连接"
                color: (vehicle && vehicle.telemetryFresh && vehicle.healthOk) ? theme.statusOk : theme.statusWarn
                font.pixelSize: 10
                elide: Text.ElideRight
                Layout.fillWidth: true
            }
        }

        // 局部 ENU 坐标与运动学信息
        ColumnLayout {
            spacing: 1
            Layout.fillWidth: true
            Layout.minimumWidth: 160
            Label {
                text: vehicle && vehicle.telemetryFresh
                      ? ("局部坐标(ENU)：(" + vehicle.posX.toFixed(2) + ", " + vehicle.posY.toFixed(2) + ", " + vehicle.posZ.toFixed(2) + ") m")
                      : "局部坐标(ENU)：等待遥测"
                color: theme.textPrimary
                font.family: "Monospace"
                font.pixelSize: 11
                elide: Text.ElideRight
                Layout.fillWidth: true
            }
            Label {
                text: vehicle && vehicle.telemetryFresh
                      ? ("地速：" + vehicle.groundSpeedMps.toFixed(2) + " m/s | 距目标："
                         + vehicle.distanceToGoalM.toFixed(2) + " m | 航向差："
                         + (vehicle.yawErrorRad * 57.2958).toFixed(1) + "°")
                      : "地速：-- | 距目标：-- | 航向差：--"
                color: theme.textSecondary
                font.family: "Monospace"
                font.pixelSize: 10
                elide: Text.ElideRight
                Layout.fillWidth: true
            }
        }

        // 常驻紧急中止按钮（两步确认）
        Button {
            id: abortBtn
            text: safetyController && safetyController.abortConfirmationPending
                  ? "确认紧急中止！"
                  : "紧急中止"
            enabled: safetyController ? safetyController.canSendAbort : false
            implicitHeight: 34
            implicitWidth: 116
            Layout.minimumWidth: 110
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

        SkyButton {
            visible: safetyController ? safetyController.abortConfirmationPending : false
            text: "取消"
            implicitHeight: 34
            onClicked: if (safetyController) safetyController.cancelAbortConfirmation()
        }
    }
}
