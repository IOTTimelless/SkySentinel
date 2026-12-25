import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var missionModel
    required property var explorationModel
    required property var archiveStore
    required property var safetyController
    required property var theme
    property bool collapsed: false
    property string lastExportNotice: ""

    implicitWidth: collapsed ? 36 : 350
    color: theme.bgPanel
    border.color: theme.borderSubtle
    border.width: 1

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 8
        spacing: 8

        // 标题与折叠按钮
        RowLayout {
            Layout.fillWidth: true
            SkyButton {
                text: root.collapsed ? "◀" : "▶"
                implicitWidth: 26
                implicitHeight: 26
                leftPadding: 4
                rightPadding: 4
                onClicked: root.collapsed = !root.collapsed
            }
            Label {
                visible: !root.collapsed
                text: "工业管廊作业面板"
                color: theme.accentCyan
                font.bold: true
                font.pixelSize: 13
                Layout.fillWidth: true
            }
        }

        // 页签切换栏
        TabBar {
            id: tabBar
            visible: !root.collapsed
            Layout.fillWidth: true
            background: Rectangle { color: "#0F172A"; radius: 4 }
            TabButton {
                text: "自动巡检"
                contentItem: Label {
                    text: parent.text
                    color: parent.checked ? "#FFFFFF" : "#94A3B8"
                    font.pixelSize: 11
                    font.bold: parent.checked
                    horizontalAlignment: Text.AlignHCenter
                    verticalAlignment: Text.AlignVCenter
                }
                background: Rectangle {
                    radius: 4
                    color: parent.checked ? "#0284C7" : "transparent"
                }
            }
            TabButton {
                text: "自主探索"
                contentItem: Label {
                    text: parent.text
                    color: parent.checked ? "#FFFFFF" : "#94A3B8"
                    font.pixelSize: 11
                    font.bold: parent.checked
                    horizontalAlignment: Text.AlignHCenter
                    verticalAlignment: Text.AlignVCenter
                }
                background: Rectangle {
                    radius: 4
                    color: parent.checked ? "#0284C7" : "transparent"
                }
            }
            TabButton {
                text: "异常复核(" + (archiveStore ? archiveStore.anomalyCount : 0) + ")"
                contentItem: Label {
                    text: parent.text
                    color: parent.checked ? "#FFFFFF" : "#94A3B8"
                    font.pixelSize: 11
                    font.bold: parent.checked
                    horizontalAlignment: Text.AlignHCenter
                    verticalAlignment: Text.AlignVCenter
                }
                background: Rectangle {
                    radius: 4
                    color: parent.checked ? "#0284C7" : "transparent"
                }
            }
        }

        StackLayout {
            visible: !root.collapsed
            Layout.fillWidth: true
            Layout.fillHeight: true
            currentIndex: tabBar.currentIndex

            // 页签 0：自动巡检任务队列
            ColumnLayout {
                spacing: 6

                Label {
                    text: missionModel
                          ? ("当前任务：" + (missionModel.missionId || "暂无任务") + " [" + theme.missionStateLabel(missionModel.missionState) + "]")
                          : "当前任务：暂无"
                    color: theme.textPrimary
                    font.bold: true
                    font.pixelSize: 11
                    elide: Text.ElideRight
                    Layout.fillWidth: true
                }

                Label {
                    text: missionModel
                          ? ("已完成 " + missionModel.completedDevices + "/" + missionModel.totalDevices
                             + " | 异常：" + missionModel.abnormalDevices
                             + " | 失败：" + missionModel.failedDevices)
                          : "暂无统计数据"
                    color: theme.textSecondary
                    font.pixelSize: 10
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 4
                    SkyButton {
                        text: "开始"
                        highlighted: true
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (missionModel) missionModel.startMission("corridor_mission")
                    }
                    SkyButton {
                        text: "暂停"
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (missionModel) missionModel.pauseMission()
                    }
                    SkyButton {
                        text: "继续"
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (missionModel) missionModel.resumeMission()
                    }
                    SkyButton {
                        text: "取消"
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (missionModel) missionModel.cancelMission()
                    }
                }

                ListView {
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    clip: true
                    spacing: 4
                    model: missionModel
                    delegate: Rectangle {
                        width: ListView.view.width
                        height: 48
                        radius: 4
                        color: theme.bgCard
                        border.color: diagnosticStatus === "ANOMALY_SUSPECTED" ? theme.statusDanger : theme.borderSubtle

                        ColumnLayout {
                            anchors.fill: parent
                            anchors.margins: 6
                            spacing: 2
                            RowLayout {
                                Layout.fillWidth: true
                                Label {
                                    text: deviceId + "（" + theme.deviceTypeLabel(deviceType) + "）"
                                    color: theme.textPrimary
                                    font.bold: true
                                    font.pixelSize: 11
                                    elide: Text.ElideRight
                                    Layout.fillWidth: true
                                }
                                Label {
                                    text: theme.lifecycleStateLabel(lifecycleState)
                                    color: theme.accentCyan
                                    font.pixelSize: 10
                                }
                            }
                            Label {
                                text: theme.diagnosticStatusLabel(diagnosticStatus)
                                      + (anomalyType !== "NONE" ? (" | " + theme.anomalyTypeLabel(anomalyType)) : "")
                                color: diagnosticStatus === "ANOMALY_SUSPECTED" ? theme.statusDanger : theme.textSecondary
                                font.pixelSize: 10
                            }
                        }
                    }
                }
            }

            // 页签 1：Mode A 自主探索与地图交接
            ColumnLayout {
                spacing: 8

                Label {
                    text: explorationModel
                          ? ("探索状态：" + theme.explorationStateLabel(explorationModel.explorationState))
                          : "探索状态：未连接"
                    color: theme.textPrimary
                    font.bold: true
                    font.pixelSize: 12
                }
                Label {
                    text: explorationModel
                          ? ("覆盖率：" + explorationModel.coveragePercent.toFixed(1) + "% | 前沿点：" + explorationModel.frontierCount + " 个")
                          : "暂无探索统计"
                    color: theme.textSecondary
                    font.pixelSize: 11
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 4
                    SkyButton {
                        text: "开始探索"
                        highlighted: true
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (explorationModel) explorationModel.startExploration()
                    }
                    SkyButton {
                        text: "取消"
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (explorationModel) explorationModel.cancelExploration()
                    }
                    SkyButton {
                        text: "释放控权"
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (explorationModel) explorationModel.releaseExploration()
                    }
                }

                Rectangle { Layout.fillWidth: true; height: 1; color: theme.borderSubtle }

                Label {
                    text: explorationModel
                          ? ("交接状态：" + theme.handoverStateLabel(explorationModel.handoverState)
                             + "\n作业区域：" + (explorationModel.handoverZone || "未指定")
                             + " | 地图版本：" + (explorationModel.handoverMapVersion || "无")
                             + "\n最小安全净空：" + explorationModel.handoverMinClearanceM.toFixed(2) + " 米")
                          : "交接状态：暂无数据"
                    color: theme.textPrimary
                    font.pixelSize: 11
                }

                SkyButton {
                    text: "保存版本化地图快照"
                    Layout.fillWidth: true
                    onClicked: if (explorationModel) explorationModel.saveSnapshot()
                }

                Label {
                    visible: explorationModel && explorationModel.lastSnapshotSha256.length > 0
                    text: explorationModel ? ("快照校验码：" + explorationModel.lastSnapshotSha256.slice(0, 16) + "...") : ""
                    color: theme.statusOk
                    font.family: "Monospace"
                    font.pixelSize: 10
                }

                Item { Layout.fillHeight: true }
            }

            // 页签 2：本地感知档案与异常复核
            ColumnLayout {
                spacing: 6

                RowLayout {
                    Layout.fillWidth: true
                    Label {
                        text: archiveStore
                              ? ("已归档：" + archiveStore.totalRecordCount + " 条 | 疑似异常：" + archiveStore.anomalyCount + " 条")
                              : "感知档案：未就绪"
                        color: theme.textPrimary
                        font.bold: true
                        font.pixelSize: 11
                        Layout.fillWidth: true
                    }
                    SkyButton {
                        text: "导出报告"
                        implicitHeight: 24
                        enabled: archiveStore && archiveStore.totalRecordCount > 0
                        onClicked: {
                            if (!archiveStore) return
                            var outPath = "/tmp/skysentinel_qgc_inspection_report.html"
                            var ok = archiveStore.exportHtmlReport(outPath)
                            root.lastExportNotice = ok ? ("已导出：" + outPath) : "报告导出失败"
                        }
                    }
                }

                Label {
                    visible: root.lastExportNotice.length > 0
                    text: root.lastExportNotice
                    color: theme.statusOk
                    font.pixelSize: 10
                    elide: Text.ElideMiddle
                    Layout.fillWidth: true
                }

                ListView {
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    clip: true
                    spacing: 4
                    model: archiveStore ? archiveStore.recentRecords : []
                    delegate: Rectangle {
                        width: ListView.view.width
                        height: 70
                        radius: 4
                        color: theme.bgCard
                        border.color: modelData.diagnostic_status === "ANOMALY_SUSPECTED" ? theme.statusDanger : theme.borderSubtle

                        ColumnLayout {
                            anchors.fill: parent
                            anchors.margins: 6
                            spacing: 3
                            Label {
                                text: modelData.device_id + " | " + theme.anomalyTypeLabel(modelData.anomaly_type)
                                      + "（" + theme.reviewStatusLabel(modelData.review_status) + "）"
                                color: theme.textPrimary
                                font.pixelSize: 10
                                font.bold: true
                                elide: Text.ElideRight
                                Layout.fillWidth: true
                            }
                            RowLayout {
                                spacing: 4
                                SkyButton {
                                    text: "确认异常"
                                    implicitHeight: 24
                                    onClicked: archiveStore.updateReviewStatus(modelData.inspection_id, "CONFIRMED_ANOMALY", "地面站人工确认异常")
                                }
                                SkyButton {
                                    text: "误报忽略"
                                    implicitHeight: 24
                                    onClicked: archiveStore.updateReviewStatus(modelData.inspection_id, "FALSE_POSITIVE", "地面站标记误报")
                                }
                                SkyButton {
                                    text: "申请复检"
                                    implicitHeight: 24
                                    onClicked: archiveStore.updateReviewStatus(modelData.inspection_id, "NEEDS_REINSPECTION", "地面站申请复检")
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
