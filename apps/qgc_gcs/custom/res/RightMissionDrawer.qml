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

    implicitWidth: collapsed ? 36 : 340
    color: theme.bgPanel
    border.color: theme.borderSubtle
    border.width: 1

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 8
        spacing: 8

        // Header + Collapse Toggle
        RowLayout {
            Layout.fillWidth: true
            Button {
                text: root.collapsed ? "◀" : "▶"
                implicitWidth: 26
                implicitHeight: 26
                onClicked: root.collapsed = !root.collapsed
            }
            Label {
                visible: !root.collapsed
                text: "CORRIDOR OPERATIONS"
                color: theme.accentCyan
                font.bold: true
                font.pixelSize: 12
                Layout.fillWidth: true
            }
        }

        // Tab Bar
        TabBar {
            id: tabBar
            visible: !root.collapsed
            Layout.fillWidth: true
            TabButton { text: "巡检" }
            TabButton { text: "探索" }
            TabButton { text: "复核 (" + (archiveStore ? archiveStore.anomalyCount : 0) + ")" }
        }

        StackLayout {
            visible: !root.collapsed
            Layout.fillWidth: true
            Layout.fillHeight: true
            currentIndex: tabBar.currentIndex

            // Tab 0: Inspection Mission Queue
            ColumnLayout {
                spacing: 6

                Label {
                    text: missionModel
                          ? ("Mission: " + (missionModel.missionId || "N/A") + " [" + missionModel.missionState + "]")
                          : "Mission: N/A"
                    color: theme.textPrimary
                    font.bold: true
                    font.pixelSize: 11
                }

                Label {
                    text: missionModel
                          ? ("Done " + missionModel.completedDevices + "/" + missionModel.totalDevices
                             + " | Abn: " + missionModel.abnormalDevices
                             + " | Fail: " + missionModel.failedDevices)
                          : "N/A"
                    color: theme.textSecondary
                    font.pixelSize: 10
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 4
                    Button {
                        text: "Start"
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (missionModel) missionModel.startMission("corridor_mission")
                    }
                    Button {
                        text: "Pause"
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (missionModel) missionModel.pauseMission()
                    }
                    Button {
                        text: "Resume"
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (missionModel) missionModel.resumeMission()
                    }
                    Button {
                        text: "Cancel"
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
                        height: 46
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
                                    text: deviceId + " (" + deviceType + ")"
                                    color: theme.textPrimary
                                    font.bold: true
                                    font.pixelSize: 11
                                    Layout.fillWidth: true
                                }
                                Label {
                                    text: lifecycleState
                                    color: theme.accentCyan
                                    font.pixelSize: 10
                                }
                            }
                            Label {
                                text: diagnosticStatus + (anomalyType !== "NONE" ? (" | " + anomalyType) : "")
                                color: diagnosticStatus === "ANOMALY_SUSPECTED" ? theme.statusDanger : theme.textSecondary
                                font.pixelSize: 10
                            }
                        }
                    }
                }
            }

            // Tab 1: Mode A Exploration & Handover
            ColumnLayout {
                spacing: 8

                Label {
                    text: explorationModel
                          ? ("Mode A State: " + explorationModel.explorationState)
                          : "Mode A: N/A"
                    color: theme.textPrimary
                    font.bold: true
                }
                Label {
                    text: explorationModel
                          ? ("Coverage: " + explorationModel.coveragePercent.toFixed(1) + "% | Frontiers: " + explorationModel.frontierCount)
                          : "N/A"
                    color: theme.textSecondary
                    font.pixelSize: 11
                }

                RowLayout {
                    Layout.fillWidth: true
                    Button {
                        text: "Start Exp"
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (explorationModel) explorationModel.startExploration()
                    }
                    Button {
                        text: "Cancel"
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (explorationModel) explorationModel.cancelExploration()
                    }
                    Button {
                        text: "Release"
                        Layout.fillWidth: true
                        enabled: safetyController ? safetyController.canSendWriteControl : false
                        onClicked: if (explorationModel) explorationModel.releaseExploration()
                    }
                }

                Rectangle { Layout.fillWidth: true; height: 1; color: theme.borderSubtle }

                Label {
                    text: explorationModel
                          ? ("Handover: " + explorationModel.handoverState
                             + "\nZone: " + (explorationModel.handoverZone || "N/A")
                             + " | Map: " + (explorationModel.handoverMapVersion || "N/A")
                             + "\nClearance: " + explorationModel.handoverMinClearanceM.toFixed(2) + " m")
                          : "Handover: N/A"
                    color: theme.textPrimary
                    font.pixelSize: 11
                }

                Button {
                    text: "Save Map Snapshot"
                    Layout.fillWidth: true
                    onClicked: if (explorationModel) explorationModel.saveSnapshot()
                }

                Label {
                    visible: explorationModel && explorationModel.lastSnapshotSha256.length > 0
                    text: explorationModel ? ("SHA256: " + explorationModel.lastSnapshotSha256.slice(0, 16) + "...") : ""
                    color: theme.statusOk
                    font.family: "Monospace"
                    font.pixelSize: 10
                }

                Item { Layout.fillHeight: true }
            }

            // Tab 2: Perception Archive & Anomaly Review
            ColumnLayout {
                spacing: 6

                Label {
                    text: archiveStore
                          ? ("Archived: " + archiveStore.totalRecordCount + " | Anomalies: " + archiveStore.anomalyCount)
                          : "Archive: N/A"
                    color: theme.textPrimary
                    font.bold: true
                    font.pixelSize: 11
                }

                ListView {
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    clip: true
                    spacing: 4
                    model: archiveStore ? archiveStore.recentRecords : []
                    delegate: Rectangle {
                        width: ListView.view.width
                        height: 68
                        radius: 4
                        color: theme.bgCard
                        border.color: modelData.diagnostic_status === "ANOMALY_SUSPECTED" ? theme.statusDanger : theme.borderSubtle

                        ColumnLayout {
                            anchors.fill: parent
                            anchors.margins: 6
                            spacing: 2
                            Label {
                                text: modelData.device_id + " | " + modelData.anomaly_type + " (" + modelData.review_status + ")"
                                color: theme.textPrimary
                                font.pixelSize: 10
                                font.bold: true
                                elide: Text.ElideRight
                                Layout.fillWidth: true
                            }
                            RowLayout {
                                spacing: 4
                                Button {
                                    text: "Confirm"
                                    implicitHeight: 22
                                    onClicked: archiveStore.updateReviewStatus(modelData.inspection_id, "CONFIRMED_ANOMALY", "HUD confirmed")
                                }
                                Button {
                                    text: "False+"
                                    implicitHeight: 22
                                    onClicked: archiveStore.updateReviewStatus(modelData.inspection_id, "FALSE_POSITIVE", "HUD dismissed")
                                }
                                Button {
                                    text: "Re-inspect"
                                    implicitHeight: 22
                                    onClicked: archiveStore.updateReviewStatus(modelData.inspection_id, "NEEDS_REINSPECTION", "HUD flagged")
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
