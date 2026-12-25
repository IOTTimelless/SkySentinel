import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls
import SkySentinel.Map 1.0
import "qrc:/Custom/qml"

Item {
    id: root
    property var parentToolInsets
    property var totalToolInsets: _totalToolInsets
    property var mapControl

    property bool useLocalEnuMap: true
    property bool pipExpanded: false

    readonly property var bridgeClient: QGroundControl.corePlugin.bridgeClient
    readonly property var skyVehicle: QGroundControl.corePlugin.skySentinelVehicle
    readonly property var safetyController: QGroundControl.corePlugin.safetyController
    readonly property var missionModel: QGroundControl.corePlugin.missionModel
    readonly property var explorationModel: QGroundControl.corePlugin.explorationModel
    readonly property var archiveStore: QGroundControl.corePlugin.archiveStore

    SkySentinelTheme { id: theme }

    QGCToolInsets {
        id: _totalToolInsets
        leftEdgeTopInset: parentToolInsets ? parentToolInsets.leftEdgeTopInset : 0
        leftEdgeCenterInset: parentToolInsets ? parentToolInsets.leftEdgeCenterInset : 0
        leftEdgeBottomInset: parentToolInsets ? parentToolInsets.leftEdgeBottomInset : 0
        rightEdgeTopInset: rightDrawer.width + 8
        rightEdgeCenterInset: rightDrawer.width + 8
        rightEdgeBottomInset: rightDrawer.width + 8
        topEdgeLeftInset: topSafetyBar.height + 4
        topEdgeCenterInset: topSafetyBar.height + 4
        topEdgeRightInset: topSafetyBar.height + 4
        bottomEdgeLeftInset: bottomBar.height + 4
        bottomEdgeCenterInset: bottomBar.height + 4
        bottomEdgeRightInset: bottomBar.height + 4
    }

    // Region 2 (Center): Local ENU 2D Metric Canvas (default ON, toggleable to native QGC map)
    LocalEnuMapItem {
        id: localEnuMap
        anchors.fill: parent
        visible: root.useLocalEnuMap
        gtOverlayEnabled: bridgeClient ? bridgeClient.gtOverlayEnabled : false
    }

    // Wire bridge & vehicle signals to LocalEnuMapItem
    Connections {
        target: skyVehicle
        function onPoseUpdated(x, y, z, yawRad) {
            localEnuMap.setDronePose(x, y, z, yawRad)
        }
    }
    Connections {
        target: bridgeClient
        function onMapSliceReceived(params) {
            localEnuMap.applyMapSlice(params)
        }
        function onMissionSummaryReceived(params) {
            localEnuMap.applyMissionSummaryMarkers(params)
        }
        function onGtPoseReceived(params) {
            // Evaluation-only overlay; never touches primary vehicle pose
            localEnuMap.appendGtEvaluationPose(params)
        }
    }

    // Region 1 (Top): Telemetry & Safety Mode Bar
    TopSafetyBar {
        id: topSafetyBar
        anchors.top: parent.top
        anchors.left: parent.left
        anchors.right: parent.right
        bridgeClient: root.bridgeClient
        vehicle: root.skyVehicle
        safetyController: root.safetyController
        theme: theme
    }

    // Map / Layer Quick Controls Floating Strip (Top-Left below TopSafetyBar)
    RowLayout {
        id: mapControlsBar
        anchors.top: topSafetyBar.bottom
        anchors.left: parent.left
        anchors.leftMargin: 76
        anchors.topMargin: 8
        spacing: 6

        Button {
            text: root.useLocalEnuMap ? "Map: ENU 2D" : "Map: QGC Native"
            onClicked: root.useLocalEnuMap = !root.useLocalEnuMap
        }
        Button {
            visible: root.useLocalEnuMap
            text: localEnuMap.followDrone ? "Follow: ON" : "Follow: OFF"
            onClicked: localEnuMap.followDrone = !localEnuMap.followDrone
        }
        Button {
            visible: root.useLocalEnuMap
            text: "Grid: " + (localEnuMap.showOccupancyGrid ? "ON" : "OFF")
            onClicked: localEnuMap.showOccupancyGrid = !localEnuMap.showOccupancyGrid
        }
        Button {
            visible: root.useLocalEnuMap
            text: "GT Eval: " + (bridgeClient && bridgeClient.gtOverlayEnabled ? "ON" : "OFF")
            onClicked: if (bridgeClient) bridgeClient.setGtOverlayEnabled(!bridgeClient.gtOverlayEnabled)
        }
    }

    // Region 4 (Right): Collapsible Mission / Exploration / Anomaly Review Drawer
    RightMissionDrawer {
        id: rightDrawer
        anchors.top: topSafetyBar.bottom
        anchors.bottom: bottomBar.top
        anchors.right: parent.right
        missionModel: root.missionModel
        explorationModel: root.explorationModel
        archiveStore: root.archiveStore
        safetyController: root.safetyController
        theme: theme
    }

    // Region 2b (Bottom-Left): PiP Video Overlay (RAW / ANNOTATED switchable)
    PipVideoOverlay {
        id: pipOverlay
        anchors.left: parent.left
        anchors.bottom: bottomBar.top
        anchors.leftMargin: 76
        anchors.bottomMargin: 12
        bridgeClient: root.bridgeClient
        theme: theme
        expanded: root.pipExpanded
        onToggleExpandRequested: root.pipExpanded = !root.pipExpanded
    }

    // Region 5 (Bottom): 5-Stage AbortPhase Timeline & Safety Event Strip
    BottomAbortEventBar {
        id: bottomBar
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.bottom: parent.bottom
        vehicle: root.skyVehicle
        safetyController: root.safetyController
        theme: theme
    }
}
