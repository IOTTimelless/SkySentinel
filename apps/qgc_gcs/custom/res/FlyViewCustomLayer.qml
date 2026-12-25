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

    readonly property var corePlugin: QGroundControl.corePlugin
    readonly property var bridgeClient: corePlugin.bridgeClient
    readonly property var skyVehicle: corePlugin.skySentinelVehicle
    readonly property var safetyController: corePlugin.safetyController
    readonly property var missionModel: corePlugin.missionModel
    readonly property var explorationModel: corePlugin.explorationModel
    readonly property var archiveStore: corePlugin.archiveStore

    SkySentinelTheme { id: theme }

    function selectDomesticMap(styleId) {
        root.useLocalEnuMap = false
        if (corePlugin && corePlugin.setDomesticMapStyle) {
            corePlugin.setDomesticMapStyle(styleId)
        }
        if (mapControl) {
            // 防止仿真 PX4 默认苏黎世 GPS 坐标把国内地图拉回海外
            if (mapControl.allowVehicleLocationCenter !== undefined) {
                mapControl.allowVehicleLocationCenter = false
            }
            if (mapControl._disableVehicleTracking !== undefined) {
                mapControl._disableVehicleTracking = true
            }
            if (mapControl.firstVehiclePositionReceived !== undefined) {
                mapControl.firstVehiclePositionReceived = false
            }
            if (mapControl.updateActiveMapType) {
                mapControl.updateActiveMapType()
            }
            if (mapControl.clearData) {
                mapControl.clearData()
            }
            recenterChinaMap()
            chinaRecenterTimer.restart()
        }
    }

    function recenterChinaMap() {
        if (mapControl && corePlugin && corePlugin.defaultChinaCoordinate) {
            if (mapControl._disableVehicleTracking !== undefined) {
                mapControl._disableVehicleTracking = true
            }
            var chinaCoord = corePlugin.defaultChinaCoordinate()
            QGroundControl.flightMapPosition = chinaCoord
            QGroundControl.flightMapZoom = 15
            mapControl.center = chinaCoord
            mapControl.zoomLevel = 15
        }
    }

    Timer {
        id: chinaRecenterTimer
        interval: 250
        repeat: false
        onTriggered: {
            if (!root.useLocalEnuMap) {
                root.recenterChinaMap()
            }
        }
    }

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

    // 区域 2（中央）：局部 ENU 2D 栅格地图画布（可与国内高德底图一键切换）
    LocalEnuMapItem {
        id: localEnuMap
        anchors.fill: parent
        visible: root.useLocalEnuMap
        gtOverlayEnabled: bridgeClient ? bridgeClient.gtOverlayEnabled : false
    }

    // 桥接信号与局部地图绑定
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
            // 仅用于离线误差评估，不触碰主控制位姿
            localEnuMap.appendGtEvaluationPose(params)
        }
    }

    // 区域 1（顶部）：遥测与安全门禁状态栏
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

    // 地图图层与国内高德底图快捷切换条（自适应宽度，绝不与右侧作业面板重叠）
    Rectangle {
        id: mapControlsCard
        anchors.top: topSafetyBar.bottom
        anchors.left: parent.left
        anchors.leftMargin: 64
        anchors.right: rightDrawer.left
        anchors.rightMargin: 10
        anchors.topMargin: 8
        radius: 6
        color: theme.bgPanel
        border.color: theme.borderSubtle
        border.width: 1
        implicitHeight: mapControlsFlow.implicitHeight + 12

        Flow {
            id: mapControlsFlow
            anchors.left: parent.left
            anchors.right: parent.right
            anchors.verticalCenter: parent.verticalCenter
            anchors.margins: 6
            spacing: 6

            SkyButton {
                text: "局部栅格"
                highlighted: root.useLocalEnuMap
                onClicked: root.useLocalEnuMap = true
            }
            SkyButton {
                text: "高德标准地图"
                highlighted: !root.useLocalEnuMap && corePlugin && corePlugin.domesticMapStyle === "amap_street"
                onClicked: root.selectDomesticMap("amap_street")
            }
            SkyButton {
                text: "高德卫星影像"
                highlighted: !root.useLocalEnuMap && corePlugin && corePlugin.domesticMapStyle === "amap_satellite"
                onClicked: root.selectDomesticMap("amap_satellite")
            }
            SkyButton {
                text: "高德路网"
                highlighted: !root.useLocalEnuMap && corePlugin && corePlugin.domesticMapStyle === "amap_road"
                onClicked: root.selectDomesticMap("amap_road")
            }
            SkyButton {
                visible: root.useLocalEnuMap
                text: localEnuMap.followDrone ? "跟随机身：开" : "跟随机身：关"
                highlighted: localEnuMap.followDrone
                onClicked: localEnuMap.followDrone = !localEnuMap.followDrone
            }
            SkyButton {
                visible: root.useLocalEnuMap
                text: "居中机身"
                onClicked: localEnuMap.recenterOnDrone()
            }
            SkyButton {
                visible: root.useLocalEnuMap
                text: "栅格：" + (localEnuMap.showOccupancyGrid ? "显" : "隐")
                highlighted: localEnuMap.showOccupancyGrid
                onClicked: localEnuMap.showOccupancyGrid = !localEnuMap.showOccupancyGrid
            }
            SkyButton {
                visible: root.useLocalEnuMap
                text: "真值评估(GT)：" + (bridgeClient && bridgeClient.gtOverlayEnabled ? "开" : "关")
                highlighted: bridgeClient && bridgeClient.gtOverlayEnabled
                onClicked: if (bridgeClient) bridgeClient.setGtOverlayEnabled(!bridgeClient.gtOverlayEnabled)
            }
            SkyButton {
                visible: !root.useLocalEnuMap
                text: "定位中国示范区"
                onClicked: root.recenterChinaMap()
            }
            Label {
                visible: !root.useLocalEnuMap
                height: 28
                verticalAlignment: Text.AlignVCenter
                text: "  国内在线底图：" + (corePlugin ? corePlugin.domesticMapLabel : "高德标准地图")
                color: theme.accentCyan
                font.pixelSize: 11
            }
        }
    }

    // 区域 4（右侧）：可折叠工业管廊作业抽屉（自动巡检 / 自主探索 / 异常复核）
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

    // 区域 2b（左下）：机载画面画中画控件（支持原始画面 / AI 标注切换）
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

    // 区域 5（底部）：5 阶段安全中止时间轴与门禁反馈栏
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
