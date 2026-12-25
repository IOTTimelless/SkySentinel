import QtQml.Models

import QGroundControl
import QGroundControl.Controls

// 区域 3（左侧）：工业管廊专用飞行快捷工具条
// 所有运动控制均严格通过 SafetyGatedCommandController -> Motion 服务执行（严禁直发原生 MAVLink）
ToolStripActionList {
    id: _root

    signal displayPreFlightChecklist

    readonly property var _safety: QGroundControl.corePlugin.safetyController

    model: [
        ToolStripAction {
            text: "起飞"
            enabled: _safety ? _safety.canSendWriteControl : false
            onTriggered: if (_safety) _safety.sendMotionCommand("TAKEOFF", 1.5, "toolstrip_takeoff")
        },
        ToolStripAction {
            text: "悬停"
            enabled: _safety ? _safety.canSendWriteControl : false
            onTriggered: if (_safety) _safety.sendMotionCommand("HOVER", 0.0, "toolstrip_hover")
        },
        ToolStripAction {
            text: "暂停"
            enabled: _safety ? _safety.canSendWriteControl : false
            onTriggered: if (_safety) _safety.sendMotionCommand("PAUSE", 0.0, "toolstrip_pause")
        },
        ToolStripAction {
            text: "继续"
            enabled: _safety ? _safety.canSendWriteControl : false
            onTriggered: if (_safety) _safety.sendMotionCommand("RESUME", 0.0, "toolstrip_resume")
        },
        ToolStripAction {
            text: "降落"
            enabled: _safety ? _safety.canSendWriteControl : false
            onTriggered: if (_safety) _safety.sendMotionCommand("LAND", 0.0, "toolstrip_land")
        },
        ToolStripAction {
            text: "地图快照"
            enabled: QGroundControl.corePlugin.bridgeClient ? QGroundControl.corePlugin.bridgeClient.connected : false
            onTriggered: if (_safety) _safety.saveMapSnapshot()
        }
    ]
}
