import QtQml.Models

import QGroundControl
import QGroundControl.Controls

// Region 3 (Left): Simplified Industrial Corridor ToolStrip
// All motion actions are strictly routed through SafetyGatedCommandController -> Motion (NEVER native MAVLink!)
ToolStripActionList {
    id: _root

    signal displayPreFlightChecklist

    readonly property var _safety: QGroundControl.corePlugin.safetyController

    model: [
        ToolStripAction {
            text: qsTr("Takeoff")
            enabled: _safety ? _safety.canSendWriteControl : false
            onTriggered: if (_safety) _safety.sendMotionCommand("TAKEOFF", 1.5, "toolstrip_takeoff")
        },
        ToolStripAction {
            text: qsTr("Hover")
            enabled: _safety ? _safety.canSendWriteControl : false
            onTriggered: if (_safety) _safety.sendMotionCommand("HOVER", 0.0, "toolstrip_hover")
        },
        ToolStripAction {
            text: qsTr("Pause")
            enabled: _safety ? _safety.canSendWriteControl : false
            onTriggered: if (_safety) _safety.sendMotionCommand("PAUSE", 0.0, "toolstrip_pause")
        },
        ToolStripAction {
            text: qsTr("Resume")
            enabled: _safety ? _safety.canSendWriteControl : false
            onTriggered: if (_safety) _safety.sendMotionCommand("RESUME", 0.0, "toolstrip_resume")
        },
        ToolStripAction {
            text: qsTr("Land")
            enabled: _safety ? _safety.canSendWriteControl : false
            onTriggered: if (_safety) _safety.sendMotionCommand("LAND", 0.0, "toolstrip_land")
        },
        ToolStripAction {
            text: qsTr("Snapshot")
            enabled: QGroundControl.corePlugin.bridgeClient ? QGroundControl.corePlugin.bridgeClient.connected : false
            onTriggered: if (_safety) _safety.saveMapSnapshot()
        }
    ]
}
