import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridgeClient
    required property var theme
    property bool expanded: false
    signal toggleExpandRequested()

    implicitWidth: expanded ? 640 : 300
    implicitHeight: expanded ? 400 : 196
    radius: 6
    color: theme.bgCard
    border.color: theme.borderSubtle
    border.width: 1
    clip: true

    ColumnLayout {
        anchors.fill: parent
        spacing: 0

        // PiP Header Bar
        Rectangle {
            Layout.fillWidth: true
            implicitHeight: 28
            color: "#0F172A"

            RowLayout {
                anchors.fill: parent
                anchors.leftMargin: 8
                anchors.rightMargin: 6
                spacing: 6

                Label {
                    text: "CAM: " + (bridgeClient ? bridgeClient.activeVideoSource : "N/A")
                    color: theme.accentCyan
                    font.pixelSize: 11
                    font.bold: true
                    Layout.fillWidth: true
                }

                Button {
                    text: "RAW"
                    implicitHeight: 22
                    enabled: bridgeClient ? bridgeClient.connected : false
                    highlighted: bridgeClient && bridgeClient.activeVideoSource === "RAW"
                    onClicked: if (bridgeClient) bridgeClient.setVideoSource("RAW")
                }

                Button {
                    text: "ANNO"
                    implicitHeight: 22
                    enabled: bridgeClient ? bridgeClient.connected : false
                    highlighted: bridgeClient && bridgeClient.activeVideoSource === "ANNOTATED"
                    onClicked: if (bridgeClient) bridgeClient.setVideoSource("ANNOTATED")
                }

                Button {
                    text: root.expanded ? "PiP" : "Max"
                    implicitHeight: 22
                    onClicked: root.toggleExpandRequested()
                }
            }
        }

        // Video Viewport Placeholder / Status Surface (QGC VideoManager renders native RTP H.264 stream)
        Rectangle {
            Layout.fillWidth: true
            Layout.fillHeight: true
            color: "#020617"

            ColumnLayout {
                anchors.centerIn: parent
                spacing: 4

                Label {
                    Layout.alignment: Qt.AlignHCenter
                    text: (bridgeClient && bridgeClient.connected)
                          ? ("STREAM READY: " + bridgeClient.videoCodec)
                          : "VIDEO STREAM: N/A / OFFLINE"
                    color: (bridgeClient && bridgeClient.connected) ? theme.statusOk : theme.textSecondary
                    font.pixelSize: 11
                    font.bold: true
                }

                Label {
                    Layout.alignment: Qt.AlignHCenter
                    text: (bridgeClient && bridgeClient.connected)
                          ? bridgeClient.videoStreamUri
                          : "Waiting for ros2_gst_video_bridge"
                    color: theme.textSecondary
                    font.family: "Monospace"
                    font.pixelSize: 10
                }
            }
        }
    }
}
