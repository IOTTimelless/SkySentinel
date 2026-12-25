import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridgeClient
    required property var theme
    property bool expanded: false
    signal toggleExpandRequested()

    implicitWidth: expanded ? 640 : 320
    implicitHeight: expanded ? 400 : 196
    radius: 6
    color: theme.bgCard
    border.color: theme.borderSubtle
    border.width: 1
    clip: true

    ColumnLayout {
        anchors.fill: parent
        spacing: 0

        // 画中画标题栏
        Rectangle {
            Layout.fillWidth: true
            implicitHeight: 34
            color: "#0F172A"

            RowLayout {
                anchors.fill: parent
                anchors.leftMargin: 8
                anchors.rightMargin: 6
                spacing: 4

                Label {
                    text: "机载视频"
                    color: theme.accentCyan
                    font.pixelSize: 11
                    font.bold: true
                    Layout.fillWidth: true
                    elide: Text.ElideRight
                }

                SkyButton {
                    text: "原始"
                    implicitHeight: 24
                    leftPadding: 8
                    rightPadding: 8
                    enabled: bridgeClient ? bridgeClient.connected : false
                    highlighted: bridgeClient && bridgeClient.activeVideoSource === "RAW"
                    onClicked: if (bridgeClient) bridgeClient.setVideoSource("RAW")
                }

                SkyButton {
                    text: "标注"
                    implicitHeight: 24
                    leftPadding: 8
                    rightPadding: 8
                    enabled: bridgeClient ? bridgeClient.connected : false
                    highlighted: bridgeClient && bridgeClient.activeVideoSource === "ANNOTATED"
                    onClicked: if (bridgeClient) bridgeClient.setVideoSource("ANNOTATED")
                }

                SkyButton {
                    text: root.expanded ? "缩小" : "放大"
                    implicitHeight: 24
                    leftPadding: 8
                    rightPadding: 8
                    onClicked: root.toggleExpandRequested()
                }
            }
        }

        // 视频流状态与地址显示区
        Rectangle {
            Layout.fillWidth: true
            Layout.fillHeight: true
            color: "#020617"

            ColumnLayout {
                anchors.centerIn: parent
                spacing: 6

                Label {
                    Layout.alignment: Qt.AlignHCenter
                    text: (bridgeClient && bridgeClient.connected)
                          ? ("视频推流就绪（" + bridgeClient.videoCodec + "）")
                          : "视频流未连接 / 等待推流"
                    color: (bridgeClient && bridgeClient.connected) ? theme.statusOk : theme.textSecondary
                    font.pixelSize: 12
                    font.bold: true
                }

                Label {
                    Layout.alignment: Qt.AlignHCenter
                    text: (bridgeClient && bridgeClient.connected)
                          ? ("当前通道：" + theme.videoSourceLabel(bridgeClient.activeVideoSource))
                          : "等待容器内视频桥接服务启动"
                    color: theme.textPrimary
                    font.pixelSize: 11
                }

                Label {
                    Layout.alignment: Qt.AlignHCenter
                    text: (bridgeClient && bridgeClient.connected)
                          ? bridgeClient.videoStreamUri
                          : "udp://127.0.0.1:5600"
                    color: theme.textSecondary
                    font.family: "Monospace"
                    font.pixelSize: 10
                }
            }
        }
    }
}
