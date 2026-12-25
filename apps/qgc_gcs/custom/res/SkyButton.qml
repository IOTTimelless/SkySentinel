import QtQuick
import QtQuick.Controls

Button {
    id: control
    property color activeBg: "#0284C7"
    property color normalBg: "#1E293B"
    property color hoverBg: "#334155"
    property color disabledBg: "#0F172A"
    property color borderColor: "#475569"

    implicitHeight: 28
    leftPadding: 10
    rightPadding: 10
    topPadding: 3
    bottomPadding: 3

    background: Rectangle {
        radius: 4
        color: !control.enabled ? control.disabledBg
               : (control.highlighted ? control.activeBg
                  : (control.hovered ? control.hoverBg : control.normalBg))
        border.color: control.highlighted ? "#38BDF8" : control.borderColor
        border.width: 1
    }

    contentItem: Label {
        text: control.text
        font.pixelSize: 11
        font.bold: control.highlighted
        color: !control.enabled ? "#64748B" : "#F8FAFC"
        horizontalAlignment: Text.AlignHCenter
        verticalAlignment: Text.AlignVCenter
        elide: Text.ElideRight
    }
}
