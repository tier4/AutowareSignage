import QtQuick 2.9
import QtQuick.Controls 2.2

Rectangle {
    id: autonomousDrivingText
    visible: viewController.is_autonomous
    anchors.leftMargin: 20*viewController.size_ratio
    height: 60*viewController.size_ratio
    width: label.implicitWidth + height * 0.9
    radius: height / 2
    color: "#0068b6"

    FontMetrics {
        id: labelMetrics
        font: label.font
    }

    Text {
        id: label
        anchors.horizontalCenter: parent.horizontalCenter
        y: parent.height / 2 - (baselineOffset + labelMetrics.tightBoundingRect(text).y + labelMetrics.tightBoundingRect(text).height / 2)
        text: "自動運転中"
        color: "#ffffff"
        font.pixelSize: 38*viewController.size_ratio
        font.bold: true
    }
}
