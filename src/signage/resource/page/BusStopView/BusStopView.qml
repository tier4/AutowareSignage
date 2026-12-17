import QtQuick 2.9
import QtQuick.Controls 2.2

Rectangle {
    id: busStopView
    width: viewController.monitor_width
    height: viewController.monitor_height

    property int page: 0
    // 発車までの時間の文言が無いときは、空白になる TimeRemaining を出さない
    readonly property int pageCount: viewController.display_phrase === "" ? 2 : 3
    readonly property int currentPage: page < pageCount ? page : 0

    Timer {
        interval: 10000
        running: true
        repeat: true
        onTriggered: {
            busStopView.page = (busStopView.currentPage + 1) % busStopView.pageCount
        }
    }

    BusStopName {
        visible: busStopView.currentPage === 0
    }

    BusStopRouteName {
        visible: busStopView.currentPage === 1
    }

    TimeRemaining {
        visible: busStopView.currentPage === 2
    }

    states: [
        State {
            name: "init"
            when: viewController.view_mode === "stopping"
            StateChangeScript {
                name: "init value"
                script: {
                    busStopView.page = 0
                }
            }
        }
    ]
}
