import QtQuick 2.15
import QtQuick.Controls 2.15

Rectangle {
  id: root
  implicitWidth: 270
  implicitHeight: content.implicitHeight + 24
  color: "#252a30"
  radius: 6

  Column {
    id: content
    anchors.fill: parent
    anchors.margins: 12
    spacing: 8

    Label {
      text: "W/S: drive   A/D: turn   Space: brake"
      color: "white"
    }

    Button {
      id: armButton
      width: parent.width
      text: TankKeyboard.armed ? "Disarm keyboard" : "Arm keyboard"
      onClicked: TankKeyboard.ToggleArmed()
    }

    Label {
      width: parent.width
      color: TankKeyboard.armed ? "#8ee28e" : "#cccccc"
      text: TankKeyboard.armed
            ? "ARMED — keyboard controls active"
            : "DISARMED — keyboard controls inactive"
      wrapMode: Text.WordWrap
    }
  }
}
