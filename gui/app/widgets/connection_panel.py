from PySide6.QtWidgets import QComboBox, QGroupBox, QHBoxLayout, QLabel, QPushButton, QSpinBox


class ConnectionPanel(QGroupBox):
    def __init__(self) -> None:
        super().__init__("Connection")
        layout = QHBoxLayout(self)
        self.port = QComboBox()
        self.port.setMinimumWidth(240)
        self.refresh = QPushButton("Refresh ports")
        self.baud = QSpinBox()
        self.baud.setRange(1200, 3000000)
        self.baud.setValue(115200)
        self.connect_button = QPushButton("Connect")
        self.disconnect_button = QPushButton("Disconnect")
        self.disconnect_button.setEnabled(False)
        self.status = QLabel("Disconnected")
        self.status.setWordWrap(True)
        for widget in (self.port, self.refresh, QLabel("Baud"), self.baud,
                       self.connect_button, self.disconnect_button, self.status):
            layout.addWidget(widget)

    def set_ports(self, ports: list[tuple[str, str]]) -> None:
        selected = self.port.currentData()
        self.port.clear()
        for device, description in ports:
            self.port.addItem(f"{device} — {description}", device)
        index = self.port.findData(selected)
        if index >= 0:
            self.port.setCurrentIndex(index)

    def set_active(self, active: bool) -> None:
        for widget in (self.port, self.baud, self.connect_button):
            widget.setEnabled(not active)
        self.disconnect_button.setEnabled(active)
