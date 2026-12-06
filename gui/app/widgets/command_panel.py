from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QCheckBox, QComboBox, QGridLayout, QGroupBox,
                               QLabel, QLineEdit, QPushButton, QSpinBox)
from app.protocol import COMMANDS


class CommandPanel(QGroupBox):
    send = Signal(str)

    def __init__(self) -> None:
        super().__init__("Command — RAW JSON read/write")
        layout = QGridLayout(self)
        self.input = QLineEdit('{"T":211}')
        self.input.setMaxLength(512)
        self.send_button = QPushButton("Send")
        self.send_button.clicked.connect(lambda: self.send.emit(self.input.text()))
        self.input.returnPressed.connect(lambda: self.send.emit(self.input.text()))
        layout.addWidget(self.input, 0, 0, 1, 3)
        layout.addWidget(self.send_button, 0, 3)
        self.buttons = []
        for index, (command, label) in enumerate(COMMANDS.items()):
            button = QPushButton(f"T{command}: {label}")
            button.clicked.connect(lambda checked=False, t=command: self.send.emit('{"T":%d}' % t))
            self.buttons.append(button)
            layout.addWidget(button, 1 + index // 4, index % 4)
        self.poll211 = QCheckBox("Auto T211")
        self.poll221 = QCheckBox("Auto T221")
        self.period = QComboBox()
        for ms in (250, 500, 1000, 2000, 5000):
            self.period.addItem(f"{ms} ms / command", ms)
        self.period.setCurrentIndex(1)  # 500 ms: margin below the 1 s control freshness gate
        self.timeout = QSpinBox()
        self.timeout.setRange(500, 10000)
        self.timeout.setValue(2000)
        self.timeout.setSuffix(" ms timeout (next connect)")
        for column, widget in enumerate((self.poll211, self.poll221, self.period, self.timeout)):
            layout.addWidget(widget, 3, column)
        self.history = QComboBox()
        self.history.setPlaceholderText("최근 전송 명령")
        self.history.activated.connect(lambda i: self.input.setText(self.history.itemText(i)))
        self.result = QLabel("RAW 쓰기 허용 (승인 필요). 펌웨어 안전 검사 유지; ACK는 완료가 아닙니다.")
        self.result.setWordWrap(True)
        layout.addWidget(self.history, 4, 0, 1, 4)
        layout.addWidget(self.result, 5, 0, 1, 4)

    def ready(self, ready: bool) -> None:
        for button in [self.send_button, *self.buttons]:
            button.setEnabled(ready)

    def stop_polling(self) -> None:
        self.poll211.setChecked(False)
        self.poll221.setChecked(False)

    def remember(self, text: str) -> None:
        index = self.history.findText(text)
        if index >= 0:
            self.history.removeItem(index)
        self.history.insertItem(0, text)
        self.history.setCurrentIndex(0)
        while self.history.count() > 20:
            self.history.removeItem(20)
