from datetime import datetime
from PySide6.QtWidgets import QGroupBox, QPlainTextEdit, QPushButton, QVBoxLayout


class LogPanel(QGroupBox):
    def __init__(self) -> None:
        super().__init__("Log — TX / RX / ESP-IDF / ERROR")
        layout = QVBoxLayout(self)
        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.setMaximumBlockCount(3000)
        clear = QPushButton("Clear log")
        clear.clicked.connect(self.text.clear)
        layout.addWidget(self.text)
        layout.addWidget(clear)

    def append(self, kind: str, text: str) -> None:
        stamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
        self.text.appendPlainText(f"{stamp} [{kind}] {text}")
