import argparse
import re
import sys
import time
from pathlib import Path

import serial

SERVO_SID = 0x31
ECU_RESET_SID = 0x11
ECU_RESET_SUB_FUNCTION = 0x01
SERVO_CHANNEL = 0x01
SERVO_CMD_HI = 0xF0
SERVO_CMD_LOW = 0x01
SERVO_VOLTAGE_CMD_HI = 0xC0
SERVO_VOLTAGE_CMD_LOW = 0x01
FRAME_LENGTH_BYTE = 0x05

DIRECTION_RIGHT = 0x00
DIRECTION_LEFT = 0x01
VOLTAGE_MIN_V = 3
VOLTAGE_MAX_V = 24


def normalize_port_name(port_name):
    value = str(port_name).strip()
    if not value:
        raise ValueError("COM port is required")
    value = value.upper()
    if value.startswith("COM"):
        return value
    if value.isdigit():
        return f"COM{value}"
    return value


def normalize_command_text(command_hex):
    if command_hex is None:
        raise ValueError("Command is required")

    cleaned = str(command_hex).strip()
    if cleaned.lower().startswith("udsreq(") and cleaned.endswith(")"):
        cleaned = cleaned[7:-1]

    cleaned = cleaned.replace(" ", "").replace("-", "").replace("_", "").lower()
    return cleaned


def parse_raw_command(command_hex):
    cleaned = normalize_command_text(command_hex)
    if len(cleaned) % 2 != 0:
        raise ValueError("Command must be a valid hex string")

    if len(cleaned) == 8:
        cleaned = cleaned + "00"

    try:
        payload = bytes.fromhex(cleaned)
    except ValueError as exc:
        raise ValueError(f"Invalid hex command: {command_hex}") from exc

    if len(payload) == 2:
        if payload[0] == ECU_RESET_SID and payload[1] == ECU_RESET_SUB_FUNCTION:
            return bytes([0x02]) + payload
        raise ValueError("Raw reset command must be 11 01")

    if len(payload) == 3:
        if payload[0] == 0x02 and payload[1] == ECU_RESET_SID and payload[2] == ECU_RESET_SUB_FUNCTION:
            return payload
        raise ValueError("Length-prefixed reset command must be 02 11 01")

    if len(payload) == 6:
        if payload[0] != FRAME_LENGTH_BYTE:
            raise ValueError("Length-prefixed servo command must start with 05")
        frame = payload[1:]

        if frame[0] == 0x31 and frame[1] == 0x01 and frame[2] == 0xF0 and frame[3] == 0x01:
            if frame[4] not in (0x00, 0x01):
                raise ValueError("Direction value must be 00 or 01")
            return payload

        if frame[0] == 0x31 and frame[1] == 0x01 and frame[2] == 0xC0 and frame[3] == 0x01:
            if not (VOLTAGE_MIN_V <= frame[4] <= VOLTAGE_MAX_V):
                raise ValueError(f"Voltage target must be between {VOLTAGE_MIN_V} and {VOLTAGE_MAX_V} V")
            return payload

        raise ValueError("Servo command must start with 31 01 f0 01 or 31 01 c0 01")

    if len(payload) == 5:
        if payload[0] == 0x31 and payload[1] == 0x01 and payload[2] == 0xF0 and payload[3] == 0x01:
            if payload[4] not in (0x00, 0x01):
                raise ValueError("Direction value must be 00 or 01")
            return bytes([FRAME_LENGTH_BYTE]) + payload

        if payload[0] == 0x31 and payload[1] == 0x01 and payload[2] == 0xC0 and payload[3] == 0x01:
            if not (VOLTAGE_MIN_V <= payload[4] <= VOLTAGE_MAX_V):
                raise ValueError(f"Voltage target must be between {VOLTAGE_MIN_V} and {VOLTAGE_MAX_V} V")
            return bytes([FRAME_LENGTH_BYTE]) + payload

        raise ValueError("Servo command must start with 31 01 f0 01 or 31 01 c0 01")

    raise ValueError("Supported commands: 11 01, 31 01 f0 01 00/01, or 31 01 c0 01 voltage")


def parse_custom_command(command_hex):
    cleaned = normalize_command_text(command_hex)
    cleaned = "".join(cleaned.split())
    if not cleaned:
        raise ValueError("Command is required")
    if len(cleaned) % 2 != 0:
        raise ValueError("Command must contain complete hex bytes")

    try:
        payload = bytes.fromhex(cleaned)
    except ValueError as exc:
        raise ValueError("Command must contain only hex bytes") from exc

    if len(payload) > 8:
        raise ValueError("Custom command cannot exceed 8 bytes")
    return payload


def has_uds_response(received):
    return decode_uds_response(received) is not None


RAW_UDS_RESPONSES = (
    (b"\x62\xF1\x81", 9),
    (b"\x71\x01", 4),
    (b"\x50\x02", 2),
    (b"\x74\x20", 4),
    (b"\x76", 2),
    (b"\x77", 1),
    (b"\x51\x01", 2),
)


def find_raw_uds_response(received):
    for signature, response_length in RAW_UDS_RESPONSES:
        start = received.find(signature)
        if start >= 0 and len(received) >= start + response_length:
            return start, received[start:start + response_length]

    for start in range(max(0, len(received) - 2)):
        if received[start] == 0x7F and len(received) >= start + 3:
            return start, received[start:start + 3]

    return None


def partial_uds_response_start(received):
    marker = b"UDSResp("
    for length in range(1, min(len(received), len(marker)) + 1):
        if received.endswith(marker[:length]):
            return len(received) - length

    marker_start = received.rfind(marker)
    if marker_start >= 0 and b")" not in received[marker_start:]:
        return marker_start

    for start in range(len(received)):
        suffix = received[start:]
        for signature, response_length in RAW_UDS_RESPONSES:
            if len(suffix) < response_length and (
                    signature.startswith(suffix) or suffix.startswith(signature)):
                return start

        if suffix.startswith(b"\x7F") and len(suffix) < 3:
            return start

    return None


def decode_uds_response(received):
    received = bytes(received)
    marker = re.search(rb"UDSResp\(((?:[0-9A-Fa-f]{2})+)\)", received)
    if marker:
        response = bytes.fromhex(marker.group(1).decode("ascii"))
        hex_text = "".join(f"{byte:02X}" for byte in response)
        return f"UDSResp({hex_text})"
    else:
        raw_response = find_raw_uds_response(received)
        if raw_response is None:
            return None
        start, response = raw_response

    hex_text = "".join(f"{byte:02X}" for byte in response)
    prefix = received[:start].decode("ascii", errors="replace").strip()
    suffix = received[start + len(response):].decode("ascii", errors="replace").strip()
    output = f"UDSResp({hex_text})"
    if prefix:
        output = f"{prefix} | {output}"
    if suffix:
        output = f"{output} | {suffix}"
    return output


def send_serial_bytes(port_name, payload):
    port_name = normalize_port_name(port_name)

    try:
        print(f"Opening {port_name}...")

        with serial.Serial(
            port=port_name,
            baudrate=921600,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.02,
            write_timeout=0.5
        ) as ser:
            ser.reset_input_buffer()

            print(f"PORT OPENED: {port_name}")
            written = ser.write(payload)
            ser.flush()

            print(f"Bytes transmitted: {written}/{len(payload)}")

            deadline = time.monotonic() + 5.0
            received = bytearray()

            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    print("Timeout: UDS response not received within 5 second")
                    print(f"PORT CLOSED: {port_name}")
                    return False

                chunk = ser.read(min(64, 256))
                if chunk:
                    received.extend(chunk)

                    if has_uds_response(received):
                        print(decode_uds_response(received) or "UDS response received")
                        break

                    try:
                        text = chunk.decode("ascii").replace("\r", "").strip()
                    except UnicodeDecodeError:
                        text = ""

                    if text:
                        print(f"UART received: {text}")
                    else:
                        hex_text = " ".join(f"{byte:02X}" for byte in chunk)
                        print(f"UART received: HEX: {hex_text}")

        print(f"PORT CLOSED: {port_name}")
        return True

    except Exception as exc:
        print(f"Serial error: {type(exc).__name__}: {exc}")
        raise


def send_raw_command_via_serial(port_name, command_hex):
    payload = parse_raw_command(command_hex)
    return send_serial_bytes(port_name, payload)



try:
    from PyQt5.QtCore import QSettings, QThread, pyqtSignal
    from PyQt5.QtSerialPort import QSerialPort, QSerialPortInfo
    from PyQt5.QtWidgets import QApplication, QComboBox, QFileDialog, QHBoxLayout, QLabel, QLineEdit, QProgressBar, QPushButton, QSpinBox, QTabWidget, QTextEdit, QVBoxLayout, QWidget
    GUI_IMPORT_ERROR = None
except ImportError as exc:
    GUI_IMPORT_ERROR = str(exc)
    QSettings = None
    QThread = None
    pyqtSignal = None
    QSerialPort = None
    QSerialPortInfo = None
    QApplication = None
    QComboBox = None
    QFileDialog = None
    QHBoxLayout = None
    QLabel = None
    QLineEdit = None
    QProgressBar = None
    QPushButton = None
    QSpinBox = None
    QTabWidget = None
    QVBoxLayout = None
    QWidget = None
    QTextEdit = None

if QWidget is None:
    QWidget = object


if QThread is not None:
    class FirmwareFlashWorker(QThread):
        log_message = pyqtSignal(str)
        progress_changed = pyqtSignal(int)
        status_changed = pyqtSignal(str)
        completed = pyqtSignal(bool, str)

        def __init__(self, port_name, firmware_path):
            super().__init__()
            self.port_name = normalize_port_name(port_name)
            self.firmware_path = Path(firmware_path)
            self.receive_buffer = bytearray()

        def _read_response(
                self, port, expected, response_length, request_sid, timeout=8.0):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if self.isInterruptionRequested():
                    raise RuntimeError("Firmware update cancelled")

                read_size = max(1, min(port.in_waiting or 1, 8192))
                chunk = port.read(read_size)
                if chunk:
                    self.receive_buffer.extend(chunk)

                response_start = self.receive_buffer.find(expected)
                if response_start >= 0:
                    response_end = response_start + response_length
                    if len(self.receive_buffer) >= response_end:
                        response = bytes(self.receive_buffer[response_start:response_end])
                        del self.receive_buffer[:response_end]
                        return response

                for marker in re.finditer(
                        rb"UDSResp\(((?:[0-9A-Fa-f]{2})+)\)",
                        bytes(self.receive_buffer)):
                    marked_response = bytes.fromhex(marker.group(1).decode("ascii"))
                    if (len(marked_response) >= response_length and
                            marked_response.startswith(expected)):
                        del self.receive_buffer[:marker.end()]
                        return marked_response[:response_length]

                negative_response = bytes((0x7F, request_sid))
                negative_start = self.receive_buffer.find(negative_response)
                if negative_start >= 0 and len(self.receive_buffer) >= negative_start + 3:
                    code = self.receive_buffer[negative_start + 2]
                    del self.receive_buffer[:negative_start + 3]
                    raise RuntimeError(
                        f"ECU returned negative response 7F {request_sid:02X} {code:02X}")

            tail = bytes(self.receive_buffer[-32:])
            tail_hex = " ".join(f"{byte:02X}" for byte in tail)
            raise TimeoutError(
                f"Timed out waiting for {expected.hex(' ').upper()} response; "
                f"received tail: {tail_hex or '(empty)'}"
            )

        def _send_request(
                self, port, request, expected, response_length, label, timeout=8.0):
            if self.isInterruptionRequested():
                raise RuntimeError("Firmware update cancelled")

            written = port.write(request)
            if written != len(request):
                raise IOError(f"Short UART write for {label}: {written}/{len(request)}")
            port.flush()
            self.log_message.emit(f"TX {label}: {request.hex(' ').upper()}")

            response = self._read_response(
                port, expected, response_length, request[0], timeout)
            self.log_message.emit(f"RX {label}: {response.hex(' ').upper()}")
            return response

        def run(self):
            success = False
            result_message = "Firmware update failed"
            try:
                image_size = self.firmware_path.stat().st_size
                if image_size <= 0 or image_size > 0xFFFFFFFF:
                    raise ValueError("Firmware file size is outside the supported range")

                port = serial.Serial()
                port.port = self.port_name
                port.baudrate = 921600
                port.bytesize = serial.EIGHTBITS
                port.parity = serial.PARITY_NONE
                port.stopbits = serial.STOPBITS_ONE
                port.timeout = 0.05
                port.write_timeout = 8.0
                port.dtr = False
                port.rts = False
                port.open()

                with self.firmware_path.open("rb") as firmware, port:
                    port.reset_input_buffer()
                    self.receive_buffer.clear()
                    self.status_changed.emit("Entering programming session")
                    self._send_request(port, b"\x10\x02", b"\x50\x02", 2, "Programming session")

                    self.status_changed.emit("Checking programming dependencies")
                    self._send_request(
                        port, b"\x31\x01\xFF\x01", b"\x71\x01\xFF\x01", 4,
                        "Check dependencies")

                    self.status_changed.emit("Erasing inactive OTA slot")
                    self._send_request(
                        port, b"\x31\x01\xFF\x00", b"\x71\x01\xFF\x00", 4,
                        "Erase routine", timeout=60.0)

                    request_download = (
                        b"\x34\x00\x44" +
                        b"\x00\x00\x00\x00" +
                        image_size.to_bytes(4, "big")
                    )
                    response = self._send_request(
                        port,
                        request_download,
                        b"\x74\x20",
                        4,
                        "RequestDownload")
                    max_block_length = int.from_bytes(response[2:4], "big")
                    block_data_size = min(
                        max_block_length - 2,
                        4096)
                    if block_data_size <= 0:
                        raise RuntimeError("ECU reported an invalid TransferData block size")

                    sent = 0
                    sequence = 1
                    self.status_changed.emit("Transferring firmware")
                    self.progress_changed.emit(0)
                    while sent < image_size:
                        if self.isInterruptionRequested():
                            raise RuntimeError("Firmware update cancelled")

                        block = firmware.read(min(block_data_size, image_size - sent))
                        if not block:
                            raise IOError("Firmware file ended before its declared size")

                        self._send_request(
                            port,
                            bytes((0x36, sequence)) + block,
                            bytes((0x76, sequence)),
                            2,
                            f"Transfer block {sequence}")
                        sent += len(block)
                        self.progress_changed.emit(int(sent * 100 / image_size))
                        sequence = (sequence + 1) & 0xFF

                    self.status_changed.emit("Finishing transfer")
                    self._send_request(port, b"\x37", b"\x77", 1, "TransferExit")

                    self.status_changed.emit("Verifying image")
                    self._send_request(
                        port, b"\x31\x01\xFF\x02", b"\x71\x01\xFF\x02", 4,
                        "Verify image")

                    self.status_changed.emit("Resetting device into the new image")
                    self._send_request(
                        port, b"\x11\x01", b"\x51\x01", 2,
                        "Reset ECU")

                success = True
                result_message = "Image verified and device reset"
                self.status_changed.emit(result_message)
                self.progress_changed.emit(100)
                self.log_message.emit("Device reset to boot the new image.")
            except Exception as exc:
                result_message = str(exc)
                self.status_changed.emit(f"Update failed: {result_message}")
                self.log_message.emit(f"ERROR: {result_message}")
            finally:
                self.completed.emit(success, result_message)
else:
    FirmwareFlashWorker = None


class ServoControlWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.serial_port = None
        self.pending_uds_bytes = bytearray()
        self.flash_worker = None
        self.reconnect_after_flash = False
        self.settings = QSettings("BacNguyen0801", "eMotor")
        self.setWindowTitle("ESP8266 Servo UART Control")
        self.resize(680, 620)
        self.setStyleSheet(
            """
            QWidget {
                background: #f5f7fb;
                color: #1f2937;
                font-family: "Segoe UI", sans-serif;
                font-size: 15px;
            }
            QLabel {
                color: #374151;
                font-weight: 700;
                font-size: 15px;
            }
            QComboBox, QLineEdit, QSpinBox {
                background: #ffffff;
                border: 1px solid #dfe5ee;
                border-radius: 8px;
                padding: 10px 12px;
                min-height: 36px;
                color: #111827;
                font-size: 15px;
            }
            QComboBox::drop-down {
                border: none;
                width: 24px;
            }
            QComboBox::down-arrow {
                image: none;
                border-left: 6px solid transparent;
                border-right: 6px solid transparent;
                border-top: 7px solid #6b7280;
                margin-right: 8px;
            }
            QPushButton {
                background: #2563eb;
                color: #ffffff;
                border: none;
                border-radius: 8px;
                padding: 12px 18px;
                min-height: 40px;
                font-weight: 700;
                font-size: 15px;
                letter-spacing: 0.2px;
            }
            QPushButton:hover {
                background: #1d4ed8;
            }
            QPushButton:pressed {
                background: #1e40af;
            }
            QPushButton#connectToggleBtn {
                background: #10b981;
                min-width: 100px;
            }
            QPushButton#connectToggleBtn:hover {
                background: #059669;
            }
            QPushButton#leftBtn {
                background: #22c55e;
            }
            QPushButton#leftBtn:hover {
                background: #16a34a;
            }
            QPushButton#rightBtn {
                background: #f59e0b;
            }
            QPushButton#rightBtn:hover {
                background: #d97706;
            }
            QTextEdit {
                background: #111827;
                color: #d1fae5;
                border: 1px solid #374151;
                border-radius: 8px;
                padding: 8px;
                font-family: "Consolas", "Courier New", monospace;
                font-size: 13px;
            }
            QTextEdit[readOnly="true"] {
                background: #111827;
                color: #d1fae5;
            }
            """
        )

        self.port_combo = QComboBox()

        self.command_log = QTextEdit()
        self.command_log.setReadOnly(True)
        self.command_log.setPlaceholderText("UART command log")
        self.command_log.setMinimumHeight(150)

        self.connection_btn = QPushButton("Connect")
        self.connection_btn.setObjectName("connectToggleBtn")

        self.target_voltage_spin = QSpinBox()
        self.target_voltage_spin.setRange(VOLTAGE_MIN_V, VOLTAGE_MAX_V)
        self.target_voltage_spin.setValue(12)

        left_btn = QPushButton("Rotate Left")
        left_btn.setObjectName("leftBtn")
        right_btn = QPushButton("Rotate Right")
        right_btn.setObjectName("rightBtn")
        voltage_btn = QPushButton("SET VOLT")
        reset_btn = QPushButton("RESET MCU")

        self.custom_command_input = QLineEdit()
        self.custom_command_input.setPlaceholderText("e.g. 22 F1 81")
        send_custom_btn = QPushButton("Send Custom")

        self.connection_btn.clicked.connect(self.toggle_connection)
        left_btn.clicked.connect(lambda: self.send_direction(DIRECTION_LEFT))
        right_btn.clicked.connect(lambda: self.send_direction(DIRECTION_RIGHT))
        voltage_btn.clicked.connect(self.send_voltage_target)
        reset_btn.clicked.connect(self.send_reset)
        send_custom_btn.clicked.connect(self.send_custom_command)
        self.custom_command_input.returnPressed.connect(self.send_custom_command)

        port_row = QHBoxLayout()
        port_row.addWidget(QLabel("COM Port:"))
        port_row.addWidget(self.port_combo, 1)
        port_row.addWidget(self.connection_btn)

        voltage_row = QHBoxLayout()
        voltage_row.addWidget(QLabel("Target Voltage (V):"))
        voltage_row.addWidget(self.target_voltage_spin)
        voltage_row.addWidget(voltage_btn)

        button_row = QHBoxLayout()
        button_row.addWidget(left_btn)
        button_row.addWidget(right_btn)
        button_row.addWidget(reset_btn)

        custom_command_row = QHBoxLayout()
        custom_command_row.addWidget(QLabel("Custom command (hex):"))
        custom_command_row.addWidget(self.custom_command_input, 1)
        custom_command_row.addWidget(send_custom_btn)

        root_layout = QVBoxLayout(self)
        self.tabs = QTabWidget()
        root_layout.addWidget(self.tabs)

        control_tab = QWidget()
        control_layout = QVBoxLayout(control_tab)
        control_layout.addLayout(port_row)
        control_layout.addLayout(voltage_row)
        control_layout.addLayout(button_row)
        control_layout.addLayout(custom_command_row)
        control_layout.addWidget(QLabel("Command Log:"))
        control_layout.addWidget(self.command_log, 1)
        self.tabs.addTab(control_tab, "Servo Control")

        flash_tab = QWidget()
        flash_layout = QVBoxLayout(flash_tab)
        flash_layout.addWidget(
            QLabel("UDS 14229 update over UART; SecurityAccess is bypassed"))

        firmware_file_row = QHBoxLayout()
        self.firmware_path_input = QLineEdit()
        self.firmware_path_input.setReadOnly(True)
        self.firmware_path_input.setPlaceholderText("Select an ESP32-S3 firmware .bin file")
        self.firmware_path_input.setText(
            self.settings.value("firmware/last_path", "", type=str))
        self.browse_firmware_btn = QPushButton("Browse")
        self.browse_firmware_btn.clicked.connect(self.select_firmware_file)
        firmware_file_row.addWidget(self.firmware_path_input, 1)
        firmware_file_row.addWidget(self.browse_firmware_btn)
        flash_layout.addLayout(firmware_file_row)

        self.flash_start_btn = QPushButton("Start Firmware Update")
        self.flash_start_btn.clicked.connect(self.start_firmware_update)
        flash_layout.addWidget(self.flash_start_btn)

        self.flash_status_label = QLabel("Idle")
        flash_layout.addWidget(self.flash_status_label)

        self.flash_progress = QProgressBar()
        self.flash_progress.setRange(0, 100)
        self.flash_progress.setValue(0)
        flash_layout.addWidget(self.flash_progress)

        flash_layout.addWidget(QLabel("Firmware Update Log:"))
        self.flash_log = QTextEdit()
        self.flash_log.setReadOnly(True)
        self.flash_log.setPlaceholderText("Programming session, transfer, and verification log")
        flash_layout.addWidget(self.flash_log, 1)
        self.tabs.addTab(flash_tab, "Firmware Update")

        self.refresh_ports()

    def append_log(self, message):
        timestamp = time.strftime("%H:%M:%S")
        self.command_log.append(f"[{timestamp}] {message}")

    def append_flash_log(self, message):
        timestamp = time.strftime("%H:%M:%S")
        self.flash_log.append(f"[{timestamp}] {message}")

    def select_firmware_file(self):
        last_path = self.settings.value("firmware/last_path", "", type=str)
        initial_directory = ""
        if last_path:
            previous_directory = Path(last_path).parent
            if previous_directory.is_dir():
                initial_directory = str(previous_directory)

        firmware_path, _ = QFileDialog.getOpenFileName(
            self,
            "Select ESP32-S3 firmware",
            initial_directory,
            "Firmware binary (*.bin);;All files (*)")
        if firmware_path:
            self.firmware_path_input.setText(firmware_path)
            self.settings.setValue("firmware/last_path", firmware_path)
            self.settings.sync()
            if self.settings.status() != QSettings.NoError:
                self.append_flash_log("Failed to persist the selected firmware path")

    def start_firmware_update(self):
        if self.flash_worker is not None and self.flash_worker.isRunning():
            return

        firmware_path = Path(self.firmware_path_input.text())
        if not firmware_path.is_file():
            self.flash_status_label.setText("Select a valid firmware .bin file")
            return

        port_name = self.port_combo.currentText()
        if not port_name:
            self.flash_status_label.setText("Select a COM port in the Servo Control tab")
            return

        self.reconnect_after_flash = bool(
            self.serial_port and self.serial_port.isOpen())
        if self.reconnect_after_flash:
            self.disconnect_port()

        self.flash_start_btn.setEnabled(False)
        self.browse_firmware_btn.setEnabled(False)
        self.flash_progress.setValue(0)
        self.flash_status_label.setText("Starting firmware update")
        self.append_flash_log(f"Starting update on {port_name}: {firmware_path.name}")

        self.flash_worker = FirmwareFlashWorker(port_name, firmware_path)
        self.flash_worker.log_message.connect(self.append_flash_log)
        self.flash_worker.progress_changed.connect(self.flash_progress.setValue)
        self.flash_worker.status_changed.connect(self.flash_status_label.setText)
        self.flash_worker.completed.connect(self.firmware_update_completed)
        self.flash_worker.finished.connect(self.firmware_worker_stopped)
        self.flash_worker.start()

    def firmware_update_completed(self, success, message):
        self.flash_start_btn.setEnabled(True)
        self.browse_firmware_btn.setEnabled(True)
        self.flash_status_label.setText(
            "Completed: " + message if success else "Failed: " + message)
        if self.reconnect_after_flash:
            self.reconnect_after_flash = False
            self.connect_port()

    def firmware_worker_stopped(self):
        self.flash_worker = None

    def format_received_bytes(self, bytes_data):
        uds_response = decode_uds_response(bytes_data)
        if uds_response:
            return uds_response

        hex_text = " ".join(f"{b:02X}" for b in bytes_data)
        try:
            ascii_text = bytes_data.decode("ascii").replace("\r", "").strip()
        except UnicodeDecodeError:
            ascii_text = ""

        if ascii_text:
            return f"{ascii_text}"
        return f"HEX: {hex_text}"

    def refresh_ports(self):
        ports = [port.portName() for port in QSerialPortInfo.availablePorts()]
        self.port_combo.clear()
        self.port_combo.addItems(ports)

        if ports:
            self.port_combo.setCurrentIndex(0)
        else:
            self.append_log("NO COM PORTS FOUND")

    def toggle_connection(self):
        if self.serial_port and self.serial_port.isOpen():
            self.disconnect_port()
        else:
            self.connect_port()

    def connect_port(self):
        port_name = self.port_combo.currentText()
        if not port_name:
            self.append_log("SELECT A COM PORT FIRST")
            return

        if self.serial_port is not None and self.serial_port.isOpen():
            self.serial_port.close()

        self.serial_port = QSerialPort()
        self.serial_port.setPortName(port_name)
        self.serial_port.setBaudRate(921600)
        self.serial_port.setDataBits(QSerialPort.Data8)
        self.serial_port.setParity(QSerialPort.NoParity)
        self.serial_port.setStopBits(QSerialPort.OneStop)
        self.serial_port.setFlowControl(QSerialPort.NoFlowControl)

        self.serial_port.readyRead.connect(self.handle_serial_data)

        if self.serial_port.open(QSerialPort.ReadWrite):
            self.connection_btn.setText("Disconnect")
            self.append_log(f"CONNECTED: {port_name}")
        else:
            self.connection_btn.setText("Connect")
            self.append_log(f"CONNECTION FAILED: {port_name}")
            self.serial_port = None

    def disconnect_port(self):
        if not self.serial_port or not self.serial_port.isOpen():
            self.connection_btn.setText("Connect")
            self.append_log("NO ACTIVE CONNECTION")
            return

        port_name = self.serial_port.portName()
        self.serial_port.close()
        self.connection_btn.setText("Connect")
        self.append_log(f"DISCONNECTED: {port_name}")

    def handle_serial_data(self):
        if not self.serial_port or not self.serial_port.isOpen():
            return

        data = self.serial_port.readAll()
        if data.size() == 0:
            return

        incoming = bytes(data)
        if not incoming:
            return

        bytes_data = bytes(self.pending_uds_bytes) + incoming
        self.pending_uds_bytes.clear()

        if decode_uds_response(bytes_data) is None:
            partial_start = partial_uds_response_start(bytes_data)
            if partial_start is not None:
                self.pending_uds_bytes.extend(bytes_data[partial_start:])
                bytes_data = bytes_data[:partial_start]

        if bytes_data:
            receive_text = self.format_received_bytes(bytes_data)
            self.append_log(f"RECEIVED: {receive_text}")

    def send_direction(self, direction):
        if not self.serial_port or not self.serial_port.isOpen():
            self.append_log("CONNECT TO A COM PORT FIRST")
            return

        packet = bytes([FRAME_LENGTH_BYTE, SERVO_SID, SERVO_CHANNEL, SERVO_CMD_HI, SERVO_CMD_LOW, direction])
        written = self.serial_port.write(packet)
        self.serial_port.flush()

        if written >= 0:
            uart_hex = " ".join(f"{b:02X}" for b in packet)
            self.append_log(f"SENT: {uart_hex}")
        else:
            self.append_log("FAILED TO SEND COMMAND")

    def send_voltage_target(self):
        if not self.serial_port or not self.serial_port.isOpen():
            self.append_log("CONNECT TO A COM PORT FIRST")
            return

        target_v = self.target_voltage_spin.value()
        packet = bytes([FRAME_LENGTH_BYTE, SERVO_SID, SERVO_CHANNEL, SERVO_VOLTAGE_CMD_HI, SERVO_VOLTAGE_CMD_LOW, target_v])
        written = self.serial_port.write(packet)
        self.serial_port.flush()

        if written >= 0:
            uart_hex = " ".join(f"{b:02X}" for b in packet)
            self.append_log(
                f"SENT: {uart_hex} | target {target_v} V"
            )
        else:
            self.append_log("FAILED TO SEND VOLTAGE TARGET")

    def send_reset(self):
        if not self.serial_port or not self.serial_port.isOpen():
            self.append_log("CONNECT TO A COM PORT FIRST")
            return

        packet = bytes([0x02, ECU_RESET_SID, ECU_RESET_SUB_FUNCTION])
        written = self.serial_port.write(packet)
        self.serial_port.flush()

        if written >= 0:
            uart_hex = " ".join(f"{b:02X}" for b in packet)
            self.append_log(f"SENT: {uart_hex} | reset MCU")
        else:
            self.append_log("FAILED TO SEND RESET COMMAND")

    def send_custom_command(self):
        if not self.serial_port or not self.serial_port.isOpen():
            self.append_log("CONNECT TO A COM PORT FIRST")
            return

        try:
            packet = parse_custom_command(self.custom_command_input.text())
        except ValueError as exc:
            self.append_log(f"INVALID CUSTOM COMMAND: {exc}")
            return

        written = self.serial_port.write(packet)
        self.serial_port.flush()
        if written == len(packet):
            uart_hex = " ".join(f"{byte:02X}" for byte in packet)
            self.append_log(f"SENT CUSTOM: {uart_hex}")
        else:
            self.append_log(
                f"FAILED TO SEND CUSTOM COMMAND: wrote {written}/{len(packet)} bytes"
            )

    def closeEvent(self, event):
        if self.flash_worker is not None and self.flash_worker.isRunning():
            self.flash_worker.requestInterruption()
            self.flash_worker.wait()
        if self.serial_port and self.serial_port.isOpen():
            self.serial_port.close()
        event.accept()


def build_cli_parser():
    parser = argparse.ArgumentParser(description="ESP8266 servo UART controller")
    parser.add_argument("-COM", "--com", dest="com_port", help="COM port, for example 4 or COM4")
    parser.add_argument("-cmd", "--cmd", dest="command_hex", help="Raw UART command in hex")
    return parser


if __name__ == "__main__":
    cli_parser = build_cli_parser()
    cli_args, _ = cli_parser.parse_known_args()

    if cli_args.com_port or cli_args.command_hex:
        if not cli_args.com_port or not cli_args.command_hex:
            cli_parser.error("Both -COM and -cmd are required when using CLI mode")
        try:
            response_received = send_raw_command_via_serial(cli_args.com_port, cli_args.command_hex)
            sys.exit(0 if response_received else 1)
        except Exception as exc:
            print(f"Error: {exc}", file=sys.stderr)
            sys.exit(1)

    if QApplication is None or QSerialPort is None or QSerialPortInfo is None:
        message = "GUI support is unavailable in this environment"
        if GUI_IMPORT_ERROR:
            message += f": {GUI_IMPORT_ERROR}"
        print(message, file=sys.stderr)
        sys.exit(1)

    app = QApplication(sys.argv)
    window = ServoControlWindow()
    window.show()
    sys.exit(app.exec_())
