import sys
import json
import numpy as np
from collections import deque
from PyQt5 import QtCore, QtWidgets
from PyQt5.QtWidgets import QApplication, QTabWidget, QVBoxLayout, QHBoxLayout, QPushButton, QCheckBox
from PyQt5.QtSerialPort import QSerialPort
from PyQt5.QtNetwork import QUdpSocket, QHostAddress
from pyqtgraph.opengl import GLViewWidget, GLGridItem, GLLinePlotItem, GLMeshItem, MeshData
import pyqtgraph as pg
from datetime import datetime
import trimesh
import os
import struct
from gui import conf
from link.framing import FrameParser
from link import telemetry as tlm
import serial.tools.list_ports

_GUI_DIR = os.path.dirname(os.path.abspath(__file__))

CONF = conf.conf_init()

START_DELIM = b"<"
END_DELIM = b">"

# Sim link: the UDP feed from `board.py sim --gui-port`. A second interface
# alongside the serial one, because during a SIL run the bridge owns the FC's
# wire and the GUI cannot read the board directly at all. Matches GUI_PORT in
# Scripts/sim/bridge.py, which the bridge publishes to by default; keep the two
# in step.
SIM_LINK_PORT = 5005
SIM_REDRAW_MS = 50
SIM_PLOT_KEYS = ("alt", "roll", "pitch", "yaw")

# NAV_VALID_* bits from Firmware/msgs/umsg/defs/nav.json, reaching the GUI as
# the sim feed's nav.valid. Duplicated here for the same reason bridge.py
# duplicates them - umsg generates C, not Python; keep the three in step.
#
# Attitude and altitude carry separate bits, so an estimate can be half
# trustworthy and the viewer has to honour them one axis at a time.
NAV_VALID_ATTITUDE = 1 << 0
NAV_VALID_POSITION = 1 << 1
NAV_VALID_BARO_ALT = 1 << 3

VIEWER_TAB_TITLE = "3D Orientation"

# Viewer units per metre of altitude. The grid spans ~40 units and the camera
# sits 5 away, so a unit-per-metre mapping would fly the model out of frame
# during an ordinary hover; the readout carries the true value.
ALT_SCENE_SCALE = 0.2

ACTUATOR_COLORS = ('r', 'g', 'b', 'y', 'm', 'c')

# Stick positions in microseconds, the unit the whole RC path speaks
# (Firmware/drivers/rx/rx.h, Scripts/sim/plan.py).
RC_MIN, RC_MID, RC_MAX = 1000, 1500, 2000
# Well inside the bridge's GUI_RC_TIMEOUT, so a stick held still keeps control
# without the pilot having to keep moving it.
SIM_RC_SEND_MS = 50

LETTER_X = [
    [(-0.05, -0.05, 0), (0.05, 0.05, 0)],
    [(-0.05, 0.05, 0), (0.05, -0.05, 0)],
]

LETTER_Y = [
    [(-0.05, 0.05, 0), (0, 0, 0)],
    [(0.05, 0.05, 0), (0, 0, 0)],
    [(0, 0, 0), (0, -0.05, 0)],
]

LETTER_Z = [
    [(-0.05, 0.05, 0), (0.05, 0.05, 0)],
    [(0.05, 0.05, 0), (-0.05, -0.05, 0)],
    [(-0.05, -0.05, 0), (0.05, -0.05, 0)],
]

def write_cmd_packet(serial: QSerialPort, packet: bytes):
    assert len(packet) == 8, "PID command packet must be exactly 8 bytes"
    serial.write(packet)
    serial.flush()

def preferred_port(ports):
    """The port to preselect: a USB-UART bridge or the STLINK's VCP, else V4's
    USB-C port, which TinyUSB enumerates with ST's VCP IDs (Firmware/drivers/usb)."""
    for port in ports:
        if "USB to UART Bridge" in port.description or "STLink Virtual COM Port" in port.description:
            return port.device
    for port in ports:
        if (port.vid, port.pid) == (0x0483, 0x5740):
            return port.device
    return None

class PortCombo(QtWidgets.QComboBox):
    """Lists the ports again each time it opens, so a board plugged in after
    the GUI started (V4's USB-C port) can still be picked."""

    def __init__(self):
        super().__init__()
        self.refresh()

    def refresh(self):
        ports = serial.tools.list_ports.comports()
        selected = self.currentData() or preferred_port(ports)
        self.clear()
        for port in ports:
            self.addItem(f"{port.device}: {port.description}", port.device)
        index = self.findData(selected)
        if index >= 0:
            self.setCurrentIndex(index)

    def showPopup(self):
        self.refresh()
        super().showPopup()

def load_mesh(filename, translate=(0, 0, 0), color=(0.8, 0.8, 0.8, 1.0)):
    mesh = trimesh.load_mesh(filename)
    vertices = mesh.vertices - mesh.centroid
    faces = mesh.faces

    mesh_data = MeshData(vertexes=vertices, faces=faces)
    mesh_item = GLMeshItem(meshdata=mesh_data, color=color, smooth=True) #, drawEdges=True)

    x, y, z = translate
    mesh_item.translate(x, y, z)
    mesh_item.scale(1.0 / mesh.scale, 1.0 / mesh.scale, 1.0 / mesh.scale)  # normalize size
    return mesh_item, mesh.scale

def make_letter(points, offset=(0, 0, 0), color=(1, 1, 1)):
    """Create a GLLinePlotItem shaped like a letter from 3D point pairs."""
    pts = []
    for line in points:
        a = np.array(line[0]) + np.array(offset)
        b = np.array(line[1]) + np.array(offset)
        pts.extend([a, b])
    pts = np.array(pts)
    if len(color) == 3:
        color = [*color, 1.0]  # Add alpha channel
    colors = np.tile(np.array(color), (len(pts), 1))
    return GLLinePlotItem(pos=pts, color=colors, width=2, antialias=True)

def set_curve_data(curve, time_array, series, visible):
    """Show a curve, or blank it without dropping the data behind it."""
    if visible:
        curve.setData(time_array, np.array(series))
    else:
        curve.setData([], [])

def make_axis_line(direction, color):
    """
    direction: tuple of 3 floats (x, y, z)
    color: tuple of 3 floats (r, g, b)
    """
    pos = np.array([[0, 0, 0], direction])
    if len(color) == 3:
        color = [*color, 1.0]  # Add alpha channel
    color_array = np.array([color, color]) # * 255
    return GLLinePlotItem(pos=pos, color=color_array, width=3.0, antialias=True)

def nav_pose(nav):
    """The FC's estimate cut down to the fields nav_valid actually vouches for.

    Dropping a field rather than passing it through is what leaves the viewer
    holding its last good value for that axis. The bits move independently, so
    attitude is routinely trustworthy while altitude is not yet.
    """
    valid = (nav or {}).get("valid", 0)
    pose = {}
    if valid & NAV_VALID_ATTITUDE:
        pose.update({key: nav[key] for key in ("roll", "pitch", "yaw")})
    if valid & (NAV_VALID_POSITION | NAV_VALID_BARO_ALT):
        pose["alt"] = nav["alt"]
    return pose

class PopOutWindow(QtWidgets.QWidget):
    """Top-level host for a widget lifted out of the tab bar.

    Exists for closeEvent alone: a popped-out tab has to be put back before its
    window goes, or the widget is destroyed along with it and re-docking returns
    an empty tab.
    """

    closed = QtCore.pyqtSignal()

    def __init__(self, widget, title):
        super().__init__()
        self.setWindowTitle(title)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(widget)
        # Explicit, and not redundant with this window's own show(): removeTab
        # hides the page on its way out, and a widget hidden that deliberately
        # is not un-hidden by showing its new parent. Without this the window
        # comes up empty.
        widget.show()

    def closeEvent(self, event):
        self.closed.emit()
        super().closeEvent(event)

class FlightViewer(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Flight Viewer")
        self.resize(1200, 800)

        main_layout = QVBoxLayout(self)

        self.tab_widget = QTabWidget()
        
        self.viewer_window = None
        self.viewer_tab = QtWidgets.QWidget()
        self.setup_3d_viewer(self.viewer_tab)
        self.tab_widget.addTab(self.viewer_tab, VIEWER_TAB_TITLE)
        
        self.plotter_tab = AttitudePlotter()
        self.tab_widget.addTab(self.plotter_tab, "Attitude Graphs")
        
        self.actuator_tab = ActuatorPlotter()
        self.tab_widget.addTab(self.actuator_tab, "Actuator Graphs")
        
        self.sim_tab = SimPlotter(self)
        self.tab_widget.addTab(self.sim_tab, "Sim Graphs")
        
        self.control_tab = FlightControlTab(self)
        self.tab_widget.addTab(self.control_tab, "Flight Control")
        
        self.config_tab = ConfigurationTab(self)
        self.tab_widget.addTab(self.config_tab, "Configuration")
        
        main_layout.addWidget(self.tab_widget)

        self.setup_serial_controls(main_layout)

        self.serial = QSerialPort(
            # baudRate=QtSerialPort.QSerialPort.Baud115200,
            readyRead=self.receive
        )
        if not self.serial.setBaudRate(460800, QSerialPort.AllDirections):  # GCS_BAUD_RATE
        # if not self.serial.setBaudRate(9600, QSerialPort.AllDirections):
            raise RuntimeError("Could not set baud rate for serial port")
        self.buffer = b""
        self.parser = FrameParser()
        self.fc = {}   # the newest of each telemetry message, by frame id

        self.sim_link = SimLink(self)
        self.sim_link.sample.connect(self.on_sim_sample)

        os.makedirs(os.path.join(_GUI_DIR, "Logs"), exist_ok=True)
        self.debug_log = None
        self.flight_data_log = None
        self.current_session_folder = None
        self.max_console_lines = 200
        
    def setup_3d_viewer(self, parent_widget):
        layout = QVBoxLayout(parent_widget)

        # Which of the sim feed's two poses drives the model. Consulted only for
        # sim samples: a serial-connected FC has no truth to offer, so that path
        # still feeds the model directly.
        source_row = QHBoxLayout()
        self.estimate_radio = QtWidgets.QRadioButton("Estimate (FC)")
        self.estimate_radio.setChecked(True)
        self.truth_radio = QtWidgets.QRadioButton("Truth (JSBSim)")
        self.popout_btn = QPushButton("Pop Out", clicked=self.toggle_viewer_popout)
        source_row.addWidget(QtWidgets.QLabel("Source:"))
        source_row.addWidget(self.estimate_radio)
        source_row.addWidget(self.truth_radio)
        source_row.addStretch(1)
        source_row.addWidget(self.popout_btn)
        layout.addLayout(source_row)

        self.view = GLViewWidget()
        self.view.setMinimumHeight(400)
        self.view.opts['distance'] = 5

        grid = GLGridItem()
        grid.scale(2, 2, 1)
        self.view.addItem(grid)

        # Axes (length = 1.0)
        self.x_axis = make_axis_line((0, 1, 0), (1, 0, 0))
        self.y_axis = make_axis_line((1, 0, 0), (0, 1, 0))
        self.z_axis = make_axis_line((0, 0, 1), (0, 0, 1))
        self.view.addItem(self.x_axis)
        self.view.addItem(self.y_axis)
        self.view.addItem(self.z_axis)

        # Labels at tips of each axis
        self.label_x = make_letter(LETTER_X, offset=(0, 1.1, 0), color=(1, 0, 0))
        self.label_y = make_letter(LETTER_Y, offset=(1.1, 0, 0), color=(0, 1, 0))
        self.label_z = make_letter(LETTER_Z, offset=(0, 0, 1.1), color=(0, 0, 1))
        self.view.addItem(self.label_x)
        self.view.addItem(self.label_y)
        self.view.addItem(self.label_z)

        self.airplane, self.airplane_scale = load_mesh(os.path.join(_GUI_DIR, "data", "mesh", "plane.stl"))
        self.airplane_scale = 1.0 / self.airplane_scale # normalize scale
        self.view.addItem(self.airplane)

        # Sticky pose, so an axis the current sample cannot vouch for holds its
        # last good value rather than snapping to zero - which on this grid is
        # indistinguishable from a real estimate of level-and-landed. alt starts
        # as None for the same reason: "no altitude" is not "on the ground", and
        # the FC's serial attitude log never carries one at all.
        self.orientation = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "alt": None}

        self.altitude_label = QtWidgets.QLabel("Altitude: --")
        self.hold_label = QtWidgets.QLabel("")
        self.fc_status_label = QtWidgets.QLabel("FC: --")

        status_row = QHBoxLayout()
        status_row.addWidget(self.altitude_label)
        status_row.addWidget(self.hold_label)
        status_row.addWidget(self.fc_status_label)
        status_row.addStretch(1)

        layout.addWidget(self.view, 1)
        layout.addLayout(status_row)
        
    def setup_serial_controls(self, main_layout):
        """Setup serial communication controls"""
        self.message_le = QtWidgets.QLineEdit()
        self.send_btn = QtWidgets.QPushButton("Send", clicked=self.send)
        self.output_te = QtWidgets.QTextEdit(readOnly=True)
        self.output_te.setMaximumHeight(150)
        
        self.log_level_combo = QtWidgets.QComboBox()
        self.log_level_combo.addItems(["[DEBUG]", "[INFO]", "[WARNING]", "[ERROR]"])
        self.log_level_combo.setCurrentText("[INFO]")
        self.log_level_combo.currentTextChanged.connect(self.apply_log_level)

        self.current_log_level = "[INFO]"
        self.port_combo = PortCombo()
        self.button = QtWidgets.QPushButton("Connect", checkable=True, toggled=self.on_toggled)

        top_controls = QHBoxLayout()
        top_controls.addWidget(self.message_le)
        top_controls.addWidget(self.send_btn)
        top_controls.addWidget(self.log_level_combo)
        main_layout.addLayout(top_controls)
        main_layout.addWidget(self.output_te)
        connect_row = QHBoxLayout()
        connect_row.addWidget(self.port_combo)
        connect_row.addWidget(self.button, 1)
        main_layout.addLayout(connect_row)

    def apply_log_level(self):
        self.current_log_level = self.log_level_combo.currentText()
        self.output_te.clear()

    def log_level_value(self, level):
        levels = {"[DEBUG]": 10, "[INFO]": 20, "[WARNING]": 30, "[ERROR]": 40}
        return levels.get(level.upper(), 20)

    def append_debug_console(self, text, level="[INFO]"):
        # Only show messages at or above the selected log level
        if self.log_level_value(level) >= self.log_level_value(self.current_log_level):
            self.output_te.append(text)
            # Limit the number of lines in the debug console
            doc = self.output_te.document()
            while doc.blockCount() > self.max_console_lines:
                cursor = self.output_te.textCursor()
                cursor.movePosition(cursor.Start)
                cursor.select(cursor.LineUnderCursor)
                cursor.removeSelectedText()
                cursor.deleteChar()  # Remove the newline

    def on_fc_frame(self, msg_id, payload):
        """A telemetry frame from a real FC (Firmware/tasks/gcs/telemetry.c)."""
        msg = tlm.decode(msg_id, payload)
        if msg is None:
            return
        self.fc[msg_id] = msg
        if msg_id == tlm.MSG_STATUS:
            self.fc_status_label.setText(
                f"FC: {'ARMED' if msg.armed else 'disarmed'} | "
                f"RC {'up' if msg.rc_link_up else 'DOWN'} | nav_valid 0x{msg.nav_valid:x}")
        elif msg_id == tlm.MSG_ATTITUDE:
            pos, status = self.fc.get(tlm.MSG_POSITION), self.fc.get(tlm.MSG_STATUS)
            if pos is not None and status is not None:
                self.update_orientation(nav_pose({
                    "roll": msg.euler[0], "pitch": msg.euler[1], "yaw": msg.euler[2],
                    "alt": -pos.pos_ned[2], "valid": status.nav_valid}))

    @QtCore.pyqtSlot()
    def receive(self):
        # Frames and log text share the wire; only the text carries <json>.
        for msg_id, payload in self.parser.feed(self.serial.readAll().data()):
            self.on_fc_frame(msg_id, payload)
        self.buffer += self.parser.take_text()
        while START_DELIM in self.buffer and END_DELIM in self.buffer:
            start = self.buffer.find(START_DELIM)
            end = self.buffer.find(END_DELIM, start)
            if end == -1:
                break
            message = self.buffer[start + 1:end]
            self.buffer = self.buffer[end + 1:]
            try:
                data = json.loads(message)
                if data.get("type") == "debug":
                    msg = json.dumps(data)
                    if self.debug_log:
                        self.debug_log.write(msg + "\n")
                        self.debug_log.flush()
                    self.append_debug_console(
                        msg, level=data.get("lvl", "[INFO]")
                        )
                else:
                    if self.flight_data_log: 
                        self.flight_data_log.write(json.dumps(data) + "\n")
                        self.flight_data_log.flush()
                    if data.get("type") == CONF.LOG_DATA_TYPE_ATTITUDE:
                        attitude_data = data.get("data", {})
                        self.update_orientation(attitude_data)
                        self.plotter_tab.add_attitude_data(attitude_data)
                    elif data.get("type") == CONF.LOG_DATA_TYPE_PID_ATTITUDE:
                        pid_attitude_data = data.get("data", {})
                        self.plotter_tab.add_pid_attitude_data(pid_attitude_data)
                    elif data.get("type") == CONF.LOG_DATA_TYPE_IMU_DATA:
                        imu_data = data.get("data", {})
                        self.plotter_tab.add_imu_data(imu_data)
                    elif data.get("type") == CONF.LOG_DATA_TYPE_ACTUATORS:
                        actuator_data = data.get("data", {})
                        self.actuator_tab.add_actuator_data(actuator_data)
            except json.JSONDecodeError:
                self.append_debug_console(str(message), "[ERROR]")
                print(f"Failed to decode JSON: {message}")
                continue

    @QtCore.pyqtSlot()
    def send(self):
        text = self.message_le.text()
        if text:
            self.serial.write(text.encode() + b'\n')

    def send_start_command(self):

        success, error = conf.write_op_state_start(self.serial, CONF)
        if not success:
            self.append_debug_console(f"Failed to send START command: {error}", "[ERROR]")
            return

    def send_stop_command(self):

        success, error = conf.write_op_state_stop(self.serial, CONF)
        if not success:
            self.append_debug_console(f"Failed to send STOP command: {error}", "[ERROR]")
            return
    
    def send_velocity_command(self, v_forward, v_right, v_throttle):

        success, error = conf.write_velocity_packet(self.serial, CONF, v_forward, v_right, v_throttle)
        if not success:
            self.append_debug_console(f"Failed to send VELOCITY command: {error}", "[ERROR]")
            return
    
    def send_pid_command(self, axis, p_value, i_value, d_value):
        for gain, value in [("kp", p_value), ("ki", i_value), ("kd", d_value)]:
            ok, err = conf.write_set_pid_cmd(self.serial, axis, gain, value)
            if not ok:
                self.append_debug_console(f"Failed to send PID command: {err}", "[ERROR]")
                return

    def send_arm_command(self, arm: bool):
        ok, err = conf.write_arm_cmd(self.serial, arm)
        if not ok:
            self.append_debug_console(f"Failed to send ARM command: {err}", "[ERROR]")

    def send_crash_report_command(self):
        ok, err = conf.write_crash_report_cmd(self.serial)
        if not ok:
            self.append_debug_console(f"Failed to send CRASH REPORT command: {err}", "[ERROR]")

    @QtCore.pyqtSlot(bool)
    def on_toggled(self, checked):
        self.button.setText("Disconnect" if checked else "Connect")
        if checked:
            if not self.serial.isOpen():
                self.create_session_folder()
                self.serial.setPortName(self.port_combo.currentData() or "")
                if not self.serial.open(QtCore.QIODevice.ReadWrite):
                    self.output_te.append(f"Failed to open serial port {self.serial.portName()}.")
                    self.button.setChecked(False)
                    self.close_session_files()
                else:
                    # V4's USB port sends nothing until the host raises DTR (TinyUSB's
                    # "connected"), and Qt leaves DTR wherever the driver had it.
                    self.serial.setDataTerminalReady(True)
                    self.port_combo.setEnabled(False)
                    self.control_tab.set_buttons_enabled(True)
                    self.config_tab.set_buttons_enabled(True)
                    self.append_debug_console(
                        f"Connected to flight controller on {self.serial.portName()}", "[INFO]")
        else:
            # NOTE: Send stop command when disconnecting the GUI
            self.send_stop_command()
            # Make sure the stop command is sent before closing
            self.serial.flush()

            self.close_session_files()
            self.serial.close()
            self.port_combo.setEnabled(True)
            self.control_tab.set_buttons_enabled(False)
            self.config_tab.set_buttons_enabled(False)
            self.append_debug_console("Disconnected from flight controller", "[INFO]")

    def update_orientation(self, orientation):
        """Point the model at a new pose.

        Every field is optional, and an omitted one holds rather than zeroes:
        the FC's serial attitude log has no "alt" key, and an estimate carries
        only what nav_valid vouches for.
        """
        held = [key for key in self.orientation if key not in orientation]
        self.orientation.update(
            {key: value for key, value in orientation.items() if key in self.orientation})

        roll_deg = self.orientation["roll"]
        pitch_deg = self.orientation["pitch"]
        yaw_deg = self.orientation["yaw"]
        alt_m = self.orientation["alt"]

        self.airplane.resetTransform()
        self.airplane.scale(self.airplane_scale, self.airplane_scale, self.airplane_scale)
        self.airplane.rotate(yaw_deg, 0, 0, 1)    # Yaw (Z axis)
        # self.airplane.rotate(pitch_deg, 0, 1, 0)  # Pitch (Y axis)
        # self.airplane.rotate(roll_deg, 1, 0, 0)   # Roll (X axis)
        self.airplane.rotate(pitch_deg, 1, 0, 0)  # Pitch (Y axis)
        self.airplane.rotate(roll_deg, 0, 1, 0)   # Roll (X axis)
        if alt_m is not None:
            # Last, and so outermost: the model turns about its own centre and
            # is then lifted in the world frame, not along its own body axis.
            self.airplane.translate(0, 0, alt_m * ALT_SCENE_SCALE)
            self.altitude_label.setText(f"Altitude: {alt_m:+.2f} m")
        else:
            self.altitude_label.setText("Altitude: --")

        # Spelled out rather than left to the model: a held axis and a genuinely
        # motionless vehicle look the same on the grid. An altitude that has
        # never arrived is not "held" - the readout already says "--".
        held = [key for key in held if key != "alt" or alt_m is not None]
        self.hold_label.setText(
            f"holding {', '.join(held)} - no valid estimate" if held else "")

    def toggle_viewer_popout(self):
        if self.viewer_window is None:
            self.tab_widget.removeTab(self.tab_widget.indexOf(self.viewer_tab))
            self.viewer_window = PopOutWindow(self.viewer_tab, VIEWER_TAB_TITLE)
            self.viewer_window.closed.connect(self.dock_viewer)
            self.viewer_window.resize(800, 600)
            self.viewer_window.show()
            self.popout_btn.setText("Dock")
        else:
            # Closing rather than docking directly, so the button and the
            # window's own close box take the same path.
            self.viewer_window.close()

    @QtCore.pyqtSlot()
    def dock_viewer(self):
        if self.viewer_window is None:
            return
        window, self.viewer_window = self.viewer_window, None
        # insertTab, not addTab: the viewer belongs at the front of the bar,
        # which is where it was before the pop-out.
        self.tab_widget.insertTab(0, self.viewer_tab, VIEWER_TAB_TITLE)
        self.tab_widget.setCurrentWidget(self.viewer_tab)
        self.popout_btn.setText("Pop Out")
        # Deferred, not immediate: this runs inside the window's own closeEvent.
        window.deleteLater()

    def start_sim_link(self, port) -> bool:
        ok = self.sim_link.listen(port)
        if ok:
            self.append_debug_console(f"Sim link listening on UDP {port}", "[INFO]")
        else:
            self.append_debug_console(f"Failed to bind UDP port {port}", "[ERROR]")
        return ok

    def stop_sim_link(self):
        self.sim_link.stop()
        self.append_debug_console("Sim link stopped", "[INFO]")

    def send_sim_rc(self, sticks) -> bool:
        return self.sim_link.send_rc(sticks)

    @QtCore.pyqtSlot(dict)
    def on_sim_sample(self, state):
        if self.truth_radio.isChecked():
            pose = state.get("truth") or {}
        else:
            # An empty pose rather than a skipped call: nav is null until the
            # FC's first telemetry, and that is a hold worth reporting,
            # not a non-event.
            pose = nav_pose(state.get("nav"))
        self.update_orientation(pose)
        self.sim_tab.add_sample(state)

    def closeEvent(self, event):
        # A popped-out viewer is a top-level window in its own right, so it
        # keeps the application alive after the main window goes unless it is
        # closed too.
        if self.viewer_window is not None:
            self.viewer_window.close()
        self.close_session_files()
        super().closeEvent(event)

    def create_session_folder(self):
        """Create a timestamped folder for the current session and open log files"""
        # Create timestamp in format --> Month_Day_Hour_Minutes_Seconds
        timestamp = datetime.now().strftime("%m_%d_%H_%M_%S")
        self.current_session_folder = os.path.join(_GUI_DIR, "Logs", f"Session_{timestamp}")

        os.makedirs(self.current_session_folder, exist_ok=True)
        debug_path = os.path.join(self.current_session_folder, "debug.log")
        flight_data_path = os.path.join(self.current_session_folder, "flight_data.log")
        
        self.debug_log = open(debug_path, "w", encoding="utf-8")
        self.flight_data_log = open(flight_data_path, "w", encoding="utf-8")
        
        session_start_msg = f"Session started at {datetime.now().isoformat()}"
        self.debug_log.write(f"{{\"type\":\"debug\",\"lvl\":\"[INFO]\",\"msg\":\"{session_start_msg}\"}}\n")
        self.debug_log.flush()
        
        self.append_debug_console(f"Created session folder: {self.current_session_folder}", "[INFO]")
    
    def close_session_files(self):
        """Close log files and flush any remaining data"""
        if self.debug_log:
            try:
                session_end_msg = f"Session ended at {datetime.now().isoformat()}"
                self.debug_log.write(f"{{\"type\":\"debug\",\"lvl\":\"[INFO]\",\"msg\":\"{session_end_msg}\"}}\n")
                self.debug_log.flush()
                self.debug_log.close()
                self.debug_log = None
            except Exception as e:
                print(f"Error closing debug log: {e}")
        
        if self.flight_data_log:
            try:
                self.flight_data_log.flush()
                self.flight_data_log.close()
                self.flight_data_log = None
            except Exception as e:
                print(f"Error closing flight data log: {e}")
        
        if self.current_session_folder:
            self.append_debug_console(f"Session files saved to: {self.current_session_folder}", "[INFO]")
            self.current_session_folder = None

class FlightControlTab(QtWidgets.QWidget):
    def __init__(self, parent_viewer):
        super().__init__()
        self.parent_viewer = parent_viewer
        
        # Velocity values (CMD_TYPE_VELOCITY_CHANGE_MIN to CMD_TYPE_VELOCITY_CHANGE_MAX)
        self.v_forward = 0
        self.v_right = 0
        # MOTOR STARTUP THROTTLE is between 0 and 1 so * by 100
        self.v_throttle = int(CONF.CFG_MOTOR_STARTUP_THROTTLE * CONF.CMD_TYPE_VELOCITY_CHANGE_MAX)
        
        self.setup_ui()
        
    def setup_ui(self):
        layout = QVBoxLayout(self)
        
        flight_control_group = QtWidgets.QGroupBox("Flight Controller Commands")
        flight_control_layout = QHBoxLayout(flight_control_group)
        
        self.start_btn = QtWidgets.QPushButton("Start", clicked=self.send_start_command)
        self.start_btn.setStyleSheet("QPushButton { background-color: #4CAF50; color: white; font-weight: bold; padding: 10px; }")
        self.start_btn.setEnabled(False)
        
        self.stop_btn = QtWidgets.QPushButton("Stop", clicked=self.send_stop_command)
        self.stop_btn.setStyleSheet("QPushButton { background-color: #f44336; color: white; font-weight: bold; padding: 10px; }")
        self.stop_btn.setEnabled(False)

        self.arm_btn = QtWidgets.QPushButton("Arm")
        self.arm_btn.setStyleSheet("QPushButton { background-color: #FF9800; color: white; font-weight: bold; padding: 10px; }")
        self.arm_btn.clicked.connect(self.send_arm_command)
        self.arm_btn.setEnabled(False)

        self.disarm_btn = QtWidgets.QPushButton("Disarm")
        self.disarm_btn.setStyleSheet("QPushButton { background-color: #9C27B0; color: white; font-weight: bold; padding: 10px; }")
        self.disarm_btn.clicked.connect(self.send_disarm_command)
        self.disarm_btn.setEnabled(False)

        self.crash_btn = QtWidgets.QPushButton("Crash Report")
        self.crash_btn.setStyleSheet("QPushButton { background-color: #607D8B; color: white; font-weight: bold; padding: 10px; }")
        self.crash_btn.clicked.connect(self.send_crash_report_command)
        self.crash_btn.setEnabled(False)

        flight_control_layout.addWidget(self.start_btn)
        flight_control_layout.addWidget(self.stop_btn)
        flight_control_layout.addWidget(self.arm_btn)
        flight_control_layout.addWidget(self.disarm_btn)
        flight_control_layout.addWidget(self.crash_btn)
        
        layout.addWidget(flight_control_group)
        
        velocity_control_group = QtWidgets.QGroupBox("Velocity Control")
        velocity_layout = QHBoxLayout(velocity_control_group)
        
        horizontal_group = QtWidgets.QGroupBox("Horizontal Movement")
        horizontal_layout = QtWidgets.QGridLayout(horizontal_group)
        
        self.forward_btn = QtWidgets.QPushButton("↑\nForward")
        self.forward_btn.setStyleSheet("QPushButton { font-size: 14px; padding: 15px; }")
        self.forward_btn.clicked.connect(lambda: self.send_velocity_command("forward"))
        self.forward_btn.setEnabled(False)
        
        self.left_btn = QtWidgets.QPushButton("←\nLeft")
        self.left_btn.setStyleSheet("QPushButton { font-size: 14px; padding: 15px; }")
        self.left_btn.clicked.connect(lambda: self.send_velocity_command("left"))
        self.left_btn.setEnabled(False)
        
        self.right_btn = QtWidgets.QPushButton("→\nRight")
        self.right_btn.setStyleSheet("QPushButton { font-size: 14px; padding: 15px; }")
        self.right_btn.clicked.connect(lambda: self.send_velocity_command("right"))
        self.right_btn.setEnabled(False)
        
        self.backward_btn = QtWidgets.QPushButton("↓\nBackward")
        self.backward_btn.setStyleSheet("QPushButton { font-size: 14px; padding: 15px; }")
        self.backward_btn.clicked.connect(lambda: self.send_velocity_command("backward"))
        self.backward_btn.setEnabled(False)

        horizontal_layout.addWidget(self.forward_btn, 0, 1)
        horizontal_layout.addWidget(self.left_btn, 1, 0)
        horizontal_layout.addWidget(self.right_btn, 1, 2)
        horizontal_layout.addWidget(self.backward_btn, 2, 1)

        throttle_group = QtWidgets.QGroupBox("Throttle")
        throttle_layout = QtWidgets.QVBoxLayout(throttle_group)

        self.up_btn = QtWidgets.QPushButton("↑\nUp")
        self.up_btn.setStyleSheet("QPushButton { font-size: 14px; padding: 15px; }")
        self.up_btn.clicked.connect(lambda: self.send_velocity_command("up"))
        self.up_btn.setEnabled(False)

        self.down_btn = QtWidgets.QPushButton("↓\nDown")
        self.down_btn.setStyleSheet("QPushButton { font-size: 14px; padding: 15px; }")
        self.down_btn.clicked.connect(lambda: self.send_velocity_command("down"))
        self.down_btn.setEnabled(False)

        throttle_layout.addWidget(self.up_btn)
        throttle_layout.addWidget(self.down_btn)

        velocity_layout.addWidget(horizontal_group)
        velocity_layout.addWidget(throttle_group)

        layout.addWidget(velocity_control_group)
        
        velocity_display_group = QtWidgets.QGroupBox("Current Velocity Values")
        velocity_display_layout = QtWidgets.QGridLayout(velocity_display_group)
        
        self.forward_velocity_label = QtWidgets.QLabel(f"B/F (-100 to 100): {self.v_forward}")
        self.right_velocity_label = QtWidgets.QLabel(f"L/R (-100 to 100): {self.v_right}")
        self.up_velocity_label = QtWidgets.QLabel(f"Throttle (0 to 100): {self.v_throttle}")

        label_style = "QLabel { font-size: 12px; padding: 5px; border: 1px solid gray; background-color: #f0f0f0; }"
        self.forward_velocity_label.setStyleSheet(label_style)
        self.right_velocity_label.setStyleSheet(label_style)
        self.up_velocity_label.setStyleSheet(label_style)

        velocity_display_layout.addWidget(self.forward_velocity_label, 0, 0)
        velocity_display_layout.addWidget(self.right_velocity_label, 0, 1)
        velocity_display_layout.addWidget(self.up_velocity_label, 0, 2)
        
        layout.addWidget(velocity_display_group)
        
        status_group = QtWidgets.QGroupBox("Status")
        status_layout = QVBoxLayout(status_group)
        
        self.status_label = QtWidgets.QLabel("Disconnected")
        self.status_label.setStyleSheet("QLabel { font-weight: bold; padding: 5px; }")
        
        self.last_command_label = QtWidgets.QLabel("Last Command: None")
        self.last_command_label.setStyleSheet("QLabel { padding: 5px; }")
        
        status_layout.addWidget(self.status_label)
        status_layout.addWidget(self.last_command_label)
        
        layout.addWidget(status_group)
        
        layout.addStretch()
        
    def set_buttons_enabled(self, enabled):

        self.start_btn.setEnabled(enabled)
        self.stop_btn.setEnabled(enabled)
        self.arm_btn.setEnabled(enabled)
        self.disarm_btn.setEnabled(enabled)
        self.crash_btn.setEnabled(enabled)
        self.forward_btn.setEnabled(enabled)
        self.backward_btn.setEnabled(enabled)
        self.left_btn.setEnabled(enabled)
        self.right_btn.setEnabled(enabled)
        self.up_btn.setEnabled(enabled)
        self.down_btn.setEnabled(enabled)
        
        if enabled:
            self.status_label.setText("Connected")
            self.status_label.setStyleSheet("QLabel { font-weight: bold; padding: 5px; color: green; }")
        else:
            self.status_label.setText("Disconnected")
            self.status_label.setStyleSheet("QLabel { font-weight: bold; padding: 5px; color: red; }")
    
    def send_velocity_command(self, direction):
        # Velocity is between -100 and 100
        mov_min = CONF.CMD_TYPE_VELOCITY_CHANGE_MIN
        mov_max = CONF.CMD_TYPE_VELOCITY_CHANGE_MAX
        throttle_min = 0
        throttle_max = CONF.CMD_TYPE_VELOCITY_CHANGE_MAX

        if direction == "forward":
            self.v_forward = min(mov_max, max(mov_min, self.v_forward + 1))
        elif direction == "backward":
            self.v_forward = min(mov_max, max(mov_min, self.v_forward - 1))

        elif direction == "right":
            self.v_right = min(mov_max, max(mov_min, self.v_right + 1))
        elif direction == "left":
            self.v_right = min(mov_max, max(mov_min, self.v_right - 1))

        elif direction == "up":
            self.v_throttle = min(throttle_max, max(throttle_min, self.v_throttle + 1))
        elif direction == "down":
            self.v_throttle = min(throttle_max, max(throttle_min, self.v_throttle - 1))

        self.update_velocity_display()
        self.parent_viewer.send_velocity_command(self.v_forward, self.v_right, self.v_throttle)
        self.last_command_label.setText(f"Last Command: VELOCITY {direction.upper()}")
    
    def update_velocity_display(self):
        """Update the velocity display labels"""
        self.forward_velocity_label.setText(f"B/F (-100 to 100): {self.v_forward}")
        self.right_velocity_label.setText(f"L/R (-100 to 100): {self.v_right}")
        self.up_velocity_label.setText(f"Throttle (0 to 100): {self.v_throttle}")

    def send_start_command(self):
        """Send start command as 8-byte packet"""
        self.parent_viewer.send_start_command()
        self.last_command_label.setText("Last Command: START")
        
    def send_stop_command(self):
        """Send stop command as 8-byte packet"""
        self.parent_viewer.send_stop_command()
        self.last_command_label.setText("Last Command: STOP")

    def send_arm_command(self):
        self.parent_viewer.send_arm_command(arm=True)
        self.last_command_label.setText("Last Command: ARM")

    def send_disarm_command(self):
        self.parent_viewer.send_arm_command(arm=False)
        self.last_command_label.setText("Last Command: DISARM")

    def send_crash_report_command(self):
        self.parent_viewer.send_crash_report_command()
        self.last_command_label.setText("Last Command: CRASH REPORT")

class ConfigurationTab(QtWidgets.QWidget):
    def __init__(self, parent_viewer):
        super().__init__()
        self.parent_viewer = parent_viewer
        self.setup_ui()
        
    def setup_ui(self):
        layout = QVBoxLayout(self)
        
        pid_group = QtWidgets.QGroupBox("PID Configuration")
        pid_layout = QtWidgets.QGridLayout(pid_group)
        
        pid_layout.addWidget(QtWidgets.QLabel(""), 0, 0)  # Empty corner
        pid_layout.addWidget(QtWidgets.QLabel("P"), 0, 1)
        pid_layout.addWidget(QtWidgets.QLabel("I"), 0, 2)
        pid_layout.addWidget(QtWidgets.QLabel("D"), 0, 3)
        pid_layout.addWidget(QtWidgets.QLabel("Update"), 0, 4)
        
        pid_layout.addWidget(QtWidgets.QLabel("Roll:"), 1, 0)
        self.roll_p_field = QtWidgets.QDoubleSpinBox()
        self.roll_p_field.setRange(CONF.PID_MIN_VALUE, CONF.PID_MAX_VALUE)
        self.roll_p_field.setDecimals(6)
        self.roll_p_field.setSingleStep(0.001)
        self.roll_p_field.setValue(CONF.PID_STARTING_ROLL_P)
        pid_layout.addWidget(self.roll_p_field, 1, 1)
        
        self.roll_i_field = QtWidgets.QDoubleSpinBox()
        self.roll_i_field.setRange(CONF.PID_MIN_VALUE, CONF.PID_MAX_VALUE)
        self.roll_i_field.setDecimals(6)
        self.roll_i_field.setSingleStep(0.001)
        self.roll_i_field.setValue(CONF.PID_STARTING_ROLL_I)
        pid_layout.addWidget(self.roll_i_field, 1, 2)
        
        self.roll_d_field = QtWidgets.QDoubleSpinBox()
        self.roll_d_field.setRange(CONF.PID_MIN_VALUE, CONF.PID_MAX_VALUE)
        self.roll_d_field.setDecimals(6)
        self.roll_d_field.setSingleStep(0.001)
        self.roll_d_field.setValue(CONF.PID_STARTING_ROLL_D)
        pid_layout.addWidget(self.roll_d_field, 1, 3)
        
        self.update_roll_btn = QtWidgets.QPushButton("Update Roll PID")
        self.update_roll_btn.setStyleSheet("QPushButton { background-color: #2196F3; color: white; font-weight: bold; padding: 5px; }")
        self.update_roll_btn.clicked.connect(self.update_roll_pid)
        self.update_roll_btn.setEnabled(False)
        pid_layout.addWidget(self.update_roll_btn, 1, 4)
        
        pid_layout.addWidget(QtWidgets.QLabel("Pitch:"), 2, 0)
        self.pitch_p_field = QtWidgets.QDoubleSpinBox()
        self.pitch_p_field.setRange(CONF.PID_MIN_VALUE, CONF.PID_MAX_VALUE)
        self.pitch_p_field.setDecimals(6)
        self.pitch_p_field.setSingleStep(0.001)
        self.pitch_p_field.setValue(CONF.PID_STARTING_PITCH_P)
        pid_layout.addWidget(self.pitch_p_field, 2, 1)
        
        self.pitch_i_field = QtWidgets.QDoubleSpinBox()
        self.pitch_i_field.setRange(CONF.PID_MIN_VALUE, CONF.PID_MAX_VALUE)
        self.pitch_i_field.setDecimals(6)
        self.pitch_i_field.setSingleStep(0.001)
        self.pitch_i_field.setValue(CONF.PID_STARTING_PITCH_I)
        pid_layout.addWidget(self.pitch_i_field, 2, 2)
        
        self.pitch_d_field = QtWidgets.QDoubleSpinBox()
        self.pitch_d_field.setRange(CONF.PID_MIN_VALUE, CONF.PID_MAX_VALUE)
        self.pitch_d_field.setDecimals(6)
        self.pitch_d_field.setSingleStep(0.001)
        self.pitch_d_field.setValue(CONF.PID_STARTING_PITCH_D)
        pid_layout.addWidget(self.pitch_d_field, 2, 3)
        
        self.update_pitch_btn = QtWidgets.QPushButton("Update Pitch PID")
        self.update_pitch_btn.setStyleSheet("QPushButton { background-color: #2196F3; color: white; font-weight: bold; padding: 5px; }")
        self.update_pitch_btn.clicked.connect(self.update_pitch_pid)
        self.update_pitch_btn.setEnabled(False)
        pid_layout.addWidget(self.update_pitch_btn, 2, 4)
        
        pid_layout.addWidget(QtWidgets.QLabel("Yaw:"), 3, 0)
        self.yaw_p_field = QtWidgets.QDoubleSpinBox()
        self.yaw_p_field.setRange(CONF.PID_MIN_VALUE, CONF.PID_MAX_VALUE)
        self.yaw_p_field.setDecimals(6)
        self.yaw_p_field.setSingleStep(0.001)
        self.yaw_p_field.setValue(CONF.PID_STARTING_YAW_P)
        pid_layout.addWidget(self.yaw_p_field, 3, 1)
        
        self.yaw_i_field = QtWidgets.QDoubleSpinBox()
        self.yaw_i_field.setRange(CONF.PID_MIN_VALUE, CONF.PID_MAX_VALUE)
        self.yaw_i_field.setDecimals(6)
        self.yaw_i_field.setSingleStep(0.001)
        self.yaw_i_field.setValue(CONF.PID_STARTING_YAW_I)
        pid_layout.addWidget(self.yaw_i_field, 3, 2)
        
        self.yaw_d_field = QtWidgets.QDoubleSpinBox()
        self.yaw_d_field.setRange(CONF.PID_MIN_VALUE, CONF.PID_MAX_VALUE)
        self.yaw_d_field.setDecimals(6)
        self.yaw_d_field.setSingleStep(0.001)
        self.yaw_d_field.setValue(CONF.PID_STARTING_YAW_D)
        pid_layout.addWidget(self.yaw_d_field, 3, 3)
        
        self.update_yaw_btn = QtWidgets.QPushButton("Update Yaw PID")
        self.update_yaw_btn.setStyleSheet("QPushButton { background-color: #2196F3; color: white; font-weight: bold; padding: 5px; }")
        self.update_yaw_btn.clicked.connect(self.update_yaw_pid)
        self.update_yaw_btn.setEnabled(False)
        pid_layout.addWidget(self.update_yaw_btn, 3, 4)
        
        layout.addWidget(pid_group)
        
        # button_group = QtWidgets.QGroupBox("Global PID Controls")
        # button_layout = QHBoxLayout(button_group)
        
        # self.update_all_btn = QtWidgets.QPushButton("Update All PID Values")
        # self.update_all_btn.setStyleSheet("QPushButton { background-color: #4CAF50; color: white; font-weight: bold; padding: 10px; }")
        # self.update_all_btn.clicked.connect(self.update_all_pid)
        # self.update_all_btn.setEnabled(False)
        
        # button_layout.addWidget(self.update_all_btn)
        
        # layout.addWidget(button_group)
        
        status_group = QtWidgets.QGroupBox("Status")
        status_layout = QVBoxLayout(status_group)
        
        self.status_label = QtWidgets.QLabel("Disconnected")
        self.status_label.setStyleSheet("QLabel { font-weight: bold; padding: 5px; }")
        
        self.last_update_label = QtWidgets.QLabel("Last Update: None")
        self.last_update_label.setStyleSheet("QLabel { padding: 5px; }")
        
        status_layout.addWidget(self.status_label)
        status_layout.addWidget(self.last_update_label)
        
        layout.addWidget(status_group)
        layout.addStretch()
    
    def set_buttons_enabled(self, enabled):
        """Enable or disable PID update buttons"""
        self.update_roll_btn.setEnabled(enabled)
        self.update_pitch_btn.setEnabled(enabled)
        self.update_yaw_btn.setEnabled(enabled)
        # self.update_all_btn.setEnabled(enabled)
        
        if enabled:
            self.status_label.setText("Connected")
            self.status_label.setStyleSheet("QLabel { font-weight: bold; padding: 5px; color: green; }")
        else:
            self.status_label.setText("Disconnected")
            self.status_label.setStyleSheet("QLabel { font-weight: bold; padding: 5px; color: red; }")
    
    def update_roll_pid(self):
        """Update Roll PID values"""
        p_value = self.roll_p_field.value()
        i_value = self.roll_i_field.value()
        d_value = self.roll_d_field.value()
        self.parent_viewer.send_pid_command("roll", p_value, i_value, d_value)
        self.last_update_label.setText(f"Last Update: Roll PID (P:{p_value:.3f}, I:{i_value:.3f}, D:{d_value:.3f})")
    
    def update_pitch_pid(self):
        """Update Pitch PID values"""
        p_value = self.pitch_p_field.value()
        i_value = self.pitch_i_field.value()
        d_value = self.pitch_d_field.value()
        self.parent_viewer.send_pid_command("pitch", p_value, i_value, d_value)
        self.last_update_label.setText(f"Last Update: Pitch PID (P:{p_value:.3f}, I:{i_value:.3f}, D:{d_value:.3f})")
    
    def update_yaw_pid(self):
        """Update Yaw PID values"""
        p_value = self.yaw_p_field.value()
        i_value = self.yaw_i_field.value()
        d_value = self.yaw_d_field.value()
        self.parent_viewer.send_pid_command("yaw", p_value, i_value, d_value)
        self.last_update_label.setText(f"Last Update: Yaw PID (P:{p_value:.3f}, I:{i_value:.3f}, D:{d_value:.3f})")
    
    def update_all_pid(self):
        """Update all PID values"""
        self.update_roll_pid()
        self.update_pitch_pid() 
        self.update_yaw_pid()
        self.last_update_label.setText("Last Update: All PID values updated")

class ActuatorPlotter(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.setup_ui()
        self.setup_data()
        
    def setup_ui(self):
        layout = QVBoxLayout(self)
        
        controls = QHBoxLayout()

        motor_group = QtWidgets.QGroupBox("Motor Data")
        motor_layout = QHBoxLayout(motor_group)
        
        self.motor_throttle_checkbox = QCheckBox("Motor Throttle")
        self.motor_throttle_checkbox.setChecked(True)
        self.motor_throttle_checkbox.stateChanged.connect(self.toggle_motor_throttle)
        
        self.motor_target_throttle_checkbox = QCheckBox("Motor Target Throttle")
        self.motor_target_throttle_checkbox.setChecked(True)
        self.motor_target_throttle_checkbox.stateChanged.connect(self.toggle_motor_target_throttle)
        
        motor_layout.addWidget(self.motor_throttle_checkbox)
        motor_layout.addWidget(self.motor_target_throttle_checkbox)
        
        servo_group = QtWidgets.QGroupBox("Servo Data")
        servo_layout = QHBoxLayout(servo_group)
        
        self.servo_angle_checkbox = QCheckBox("Servo Angle")
        self.servo_angle_checkbox.setChecked(True)
        self.servo_angle_checkbox.stateChanged.connect(self.toggle_servo_angle)
        
        self.servo_target_angle_checkbox = QCheckBox("Servo Target Angle")
        self.servo_target_angle_checkbox.setChecked(True)
        self.servo_target_angle_checkbox.stateChanged.connect(self.toggle_servo_target_angle)
        
        servo_layout.addWidget(self.servo_angle_checkbox)
        servo_layout.addWidget(self.servo_target_angle_checkbox)
        
        buttons_group = QtWidgets.QGroupBox("Controls")
        buttons_layout = QHBoxLayout(buttons_group)
        
        self.clear_btn = QPushButton("Clear Data")
        self.clear_btn.clicked.connect(self.clear_data)
        
        self.load_btn = QPushButton("Load from File")
        self.load_btn.clicked.connect(self.load_from_file)
        
        buttons_layout.addWidget(self.clear_btn)
        buttons_layout.addWidget(self.load_btn)
        
        controls.addWidget(motor_group)
        controls.addWidget(servo_group)
        controls.addWidget(buttons_group)
        controls.addStretch()
        
        layout.addLayout(controls)
        
        self.motor_widget = pg.PlotWidget()
        self.motor_widget.setLabel('left', 'Throttle (%)')
        self.motor_widget.setLabel('bottom', 'Time (seconds)')
        self.motor_widget.setTitle('Motor Throttle Data')
        self.motor_widget.addLegend()
        self.motor_widget.showGrid(x=True, y=True)
        
        self.servo_widget = pg.PlotWidget()
        self.servo_widget.setLabel('left', 'Angle (degrees)')
        self.servo_widget.setLabel('bottom', 'Time (seconds)')
        self.servo_widget.setTitle('Servo Angle Data')
        self.servo_widget.addLegend()
        self.servo_widget.showGrid(x=True, y=True)
        
        layout.addWidget(self.motor_widget)
        layout.addWidget(self.servo_widget)
        
    def setup_data(self):
        self.max_points = 5000  # Maximum number of points to display
        self.start_time = None

        self.time_data = deque(maxlen=self.max_points)
        
        # Motor data - store data for each motor by name
        self.motor_data = {}  # Will store {motor_name: {'throttle': deque, 'target_throttle': deque}}
        
        # Servo data - store data for each servo by name
        self.servo_data = {}  # Will store {servo_name: {'angle': deque, 'target_angle': deque}}
        
        # Plot curves - will be created dynamically as motors/servos are encountered
        self.motor_curves = {}  # Will store {motor_name: {'throttle': curve, 'target_throttle': curve}}
        self.servo_curves = {}  # Will store {servo_name: {'angle': curve, 'target_angle': curve}}
        
    def add_actuator_data(self, actuator_data):
        """Add new actuator data point"""
        current_time = datetime.now()
        
        if self.start_time is None:
            self.start_time = current_time
            
        time_seconds = (current_time - self.start_time).total_seconds()
        self.time_data.append(time_seconds)

        for actuator_name, actuator_info in actuator_data.items():
            if actuator_info.get("type") == "motor":
                # Initialize motor data if first time seeing this motor
                if actuator_name not in self.motor_data:
                    self.motor_data[actuator_name] = {
                        'throttle': deque(maxlen=self.max_points),
                        'target_throttle': deque(maxlen=self.max_points)
                    }
                    self.motor_curves[actuator_name] = {
                        'throttle': self.motor_widget.plot(
                            pen=pg.mkPen(color='r', width=2), 
                            name=f'{actuator_name} Throttle'
                        ),
                        'target_throttle': self.motor_widget.plot(
                            pen=pg.mkPen(color='r', width=2, style=QtCore.Qt.DashLine), 
                            name=f'{actuator_name} Target Throttle'
                        )
                    }
                
                throttle = actuator_info.get("throttle", 0)
                target_throttle = actuator_info.get("target_throttle", 0)
                
                self.motor_data[actuator_name]['throttle'].append(throttle)
                self.motor_data[actuator_name]['target_throttle'].append(target_throttle)
                
            elif actuator_info.get("type") == "servo":
                # Initialize servo data if first time seeing this servo
                if actuator_name not in self.servo_data:
                    self.servo_data[actuator_name] = {
                        'angle': deque(maxlen=self.max_points),
                        'target_angle': deque(maxlen=self.max_points)
                    }
                    # Create plot curves for this servo
                    self.servo_curves[actuator_name] = {
                        'angle': self.servo_widget.plot(
                            pen=pg.mkPen(color='b', width=2), 
                            name=f'{actuator_name} Angle'
                        ),
                        'target_angle': self.servo_widget.plot(
                            pen=pg.mkPen(color='b', width=2, style=QtCore.Qt.DashLine), 
                            name=f'{actuator_name} Target Angle'
                        )
                    }
                
                angle = actuator_info.get("angle", 0)
                target_angle = actuator_info.get("target_angle", 0)
                
                self.servo_data[actuator_name]['angle'].append(angle)
                self.servo_data[actuator_name]['target_angle'].append(target_angle)

        self.update_plots()
        
    def update_plots(self):
        """Update the plot curves with current data"""
        time_array = np.array(self.time_data)
        
        for motor_name, motor_curves in self.motor_curves.items():
            if motor_name in self.motor_data:
                if self.motor_throttle_checkbox.isChecked():
                    motor_curves['throttle'].setData(
                        time_array, 
                        np.array(self.motor_data[motor_name]['throttle'])
                    )
                else:
                    motor_curves['throttle'].setData([], [])
                    
                if self.motor_target_throttle_checkbox.isChecked():
                    motor_curves['target_throttle'].setData(
                        time_array, 
                        np.array(self.motor_data[motor_name]['target_throttle'])
                    )
                else:
                    motor_curves['target_throttle'].setData([], [])

        for servo_name, servo_curves in self.servo_curves.items():
            if servo_name in self.servo_data:
                if self.servo_angle_checkbox.isChecked():
                    servo_curves['angle'].setData(
                        time_array, 
                        np.array(self.servo_data[servo_name]['angle'])
                    )
                else:
                    servo_curves['angle'].setData([], [])
                    
                if self.servo_target_angle_checkbox.isChecked():
                    servo_curves['target_angle'].setData(
                        time_array, 
                        np.array(self.servo_data[servo_name]['target_angle'])
                    )
                else:
                    servo_curves['target_angle'].setData([], [])
    
    def toggle_motor_throttle(self):
        self.update_plots()
        
    def toggle_motor_target_throttle(self):
        self.update_plots()
        
    def toggle_servo_angle(self):
        self.update_plots()
        
    def toggle_servo_target_angle(self):
        self.update_plots()
    
    def clear_data(self):
        self.time_data.clear()
        
        for motor_name in self.motor_data:
            self.motor_data[motor_name]['throttle'].clear()
            self.motor_data[motor_name]['target_throttle'].clear()
            
        for servo_name in self.servo_data:
            self.servo_data[servo_name]['angle'].clear()
            self.servo_data[servo_name]['target_angle'].clear()
            
        for motor_curves in self.motor_curves.values():
            motor_curves['throttle'].setData([], [])
            motor_curves['target_throttle'].setData([], [])
            
        for servo_curves in self.servo_curves.values():
            servo_curves['angle'].setData([], [])
            servo_curves['target_angle'].setData([], [])
            
        self.start_time = None
        
    def load_from_file(self):
        file_path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Load Actuator Data", "", "Log Files (*.log);;All Files (*)"
        )
        
        if file_path:
            try:
                with open(file_path, 'r') as file:
                    # Clear existing data first
                    self.clear_data()
                    
                    for line_num, line in enumerate(file, 1):
                        try:
                            data = json.loads(line.strip())
                            if data.get("type") == "actuators":
                                actuator_data = data.get("data", {})
                                self.add_actuator_data(actuator_data)
                        except json.JSONDecodeError:
                            print(f"Warning: Skipping invalid JSON on line {line_num}")
                            continue
                            
            except Exception as e:
                QtWidgets.QMessageBox.critical(
                    self, "Error", f"Failed to load file: {str(e)}"
                )


class AttitudePlotter(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.setup_ui()
        self.setup_data()
        
    def setup_ui(self):
        layout = QVBoxLayout(self)
        
        controls = QHBoxLayout()
        
        attitude_group = QtWidgets.QGroupBox("Attitude Data")
        attitude_layout = QHBoxLayout(attitude_group)
        
        self.roll_checkbox = QCheckBox("Roll (X)")
        self.roll_checkbox.setChecked(True)
        self.roll_checkbox.stateChanged.connect(self.toggle_roll)
        
        self.pitch_checkbox = QCheckBox("Pitch (Y)")
        self.pitch_checkbox.setChecked(True)
        self.pitch_checkbox.stateChanged.connect(self.toggle_pitch)
        
        self.yaw_checkbox = QCheckBox("Yaw (Z)")
        self.yaw_checkbox.setChecked(True)
        self.yaw_checkbox.stateChanged.connect(self.toggle_yaw)
        
        attitude_layout.addWidget(self.roll_checkbox)
        attitude_layout.addWidget(self.pitch_checkbox)
        attitude_layout.addWidget(self.yaw_checkbox)
        
        pid_attitude_group = QtWidgets.QGroupBox("PID Attitude Data")
        pid_attitude_layout = QHBoxLayout(pid_attitude_group)
        
        self.pid_roll_checkbox = QCheckBox("PID Roll (X)")
        self.pid_roll_checkbox.setChecked(True)
        self.pid_roll_checkbox.stateChanged.connect(self.toggle_pid_roll)
        
        self.pid_pitch_checkbox = QCheckBox("PID Pitch (Y)")
        self.pid_pitch_checkbox.setChecked(True)
        self.pid_pitch_checkbox.stateChanged.connect(self.toggle_pid_pitch)
        
        self.pid_yaw_checkbox = QCheckBox("PID Yaw (Z)")
        self.pid_yaw_checkbox.setChecked(True)
        self.pid_yaw_checkbox.stateChanged.connect(self.toggle_pid_yaw)
        
        pid_attitude_layout.addWidget(self.pid_roll_checkbox)
        pid_attitude_layout.addWidget(self.pid_pitch_checkbox)
        pid_attitude_layout.addWidget(self.pid_yaw_checkbox)
        
        imu_group = QtWidgets.QGroupBox("IMU Data")
        imu_layout = QHBoxLayout(imu_group)
        
        self.ax_checkbox = QCheckBox("Accel X")
        self.ax_checkbox.setChecked(False)
        self.ax_checkbox.stateChanged.connect(self.toggle_ax)
        
        self.ay_checkbox = QCheckBox("Accel Y")
        self.ay_checkbox.setChecked(False)
        self.ay_checkbox.stateChanged.connect(self.toggle_ay)
        
        self.az_checkbox = QCheckBox("Accel Z")
        self.az_checkbox.setChecked(False)
        self.az_checkbox.stateChanged.connect(self.toggle_az)
        
        self.gx_checkbox = QCheckBox("Gyro X")
        self.gx_checkbox.setChecked(False)
        self.gx_checkbox.stateChanged.connect(self.toggle_gx)
        
        self.gy_checkbox = QCheckBox("Gyro Y")
        self.gy_checkbox.setChecked(False)
        self.gy_checkbox.stateChanged.connect(self.toggle_gy)
        
        self.gz_checkbox = QCheckBox("Gyro Z")
        self.gz_checkbox.setChecked(False)
        self.gz_checkbox.stateChanged.connect(self.toggle_gz)
        
        imu_layout.addWidget(self.ax_checkbox)
        imu_layout.addWidget(self.ay_checkbox)
        imu_layout.addWidget(self.az_checkbox)
        imu_layout.addWidget(self.gx_checkbox)
        imu_layout.addWidget(self.gy_checkbox)
        imu_layout.addWidget(self.gz_checkbox)

        buttons_group = QtWidgets.QGroupBox("Controls")
        buttons_layout = QHBoxLayout(buttons_group)
        
        self.clear_btn = QPushButton("Clear Data")
        self.clear_btn.clicked.connect(self.clear_data)
        
        self.load_btn = QPushButton("Load from File")
        self.load_btn.clicked.connect(self.load_from_file)
        
        buttons_layout.addWidget(self.clear_btn)
        buttons_layout.addWidget(self.load_btn)
        
        controls.addWidget(attitude_group)
        controls.addWidget(pid_attitude_group)
        controls.addWidget(imu_group)
        controls.addWidget(buttons_group)
        controls.addStretch()
        
        layout.addLayout(controls)
        
        self.attitude_widget = pg.PlotWidget()
        self.attitude_widget.setLabel('left', 'Angle (degrees)')
        self.attitude_widget.setLabel('bottom', 'Time (seconds)')
        self.attitude_widget.setTitle('Attitude Data (Roll, Pitch, Yaw)')
        self.attitude_widget.addLegend()
        self.attitude_widget.showGrid(x=True, y=True)
        
        self.accel_widget = pg.PlotWidget()
        self.accel_widget.setLabel('left', 'Acceleration (m/s²)')
        self.accel_widget.setLabel('bottom', 'Time (seconds)')
        self.accel_widget.setTitle('Accelerometer Data (X, Y, Z)')
        self.accel_widget.addLegend()
        self.accel_widget.showGrid(x=True, y=True)
        
        self.gyro_widget = pg.PlotWidget()
        self.gyro_widget.setLabel('left', 'Angular Velocity (°/s)')
        self.gyro_widget.setLabel('bottom', 'Time (seconds)')
        self.gyro_widget.setTitle('Gyroscope Data (X, Y, Z)')
        self.gyro_widget.addLegend()
        self.gyro_widget.showGrid(x=True, y=True)
        
        layout.addWidget(self.attitude_widget)
        layout.addWidget(self.accel_widget)
        layout.addWidget(self.gyro_widget)
        
    def setup_data(self):
        self.max_points = 5_000  # Maximum number of points to display
        self.start_time = None
        
        self.time_data = deque(maxlen=self.max_points)
        
        self.roll_data = deque(maxlen=self.max_points)
        self.pitch_data = deque(maxlen=self.max_points)
        self.yaw_data = deque(maxlen=self.max_points)
        
        self.pid_roll_data = deque(maxlen=self.max_points)
        self.pid_pitch_data = deque(maxlen=self.max_points)
        self.pid_yaw_data = deque(maxlen=self.max_points)
        
        self.ax_data = deque(maxlen=self.max_points)
        self.ay_data = deque(maxlen=self.max_points)
        self.az_data = deque(maxlen=self.max_points)
        
        self.gx_data = deque(maxlen=self.max_points)
        self.gy_data = deque(maxlen=self.max_points)
        self.gz_data = deque(maxlen=self.max_points)

        self.roll_curve = self.attitude_widget.plot(
            pen=pg.mkPen(color='r', width=2), 
            name='Roll (X)'
        )
        self.pitch_curve = self.attitude_widget.plot(
            pen=pg.mkPen(color='g', width=2), 
            name='Pitch (Y)'
        )
        self.yaw_curve = self.attitude_widget.plot(
            pen=pg.mkPen(color='b', width=2), 
            name='Yaw (Z)'
        )
        
        self.pid_roll_curve = self.attitude_widget.plot(
            pen=pg.mkPen(color='r', width=2, style=QtCore.Qt.DashLine), 
            name='PID Roll (X)'
        )
        self.pid_pitch_curve = self.attitude_widget.plot(
            pen=pg.mkPen(color='g', width=2, style=QtCore.Qt.DashLine), 
            name='PID Pitch (Y)'
        )
        self.pid_yaw_curve = self.attitude_widget.plot(
            pen=pg.mkPen(color='b', width=2, style=QtCore.Qt.DashLine), 
            name='PID Yaw (Z)'
        )
        
        self.ax_curve = self.accel_widget.plot(
            pen=pg.mkPen(color='r', width=2), 
            name='Accel X'
        )
        self.ay_curve = self.accel_widget.plot(
            pen=pg.mkPen(color='g', width=2), 
            name='Accel Y'
        )
        self.az_curve = self.accel_widget.plot(
            pen=pg.mkPen(color='b', width=2), 
            name='Accel Z'
        )
        
        self.gx_curve = self.gyro_widget.plot(
            pen=pg.mkPen(color='r', width=2), 
            name='Gyro X'
        )
        self.gy_curve = self.gyro_widget.plot(
            pen=pg.mkPen(color='g', width=2), 
            name='Gyro Y'
        )
        self.gz_curve = self.gyro_widget.plot(
            pen=pg.mkPen(color='b', width=2), 
            name='Gyro Z'
        )
        
    def add_attitude_data(self, attitude_data):
        current_time = datetime.now()
        
        if self.start_time is None:
            self.start_time = current_time

        time_seconds = (current_time - self.start_time).total_seconds()
        
        roll = attitude_data.get("roll", 0)
        pitch = attitude_data.get("pitch", 0)
        yaw = attitude_data.get("yaw", 0)
        
        self.time_data.append(time_seconds)
        self.roll_data.append(roll)
        self.pitch_data.append(pitch)
        self.yaw_data.append(yaw)

        if len(self.pid_roll_data) > 0:
            self.pid_roll_data.append(self.pid_roll_data[-1])
            self.pid_pitch_data.append(self.pid_pitch_data[-1])
            self.pid_yaw_data.append(self.pid_yaw_data[-1])
        else:
            self.pid_roll_data.append(0)
            self.pid_pitch_data.append(0)
            self.pid_yaw_data.append(0)

        if len(self.ax_data) > 0:
            self.ax_data.append(self.ax_data[-1])
            self.ay_data.append(self.ay_data[-1])
            self.az_data.append(self.az_data[-1])
            self.gx_data.append(self.gx_data[-1])
            self.gy_data.append(self.gy_data[-1])
            self.gz_data.append(self.gz_data[-1])
        else:
            self.ax_data.append(0)
            self.ay_data.append(0)
            self.az_data.append(0)
            self.gx_data.append(0)
            self.gy_data.append(0)
            self.gz_data.append(0)
        
        self.update_plots()
        
    def add_imu_data(self, imu_data):
        current_time = datetime.now()
        
        if self.start_time is None:
            self.start_time = current_time
            
        time_seconds = (current_time - self.start_time).total_seconds()

        ax = imu_data.get("ax", 0)
        ay = imu_data.get("ay", 0)
        az = imu_data.get("az", 0)
        gx = imu_data.get("gx", 0)  
        gy = imu_data.get("gy", 0)
        gz = imu_data.get("gz", 0)
        
        self.time_data.append(time_seconds)
        self.ax_data.append(ax / 1000.0)
        self.ay_data.append(ay / 1000.0)
        self.az_data.append(az / 1000.0)
        self.gx_data.append(gx / 1000.0)  # Convert back to °/s
        self.gy_data.append(gy / 1000.0)
        self.gz_data.append(gz / 1000.0)

        if len(self.roll_data) > 0:
            self.roll_data.append(self.roll_data[-1])
            self.pitch_data.append(self.pitch_data[-1])
            self.yaw_data.append(self.yaw_data[-1])
        else:
            self.roll_data.append(0)
            self.pitch_data.append(0)
            self.yaw_data.append(0)

        if len(self.pid_roll_data) > 0:
            self.pid_roll_data.append(self.pid_roll_data[-1])
            self.pid_pitch_data.append(self.pid_pitch_data[-1])
            self.pid_yaw_data.append(self.pid_yaw_data[-1])
        else:
            self.pid_roll_data.append(0)
            self.pid_pitch_data.append(0)
            self.pid_yaw_data.append(0)

        self.update_plots()
        
    def add_pid_attitude_data(self, pid_attitude_data):
        current_time = datetime.now()
        
        if self.start_time is None:
            self.start_time = current_time
            
        time_seconds = (current_time - self.start_time).total_seconds()
        
        pid_roll = pid_attitude_data.get("roll", 0)
        pid_pitch = pid_attitude_data.get("pitch", 0)
        pid_yaw = pid_attitude_data.get("yaw", 0)
        
        self.time_data.append(time_seconds)
        self.pid_roll_data.append(pid_roll)
        self.pid_pitch_data.append(pid_pitch)
        self.pid_yaw_data.append(pid_yaw)
        
        if len(self.roll_data) > 0:
            self.roll_data.append(self.roll_data[-1])
            self.pitch_data.append(self.pitch_data[-1])
            self.yaw_data.append(self.yaw_data[-1])
        else:
            self.roll_data.append(0)
            self.pitch_data.append(0)
            self.yaw_data.append(0)
        
        if len(self.ax_data) > 0:
            self.ax_data.append(self.ax_data[-1])
            self.ay_data.append(self.ay_data[-1])
            self.az_data.append(self.az_data[-1])
            self.gx_data.append(self.gx_data[-1])
            self.gy_data.append(self.gy_data[-1])
            self.gz_data.append(self.gz_data[-1])
        else:
            self.ax_data.append(0)
            self.ay_data.append(0)
            self.az_data.append(0)
            self.gx_data.append(0)
            self.gy_data.append(0)
            self.gz_data.append(0)
        
        self.update_plots()
        
    def update_plots(self):
        time_array = np.array(self.time_data)
        
        if self.roll_checkbox.isChecked():
            self.roll_curve.setData(time_array, np.array(self.roll_data))
        
        if self.pitch_checkbox.isChecked():
            self.pitch_curve.setData(time_array, np.array(self.pitch_data))
            
        if self.yaw_checkbox.isChecked():
            self.yaw_curve.setData(time_array, np.array(self.yaw_data))
            
        if self.pid_roll_checkbox.isChecked():
            self.pid_roll_curve.setData(time_array, np.array(self.pid_roll_data))
        
        if self.pid_pitch_checkbox.isChecked():
            self.pid_pitch_curve.setData(time_array, np.array(self.pid_pitch_data))
            
        if self.pid_yaw_checkbox.isChecked():
            self.pid_yaw_curve.setData(time_array, np.array(self.pid_yaw_data))

        if self.ax_checkbox.isChecked():
            self.ax_curve.setData(time_array, np.array(self.ax_data))
            
        if self.ay_checkbox.isChecked():
            self.ay_curve.setData(time_array, np.array(self.ay_data))
            
        if self.az_checkbox.isChecked():
            self.az_curve.setData(time_array, np.array(self.az_data))
            
        if self.gx_checkbox.isChecked():
            self.gx_curve.setData(time_array, np.array(self.gx_data))
            
        if self.gy_checkbox.isChecked():
            self.gy_curve.setData(time_array, np.array(self.gy_data))
            
        if self.gz_checkbox.isChecked():
            self.gz_curve.setData(time_array, np.array(self.gz_data))
            
    def toggle_roll(self, state):
        if state:
            self.roll_curve.setData(np.array(self.time_data), np.array(self.roll_data))
        else:
            self.roll_curve.setData([], [])
            
    def toggle_pitch(self, state):
        if state:
            self.pitch_curve.setData(np.array(self.time_data), np.array(self.pitch_data))
        else:
            self.pitch_curve.setData([], [])
            
    def toggle_yaw(self, state):
        if state:
            self.yaw_curve.setData(np.array(self.time_data), np.array(self.yaw_data))
        else:
            self.yaw_curve.setData([], [])
            
    def toggle_pid_roll(self, state):
        if state:
            self.pid_roll_curve.setData(np.array(self.time_data), np.array(self.pid_roll_data))
        else:
            self.pid_roll_curve.setData([], [])
            
    def toggle_pid_pitch(self, state):
        if state:
            self.pid_pitch_curve.setData(np.array(self.time_data), np.array(self.pid_pitch_data))
        else:
            self.pid_pitch_curve.setData([], [])
            
    def toggle_pid_yaw(self, state):
        if state:
            self.pid_yaw_curve.setData(np.array(self.time_data), np.array(self.pid_yaw_data))
        else:
            self.pid_yaw_curve.setData([], [])
            
    def toggle_ax(self, state):
        if state:
            self.ax_curve.setData(np.array(self.time_data), np.array(self.ax_data))
        else:
            self.ax_curve.setData([], [])
            
    def toggle_ay(self, state):
        if state:
            self.ay_curve.setData(np.array(self.time_data), np.array(self.ay_data))
        else:
            self.ay_curve.setData([], [])
            
    def toggle_az(self, state):
        if state:
            self.az_curve.setData(np.array(self.time_data), np.array(self.az_data))
        else:
            self.az_curve.setData([], [])
            
    def toggle_gx(self, state):
        if state:
            self.gx_curve.setData(np.array(self.time_data), np.array(self.gx_data))
        else:
            self.gx_curve.setData([], [])
            
    def toggle_gy(self, state):
        if state:
            self.gy_curve.setData(np.array(self.time_data), np.array(self.gy_data))
        else:
            self.gy_curve.setData([], [])
            
    def toggle_gz(self, state):
        if state:
            self.gz_curve.setData(np.array(self.time_data), np.array(self.gz_data))
        else:
            self.gz_curve.setData([], [])
            
    def clear_data(self):
        self.time_data.clear()
        self.roll_data.clear()
        self.pitch_data.clear()
        self.yaw_data.clear()
        self.pid_roll_data.clear()
        self.pid_pitch_data.clear()
        self.pid_yaw_data.clear()
        self.ax_data.clear()
        self.ay_data.clear()
        self.az_data.clear()
        self.gx_data.clear()
        self.gy_data.clear()
        self.gz_data.clear()
        self.start_time = None
        
        self.roll_curve.setData([], [])
        self.pitch_curve.setData([], [])
        self.yaw_curve.setData([], [])
        self.pid_roll_curve.setData([], [])
        self.pid_pitch_curve.setData([], [])
        self.pid_yaw_curve.setData([], [])
        self.ax_curve.setData([], [])
        self.ay_curve.setData([], [])
        self.az_curve.setData([], [])
        self.gx_curve.setData([], [])
        self.gy_curve.setData([], [])
        self.gz_curve.setData([], [])
        
    def load_from_file(self):
        try:
            logs_dir = os.path.join(_GUI_DIR, "Logs")
            file_path, _ = QtWidgets.QFileDialog.getOpenFileName(
                self, 
                "Select Flight Data Log File", 
                logs_dir,
                "Log Files (*.log);;All Files (*)"
            )
            
            if not file_path:
                return
                
            if not os.path.exists(file_path):
                QtWidgets.QMessageBox.warning(self, "Warning", "Selected file does not exist!")
                return
                
            self.clear_data()
            
            with open(file_path, 'r', encoding='utf-8') as f:
                lines = f.readlines()
                
            if not lines:
                QtWidgets.QMessageBox.information(self, "Info", "No data found in log file!")
                return
                
            attitude_count = 0
            imu_count = 0
            
            for i, line in enumerate(lines):
                try:
                    data = json.loads(line.strip())
                    
                    if data.get("type") == "attitude":
                        attitude_data = data.get("data", {})
                        
                        # Use line number as time for file data (since we don't have timestamps)
                        time_seconds = i / 200  # Assume 200Hz data rate

                        roll = attitude_data.get("roll", 0)
                        pitch = attitude_data.get("pitch", 0)
                        yaw = attitude_data.get("yaw", 0)
                        
                        self.time_data.append(time_seconds)
                        self.roll_data.append(roll)
                        self.pitch_data.append(pitch)
                        self.yaw_data.append(yaw)

                        self.pid_roll_data.append(0)
                        self.pid_pitch_data.append(0)
                        self.pid_yaw_data.append(0)

                        self.ax_data.append(0)
                        self.ay_data.append(0)
                        self.az_data.append(0)
                        self.gx_data.append(0)
                        self.gy_data.append(0)
                        self.gz_data.append(0)
                        
                        attitude_count += 1
                        
                    elif data.get("type") == "imu_data":
                        imu_data = data.get("data", {})
                        
                        # Use line number as time for file data
                        time_seconds = i / 200  # Assume 200Hz data rate
                        
                        ax = imu_data.get("ax", 0)
                        ay = imu_data.get("ay", 0)
                        az = imu_data.get("az", 0)
                        gx = imu_data.get("gx", 0)
                        gy = imu_data.get("gy", 0)
                        gz = imu_data.get("gz", 0)
                        
                        self.time_data.append(time_seconds)
                        self.ax_data.append(ax / 1000.0)
                        self.ay_data.append(ay / 1000.0)
                        self.az_data.append(az / 1000.0)
                        self.gx_data.append(gx / 1000.0)  # Convert to °/s
                        self.gy_data.append(gy / 1000.0)
                        self.gz_data.append(gz / 1000.0)
                        
                        self.roll_data.append(0)
                        self.pitch_data.append(0)
                        self.yaw_data.append(0)

                        self.pid_roll_data.append(0)
                        self.pid_pitch_data.append(0)
                        self.pid_yaw_data.append(0)
                        
                        imu_count += 1
                        
                    elif data.get("type") == "pid_attitude":
                        pid_attitude_data = data.get("data", {})
                        
                        # Use line number as time for file data
                        time_seconds = i / 200  # Assume 200Hz data rate
                        
                        pid_roll = pid_attitude_data.get("roll", 0)
                        pid_pitch = pid_attitude_data.get("pitch", 0)
                        pid_yaw = pid_attitude_data.get("yaw", 0)
                        
                        self.time_data.append(time_seconds)
                        self.pid_roll_data.append(pid_roll)
                        self.pid_pitch_data.append(pid_pitch)
                        self.pid_yaw_data.append(pid_yaw)
                        
                        self.roll_data.append(0)
                        self.pitch_data.append(0)
                        self.yaw_data.append(0)

                        self.ax_data.append(0)
                        self.ay_data.append(0)
                        self.az_data.append(0)
                        self.gx_data.append(0)
                        self.gy_data.append(0)
                        self.gz_data.append(0)
                        
                        attitude_count += 1
                        
                except json.JSONDecodeError:
                    continue 
                    
            self.update_plots()
            QtWidgets.QMessageBox.information(self, "Success", 
                f"Loaded {attitude_count} attitude and {imu_count} IMU data points!")
            
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Error", f"Failed to load data: {str(e)}")

class SimLink(QtCore.QObject):
    """Receiver for the sim bridge's state feed (``board.py sim --gui-port``).

    A second interface alongside the gcs, not another producer on it:
    during a SIL run bridge.py owns the FC's wire, so the GUI cannot read the
    board at all and takes the FDM's truth, the FC's estimate and the FC's
    actuator commands from the bridge instead.

    Also the way back: stick positions go to the bridge as a reply on this same
    socket, so flying the sim needs no second port and no address to configure.

    No deframing here, unlike the serial path - UDP preserves message
    boundaries, so one datagram is exactly one JSON state object.
    """

    sample = QtCore.pyqtSignal(dict)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.socket = QUdpSocket(self)
        self.socket.readyRead.connect(self.receive)
        # Where the feed came from, and so where a stick reply goes. Learned
        # from the feed rather than configured: the bridge publishes from an
        # ephemeral port, which nothing can know in advance.
        self.peer = None

    def listen(self, port) -> bool:
        self.socket.close()
        self.peer = None
        return self.socket.bind(QHostAddress.LocalHost, port)

    def stop(self):
        self.socket.close()
        self.peer = None

    def send_rc(self, sticks) -> bool:
        """Send stick positions (microseconds, by channel name) to the bridge."""
        if self.peer is None:
            return False
        host, port = self.peer
        payload = json.dumps({"rc": sticks}).encode("ascii")
        return self.socket.writeDatagram(payload, host, port) == len(payload)

    @QtCore.pyqtSlot()
    def receive(self):
        while self.socket.hasPendingDatagrams():
            data, host, port = self.socket.readDatagram(self.socket.pendingDatagramSize())
            self.peer = (host, port)
            try:
                self.sample.emit(json.loads(data))
            except json.JSONDecodeError:
                print(f"Failed to decode sim datagram: {data[:64]}")


class SimRcControls(QtWidgets.QGroupBox):
    """Stick inputs for a SIL run, sent to the bridge over the sim link.

    Not RC frames the GUI puts on a wire: the bridge owns the CRSF link, so
    these are an override it folds into the sticks it is already sending, which
    is what lets it keep flying the instant this is switched off.

    The arm switch is deliberately absent. Arming stays with the bridge's own
    gesture - throttle low, switch up, wait for the FC's interlock - so a run
    arms the same way whether or not anyone is holding the sticks. The mode
    switch is here, though: it is an ordinary transmitter switch, and a pilot
    holding the sticks holds that too.
    """

    def __init__(self, parent_viewer):
        super().__init__("RC Sticks")
        self.parent_viewer = parent_viewer
        self.sliders = {}
        self.setup_ui()

        # Resent on a timer, not only when a slider moves: the bridge drops back
        # to its own sticks after GUI_RC_TIMEOUT of silence, so a stick held
        # still has to keep saying so.
        self.send_timer = QtCore.QTimer(self)
        self.send_timer.timeout.connect(self.send)

    def setup_ui(self):
        layout = QHBoxLayout(self)

        buttons = QVBoxLayout()
        self.enable_checkbox = QCheckBox("Send Sticks")
        self.enable_checkbox.toggled.connect(self.on_enable_toggled)
        self.center_btn = QPushButton("Center", clicked=self.center_sticks)
        self.status_label = QtWidgets.QLabel("Off")

        buttons.addWidget(self.enable_checkbox)
        buttons.addWidget(self.center_btn)
        buttons.addWidget(self.status_label)
        layout.addLayout(buttons)

        # Throttle alone starts at the bottom of its range rather than centred:
        # that is where the FC's arming interlock (ARM_THROTTLE_MAX) needs it.
        for name, initial in (("throttle", RC_MIN), ("roll", RC_MID),
                              ("pitch", RC_MID), ("yaw", RC_MID)):
            slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            slider.setRange(RC_MIN, RC_MAX)
            slider.setValue(initial)
            slider.setMinimumWidth(110)

            value_label = QtWidgets.QLabel(f"{initial} us")
            slider.valueChanged.connect(
                lambda us, label=value_label: label.setText(f"{us} us"))

            column = QVBoxLayout()
            column.addWidget(QtWidgets.QLabel(name.capitalize()))
            column.addWidget(slider)
            column.addWidget(value_label)
            layout.addLayout(column)

            self.sliders[name] = slider

    @QtCore.pyqtSlot(bool)
    def on_enable_toggled(self, checked):
        if checked:
            self.send()
            self.send_timer.start(SIM_RC_SEND_MS)
        else:
            # Nothing is sent to hand control back - going quiet is the signal,
            # and it is the same path a closed GUI takes.
            self.send_timer.stop()
            self.status_label.setText("Off")

    def center_sticks(self):
        """Centre roll, pitch and yaw. Throttle is left alone: it has no centre,
        and cutting it mid-hover would drop the vehicle."""
        for name in ("roll", "pitch", "yaw"):
            self.sliders[name].setValue(RC_MID)

    def send(self):
        sticks = {name: slider.value() for name, slider in self.sliders.items()}
        if self.parent_viewer.send_sim_rc(sticks):
            self.status_label.setText("Sending")
        else:
            self.status_label.setText("No bridge yet")


class SimPlotter(QtWidgets.QWidget):
    """The SIL run as graphs: the FC's own estimate against JSBSim's truth,
    plus the servo and motor commands the FC produced.

    Fed by SimLink, so it works while the serial tab is disconnected.
    """

    def __init__(self, parent_viewer):
        super().__init__()
        self.parent_viewer = parent_viewer
        self.setup_ui()
        self.setup_data()

    def setup_ui(self):
        layout = QVBoxLayout(self)

        controls = QHBoxLayout()

        link_group = QtWidgets.QGroupBox("Sim Link (UDP)")
        link_layout = QHBoxLayout(link_group)

        self.port_spinbox = QtWidgets.QSpinBox()
        self.port_spinbox.setRange(1024, 65535)
        self.port_spinbox.setValue(SIM_LINK_PORT)

        self.listen_btn = QPushButton("Listen", checkable=True, toggled=self.on_listen_toggled)
        self.link_status = QtWidgets.QLabel("Not listening")

        link_layout.addWidget(QtWidgets.QLabel("Port:"))
        link_layout.addWidget(self.port_spinbox)
        link_layout.addWidget(self.listen_btn)
        link_layout.addWidget(self.link_status)

        show_group = QtWidgets.QGroupBox("Show")
        show_layout = QHBoxLayout(show_group)

        self.estimate_checkbox = QCheckBox("FC Estimate")
        self.estimate_checkbox.setChecked(True)
        self.estimate_checkbox.stateChanged.connect(self.toggle_estimate)

        self.truth_checkbox = QCheckBox("JSBSim Truth")
        self.truth_checkbox.setChecked(True)
        self.truth_checkbox.stateChanged.connect(self.toggle_truth)

        show_layout.addWidget(self.estimate_checkbox)
        show_layout.addWidget(self.truth_checkbox)

        buttons_group = QtWidgets.QGroupBox("Controls")
        buttons_layout = QHBoxLayout(buttons_group)

        self.clear_btn = QPushButton("Clear Data")
        self.clear_btn.clicked.connect(self.clear_data)

        buttons_layout.addWidget(self.clear_btn)

        self.rc_controls = SimRcControls(self.parent_viewer)

        controls.addWidget(link_group)
        controls.addWidget(self.rc_controls)
        controls.addWidget(show_group)
        controls.addWidget(buttons_group)
        controls.addStretch()

        layout.addLayout(controls)

        self.altitude_widget = pg.PlotWidget()
        self.altitude_widget.setLabel('left', 'Altitude (m)')
        self.altitude_widget.setLabel('bottom', 'Sim Time (seconds)')
        self.altitude_widget.setTitle('Altitude - FC Estimate vs JSBSim')
        self.altitude_widget.addLegend()
        self.altitude_widget.showGrid(x=True, y=True)

        self.attitude_widget = pg.PlotWidget()
        self.attitude_widget.setLabel('left', 'Angle (degrees)')
        self.attitude_widget.setLabel('bottom', 'Sim Time (seconds)')
        self.attitude_widget.setTitle('Attitude - FC Estimate vs JSBSim')
        self.attitude_widget.addLegend()
        self.attitude_widget.showGrid(x=True, y=True)

        self.servo_widget = pg.PlotWidget()
        self.servo_widget.setLabel('left', 'Angle (degrees)')
        self.servo_widget.setLabel('bottom', 'Sim Time (seconds)')
        self.servo_widget.setTitle('Servo Commands (from FC)')
        self.servo_widget.addLegend()
        self.servo_widget.showGrid(x=True, y=True)

        self.motor_widget = pg.PlotWidget()
        self.motor_widget.setLabel('left', 'Throttle (0-1)')
        self.motor_widget.setLabel('bottom', 'Sim Time (seconds)')
        self.motor_widget.setTitle('Motor Commands (from FC)')
        self.motor_widget.addLegend()
        self.motor_widget.showGrid(x=True, y=True)

        # Each label already names its unit, so pyqtgraph's automatic SI prefix
        # only obscures it - a hovering throttle would read "500 (x0.001)".
        for widget in (self.altitude_widget, self.attitude_widget,
                       self.servo_widget, self.motor_widget):
            widget.getAxis('left').enableAutoSIPrefix(False)

        plots = QtWidgets.QGridLayout()
        plots.addWidget(self.altitude_widget, 0, 0)
        plots.addWidget(self.attitude_widget, 0, 1)
        plots.addWidget(self.servo_widget, 1, 0)
        plots.addWidget(self.motor_widget, 1, 1)
        layout.addLayout(plots)

    def setup_data(self):
        self.max_points = 5_000  # Maximum number of points to display

        self.time_data = deque(maxlen=self.max_points)

        self.nav_data = {k: deque(maxlen=self.max_points) for k in SIM_PLOT_KEYS}
        self.truth_data = {k: deque(maxlen=self.max_points) for k in SIM_PLOT_KEYS}

        # One curve per servo/motor, created when that index is first seen: the
        # feed carries however many the FC actually commanded, which the GUI has
        # no other way to know.
        self.servo_data = {}
        self.motor_data = {}
        self.servo_curves = {}
        self.motor_curves = {}

        # connect="finite" throughout, so a NaN draws as a gap. The estimate does
        # not exist until the FC's first telemetry, and a gap is the only
        # honest way to show that - plotting it as 0 m would look like a vehicle
        # sitting on the ground.
        self.nav_curves = {
            'alt': self.altitude_widget.plot(
                pen=pg.mkPen(color='c', width=2), connect="finite",
                name='Estimated Altitude'
            )
        }
        self.truth_curves = {
            'alt': self.altitude_widget.plot(
                pen=pg.mkPen(color='w', width=2, style=QtCore.Qt.DashLine), connect="finite",
                name='JSBSim Altitude'
            )
        }
        for axis, color in (('roll', 'r'), ('pitch', 'g'), ('yaw', 'b')):
            self.nav_curves[axis] = self.attitude_widget.plot(
                pen=pg.mkPen(color=color, width=2), connect="finite",
                name=f'Estimated {axis.capitalize()}'
            )
            self.truth_curves[axis] = self.attitude_widget.plot(
                pen=pg.mkPen(color=color, width=2, style=QtCore.Qt.DashLine), connect="finite",
                name=f'JSBSim {axis.capitalize()}'
            )

        # Redrawn on a timer rather than per datagram: the feed runs at 50 Hz and
        # this tab holds a dozen curves, so repainting on arrival spends the
        # whole UI thread on plots. Runs only while the link is up.
        self.redraw_timer = QtCore.QTimer(self)
        self.redraw_timer.timeout.connect(self.update_plots)

    @QtCore.pyqtSlot(bool)
    def on_listen_toggled(self, checked):
        port = self.port_spinbox.value()
        if checked:
            if not self.parent_viewer.start_sim_link(port):
                # Re-enters this slot with checked=False, which resets the
                # labels - so the failure is reported after that, not before.
                self.listen_btn.setChecked(False)
                self.link_status.setText(f"Could not bind UDP port {port}")
                return
            self.listen_btn.setText("Stop")
            self.link_status.setText(f"Listening on {port}")
            self.port_spinbox.setEnabled(False)
            self.redraw_timer.start(SIM_REDRAW_MS)
        else:
            self.parent_viewer.stop_sim_link()
            self.redraw_timer.stop()
            # Dropping the link loses the bridge's address, so the sticks have
            # nowhere to go anyway.
            self.rc_controls.enable_checkbox.setChecked(False)
            self.listen_btn.setText("Listen")
            self.link_status.setText("Not listening")
            self.port_spinbox.setEnabled(True)

    def add_sample(self, state):
        """Add one datagram of sim state"""
        self.time_data.append(state.get("t", 0.0))

        nav = state.get("nav") or {}
        truth = state.get("truth") or {}
        for key in SIM_PLOT_KEYS:
            self.nav_data[key].append(nav.get(key, float("nan")))
            self.truth_data[key].append(truth.get(key, float("nan")))

        self.add_actuator_data(self.servo_data, self.servo_curves,
                               self.servo_widget, state.get("servo", []), "Servo")
        self.add_actuator_data(self.motor_data, self.motor_curves,
                               self.motor_widget, state.get("motor", []), "Motor")

    def add_actuator_data(self, data, curves, widget, values, label):
        for i, value in enumerate(values):
            if i not in data:
                # Backfilled to the length time_data already has: the FC's first
                # command frames arrive after the feed has started, and setData
                # needs x and y the same length.
                data[i] = deque([float("nan")] * (len(self.time_data) - 1),
                                maxlen=self.max_points)
                curves[i] = widget.plot(
                    pen=pg.mkPen(color=ACTUATOR_COLORS[i % len(ACTUATOR_COLORS)], width=2),
                    connect="finite", name=f'{label} {i}'
                )
            data[i].append(value)

        # An actuator missing from this datagram still needs a point, for the
        # same length reason.
        for i, series in data.items():
            if i >= len(values):
                series.append(float("nan"))

    def update_plots(self):
        """Update the plot curves with current data"""
        time_array = np.array(self.time_data)

        show_estimate = self.estimate_checkbox.isChecked()
        show_truth = self.truth_checkbox.isChecked()

        for key in SIM_PLOT_KEYS:
            set_curve_data(self.nav_curves[key], time_array,
                           self.nav_data[key], show_estimate)
            set_curve_data(self.truth_curves[key], time_array,
                           self.truth_data[key], show_truth)

        for i, curve in self.servo_curves.items():
            curve.setData(time_array, np.array(self.servo_data[i]))

        for i, curve in self.motor_curves.items():
            curve.setData(time_array, np.array(self.motor_data[i]))

    def toggle_estimate(self, state):
        self.update_plots()

    def toggle_truth(self, state):
        self.update_plots()

    def clear_data(self):
        self.time_data.clear()

        for series in self.nav_data.values():
            series.clear()

        for series in self.truth_data.values():
            series.clear()

        for series in self.servo_data.values():
            series.clear()

        for series in self.motor_data.values():
            series.clear()

        self.update_plots()


def main():
    # Popping the viewer out reparents its GLViewWidget into a new top-level
    # window, which destroys and recreates the QOpenGLWidget's context. Without
    # sharing, the mesh's VBOs and shaders die with the old context and
    # pyqtgraph does not re-upload them - the model comes back invisible. Must
    # be set before the QApplication exists.
    QApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts, True)
    app = QApplication(sys.argv)
    viewer = FlightViewer()
    viewer.show()
    app.aboutToQuit.connect(viewer.close)
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
