import sys
import json
import csv
from datetime import datetime
from PyQt6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QPushButton, QComboBox, QLabel, 
                             QTextEdit, QGroupBox, QFileDialog, QMessageBox)
from PyQt6.QtCore import QThread, pyqtSignal, QTimer, Qt
from PyQt6.QtGui import QFont
import serial
import serial.tools.list_ports
import numpy as np
from OpenGL.GL import *
from OpenGL.GLU import *
from PyQt6.QtOpenGLWidgets import QOpenGLWidget

# ====== KONFIGURASI ======
BAUD_RATES = [9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600]
DEFAULT_BAUD = 115200

# ====== THREAD PEMBACA SERIAL ======
class SerialReader(QThread):
    data_received = pyqtSignal(dict)
    status_update = pyqtSignal(str)
    error_occurred = pyqtSignal(str)
    
    def __init__(self):
        super().__init__()
        self.serial_port = None
        self.running = False
        
    def connect_serial(self, port, baud):
        try:
            if self.serial_port and self.serial_port.is_open:
                self.serial_port.close()
            
            self.serial_port = serial.Serial(port, baud, timeout=1)
            self.running = True
            self.status_update.emit(f"Connected to {port} at {baud} baud")
            return True
        except Exception as e:
            self.error_occurred.emit(f"Connection error: {str(e)}")
            return False
    
    def disconnect_serial(self):
        self.running = False
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
        self.status_update.emit("Disconnected")
    
    def send_command(self, cmd):
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.write(f"{cmd}\n".encode())
    
    def run(self):
        while self.running:
            try:
                if self.serial_port and self.serial_port.is_open:
                    if self.serial_port.in_waiting:
                        line = self.serial_port.readline().decode('utf-8').strip()
                        if line:
                            try:
                                data = json.loads(line)
                                self.data_received.emit(data)
                            except json.JSONDecodeError:
                                pass  # Abaikan baris yang bukan JSON
            except Exception as e:
                self.error_occurred.emit(f"Read error: {str(e)}")
                self.running = False

# ====== WIDGET OPENGL UNTUK VISUALISASI 3D ======
class IMUVisualizerWidget(QOpenGLWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.yaw = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.show_cube = True  # True = Cube, False = Sphere
        
    def initializeGL(self):
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_LIGHTING)
        glEnable(GL_LIGHT0)
        glEnable(GL_COLOR_MATERIAL)
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE)
        
        glLightfv(GL_LIGHT0, GL_POSITION, [1.0, 1.0, 1.0, 0.0])
        glLightfv(GL_LIGHT0, GL_AMBIENT, [0.3, 0.3, 0.3, 1.0])
        glLightfv(GL_LIGHT0, GL_DIFFUSE, [0.8, 0.8, 0.8, 1.0])
        
        glClearColor(0.1, 0.1, 0.15, 1.0)
        
    def resizeGL(self, w, h):
        glViewport(0, 0, w, h)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(45, w / h if h != 0 else 1, 0.1, 50.0)
        glMatrixMode(GL_MODELVIEW)
        
    def paintGL(self):
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glLoadIdentity()
        
        # Posisi kamera
        glTranslatef(0.0, 0.0, -5.0)
        
        # Aplikasikan rotasi (urutan: Yaw -> Pitch -> Roll)
        glRotatef(self.yaw, 0, 0, 1)      # Z-axis (Yaw)
        glRotatef(self.pitch, 1, 0, 0)    # X-axis (Pitch)
        glRotatef(self.roll, 0, 1, 0)     # Y-axis (Roll)
        
        # Gambar objek
        if self.show_cube:
            self.draw_cube()
        else:
            self.draw_sphere()
        
        # Gambar axis reference
        self.draw_axes()
        
    def draw_cube(self):
        glBegin(GL_QUADS)
        
        # Front (Merah)
        glColor3f(1.0, 0.3, 0.3)
        glVertex3f(-1, -1, 1)
        glVertex3f(1, -1, 1)
        glVertex3f(1, 1, 1)
        glVertex3f(-1, 1, 1)
        
        # Back (Biru)
        glColor3f(0.3, 0.3, 1.0)
        glVertex3f(-1, -1, -1)
        glVertex3f(-1, 1, -1)
        glVertex3f(1, 1, -1)
        glVertex3f(1, -1, -1)
        
        # Top (Hijau)
        glColor3f(0.3, 1.0, 0.3)
        glVertex3f(-1, 1, -1)
        glVertex3f(-1, 1, 1)
        glVertex3f(1, 1, 1)
        glVertex3f(1, 1, -1)
        
        # Bottom (Kuning)
        glColor3f(1.0, 1.0, 0.3)
        glVertex3f(-1, -1, -1)
        glVertex3f(1, -1, -1)
        glVertex3f(1, -1, 1)
        glVertex3f(-1, -1, 1)
        
        # Right (Magenta)
        glColor3f(1.0, 0.3, 1.0)
        glVertex3f(1, -1, -1)
        glVertex3f(1, 1, -1)
        glVertex3f(1, 1, 1)
        glVertex3f(1, -1, 1)
        
        # Left (Cyan)
        glColor3f(0.3, 1.0, 1.0)
        glVertex3f(-1, -1, -1)
        glVertex3f(-1, -1, 1)
        glVertex3f(-1, 1, 1)
        glVertex3f(-1, 1, -1)
        
        glEnd()
    
    def draw_sphere(self):
        glColor3f(0.3, 0.7, 1.0)
        quad = gluNewQuadric()
        gluSphere(quad, 1.2, 32, 32)
        gluDeleteQuadric(quad)
    
    def draw_axes(self):
        glDisable(GL_LIGHTING)
        glBegin(GL_LINES)
        
        # X-axis (Merah)
        glColor3f(1, 0, 0)
        glVertex3f(0, 0, 0)
        glVertex3f(2, 0, 0)
        
        # Y-axis (Hijau)
        glColor3f(0, 1, 0)
        glVertex3f(0, 0, 0)
        glVertex3f(0, 2, 0)
        
        # Z-axis (Biru)
        glColor3f(0, 0, 1)
        glVertex3f(0, 0, 0)
        glVertex3f(0, 0, 2)
        
        glEnd()
        glEnable(GL_LIGHTING)
    
    def update_orientation(self, yaw, pitch, roll):
        self.yaw = yaw
        self.pitch = pitch
        self.roll = roll
        self.update()
    
    def toggle_shape(self):
        self.show_cube = not self.show_cube
        self.update()

# ====== MAIN WINDOW ======
class IMUVisualizerApp(QMainWindow):
    def __init__(self):
        super().__init__()
        self.serial_reader = SerialReader()
        self.recording = False
        self.csv_file = None
        self.csv_writer = None
        self.data_count = 0
        
        self.init_ui()
        self.setup_connections()
        
    def init_ui(self):
        self.setWindowTitle("IMU Visualizer - ESP32 MPU6050")
        self.setGeometry(100, 100, 1200, 800)
        
        # Central widget
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)
        
        # Left panel - Controls
        left_panel = QVBoxLayout()
        
        # Connection group
        conn_group = QGroupBox("Serial Connection")
        conn_layout = QVBoxLayout()
        
        port_layout = QHBoxLayout()
        port_layout.addWidget(QLabel("Port:"))
        self.port_combo = QComboBox()
        port_layout.addWidget(self.port_combo)
        self.refresh_btn = QPushButton("↻")
        self.refresh_btn.setFixedWidth(40)
        self.refresh_btn.clicked.connect(self.refresh_ports)
        port_layout.addWidget(self.refresh_btn)
        conn_layout.addLayout(port_layout)
        
        baud_layout = QHBoxLayout()
        baud_layout.addWidget(QLabel("Baud:"))
        self.baud_combo = QComboBox()
        self.baud_combo.addItems([str(b) for b in BAUD_RATES])
        self.baud_combo.setCurrentText(str(DEFAULT_BAUD))
        baud_layout.addWidget(self.baud_combo)
        conn_layout.addLayout(baud_layout)
        
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self.toggle_connection)
        conn_layout.addWidget(self.connect_btn)
        
        conn_group.setLayout(conn_layout)
        left_panel.addWidget(conn_group)
        
        # Calibration group
        cal_group = QGroupBox("Calibration")
        cal_layout = QVBoxLayout()
        
        self.calibrate_btn = QPushButton("Calibrate IMU")
        self.calibrate_btn.clicked.connect(self.calibrate_imu)
        self.calibrate_btn.setEnabled(False)
        cal_layout.addWidget(self.calibrate_btn)
        
        self.cal_status = QLabel("Not calibrated")
        self.cal_status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        cal_layout.addWidget(self.cal_status)
        
        cal_group.setLayout(cal_layout)
        left_panel.addWidget(cal_group)
        
        # Data display group
        data_group = QGroupBox("Orientation Data")
        data_layout = QVBoxLayout()
        
        self.yaw_label = QLabel("Yaw: 0.00°")
        self.pitch_label = QLabel("Pitch: 0.00°")
        self.roll_label = QLabel("Roll: 0.00°")
        self.temp_label = QLabel("Temp: --°C")
        
        font = QFont("Monospace", 10)
        self.yaw_label.setFont(font)
        self.pitch_label.setFont(font)
        self.roll_label.setFont(font)
        self.temp_label.setFont(font)
        
        data_layout.addWidget(self.yaw_label)
        data_layout.addWidget(self.pitch_label)
        data_layout.addWidget(self.roll_label)
        data_layout.addWidget(self.temp_label)
        
        data_group.setLayout(data_layout)
        left_panel.addWidget(data_group)
        
        # Recording group
        rec_group = QGroupBox("Data Recording")
        rec_layout = QVBoxLayout()
        
        self.record_btn = QPushButton("Start Recording")
        self.record_btn.clicked.connect(self.toggle_recording)
        self.record_btn.setEnabled(False)
        rec_layout.addWidget(self.record_btn)
        
        self.record_status = QLabel("Not recording")
        self.record_status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        rec_layout.addWidget(self.record_status)
        
        self.data_count_label = QLabel("Samples: 0")
        self.data_count_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        rec_layout.addWidget(self.data_count_label)
        
        rec_group.setLayout(rec_layout)
        left_panel.addWidget(rec_group)
        
        # Visualization control
        vis_group = QGroupBox("Visualization")
        vis_layout = QVBoxLayout()
        
        self.toggle_shape_btn = QPushButton("Toggle Cube/Sphere")
        self.toggle_shape_btn.clicked.connect(self.toggle_visualization_shape)
        vis_layout.addWidget(self.toggle_shape_btn)
        
        vis_group.setLayout(vis_layout)
        left_panel.addWidget(vis_group)
        
        # Status log
        log_group = QGroupBox("Status Log")
        log_layout = QVBoxLayout()
        
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setMaximumHeight(150)
        log_layout.addWidget(self.log_text)
        
        log_group.setLayout(log_layout)
        left_panel.addWidget(log_group)
        
        left_panel.addStretch()
        
        # Right panel - 3D Visualization
        right_panel = QVBoxLayout()
        
        vis_label = QLabel("3D Orientation Visualization")
        vis_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        vis_label.setFont(QFont("Arial", 14, QFont.Weight.Bold))
        right_panel.addWidget(vis_label)
        
        self.gl_widget = IMUVisualizerWidget()
        right_panel.addWidget(self.gl_widget)
        
        # Add panels to main layout
        main_layout.addLayout(left_panel, 1)
        main_layout.addLayout(right_panel, 2)
        
        # NOW populate the ports after all widgets are created
        self.refresh_ports()
        
        self.log_message("Application started. Select port and connect.")
    
    def setup_connections(self):
        self.serial_reader.data_received.connect(self.handle_data)
        self.serial_reader.status_update.connect(self.log_message)
        self.serial_reader.error_occurred.connect(self.handle_error)
    
    def refresh_ports(self):
        self.port_combo.clear()
        ports = serial.tools.list_ports.comports()
        for port in ports:
            self.port_combo.addItem(f"{port.device} - {port.description}")
        
        if self.port_combo.count() == 0:
            self.port_combo.addItem("No ports found")
            self.connect_btn.setEnabled(False)
        else:
            self.connect_btn.setEnabled(True)
    
    def toggle_connection(self):
        if not self.serial_reader.running:
            port_text = self.port_combo.currentText()
            if "No ports found" in port_text:
                return
            
            port = port_text.split(" - ")[0]
            baud = int(self.baud_combo.currentText())
            
            if self.serial_reader.connect_serial(port, baud):
                self.serial_reader.start()
                self.connect_btn.setText("Disconnect")
                self.port_combo.setEnabled(False)
                self.baud_combo.setEnabled(False)
                self.calibrate_btn.setEnabled(True)
                self.record_btn.setEnabled(True)
                self.log_message(f"Connected to {port} at {baud} baud")
        else:
            self.serial_reader.disconnect_serial()
            self.serial_reader.wait()
            self.connect_btn.setText("Connect")
            self.port_combo.setEnabled(True)
            self.baud_combo.setEnabled(True)
            self.calibrate_btn.setEnabled(False)
            self.record_btn.setEnabled(False)
            self.log_message("Disconnected")
    
    def calibrate_imu(self):
        self.log_message("Starting calibration... Keep IMU steady!")
        self.cal_status.setText("Calibrating...")
        self.calibrate_btn.setEnabled(False)
        self.serial_reader.send_command("CAL")
        
        # Re-enable setelah 5 detik (estimasi waktu kalibrasi)
        QTimer.singleShot(5000, lambda: self.calibrate_btn.setEnabled(True))
    
    def toggle_recording(self):
        if not self.recording:
            # Mulai recording
            filename, _ = QFileDialog.getSaveFileName(
                self,
                "Save CSV File",
                f"imu_data_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv",
                "CSV Files (*.csv)"
            )
            
            if filename:
                try:
                    self.csv_file = open(filename, 'w', newline='')
                    self.csv_writer = csv.writer(self.csv_file)
                    self.csv_writer.writerow([
                        'timestamp', 'yaw', 'pitch', 'roll', 
                        'q0', 'q1', 'q2', 'q3', 'temperature'
                    ])
                    self.recording = True
                    self.data_count = 0
                    self.record_btn.setText("Stop Recording")
                    self.record_status.setText(f"Recording to: {filename}")
                    self.log_message(f"Started recording to {filename}")
                except Exception as e:
                    QMessageBox.critical(self, "Error", f"Failed to create CSV file: {str(e)}")
        else:
            # Stop recording
            if self.csv_file:
                self.csv_file.close()
                self.csv_file = None
                self.csv_writer = None
            
            self.recording = False
            self.record_btn.setText("Start Recording")
            self.record_status.setText(f"Recorded {self.data_count} samples")
            self.log_message(f"Recording stopped. Total samples: {self.data_count}")
    
    def toggle_visualization_shape(self):
        self.gl_widget.toggle_shape()
        shape = "Cube" if self.gl_widget.show_cube else "Sphere"
        self.log_message(f"Visualization shape changed to: {shape}")
    
    def handle_data(self, data):
        # Update visualization jika ada data orientasi
        if 'yaw' in data and 'pitch' in data and 'roll' in data:
            yaw = data['yaw']
            pitch = data['pitch']
            roll = data['roll']
            
            self.yaw_label.setText(f"Yaw:   {yaw:7.2f}°")
            self.pitch_label.setText(f"Pitch: {pitch:7.2f}°")
            self.roll_label.setText(f"Roll:  {roll:7.2f}°")
            
            if 'temp' in data:
                self.temp_label.setText(f"Temp:  {data['temp']:5.1f}°C")
            
            self.gl_widget.update_orientation(yaw, pitch, roll)
            
            # Record data jika recording aktif
            if self.recording and self.csv_writer:
                timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
                q = data.get('q', [0, 0, 0, 0])
                temp = data.get('temp', 0)
                
                self.csv_writer.writerow([
                    timestamp, yaw, pitch, roll,
                    q[0], q[1], q[2], q[3], temp
                ])
                
                self.data_count += 1
                self.data_count_label.setText(f"Samples: {self.data_count}")
        
        # Handle status messages
        elif 'status' in data:
            status = data['status']
            
            if status == 'calibrated':
                self.cal_status.setText("✓ Calibrated")
                self.log_message("Calibration completed!")
                if 'gyro' in data and 'accel' in data:
                    gyro = data['gyro']
                    accel = data['accel']
                    self.log_message(f"Gyro offsets: [{gyro[0]:.4f}, {gyro[1]:.4f}, {gyro[2]:.4f}]")
                    self.log_message(f"Accel offsets: [{accel[0]:.4f}, {accel[1]:.4f}, {accel[2]:.4f}]")
            
            elif status == 'calibrating':
                progress = data.get('progress', 0)
                self.cal_status.setText(f"Calibrating... {progress}%")
            
            elif 'message' in data:
                self.log_message(f"Status: {data['message']}")
    
    def handle_error(self, error_msg):
        self.log_message(f"ERROR: {error_msg}")
        QMessageBox.warning(self, "Error", error_msg)
    
    def log_message(self, message):
        timestamp = datetime.now().strftime('%H:%M:%S')
        self.log_text.append(f"[{timestamp}] {message}")
    
    def closeEvent(self, event):
        if self.recording:
            reply = QMessageBox.question(
                self, 'Recording Active',
                'Recording is still active. Stop recording and exit?',
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No
            )
            
            if reply == QMessageBox.StandardButton.Yes:
                self.toggle_recording()
            else:
                event.ignore()
                return
        
        if self.serial_reader.running:
            self.serial_reader.disconnect_serial()
            self.serial_reader.wait()
        
        event.accept()

# ====== MAIN ======
def main():
    app = QApplication(sys.argv)
    app.setStyle('Fusion')  # Modern look
    
    window = IMUVisualizerApp()
    window.show()
    
    sys.exit(app.exec())

if __name__ == '__main__':
    main()