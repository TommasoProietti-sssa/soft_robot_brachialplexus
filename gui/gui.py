from PyQt5 import uic
from PyQt5.QtWidgets import *
from PyQt5.QtCore import *
from PyQt5.QtGui import *
from serial.tools.list_ports import comports
import serial
import sys
import time
import datetime
import queue
import os
import re
import threading
from threading import Thread
from pglive.sources.data_connector import DataConnector
from pglive.sources.live_plot import LiveLinePlot
from pglive.sources.live_axis_range import LiveAxisRange
import struct
import enum
import glob
import csv
import numpy as np
from tabulate import tabulate # to print GC calibration parameters
import matplotlib.pyplot as plt
import openpyxl
import shutil	# to duplicate excel files
import subprocess	# to open the xlsx at gui launch
import platform
import pylsl	# lsl for matlab interface
# import winsound # (windows) to make a beep when triggering otb
# from scipy.signal import savgol_filter, find_peaks
import socket
import math # levalo una volta testato che la comunicazione con l'avatar va bene
# per l'avatar su web browser
from flask import Flask, render_template 
from flask_socketio import SocketIO, emit

# DEBUG STUFF
PRINT_ALL_DATA = False # print all data to console (gui will lag!!!)
TRIGGER_OTB_SAVE = True # sends lsl trigger to the other python app, when hitting the save button on this gui. if not needed, write false here

# BINARY SERIAL COMMUNICATION
DATA_NUMBER = 59  # number of elements in string passed by arduino (Print2Serial_binary + 1)
# VAR_NAMES consists of 58 +1 variables: last one is the state of the avatar
VAR_NAMES = "time,delta,torso_fe,torso_torsion,sEL,elbow_flexion,pronosupi,praw1,praw2,pmeas2,pmeas1,pref,perr_th,PUMP1,PUMP2,VALVE1_IN,ft_current_cycle,ft_needed_cycles,system_state[0],control_mode,angle_thcontrol,pref_thcontrol,ft_pref,ft_duration,VALVE1_EX,VALVE2_IN,VALVE2_EX,system_state[1],gc_calibrating,pmeas_reservoir,PS_switch,trigger_otb,imu1_quat_w, imu1_quat_x, imu1_quat_y, imu1_quat_z, imu2_quat_w, imu2_quat_x, imu2_quat_y, imu2_quat_z, imu3_quat_w, imu3_quat_x, imu3_quat_y, imu3_quat_z, imu1_calibration_sys, imu1_calibration_gyr, imu1_calibration_acc, imu1_calibration_mag, imu2_calibration_sys, imu2_calibration_gyr, imu2_calibration_acc, imu2_calibration_mag, imu3_calibration_sys, imu3_calibration_gyr, imu3_calibration_acc, imu3_calibration_mag, s_AZ, s_IR, battery_percentage, avatar_state" # variable names for csv file
DATA_PACKET_FORMAT_STRING = '<LLfffffffffffiiiiiiifffiiiii?f??ffffffffffffiiiiiiiiiiiifff' # serial communication format: '<' little endian, 'L' unsigned long, 'f' float, 'i' int, '?' bool
DATA_PACKET_SIZE = 227 # size of the packet in bytes (calculated from Print2Serial_binary)

# DO NOT CHANGE
VISIBLE_PLOT_POINTS = 200 # number of points in the plot
UPDATE_PLOT_FREQUENCY = 20 # plot update frequency (Hz). Higher values make the gui laggy!
GUI_PLOT_FREQUENCY = 20 # update plot and gui 1 time every GUI_PLOT_FREQUENCY times (to reduce lag) --> 200Hz/10 = 20Hz
SERIAL_BAUDRATE = 460800 # baudrate for serial communication (if changed here, change also in main.ino)
SERIAL_HEADER = b'\x21' # '!'
SERIAL_FOOTER = b'\x40' # '@'
class ParsingState(enum.IntEnum): # state machine for parsing packets
	HEADER = 0
	FOOTER = 2
	DATA = 1

# GC calibration states
class CalibrationState(enum.IntEnum): # state machine for calibration progress
	IDLE = 0
	STARTED = 1
	FINISHED = 2
	FAILED = 3

# ----- avatar -----
# Server configuration
# Initialize Flask app and SocketIO
webApp = Flask(__name__)
webApp.config['SECRET_KEY'] = 'secret!'
socketio = SocketIO(webApp)
# Global joint data dictionary
joint_data_for_webApp = {
	'torso_fe': 0,
	'torso_torsion': 0,
    'shoulder_rotation': 0,
    'shoulder_elevation': 0,
    'shoulder_azimuth': 0,
    'elbow_flexion': -15,
    'forearm_pron_sup': 0
}
class AvatarTaskState(enum.IntEnum): # state machine for progression of avatar movement during tasks
	IDLE = 0
	FORWARD = 1
	PAUSE = 2
	BACKWARD = 3
	

class main_window(QMainWindow):

	def __init__(self, *args, **kwargs):
		super(main_window, self).__init__(*args, **kwargs)
		self.ui = uic.loadUi('gui.ui', self) # load user interface
		# changing the background color to white 
		self.setStyleSheet("background-color: white;") 

		# Get the desktop geometry
		desktop_geometry = QApplication.desktop().screenGeometry()

		# Calculate the new size and position for the window
		new_width = desktop_geometry.width() // 2
		new_height = desktop_geometry.height()
		new_x = desktop_geometry.width() // 2
		new_y = 0

		# Set the new size and position
		self.setGeometry(new_x, new_y, new_width, new_height)

		# initialize connect to menubar (the function that fills it with available comports is at end of init method)
		self.menu_Connect = self.menuBar.addMenu("Connect to...")

		# menu bar items
		# 'Automatic controls' option 
		menu_Tasks = self.menuBar.addMenu("Tasks")
		menu_Sinergies = menu_Tasks.addMenu("Sinergies")
		self.action_sinergyOUT = QAction("Sinergy OUT", self)	# SinergyOUT (shoulder+extension)
		# self.action_sinergyOUT.triggered.connect(lambda: self.serial_data_out_queue.put("2006"))
		self.action_sinergyOUT.triggered.connect(self.start_stop_sinergyOUT_mode)
		menu_Sinergies.addAction(self.action_sinergyOUT)
		# self.action_sinergyOUT.setEnabled(True)	# enable the action button, so user can press it (it is disabled while saving data - check, non è vero: sia per questo che per gli altri)
		self.action_sinergyIN = QAction("Sinergy IN", self)	# bringing close (shoulder+flexion)
		# self.action_sinergyIN.triggered.connect(lambda: self.serial_data_out_queue.put("2007"))
		self.action_sinergyIN.triggered.connect(self.start_stop_sinergyIN_mode)
		menu_Sinergies.addAction(self.action_sinergyIN)
		# self.action_sinergyIN.setEnabled(True)	# enable the action button, so user can press it (it is disabled while saving data)
		self.menu_endurance_task = menu_Tasks.addMenu("Endurance Test / ROM")	# Endurance test (shoulder is controlled in angle and elbow in pressure on its setpoint)

		self.action_endurance_shoulder_extension = QAction("Shoulder + Extension", self)	# shoulder+extension
		self.action_endurance_shoulder_extension.triggered.connect(self.start_stop_endurance_ext_mode)
		self.menu_endurance_task.addAction(self.action_endurance_shoulder_extension)

		self.action_endurance_shoulder_flexion = QAction("Shoulder + Flexion", self)	# shoulder+flexion
		self.action_endurance_shoulder_flexion.triggered.connect(self.start_stop_endurance_flex_mode)
		self.menu_endurance_task.addAction(self.action_endurance_shoulder_flexion)
				
		menu_SingleJoint = menu_Tasks.addMenu("Single-joint")
		self.action_target_hitting = QAction("Target-hitting task", self)	# target hitting task
		self.action_target_hitting.triggered.connect(self.start_stop_target_hitting_task)
		menu_SingleJoint.addAction(self.action_target_hitting)
		self.action_target_hitting.setEnabled(True)	# enable the action button, so user can press it (it is disabled while saving data)
		

		# calibrate sensors (IMU, flex sensors) # da levare tutto, spazi liberi! ••••••••••• leva anche i casi corrispondendi dal feather (5100, 5700)
		menu_Sensors = self.menuBar.addMenu("Sensors")
		self.action_calibrate_arm_angle_offsets = QAction("Calibrate sAZ, fPS, torso angles", self)
		self.action_calibrate_arm_angle_offsets.triggered.connect(lambda: self.serial_data_out_queue.put("0100")) # faccio che manda un unico codice quindi richiede la posa iniziale per tutti, ma si può separare benissimo (usa codici 0100, 0101, 0102)
		menu_Sensors.addAction(self.action_calibrate_arm_angle_offsets)
		self.action_calibrate_sIR_offsets = QAction("Calibrate sIR angle", self)
		self.action_calibrate_sIR_offsets.triggered.connect(lambda: self.serial_data_out_queue.put("0101"))
		menu_Sensors.addAction(self.action_calibrate_sIR_offsets)

		# 'read parameters' option (reads .xlsx file storing parameters whenever the user presses it)
		menu_Settings = self.menuBar.addMenu("Settings")
		self.action_read_xlsx = QAction("Read parameters from xlsx file", self)
		self.action_read_xlsx.triggered.connect(self.read_csv_params_file)
		menu_Settings.addAction(self.action_read_xlsx)
		self.action_read_xlsx.setEnabled(True)	# enable the action button, so user can press it (it is disabled while saving data)


		# threading variables
		self.serial_data_out_queue = queue.Queue(maxsize=12) # queue for data to serial (e.g. commands)	era 2, ho messo 12 per i parametri di GC calibration (6+6), altrimenti freezava
		self.serial_data_in_queue_to_writer = queue.Queue(maxsize=5) # queue for data to write on file
		self.serial_data_in_queue_to_plot = queue.Queue(maxsize=1) # queue for data from serial (e.g. read data from sensors)
		self.serial_data_in_queue_to_gui = queue.Queue(maxsize=1) # queue for data from serial to update gui
		self.serial_data_in_queue_to_lsl = queue.Queue(maxsize=1) # queue for data from serial to lsl self.outlet
		self.timer_state_queue_to_writer = queue.Queue(maxsize=1) # queue for data about avatar moving forward / backward or pausing
		self.serial_data_in_queue_to_avatar = queue.Queue(maxsize=1) # queue for data from serial to unity avatar
		# self.serial_data_in_queue_to_gui_spinbox = queue.Queue(maxsize=2) # queue for data from serial to update gui spinbox
		self.flag_save_data = threading.Event() # start/stop saving data
		self.performing_PS_ROM = threading.Event() # start/stop saving data
		self.thread_killer = threading.Event() # event to kill all threads except for lsl (target-hitting task)
		self.flag_GC_calibration = threading.Event() # it is toggled when calibrating the GC controller, upon 'calibrate' button press
		self.GC_controller_on = threading.Event() # it is set when GC controller is on, cleared otherwise
		self.target_hitting_task_running = threading.Event() # it is set when menubar is pressed
		self.lsl_thread_killer = threading.Event() # event to kill target-hitting task
		self.timer_running = threading.Event() # accounts for the timer running during experiments (temporized movement repetitions)
		self.avatar_running = threading.Event() # accounts for the avatar running during experiments
		self.timer_for_tasks = threading.Event() # initialized false, set true when user presses start movement and then starts counting for the temporization of the tasks
		self.single_targetHitting_task = threading.Event() # "single" or "both" direction for the TH task
		

		# buttons
		self.save_data_button.clicked.connect(self.save_data)
		self.inflate1_button.clicked.connect(lambda: self.serial_data_out_queue.put("1001"))
		self.vent1_button.clicked.connect(lambda: self.serial_data_out_queue.put("1002"))
		self.seal1_button.clicked.connect(lambda: self.serial_data_out_queue.put("1003"))
		self.inflate2_button.clicked.connect(lambda: self.serial_data_out_queue.put("1004"))
		self.vent2_button.clicked.connect(lambda: self.serial_data_out_queue.put("1005"))
		self.seal2_button.clicked.connect(lambda: self.serial_data_out_queue.put("1006"))
		self.automatic_pressure_control_button.clicked.connect(lambda: self.serial_data_out_queue.put("2001"))
		self.fatiguetest_button.clicked.connect(lambda: self.serial_data_out_queue.put("2002"))
		self.threshold_control_button.clicked.connect(lambda: self.serial_data_out_queue.put("2003"))
		self.gravitycompensation_button.clicked.connect(self.start_stop_GC_controller)
		self.calibrate_gc_button.clicked.connect(lambda: self.begin_GC_calibration("2005"))
		self.finish_movement.clicked.connect(self.start_stop_sinergy_movement) # sends 2016; button to press when motion is complete during sinergy in/out tasks
		self.trigger_otb.clicked.connect(self.trigger_otb_fcn)
		self.perform_rom_ps.clicked.connect(self.compute_PS_ROM)
		self.set_PS_ROM.clicked.connect(lambda: self.write_next_to_cell(1))
		# timed sliding cursor control (easier version for timed experiments, without avatar)
		self.start_stop_timer_button.clicked.connect(self.start_stop_timer)
		self.start_stop_timer_button.setStyleSheet("background-color : green")
		# avatar control (so far, only for biofeedback, will later on implement also "tutoring" to guide participant)
		self.start_stop_avatar_button.clicked.connect(self.onStartServerButtonPressed)
		self.start_stop_avatar_button.setStyleSheet("background-color : green")

		# Connect the signal to a Qtimer that updates the GUI
		self.gui_update_timer = QTimer(self)
		self.gui_update_timer.timeout.connect(self.update_gui_timer)
		self.gui_update_timer.start(100)

		# checkboxes for avatar motions
		self.avatar_checkboxes = []
		self.avatar_checkboxes.append(self.checkbox_ROM_ext)
		self.avatar_checkboxes.append(self.checkbox_ROM_flex)
		self.avatar_checkboxes.append(self.checkbox_end_ext)
		self.avatar_checkboxes.append(self.checkbox_end_flex)
		self.avatar_task_statuses = [0 for _ in range(len(self.avatar_checkboxes))]
		for checkbox in self.avatar_checkboxes:
			checkbox.stateChanged.connect(self.on_checkbox_state_changed)

		# checkbox for endurance / transparency tests (sEL), esperimenti per shoulder v2 (dani) - cambia il range del plot e il colore della linea sAZ che fa da target
		self.endurance_task_checkbox.stateChanged.connect(self.toggle_endurance_task_checkbox)

		# label for task timer (idle, green, red)
		self.pixmap_idle = QPixmap("/Users/roberto/Documents/GitHub/shoulder/misc/lights-idle.png")
		self.pixmap_green = QPixmap("/Users/roberto/Documents/GitHub/shoulder/misc/lights-green.png")
		self.pixmap_red = QPixmap("/Users/roberto/Documents/GitHub/shoulder/misc/lights-red.png")
		self.led_label.setPixmap(self.pixmap_idle)
		# slider as visual feedback for task repetition temporization
		self.slider_timer.setMinimum(0)
		self.slider_timer.setMaximum(100)

		# sliders with preset GC calibration parameters
		preset_coeffs_file = data_directory+'preset_coeffs.csv'
		preset_coeffs_file_obj = csv.reader(open(preset_coeffs_file), delimiter=",")
		self.preset_coeffs = []
		for row in preset_coeffs_file_obj:
			self.preset_coeffs.append(row)
		self.gc_slider.setMinimum(0)
		self.gc_slider.setMaximum(len(self.preset_coeffs)) # to account for idle position. # riattivato il 20240406, controlla che funzioni 
		self.gc_slider.setValue(0)
		
		# slider defining left or right arm (used for kinematics angles sign, avatar arm animation - which is actually reversed)
		self.arm_side_left_or_right_slider.valueChanged.connect(self.send_arm_side_to_feather)
		
		
		# tab
		self.tabWidget.currentChanged.connect(self.changeTab)	

		# PRESSURE 
		self.ui.PRESS_plot.setBackground('w')
		self.ui.PRESS_plot.setLabel('left', 'Pressure (psi)')
		self.ui.PRESS_plot.showGrid(x=False, y=True)
		self.ui.PRESS_plot.y_range_controller = LiveAxisRange(fixed_range=[0, 12])
		self.ui.PRESS_plot.addLegend()
		self.press1_live = LiveLinePlot(pen = {"color": "red", "width": 2.5}, name="Pressure1")
		self.press2_live = LiveLinePlot(pen = {"color": "blue", "width": 2.5}, name="Pressure2")
		self.pref_live = LiveLinePlot(pen = {"color": "gray", "width": 2.5}, name="Ref Pressure")
		self.ui.PRESS_plot.addItem(self.press1_live)
		self.ui.PRESS_plot.addItem(self.press2_live)
		self.ui.PRESS_plot.addItem(self.pref_live)
		self.conn_press1 = DataConnector(self.press1_live, max_points=VISIBLE_PLOT_POINTS, plot_rate=UPDATE_PLOT_FREQUENCY, ignore_auto_range=False)
		self.conn_press2 = DataConnector(self.press2_live, max_points=VISIBLE_PLOT_POINTS, plot_rate=UPDATE_PLOT_FREQUENCY, ignore_auto_range=False)
		self.conn_pref = DataConnector(self.pref_live, max_points=VISIBLE_PLOT_POINTS, plot_rate=UPDATE_PLOT_FREQUENCY, ignore_auto_range=False)	

		# --- Data plotting
		# Shoulder angles (sEL, sAZ)
		self.ui.shoulder_plot.setBackground('w')
		self.ui.shoulder_plot.setLabel('left', 'Angle (deg)')
		self.ui.shoulder_plot.showGrid(x=False, y=True)
		self.ui.shoulder_plot.y_range_controller = LiveAxisRange(fixed_range=[-10, 150])
		self.ui.shoulder_plot.addLegend()
		self.sEL_live = LiveLinePlot(pen = {"color": "black", "width": 2.5}, name="Elev")
		self.sAZ_live = LiveLinePlot(pen = {"color": "red", "width": 2.5}, name="Azimuth")
		self.sIR_live = LiveLinePlot(pen = {"color": "green", "width": 2.5}, name="I-R")
		self.ui.shoulder_plot.addItem(self.sEL_live)
		self.ui.shoulder_plot.addItem(self.sAZ_live)
		self.ui.shoulder_plot.addItem(self.sIR_live)
		self.conn_sEL = DataConnector(self.sEL_live, max_points=VISIBLE_PLOT_POINTS, plot_rate=UPDATE_PLOT_FREQUENCY, ignore_auto_range=False)
		self.conn_sAZ = DataConnector(self.sAZ_live, max_points=VISIBLE_PLOT_POINTS, plot_rate=UPDATE_PLOT_FREQUENCY, ignore_auto_range=False)
		self.conn_sIR = DataConnector(self.sIR_live, max_points=VISIBLE_PLOT_POINTS, plot_rate=UPDATE_PLOT_FREQUENCY, ignore_auto_range=False)

		# Elbow angles (eFE, fPS)
		self.ui.elbow_plot.setBackground('w')
		self.ui.elbow_plot.setLabel('left', 'Angle (deg)')
		self.ui.elbow_plot.showGrid(x=False, y=True)
		self.ui.elbow_plot.y_range_controller = LiveAxisRange(fixed_range=[-100, 180])
		self.ui.elbow_plot.addLegend()
		self.elbow_live = LiveLinePlot(pen = {"color": "black", "width": 2.5}, name="Elbow FE")
		self.pronosupi_live = LiveLinePlot(pen = {"color": "blue", "width": 2.5}, name="Forearm PS")
		self.ui.elbow_plot.addItem(self.elbow_live)
		self.ui.elbow_plot.addItem(self.pronosupi_live)
		self.conn_elbow = DataConnector(self.elbow_live, max_points=VISIBLE_PLOT_POINTS, plot_rate=UPDATE_PLOT_FREQUENCY, ignore_auto_range=False)
		self.conn_pronosupi = DataConnector(self.pronosupi_live, max_points=VISIBLE_PLOT_POINTS, plot_rate=UPDATE_PLOT_FREQUENCY, ignore_auto_range=False)


		# Shortcuts
		# quit app (cmd+q or ctrl+q on windows)
		shortcut = QKeySequence(Qt.CTRL + Qt.Key_Q)
		self.shortcut = QShortcut(shortcut, self)
		self.shortcut.activated.connect(self.closeEvent)
		# start/stop saving
		shortcut = QKeySequence(Qt.CTRL + Qt.Key_S)
		self.shortcut = QShortcut(shortcut, self)
		self.shortcut.activated.connect(self.save_data)

		# Trigger OTB save
		self.lsl_otb_info   = pylsl.StreamInfo('ActionTriggers', 'Markers', 1, 0, 'string', 'uid-v1')
		self.lsl_otb_outlet = pylsl.StreamOutlet(self.lsl_otb_info, chunk_size=1, max_buffered=60)


		# list available COM ports and add them to the bar menu
		for port in comports():
			try:
				port_name = re.split(' - ', str(port))
				action = QAction(port_name[0], self)
				action.triggered.connect(self.connectToPort) 
				self.menu_Connect.addAction(action)
				# automatically connect to the port that has 'usbmodem' in its name - questo genera problemi se hai il feather slave connesso all'usb, quindi commentato
				# print(port_name[0])
				# if "usbmodem1101" in port_name[0]:
				# 	action.trigger()
			except Exception as e:
				print(e)

	# --------- Threads --------- #

	def serial_port_handler(self):
		arduino = serial.Serial(self.port, baudrate=SERIAL_BAUDRATE, timeout=.1) # Opening serial communication
		
		packet_parser_state = ParsingState.HEADER # state machine for parsing packets
		serial_buffer = b'' # initialize serial buffer
		packet_parser_counter = 0
		packet_parser_buffer = b''
		counter_update = 0 # run gui and plot threads at 50Hz (instead of 200Hz)

		# --- GC calibration
		wait_some_samples = 0	# initialize this counter to zero: means that arduino actually starts calibrating after 4-5 samples and this variable accounts for that 
		GC_calibration_state = CalibrationState.IDLE # state machine to account for GC calibration phase 

		while not self.thread_killer.is_set():
			# DATA TO SERIAL
			if not self.serial_data_out_queue.empty():
				try:
					# implement a wait only in case target_hitting is not running to reduce delay between matlab interface and pump actuation
					if not self.target_hitting_task_running.is_set():
						time.sleep(0.02)	# 20250529: avevo un problema qui: prima c'era sleep(0.15), e dopo ogni load parameters avevo freeze della gui e casini vari. risolto riducendo la durata della pausa, molto più corta ora
					msg = self.serial_data_out_queue.get_nowait()
					print(msg)
					arduino.write(msg.encode("utf-8"))
				except Exception as e:
					print(e)
					pass
			# DATA FROM SERIAL
			try:
				## ---- OLD VERSION - Serial communication with Print2Serial/ASCII
				# data = arduino.readline().decode("utf-8")
				# values = data.split(",") # split at commas
				# values = values[:-1] # remove final '/r/n'
				# if len(values) != DATA_NUMBER: # check if data is complete
				# 	continue

				## ---- NEW VERSION - Serial communication with Print2Serial_binary
				serial_buffer = arduino.read(1) # read 1 byte per time
				# state machine for parsing packets --> HEADER -> DATA -> FOOTER -> HEADER -> ...
				if packet_parser_state == ParsingState.HEADER: 
					if serial_buffer == SERIAL_HEADER:
						packet_parser_state = ParsingState.DATA
						packet_parser_counter = 0
						packet_parser_buffer = b''
						continue
					else: # skip this byte, not the header
						continue
				elif packet_parser_state == ParsingState.DATA:
					packet_parser_buffer += serial_buffer
					packet_parser_counter += 1
					if packet_parser_counter == DATA_PACKET_SIZE:
						packet_parser_state = ParsingState.FOOTER
						continue
					else: # skip this byte, not yet the footer
						continue
				elif packet_parser_state == ParsingState.FOOTER:
					packet_parser_state = ParsingState.HEADER
					if serial_buffer == SERIAL_FOOTER:
						try:
							values = list(struct.unpack(DATA_PACKET_FORMAT_STRING, packet_parser_buffer)) # unpack data to list "values"
						except Exception as e:
							print('--> Error parsing packet')
							print(e)
					else:
						print("--> Corrupted packet: ", serial_buffer)
						continue # skip this packet (it's corrupted)
				## ---- END NEW VERSION
				if PRINT_ALL_DATA:
					print(values[19],values[30])
				counter_update += 1 # run gui and plot threads at 33.3Hz (instead of 200Hz)
				if counter_update >= GUI_PLOT_FREQUENCY:
					self.serial_data_in_queue_to_plot.put(values)
					self.serial_data_in_queue_to_gui.put(values)
					# if not self.serial_data_in_queue_to_gui_spinbox.full():
					# 	self.serial_data_in_queue_to_gui_spinbox.put(values)
					# else:
					# 	self.serial_data_in_queue_to_gui_spinbox.get_nowait()
					# 	self.serial_data_in_queue_to_gui_spinbox.put(values)
					counter_update = 0
				if self.flag_save_data.is_set(): # if saving data, put data in writer queue (this runs at 200Hz)
					self.serial_data_in_queue_to_writer.put(values)
				if self.target_hitting_task_running.is_set():
					self.serial_data_in_queue_to_lsl.put([int(values[6]),int(values[30])])	# send data to queue to send out towards matlab (target-hitting task)
				if self.avatar_running.is_set():
					self.serial_data_in_queue_to_avatar.put([int(values[2]), int(values[3]), int(values[4]), int(values[56]), int(values[57]), int(values[5]), int(values[6])])	# send torso_fe, torso_torsion, sEL, sAZ, sIR, eFE, fPS
				if self.flag_GC_calibration.is_set():	# if calibrating, put calibration data in writer queue
					if GC_calibration_state == CalibrationState.IDLE:
						if values[28]==True:
							GC_calibration_state = CalibrationState.STARTED
						else:
							if wait_some_samples > 50:
								GC_calibration_state = CalibrationState.FAILED
							else:
								wait_some_samples += 1
					elif GC_calibration_state == CalibrationState.STARTED:
						if values[28]==True:
							self.serial_data_in_queue_to_writer.put([values[4],values[10],values[11]])
						else:
							GC_calibration_state = CalibrationState.FINISHED
					elif GC_calibration_state == CalibrationState.FINISHED:
						self.flag_GC_calibration.clear()
						wait_some_samples = 0
						print('Calibration data collection completed')
						GC_calibration_state = CalibrationState.IDLE
						# process recorded data
						self.perform_GC_calibration()
					elif GC_calibration_state == CalibrationState.FAILED:
						self.flag_GC_calibration.clear()
						wait_some_samples = 0
						GC_calibration_state = CalibrationState.IDLE
						print('Too much delay before calibration started, try repeat or check code')
			except Exception as e:
				print(e)
				pass
			time.sleep(0.001)
		try:
			arduino.close()
		except Exception as e:
			print(e)
			pass
		print("[closed_serial_port_handler]")

	def data_plotter(self):
		x = 0
		while not self.thread_killer.is_set():
			if not self.serial_data_in_queue_to_plot.empty():
				try: 
					value = self.serial_data_in_queue_to_plot.get_nowait()
					x+=1
					# Pressure plot
					self.conn_press1.cb_append_data_point(float(value[10]),x)
					self.conn_press2.cb_append_data_point(float(value[9]),x)
					self.conn_pref.cb_append_data_point(float(value[11]),x)
					# Shoulder angles plot (sEL, sAZ)
					if self.endurance_task_checkbox.isChecked():
						self.conn_sEL.cb_append_data_point(float(value[4]),x)
						self.conn_sAZ.cb_append_data_point(90,x)	# temporarily use another line between the two remaining signals (ie sAZ, sIR) to display the angle target
						self.conn_sIR.cb_append_data_point(0,x)		# simply draw zeros for the last one, so it won't be visible
					elif self.timer_running.is_set():
						self.conn_sEL.cb_append_data_point(float(value[4]),x)
						self.conn_sAZ.cb_append_data_point(90,x)	# temporarily use another line between the two remaining signals (ie sAZ, sIR) to display the angle target
						self.conn_sIR.cb_append_data_point(0,x)		# simply draw zeros for the last one, so it won't be visible
					else:
						self.conn_sEL.cb_append_data_point(float(value[4]),x)
						self.conn_sAZ.cb_append_data_point(float(value[56]),x)
						self.conn_sIR.cb_append_data_point(float(value[57]),x)

					# Elbow angles plot (eFE, fPS)
					self.conn_elbow.cb_append_data_point(float(value[5]),x)
					self.conn_pronosupi.cb_append_data_point(float(value[6]),x)
				except Exception as e:
					print(e)
					pass
			time.sleep(0.001) # needed to avoid freezing of gui
		print("[closed_data_plotter]")
	
	def data_writer(self):
		# now this function saves 2 kinds of files: GC calibration data, and user requested data recording
		while not self.thread_killer.is_set():
			if self.flag_GC_calibration.is_set() or self.flag_save_data.is_set():
				if self.flag_save_data.is_set(): # data recording
					# -- setup file to store recording data --
					# Input string from filename_edit
					input_name = self.filename_edit.text()
					input_name = input_name.replace(' ','_')
					# Date
					year = str(datetime.datetime.now().year)
					month = str(datetime.datetime.now().month).zfill(2)
					day = str(datetime.datetime.now().day).zfill(2)
					hour = str(datetime.datetime.now().hour).zfill(2)
					minute = str(datetime.datetime.now().minute).zfill(2)
					second = str(datetime.datetime.now().second).zfill(2)
					# Final filename
					filename = year + month + day + '_' + hour + minute + second + '_' + input_name
					filepath_name = data_directory + filename + '.csv'
					# Opening new file
					output_file = open(filepath_name,'w')
					time.sleep(0.1)  # waiting for the file to be opened
					output_file.write(VAR_NAMES + "\n")
					# save config.xlsx file as a reference for the parameters used in the recording session
					shutil.copyfile(data_directory + "../config.csv", data_directory + filename + '_config.csv')
					# shutil.copyfile(data_directory + "../config.xlsx", data_directory + filename + '_config.xlsx')
					# set the trigger button red so user knows has to press it after data save begun
					self.trigger_otb.setStyleSheet("background-color : red")

				elif self.flag_GC_calibration.is_set():	# GC calibration data recording
					# Date
					year = str(datetime.datetime.now().year)
					month = str(datetime.datetime.now().month).zfill(2)
					day = str(datetime.datetime.now().day).zfill(2)
					hour = str(datetime.datetime.now().hour).zfill(2)
					minute = str(datetime.datetime.now().minute).zfill(2)
					second = str(datetime.datetime.now().second).zfill(2)
					# Final filename
					filename = year + month + day + '_' + hour + minute + second + '_' + 'calibration_log'
					filepath_name = data_directory + filename + '.csv'
					# Opening new file
					output_file = open(filepath_name,'w')
					time.sleep(0.1)  # waiting for the file to be opened
					output_file.write("sEL, pmeas1, pref" + "\n")	# header for stored variables
					output_file.write("0, 0, 0" + "\n")	# write minimum angle at the beginning of calibration

				while self.flag_save_data.is_set() or self.flag_GC_calibration.is_set():
					if not self.serial_data_in_queue_to_writer.empty():
						try:
							values1 = self.serial_data_in_queue_to_writer.get_nowait()
							if self.timer_running.is_set():
								values2 = self.timer_state_queue_to_writer.get_nowait()
								values = values1+[values2]
							else:
								values = values1 + [-1]
							output_file.write(",".join(str(v) for v in values) + "\n")
						except Exception as e:
							print(e)
							pass
					time.sleep(0.001) # needed by gui
				output_file.close()
				print(filepath_name)
				# set the trigger button gray
				self.trigger_otb.setStyleSheet("background-color : light gray")
			time.sleep(0.001) # needed by gui
		print("[closed_data_writer]")

	def update_gui_timer(self):
		try:
			if not self.serial_data_in_queue_to_gui.empty():
				values = self.serial_data_in_queue_to_gui.get_nowait()
				self.update_gui_labels(values)
		except Exception as e:
			print(e)

	def update_gui_labels(self, values): 
		# update labels
		self.torso_fe_value.setText(str(round(values[2],1)))
		self.torso_torsion_value.setText(str(round(values[3],1)))
		self.press1_value.setText(str(round(values[10],1)))
		self.press2_value.setText(str(round(values[9],1)))
		self.press_reservoir_value.setText(str(round(values[29],1)))
		self.ft_cycles_value.setText(str(values[16]))
		self.setText_state(self.act1_state,str(values[18]))
		self.setText_state(self.act2_state,str(values[27]))
		self.setText_ONOFF(self.pump1_status,str(values[13]))
		self.setText_ONOFF(self.pump2_status,str(values[14]))	
		self.setText_ONOFF(self.valve1_IN_status,str(values[15]))
		self.setText_ONOFF(self.valve1_EX_status,str(values[24]))
		self.setText_ONOFF(self.valve2_IN_status,str(values[25]))
		self.setText_ONOFF(self.valve2_EX_status,str(values[26]))
		self.setText_controlMode(self.control_mode_value,str(values[19]))
		# IMU calibration states
		# IMU 1 Calibration
		self.update_label_color(self.label_imu1_calibration_sys, values[44])
		self.update_label_color(self.label_imu1_calibration_gyr, values[45])
		self.update_label_color(self.label_imu1_calibration_acc, values[46])
		self.update_label_color(self.label_imu1_calibration_mag, values[47])
		
		# IMU 2 Calibration
		self.update_label_color(self.label_imu2_calibration_sys, values[48])
		self.update_label_color(self.label_imu2_calibration_gyr, values[49])
		self.update_label_color(self.label_imu2_calibration_acc, values[50])
		self.update_label_color(self.label_imu2_calibration_mag, values[51])
		
		# IMU 3 Calibration
		self.update_label_color(self.label_imu3_calibration_sys, values[52])
		self.update_label_color(self.label_imu3_calibration_gyr, values[53])
		self.update_label_color(self.label_imu3_calibration_acc, values[54])
		self.update_label_color(self.label_imu3_calibration_mag, values[55])

		# IMU battery
		self.IMUBattery.setText(str(round(values[58],1)))

	def update_gui(self): 
		# self.update_spinbox()
		# start thread --> loading all data from serial data queue
		while not self.thread_killer.is_set():
			if not self.serial_data_in_queue_to_gui.empty():
				try:
					values = self.serial_data_in_queue_to_gui.get_nowait()
					# update labels
					self.torso_fe_value.setText(str(round(values[2],1)))
					self.torso_torsion_value.setText(str(round(values[3],1)))
					self.press1_value.setText(str(round(values[10],1)))
					self.press2_value.setText(str(round(values[9],1)))
					self.press_reservoir_value.setText(str(round(values[29],1)))
					self.ft_cycles_value.setText(str(values[16]))
					self.setText_state(self.act1_state,str(values[18]))
					self.setText_state(self.act2_state,str(values[27]))
					self.setText_ONOFF(self.pump1_status,str(values[13]))
					self.setText_ONOFF(self.pump2_status,str(values[14]))	
					self.setText_ONOFF(self.valve1_IN_status,str(values[15]))
					self.setText_ONOFF(self.valve1_EX_status,str(values[24]))
					self.setText_ONOFF(self.valve2_IN_status,str(values[25]))
					self.setText_ONOFF(self.valve2_EX_status,str(values[26]))
					self.setText_controlMode(self.control_mode_value,str(values[19]))
					# IMU calibration states
					# IMU 1 Calibration
					self.update_label_color(self.label_imu1_calibration_sys, values[44])
					self.update_label_color(self.label_imu1_calibration_gyr, values[45])
					self.update_label_color(self.label_imu1_calibration_acc, values[46])
					self.update_label_color(self.label_imu1_calibration_mag, values[47])
					
					# IMU 2 Calibration
					self.update_label_color(self.label_imu2_calibration_sys, values[48])
					self.update_label_color(self.label_imu2_calibration_gyr, values[49])
					self.update_label_color(self.label_imu2_calibration_acc, values[50])
					self.update_label_color(self.label_imu2_calibration_mag, values[51])
					
					# IMU 3 Calibration
					self.update_label_color(self.label_imu3_calibration_sys, values[52])
					self.update_label_color(self.label_imu3_calibration_gyr, values[53])
					self.update_label_color(self.label_imu3_calibration_acc, values[54])
					self.update_label_color(self.label_imu3_calibration_mag, values[55])

				except Exception as e:
					print(e)
			time.sleep(0.001) # needed by gui
		print("[closed_update_gui]")

	def lsl_handler(self):
		
		sample_rate = 0
		max_chunk_size = 1  # Maximum chunk size
		# Create a stream self.outlet
		info = pylsl.StreamInfo("Stream-from-Python", "MyData", 2, sample_rate, 'int32')
		self.outlet = pylsl.StreamOutlet(info,  chunk_size=max_chunk_size)
		# Resolve self.inlet lsl stream
		inlet_stream_detected = 0
		while inlet_stream_detected==0:
			print('non trovo nessuno stream da matlab')
			streams = pylsl.resolve_byprop('name', 'Stream-from-MATLAB')
			for stream in streams:
				print("Stream name:", stream.name())
			if len(streams) != 0:
				inlet_stream_detected = 1
				self.inlet = pylsl.StreamInlet(streams[0])
		print('trovato stream di self.inlet')

		# t0 = time.time()
		cmd_to_arduino = 0
		cmd_to_arduino_prev = 2	# by default venting state
		PS_switch = 0
		PS_switch_prev = 0
		require_trigger = 0
		act0_1 = 0
		require_trigger_prev = 0
		while not self.lsl_thread_killer.is_set():
			# t_start_loop = time.time()
			# -------- receive data (self.inlet) -------- 
			# first empty the buffer
			try:
				while self.inlet.samples_available():
					self.inlet.pull_sample(timeout=0.003)
				data_in = self.inlet.pull_sample(timeout=0.003)
				# self.PS_triggered_control(data_in)
				if len(data_in) > 0:
					cmd_to_arduino = data_in[0][0]
					require_trigger = data_in[0][1]
					act0_1 = data_in[0][2]
					# print(cmd_to_arduino,require_trigger,act0_1)
				# send cmd_to_arduino only if it differs from previous, otherwise it overloads the thread handling the serial communication
				if cmd_to_arduino_prev!=cmd_to_arduino:
					self.PS_triggered_control(cmd_to_arduino,act0_1,1)
				cmd_to_arduino_prev = cmd_to_arduino	# update history of cmd_to_arduino
				# send require_trigger to signal end of movement - magari usa un counter qui controllando se PS_switch è andato a zero e invia require_trigger finché non è 0
				if require_trigger != require_trigger_prev and require_trigger == 1:
					self.PS_triggered_control(require_trigger,act0_1,2)
				require_trigger_prev = require_trigger # update

			except Exception as e:
				pass
			
			# -------- send data (self.outlet) -------- 
			if not self.serial_data_in_queue_to_lsl.empty():
				# send out to matlab pronosupi, PS_switch
				try:
					data_out = self.serial_data_in_queue_to_lsl.get_nowait()
					self.outlet.push_sample(data_out)
				except Exception as e:
					print(e)
			# try:
			# 	print(f"cmd_to_arduino_prev: {cmd_to_arduino_prev}, cmd_to_arduino: {cmd_to_arduino}, PS_switch_prev: {PS_switch_prev}, PS_switch: {PS_switch}")	
			# except Exception as e:
			# 	pass

			
			# -------- keep desired frequency -------- 
			# time.sleep(1/sample_rate)
			# t_total = time.time()-t_start_loop
			# print(f'inst freq: {1/t_total:.2f}\tsent: {data_out}\treceived: {data_in}')
					
		del self.inlet
		del self.outlet
		print("[closed_lsl_handler]")

	# --------- Other functions --------- #

	# Connect to COM port and start all threads
	def connectToPort(self):
		self.port = self.sender().text() # COM port string
		Thread(target=self.serial_port_handler, args=()).start()
		time.sleep(0.1) # wait for serial port to open
		# Thread(target=self.update_gui, args=()).start() # messo in pensione perché l'update della gui deve avvenire nel main thread
		Thread(target=self.data_writer, args=()).start()
		Thread(target=self.data_plotter, args=()).start()
		self.menu_Connect.setTitle('Connected to '+ self.port)
		self.menu_Connect.setEnabled(False)
		self.serial_data_out_queue.put("0000") # reset arduino when connecting to a new port
		# read all parameters once at startup
		time.sleep(0.01)
		self.read_csv_params_file()

	# Click on save data button (start/stop saving data)
	def save_data(self):
		if not self.flag_save_data.is_set():
			filename_words = len(re.findall(r'\w+', self.filename_edit.text()))
			if filename_words == 0:
				self.filename_edit.setText("default filename")
			self.filename_edit.setStyleSheet('border: 1px solid green')
			self.flag_save_data.set()
			# trigger lsl to start saving in the other python app for otb
			if TRIGGER_OTB_SAVE:
				self.fire_lsl_trigger_to_otb('start')
			# disable action button to update parameters from the config.xlsx file
			self.action_read_xlsx.setEnabled(False)
		else:
			self.filename_edit.setText("")
			self.filename_edit.setStyleSheet('')
			# trigger lsl to stop saving in the other python app for otb
			if TRIGGER_OTB_SAVE:
				self.fire_lsl_trigger_to_otb('stop')
			self.flag_save_data.clear()
			# enable action button to update parameters from the config.xlsx file
			self.action_read_xlsx.setEnabled(True)
			# if was performing PS ROM, clear its threading variable
			if self.performing_PS_ROM.is_set():
				self.perform_rom_ps.setEnabled(True)
				self.performing_PS_ROM.clear()
				self.analyse_PS_ROM()

	def fire_lsl_trigger_to_otb(self, cmd):
		ts = pylsl.local_clock()
		self.lsl_otb_outlet.push_sample([cmd], ts, pushthrough=True)   # push immediately
		print(f"Sent TRIG @ {ts:.5f}")
				
	# change control tab actions
	def changeTab(self):
		self.serial_data_out_queue.put("0000") # idle control mode
		# self.update_spinbox()
		self.gc_slider.setEnabled(True)

	def setText_ONOFF(self, label, value):
		if value == '1':
			label.setText('ON')
		else:
			label.setText('OFF')

	def setText_state(self, label, value):
		match value:
			case '0':
				label.setText('SEALING')	
			case '1':
				label.setText('INFLATING')
			case '-1':
				label.setText('VENTING')

	def update_label_color(self, label, value):
		"""Update label text and color based on the value."""
		label.setText(str(round(value, 1)))
		if value < 3:
			label.setStyleSheet("color: red;")  # Set text color to red
		else:
			label.setStyleSheet("color: black;")  # Set text color to black
	
	def setText_controlMode(self,label,value):
		match value:
			case '0':
				label.setText('idle')
			case '1':
				label.setText('manual')
			case '2':
				label.setText('pressure setpoint')
			case '3':
				label.setText('fatigue test')
			case '4':
				label.setText('threshold')
			case '5':
				label.setText('gravity comp')
			case '6':
				label.setText('control box mode')
			case '7':
				label.setText('GC calibration')
			case '8':
				label.setText('target-hitting task')
			case '9':
				label.setText('endurance test')

	def setPressure(self, value, selector):
		if selector==1:
			tmp = value
		elif selector==2:
			tmp = value
			tmp += 200
		elif selector==3:	
			tmp = value
			tmp += 100
		elif selector==4:
			tmp = value
			tmp += 300
		elif selector==5:
			tmp = value
			tmp += 400
		elif selector==6:
			tmp = value
			tmp += 500
		elif selector==7:
			tmp = value
			tmp += 600
		tmp += 3000
		self.serial_data_out_queue.put(str(tmp))
		
	def setThreshold(self, value, selector):
		if selector==1:
			tmp = int(value*10)
		elif selector==2:		
			tmp = value
			tmp += 100
		elif selector==3: 
			tmp = value
			tmp += 200
		tmp += 4000
		self.serial_data_out_queue.put(str(tmp))

	def setMinElevationAngleGC(self,value):
		self.min_elev_angle = value
		tmp = value
		tmp += 5300
		self.serial_data_out_queue.put(str(tmp))

	def set_max_press_calib(self,value):
		tmp = value
		tmp += 5400
		self.serial_data_out_queue.put(str(tmp))
	
	def set_gt_thr_dir_ascending(self,value):
		tmp = int(value*100)
		tmp += 5500
		self.serial_data_out_queue.put(str(int(tmp)))
	
	def set_gt_thr_dir_descending(self,value):
		tmp = int(value*100)
		tmp += 5700
		self.serial_data_out_queue.put(str(int(tmp)))

	def set_elbow_thr_dir(self,value):
		tmp = int(value*100)
		tmp += 5800
		self.serial_data_out_queue.put(str(int(tmp)))

	def set_max_pressure(self,value):
		tmp = value
		tmp += 5600
		self.serial_data_out_queue.put(str(tmp))

	def setDuration(self,value):
		tmp = value*10
		tmp += 6000
		self.serial_data_out_queue.put(str(tmp))

	def set_PS_thr_dir(self,value):
		tmp = value
		tmp += 5900
		self.serial_data_out_queue.put(str(tmp))
	
	def setShoulderAngleForEndurance(self,value):
			tmp = value
			tmp += 4300
			self.serial_data_out_queue.put(str(int(tmp)))

	def set_single_or_double_direction_PS(self, str):
		if str == "single":
			self.single_targetHitting_task.set()
		elif str == "both":
			self.single_targetHitting_task.clear()

	def begin_GC_calibration(self,msg):
		self.flag_GC_calibration.set()	# set flag for GC controller calibration data save
		self.serial_data_out_queue.put(msg)	# send command to arduino
	
	def perform_GC_calibration(self):
		print('Sto calcolando i parametri della calibrazione')
		print('Angolo minimo di assistenza:', self.min_elev_angle, 'deg')
		# take LATEST file storing GC calibration data
		filenames = glob.glob(data_directory + '*calibration_log.csv')
		filenames.sort(key=os.path.getmtime)
		filename_r = filenames[-1]
		print(filename_r)	# poi levalo è solo per capire quale file sta usando per i dati di calibrazione
		# initialize vars
		angle, press, press_des = [], [], []
		# read csv
		data = csv.reader(open(filename_r), delimiter=",")
		lines = 0
		for row in data:
			if lines > 1: # skip header line
				angle.append(float(row[0]))
				press.append(float(row[1]))
				press_des.append(float(row[2]))	
			lines += 1
			
		# segment data
		# segment data
		# strt_inf = next(x for x, val in enumerate(press_des) if val == 12)
		# stop_inf = next(x for x, val in enumerate(press_des) if val == 0)
		strt_inf = next(x for x, val in enumerate(angle) if val >=self.min_elev_angle)
		stop_inf = next(x for x, val in enumerate(press_des[strt_inf:]) if val == 0) + strt_inf

		# strt_vnt = next(x for x, val in enumerate(press_des[stop_inf:]) if val < max(press_des)) + stop_inf
		# stop_vnt = lines-3 #remove first 2 lines from count
		strt_vnt = int(stop_inf+3000/200)	# this depends on the pause after inflation, before beginning venting towards zero (3s)
		# stop_vnt = next(x for x, val in enumerate(angle[stop_inf:]) if val < self.min_elev_angle) + stop_inf
		stop_vnt = len(angle) -1
		print(tabulate([['start', strt_inf, strt_vnt], ['stop', stop_inf, stop_vnt]], headers = ['inflation', 'venting']))

		try:
			# fit 2nd degree polynomial (add a bunch of zeros to force passing by gc_min_elev_spinbox deg = 0 psi)
			# x = np.concatenate((angle[strt_inf:stop_inf], float(self.min_elev_angle)*np.ones((100))))
			# y = np.concatenate((press[strt_inf:stop_inf], np.zeros((100))))
			x = angle[strt_inf:stop_inf]
			y = press[strt_inf:stop_inf]
			z_inf = np.polyfit(x, y, 2)
		
			x = np.concatenate((angle[strt_vnt:stop_vnt], float(self.min_elev_angle)*np.ones((100))))
			y = np.concatenate((press[strt_vnt:stop_vnt], np.zeros((100))))
			z_vnt = np.polyfit(x, y, 2)

			print('Calibration completed successfully')
			print(tabulate([['a', z_inf[0], z_vnt[0]], ['b', z_inf[1], z_vnt[1]], ['c', z_inf[2], z_vnt[2]]], headers=['coefficient', 'inflation', 'venting']))

			# send parameters to arduino
			self.setGCParameters(z_inf,z_vnt)

			# save parameters in a file too
			# Date
			year = str(datetime.datetime.now().year)
			month = str(datetime.datetime.now().month).zfill(2)
			day = str(datetime.datetime.now().day).zfill(2)
			hour = str(datetime.datetime.now().hour).zfill(2)
			minute = str(datetime.datetime.now().minute).zfill(2)
			second = str(datetime.datetime.now().second).zfill(2)
			# Final filename
			filename = year + month + day + '_' + hour + minute + second + '_' + 'calibration_parameters'
			filepath_name = data_directory + filename + '.csv'
			# Opening new file
			output_file = open(filepath_name,'w')
			time.sleep(0.1)  # waiting for the file to be opened
			output_file.write("z_inf[0], z_inf[1], z_inf[2], z_vnt[0], z_vnt[1], z_vnt[2]" + "\n")	# header for stored variables
			try:
				output_file.write(str(z_inf[0]) + "," + str(z_inf[1]) + "," + str(z_inf[2]) + "," + str(z_vnt[0]) + "," + str(z_vnt[1]) + "," + str(z_vnt[2]) + "\n")
			except Exception as e:
				print(e)
				pass

		except Warning:
			print('Collected data resulted in failed calibration, try repeat') 
			pass

	def setGCParameters(self, inf_params, vnt_params):
		# this sends 2 messages for each parameter: one stores its value, the other info about its sign and if it is integer,tenths,hundredths,thousandths
		for param in np.concatenate([inf_params,vnt_params]):
			tmp1 = 0 # variable storing magnitude of coefficient to send
			tmp2 = 0 # variable storing info about sign and multiplier

			# 20240408: metodo vecchio, da problemi 
			# if abs(param) >= 0.001 and abs(param) < 1: # thousandths, hundredths, tenths
			# 	tmp1 = abs(param)*1000
			# 	tmp2 = 3
			# elif abs(param) >= 0 and abs(param) < 1000:	# integers between 0 and 999
			# 	tmp1 = abs(param)
			# 	tmp2 = 0
			# else:
			# 	print(' --> Parameter exceeds expected value ranges, need to check serial data transmission')

			result, power = self.multiply_to_3_digit_integer_part(abs(param))
			tmp1 = result
			tmp2 = -power
			tmp1 += 7000
			self.serial_data_out_queue.put(str(int(tmp1)))

			# info about sign and multiplier (power of 10)
			if param >= 0:
				tmp2 += 8000
			elif param <0:
				tmp2 += 8100
			self.serial_data_out_queue.put(str(int(tmp2)))

	def multiply_to_3_digit_integer_part(self,number):
				# new and better way to send parameters
				power = 0
				while abs(number) < 100 or abs(number) >= 1000:
					if abs(number) < 100:
						number *= 10
						power -= 1
					elif abs(number) >= 1000:
						number /= 10
						power += 1
				return number, power

	def start_stop_GC_controller(self):
		if self.GC_controller_on.is_set():
			self.GC_controller_on.clear()
			self.serial_data_out_queue.put("0000")
			self.gc_slider.setEnabled(True)
		else:
			if self.gc_slider.value()!=0:	# not in idle case (in which it uses last computed parameters stored in arduino)
				z_inf = np.array([float(coeff) for coeff in self.preset_coeffs[self.gc_slider.value()-1][:3]])
				z_vnt = np.array([float(coeff) for coeff in self.preset_coeffs[self.gc_slider.value()-1][3:6]])
				self.setGCParameters(z_inf,z_vnt)
			# save the parameters in the xlsx
			self.write_next_to_cell(2)	# in case it's one of the preselected otherwise the actually used parameters have been computed in the calibration and can be found in the calibration_parameters.csv that's saved at end of calibration
			
			# send cmd that starts gc controller
			self.serial_data_out_queue.put("2004")	
			self.gc_slider.setEnabled(False)
			self.GC_controller_on.set()

	def start_stop_sinergyOUT_mode(self):
		self.finish_movement.setText("Finish movement")
		# since the finish_movement button is shared between sinergy mode and the avatar, its trigger now only sends data concerning sinergy control mode to arduino only if not already running the avatar
		if not self.avatar_running.is_set():
			self.read_csv_params_file("SinergyOUT")
			self.serial_data_out_queue.put("2006")

	def start_stop_sinergyIN_mode(self):
		self.finish_movement.setText("Finish movement")
		if not self.avatar_running.is_set():
			self.read_csv_params_file("SinergyIN")
			self.serial_data_out_queue.put("2007")

	# def read_xlsx_params_file(self,*args):
	# 	# print('Sto leggendo il file config.xlsx')
	# 	#this function reads the xslx parameters file at startup and whenever the button is pressed
	# 	config_file_path = data_directory + '../config.xlsx'
	# 	workbook = openpyxl.load_workbook(config_file_path)
	# 	sheet = workbook.active

	# 	params_dict = {}
	# 	try:
	# 		for row in sheet.iter_rows(values_only=True):
	# 			key, value = row[:2]  # first and second columns
	# 			if value!=None:
	# 				try:
	# 					params_dict[key] = float(value)
	# 				except:
	# 					params_dict[key] = value
	# 	except Exception as e:
	# 		print(e)
		

	# 	print(f"num. argomenti: {len(args)}\n")
	# 	# print values to check them 
	# 	for key, value in params_dict.items():
	# 		print(key, ":", value)
				
		
	# 	# automatic control
	# 	self.setPressure(int(params_dict["automatic_pressure_act1"]),1)
	# 	self.setPressure(int(params_dict["automatic_pressure_act2"]),7)
	# 	self.setThreshold(params_dict["automatic_pressure_th"],1)

	# 	# Fatigue test
	# 	self.setPressure(int(params_dict["ft_pressure"]),2)
	# 	self.setDuration(int(params_dict["ft_duration"]))
	# 	self.setThreshold(int(params_dict["ft_needed_cycles"]),3)

	# 	# threshold control
	# 	self.setThreshold(int(params_dict["threshold_angle"]),2)	# threshold angle
	# 	self.setPressure(int(params_dict["threshold_pressure"]),3)	# reference pressure
		
	# 	# GC controller
	# 	self.setMinElevationAngleGC(int(params_dict["min_elev"]))
	# 	self.set_max_press_calib(int(params_dict["max_press_calib"]))
	# 	self.set_gt_thr_dir_ascending(params_dict["dir_th_ascending"])
	# 	self.set_gt_thr_dir_descending(params_dict["dir_th_descending"])
	# 	self.set_max_pressure(int(params_dict["max_pressure"]))

	# 	# Reservoir handling
	# 	self.setPressure(int(params_dict["pref_reservoir"]),4)

	# 	# PronoSupination
	# 	self.set_PS_thr_dir(int(params_dict["PS_thr_dir"]))
	# 	self.setPressure(int(params_dict["max_pressure_ps"]),6)
	# 	self.set_single_or_double_direction_PS(params_dict["single_or_both_actuators"])

	# 	# Endurance task
	# 	self.setShoulderAngleForEndurance(int(params_dict["shoulder_angle_endurance"]))

	# 	if len(args) > 0:
	# 		# Actuator-specific parameters
	# 		if args[0] == "SinergyOUT":
	# 			self.setPressure(int(params_dict["max_pressure_extension"]),5)
	# 			self.set_elbow_thr_dir(params_dict["elbow_extension_thr_dir"])
	# 		elif args[0] == "SinergyIN":
	# 			self.setPressure(int(params_dict["max_pressure_flexion"]),5)
	# 			self.set_elbow_thr_dir(params_dict["elbow_flexion_thr_dir"])

	def read_csv_params_file(self, *args):
		# print('Reading config.csv file')
		config_file_path = data_directory + '../config.csv'
		
		params_dict = {}
		try:
			with open(config_file_path, newline='') as csvfile:
				reader = csv.reader(csvfile)
				for row in reader:
					if len(row) >= 2:
						key, value = row[0], row[1]
						if value != '':
							try:
								params_dict[key] = float(value)
							except ValueError:
								params_dict[key] = value
		except Exception as e:
			print(f"Error reading CSV: {e}")

		print(f"num. argomenti: {len(args)}\n")
		for key, value in params_dict.items():
			print(key, ":", value)

		# Apply parameters as before
		self.setPressure(int(params_dict["automatic_pressure_act1"]), 1)
		self.setPressure(int(params_dict["automatic_pressure_act2"]), 7)
		self.setThreshold(params_dict["automatic_pressure_th"], 1)

		self.setPressure(int(params_dict["ft_pressure"]), 2)
		self.setDuration(int(params_dict["ft_duration"]))
		self.setThreshold(int(params_dict["ft_needed_cycles"]), 3)

		self.setThreshold(int(params_dict["threshold_angle"]), 2)
		self.setPressure(int(params_dict["threshold_pressure"]), 3)

		self.setMinElevationAngleGC(int(params_dict["min_elev"]))
		self.set_max_press_calib(int(params_dict["max_press_calib"]))
		self.set_gt_thr_dir_ascending(params_dict["dir_th_ascending"])
		self.set_gt_thr_dir_descending(params_dict["dir_th_descending"])
		self.set_max_pressure(int(params_dict["max_pressure"]))

		self.setPressure(int(params_dict["pref_reservoir"]), 4)

		self.set_PS_thr_dir(int(params_dict["PS_thr_dir"]))
		self.setPressure(int(params_dict["max_pressure_ps"]), 6)
		self.set_single_or_double_direction_PS(params_dict["single_or_both_actuators"])

		self.setShoulderAngleForEndurance(int(params_dict["shoulder_angle_endurance"]))

		if len(args) > 0:
			if args[0] == "SinergyOUT":
				self.setPressure(int(params_dict["max_pressure_extension"]), 5)
				self.set_elbow_thr_dir(params_dict["elbow_extension_thr_dir"])
			elif args[0] == "SinergyIN":
				self.setPressure(int(params_dict["max_pressure_flexion"]), 5)
				self.set_elbow_thr_dir(params_dict["elbow_flexion_thr_dir"])


	def open_target_hitting_matlab(self,script_path):
		try:
			# close possible existing / unclosed matlab processes
			self.find_processes_with_name("matlab")

			# Call MATLAB script from command line
			subprocess.Popen(['matlab', '-batch', f'run("{script_path}")'])
		except Exception as e:
			print("Error:", e)

	def PS_triggered_control(self,value,actuator_idx,selector):
		if selector == 1:
			if value == 1:
				# inflate cmd
				tmp = 2019
				if actuator_idx == 1:
					tmp += 100
				self.serial_data_out_queue.put(str(int(tmp)))
			elif value == 2:
				# vent cmd
				tmp = 2029
				if actuator_idx == 1:
					tmp += 100
				self.serial_data_out_queue.put(str(int(tmp)))
			elif value == 3:
				# seal cmd
				tmp = 2039
				if actuator_idx == 1:
					tmp += 100
				self.serial_data_out_queue.put(str(int(tmp)))
		elif selector == 2:
			# send require_trigger in order to require new user movement
			self.serial_data_out_queue.put("2009")

	def start_stop_target_hitting_task(self):
		if self.target_hitting_task_running.is_set():
			self.target_hitting_task_running.clear()
			# kill lsl thread
			self.lsl_thread_killer.set()
			# send reset cmd to arduino
			self.serial_data_out_queue.put("0000")
		else:
			self.target_hitting_task_running.set()
			self.lsl_thread_killer.clear()
			# start thread handling lsl communication
			Thread(target=self.lsl_handler, args=()).start()
			time.sleep(0.1) # wait for lsl to open
			# launch game by calling matlab
			self.open_target_hitting_matlab('/Users/roberto/Documents/GitHub/shoulder/experiments/obj-hitting/whack_a_mole_v5.m')
			if self.single_targetHitting_task.is_set():	# control single actuator (P/S)
				self.serial_data_out_queue.put("2008")
			else:
				self.serial_data_out_queue.put("2018")

	def find_processes_with_name(self,name):
		try:
			name = name.lower()
			output = subprocess.check_output(["ps", "-A", "-o", "pid,comm"])
			print(output)
			for line in output.decode().split('\n')[1:]:
				if name in line.lower():
					pid, process_name = line.strip().split(' ', 1)
					subprocess.run(["kill", pid])
					print(f"Closed process: {process_name}, PID: {pid}")
		except subprocess.CalledProcessError:
			print(f"Error: Could not retrieve process information.")

	def start_stop_sinergy_movement(self):
		if self.finish_movement.text() == "Finish movement":
			self.finish_movement.setText("Start again")
			if not self.avatar_running.is_set():
				self.serial_data_out_queue.put("2016")
			else:
				self.timer_for_tasks.clear()
		elif self.finish_movement.text() == "Start again":
			self.finish_movement.setText("Finish movement")
			if not self.avatar_running.is_set():
				self.serial_data_out_queue.put("2026")
			else:
				self.timer_for_tasks.set()

	def trigger_otb_fcn(self):
		# send trigger cmd to arduino
		self.serial_data_out_queue.put("9000")
		# play sound which will be available in the camera recording
		# if platform.system() == 'Windows':
		# 	winsound.Beep(2500, 1000)
		if platform.system() == 'Darwin':  # For macOS
			# os.system('afplay ' + data_directory + '../misc/beep.mp3')
			# above command causes gui freeze, instead try with a subprocess - works fine with following
			sound_process = subprocess.Popen(['afplay', data_directory + '../misc/beep.mp3'], preexec_fn=self.preexec_function)
			# the 2nd arg to function subprocess.Popen automatically terminates the process as soon as the sound reproduction is complete
		# set the trigger button red so user knows has to press it after data save begun
		self.trigger_otb.setStyleSheet("background-color : green")

	def preexec_function(self):
		# Set the process group ID of the child process to its own PID
		os.setpgrp()

	def compute_PS_ROM(self):
		self.save_data()
		self.perform_rom_ps.setEnabled(False)
		self.performing_PS_ROM.set() # set flag that informs that rom calibration is being performed

	def analyse_PS_ROM(self):
		# read the latest saved csv file and check for the minimum and maximum values, then write them onto the config.xlsx
		filenames = glob.glob(os.path.join(data_directory, '*'))
		filenames.sort(key=os.path.getmtime)
		filename_r = filenames[-1]
		print(filename_r)	# poi levalo è solo per capire quale file sta usando per i dati di calibrazione
		angle = []
		# read csv
		if os.path.isfile(filename_r):
			desired_header = 'pronosupi'
			with open(filename_r, 'r', newline='') as csvfile:
				csv_reader = csv.reader(csvfile)
				# Read the header row
				header = next(csv_reader)
				# Find the index of the desired column
				desired_column_index = None
				for i, column_name in enumerate(header):
					if column_name == desired_header:
						desired_column_index = i
						break
				# If the desired header is not found, print an error message
				if desired_column_index is None:
					print(f"Header '{desired_header}' not found in the CSV file.")
				else:
					# Read each row and extract the value of the desired column
					for row in csv_reader:
						angle.append(float(row[desired_column_index]))
			## Plot
			plt.plot(angle)
			#smooth and find peaks over some angle (let's say 10°)
			# smoothed_y = savgol_filter(angle, window_length=100, polyorder=3)
			angle = np.array(angle)
			
			M = np.max(angle)
			pos = np.argmax(angle)
			plt.plot(pos,M, 'r.', markersize=10, label='Maximum')

			# Add labels and title
			plt.xlabel('Index')
			plt.ylabel('Angle')
			plt.title('Maximum: ' + str(round(M,0)))
			# Display the plot
			plt.show()

			# fill the editfield
			self.PS_ROM.setText(str(round(M,1)))
			# write it in the xlsx file
			self.write_next_to_cell(1)

	def write_next_to_cell(self,selector):
		
		filename = data_directory + '../config.xlsx'
		if selector == 1:	# PS calibration
			reference_cell = 'angle_range_max'
		elif selector == 2:	# current GC parameters
			reference_cell = 'parameters'
		# Load the workbook
		wb = openpyxl.load_workbook(filename)
		sheet = wb.active
		# Get the reference cell and its row and column indices
		ref_cell = []
		for column in wb.active.iter_cols():
			for cell in column:
				if cell.value == reference_cell:
					ref_cell = cell.coordinate

		row_part, col_part = openpyxl.utils.cell.coordinate_to_tuple(ref_cell)
		new_col = col_part + 1
		# Convert the updated column index back to a letter
		new_col_letter = openpyxl.utils.cell.get_column_letter(new_col)
		# Concatenate the new column letter and the row part to get the new cell coordinate
		next_cell = new_col_letter + str(row_part)

		if selector == 1:
			sheet[next_cell].value = round(float(self.PS_ROM.text()),0)
		elif selector == 2:
			# if preset coeffs are used (slider ! =0), they are written in the csv file, otherwise a new calibration has been done and actual values are stored in the calibration_parameters.csv file
			if self.gc_slider.value() != 0:
				sheet[next_cell].value = ",".join(str(coeff) for coeff in self.preset_coeffs[self.gc_slider.value()-1][:3])
			else:
				sheet[next_cell].value = 0
		# # Save the workbook
		wb.save(filename)
	
	def start_stop_endurance_ext_mode(self):
		self.read_xlsx_params_file("SinergyOUT")
		self.serial_data_out_queue.put("2000")

	def start_stop_endurance_flex_mode(self):
		self.read_xlsx_params_file("SinergyIN")
		self.serial_data_out_queue.put("2000")
	
	# Timer per esperimenti temporizzati, ma senza avatar (fix temporaneo per averlo e raccogliere dati per sani, shoulder v2) - andrà tutto a finire nel codice dell'avatar
	def start_stop_timer(self):
		if not self.timer_running.is_set():
			self.start_stop_timer_button.setStyleSheet("background-color : red")
			self.timer_running.set()
			# toggle button "finish_movement" to show Start movement
			self.finish_movement.setText("Start again")
			Thread(target=self.timed_movement_controller, args=()).start()
		else:
			self.timer_running.clear()
			self.start_stop_timer_button.setStyleSheet("background-color : green")
			# vent actuator and re-initialize the task status (timer starts from idle every time)
			self.serial_data_out_queue.put("1002")
			self.led_label.setPixmap(self.pixmap_idle)
			self.finish_movement.setEnabled(True)
			# adjust slider back at its zero position
			self.slider_timer.setValue(0)

	# Function to send messages to the client
	def timed_movement_controller(self):
		print('started timed exercise mode')
		t0 = time.perf_counter()
		t_interp = 1
		task_duration = 7
		venting_duration = 7
		pause_duration = 3
		self.timer_state = AvatarTaskState.IDLE
		self.timer_for_tasks.set()
		try:
			while self.timer_running.is_set():
				t = time.perf_counter()
			
				# handle temporization of the movements - state machine {IDLE --> FORWARD --> PAUSE --> BACKWARD --> IDLE}
				if self.timer_state == AvatarTaskState.IDLE and self.timer_for_tasks.is_set():
					t_pause = (t - t0)/pause_duration
					# self.task_countdown.setText(str(int(t-t0)))
					self.task_countdown.setText(f"HOLD ON for {int(pause_duration-(t-t0))} s")
					if t_pause > 1:
						self.timer_for_tasks.clear()
						self.timer_state = AvatarTaskState.FORWARD
						t0 = time.perf_counter()
						self.led_label.setPixmap(self.pixmap_green)
						if self.assisted_timer_checkbox.isChecked():
							self.serial_data_out_queue.put("1001")

				if self.timer_state == AvatarTaskState.FORWARD:
					t_interp = (t - t0)/task_duration
					self.task_countdown.setText(str(int(t-t0+1)))
					# adjust slider as further visual feedback
					self.slider_timer.setValue(int(t_interp*100))
					if t_interp > 1:
						t_interp = 1
						self.timer_state = AvatarTaskState.PAUSE
						t0 = time.perf_counter()
						self.led_label.setPixmap(self.pixmap_red)
						if self.assisted_timer_checkbox.isChecked():
							self.serial_data_out_queue.put("1003")

				if self.timer_state == AvatarTaskState.PAUSE:
					t_pause = (t - t0)/pause_duration
					# self.task_countdown.setText(str(int(t-t0)))
					self.task_countdown.setText(f"HOLD ON for {int(pause_duration-(t-t0))} s")
					if t_pause > 1:
						self.timer_state = AvatarTaskState.BACKWARD
						t0 = time.perf_counter()
						self.led_label.setPixmap(self.pixmap_green)
						if self.assisted_timer_checkbox.isChecked():
							self.serial_data_out_queue.put("1002")
							
				if self.timer_state == AvatarTaskState.BACKWARD:
					t_interp = (t - t0)/venting_duration
					self.task_countdown.setText(str(int(t-t0+1)))
					# adjust slider
					self.slider_timer.setValue(100-int(t_interp*100))
					if t_interp > 1:
						self.timer_state = AvatarTaskState.IDLE
						self.timer_for_tasks.set() # so that cycle can begin again
						t_interp = 0
						t0 = time.perf_counter()
						self.led_label.setPixmap(self.pixmap_red)
				# save data
				if self.flag_save_data.is_set(): # if saving data, put data in writer queue (this runs at 200Hz)
					self.timer_state_queue_to_writer.put(int(self.timer_state))
				# Add a small sleep interval to yield control, otherwise gui freezes
				time.sleep(0.001)
		except Exception as e:
			print("Error in handling timer for task temporization")


	#Parte di controllo per l'avatar nel webserver (tramite flask, socketio) - per adesso va solo il biofeedback, ma non c'è la parte di "tutor" in cui l'avatar mostra il movimento
	# -------------
	def onStartServerButtonPressed(self):
		if not self.avatar_running.is_set():
			self.start_stop_avatar_button.setStyleSheet("background-color : red")
			self.avatar_running.set()
			# toggle button "finish_movement" to show Start movement
			self.finish_movement.setText("Start again")
			
			# Start thread
			flask_thread = threading.Thread(target=self.run_flask)
			flask_thread.daemon = True  # Ensure it closes when your main app quits
			flask_thread.start()
			print("server started correctly")
			time.sleep(0.5)
			flask_update_thread = threading.Thread(target=self.send_messages_to_avatar)
			flask_update_thread.daemon = True
			flask_update_thread.start()

	def run_flask(self):
		# This call is blocking, so it must run in its own thread.
		socketio.run(webApp, host='0.0.0.0', port=5000, debug=True, use_reloader=False)
		time.sleep(0.01)
	
	@webApp.route('/')
	def index():
		"""
		Renders the index.html template.
		Make sure 'index.html' is in a 'templates' folder
		in the same directory as this script.
		"""
		return render_template('index.html')
	
	@socketio.on('connect')
	def handle_connect():
		emit('joint_update', joint_data_for_webApp) # send initial data
		print("initialized joint positions")

	# Function to send messages to the client
	def send_messages_to_avatar(self):
		print("sending updated joint values to avatar")
		demo = False	# True when just showing the avatar going up and down with arm
		if demo:
			x = 0
		shoulder, elbow = 0,0
		active_task = 0
		t0 = time.perf_counter()
		t_interp = 1
		task_duration = 5
		venting_duration = 8
		pause_duration = 4
		avatar_state = AvatarTaskState.IDLE
		try:
			while self.avatar_running.is_set():
				t = time.perf_counter()
				if demo:
					x += 1
					shoulder = round(45*math.sin(x*math.pi/180.0),2)
					elbow = round(45*math.sin(x*math.pi/180.0),2)
				else:
					# handle temporization of the movements - state machine {IDLE --> FORWARD --> PAUSE --> BACKWARD --> IDLE}
					if avatar_state == AvatarTaskState.IDLE and self.timer_for_tasks.is_set():
						t_pause = (t - t0)/pause_duration
						# self.task_countdown.setText(str(int(t-t0)))
						self.task_countdown.setText("HOLD ON")
						if t_pause > 1:
							self.timer_for_tasks.clear()
							avatar_state = AvatarTaskState.FORWARD
							t0 = time.perf_counter()
							if self.assisted_task_checkbox.isChecked():
								self.serial_data_out_queue.put("1004")
					if avatar_state == AvatarTaskState.FORWARD:
						t_interp = (t - t0)/task_duration
						self.task_countdown.setText(str(int(t-t0+1)))
						if t_interp > 1:
							t_interp = 1
							avatar_state = AvatarTaskState.PAUSE
							t0 = time.perf_counter()
							if self.assisted_task_checkbox.isChecked():
								self.serial_data_out_queue.put("1006")
					if avatar_state == AvatarTaskState.PAUSE:
						t_pause = (t - t0)/pause_duration
						# self.task_countdown.setText(str(int(t-t0)))
						self.task_countdown.setText("HOLD ON")
						if t_pause > 1:
							avatar_state = AvatarTaskState.BACKWARD
							flip_range_ends = True
							t0 = time.perf_counter()
							if self.assisted_task_checkbox.isChecked():
								self.serial_data_out_queue.put("1005")
					if avatar_state == AvatarTaskState.BACKWARD:
						t_interp = (t - t0)/venting_duration
						self.task_countdown.setText(str(int(t-t0+1)))
						if t_interp > 1:
							avatar_state = AvatarTaskState.IDLE
							flip_range_ends = False
							self.timer_for_tasks.set() # so that cycle can begin again
							t_interp = 0
							t0 = time.perf_counter()

					# get the active checkbox and set the angle ranges of interest
					active_task = [index for index, value in enumerate(self.avatar_task_statuses) if value != 0]
					if len(active_task):
						if active_task[0] == 0:	# rom extension
							shoulder = float(self.avatar_ROM_ext_shoulder.text()) if self.avatar_ROM_ext_shoulder.text() else 0.0
							elbow_start = float(self.avatar_ROM_ext_elbow_from.text()) if self.avatar_ROM_ext_elbow_from.text() else 0.0
							elbow_end = float(self.avatar_ROM_ext_elbow_to.text()) if self.avatar_ROM_ext_elbow_to.text() else 0.0
						elif active_task[0] == 1:	# rom flexion
							shoulder = float(self.avatar_ROM_flex_shoulder.text()) if self.avatar_ROM_flex_shoulder.text() else 0.0
							elbow_start = float(self.avatar_ROM_flex_elbow_from.text()) if self.avatar_ROM_flex_elbow_from.text() else 0.0
							elbow_end = float(self.avatar_ROM_flex_elbow_to.text()) if self.avatar_ROM_flex_elbow_to.text() else 0.0
						elif active_task[0] == 2:	# endurance extension
							shoulder = float(self.avatar_end_ext_shoulder.text()) if self.avatar_end_ext_shoulder.text() else 0.0
							elbow_start = float(self.avatar_end_ext_elbow.text()) if self.avatar_end_ext_elbow.text() else 0.0
							elbow_end = float(self.avatar_end_ext_elbow.text()) if self.avatar_end_ext_elbow.text() else 0.0
						elif active_task[0] == 3:	# endurance flexion
							shoulder = float(self.avatar_end_flex_shoulder.text()) if self.avatar_end_flex_shoulder.text() else 0.0
							elbow_start = float(self.avatar_end_flex_elbow.text()) if self.avatar_end_flex_elbow.text() else 0.0
							elbow_end = float(self.avatar_end_flex_elbow.text()) if self.avatar_end_flex_elbow.text() else 0.0
						# print(f"task: {active_task[0]}\tshoulder: {int(shoulder)}\telbow: {int(elbow)}\tcurrent shoulder: {int(current_sEL)}\tcurrent_elbow: {int(current_eFE)}")
						# straight or flip the angles of the range in elbow motion for the return movement
						if not flip_range_ends:
							elbow = elbow_start + (elbow_end - elbow_start) * t_interp
						else:
							elbow = elbow_end + (elbow_start - elbow_end) * t_interp
					
					# take angle readings from actual subject - sembra andare
					if not self.serial_data_in_queue_to_avatar.empty():
						try:
							values = self.serial_data_in_queue_to_avatar.get_nowait()
							joint_data_for_webApp['torso_fe'] = int(values[0])
							joint_data_for_webApp['torso_torsion'] = int(values[1])
							joint_data_for_webApp['shoulder_elevation'] = int(values[2])
							joint_data_for_webApp['shoulder_azimuth'] = int(values[3])
							joint_data_for_webApp['shoulder_rotation'] = int(values[4])
							joint_data_for_webApp['elbow_flexion'] = int(values[5])
							joint_data_for_webApp['forearm_pron_sup'] = int(values[6])
						except Exception as e:
							print(e)
				# Send the message to the client
				try:
					socketio.emit('joint_update', joint_data_for_webApp)
				except Exception as e:
					print('Problem in data transmission to webApp, check')
				# Add a small sleep interval to yield control, otherwise gui freezes
				time.sleep(0.001)
		except Exception as e:
			print(e)
	# -------------

	def on_checkbox_state_changed(self,state):
		sender = self.sender()
		if state == 2:
			for n, checkbox in enumerate(self.avatar_checkboxes):
				if checkbox != sender:
					checkbox.setChecked(False)
					self.avatar_task_statuses[n] = 0
				else:
					self.avatar_task_statuses[n] = 1

	def send_arm_side_to_feather(self):
		if self.arm_side_left_or_right_slider.value() == 1:	# left side
			self.serial_data_out_queue.put("0102")
		elif self.arm_side_left_or_right_slider.value() == 2:	# right side
			self.serial_data_out_queue.put("0103")

	def custom_torso_fe_mapping(self, value, from_min, from_max, to_min, to_max):
		# Ensure the input value is within the from_min and from_max range
		if from_min == from_max:
			raise ValueError("The input range cannot be zero.")
		
		# Remap the value
		remapped_value = to_min + (to_max - to_min) * ((value - from_min) / (from_max - from_min))
		return remapped_value

	def toggle_endurance_task_checkbox(self):
		if self.endurance_task_checkbox.isChecked():
			# range tra 60 e 100 per facilitare il tracking
			self.ui.shoulder_plot.y_range_controller = LiveAxisRange(fixed_range=[40, 100])
		else:
			# reset range tra -20 e 200
			self.ui.shoulder_plot.y_range_controller = LiveAxisRange(fixed_range=[-20, 200])

	
	
	# --------- Close event --------- #
			
	def closeEvent(self,event):
		self.serial_data_out_queue.put("0000")  # reset arduino when GUI closes
		self.flag_save_data.clear()
		time.sleep(0.3)
		self.thread_killer.set()
		self.lsl_thread_killer.set()
		self.close()
		self.close_all_terminals() # closes all terminal windows
		print('[closed_gui]')

	def close_all_terminals(self):
		os.system("osascript -e 'tell app \"Terminal\" to close every window'")


# --------- Main --------- #
if __name__ == '__main__':

	# Creates "data" folder directory if it does not exists
	data_directory = "../data/"
	if not os.path.isdir(data_directory):
		os.mkdir(data_directory)
		time.sleep(0.1)
	
	# Opens the .xlsx config file
	
	# filename = os.path.abspath(os.path.join(os.path.dirname( __file__ ), '..', 'config.xlsx'))
	# if platform.system() == 'Windows':
	# 	os.system("start EXCEL.EXE " + filename)
	# elif platform.system() == 'Linux':
	# 	subprocess.Popen(["xdg-open", filename])
	# elif platform.system() == 'Darwin':  # For macOS
	# 	subprocess.Popen(["open", filename])
	# else:
	# 	print("Unsupported operating system")

	

	# Start GUI
	app = QApplication(sys.argv)
	app.setStyle("Fusion")
	app.setWindowIcon(QIcon(data_directory + '../misc/icon1.png'))
	w = main_window() 
	w.show()
	sys.exit(app.exec_())