#!/usr/bin/python3

import csv
import sys
import numpy as np

# select correct read/write files
if sys.argv[2] == '1': 
	filename_w = '/home/debian/compensation/automatic_gravity_comp.csv'
	filename_r = '/home/debian/log/calibration_log1.csv'
elif sys.argv[2] == '2': 
	filename_w = '/home/debian/compensation/automatic_tone_comp.csv'
	filename_r = '/home/debian/log/calibration_log2.csv'
else:
	filename_w = '/home/debian/compensation/automatic_gravity_comp2.csv'
	filename_r = '/home/debian/log/calibration_log2.csv'

# initialize vars
angle, press, press_des = [], [], []

# read csv
data = csv.reader(open(filename_r), delimiter=",")
lines = 0
for row in data:
	lines += 1
	angle.append(float(row[0]))
	press.append(float(row[1]))
	press_des.append(float(row[2]))

# segment data
strt_inf = next(x for x, val in enumerate(press_des) if val > 0.0) -1
stop_inf = next(x for x, val in enumerate(press_des) if val == float(sys.argv[1]))

strt_vnt = next(x for x, val in enumerate(press_des[stop_inf:]) if val < float(sys.argv[1])) + stop_inf -1
stop_vnt = lines-1

# fit 2nd degree polynomial (add a bunch of zeros to force passing by sys.argv[3] = g_compensation_min_elev deg = 0 psi)
x = np.concatenate((angle[strt_inf:stop_inf], float(sys.argv[3])*np.ones((100))))
y = np.concatenate((press[strt_inf:stop_inf], np.zeros((100))))
z_inf = np.polyfit(x, y, 2)

x = np.concatenate((angle[strt_vnt:stop_vnt], float(sys.argv[3])*np.ones((100))))
y = np.concatenate((press[strt_vnt:stop_vnt], np.zeros((100))))
z_vnt = np.polyfit(x, y, 2)

# export to csv
with open(filename_w, mode='w') as file:
	writer = csv.writer(file, delimiter=',')

	writer.writerow([z_inf[0], z_inf[1], z_inf[2], z_vnt[0], z_vnt[1], z_vnt[2],])