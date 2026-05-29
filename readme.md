# Soft Wearable Robot

## 1  Quick start

```bash
pip install pyqt5 pyqtgraph pglive numpy openpyxl pylsl flask flask‑socketio tabulate
python gui.py
```

> `config.cav`: edit your default parameters there.

### Typical workflow

1. **Connect** → choose a COM port from the *Connect to…* menu (auto‑populated).
   The GUI starts all worker threads and resets the Arduino (`0000`).
2. Use the top‑bar **Tasks / Sensors / Settings** menus or side buttons to start
   automatic modes, calibrations, or custom pressure/threshold settings.
3. Press **Save** to begin a CSV recording (red border) 
4. Press **Stop** to finish recording – files appear in `../data/`.
5. Quit with `Ctrl + Q` (Arduino is set to idle, all threads shut down).

---

## 2  Major threads & queues

```
┌───────── serial_port_handler ─────────┐   200 Hz
│  • read binary packets                │──▶ plot / GUI queues
│  • write queued commands              │──▶ writer queue
└────────────────────────────────────────┘
          ▲               
          │               

┌──────────── data_plotter ────────────┐
│  drains plot queue → LiveLinePlot    │
└──────────────────────────────────────┘

┌──────────── data_writer ────────────┐
│  drains writer queue → CSV          │
│  handles GC‑calibration file        │
└──────────────────────────────────────┘
```

Queues (`queue.Queue(maxsize=…)`) decouple timing and keep the GUI fluid.

---

## 3  Serial packet layout

*Binary frame* (`<LLfffffffffffiiiiiiifffiiiii?f??ffffffffffffiiiiiiiiiiiifff`)
\= 227 bytes

| Type     | Count | Notes                                           |
| -------- | ----- | ----------------------------------------------- |
| `uint32` | 2     | `time`, `delta`                                 |
| `float`  | 11    | torso & arm kinematics, pressures               |
| `int32`  | 18    | system states, pumps, valves, task flags        |
| `bool`   | 1     | `gc_calibrating`                                |
| `float`  | 29    | IMU quaternions, calibration scores, battery, … |

Full variable list in `VAR_NAMES` constant.

---

## 6  File outputs

| File                           | When                  | Contents                                     |
| ------------------------------ | --------------------- | -------------------------------------------- |
| `YYYYMMDD_HHMMSS_<name>.csv`   | on *Save*             | 59‑column sensor log (+ task timer) @200 Hz  |
| `…_config.csv`                 | same moment           | snapshot of parameter sheet used for the run |
| `*_calibration_log.csv`        | during GC calibration | `sEL, pmeas1, pref` time series              |
| `*_calibration_parameters.csv` | after fit             | 6 polynomial coefficients (inflate / vent)   |

---
