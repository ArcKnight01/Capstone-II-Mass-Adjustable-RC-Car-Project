<h1 align="center">Capstone-II-Mass-Adjustable-RC-Car-Project</h1>

<p align="center">
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3-3776AB" alt="Python 3" /></a>
  <a href="https://www.raspberrypi.com/software/"><img src="https://img.shields.io/badge/Raspberry%20Pi%20OS-4B-C51A4A" alt="Raspberry Pi OS" /></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

**Key Dependencies:** [NumPy](https://numpy.org/), [pandas](https://pandas.pydata.org/), [Matplotlib](https://matplotlib.org/), [pySerial](https://pyserial.readthedocs.io/), [Adafruit CircuitPython BNO055](https://github.com/adafruit/Adafruit_CircuitPython_BNO055), [gpsd](https://gpsd.gitlab.io/gpsd/)

**Documentation:** [Full technical document](https://docs.google.com/document/d/14RuH56wbCEfM_qvJvr-gffSnfkfuiTqH0ljx36ycuP4/edit?usp=sharing) (also [`Technical Document.md`](Technical%20Document.md) / [`Technical Document.pdf`](Technical%20Document.pdf)), [`EKF_Explanation.md`](EKF_Explanation.md), [`config/README.md`](config/README.md)

Control, sensor, logging and analysis code for a Raspberry Pi 4B RC car that estimates its motion from a BNO055 IMU and optional GPS, for Northeastern University's Mass Adjustable RC Car Capstone II project.

## Table of Contents

- [Description](#description)
- [Wiring](#wiring)
- [Hardware Setup](#hardware-setup)
- [Software Architecture](#software-architecture)
- [Dependencies](#dependencies)
- [Quick Start](#quick-start)
- [Usage](#usage)
- [Configuration](#configuration)
- [Authors and Contributors](#authors-and-contributors)
- [License](#license)
## Description

This repository contains the control, sensor, logging, and analysis code for the Northeastern University Mass Adjustable RC Car Capstone II project, advised by Professor Carlos Hidrovo.

Full technical document: https://docs.google.com/document/d/14RuH56wbCEfM_qvJvr-gffSnfkfuiTqH0ljx36ycuP4/edit?usp=sharing

This README is the short, practical setup guide for working in this repository, primarily given a Raspberry Pi that has already been set up. The technical document still is the main entry point to this code, and includes detailed explanation on how to recreate this project from scratch. Implementation using those steps was last tested 4/2026.

The EKF implementation was based on [this](https://github.com/Janudis/Extended-Kalman-Filter-GPS_IMU) repo. Note that this EKF implementation may not be super accurate, given the low accuracy of the GPS hat used. While originally an attempt was made to define a motion model of a race car, this was scrapped given advice from our sponsor and Capstone advisor Professor Carlos Hidrovo, in favor of a pure drone based motion model. These changes have not yet been fully implemented. Odometry only mode currently is preferred and tested.

## Wiring

### Circuit Diagram

![RC car circuit diagram](circuit_image.png)
> Note: The connection between the Raspberry Pi 4B and the Arduino Nano is via the USB port

### Pinout Summary

Rasperry Pi 4B:

| Peripheral | BCM Pin(s) (BCM numbering) | Notes |
|---|---|---|
| BNO055 IMU (I²C) | SDA → 2 · SCL → 3 | Used by `IMU.py` over Pi I²C. |
| Arduino Nano (RC receiver interface) | USB serial (`/dev/ttyUSB0`) | Steering data in NMEA convention received over serial (UART) with a checksum|
| GPS HAT (gpsd input) | UART RX/TX (`/dev/serial0`) | `GPS_System.py` reads from `gpsd`; the GPS device is typically exposed on `serial0`. |

Arduino Nano:

| Peripheral | BCM Pin(s) (BCM numbering) | Notes |
|---|---|---|
| Raspberry Pi 4B| USB serial (`/dev/ttyUSB0`) | Steering data in NMEA convention sent over serial (UART)|
| RC Receiver | D3 | Steering determined by measuring pulse-width of PWM signal sent to steering servo in parallel|

> Note: The active runtime path in this repository primarily depends on I²C (`BNO055`) and serial (`Arduino Nano`, optional `GPS`). Additional GPIO peripherals from legacy code which were used for reference are not part of the default controller loop. 

## Hardware Setup

### RC receiver voltage safety

Before wiring the RC receiver PWM output into the Pi, verify the signal is around `3.3V` max. If the receiver outputs around `6V`, use a voltage divider or level shifting before connecting it to the Raspberry Pi GPIO input. (i.e. `R1 = 2.7 kOhm` and `R2 = 3.3 kOhm` is one example divider for this 6V to 3.3V use case)

### Serial device name

The Arduino Nano usually appears as:

```bash
ls /dev/ttyUSB*
```

In the current code, `RCReceiverNano.py` defaults to `/dev/ttyUSB0`.

### IMU calibration

The IMU code performs an interactive BNO055 calibration sequence. 

- Gyroscope: keep the sensor still
- Magnetometer: move the sensor normally or in figure-eight motion
- Accelerometer: place the sensor in six stable orientations

Instructions will be prompted for calibrating the IMU. 

If the IMU reports poor calibration, the orientation and derived odometry values will not be reliable. If the `sys` calibration status is 0, this means that the IMU has not yet found the north pole, and the orientation values should thus be discarded. When testing, we found that there was a constant acceleration bias after the BNO055's propreitary calibration steps, even when the IMU reported having been fully calibrated. The additional, and optional post calibration step was implemented to correct this. However, given that IMU bias is neither linear or time invariant and has a moving bias which is actually dependent on temperature as well, this calibration is only temporary.

## Software Architecture

- **Operating System:** Raspberry Pi OS (Raspberry Pi 4B); Windows or a laptop for editing, plotting and animation
- **Language:** Python 3
- **Key Libraries:** `numpy`, `pandas`, `matplotlib`, `pyserial`, `adafruit-circuitpython-bno055`, `gps` (gpsd)
- **Runtime Orchestration:** `Controller.py` runs the main loop, reading the IMU, the Arduino Nano and optional GPS, and logging a CSV to `data/`.
### Key Modules

- `Controller.py` is the main runtime loop. It calibrates the IMU on startup, reads steering data from the Arduino Nano, updates odometry, optionally runs the Extended Kalman Filter, and logs a CSV to `data/`. The navigation pipeline is selected at launch with `--mode`.
- `IMU.py` and `Odometry.py` handle the BNO055 IMU and derived motion estimates.
- `ExtendedKalmanFilter.py` and `DynamicsModel.py` implement the EKF sensor fusion pipeline, loaded automatically when `--mode` is `ekf_imu_only` or `ekf_gps_imu`.
- `RCReceiverNano.py` reads `$STEER,...` messages from the Arduino Nano over serial, usually `/dev/ttyUSB0`.
- `GPS_System.py` wraps `gpsd` and exposes the latest GPS fix for the controller.
- `Plotting.py` plots every numeric column in a CSV log.
- `Animate.py` animates recorded telemetry as a 3D trajectory.
- `Arduino Sketches/` contains the Nano firmware used for RC receiver testing and passthrough.

### Data Flow

``` mermaid
%%{init: {'flowchart': {'curve': 'step'}}}%%
flowchart LR
    %% RC Receiver → Servo Motor
    RC[RC Receiver] -->|PWM signal| SERVO[Servo Motor]

    %% RC Receiver → Arduino Nano → Controller
    RC -->|PWM signal| NANO[Arduino Nano]
    NANO -->|"UART (ttyUSB0)"| RCNPY["RCReceiverNano.py"]
    RCNPY --> CTRL["Controller.py"]

    %% IMU → Odometry → Controller
    IMU["BNO055 9DOF IMU"] -->|I2C| IMUPY["IMU.py"]
    IMUPY -->|"linear acceleration & absolute orientation"| MAF["Moving Average Filter"]
    MAF --> ODOM["Odometry.py"]
    ODOM -->|"position & velocity"| CTRL

    %% GPS → Controller
    GPS["Adafruit Ultimate GPS Hat"] --> GPSPY["GPS_System.py"]
    GPSPY -->|"latlon & last fix data"| CTRL

```

### File Structure

<details>
<summary>Show file structure</summary>

```text
Capstone-II-Mass-Adjustable-RC-Car-Project/
├── Arduino Sketches/
│   ├── RCReaderPassthrough.ino
│   └── RCReaderTest.ino
├── config/
│   ├── README.md
│   └── *.yaml
├── data/
│   └── *.csv
├── Not Implemented/
├── Old/
├── Animate.py
├── Controller.py
├── DynamicsModel.py
├── ExtendedKalmanFilter.py
├── GPS_System.py
├── IMU.py
├── Odometry.py
├── Plotting.py
├── RCReceiverNano.py
├── *Filter.py, *_Util.py, and other support modules
├── CITATION.cff
├── EKF_Explanation.md
├── Technical Document.md / .pdf
├── Final Internal Design Review.docx.pdf
├── circuit_image.png
├── reference.md
├── requirements.txt
├── LICENSE
└── README.md
```

</details>

## Dependencies

Python packages from [`requirements.txt`](requirements.txt):

- `numpy`, `pandas`, `matplotlib`, `imageio`, `utm`, `pyserial`, `psutil`, `pynmea2`, `PyYAML`
- Linux / Raspberry Pi only: `gpiozero`, `adafruit-blinka`, `adafruit-circuitpython-bno055`
- `GPS_System.py` needs the `gps` Python module from gpsd, installed from the OS package manager (for example `sudo apt install gpsd gpsd-clients python3-gps`).

## Quick Start

### Windows / laptop workflow

Use this path for editing the code, plotting logged data, and lightweight development. Hardware-facing scripts still need a Raspberry Pi with the attached sensors. Please see the technical document for a more in depth explanation.

1. Install Anaconda to the default location at `%USERPROFILE%\anaconda3`.
2. Create the conda environment expected by the repo:

   ```bash
   conda create -n bwsi python=3.13 anaconda
   conda activate bwsi
   conda install -c conda-forge utm
   pip install -r requirements.txt
   ```

3. Running code
   ```bash
   conda activate bwsi
   python Animate.py data.csv
   ```

### Raspberry Pi / robot workflow

Use this path for IMU, serial receiver, GPS, camera, and GPIO development.

1. Flash Raspberry Pi OS with Raspberry Pi Imager.
2. Set a hostname, enable SSH, and preconfigure Wi-Fi if needed.
   The technical document uses `carpi` as the example hostname.
3. Use your own username and password rather than reusing the example credentials from the original technical document.
4. SSH into the Pi:

   ```bash
   ssh pi@carpi.local
   ```

5. If the host key changed after reflashing:

   ```bash
   ssh-keygen -R carpi.local
   ```

6. Update the system:

   ```bash
   sudo apt update
   sudo apt full-upgrade -y
   ```

7. Enable the interfaces this project uses:

   ```bash
   sudo raspi-config
   ```

   Enable:
   - `SSH`
   - `Camera`
   - `I2C`
   - `Serial Port`

   For the serial prompt inside `raspi-config`, choose:
   - `No` for login shell over serial
   - `Yes` to keep the serial hardware enabled

8. Install base system packages:

   ```bash
   sudo apt install -y python3 python3-pip python3-venv python3-full python3-rpi.gpio gpsd gpsd-clients pigpio
   ```

9. Create and activate a virtual environment in the repo:

   ```bash
   python3 -m venv .venv
   source .venv/bin/activate
   python -m pip install --upgrade pip setuptools
   pip install -r requirements.txt
   ```

10. Install Blinka / CircuitPython support for Raspberry Pi so the BNO055 library can talk to the hardware:

   ```bash
   cd ~
   sudo pip3 install --upgrade adafruit-python-shell --break-system-packages
   wget https://raw.githubusercontent.com/adafruit/Raspberry-Pi-Installer-Scripts/master/raspi-blinka.py
   sudo python3 raspi-blinka.py
   sudo reboot
   ls /dev/i2c* /dev/spi*
   ```

11. If you plan to use `GPS_System.py`, also install the Python gpsd client that provides `from gps import gps`, then configure `/etc/default/gpsd` and verify the receiver with:

   ```bash
   # /etc/default/gpsd
   DEVICES="/dev/serial0"
   GPSD_OPTIONS="-n"
   USBAUTO="true"

   sudo reboot
   cgps
   gpsmon
   sudo ppstest /dev/pps0
   ```

## Usage

### Controller.py — main telemetry loop

Run on the Pi after the IMU, Arduino Nano, and optional GPS hardware are connected:

```bash
source .venv/bin/activate
python Controller.py [FILENAME] [--verbose | --no-verbose] [--mode MODE] [OPTIONS]
```

| Argument | Default | Description |
|---|---|---|
| `FILENAME` | `data` | Base name for CSV output written to `data/` |
| `--verbose` / `--no-verbose` | on | Toggle console output each loop |
| `--mode MODE` | `odometry_only` | Navigation pipeline — see table below |
| `--post-calib` | off | Run stationary IMU post-calibration pass after startup |
| `--post-calib-samples N` | 256 | Samples collected during post-calibration |
| `--post-calib-period SEC` | 0.02 | Seconds between post-calibration samples |
| `--post-calib-gravity` / `--no-post-calib-gravity` | on | Split accel/gravity mismatch during post-calibration |
| `--filter-gyro` | off | Moving-average filter on gyroscope readings |
| `--gyro-window N` | 3 | Gyro moving-average window size |
| `--filter-linear-accel` / `--no-filter-linear-accel` | on | Moving-average filter on linear acceleration |
| `--linear-accel-window N` | 3 | Linear-accel moving-average window size |
| `--low-pass` / `--no-low-pass` | on | First-order low-pass filter on linear acceleration |
| `--low-pass-cutoff HZ` | 2.0 | Low-pass cutoff frequency for linear acceleration |
| `--orientation-low-pass` / `--no-orientation-low-pass` | on | Angle-aware low-pass filter on IMU Euler orientation |
| `--orientation-low-pass-cutoff HZ` | 2.0 | Low-pass cutoff frequency for IMU orientation |

**Navigation modes** (`--mode`):

| Mode | Description |
|---|---|
| `odometry_only` | Pure IMU dead reckoning. No EKF. Baseline for comparison. |
| `ekf_imu_only` | EKF with IMU only — no GPS. Indoor-safe; initialises immediately from BNO055 orientation. |
| `ekf_gps_imu` | Full EKF fusing IMU + GPS. Waits for first GPS fix to set origin. Outdoor use. |

See [the EKF correction record](EKF_Review.md) for the active model and limitations. In GPS mode the enabled controller starts the gpsd reader. Fixes require synchronized UTC and an age of 0–2 seconds. Each timestamp is used once, with velocity gated at 0.2 m/s.

Odometry always runs regardless of mode, so both dead-reckoning and EKF columns appear in every CSV. EKF columns are empty strings when the EKF is not active.

**Examples:**

```bash
# Defaults: odometry_only, verbose on, writes data/data.csv
python Controller.py

# Named session with IMU-only EKF
python Controller.py session_01 --mode ekf_imu_only

# Outdoor GPS+IMU session with tighter filter cutoffs
python Controller.py outdoor_01 --mode ekf_gps_imu --low-pass-cutoff 1.5 --orientation-low-pass-cutoff 1.5

# Disable linear-accel low-pass, enable gyro filter with larger window
python Controller.py raw_test --no-low-pass --filter-gyro --gyro-window 5
```

### Plotting.py — plot a logged CSV

```bash
python Plotting.py [CSV_FILE] [--no-show]
```

| Argument | Default | Description |
|---|---|---|
| `CSV_FILE` | `data/data.csv` | CSV file to plot |
| `--no-show` | off | Build plots without opening an interactive window |

```bash
python Plotting.py                              # plots data/data.csv
python Plotting.py data/session_01.csv         # named run
python Plotting.py data/session_01.csv --no-show  # headless
```

The script accepts either `time` or `runtime` as the time axis column.

### Animate.py — 3D trajectory animation

```bash
python Animate.py [CSV_FILE] [OPTIONS]
```

| Argument | Default | Description |
|---|---|---|
| `CSV_FILE` | `simulated_data.csv` or `data.csv` | Bare filenames resolve inside `data/` |
| `--interval MS` | 80 | Milliseconds between animation frames |
| `--step N` | 1 | Samples to skip between frames (speeds up long runs) |
| `--trail N` | 250 | Number of prior samples visible in the position trail |
| `--save PATH` | — | Save animation to file (`output.gif`, `output.mp4`, etc.) |
| `--fps N` | 15 | Frames per second when saving |
| `--no-show` | off | Build figure without opening an interactive window |
| `--steering-sign` | `negative-left` | Sign convention for logged steering (`negative-left` or `positive-left`) |

```bash
python Animate.py                                      # animates default CSV
python Animate.py session_01.csv --step 2             # faster playback
python Animate.py session_01.csv --save output.gif    # save as GIF
```

### RCReceiverNano.py — read steering data from Arduino Nano

```bash
python RCReceiverNano.py [WARMUP_SECONDS] [FLUSH_BUFFER]
```

| Argument | Default | Description |
|---|---|---|
| `WARMUP_SECONDS` | 0 | Seconds to wait before reading (useful while the transmitter arms) |
| `FLUSH_BUFFER` | `False` | Flush stale serial bytes before reading (`True`/`False`) |

```bash
python RCReceiverNano.py          # read immediately
python RCReceiverNano.py 3 True   # wait 3 s, flush buffer, then read
```

### Hardware bring-up (no arguments)

Run directly on the Pi while bringing hardware online:

```bash
python IMU.py        # calibrate and read BNO055
python Odometry.py   # IMU-based dead reckoning
python GPS_System.py # connect to gpsd and read GPS fixes
```
> Note: See bottom of python scripts for using system arguments.

## Configuration

- [`config/`](config/): YAML configuration split by concern (`frames`, `vehicle`, `sensors`, `controller`, `dynamics`, `ekf`, `animation`); see [`config/README.md`](config/README.md).

## Authors and Contributors

- Aidan Carrier (see [`CITATION.cff`](CITATION.cff))
- Advisor and sponsor: Professor Carlos Hidrovo

## License

Released under the MIT License. See [`LICENSE`](LICENSE).
