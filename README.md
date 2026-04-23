# KWSensor Python SDK

This package provides a simple, object-oriented Python wrapper around the `kw-c-lib` C SDK, enabling easy interfacing with KW Sensors over Serial, TCP, or UDP. 

By installing this package, you eliminate the need to manually copy `ctypes` scripts and shared `.so`/`.dll` libraries between different projects. The C libraries are bundled internally, making the sensor fully accessible from any Python environment.

---

## Installation

You do not need to copy scripts into your individual projects. Instead, install this package directly into your Python environment. 

Navigate to the `kwsensor_pkg` directory (where `setup.py` is located) and run:

```bash
pip install -e .
```
*(Note: The `-e` flag stands for "editable", meaning any changes you make to the source python files here will immediately apply across all your projects without needing to reinstall).*

---

## Global Usage 

Once installed, you can import and use the sensor from **any directory** or **any project** within that Python environment. 

### Initialization and Units
By default, the SDK outputs raw units from the sensor hardware (which for many models is `Kg` and `Kgm`). The SDK provides an optional unit conversion to SI units (`N` and `Nm`). 
```python
# Raw output (Kg / Kgm)
sensor = KWSensor()  # or KWSensor(units="Kg")

# SI Output (N / Nm) - multiplies raw values by 9.80665
sensor = KWSensor(units="N")
```

### Zeroing
You can establish a new zero-point (tare) for the sensor. This will sample the sensor for a few seconds, calculate the average, and automatically subtract this baseline from all future readings.
```python
# Zeros the sensor by averaging 3 seconds of data
sensor.zero(duration=3.0) 
```

### Quickstart Example (USB / Serial)

```python
import time
from kwsensor import KWSensor, DecodeMode

def main():
    # 1. Initialize the sensor wrapper for Newtons
    sensor = KWSensor(units="N")

    # 2. Configure and connect via USB / Serial
    print("Connecting to sensor...")
    sensor.connect_serial(
        port_name="auto", # Automatically detects COM port! Or use "COM6" / "/dev/ttyUSB0"
        baud_rate=460800,
        decode_mode=DecodeMode.MODE_28_BYTE
    )

    # 3. Tare the sensor
    sensor.zero(duration=3.0)

    # 4. Read data
    t = time.time()
    print("Capturing data...")
    try:
        while time.time() - t < 5.0:
            # get_current_force_data is blocking-safe and returns [Fx, Fy, Fz, Mx, My, Mz]
            forces = sensor.get_current_force_data()
            if forces:
                print(f"Data: {forces}")
            time.sleep(0.01) # Small delay to prevent CPU hogging
    finally:
        # 5. Clean up connection
        sensor.close()
        print("Closed successfully.")


if __name__ == "__main__":
    main()
```

## Included Examples

This package comes with several utility scripts located in the `examples/` directory to help debug and visualize sensor data quickly:

1. `live_plot.py`: 
   Opens a real-time Matplotlib graph showing forces and torques streaming from the sensor. It automatically applies a slight exponential moving average, rejects corrupted data spikes, targets 28-byte formatting by default, sets limits, and zeros out the device on startup.
   ```bash
   python examples/live_plot.py
   ```

2. `debug_raw.py`: 
   Prints out raw bytes and force values at maximum speed to verify bare-metal communication, check alignment, or inspect data corruption. It drops right into the raw C-wrapper `kwGetForceDataF` loop.
   ```bash
   python examples/debug_raw.py
   ```

3. `find_port.py`: 
   A small utility using `pyserial` to probe attached devices, report their OS hardware IDs, permissions, and identify which file path (e.g. `/dev/ttyUSB0`) corresponds to the sensor.
   ```bash
   python examples/find_port.py
   ```

---

## Connection Methods & Parameters

The SDK provides three primary ways to connect to your sensor:

1. `connect_serial(port_name, baud_rate, decode_mode, paras)`
2. `connect_tcp(sensor_ip, local_ip, sensor_port, local_port, decode_mode, paras)`
3. `connect_udp(sensor_ip, local_ip, sensor_port, local_port, decode_mode, paras)`

### Parameter Explanations

#### `decode_mode`
Determines the packet payload format sent by your specific sensor model's firmware.
* `DecodeMode.MODE_28_BYTE`: Standard mode parsing 28 bytes per packet.
* `DecodeMode.MODE_12_BYTE`: High-speed/compressed mode parsing 12-byte packets.
* `DecodeMode.MODE_30_BYTE`: Default extended mode parsing 30 bytes.

#### `paras` (Calibration Parameters)
Expected as a tuple or list of 6 floats (e.g., `(1.0, 1.0, 1.0, 1.0, 1.0, 1.0)`).
* Represents the scaling/calibration coefficients for the 6 degrees of freedom measured by the sensor (Forces: Fx, Fy, Fz; Torques: Mx, My, Mz).
* **Important:** This is primarily required when using `DecodeMode.MODE_12_BYTE`. In the 12-byte mode, the sensor sends raw ADC uncalibrated integers to save bandwidth, and you must multiply them by these `paras` locally. Consult your specific sensor's datasheet or manufacturer for valid parameter values. For standard 30-byte/28-byte modes, the sensor outputs floating point data natively, so this can usually be omitted or set to `None`.

#### Network Parameters (TCP/UDP)
* `sensor_ip`: The static IP address of the sensor hardware.
* `sensor_port`: The port the sensor transmits on (Default `5152`).
* `local_ip`: The IP address of the network interface card (NIC) on your PC that is physically connected to the sensor network.
* `local_port`: The local port to bind and listen to (Default `8886`).

#### Serial Parameters
* `port_name`: System serial port identifier. (e.g., `"COM6"` on Windows, `"/dev/ttyUSB0"` on Linux). Alternatively, you can pass `"auto"` to allow the library to automatically search your connected USB devices and attach to the first valid one.
* `baud_rate`: Default is `460800`.
* `decode_mode`: Same functionality as TCP/UDP modes above. Your sensor's payload length determines this. Common values are `DecodeMode.MODE_28_BYTE` and `DecodeMode.MODE_30_BYTE`.

---

## Best Practices and Known Issues

* **The Spike Problem (Linux):** If you see data corruption resulting in massive numeric spikes, it usually indicates TTY software flow control corruption or buffer accumulation. To bypass OS corruption, the library automatically calls `stty` on linux (`stty -F /dev/ttyUSB0 raw ...`) if the permissions allow it. If you see spikes, run `sudo chmod 666 /dev/ttyUSB0` prior to running your script to make sure the TTY can be shifted into raw mode binary transfer. Also, choose `get_current_force_data()` in time-delayed Python loops rather than polling the non-blocking `get_force_data()` which accumulates buffer data aggressively.

---

## Requirements
* Python >= 3.6
* Windows (amd64) or Linux (amd64/arm64) architectures.
* Underlying C shared libraries (.so / .dll) must exist in the `kwsensor_pkg/kwsensor/lib` folder.
