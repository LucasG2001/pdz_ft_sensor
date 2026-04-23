import ctypes
import os
import sys
import time

class LinkMode:
    SERIAL = 0
    TCP = 1
    UDP = 2

class DecodeMode:
    MODE_28_BYTE = 0
    MODE_12_BYTE = 1
    MODE_30_BYTE = 2

class _SensorConfig(ctypes.Structure):  
    _fields_ = [("linkMode",ctypes.c_int),
            ("decodeMode",ctypes.c_int),
            ("paras",ctypes.POINTER(ctypes.c_float)),
            ("sensorIp", ctypes.c_char_p),
            ("sensorPort",ctypes.c_ushort),
            ("localIp", ctypes.c_char_p),
            ("localPort", ctypes.c_ushort),
            ("serialPortName", ctypes.c_char_p),
            ("baudRate", ctypes.c_int),
            ]  
    
    def __init__(self):
        super().__init__()
        self.linkMode = -1
        self.decodeMode = -1
        self.paras = None
        self.sensorIp = None
        self.localIp = None
        self.sensorPort = 5152
        self.localPort = 8886
        self.serialPortName = None
        self.baudRate = 460800

class KWSensor:
    def __init__(self, lib_path=None, units="N"):
        if lib_path is None:
            # Default to bundled paths if not provided
            pkg_dir = os.path.dirname(os.path.abspath(__file__))
            if sys.platform.startswith("win"):
                lib_path = os.path.join(pkg_dir, "lib", "kw-c-libd.dll")
                if sys.version_info >= (3, 8):
                    os.add_dll_directory(os.path.dirname(lib_path))
                self.dll = ctypes.windll.LoadLibrary(lib_path)
            else:
                lib_path = os.path.join(pkg_dir, "lib", "libkw-c-lib.so")
                self.dll = ctypes.cdll.LoadLibrary(lib_path)
        else:
            if sys.platform.startswith("win"):
                self.dll = ctypes.windll.LoadLibrary(lib_path)
            else:
                self.dll = ctypes.cdll.LoadLibrary(lib_path)
        
        self.cfg = _SensorConfig()
        self.sensor_id = 0  # Default sensor id 0
        
        # Unit conversion and baseline tracking
        self.units = units
        self.baseline = [0.0] * 6
        self.conversion_factor = 9.80665 if self.units == "N" else 1.0

    def connect_serial(self, port_name="auto", baud_rate=460800, decode_mode=DecodeMode.MODE_28_BYTE, paras=None):
        """
        Connect to the sensor using a Serial (COM) port.
        
        :param port_name: The serial port name (e.g. "COM6" manually, "/dev/ttyUSB0" on Linux). 
                          If set to "auto" or None, will attempt to auto-detect the first available USB serial port.
        :param baud_rate: Communication baud rate, default 460800.
        :param decode_mode: Data parsing format length. Use DecodeMode.MODE_12_BYTE if your model is configured for it.
        :param paras: A tuple/list of 6 floats (e.g. calibration scales for Fx, Fy, Fz, Mx, My, Mz). 
                      Only required when decode_mode is DecodeMode.MODE_12_BYTE.
        """
        if not port_name or port_name == "auto":
            import serial.tools.list_ports
            ports = list(serial.tools.list_ports.comports())
            if not ports:
                raise RuntimeError("Auto-detect failed: No serial ports found on the system.")
            
            print("--- Available Serial/USB Ports ---")
            for p in ports:
                print(f"[{p.device}] - {p.description}")
            print("----------------------------------")

            # Automatically pick the first port (or specifically look for USB serial)
            usb_ports = [p for p in ports if 'USB' in p.description or 'USB' in p.hwid or 'ACM' in p.device]
            port_name = usb_ports[0].device if usb_ports else ports[0].device
            print(f"Auto-selected sensor on port: {port_name}")

        # [LINUX BUG PATCH] Force raw binary mode on the port to prevent the OS from corrupting float bytes
        if sys.platform.startswith("linux"):
            import subprocess
            try:
                # Add -ixon and -ixoff to strictly disable software flow control which eats 0x11/0x13 bytes
                subprocess.run(["stty", "-F", port_name, "raw", "-ixon", "-ixoff", "-iexten", "-echo", "-echoe", "-echok", "-echoctl", "-echoke", "-onlcr"], check=True)
                print("[DEBUG] Linux TTY patched to RAW binary mode.")
            except Exception as e:
                print(f"[WARNING] Could not apply stty raw patch: {e}")

        self.cfg.linkMode = LinkMode.SERIAL
        self.cfg.decodeMode = decode_mode
        self.cfg.serialPortName = port_name.encode('utf-8')
        self.cfg.baudRate = baud_rate
        if paras and len(paras) == 6:
            self.cfg.paras = (ctypes.c_float * 6)(*paras)
            
        print(f"[DEBUG] Attempting kwSetConfig with linkMode={self.cfg.linkMode}, port={self.cfg.serialPortName}, baud={self.cfg.baudRate}, decode={self.cfg.decodeMode}")    
        return self._apply_config()

    def connect_tcp(self, sensor_ip, local_ip, sensor_port=5152, local_port=8886, decode_mode=DecodeMode.MODE_28_BYTE, paras=None):
        """
        Connect to the sensor using TCP.
        
        :param sensor_ip: IP address of the sensor device.
        :param local_ip: IP address of the local network interface connecting to the sensor.
        :param sensor_port: TCP port on the sensor (default 5152).
        :param local_port: Local TCP port to bind to (default 8886).
        :param decode_mode: Data parsing format length.
        :param paras: 6-float tuple (used primarily for 12-byte decoding mode).
        """
        self.cfg.linkMode = LinkMode.TCP
        self.cfg.decodeMode = decode_mode
        self.cfg.sensorIp = sensor_ip.encode('utf-8')
        self.cfg.sensorPort = sensor_port
        self.cfg.localIp = local_ip.encode('utf-8')
        self.cfg.localPort = local_port
        if paras and len(paras) == 6:
            self.cfg.paras = (ctypes.c_float * 6)(*paras)
        return self._apply_config()
        
    def connect_udp(self, sensor_ip, local_ip, sensor_port=5152, local_port=8886, decode_mode=DecodeMode.MODE_28_BYTE, paras=None):
        """
        Connect to the sensor using UDP.
        
        :param sensor_ip: IP address of the sensor device.
        :param local_ip: IP address of the local network interface connecting to the sensor.
        :param sensor_port: UDP port on the sensor (default 5152).
        :param local_port: Local UDP port to bind to (default 8886).
        :param decode_mode: Data parsing format length.
        :param paras: 6-float tuple (used primarily for 12-byte decoding mode).
        """
        self.cfg.linkMode = LinkMode.UDP
        self.cfg.decodeMode = decode_mode
        self.cfg.sensorIp = sensor_ip.encode('utf-8')
        self.cfg.sensorPort = sensor_port
        self.cfg.localIp = local_ip.encode('utf-8')
        self.cfg.localPort = local_port
        if paras and len(paras) == 6:
            self.cfg.paras = (ctypes.c_float * 6)(*paras)
        return self._apply_config()

    def _apply_config(self):
        ret = self.dll.kwSetConfig(self.sensor_id, ctypes.byref(self.cfg))
        if ret != 0:
            raise RuntimeError(f"kwSetConfig failed with code {ret}")
        ret = self.dll.kwStartCapture(self.sensor_id)
        if ret != 0:
            raise RuntimeError(f"kwStartCapture failed with code {ret}")
        return True

    def get_force_data(self):
        data = (ctypes.c_float * 6)()
        frameNum = ctypes.c_uint64(0)
        totalBytes = ctypes.c_size_t(0) 
        
        ret = self.dll.kwGetForceDataF(self.sensor_id, data, ctypes.byref(frameNum), ctypes.byref(totalBytes))
        if ret == 0:
            forces = [(val - base) * self.conversion_factor for val, base in zip(list(data), self.baseline)]
            return forces, frameNum.value, totalBytes.value
        return None

    def get_current_force_data(self):
        """Blocking-safe version — use this if your loop has sleeps or other blocking calls."""
        data = (ctypes.c_float * 6)()
        ret = self.dll.kwGetCurrentForceData(self.sensor_id, data)
        if ret == 0:
            forces = [(val - base) * self.conversion_factor for val, base in zip(list(data), self.baseline)]
            return forces
        return None

    def zero(self, duration=3.0):
        """
        Zeros the sensor by averaging readings over the specified duration (in seconds).
        It computes a baseline which is automatically subtracted from subsequent readings.
        """
        print(f"[INFO] Zeroing sensor... Please do not touch for {duration} seconds.")
        # Temporarily disable conversion and zero baseline while calibrating
        old_conversion = self.conversion_factor
        self.conversion_factor = 1.0
        self.baseline = [0.0] * 6

        end_time = time.time() + duration
        samples = []
        
        # Flush the buffer or wait a tiny bit to get fresh data
        time.sleep(0.1)
        
        while time.time() < end_time:
            data = self.get_current_force_data()
            if data:
                # Remove outliers here as well
                if not any(abs(val) > 10000 for val in data):
                    samples.append(data)
            time.sleep(0.001)

        if not samples:
            print("[WARNING] Could not collect any data to zero the sensor.")
            self.conversion_factor = old_conversion
            return False

        # Compute average of samples
        n = len(samples)
        new_baseline = [sum(col) / n for col in zip(*samples)]
        self.baseline = new_baseline
        self.conversion_factor = old_conversion
        
        print(f"[INFO] Sensor zeroed using {n} samples.")
        print(f"[INFO] New baseline (raw): {[f'{b:.4f}' for b in new_baseline]}")
        return True

    def close(self):
        self.dll.kwStopCapture(self.sensor_id)
        self.dll.kwResetConfig(self.sensor_id)
