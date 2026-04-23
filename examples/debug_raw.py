import time
import struct
from kwsensor import KWSensor, DecodeMode

def main():
    sensor = KWSensor()
    try:
        sensor.connect_serial(port_name="auto", baud_rate=460800, decode_mode=DecodeMode.MODE_28_BYTE, paras=(1.0, 1.0, 1.0, 1.0, 1.0, 1.0))

        print("Reading raw structs:")
        start = time.time()
        while time.time() - start < 3:
            res = sensor.get_force_data()
            if res:
                data, frame, b = res
                hex_data = [hex(struct.unpack('<I', struct.pack('<f', d))[0]) for d in data]
                print(f"Data: {data} \nHEX: {hex_data}\n---")
            time.sleep(0.005)
    except Exception as e:
        print(f"Error: {e}")
    finally:
        sensor.close()

if __name__ == '__main__':
    main()
