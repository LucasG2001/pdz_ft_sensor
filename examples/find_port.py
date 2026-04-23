import sys
import serial.tools.list_ports

def list_available_ports():
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("No serial ports found!")
        return

    print("Available Serial/USB Ports:")
    print("-" * 50)
    for port, desc, hwid in sorted(ports):
        print(f"Port: {port}")
        print(f"Desc: {desc}")
        print(f"HWID: {hwid}")
        print("-" * 50)

if __name__ == '__main__':
    list_available_ports()
