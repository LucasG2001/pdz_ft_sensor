import time
import threading
from collections import deque
from matplotlib import lines
import matplotlib.pyplot as plt
import matplotlib.animation as animation

from kwsensor import KWSensor, DecodeMode

# --- GLOBAL PLOTTING DATA ---
MAX_POINTS = 1000  # Increased for a longer time horizon (e.g., 5-10 seconds)
t_data = deque(maxlen=MAX_POINTS)
fx_data = deque(maxlen=MAX_POINTS)
fy_data = deque(maxlen=MAX_POINTS)
fz_data = deque(maxlen=MAX_POINTS)
mx_data = deque(maxlen=MAX_POINTS)
my_data = deque(maxlen=MAX_POINTS)
mz_data = deque(maxlen=MAX_POINTS)

# Smoothing Filter (Exponential Moving Average)
# 1.0 = raw data (no smoothing), lower values (e.g. 0.1) = heavier smoothing
SMOOTHING_ALPHA = 0.15
smoothed_forces = [0.0] * 6
is_first_point = True

running = True
sensor = KWSensor(units="N")  # Use "N" for Newtons, "Kg" for raw Kilograms

def sensor_thread_func():
    """
    Background thread that continuously polls the sensor for new data.
    """
    global running
    
    # =========================================================================
    # STEP 1: CONFIGURE CONNECTION HERE
    # =========================================================================
    print("Connecting to sensor...")
    try:
        # -- Example 1: Serial / USB Connection (Default)
        sensor.connect_serial(
            port_name="auto", # Set to "auto", or manually specify like "/dev/ttyUSB0" or "COM6"
            baud_rate=460800,
            decode_mode=DecodeMode.MODE_28_BYTE
        )

        # -- Example 2: UDP Connection
        # Uncomment and modify IPs to match your physical network setup:
        # sensor.connect_udp(
        #     sensor_ip="192.168.1.101", 
        #     local_ip="192.168.1.100", 
        #     sensor_port=5152, 
        #     local_port=8886, 
        #     decode_mode=DecodeMode.MODE_30_BYTE
        # )

        # -- Example 3: TCP Connection
        # sensor.connect_tcp(
        #     sensor_ip="192.168.1.101", 
        #     local_ip="192.168.1.100", 
        #     decode_mode=DecodeMode.MODE_30_BYTE
        # )
        # =========================================================================

        print("Connected!")
        # Zero the sensor for 3 seconds to establish a baseline
        # sensor.zero(duration=3.0)
        
        print("Reading data...")
        start_time = time.time()
        global is_first_point
        
        while running:
            result = sensor.get_current_force_data()
            if result:
                data = result

                # --- STRICT OUTLIER REJECTION ---
                # A single corrupted byte (due to USB UART jitter at high baud rates) will scramble the float exponent.
                # If a corrupted 1e15 spike enters the Moving Average, it permanently ruins the scale,
                # making real physical pushes of "5 kg" mathematically invisible.
                is_outlier = any(abs(val) > 10000 for val in data)
                if is_outlier:
                    continue # Drop the corrupted frame completely
                
                if is_first_point:
                    for i in range(6):
                        smoothed_forces[i] = data[i]
                    is_first_point = False
                else:
                    # Apply Low-Pass Filter to remove sudden random noise
                    for i in range(6):
                        smoothed_forces[i] = (SMOOTHING_ALPHA * data[i]) + ((1.0 - SMOOTHING_ALPHA) * smoothed_forces[i])
                
                # data is [Fx, Fy, Fz, Mx, My, Mz]
                t = time.time() - start_time
                t_data.append(t)
                fx_data.append(smoothed_forces[0])
                fy_data.append(smoothed_forces[1])
                fz_data.append(smoothed_forces[2])
                mx_data.append(smoothed_forces[3])
                my_data.append(smoothed_forces[4])
                mz_data.append(smoothed_forces[5])
                
            # Sleep briefly to avoid 100% CPU, but keep it fast enough to drain the 1KHz sensor buffer
            time.sleep(0.001) 
            
    except Exception as e:
        print(f"Error reading from sensor: {e}")
        running = False


def update_plot(frame, ax1, ax2, lines):
    """
    Function called periodically by Matplotlib to update the plot lines.
    """
    if len(t_data) == 0:
        return lines

    # Update Force Data
    lines[0].set_data(t_data, fx_data)
    lines[1].set_data(t_data, fy_data)
    lines[2].set_data(t_data, fz_data)
    
    # Update Torque/Moment Data
    lines[3].set_data(t_data, mx_data)
    lines[4].set_data(t_data, my_data)
    lines[5].set_data(t_data, mz_data)
    # Dynamically update the X-axis limits to create a scrolling effect
    # This is MUCH faster computationally than calling ax.relim() and ax.autoscale_view()
    t_min, t_max = t_data[0], t_data[-1]
    ax1.set_xlim(t_min, max(t_max, t_min + 0.1))
    ax2.set_xlim(t_min, max(t_max, t_min + 0.1))

    # Only autoscale the Y-axis (which handles the zooming)
    ax1.relim()
    ax1.autoscale_view(scalex=False, scaley=True)
    ax2.relim()
    ax2.autoscale_view(scalex=False, scaley=True)
    ax2.autoscale_view()
    
    return lines

def main():
    global running
    
    # 1. Start the sensor thread
    # Note: Ensure sensor_thread_func handles the 'running' flag to exit its loop
    sensor_thread = threading.Thread(target=sensor_thread_func, daemon=True)
    sensor_thread.start()

    # 2. Setup Matplotlib Figure
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7))
    fig.canvas.manager.set_window_title("KW Sensor Live Data")
    
    # Configure Top Plot (Forces)
    force_unit = "N" if sensor.units == "N" else "Kg"
    ax1.set_title(f"Forces (Fx, Fy, Fz) [{force_unit}]")
    ax1.set_ylabel(f"Force ({force_unit})")
    ax1.grid(True)
    line_fx, = ax1.plot([], [], label="Fx (Red)", color='r')
    line_fy, = ax1.plot([], [], label="Fy (Green)", color='g')
    line_fz, = ax1.plot([], [], label="Fz (Blue)", color='b')
    ax1.legend(loc="upper left")

    # Configure Bottom Plot (Moments/Torques)
    torque_unit = "Nm" if sensor.units == "N" else "Kgm"
    ax2.set_title(f"Moments/Torques (Mx, My, Mz) [{torque_unit}]")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel(f"Torque ({torque_unit})")
    ax2.grid(True)
    line_mx, = ax2.plot([], [], label="Mx (Cyan)", color='c')
    line_my, = ax2.plot([], [], label="My (Magenta)", color='m')
    line_mz, = ax2.plot([], [], label="Mz (Yellow)", color='y')
    ax2.legend(loc="upper left")

    # Group lines for the update function
    lines = [line_fx, line_fy, line_fz, line_mx, line_my, line_mz]

    # 3. Create Animation
    # blit=False is recommended if your update_plot handles axis rescaling
    ani = animation.FuncAnimation(
        fig, 
        update_plot, 
        fargs=(ax1, ax2, lines), 
        interval=33,        # ~30 FPS
        blit=False, 
        cache_frame_data=False
    )

    try:
        # plt.show() blocks execution until the window is closed
        plt.show()
    except KeyboardInterrupt:
        print("\nInterrupted by user...")
    finally:
        # 4. Clean shutdown
        print("Shutting down...")
        running = False
        
        # Give the thread a moment to notice the 'running' flag change
        sensor_thread.join(timeout=1.0)
        
        # Ensure sensor is closed (assuming 'sensor' is global or accessible)
        try:
            sensor.close()
        except NameError:
            pass 

if __name__ == "__main__":
    main()