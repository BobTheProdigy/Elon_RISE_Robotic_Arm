import serial # helps send info to arduino over USB/COM port
import time
import keyboard  # pip install keyboard

# --- Configuration ---
PORT = "COM4"        # Your Arduino COM port/usb port used
BAUD = 115200           # Must match Arduino baud rate/frquency
SEND_DELAY = 0.001 # 0.005   # seconds between updates (~200 Hz)

# --- Setup Serial Connection ---
try:
    # ser = serial.Serial(PORT, BAUD, timeout=1)
    ser = serial.Serial(r'\\.\COM4', 115200)
    time.sleep(2)
    print(f"Connected to {PORT} at {BAUD} baud.\n")
except serial.SerialException:
    print("Could not open serial port.")
    exit()

print("Streaming keyboard input... Press ESC to quit.\n")

# Keys you care about
keys_of_interest = ['q', 'a', 'w', 's', 'e', 'd', 'r', 'f', 't', 'g']

try:
    last_send = 0
    prev_message = ""

    while True:
        if keyboard.is_pressed("esc"):
            print("\nExiting...")
            break

        pressed = [k for k in keys_of_interest if keyboard.is_pressed(k)]
        message = ''.join(pressed) # makes message like "qwe" if q, w, e are pressed with the amount based on the time the keys are help

        # Send only if changed or at least every SEND_DELAY
        now = time.time()
        if message != prev_message or (now - last_send) >= SEND_DELAY:
            ser.write((message + "\n").encode()) # Send message with newline
            prev_message = message
            last_send = now

        # Tiny sleep to avoid CPU overload
        time.sleep(0.0001)

except KeyboardInterrupt:
    pass

finally:
    ser.close()
    print("\nSerial connection closed.")