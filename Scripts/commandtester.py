import tkinter as tk
import serial
import struct

# --- CONFIG ---
COM_PORT = "COM8"
BAUD_RATE = 115200
DELIM = 0xAA
PACKET_AIM  = 0x11
PACKET_FIRE = 0x22

ser = serial.Serial(COM_PORT, BAUD_RATE, timeout=1)

# --- CRC XOR ---
def crc_xor(data: bytes) -> int:
    crc = 0x00
    for byte in data:
        crc ^= byte
    return crc

def send_packet(type, x_norm, y_norm):
    # Scale to int32 full range
    scale = 2147483647  # 2^31 - 1

    x_int = int(x_norm * scale)
    y_int = int(y_norm * scale)

    # Pack payload (little-endian int32s)
    payload = struct.pack("<ii", x_int, y_int)

    # Compute CRC over payload only
    crc = crc_xor(payload)

    # Construct full packet
    packet = struct.pack("<B", DELIM) + struct.pack("<B", type) + payload# + struct.pack("<B", crc)
    
    print("TX:", " ".join(f"{b:02X}" for b in packet))
    ser.write(packet)

root = tk.Tk()
root.title("Cursor Window")
root.geometry("1280x720")

# --- SPACEBAR HANDLER ---
space_flag = False

def on_space(event):
    global space_flag
    space_flag = True

root.bind("<space>", on_space)

def update():
    # Window position and size (including decorations)
    x0 = root.winfo_rootx()
    y0 = root.winfo_rooty()
    w = root.winfo_width()
    h = root.winfo_height()

    # Cursor position (screen space)
    x = root.winfo_pointerx()
    y = root.winfo_pointery()

    # Normalize
    cx = x0 + w / 2
    cy = y0 + h / 2

    x_norm = (x - cx) / w
    y_norm = (cy - y) / h  # invert Y

    if (x_norm > 0.5):
        x_norm = 0.5
    if (x_norm < -0.5):
        x_norm = -0.5
    if (y_norm > 0.5):
        y_norm = 0.5
    if (y_norm < -0.5):
        y_norm = -0.5

    global space_flag
    if space_flag:
        print("SPACE pressed")
        space_flag = False  # edge-trigger
        send_packet(PACKET_FIRE, 0, 0)
    else:
        send_packet(PACKET_AIM, x_norm, y_norm)

    # Debug display
    msg = f"{x_norm:.5f},{y_norm:.5f}\n"
    label.config(text=msg.strip())

    root.after(10, update)  # ~100 Hz

label = tk.Label(root, text="", font=("Consolas", 14))
label.pack(expand=True)

update()
root.mainloop()