#!/usr/bin/env python3
import serial
import time
import threading
import tkinter as tk
from tkinter import messagebox
from PIL import Image, ImageTk
import cv2
import numpy as np
from tflite_runtime.interpreter import Interpreter
from picamera2 import Picamera2

# --- 1. Serial setup ------------------------------------------------------------
def setup_serial(port='/dev/ttyACM0', baud=9600):
    try:
        ser = serial.Serial(port, baud, timeout=1)
        time.sleep(2)  # allow Arduino to reset
        return ser
    except serial.SerialException as e:
        messagebox.showerror("Serial Error", f"Could not open {port}:\n{e}")
        return None

def send_cmd(cmd):
    if ser and ser.is_open:
        ser.write(cmd.encode())
    else:
        print("Serial not connected")

# --- 2. Load TFLite model -------------------------------------------------------
TFLITE_MODEL = "/home/shiref/Desktop/Robotics Design/Raspberry Pi /weed_detection/model/best_float32.tflite"
interpreter = Interpreter(model_path=TFLITE_MODEL)
interpreter.allocate_tensors()
input_det   = interpreter.get_input_details()[0]
output_dets = interpreter.get_output_details()
inp_index   = input_det["index"]
inp_size    = input_det["shape"][1]
inp_dtype   = input_det["dtype"]
DETECTION_THRESHOLD = 0.8

# --- 3. Camera setup ------------------------------------------------------------
def setup_camera():
    cam = Picamera2()
    preview_config = cam.create_preview_configuration(main={"size": (640, 700)})
    cam.configure(preview_config)
    cam.start()
    return cam

# --- 4. GUI + Inference Loop ---------------------------------------------------
class App:
    def __init__(self, root):
        self.root = root
        root.title("AI-Powered Weed Detection and Robotic Control System")
        # Serial
        global ser
        ser = setup_serial()
        # Camera
        self.cam = setup_camera()

        # Layout frames
        ctrl_frame = tk.Frame(root)
        video_frame = tk.Frame(root)
        ctrl_frame.pack(side="left", fill="y", padx=5, pady=5)
        video_frame.pack(side="right", padx=5, pady=5)

        # Control buttons with press-and-hold behavior
        tk.Label(ctrl_frame, text="Motor Controls", font=("Arial", 10, "bold")).pack(pady=(0, 5))

        directions = [("Forward", 'F'), ("Backward", 'B'), ("Left", 'L'), ("Right", 'R')]
        for label, cmd in directions:
            btn = tk.Button(ctrl_frame, text=label, width=12)
            btn.bind("<ButtonPress>", lambda e, c=cmd: send_cmd(c))
            btn.bind("<ButtonRelease>", lambda e: send_cmd('S'))
            btn.pack(pady=2)

        tk.Button(ctrl_frame, text="Stop", width=12, command=lambda: send_cmd('S')).pack(pady=2)

        
        # Servo moves with descriptive names
        tk.Label(ctrl_frame, text="Arm Controls", font=("Arial", 10, "bold")).pack(pady=(10, 5))
        moves = [
            ("Start Position",        '1'),
            ("Arm Down & Ready",      '2'),
            ("Grab Weed",             '3'),
            ("Move to Box",           '4'),
            ("Drop Weed",             '5'),
            ("Back to Start",         '6'),
        ]
        for label, cmd in moves:
            tk.Button(ctrl_frame, text=label, width=18, command=lambda c=cmd: send_cmd(c)).pack(padx=4, pady=2)


        tk.Label(ctrl_frame, text="Safety", font=("Arial", 10, "bold")).pack(pady=(10, 5))
        self.ultrasonic_on = False
        self.ultrasonic_button = tk.Button(ctrl_frame, text="Activate Safety Sensor", width=18, command=self.toggle_ultrasonic)
        self.ultrasonic_button.pack(pady=5)


        # Video panel
        self.video_label = tk.Label(video_frame)
        self.video_label.pack()

        # Start update loop
        self.update_frame()


    def toggle_ultrasonic(self):
        self.ultrasonic_on = not self.ultrasonic_on
        send_cmd('U')
        new_label = "Deactivate Safety Sensor" if self.ultrasonic_on else "Activate Safety Sensor"
        self.ultrasonic_button.config(text=new_label)

    def update_frame(self):
        # 1. Capture
        frame = self.cam.capture_array()
        if frame is not None:
            # 2. Run detection
            orig = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            h0, w0 = orig.shape[:2]
            rgb = cv2.cvtColor(orig, cv2.COLOR_BGR2RGB)
            inp = cv2.resize(rgb, (inp_size, inp_size)).astype(np.float32) / 255.0
            input_data = np.expand_dims(inp.astype(inp_dtype), axis=0)
            interpreter.set_tensor(inp_index, input_data)
            interpreter.invoke()
            raw = interpreter.get_tensor(output_dets[0]["index"])[0]

            # 3. Draw boxes
            for x1, y1, x2, y2, score, cls in raw:
                if score < DETECTION_THRESHOLD:
                    continue
                x1i, y1i = int(x1 * w0), int(y1 * h0)
                x2i, y2i = int(x2 * w0), int(y2 * h0)
                cv2.rectangle(orig, (x1i, y1i), (x2i, y2i), (0, 255, 0), 2)
                cv2.putText(orig, f"{int(cls)}:{score:.2f}",
                            (x1i, y1i - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 2)

            # 4. Convert for Tkinter
            img = cv2.cvtColor(orig, cv2.COLOR_BGR2RGB)
            img = Image.fromarray(img)
            imgtk = ImageTk.PhotoImage(image=img)
            self.video_label.imgtk = imgtk
            self.video_label.config(image=imgtk)

        # Schedule next frame
        self.root.after(30, self.update_frame)

if __name__ == "__main__":
    root = tk.Tk()
    app = App(root)
    root.mainloop()
