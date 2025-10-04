import cv2
import numpy as np
from tflite_runtime.interpreter import Interpreter
from picamera2 import Picamera2

# --- 1. Load and prepare the TFLite model --------------------------------------
TFLITE_MODEL = "/home/shiref/Desktop/Robotics Design/weed_detection/model/best_float32.tflite"
interpreter = Interpreter(model_path=TFLITE_MODEL)
interpreter.allocate_tensors()

input_det  = interpreter.get_input_details()[0]
output_dets = interpreter.get_output_details()

inp_index = input_det["index"]
inp_size  = input_det["shape"][1]
inp_dtype = input_det["dtype"]

# --- 2. Camera setup ------------------------------------------------------------
def setup_camera():
    picam2 = Picamera2()
    picam2.configure(picam2.create_preview_configuration(main={"size": (800, 600)}))
    picam2.start()
    return picam2

# --- 3. Live capture + inference loop ------------------------------------------
def live_detection(camera):
    print("Starting live weed detection. Press 'q' to quit, 'k' to save a frame.")
    frame_count = 0

    while True:
        frame = camera.capture_array()
        if frame is None:
            continue

        # Convert to BGR for drawing, and to RGB for model
        orig = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        h0, w0 = orig.shape[:2]
        rgb = cv2.cvtColor(orig, cv2.COLOR_BGR2RGB)

        # Preprocess
        resized = cv2.resize(rgb, (inp_size, inp_size)).astype(np.float32) / 255.0
        input_data = np.expand_dims(resized.astype(inp_dtype), axis=0)

        # Inference
        interpreter.set_tensor(inp_index, input_data)
        interpreter.invoke()
        raw = interpreter.get_tensor(output_dets[0]["index"])[0]  # shape (N,6)

        # Decode & draw
        threshold = 0.8
        for x1, y1, x2, y2, score, cls in raw:
            if score < threshold:
                continue
            x1i, y1i = int(x1 * w0), int(y1 * h0)
            x2i, y2i = int(x2 * w0), int(y2 * h0)

            cv2.rectangle(orig, (x1i, y1i), (x2i, y2i), (0, 255, 0), 2)
            cv2.putText(orig,
                        f"{int(cls)}:{score:.2f}",
                        (x1i, y1i - 10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        2)

        # Display
        cv2.imshow("Weed Detection", orig)
        key = cv2.waitKey(1) & 0xFF

        if key == ord('q'):
            break
        elif key == ord('k'):
            out_path = f"/home/shiref/Desktop/Robotics Design/weed_detection/{frame_count}_annotated.jpg"
            cv2.imwrite(out_path, orig)
            print(f"Saved annotated frame {frame_count}")
            frame_count += 1

    cv2.destroyAllWindows()
    camera.stop()

if __name__ == "__main__":
    cam = setup_camera()
    live_detection(cam)
