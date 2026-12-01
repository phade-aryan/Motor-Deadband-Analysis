import socket
import threading
import msvcrt
import time
from datetime import datetime

ROBOT_IP = "192.168.4.1"
PORT = int(input("Enter robot TCP port: "))
timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
filename = f"deadband_wifi_{timestamp}.csv"
HEADER = ("payload_g,wheel,direction,PWM," "trial_num,sample_num,delta_ms," "delta_count,speed_cps")

sample_count = 0
finished = False
stop_event = threading.Event()

# Keyboard control function

def keyboard_control(client):
    last_go = 0
    while not stop_event.is_set():
        if msvcrt.kbhit():
            key = msvcrt.getwch().lower()
            try:
                if key == " ":
                    now = time.monotonic()
                    if now - last_go >= 0.5:
                        client.sendall(b"G")
                        last_go = now
                        print("\nGO command sent")
                elif key == "s":
                    client.sendall(b"S")
                    print("\nSTOP command sent")
                elif key == "q":
                    client.sendall(b"S")
                    print("\nStop requested. Closing receiver.")
                    stop_event.set()
                    client.shutdown(socket.SHUT_RDWR)
                    break

            except OSError:
                stop_event.set()
                break
        time.sleep(0.02)

# Connect to robot

try:
    with socket.create_connection((ROBOT_IP, PORT), timeout=10) as client:
        client.settimeout(None)
        print("\nConnected to robot")
        print("\n========== ROBOT CONTROL ==========")
        print("SPACE : Start / Next trial")
        print("S     : Stop experiment")
        print("Q     : Stop and quit")
        print("===================================")

        # Start keyboard monitoring

        keyboard_thread = threading.Thread(target=keyboard_control, args=(client,), daemon=True)
        keyboard_thread.start()

        # Receive and save CSV data

        with client.makefile("r", encoding="utf-8") as stream:
            with open(filename, "w", newline="") as file:
                file.write(HEADER + "\n")
                for line in stream:
                    line = line.strip()
                    if not line:
                        continue
                    print(line)
                    if line == "Experiment finished":
                        finished = True
                        break
                    if line == "Experiment aborted":
                        finished = False
                        print("Partial data saved.")
                        break
                    if line == HEADER:
                        continue
                    values = line.split(",")
                    if len(values) == 9:
                        try:
                            float(values[0])
                            if values[1] not in ("left", "right"):
                                continue
                            if values[2] not in ("forward", "reverse"):
                                continue
                            for value in values[3:]:
                                float(value)
                        except ValueError:
                            continue

                        file.write(line + "\n")
                        file.flush()
                        sample_count += 1

except KeyboardInterrupt:
    print("\nRecording stopped manually.")
except OSError as error:
    print("\nConnection closed:", error)

finally:
    stop_event.set()
    print("\n========== EXPERIMENT SUMMARY ==========")
    print("Samples recorded:", sample_count)
    print("Experiment finished:", finished)
    print("Output filename:", filename)
    print("========================================")