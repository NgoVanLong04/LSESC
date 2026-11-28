from collections import deque
from threading import Lock, Thread, Event
import re
import time

import serial
from serial.tools import list_ports
from flask import Flask, jsonify, render_template, request

app = Flask(__name__)

state_lock = Lock()
serial_lock = Lock()
ser = None
reader_thread = None
reader_stop = Event()

# Store (device_timestamp_ms, speed). Keep a bounded history.
samples = deque(maxlen=1500)
last_error = None
connected_since = None

# Example: I (91025) SPEED: 7930.00
SPEED_RE = re.compile(
    r"I\s*\(\s*(\d+)\s*\)\s*SPEED\s*:\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)"
)


def serial_reader():
    global last_error
    while not reader_stop.is_set():
        with state_lock:
            current = ser

        if current is None:
            break

        try:
            raw = current.readline()
            if not raw:
                continue

            line = raw.decode("utf-8", errors="replace").strip()
            match = SPEED_RE.search(line)
            if match:
                timestamp_ms = int(match.group(1))
                speed = float(match.group(2))
                with state_lock:
                    samples.append({
                        "timestamp_ms": timestamp_ms,
                        "speed": speed,
                        "host_time": time.time()
                    })
        except (serial.SerialException, OSError) as exc:
            with state_lock:
                last_error = str(exc)
            break

    # Do not close the port here; disconnect endpoint owns cleanup.


@app.route("/")
def index():
    return render_template("index.html")


@app.get("/api/ports")
def api_ports():
    ports = [
        {"device": p.device, "description": p.description}
        for p in list_ports.comports()
    ]
    return jsonify(ports)


@app.get("/api/status")
def api_status():
    with state_lock:
        return jsonify({
            "connected": bool(ser and ser.is_open),
            "port": ser.port if ser and ser.is_open else None,
            "error": last_error
        })


@app.post("/api/connect")
def api_connect():
    global ser, reader_thread, last_error, connected_since

    data = request.get_json(silent=True) or {}
    port = str(data.get("port", "")).strip()
    if not port:
        return jsonify(ok=False, error="Chưa chọn COM port"), 400

    try:
        baudrate = int(data.get("baudrate", 115200))
        if baudrate <= 0:
            raise ValueError
    except (TypeError, ValueError):
        return jsonify(ok=False, error="Baudrate không hợp lệ"), 400

    # Stop/close any previous connection first.
    disconnect_serial()

    try:
        new_ser = serial.Serial(
            port=port,
            baudrate=baudrate,       # CDC ignores UART baud timing; pyserial requires a value.
            timeout=0.2,
            write_timeout=1.0
        )
        with state_lock:
            ser = new_ser
            last_error = None
            connected_since = time.time()
            samples.clear()

        reader_stop.clear()
        reader_thread = Thread(target=serial_reader, daemon=True)
        reader_thread.start()
        return jsonify(ok=True, port=port)
    except (serial.SerialException, OSError) as exc:
        with state_lock:
            ser = None
            last_error = str(exc)
        return jsonify(ok=False, error=str(exc)), 500


def disconnect_serial():
    global ser
    reader_stop.set()

    with state_lock:
        old_ser = ser
        ser = None

    if old_ser is not None:
        try:
            if old_ser.is_open:
                old_ser.close()
        except (serial.SerialException, OSError):
            pass


@app.post("/api/disconnect")
def api_disconnect():
    disconnect_serial()
    return jsonify(ok=True)


@app.post("/api/send")
def api_send():
    data = request.get_json(silent=True) or {}
    try:
        value = float(data.get("value"))
    except (TypeError, ValueError):
        return jsonify(ok=False, error="Giá trị không phải số"), 400

    if not (-1.0 <= value <= 1.0):
        return jsonify(ok=False, error="Giá trị phải nằm trong [-1.0, 1.0]"), 400

    with state_lock:
        current = ser

    if current is None or not current.is_open:
        return jsonify(ok=False, error="USB COM chưa kết nối"), 400

    payload = f"{value:.6f}\n".encode("ascii")
    try:
        with serial_lock:
            current.write(payload)
            current.flush()
        return jsonify(ok=True, sent=value, raw=payload.decode("ascii").strip())
    except (serial.SerialException, OSError) as exc:
        with state_lock:
            global last_error
            last_error = str(exc)
        return jsonify(ok=False, error=str(exc)), 500


@app.get("/api/data")
def api_data():
    with state_lock:
        result = list(samples)
    return jsonify(result)


if __name__ == "__main__":
    # Run only on this PC. Do not expose the debug server to an untrusted network.
    app.run(host="127.0.0.1", port=5000, debug=False, threaded=True)
