"""
joystick.py
Flask web server providing a phone-based joystick interface for the Rover 5.

The phone opens http://<pi-ip>:8080 in a browser, which renders an HTML
joystick using nipplejs. Joystick events POST GET /drive?x=...&y=... to
the Pi, where x/y in [-1, 1] are converted to differential drive commands:

    left  = y + x
    right = y - x
    (normalized so |left|, |right| <= 1)

A watchdog thread stops the motors if no command has arrived for 500 ms,
so a disconnected phone or browser tab does not leave the robot running.

Run:    sudo systemctl start pigpiod
        sudo python3 joystick.py
"""

from flask import Flask, request
import pigpio
import threading
import time

# Motor A (left): ENA = PWM, IN1/IN2 = direction
# Motor B (right): ENB = PWM, IN3/IN4 = direction
IN1, IN2, ENA = 22, 23, 12
IN3, IN4, ENB = 25, 24, 13

pi = pigpio.pi()
if not pi.connected:
    exit(1)

# Configure direction pins as outputs, set low.
for pin in (IN1, IN2, IN3, IN4):
    pi.set_mode(pin, pigpio.OUTPUT)
    pi.write(pin, 0)

# Configure PWM at 1 kHz, range 0-255, duty 0.
for en in (ENA, ENB):
    pi.set_mode(en, pigpio.OUTPUT)
    pi.set_PWM_frequency(en, 1000)
    pi.set_PWM_range(en, 255)
    pi.set_PWM_dutycycle(en, 0)

# Watchdog state.
last_cmd_time = time.time()
state_lock = threading.Lock()

# Phone UI: full-screen nipplejs joystick + STOP button. Status text
# shows last left/right values returned by the server so the user can
# see commands going through.
HTML = """<!DOCTYPE html>
<html><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>Rover 5</title>
<script src="https://cdn.jsdelivr.net/npm/nipplejs@0.10.2/dist/nipplejs.min.js"></script>
<style>
html,body{margin:0;height:100%;background:#111;color:#eee;font-family:sans-serif;touch-action:none;overflow:hidden}
#zone{position:absolute;top:0;left:0;width:100%;height:80%}
#bottom{position:absolute;bottom:0;left:0;right:0;height:20%;display:flex;align-items:center;justify-content:space-around}
button{background:#c22;color:#fff;border:0;padding:20px 36px;font-size:22px;border-radius:12px}
#status{font-family:monospace}
</style></head>
<body>
<div id="zone"></div>
<div id="bottom"><div id="status">ready</div><button onclick="send(0,0)">STOP</button></div>
<script>
let lastSend = 0;
function send(x, y){
  const now = Date.now();
  if(now - lastSend < 50) return;  // rate-limit to ~20 Hz
  lastSend = now;
  fetch('/drive?x='+x.toFixed(3)+'&y='+y.toFixed(3))
    .then(r => r.text())
    .then(t => document.getElementById('status').textContent = t);
}
const joy = nipplejs.create({zone: document.getElementById('zone'), mode:'static', position:{left:'50%',top:'50%'}, color:'#6af', size:220});
joy.on('move', (e,d) => { if(d && d.vector) send(d.vector.x, d.vector.y); });
joy.on('end', () => send(0, 0));
</script>
</body></html>"""

app = Flask(__name__)


def drive(en, in1, in2, speed):
    """Drive one motor at signed speed in [-100, +100]."""
    speed = max(-100, min(100, int(speed)))
    pi.write(in1, 1 if speed > 0 else 0)
    pi.write(in2, 1 if speed < 0 else 0)
    pi.set_PWM_dutycycle(en, abs(speed) * 255 // 100)


def stop_all():
    """Idle both motors."""
    drive(ENA, IN1, IN2, 0)
    drive(ENB, IN3, IN4, 0)


def watchdog():
    """Stop motors if no /drive command has arrived for 500 ms.

    This protects against a disconnected phone, closed browser tab, or
    WiFi dropout: the robot fails safe to a halt rather than continuing
    on its last command forever.
    """
    while True:
        time.sleep(0.1)
        with state_lock:
            if time.time() - last_cmd_time > 0.5:
                stop_all()


threading.Thread(target=watchdog, daemon=True).start()


@app.route('/')
def index():
    return HTML


@app.route('/drive')
def handle_drive():
    """Convert (x, y) joystick vector to left/right motor commands."""
    global last_cmd_time
    try:
        x = max(-1.0, min(1.0, float(request.args.get('x', 0))))
        y = max(-1.0, min(1.0, float(request.args.get('y', 0))))
    except ValueError:
        return "bad", 400

    # Differential mixer: y = throttle, x = steering.
    left = y + x
    right = y - x
    # Normalize so neither side saturates while preserving direction.
    m = max(abs(left), abs(right), 1.0)
    left /= m
    right /= m

    drive(ENA, IN1, IN2, left * 100)
    drive(ENB, IN3, IN4, right * 100)

    with state_lock:
        last_cmd_time = time.time()

    return "L=%.2f R=%.2f" % (left, right)


try:
    app.run(host='0.0.0.0', port=8080, threaded=True)
finally:
    stop_all()
    pi.stop()
