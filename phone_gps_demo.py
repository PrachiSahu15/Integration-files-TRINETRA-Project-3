import json
import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from vehicle_monitor_integration import EventDetector, Thresholds, SensorData, GPSData, AccelerationData, RotationData

HTML_PAGE = """
<!DOCTYPE html>
<html>
<head>
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Phone Sensor & GPS Demo</title>
    <style>
        body { font-family: Arial, sans-serif; padding: 20px; text-align: center; }
        .btn { padding: 15px 30px; font-size: 18px; background: #007bff; color: white; border: none; border-radius: 5px; margin: 10px; }
        .btn-stop { background: #dc3545; }
        #status { margin-top: 20px; font-weight: bold; }
        .data-box { background: #f8f9fa; padding: 10px; margin-top: 10px; border-radius: 5px; text-align: left; font-family: monospace; }
        .alert { color: #dc3545; font-weight: bold; }
    </style>
</head>
<body>
    <h2>Vehicle Monitor</h2>
    <p>Mount phone in vehicle and click Start.</p>
    <p class="alert" id="ssl-warning"></p>
    <button class="btn" id="startBtn" onclick="start()">Start Sending Data</button>
    <button class="btn btn-stop" id="stopBtn" onclick="stop()" style="display:none;">Stop</button>
    <div id="status">Waiting to start...</div>
    <div class="data-box" id="dataView"></div>

    <script>
        if (window.location.protocol === 'http:' && window.location.hostname !== 'localhost') {
            document.getElementById('ssl-warning').innerText = "Warning: Browsers may block GPS on HTTP. If GPS doesn't work, use the 'Sensor Logger' app approach.";
        }

        let watchId = null;
        let isSending = false;
        let lastGps = null;
        let lastAccel = {x: 0, y: 0, z: 0};
        let lastRot = {alpha: 0, beta: 0, gamma: 0};

        function handleOrientation(event) {
            lastRot = {
                alpha: event.alpha || 0,
                beta: event.beta || 0,
                gamma: event.gamma || 0
            };
        }

        function handleMotion(event) {
            if (event.accelerationIncludingGravity) {
                lastAccel = {
                    x: event.accelerationIncludingGravity.x || 0,
                    y: event.accelerationIncludingGravity.y || 0,
                    z: event.accelerationIncludingGravity.z || 0
                };
            }
        }

        function sendData() {
            if (!isSending) return;
            
            const payload = {
                acceleration: lastAccel,
                rotation: lastRot,
                gps: lastGps,
                timestamp: Date.now()
            };

            fetch('/data', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(payload)
            }).catch(console.error);

            document.getElementById('dataView').innerHTML = 
                `Speed: ${lastGps ? (lastGps.speed * 3.6).toFixed(1) : 0} km/h<br>` +
                `Accel Y: ${lastAccel.y.toFixed(2)} m/s²`;
        }

        function start() {
            if (typeof DeviceMotionEvent !== 'undefined' && typeof DeviceMotionEvent.requestPermission === 'function') {
                DeviceMotionEvent.requestPermission().then(permissionState => {
                    if (permissionState === 'granted') {
                        startSensors();
                    } else {
                        alert("Permission denied for sensors");
                    }
                }).catch(console.error);
            } else {
                startSensors();
            }
        }

        function startSensors() {
            isSending = true;
            document.getElementById('startBtn').style.display = 'none';
            document.getElementById('stopBtn').style.display = 'inline-block';
            document.getElementById('status').innerText = 'Sending data to PC...';

            window.addEventListener('deviceorientation', handleOrientation);
            window.addEventListener('devicemotion', handleMotion);

            if ("geolocation" in navigator) {
                watchId = navigator.geolocation.watchPosition(
                    position => {
                        lastGps = {
                            latitude: position.coords.latitude,
                            longitude: position.coords.longitude,
                            altitude: position.coords.altitude || 0,
                            accuracy: position.coords.accuracy,
                            speed: position.coords.speed || 0,
                            bearing: position.coords.heading || 0
                        };
                    },
                    error => {
                        console.error(error);
                        document.getElementById('status').innerText = 'GPS Error: ' + error.message;
                    },
                    { enableHighAccuracy: true, maximumAge: 0 }
                );
            }

            window.sendInterval = setInterval(sendData, 200);
        }

        function stop() {
            isSending = false;
            document.getElementById('startBtn').style.display = 'inline-block';
            document.getElementById('stopBtn').style.display = 'none';
            document.getElementById('status').innerText = 'Stopped.';
            
            window.removeEventListener('deviceorientation', handleOrientation);
            window.removeEventListener('devicemotion', handleMotion);
            
            if (watchId !== null) navigator.geolocation.clearWatch(watchId);
            clearInterval(window.sendInterval);
        }
    </script>
</body>
</html>
"""

class PhoneDataHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def do_GET(self):
        if self.path == '/':
            self.send_response(200)
            self.send_header('Content-type', 'text/html')
            self.end_headers()
            self.wfile.write(HTML_PAGE.encode('utf-8'))
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        if self.path == '/data':
            content_length = int(self.headers['Content-Length'])
            post_data = self.rfile.read(content_length)
            
            try:
                data = json.loads(post_data.decode('utf-8'))
            except json.JSONDecodeError:
                self.send_response(400)
                self.end_headers()
                return

            if 'payload' in data:
                self.handle_sensor_logger_data(data['payload'])
            else:
                self.handle_web_data(data)
                
            self.send_response(200)
            self.send_header('Content-type', 'application/json')
            self.end_headers()
            self.wfile.write(b'{"status":"success"}')

    def handle_web_data(self, data):
        accel = data.get('acceleration', {'x':0, 'y':0, 'z':0})
        rot = data.get('rotation', {'alpha':0, 'beta':0, 'gamma':0})
        gps_raw = data.get('gps')
        timestamp = data.get('timestamp', 0)
        self.process_sensor_data(accel, rot, gps_raw, timestamp)

    def handle_sensor_logger_data(self, payload):
        accel = {'x': 0, 'y': 0, 'z': 0}
        gps_raw = None
        timestamp = 0
        
        for item in payload:
            if item['name'] == 'accelerometer':
                accel = item['values']
                timestamp = int(item['time'] / 1000000)
            elif item['name'] == 'location':
                gps_raw = item['values']
                timestamp = int(item['time'] / 1000000)
                
        rot = {'alpha': 0, 'beta': 0, 'gamma': 0}
        if accel['y'] != 0 or gps_raw is not None:
             self.process_sensor_data(accel, rot, gps_raw, timestamp)

    def process_sensor_data(self, accel, rot, gps_raw, timestamp):
        sensor_data = SensorData(
            acceleration=AccelerationData(accel.get('x', 0), accel.get('y', 0), accel.get('z', 0)),
            rotation=RotationData(rot.get('alpha', 0), rot.get('beta', 0), rot.get('gamma', 0)),
            timestamp=timestamp
        )
        
        speed_kmh = 0.0
        if gps_raw:
            speed_kmh = gps_raw.get('speed', 0) * 3.6
            sensor_data.gps = GPSData(
                latitude=gps_raw.get('latitude', 0),
                longitude=gps_raw.get('longitude', 0),
                altitude=gps_raw.get('altitude', 0),
                accuracy=gps_raw.get('accuracy', 0),
                speed=speed_kmh,
                bearing=gps_raw.get('bearing', 0),
                timestamp=timestamp
            )
            
        events = detector.detect_events_with_gps(sensor_data, speed_kmh)
        
        print(f"\rSpeed: {speed_kmh:5.1f} km/h | Accel Y: {accel.get('y', 0):5.2f} m/s² | Events: {len(events)}    ", end="")
        for e in events:
            print(f"\n[ALERT] {e.event_type.upper()} ({e.severity}) - Value: {e.value:.2f}")

detector = EventDetector(Thresholds())
PORT = 8000

def get_local_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except:
        return "127.0.0.1"

if __name__ == "__main__":
    ip = get_local_ip()
    server = ThreadingHTTPServer(('0.0.0.0', PORT), PhoneDataHandler)
    print("="*60)
    print("📱 PHONE GPS & SENSOR DEMO SERVER")
    print("="*60)
    print(f"Listening on: http://{ip}:{PORT}")
    print("\nHow to connect:")
    print("OPTION 1 (Sensor Logger App - Highly Recommended):")
    print("  1. Download 'Sensor Logger' app (iOS/Android)")
    print("  2. Go to Settings (gear icon) -> HTTP Push")
    print(f"  3. Set HTTP Push URL to: http://{ip}:{PORT}/data")
    print("  4. Turn ON 'Enable HTTP Push'")
    print("  5. Go to 'Sensors' tab, enable 'Location' and 'Accelerometer'")
    print("  6. Tap 'Start Recording'")
    print("\nOPTION 2 (Web Browser - Limited by browser security):")
    print(f"  Open http://{ip}:{PORT} on your phone's browser")
    print("="*60)
    print("\nWaiting for phone data...")
    
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down server.")
