"""
Vehicle Monitoring System - Python Integration Module
Integrates with drive-sense-buddy TypeScript application
Includes: Sensor simulation, Event detection, Remote monitoring, API client
"""

import json
import time
import math
import threading
from dataclasses import dataclass, asdict
from datetime import datetime, timezone
from typing import Optional, List, Dict, Tuple, Callable
from enum import Enum
from collections import deque
import unittest

# Optional: requests for API client
try:
    import requests
    HAS_REQUESTS = True
except ImportError:
    HAS_REQUESTS = False


# ============================================================================
# DATA MODELS & ENUMS
# ============================================================================

class EventType(Enum):
    """Event types detected by the monitoring system"""
    SUDDEN_ACCELERATION = "sudden_acceleration"
    SUDDEN_BRAKE = "sudden_brake"
    INSTABILITY = "instability"
    OVERSPEED = "overspeed"


class Severity(Enum):
    """Event severity levels"""
    LOW = "low"
    MEDIUM = "medium"
    HIGH = "high"


@dataclass
class AccelerationData:
    """3D acceleration vector"""
    x: float
    y: float
    z: float

    def to_dict(self) -> Dict:
        return {"x": self.x, "y": self.y, "z": self.z}


@dataclass
class RotationData:
    """3D rotation/orientation data"""
    alpha: float  # Z axis rotation
    beta: float   # X axis rotation
    gamma: float  # Y axis rotation

    def to_dict(self) -> Dict:
        return {"alpha": self.alpha, "beta": self.beta, "gamma": self.gamma}


@dataclass
class GPSData:
    """GPS location and speed data from mobile device"""
    latitude: float      # in degrees
    longitude: float     # in degrees
    altitude: float      # in meters
    accuracy: float      # GPS accuracy in meters
    speed: float         # Speed in km/h (calculated from GPS)
    bearing: float       # Direction in degrees (0-360)
    timestamp: int       # Unix timestamp in milliseconds

    def to_dict(self) -> Dict:
        return {
            "latitude": self.latitude,
            "longitude": self.longitude,
            "altitude": self.altitude,
            "accuracy": self.accuracy,
            "speed": self.speed,
            "bearing": self.bearing,
            "timestamp": self.timestamp
        }


@dataclass
class SensorData:
    """Raw sensor data from device"""
    acceleration: AccelerationData
    rotation: RotationData
    timestamp: int
    gps: Optional['GPSData'] = None  # Optional GPS data

    def to_dict(self) -> Dict:
        data = {
            "acceleration": self.acceleration.to_dict(),
            "rotation": self.rotation.to_dict(),
            "timestamp": self.timestamp
        }
        if self.gps:
            data["gps"] = self.gps.to_dict()
        return data


@dataclass
class DetectedEvent:
    """Event detected from sensor analysis"""
    module: str
    event_type: str
    severity: str
    value: float
    timestamp: str

    def to_dict(self) -> Dict:
        return asdict(self)


@dataclass
class Thresholds:
    """Dynamic thresholds for event detection"""
    acceleration_low: float = 8.0
    acceleration_medium: float = 12.0
    acceleration_high: float = 18.0
    
    brake_low: float = -8.0
    brake_medium: float = -12.0
    brake_high: float = -18.0
    
    tilt_low: float = 30.0
    tilt_medium: float = 50.0
    tilt_high: float = 70.0
    
    overspeed_low: float = 120.0
    overspeed_medium: float = 140.0
    overspeed_high: float = 160.0

    def to_dict(self) -> Dict:
        return asdict(self)


# ============================================================================
# SENSOR SIMULATOR
# ============================================================================

class SensorSimulator:
    """
    Simulates realistic vehicle sensor data.
    Generates acceleration and rotation data with driving patterns.
    """

    def __init__(self, seed: int = 42):
        self.t = 0.0
        self.seed = seed
        self.gravity = 9.81

    def generate_sensor_data(self, delta_t: float = 0.1) -> SensorData:
        """
        Generate simulated sensor data with driving patterns
        
        Args:
            delta_t: Time step in seconds
            
        Returns:
            SensorData with simulated acceleration and rotation
        """
        self.t += delta_t

        # Add realistic driving patterns
        bump_chance = 0.08
        bump = (hash(int(self.t * 1000)) % 100) / 100.0 > bump_chance

        # Simulate acceleration (with bumps)
        accel_x = round(math.sin(self.t * 2) * 1.5 + (hash(int(self.t)) % 50 - 25) * 0.01, 2)
        accel_y = round(math.cos(self.t) * 2 + (25 if bump else 0) * 0.3, 2)
        accel_z = round(self.gravity + math.sin(self.t * 3) * 0.5, 2)

        # Simulate rotation/tilt
        rot_alpha = round((self.t * 10) % 360, 2)
        rot_beta = round(math.sin(self.t * 0.5) * 15 + (hash(int(self.t)) % 100 - 50) * 0.01, 2)
        rot_gamma = round(math.cos(self.t * 0.7) * 10 + (hash(int(self.t)) % 100 - 50) * 0.005, 2)

        return SensorData(
            acceleration=AccelerationData(accel_x, accel_y, accel_z),
            rotation=RotationData(rot_alpha, rot_beta, rot_gamma),
            timestamp=int(time.time() * 1000)
        )

    def generate_harsh_acceleration(self) -> SensorData:
        """Generate sensor data for sudden acceleration event"""
        return SensorData(
            acceleration=AccelerationData(0.5, 20.0, 9.81),
            rotation=RotationData(0, 5.0, 2.0),
            timestamp=int(time.time() * 1000)
        )

    def generate_harsh_braking(self) -> SensorData:
        """Generate sensor data for sudden braking event"""
        return SensorData(
            acceleration=AccelerationData(0.5, -22.0, 9.81),
            rotation=RotationData(0, -3.0, 1.0),
            timestamp=int(time.time() * 1000)
        )

    def generate_sharp_turn(self) -> SensorData:
        """Generate sensor data for sharp turn/instability event"""
        return SensorData(
            acceleration=AccelerationData(15.0, 2.0, 9.81),
            rotation=RotationData(0, 65.0, 75.0),
            timestamp=int(time.time() * 1000)
        )


# ============================================================================
# GPS SIMULATOR & CALCULATOR
# ============================================================================

class GPSCalculator:
    """Calculate speed and distance from GPS coordinates"""
    
    EARTH_RADIUS_KM = 6371.0  # Earth radius in kilometers
    
    def __init__(self):
        self.last_gps: Optional[GPSData] = None
        self.speed_kmh = 0.0
    
    def haversine_distance(self, lat1: float, lon1: float, 
                          lat2: float, lon2: float) -> float:
        """Calculate distance between two coordinates using Haversine formula"""
        lat1_rad = math.radians(lat1)
        lon1_rad = math.radians(lon1)
        lat2_rad = math.radians(lat2)
        lon2_rad = math.radians(lon2)
        
        dlat = lat2_rad - lat1_rad
        dlon = lon2_rad - lon1_rad
        
        a = math.sin(dlat / 2) ** 2 + math.cos(lat1_rad) * math.cos(lat2_rad) * math.sin(dlon / 2) ** 2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
        
        return self.EARTH_RADIUS_KM * c
    
    def update_gps(self, gps_data: GPSData) -> float:
        """Update GPS position and calculate speed"""
        if self.last_gps is not None:
            distance_km = self.haversine_distance(
                self.last_gps.latitude, self.last_gps.longitude,
                gps_data.latitude, gps_data.longitude
            )
            time_diff_ms = gps_data.timestamp - self.last_gps.timestamp
            time_diff_hours = time_diff_ms / (1000 * 3600)
            
            if time_diff_hours > 0:
                self.speed_kmh = distance_km / time_diff_hours
            else:
                self.speed_kmh = 0.0
        else:
            self.speed_kmh = 0.0
        
        self.last_gps = gps_data
        return round(self.speed_kmh, 1)


class GPSSimulator:
    """Generate realistic GPS coordinates and speed data"""
    
    def __init__(self, start_lat: float = 37.7749, start_lon: float = -122.4194):
        """Initialize with starting coordinates (default: San Francisco)"""
        self.latitude = start_lat
        self.longitude = start_lon
        self.altitude = 10.0
        self.bearing = 45.0
        self.t = 0.0
    
    def generate_gps_data(self, delta_t: float = 0.1) -> GPSData:
        """Generate realistic GPS data with movement pattern"""
        self.t += delta_t
        
        speed_variation = math.sin(self.t * 0.5) * 0.00005 + 0.00003
        bearing_variation = math.sin(self.t * 0.3) * 5
        
        self.bearing = (self.bearing + bearing_variation) % 360
        bearing_rad = math.radians(self.bearing)
        
        self.latitude += speed_variation * math.cos(bearing_rad)
        self.longitude += speed_variation * math.sin(bearing_rad)
        self.altitude += math.sin(self.t * 0.7) * 0.1
        
        return GPSData(
            latitude=round(self.latitude, 6),
            longitude=round(self.longitude, 6),
            altitude=round(self.altitude, 1),
            accuracy=5.0,
            speed=0.0,
            bearing=round(self.bearing, 1),
            timestamp=int(time.time() * 1000)
        )
    
    def generate_fast_movement(self) -> GPSData:
        """Generate GPS data for fast movement"""
        self.t += 0.5
        bearing_rad = math.radians(self.bearing)
        self.latitude += 0.0002 * math.cos(bearing_rad)
        self.longitude += 0.0002 * math.sin(bearing_rad)
        
        return GPSData(
            latitude=round(self.latitude, 6),
            longitude=round(self.longitude, 6),
            altitude=round(self.altitude, 1),
            accuracy=3.0,
            speed=0.0,
            bearing=round(self.bearing, 1),
            timestamp=int(time.time() * 1000)
        )


# ============================================================================
# EVENT DETECTOR
# ============================================================================

class EventDetector:
    """
    Detects vehicle driving events from sensor data
    Implements the same detection logic as TypeScript version
    """

    def __init__(self, thresholds: Optional[Thresholds] = None):
        self.thresholds = thresholds or Thresholds()
        self.last_accel_y = 0.0
        self.simulated_speed = 0.0
        self.event_buffer = deque(maxlen=1000)  # Keep last 1000 events

    def set_thresholds(self, thresholds: Thresholds):
        """Update detection thresholds"""
        self.thresholds = thresholds

    def detect_events(self, sensor_data: SensorData) -> List[DetectedEvent]:
        """
        Detect events from sensor data
        
        Args:
            sensor_data: Raw sensor data
            
        Returns:
            List of detected events
        """
        events: List[DetectedEvent] = []
        now = datetime.now(timezone.utc).isoformat()
        
        accel = sensor_data.acceleration
        rotation = sensor_data.rotation
        delta_y = accel.y - self.last_accel_y

        # Detect sudden acceleration
        if delta_y > self.thresholds.acceleration_high:
            events.append(self._create_event(
                EventType.SUDDEN_ACCELERATION, Severity.HIGH, delta_y, now
            ))
        elif delta_y > self.thresholds.acceleration_medium:
            events.append(self._create_event(
                EventType.SUDDEN_ACCELERATION, Severity.MEDIUM, delta_y, now
            ))
        elif delta_y > self.thresholds.acceleration_low:
            events.append(self._create_event(
                EventType.SUDDEN_ACCELERATION, Severity.LOW, delta_y, now
            ))

        # Detect sudden braking
        if delta_y < self.thresholds.brake_high:
            events.append(self._create_event(
                EventType.SUDDEN_BRAKE, Severity.HIGH, delta_y, now
            ))
        elif delta_y < self.thresholds.brake_medium:
            events.append(self._create_event(
                EventType.SUDDEN_BRAKE, Severity.MEDIUM, delta_y, now
            ))
        elif delta_y < self.thresholds.brake_low:
            events.append(self._create_event(
                EventType.SUDDEN_BRAKE, Severity.LOW, delta_y, now
            ))

        # Detect instability (excessive tilt)
        tilt = max(abs(rotation.beta), abs(rotation.gamma))
        if tilt > self.thresholds.tilt_high:
            events.append(self._create_event(
                EventType.INSTABILITY, Severity.HIGH, tilt, now
            ))
        elif tilt > self.thresholds.tilt_medium:
            events.append(self._create_event(
                EventType.INSTABILITY, Severity.MEDIUM, tilt, now
            ))
        elif tilt > self.thresholds.tilt_low:
            events.append(self._create_event(
                EventType.INSTABILITY, Severity.LOW, tilt, now
            ))

        # Detect overspeed
        self.simulated_speed += delta_y * 0.1
        self.simulated_speed = max(0, min(self.simulated_speed, 200))

        if self.simulated_speed > self.thresholds.overspeed_high:
            events.append(self._create_event(
                EventType.OVERSPEED, Severity.HIGH, self.simulated_speed, now
            ))
        elif self.simulated_speed > self.thresholds.overspeed_medium:
            events.append(self._create_event(
                EventType.OVERSPEED, Severity.MEDIUM, self.simulated_speed, now
            ))
        elif self.simulated_speed > self.thresholds.overspeed_low:
            events.append(self._create_event(
                EventType.OVERSPEED, Severity.LOW, self.simulated_speed, now
            ))

        self.last_accel_y = accel.y

        # Store in buffer
        for event in events:
            self.event_buffer.append(event)

        return events

    def get_speed(self) -> float:
        """Get current simulated speed"""
        return round(self.simulated_speed, 1)

    def reset(self):
        """Reset detection state"""
        self.last_accel_y = 0.0
        self.simulated_speed = 0.0
        self.event_buffer.clear()

    def get_event_log(self) -> List[DetectedEvent]:
        """Get all detected events"""
        return list(self.event_buffer)

    def _create_event(self, event_type: EventType, severity: Severity, 
                     value: float, timestamp: str) -> DetectedEvent:
        """Helper to create DetectedEvent"""
        return DetectedEvent(
            module="vehicle_monitoring",
            event_type=event_type.value,
            severity=severity.value,
            value=round(value, 2),
            timestamp=timestamp
        )

    def detect_events_with_gps(self, sensor_data: SensorData, gps_speed: float) -> List[DetectedEvent]:
        """Detect events using both sensor data and GPS speed"""
        events: List[DetectedEvent] = []
        now = datetime.now(timezone.utc).isoformat()
        
        accel = sensor_data.acceleration
        rotation = sensor_data.rotation
        delta_y = accel.y - self.last_accel_y

        # Detect sudden acceleration
        if delta_y > self.thresholds.acceleration_high:
            events.append(self._create_event(
                EventType.SUDDEN_ACCELERATION, Severity.HIGH, delta_y, now
            ))
        elif delta_y > self.thresholds.acceleration_medium:
            events.append(self._create_event(
                EventType.SUDDEN_ACCELERATION, Severity.MEDIUM, delta_y, now
            ))
        elif delta_y > self.thresholds.acceleration_low:
            events.append(self._create_event(
                EventType.SUDDEN_ACCELERATION, Severity.LOW, delta_y, now
            ))

        # Detect sudden braking
        if delta_y < self.thresholds.brake_high:
            events.append(self._create_event(
                EventType.SUDDEN_BRAKE, Severity.HIGH, delta_y, now
            ))
        elif delta_y < self.thresholds.brake_medium:
            events.append(self._create_event(
                EventType.SUDDEN_BRAKE, Severity.MEDIUM, delta_y, now
            ))
        elif delta_y < self.thresholds.brake_low:
            events.append(self._create_event(
                EventType.SUDDEN_BRAKE, Severity.LOW, delta_y, now
            ))

        # Detect instability (excessive tilt)
        tilt = max(abs(rotation.beta), abs(rotation.gamma))
        if tilt > self.thresholds.tilt_high:
            events.append(self._create_event(
                EventType.INSTABILITY, Severity.HIGH, tilt, now
            ))
        elif tilt > self.thresholds.tilt_medium:
            events.append(self._create_event(
                EventType.INSTABILITY, Severity.MEDIUM, tilt, now
            ))
        elif tilt > self.thresholds.tilt_low:
            events.append(self._create_event(
                EventType.INSTABILITY, Severity.LOW, tilt, now
            ))

        # Detect overspeed using GPS speed
        if gps_speed > self.thresholds.overspeed_high:
            events.append(self._create_event(
                EventType.OVERSPEED, Severity.HIGH, gps_speed, now
            ))
        elif gps_speed > self.thresholds.overspeed_medium:
            events.append(self._create_event(
                EventType.OVERSPEED, Severity.MEDIUM, gps_speed, now
            ))
        elif gps_speed > self.thresholds.overspeed_low:
            events.append(self._create_event(
                EventType.OVERSPEED, Severity.LOW, gps_speed, now
            ))

        self.last_accel_y = accel.y

        # Store in buffer
        for event in events:
            self.event_buffer.append(event)

        return events


# ============================================================================
# VEHICLE MONITOR - MAIN INTEGRATION CLASS
# ============================================================================

class VehicleMonitor:
    """
    Main vehicle monitoring system that coordinates sensor simulation,
    event detection, and real-time monitoring.
    """

    def __init__(self, thresholds: Optional[Thresholds] = None, use_gps: bool = True):
        self.simulator = SensorSimulator()
        self.detector = EventDetector(thresholds)
        self.use_gps = use_gps
        self.gps_simulator = GPSSimulator() if use_gps else None
        self.gps_calculator = GPSCalculator() if use_gps else None
        self.is_running = False
        self.monitoring_thread: Optional[threading.Thread] = None
        self.data_callbacks: List[Callable[[SensorData, List[DetectedEvent], float], None]] = []
        self.latest_sensor_data: Optional[SensorData] = None
        self.latest_events: List[DetectedEvent] = []
        self.latest_speed: float = 0.0

    def add_data_callback(self, callback: Callable[[SensorData, List[DetectedEvent], float], None]):
        """
        Register callback for sensor data updates
        
        Args:
            callback: Function to call with (sensor_data, events, speed)
        """
        self.data_callbacks.append(callback)

    def start(self):
        """Start vehicle monitoring"""
        if self.is_running:
            return
        
        self.is_running = True
        self.detector.reset()
        self.monitoring_thread = threading.Thread(target=self._monitoring_loop, daemon=True)
        self.monitoring_thread.start()

    def stop(self):
        """Stop vehicle monitoring"""
        self.is_running = False
        if self.monitoring_thread:
            self.monitoring_thread.join(timeout=2.0)

    def _monitoring_loop(self):
        """Main monitoring loop - runs in background thread"""
        while self.is_running:
            try:
                # Generate sensor data
                sensor_data = self.simulator.generate_sensor_data()
                
                # Add GPS data if enabled
                if self.use_gps and self.gps_simulator and self.gps_calculator:
                    gps_data = self.gps_simulator.generate_gps_data()
                    sensor_data.gps = gps_data
                    
                    # Calculate speed from GPS
                    speed = self.gps_calculator.update_gps(gps_data)
                    
                    # Detect events using GPS speed
                    events = self.detector.detect_events_with_gps(sensor_data, speed)
                else:
                    # Use simulated speed
                    events = self.detector.detect_events(sensor_data)
                    speed = self.detector.get_speed()
                
                # Store current state
                self.latest_sensor_data = sensor_data
                self.latest_events = events
                self.latest_speed = speed
                
                # Trigger callbacks
                for callback in self.data_callbacks:
                    try:
                        callback(sensor_data, events, speed)
                    except Exception as e:
                        print(f"Callback error: {e}")
                
                time.sleep(0.1)  # 100ms update rate
                
            except Exception as e:
                print(f"Monitoring loop error: {e}")

    def get_current_state(self) -> Dict:
        """Get current monitoring state"""
        return {
            "is_running": self.is_running,
            "sensor_data": self.latest_sensor_data.to_dict() if self.latest_sensor_data else None,
            "events": [e.to_dict() for e in self.latest_events],
            "speed": self.latest_speed
        }

    def set_thresholds(self, thresholds: Thresholds):
        """Update detection thresholds"""
        self.detector.set_thresholds(thresholds)

    def get_event_log(self) -> List[DetectedEvent]:
        """Get all detected events"""
        return self.detector.get_event_log()


# ============================================================================
# API CLIENT FOR COMMUNICATION WITH TYPESCRIPT APP
# ============================================================================

class VehicleMonitorAPIClient:
    """
    Client for communicating with the TypeScript vehicle monitoring app.
    Handles HTTP API requests and data synchronization.
    
    Note: Requires 'requests' library. Install with: pip install requests
    """

    def __init__(self, base_url: str = "http://localhost:5173"):
        if not HAS_REQUESTS:
            print("Warning: 'requests' library not installed. API client will not work.")
            print("Install with: pip install requests")
        self.base_url = base_url
        self.session = requests.Session() if HAS_REQUESTS else None

    def send_sensor_data(self, sensor_data: SensorData) -> bool:
        """Send sensor data to the app"""
        if not HAS_REQUESTS or not self.session:
            return False
        try:
            response = self.session.post(
                f"{self.base_url}/api/sensor-data",
                json=sensor_data.to_dict(),
                timeout=2
            )
            return response.status_code == 200
        except Exception as e:
            print(f"Failed to send sensor data: {e}")
            return False

    def send_event(self, event: DetectedEvent) -> bool:
        """Send detected event to the app"""
        if not HAS_REQUESTS or not self.session:
            return False
        try:
            response = self.session.post(
                f"{self.base_url}/api/events",
                json=event.to_dict(),
                timeout=2
            )
            return response.status_code == 200
        except Exception as e:
            print(f"Failed to send event: {e}")
            return False

    def get_thresholds(self) -> Optional[Thresholds]:
        """Fetch current thresholds from app"""
        if not HAS_REQUESTS or not self.session:
            return None
        try:
            response = self.session.get(
                f"{self.base_url}/api/thresholds",
                timeout=2
            )
            if response.status_code == 200:
                data = response.json()
                return Thresholds(
                    acceleration_low=data.get("acceleration_low", 8.0),
                    acceleration_medium=data.get("acceleration_medium", 12.0),
                    acceleration_high=data.get("acceleration_high", 18.0),
                    brake_low=data.get("brake_low", -8.0),
                    brake_medium=data.get("brake_medium", -12.0),
                    brake_high=data.get("brake_high", -18.0),
                    tilt_low=data.get("tilt_low", 30.0),
                    tilt_medium=data.get("tilt_medium", 50.0),
                    tilt_high=data.get("tilt_high", 70.0),
                    overspeed_low=data.get("overspeed_low", 120.0),
                    overspeed_medium=data.get("overspeed_medium", 140.0),
                    overspeed_high=data.get("overspeed_high", 160.0)
                )
        except Exception as e:
            print(f"Failed to get thresholds: {e}")
        return None

    def health_check(self) -> bool:
        """Check if API is available"""
        if not HAS_REQUESTS or not self.session:
            return False
        try:
            response = self.session.get(
                f"{self.base_url}/api/health",
                timeout=1
            )
            return response.status_code == 200
        except:
            return False


# ============================================================================
# COMPREHENSIVE TESTS
# ============================================================================

class TestSensorSimulator(unittest.TestCase):
    """Test sensor data simulation"""

    def setUp(self):
        self.simulator = SensorSimulator()

    def test_generate_normal_data(self):
        """Test normal sensor data generation"""
        data = self.simulator.generate_sensor_data()
        
        self.assertIsNotNone(data)
        self.assertIsNotNone(data.acceleration)
        self.assertIsNotNone(data.rotation)
        self.assertIsNotNone(data.timestamp)
        self.assertGreater(data.timestamp, 0)

    def test_generate_harsh_acceleration(self):
        """Test harsh acceleration sensor data"""
        data = self.simulator.generate_harsh_acceleration()
        
        self.assertGreater(data.acceleration.y, 15)
        self.assertGreater(data.rotation.beta, 0)

    def test_generate_harsh_braking(self):
        """Test harsh braking sensor data"""
        data = self.simulator.generate_harsh_braking()
        
        self.assertLess(data.acceleration.y, -15)

    def test_generate_sharp_turn(self):
        """Test sharp turn sensor data"""
        data = self.simulator.generate_sharp_turn()
        
        tilt = max(abs(data.rotation.beta), abs(data.rotation.gamma))
        self.assertGreater(tilt, 50)


class TestEventDetector(unittest.TestCase):
    """Test event detection logic"""

    def setUp(self):
        self.detector = EventDetector()
        self.simulator = SensorSimulator()

    def test_detect_sudden_acceleration(self):
        """Test sudden acceleration detection"""
        data = self.simulator.generate_harsh_acceleration()
        events = self.detector.detect_events(data)
        
        # Should detect at least one event
        self.assertGreater(len(events), 0)
        
        # Should have sudden_acceleration event
        accel_events = [e for e in events if e.event_type == "sudden_acceleration"]
        self.assertGreater(len(accel_events), 0)

    def test_detect_sudden_braking(self):
        """Test sudden braking detection"""
        self.detector.reset()
        data1 = self.simulator.generate_harsh_acceleration()
        self.detector.detect_events(data1)
        
        data2 = self.simulator.generate_harsh_braking()
        events = self.detector.detect_events(data2)
        
        brake_events = [e for e in events if e.event_type == "sudden_brake"]
        self.assertGreater(len(brake_events), 0)

    def test_detect_instability(self):
        """Test instability/sharp turn detection"""
        data = self.simulator.generate_sharp_turn()
        events = self.detector.detect_events(data)
        
        instability_events = [e for e in events if e.event_type == "instability"]
        self.assertGreater(len(instability_events), 0)

    def test_speed_calculation(self):
        """Test speed simulation"""
        self.detector.reset()
        
        for _ in range(20):
            data = self.simulator.generate_harsh_acceleration()
            self.detector.detect_events(data)
        
        speed = self.detector.get_speed()
        self.assertGreater(speed, 0)
        self.assertLessEqual(speed, 200)

    def test_threshold_customization(self):
        """Test custom thresholds"""
        custom_thresholds = Thresholds(
            acceleration_high=50.0,  # Very high threshold
            acceleration_medium=40.0,
            acceleration_low=30.0,
            brake_high=-50.0,
            brake_medium=-40.0,
            brake_low=-30.0,
            tilt_high=80.0,
            tilt_medium=70.0,
            tilt_low=60.0,
            overspeed_high=200.0,  # Allow all speeds
            overspeed_medium=190.0,
            overspeed_low=180.0
        )
        self.detector.set_thresholds(custom_thresholds)
        
        data = self.simulator.generate_harsh_acceleration()
        events = self.detector.detect_events(data)
        
        # With high threshold, should not detect harsh accel as event
        accel_events = [e for e in events if e.event_type == "sudden_acceleration"]
        self.assertEqual(len(accel_events), 0)

    def test_event_buffer(self):
        """Test event buffering"""
        self.detector.reset()
        
        for _ in range(5):
            data = self.simulator.generate_harsh_acceleration()
            self.detector.detect_events(data)
        
        log = self.detector.get_event_log()
        self.assertGreater(len(log), 0)


class TestVehicleMonitor(unittest.TestCase):
    """Test main VehicleMonitor class"""

    def setUp(self):
        self.monitor = VehicleMonitor()

    def tearDown(self):
        if self.monitor.is_running:
            self.monitor.stop()

    def test_start_stop(self):
        """Test monitor start/stop"""
        self.assertFalse(self.monitor.is_running)
        
        self.monitor.start()
        time.sleep(0.2)
        self.assertTrue(self.monitor.is_running)
        
        self.monitor.stop()
        self.assertFalse(self.monitor.is_running)

    def test_data_collection(self):
        """Test sensor data collection"""
        self.monitor.start()
        time.sleep(0.5)
        self.monitor.stop()
        
        state = self.monitor.get_current_state()
        self.assertIsNotNone(state["sensor_data"])
        self.assertGreater(state["speed"], 0)

    def test_callback_invocation(self):
        """Test callback system"""
        callback_data = []
        
        def test_callback(sensor_data, events, speed):
            callback_data.append((sensor_data, events, speed))
        
        self.monitor.add_data_callback(test_callback)
        self.monitor.start()
        time.sleep(0.3)
        self.monitor.stop()
        
        self.assertGreater(len(callback_data), 0)

    def test_event_log(self):
        """Test event logging"""
        # Create a monitor with low thresholds to ensure events are detected
        low_thresholds = Thresholds(
            acceleration_high=1.0,  # Very low threshold
            acceleration_medium=0.5,
            acceleration_low=0.1,
            brake_high=-1.0,
            brake_medium=-0.5,
            brake_low=-0.1,
            tilt_high=5.0,  # Very low for tilt too
            tilt_medium=2.0,
            tilt_low=1.0
        )
        monitor = VehicleMonitor(low_thresholds)
        
        monitor.start()
        time.sleep(0.5)
        monitor.stop()
        
        events = monitor.get_event_log()
        # With very low thresholds, should definitely have events
        self.assertGreater(len(events), 0)

    def test_custom_thresholds(self):
        """Test threshold customization"""
        custom_thresholds = Thresholds(
            acceleration_high=100.0,  # Very permissive
            overspeed_high=500.0
        )
        
        monitor = VehicleMonitor(custom_thresholds)
        monitor.start()
        time.sleep(0.5)
        monitor.stop()


class TestIntegrationWorkflow(unittest.TestCase):
    """Test complete integration workflow"""

    def test_full_workflow(self):
        """Test complete monitoring workflow"""
        # Create monitor with custom thresholds
        thresholds = Thresholds()
        monitor = VehicleMonitor(thresholds)
        
        # Setup callback to capture data
        captured_data = []
        
        def capture_data(sensor_data, events, speed):
            captured_data.append({
                "sensor_data": sensor_data,
                "events": events,
                "speed": speed
            })
        
        monitor.add_data_callback(capture_data)
        
        # Run monitoring
        monitor.start()
        time.sleep(0.5)
        monitor.stop()
        
        # Verify
        self.assertGreater(len(captured_data), 0)
        self.assertIsNotNone(captured_data[0]["sensor_data"])
        # Speed may be 0 on first point if GPS, so we just check it's a number
        self.assertIsNotNone(captured_data[0]["speed"])
        self.assertGreaterEqual(captured_data[0]["speed"], 0)

    def test_api_client_methods(self):
        """Test API client (mock version)"""
        client = VehicleMonitorAPIClient()
        
        simulator = SensorSimulator()
        data = simulator.generate_sensor_data()
        
        # Test data serialization
        data_dict = data.to_dict()
        self.assertIn("acceleration", data_dict)
        self.assertIn("rotation", data_dict)
        self.assertIn("timestamp", data_dict)
        
        # Test event serialization
        event = DetectedEvent(
            module="vehicle_monitoring",
            event_type="sudden_acceleration",
            severity="high",
            value=15.5,
            timestamp="2025-05-03T10:30:00Z"
        )
        event_dict = event.to_dict()
        self.assertEqual(event_dict["event_type"], "sudden_acceleration")


# ============================================================================
# MAIN EXECUTION & DEMO
# ============================================================================

def demo_monitoring():
    """
    Demo function showing how to use the vehicle monitor
    This is a ready-to-integrate example for your Python system
    """
    print("=" * 70)
    print("VEHICLE MONITORING SYSTEM - PYTHON INTEGRATION DEMO")
    print("=" * 70)
    
    # Create monitor
    monitor = VehicleMonitor()
    
    # Define callback to process data
    def on_data_update(sensor_data: SensorData, events: List[DetectedEvent], speed: float):
        if events:
            print(f"\n[EVENTS] Detected at Speed: {speed} km/h:")
            for event in events:
                print(f"   [{event.severity.upper()}] {event.event_type}: {event.value}")
    
    monitor.add_data_callback(on_data_update)
    
    # Run monitoring
    print("\n[START] Starting vehicle monitoring...\n")
    monitor.start()
    
    try:
        # Run for 3 seconds
        for i in range(30):
            state = monitor.get_current_state()
            accel_y = state['sensor_data']['acceleration']['y']
            tilt = max(abs(state['sensor_data']['rotation']['beta']), 
                      abs(state['sensor_data']['rotation']['gamma']))
            speed = state['speed']
            print(f"[{i+1:02d}] Accel: {accel_y:6.1f} | Tilt: {tilt:5.1f}° | Speed: {speed:6.1f}", end="\r")
            time.sleep(0.1)
    finally:
        print("\n\n[STOP] Stopping monitoring...\n")
        monitor.stop()
        
        # Print summary
        events = monitor.get_event_log()
        print(f"Total events detected: {len(events)}")
        
        if events:
            event_types = {}
            for event in events:
                event_types[event.event_type] = event_types.get(event.event_type, 0) + 1
            print("\nEvent summary:")
            for event_type, count in sorted(event_types.items()):
                print(f"  {event_type}: {count}")


if __name__ == "__main__":
    import sys
    
    # Check if running tests
    if len(sys.argv) > 1 and sys.argv[1] == "test":
        print("\n" + "=" * 70)
        print("RUNNING COMPREHENSIVE TESTS")
        print("=" * 70 + "\n")
        
        # Run unittest
        unittest.main(argv=[''], verbosity=2, exit=False)
    else:
        # Run demo
        demo_monitoring()
