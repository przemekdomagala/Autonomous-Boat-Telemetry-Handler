import random
import time
import json
import math
from datetime import datetime
from paho.mqtt import client as mqtt_client


BROKER = "fae2c24a36ca4809b576ee0b22fa1667.s1.eu.hivemq.cloud"
PORT = 8883
MQTT_USERNAME = "admin"
MQTT_PASSWORD = "admin123barkA"

client_id = f"sim-{random.randint(0, 9999)}"

# Boat simulation state - starting position in Baltic Sea near Gdańsk, Poland
boat_state = {
    "latitude": 54.372158,    # Gdańsk Bay
    "longitude": 18.638306,
    "heading": random.uniform(0, 360),
    "velocity": 0.0,
    "previous_velocity": 0.0,
    "acceleration": 0.0
}

# Obstacle tracking - generate persistent obstacles along the route
obstacles = []

# Battery simulation state - starting at full charge (16.8V for LiPo 4S)
# Each battery discharges at slightly different rates
battery_state = {
    "left_battery_voltage": 16.8,
    "right_battery_voltage": 16.8,
    "central_battery_voltage": 16.8,  # 6S battery (higher voltage)
    "left_discharge_rate": random.uniform(0.0002, 0.0004),    # V per update
    "right_discharge_rate": random.uniform(0.0002, 0.0004),   # V per update
    "central_discharge_rate": random.uniform(0.0002, 0.0004), # V per update
}

TOPICS = {
    "velocity": "/boat/velocity",
    "battery" : "/boat/battery",
    "mission" : "/boat/mission",
    "mode"    : "/boat/mode",
    "obstacle": "/boat/obstacle",
    "position": "/boat/position",
    "thrusters": "/boat/thrusters_input",
    "acceleration": "/boat/acceleration"
}


# -----------------------------------------------------
# MQTT CONNECTION
# -----------------------------------------------------
def connect_mqtt(client_id: str):
    client = mqtt_client.Client(client_id=client_id)

    client.username_pw_set(username=MQTT_USERNAME, password=MQTT_PASSWORD)

    client.tls_set(
        certfile=None,
        keyfile=None,
        cert_reqs=mqtt_client.ssl.CERT_REQUIRED,
        tls_version=mqtt_client.ssl.PROTOCOL_TLS
    )

    try:
        print(f"Connecting to MQTT broker {BROKER}:{PORT} (TLS enabled)...")
        client.connect(BROKER, PORT)
        print("Connected successfully.")
        return client
    except Exception as e:
        print(f"Failed to connect: {e}")
        return None


# -----------------------------------------------------
# OBSTACLE MANAGEMENT
# -----------------------------------------------------
def generate_obstacles():
    """
    Generate obstacles ahead and to the sides of the boat's heading.
    Places obstacles within 20-150 meters, mostly in front and on sides.
    """
    global obstacles
    
    # Keep a reasonable number of obstacles (remove old ones)
    if len(obstacles) > 10:
        obstacles = obstacles[-10:]
    
    # Generate new obstacles occasionally
    if random.random() < 0.3:  # 30% chance per update
        # Bias toward forward and sides (±135° from heading)
        bearing_offset = random.uniform(-135, 135)  # Relative to boat heading
        obstacle_bearing = (boat_state["heading"] + bearing_offset) % 360
        obstacle_distance = random.uniform(20, 150)  # 20-150 meters
        
        # Calculate obstacle position
        bearing_rad = math.radians(obstacle_bearing)
        distance_km = obstacle_distance / 1000
        
        lat_offset = (distance_km / 111.0) * math.cos(bearing_rad)
        lon_offset = (distance_km / (111.0 * math.cos(math.radians(boat_state["latitude"])))) * math.sin(bearing_rad)
        
        obstacle = {
            "latitude": boat_state["latitude"] + lat_offset,
            "longitude": boat_state["longitude"] + lon_offset,
            "bearing": obstacle_bearing,
            "distance": obstacle_distance
        }
        obstacles.append(obstacle)


def get_nearest_obstacle():
    """
    Find the nearest obstacle and return its bearing relative to boat heading.
    """
    if not obstacles:
        return None, None
    
    nearest = None
    min_distance = float('inf')
    
    for obstacle in obstacles:
        # Recalculate distance from current boat position
        lat_diff = obstacle["latitude"] - boat_state["latitude"]
        lon_diff = obstacle["longitude"] - boat_state["longitude"]
        
        # Convert to approximate distance in meters
        lat_dist_m = lat_diff * 111000
        lon_dist_m = lon_diff * 111000 * math.cos(math.radians(boat_state["latitude"]))
        distance = math.sqrt(lat_dist_m**2 + lon_dist_m**2)
        
        if distance < min_distance:
            min_distance = distance
            # Calculate bearing to obstacle
            bearing = math.degrees(math.atan2(lon_dist_m, lat_dist_m)) % 360
            nearest = (distance, bearing)
    
    return nearest


# -----------------------------------------------------
# BOAT MOVEMENT SIMULATION
# -----------------------------------------------------
def update_boat_position():
    """
    Simulates realistic boat movement on water with obstacle avoidance.
    Updates position based on velocity and heading with gradual changes.
    """
    global boat_state
    
    # Generate new obstacles along the route
    generate_obstacles()
    
    # Check for nearby obstacles and avoid them
    obstacle_info = get_nearest_obstacle()
    heading_change = random.uniform(-15, 15)
    
    if obstacle_info[0] is not None:
        distance, obstacle_bearing = obstacle_info
        
        # If obstacle is close (< 50m) and roughly ahead, turn away
        if distance < 50:
            # Calculate relative bearing (obstacle bearing relative to boat heading)
            relative_bearing = (obstacle_bearing - boat_state["heading"]) % 360
            
            # If obstacle is ahead (within ±90°), turn away from it
            if relative_bearing < 90 or relative_bearing > 270:
                # Turn away from obstacle
                if relative_bearing < 180:
                    heading_change = random.uniform(20, 40)  # Turn right
                else:
                    heading_change = random.uniform(-40, -20)  # Turn left
    
    # Apply heading change
    boat_state["heading"] = (boat_state["heading"] + heading_change) % 360
    
    # Gradually change velocity (simulate acceleration/deceleration)
    # Typical boat speed: 0-30 km/h, realistic changes
    boat_state["previous_velocity"] = boat_state["velocity"]
    velocity_change = random.uniform(-2, 2)
    boat_state["velocity"] = max(0, min(30, boat_state["velocity"] + velocity_change))
    
    # Calculate acceleration (change in velocity over time)
    # velocity is in km/h, time_step is 0.5 seconds
    # Convert to m/s²: (km/h change) / (0.5 seconds) * (1000m/km) / (3600s/h)
    velocity_change_ms = (boat_state["velocity"] - boat_state["previous_velocity"]) * (1000.0 / 3600.0)  # km/h to m/s
    boat_state["acceleration"] = velocity_change_ms / 0.5  # acceleration in m/s²
    
    # Calculate position change based on velocity and heading
    # velocity is in km/h, we update every 0.5 seconds
    # Convert to degrees (rough approximation: 1 degree lat ≈ 111 km)
    time_step = 0.5 / 3600  # 0.5 seconds in hours
    distance_km = boat_state["velocity"] * time_step
    
    # Convert heading to radians (0° = North, 90° = East)
    heading_rad = math.radians(boat_state["heading"])
    
    # Calculate latitude and longitude changes
    # Latitude change: positive = north, negative = south
    lat_change = (distance_km / 111.0) * math.cos(heading_rad)
    
    # Longitude change: depends on latitude (longitude lines converge at poles)
    lon_change = (distance_km / (111.0 * math.cos(math.radians(boat_state["latitude"])))) * math.sin(heading_rad)
    
    # Update position
    boat_state["latitude"] += lat_change
    boat_state["longitude"] += lon_change
    
    # Keep boat in reasonable bounds (Baltic Sea area)
    # Latitude: 53.5 to 55.5 (Gdańsk Bay area)
    # Longitude: 17.5 to 19.5
    if boat_state["latitude"] < 53.5:
        boat_state["latitude"] = 53.5
        boat_state["heading"] = random.uniform(270, 450) % 360  # Turn north-ish
    elif boat_state["latitude"] > 55.5:
        boat_state["latitude"] = 55.5
        boat_state["heading"] = random.uniform(90, 270)  # Turn south-ish
    
    if boat_state["longitude"] < 17.5:
        boat_state["longitude"] = 17.5
        boat_state["heading"] = random.uniform(0, 180)  # Turn east-ish
    elif boat_state["longitude"] > 19.5:
        boat_state["longitude"] = 19.5
        boat_state["heading"] = random.uniform(180, 360)  # Turn west-ish


def update_battery_state():
    """
    Simulates realistic battery discharge over time.
    Each battery discharges at a slightly different rate.
    Discharge rate increases slightly with boat velocity (more power consumption).
    """
    global battery_state
    
    # Calculate discharge multiplier based on velocity (more speed = more power = faster discharge)
    velocity_multiplier = 1.0 + (boat_state["velocity"] / 100.0)  # 0-30% increase based on speed
    
    # Discharge left battery (4S LiPo: 16.8V full to 12V empty)
    if battery_state["left_battery_voltage"] > 12.0:
        battery_state["left_battery_voltage"] -= battery_state["left_discharge_rate"] * velocity_multiplier
        battery_state["left_battery_voltage"] = max(12.0, battery_state["left_battery_voltage"])
    
    # Discharge right battery (4S LiPo: 16.8V full to 12V empty)
    if battery_state["right_battery_voltage"] > 12.0:
        battery_state["right_battery_voltage"] -= battery_state["right_discharge_rate"] * velocity_multiplier
        battery_state["right_battery_voltage"] = max(12.0, battery_state["right_battery_voltage"])
    
    # Discharge central battery (6S LiPo: 25.2V full to 18V empty)
    if battery_state["central_battery_voltage"] > 12.0:
        battery_state["central_battery_voltage"] -= battery_state["central_discharge_rate"] * velocity_multiplier
        battery_state["central_battery_voltage"] = max(12.0, battery_state["central_battery_voltage"])


# -----------------------------------------------------
# PAYLOAD GENERATORS
# -----------------------------------------------------

def gen_velocity():
    return {
        "timestamp": datetime.now().isoformat(),
        "velocity": round(boat_state["velocity"], 2)
    }


def gen_battery():
    return {
        "timestamp": datetime.now().isoformat(),
        "left_battery_voltage": round(battery_state["left_battery_voltage"], 2),
        "right_battery_voltage": round(battery_state["right_battery_voltage"], 2),
        "central_battery_voltage": round(battery_state["central_battery_voltage"], 2),
    }


def gen_mission():
    missions = ["Exploring area", "Returning home", "Collecting data", "Standby"]
    return {
        "timestamp": datetime.now().isoformat(),
        "description": random.choice(missions)
    }


def gen_mode():
    modes = ["AUTO", "MANUAL", "OFF"]
    return {
        "timestamp": datetime.now().isoformat(),
        "mode": random.choice(modes)
    }


def gen_obstacle():
    # Return the nearest obstacle from our tracked obstacles
    obstacle_info = get_nearest_obstacle()
    
    if obstacle_info[0] is not None and obstacles:
        distance, bearing = obstacle_info
        # Find the actual nearest obstacle coordinates
        nearest_obstacle = None
        min_dist = float('inf')
        
        for obs in obstacles:
            lat_diff = obs["latitude"] - boat_state["latitude"]
            lon_diff = obs["longitude"] - boat_state["longitude"]
            lat_dist_m = lat_diff * 111000
            lon_dist_m = lon_diff * 111000 * math.cos(math.radians(boat_state["latitude"]))
            dist = math.sqrt(lat_dist_m**2 + lon_dist_m**2)
            
            if dist < min_dist:
                min_dist = dist
                nearest_obstacle = obs
        
        if nearest_obstacle:
            return {
                "timestamp": datetime.now().isoformat(),
                "latitude": round(nearest_obstacle["latitude"], 6),
                "longitude": round(nearest_obstacle["longitude"], 6),
                "distance": round(min_dist, 2)
            }
    
    # If no obstacles exist, return a placeholder far away
    return {
        "timestamp": datetime.now().isoformat(),
        "latitude": round(boat_state["latitude"], 6),
        "longitude": round(boat_state["longitude"], 6),
        "distance": 999.0
    }


def gen_position():
    return {
        "timestamp": datetime.now().isoformat(),
        "latitude": round(boat_state["latitude"], 6),
        "longitude": round(boat_state["longitude"], 6),
        "velocity": round(boat_state["velocity"], 2),
        "heading": round(boat_state["heading"], 2),
    }


def gen_thrusters():
    return {
        "timestamp": datetime.now().isoformat(),
        "left_thruster": round(random.uniform(-100, 100), 1),
        "right_thruster": round(random.uniform(-100, 100), 1)
    }


def gen_acceleration():
    return {
        "timestamp": datetime.now().isoformat(),
        "acceleration": round(boat_state["acceleration"], 2)
    }


GEN_MAP = {
    "velocity": gen_velocity,
    "battery": gen_battery,
    "mission": gen_mission,
    "mode": gen_mode,
    "obstacle": gen_obstacle,
    "position": gen_position,
    "thrusters": gen_thrusters,
    "acceleration": gen_acceleration
}


# -----------------------------------------------------
# PUBLISHER LOOP
# -----------------------------------------------------
def publish_all(client):
    count = 0
    while True:
        # Update boat position before generating telemetry
        update_boat_position()
        # Update battery state (discharge over time)
        update_battery_state()
        
        for key, topic in TOPICS.items():
            payload = GEN_MAP[key]()
            msg = json.dumps(payload)

            result = client.publish(topic, msg)
            status = result[0]

            if status == 0:
                print(f"✔ Sent to {topic}: {msg}")
            else:
                print(f"✘ Failed to send to {topic}")

        time.sleep(0.5)
        count += 1


# -----------------------------------------------------
# RUN
# -----------------------------------------------------
def run():
    client = connect_mqtt(client_id)
    if not client:
        return

    client.loop_start()
    publish_all(client)
    client.loop_stop()


if __name__ == "__main__":
    run()
