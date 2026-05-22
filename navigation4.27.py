from basehat import UltrasonicSensor
from basehat import IMUSensor
from basehat import IRSensor
from buildhat import Motor
import time
import csv


#define constants
IMU = IMUSensor() # Plugged into I2C, no pin needed 
IR = IRSensor(0, 1) #pin 1 is actual pin, pin 2 is added one

MAGNET_THRESHOLD = 200
IR_THRESHOLD = 30

TARGET = 90.0
Kp=0.01
Ki=0.00
Kd=0.001
TOLERANCE = 0.1
SAMPLE_DT = 0.01
MIN_POWER = 0.15
MAX_POWER = 0.95
SENSOR_OFFSET_DUR = 0.6 

# SPEED CALIBRATION
def calibrate_speed(motorL, motorR, power=0.3):
    cal_duration = 2.0
    
    print(f"Robot will drive forward for {cal_duration} seconds at power {power}.")
    input("Press Enter to start...")
    
    motorL.pwm(-power)
    motorR.pwm(power)
    time.sleep(cal_duration)
    stop(motorL, motorR)
    
    distance_traveled = float(input("Enter the distance traveled in cm: "))
    cm_per_second = distance_traveled / cal_duration
    
    print(f"Calibrated speed: {cm_per_second:.2f} cm/s")
    return cm_per_second

# MOTOR CONTROLS

def stop(motorL, motorR):
    motorL.pwm(0)
    motorR.pwm(0)

def goForward(motorL, motorR, power, duration):
    motorL.pwm(-power)
    motorR.pwm(power)
    time.sleep(duration)
    stop(motorL, motorR)

def apply_turn_power(motorL, motorR, power):
    power = max(-MAX_POWER, min(MAX_POWER, power)) 
    # Negative power is right, Positive power is left 
    if abs(power) < MIN_POWER:
        power = MIN_POWER if power >= 0 else -MIN_POWER

    motorL.pwm(power)
    motorR.pwm(power)

# IMU GYROSCOPE FUNCTIONS (PID)
def get_gz():
    x, y, z = IMU.getGyro()
    return -y

def measure_bias(samples=200):
    print("Don't move the robot — measuring gyro bias...")
    total = 0

    for _ in range(samples):
        total += get_gz()
        time.sleep(SAMPLE_DT)

    bias = total / samples
    print(f"Gyro bias = {bias:.4f} deg/s")
    return bias

def pid_turn(motorL, motorR, bias, direction='R'):
    sign = -1 if direction == 'R' else 1
    target = sign * TARGET

    angle = 0.0
    integral = 0.0
    prev_error = 0.0

    print(f"Turning {'RIGHT' if direction == 'R' else 'LEFT'}...")

    start_time = time.time()
    t_prev = start_time

    while True:
        t_now = time.time()

        if (t_now - start_time) > 5.0:
            stop(motorL, motorR)
            print("Turn timeout.")
            break

        dt = t_now - t_prev
        t_prev = t_now

        gz = get_gz() - bias
        angle += gz * dt

        error = target - angle
        integral += error * dt

        derivative = (error - prev_error) / dt if dt > 0 else 0.0
        prev_error = error

        power = Kp * error + Ki * integral + Kd * derivative

        if abs(error) <= TOLERANCE:
            stop(motorL, motorR)
            print(f"Done turning. Angle = {angle:.2f}, Error = {error:.2f}")
            break

        apply_turn_power(motorL, motorR, power)
        time.sleep(SAMPLE_DT)

    return angle

# MAPPING FUNCTIONS

def update_heading(heading, turn_dir):
    # This function keeps track of which way the robot is facing 
    headings = ['N', 'E', 'S', 'W']
    idx = headings.index(heading)

    if turn_dir == 'R':
        return headings[(idx + 1) % 4]
    elif turn_dir == 'L':
        return headings[(idx - 1) % 4]

    return heading


def update_position(x, y, heading):
    # Every time this function called, robt has moved exactly 1 grid square (only called when gone forward) 
    if heading == 'N':
        y -= 1  # Decreasing Y moves it UP in the CSV/Array
    elif heading == 'E':
        x += 1
    elif heading == 'S':
        y += 1  # Increasing Y moves it DOWN in the CSV/Array
    elif heading == 'W':
        x -= 1
    return x, y

def mark_position(grid, x, y):
    if 0 <= y < len(grid) and 0 <= x < len(grid[0]): #checks if inside 20x20 grid 
        if grid[y][x] == 0: # If current cell is empty 
            grid[y][x] = 1


def save_map_csv(filename, team_num, map_num, unit_length, unit, origin, notes, grid):
    with open(filename, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow([f"Team: {team_num}"])
        writer.writerow([f"Map: {map_num}"])
        writer.writerow([f"Unit Length: {unit_length}"])
        writer.writerow([f"Unit: {unit}"])
        writer.writerow([f"Origin: {origin}"])
        writer.writerow([f"Notes: {notes}"])
        for row in grid:
            writer.writerow(row)

# HAZARD DETECTION
def hazard_detected():
   
    value1 = IR.value1
    value2 = IR.value2
    avg_IRvalue = (value1 + value2) / 2

    x, y, z = IMU.getMag()
    avg_Magvalue = (x + y + z) / 3

    if avg_IRvalue > IR_THRESHOLD or avg_Magvalue > MAGNET_THRESHOLD:
        return True
    return False

def mark_hazard(grid,x,y, hazardType, hazard_log):
    # marks current cell as hazard (2 for IR, 3 for Magnetic).
    if 0 <= y < len(grid) and 0 <= x < len(grid[0]):
        value1 = IR.value1
        value2 = IR.value2
        ir_value = (value1 + value2) / 2
 
        mx, my, mz = IMU.getMag()
        mag_value = (mx + my + mz) / 3

        if hazardType == "IR":
            grid[y][x] = 2
            print(f"Mapped IR hazard at ({x}, {y})")
        elif hazardType == "MAG":
            grid[y][x] = 3
            print(f"Mapped Magnetic hazard at ({x}, {y})")

        hazard_log.append({
            'type':      hazardType,
            'grid_x':    x,
            'grid_y':    y,
            'ir_value':  ir_value,
            'mag_value': mag_value
        })
        print(f"Logged {hazardType} hazard at grid ({x}, {y}) — IR={ir_value:.2f}, MAG={mag_value:.2f}")

def save_hazards_csv(filename, map_num, hazard_log, grid_size_cm, start_x=10, start_y=10):
    with open(filename, 'w', newline='') as f:
        writer = csv.writer(f)
        # Header block (matches required format)
        writer.writerow([f"Team: 64"])
        writer.writerow([f"Map: {map_num}"])
        writer.writerow([f"Notes: Super awesome slaying hazards list"])
        writer.writerow([])   # blank line 4, matching example
        # Column headers
        writer.writerow([
            "Hazard Type",
            "Parameter of Interest",
            "Parameter Value",
            "Hazard X Coordinate (cm)",
            "Hazard Y Coordinate (cm)"
        ])
        for h in hazard_log:
            # Convert grid indices to cm relative to GEARS origin
            hazard_x_cm = (h['grid_x'] - start_x) * grid_size_cm
            hazard_y_cm = (start_y - h['grid_y']) * grid_size_cm  # flip Y so up = positive
 
            if h['type'] == 'IR':
                writer.writerow([
                    "High Temperature Heat Source",
                    "Radiated Power (W)",
                    f"{h['ir_value']:.2f}",
                    hazard_x_cm,
                    hazard_y_cm
                ])
            elif h['type'] == 'MAG':
                writer.writerow([
                    "Electrical/Magnetic Activity Source",
                    "Field Strength (uT)",
                    f"{h['mag_value']:.2f}",
                    hazard_x_cm,
                    hazard_y_cm
                ])

# CARGO DROP-OFF 

def drop_cargo(motorCargo):
    print("Maze exit - dropping cargo lfg")
    motorCargo.pwm(.4)
    time.sleep(.4)
    motorCargo.pwm(0)

def main():
    forwardDur = float(input("Enter forward duration: "))
    distThreshold = int(input("Enter right distance threshold: "))
    frontThreshold = int(input("Enter front threshold: "))

    motorL = Motor('A')
    motorR = Motor('B')
    motorCargo = Motor('C')

    ultraFront = UltrasonicSensor(18)
    ultraRight = UltrasonicSensor(26)

    # Calibration
    bias = measure_bias()
    cm_per_second = calibrate_speed(motorL, motorR, power=0.3)  
    
    # Initialize grid of 20x20 zeroes 
    rows, cols = 40, 40
    grid = [[0 for _ in range(cols)] for _ in range(rows)]

    # Initialize starting point 
    x, y = 20, 20
    start_x, start_y = x, y   # store true starting origin
    heading = 'N'
    grid[y][x] = 5
    unit_cm = cm_per_second * forwardDur

    hazard_log = []

    try:
        while True:
            if hazard_detected():
                stop(motorL, motorR)

                value1 = IR.value1
                value2 = IR.value2
                avg_IRvalue = (value1 + value2) / 2
                
                # Identify hazard type and mark the map
                hazard_type = "IR" if avg_IRvalue > IR_THRESHOLD else "MAG"
                if grid[y][x] not in [2, 3]:
                    mark_hazard(grid, x, y, hazard_type, hazard_log)
                else:
                    print("Hazard already logged at this location.")
                
                # Perform 180-degree turn around (Two 90-degree PID turns)
                print("Hazard ahead! Turning 180 degrees...")
                pid_turn(motorL, motorR, bias, direction='R')
                heading = update_heading(heading, 'R')
                pid_turn(motorL, motorR, bias, direction='R')
                heading = update_heading(heading, 'R')
                
                continue # Re-evaluate surroundings from the new heading


            distanceFront = ultraFront.getDist
            distanceRight = ultraRight.getDist

            frontOpen = distanceFront is None or distanceFront > frontThreshold
            rightOpen = distanceRight is None or distanceRight > distThreshold

            print("Front:", distanceFront)
            print("Right:", distanceRight)
            print("Pose:", x, y, heading)

            moved = False

            if frontOpen and rightOpen:
                print("Possible maze exit detected. Turning left to confirm...")
                
                pid_turn(motorL, motorR, bias, direction='L')
                heading = update_heading(heading, 'L')
                time.sleep(0.2)

                distanceFront = ultraFront.getDist
                distanceRight = ultraRight.getDist

                frontOpen = distanceFront is None or distanceFront > frontThreshold
                rightOpen = distanceRight is None or distanceRight > distThreshold

                if frontOpen and rightOpen:
                    stop(motorL, motorR)

                    grid[y][x] = 4
                    
                    drop_cargo(motorCargo)
                    save_map_csv(
                    "team64_map.csv",
                    team_num="64",
                    map_num="0",
                    unit_length=unit_cm,
                    unit="cm",
                    origin=f"({start_x},{start_y})",
                    notes="Super cool map that totally works yuh",
                    grid=grid)
                    
                    save_hazards_csv(      
                    "team64_hazards.csv",
                    map_num="0",
                    hazard_log=hazard_log,
                    grid_size_cm=unit_cm,
                    start_x=start_x,
                    start_y=start_y)

                    break
                
                else:
                    print("Still inside maze. normal navigation...")

            if rightOpen:
                goForward(motorL, motorR, 0.3, SENSOR_OFFSET_DUR)
                
                pid_turn(motorL, motorR, bias, direction='R')
                heading = update_heading(heading, 'R')
                
                goForward(motorL, motorR, 0.3, forwardDur)

                moved = True

            elif frontOpen:
                goForward(motorL, motorR, 0.3, forwardDur+.5)
                moved = True 

            else:
                pid_turn(motorL, motorR, bias, direction='L')
                heading = update_heading(heading, 'L')

            if moved:
                x, y = update_position(x, y, heading)
                mark_position(grid, x, y)


    except KeyboardInterrupt:
        stop(motorL, motorR)

        save_map_csv(
            "team64_map.csv",
            team_num="64",
            map_num="0",
            unit_length=unit_cm,
            unit="cm",
            origin=f"({start_x},{start_y})",
            notes="super duper cool map that totally works",
            grid=grid
        )
        save_hazards_csv(       
            "team64_hazards.csv",
            map_num="0",
            hazard_log=hazard_log,
            grid_size_cm=unit_cm,
            start_x=start_x,
            start_y=start_y)
        
        print("Stopped and map saved.")

if __name__ == '__main__':
    main()