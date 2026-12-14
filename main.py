from machine import Pin, PWM, I2C
import time
import math
 
 # USER BUTTON
 
user_button = Pin(22, Pin.IN, Pin.PULL_DOWN)

# BUTTON LOGIC

def button_pressed():

    if user_button.value() == 1:
        time.sleep_ms(40)

        if user_button.value() == 1:

            while user_button.value() == 1:
                time.sleep_ms(10)

            time.sleep_ms(40)
            return True

    return False


# AS5600 + VL53L1X

i2c = I2C(0, sda=Pin(4), scl=Pin(5), freq=100000)

# AS5600 ENCODER

AS5600_ADDR = 0x36
ANGLE_REG = 0x0C


def read_raw_angle():
    data = i2c.readfrom_mem(AS5600_ADDR, ANGLE_REG, 2)
    return ((data[0] & 0x0F) << 8) | data[1]


if AS5600_ADDR not in i2c.scan():
    raise RuntimeError("AS5600 not detected!")


# PROPULSION MOTOR

m2a = PWM(Pin(2))
m2b = PWM(Pin(26))

m2a.freq(1000)
m2b.freq(1000)


# STEERING MOTOR

rpwm = PWM(Pin(0))
lpwm = PWM(Pin(1))

rpwm.freq(1000)
lpwm.freq(1000)


# ROBOT DIMENSIONS

WHEEL_DIAMETER_MM = 30.0
WHEEL_CIRCUMFERENCE_MM = math.pi * WHEEL_DIAMETER_MM

TRACK_SEPARATION_MM = 110.0

# MOTOR SPEEDS

FORWARD_SPEED = int(65535 * 0.20)
TURN_SPEED = int(65535 * 0.50)

# MOVEMENT TARGETS

SIDE_LENGTH_MM = 1000.0

TURN_TARGET_ANGLE = 90.0

FORWARD_TARGET_TICKS = int(
    SIDE_LENGTH_MM / WHEEL_CIRCUMFERENCE_MM * 4096
)

# CLOSED LOOP ERROR HANDLING

OVERSHOOT_TICKS_PER_100MM = 100

FORWARD_STOP_TICKS = FORWARD_TARGET_TICKS - int(
    (SIDE_LENGTH_MM / 100.0) * OVERSHOOT_TICKS_PER_100MM
)

TURN_TARGET_TICKS = int(
    (TURN_TARGET_ANGLE / 360.0)
    * TRACK_SEPARATION_MM
    * 4096 / WHEEL_DIAMETER_MM
)

STOP_TICKS = 3725

# SAFETY SETTINGS

FORWARD_TIMEOUT_MS = 12000
TURN_TIMEOUT_MS = 15000
STALL_TIMEOUT_MS = 1000

# MOTOR FUNCTIONS

def stop_all():

    m2a.duty_u16(0)
    m2b.duty_u16(0)

    rpwm.duty_u16(0)
    lpwm.duty_u16(0)


def forward():

    m2a.duty_u16(0)
    m2b.duty_u16(FORWARD_SPEED)


def turn_right():

    rpwm.duty_u16(0)
    lpwm.duty_u16(TURN_SPEED)


def turn_left():

    rpwm.duty_u16(TURN_SPEED)
    lpwm.duty_u16(0)

# ENCODER COUNTING

def update_encoder(previous_raw, total_ticks):

    raw = read_raw_angle()

    delta = raw - previous_raw

    if delta < -2048:
        delta += 4096

    elif delta > 2048:
        delta -= 4096

    total_ticks += delta

    return raw, total_ticks


# FORWARD

def drive_straight(side_number):

    print("\n========== SIDE", side_number, "==========")

    prev_raw = read_raw_angle()
    total_ticks = 0

    start_time = time.ticks_ms()
    last_progress_time = time.ticks_ms()
    last_progress = 0

    forward()

    while abs(total_ticks) < FORWARD_STOP_TICKS:

        prev_raw, total_ticks = update_encoder(
            prev_raw, total_ticks
        )

        progress = abs(total_ticks)

        distance = (
            progress / 4096.0
        ) * WHEEL_CIRCUMFERENCE_MM

        if progress != last_progress:
            last_progress = progress
            last_progress_time = time.ticks_ms()

        print(
            "Ticks:", total_ticks,
            "| Distance:", round(distance, 1), "mm"
        )

        if time.ticks_diff(
            time.ticks_ms(), last_progress_time
        ) > STALL_TIMEOUT_MS:

            print("ERROR: Forward movement stalled!")
            stop_all()
            return False

        if time.ticks_diff(
            time.ticks_ms(), start_time
        ) > FORWARD_TIMEOUT_MS:

            print("ERROR: Forward timeout!")
            stop_all()
            return False

        time.sleep_ms(5)

    stop_all()

    print("Side", side_number, "completed.")
    print("Distance:", round(distance, 2), "mm")

    return True

# 90-DEGREE TURN

def turn_right_90(turn_number):

    print("\n========== TURN", turn_number, "==========")

    prev_raw = read_raw_angle()
    total_ticks = 0

    last_movement_time = time.ticks_ms()
    start_time = time.ticks_ms()

    turn_right()

    while abs(total_ticks) < STOP_TICKS:

        previous_total = total_ticks

        prev_raw, total_ticks = update_encoder(
            prev_raw, total_ticks
        )

        current_ticks = abs(total_ticks)

        error = TURN_TARGET_TICKS - current_ticks

        print(
            "Ticks:", current_ticks,
            "| Error:", error
        )

        # STALL DETECTION
        if current_ticks != abs(previous_total):
            last_movement_time = time.ticks_ms()

        if time.ticks_diff(
            time.ticks_ms(),
            last_movement_time
        ) > STALL_TIMEOUT_MS:

            stop_all()
            print("ERROR: Turning motor stalled!")
            return False

        # TIMEOUT PROTECTION
        if time.ticks_diff(
            time.ticks_ms(),
            start_time
        ) > TURN_TIMEOUT_MS:

            stop_all()
            print("ERROR: Turn timeout!")
            return False

        time.sleep_ms(5)

    # STOP MOTORS
    stop_all()

    print("\nStop threshold reached.")

    time.sleep_ms(300)

    # READ ENCODER
    for _ in range(30):

        prev_raw, total_ticks = update_encoder(
            prev_raw, total_ticks
        )

        time.sleep_ms(10)

    # TURN RESULTS

    final_ticks = abs(total_ticks)

    overshoot = final_ticks - TURN_TARGET_TICKS

    track_distance = (
        final_ticks / 4096.0
    ) * WHEEL_CIRCUMFERENCE_MM

    estimated_angle = (
        2 * track_distance / TRACK_SEPARATION_MM
    ) * (180 / math.pi)

    print("\n========== TURN RESULTS ==========")

    print("Theoretical target:", TURN_TARGET_TICKS)
    print("Stop threshold:", STOP_TICKS)
    print("Final encoder ticks:", final_ticks)
    print("Overshoot:", overshoot)
    print("Estimated angle:", round(estimated_angle, 2), "degrees")

    print("==================================\n")

    return True

# SQUARE 

def run_square():

    print("\n====================================")
    print("       AUTONOMOUS SQUARE PATH")
    print("====================================")

    time.sleep(1)

    for side in range(1, 5):

        # FORWARD
        if not drive_straight(side):
            return False

        time.sleep(0.5)

        # 90-DEGREE TURN
        if not turn_right_90(side):
            return False

        time.sleep(0.5)

    return True

# OBSTACLE AVOIDANCE

def run_obstacle_avoidance():

    from vl53l1x import VL53L1X

    tof = VL53L1X(i2c)

    OBSTACLE_LIMIT_MM = 200

    print("\n================================")
    print(" AUTONOMOUS OBSTACLE AVOIDANCE")
    print(" Press USER button to STOP")
    print("================================")

    running = True

    while running:

        if button_pressed():

            running = False

            stop_all()

            print("\nAUTONOMOUS MODE STOPPED!")

            continue

        # READ TOF SENSOR

        distance_mm = tof.read()

        print("Distance:", distance_mm, "mm")

        # OBSTACLE DETECTION

        if distance_mm < OBSTACLE_LIMIT_MM:

            print("\nOBSTACLE DETECTED!")

            stop_all()
            time.sleep_ms(300)

            if button_pressed():

                running = False
                stop_all()

                print("AUTONOMOUS MODE STOPPED!")
                continue

            print("TURNING LEFT")

            turn_left()

            turn_start = time.ticks_ms()
            obstacle_turn_timeout_ms = 8000

            while running:

                if button_pressed():

                    running = False
                    stop_all()

                    print("AUTONOMOUS MODE STOPPED!")
                    break

                distance_mm = tof.read()

                print("Turning - Distance:", distance_mm, "mm")

                if distance_mm >= OBSTACLE_LIMIT_MM:

                    print("OBSTACLE CLEARED!")
                    break

                if time.ticks_diff(
                    time.ticks_ms(), turn_start
                ) > obstacle_turn_timeout_ms:

                    print("TURN TIMEOUT - STOPPING")

                    stop_all()
                    running = False
                    break

                time.sleep_ms(50)

            if not running:
                stop_all()
                continue

            time.sleep_ms(500)

            stop_all()
            time.sleep_ms(300)

            print("Obstacle avoided - Moving forward")

        else:

            forward()

        time.sleep_ms(50)

    stop_all()

# MAIN PROGRAM

stop_all()

print("\n====================================")
print("       ROBOT READY")
print("====================================")
print(" FIRST BUTTON PRESS  : SQUARE PATH")
print(" SECOND BUTTON PRESS : OBSTACLE AVOIDANCE")
print(" THIRD BUTTON PRESS  : STOP")
print("====================================")

# MODE 0 = Waiting for square
# MODE 1 = Waiting for obstacle avoidance
# MODE 2 = Finished / stopped

mode = 0

while True:

    if mode == 0:

        if button_pressed():

            print("\nFIRST BUTTON PRESS!")
            print("STARTING SQUARE PATH...")

            stop_all()

            success = run_square()

            stop_all()

            if success:
                print("\nSQUARE COMPLETED SUCCESSFULLY!")
            else:
                print("\nSQUARE INTERRUPTED - CHECK ERROR")

            print("\nAll motors stopped.")
            print("Press USER again for obstacle avoidance.")

            mode = 1

    elif mode == 1:

        if button_pressed():

            print("\nSECOND BUTTON PRESS!")
            print("STARTING OBSTACLE AVOIDANCE...")

            stop_all()

            try:
                run_obstacle_avoidance()

            except Exception as error:
                stop_all()
                print("OBSTACLE AVOIDANCE ERROR:", error)

            stop_all()

            print("\nALL MOTORS STOPPED.")
            print("PROGRAM FINISHED.")

            mode = 2

    else:

        stop_all()
        time.sleep_ms(100)

    time.sleep_ms(20)
