"""
------------------------------------------------------------------
LEADER Pico (MicroPython)

Drives motors 0 and 1 directly via its own 7A driver board.
Computes targets for all 4 motors, sends motor 2/3 targets to the
FOLLOWER Pico over UART, and reads back motor 2/3 encoder positions
each loop -- mirroring the original Arduino sketch's I2C exchange,
but over UART since stock MicroPython has no I2C slave/follower mode.

Wire UART0 TX (GP0) -> follower UART0 RX (GP1)
Wire UART0 RX (GP1) -> follower UART0 TX (GP0)
Common GND between leader and follower required.

See motor_lib.py for Core Hex Motor / 7A driver specs and shared
hardware classes (SimplePID, MotorChannel, Encoder).
------------------------------------------------------------------
"""

from machine import UART, Pin
import utime
from motor_lib import SimplePID, MotorChannel, Encoder, CORE_HEX_CPR_OUTPUT, CORE_HEX_FREE_SPEED_RPM

# ---------------- Pin assignment (edit to match your wiring) ----------------
# Motor 0 (local)
M0_PWM_PIN  = 6
M0_IN1_PIN  = 7
M0_IN2_PIN  = 8
M0_ENCA_PIN = 2
M0_ENCB_PIN = 3

# Motor 1 (local)
M1_PWM_PIN  = 10
M1_IN1_PIN  = 11
M1_IN2_PIN  = 12
M1_ENCA_PIN = 14
M1_ENCB_PIN = 15

# UART link to follower
UART_ID   = 0
UART_TX   = 0   # GP0
UART_RX   = 1   # GP1
UART_BAUD = 115200

NMOTORS_LOCAL = 2
NMOTORS_TOTAL = 4

motors = [
    MotorChannel(M0_PWM_PIN, M0_IN1_PIN, M0_IN2_PIN),
    MotorChannel(M1_PWM_PIN, M1_IN1_PIN, M1_IN2_PIN),
]

encoders = [
    Encoder(M0_ENCA_PIN, M0_ENCB_PIN),
    Encoder(M1_ENCA_PIN, M1_ENCB_PIN),
]

pids = [SimplePID(kp=1.0, kd=0.1, ki=0.0, umax=255.0) for _ in range(NMOTORS_LOCAL)]

uart = UART(UART_ID, baudrate=UART_BAUD, tx=Pin(UART_TX), rx=Pin(UART_RX))

# targets for all 4 motors; target[0],[1] drive local motors,
# target[2],[3] get sent to the follower
target_f = [0.0, 0.0, 0.0, 0.0]
target = [0, 0, 0, 0]

# positions for all 4 motors; pos[0],[1] read locally,
# pos[2],[3] come back from the follower over UART
pos = [0, 0, 0, 0]


def set_target(t, delta_t):
    """
    Drive all 4 motors through a repeating 12s cycle:
      0-4s:  hold
      4-8s:  move forward
      8-12s: move back
    Matches the original setTarget() logic, extended to 4 motors and
    with motors 2/3 inverted in sign (as in the original sketch).
    """
    position_change = [0.0, 0.0, 0.0, 0.0]

    # Core Hex Motor: 288 encoder counts per OUTPUT shaft revolution
    # (the 72:1 internal gear reduction is already baked into this number).
    pulses_per_turn = CORE_HEX_CPR_OUTPUT

    # If your drivetrain converts output-shaft rotations to linear
    # distance, set the wheel circumference (in meters) here.
    wheel_circumference_m = 3.5368  # replace with PI * wheel_diameter_m
    pulses_per_meter = pulses_per_turn * wheel_circumference_m

    t = t % 12.0  # time is in seconds

    # Cap commanded velocity at the motor's free speed (125 RPM at output).
    max_velocity = (CORE_HEX_FREE_SPEED_RPM / 60.0) * wheel_circumference_m
    velocity = 0.25  # m/s commanded speed
    if velocity > max_velocity:
        velocity = max_velocity

    if t < 4:
        pass
    elif t < 8:
        for k in range(4):
            position_change[k] = velocity * delta_t * pulses_per_meter
    else:
        for k in range(4):
            position_change[k] = -velocity * delta_t * pulses_per_meter

    for k in range(4):
        target_f[k] += position_change[k]

    target[0] = int(target_f[0])
    target[1] = int(target_f[1])
    target[2] = int(-target_f[2])   # inverted, as in the original sketch
    target[3] = int(-target_f[3])   # inverted, as in the original sketch


def send_targets_to_follower():
    # Simple text framing: "t2,t3\n"
    msg = "{},{}\n".format(target[2], target[3])
    uart.write(msg)


def read_positions_from_follower():
    """
    Non-blocking-ish read: pulls whatever line(s) are available.
    Expects "p2,p3\n" from the follower. Keeps the last complete
    line seen this call; if nothing new arrived, pos[2]/pos[3]
    simply hold their previous values (same staleness behavior as
    the original Wire.requestFrom() call would have if the follower
    hadn't updated yet).
    """
    if uart.any():
        try:
            line = uart.readline()
            if line:
                parts = line.decode().strip().split(",")
                if len(parts) == 2:
                    pos[2] = int(parts[0])
                    pos[3] = int(parts[1])
        except (ValueError, UnicodeError):
            pass  # ignore a malformed/partial line, keep stale values


def main():
    prev_t = utime.ticks_us()

    while True:
        curr_t = utime.ticks_us()
        delta_t = utime.ticks_diff(curr_t, prev_t) / 1.0e6
        prev_t = curr_t

        set_target(utime.ticks_ms() / 1000.0, delta_t)

        # send this loop's targets for motors 2/3 to the follower
        send_targets_to_follower()

        # local encoder reads for motors 0/1
        pos[0] = encoders[0].read()
        pos[1] = encoders[1].read()

        # pick up whatever position update the follower last sent
        read_positions_from_follower()

        # drive local motors 0/1
        for k in range(NMOTORS_LOCAL):
            pwr, direction = pids[k].evaluate(pos[k], target[k], delta_t)
            motors[k].set(direction, pwr)

        print(target[0], target[1], target[2], target[3],
              pos[0], pos[1], pos[2], pos[3])

        utime.sleep_ms(10)


if __name__ == "__main__":
    main()
