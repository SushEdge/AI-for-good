"""
------------------------------------------------------------------
FOLLOWER Pico (MicroPython)

Drives motors 2 and 3 directly via its own 7A driver board.
Receives target positions for motors 2/3 from the LEADER Pico over
UART, runs its own local PID loop against those targets, and sends
its encoder positions back to the leader each loop.

Wire UART0 TX (GP0) -> leader UART0 RX (GP1)
Wire UART0 RX (GP1) -> leader UART0 TX (GP0)
Common GND between leader and follower required.

See motor_lib.py for Core Hex Motor / 7A driver specs and shared
hardware classes (SimplePID, MotorChannel, Encoder).
------------------------------------------------------------------
"""

from machine import UART, Pin
import utime
from motor_lib import SimplePID, MotorChannel, Encoder

# ---------------- Pin assignment (edit to match your wiring) ----------------
# Motor 2 (local to follower)
M2_PWM_PIN  = 6
M2_IN1_PIN  = 7
M2_IN2_PIN  = 8
M2_ENCA_PIN = 2
M2_ENCB_PIN = 3

# Motor 3 (local to follower)
M3_PWM_PIN  = 10
M3_IN1_PIN  = 11
M3_IN2_PIN  = 12
M3_ENCA_PIN = 14
M3_ENCB_PIN = 15

# UART link to leader
UART_ID   = 0
UART_TX   = 0   # GP0
UART_RX   = 1   # GP1
UART_BAUD = 115200

NMOTORS_LOCAL = 2

motors = [
    MotorChannel(M2_PWM_PIN, M2_IN1_PIN, M2_IN2_PIN),
    MotorChannel(M3_PWM_PIN, M3_IN1_PIN, M3_IN2_PIN),
]

encoders = [
    Encoder(M2_ENCA_PIN, M2_ENCB_PIN),
    Encoder(M3_ENCA_PIN, M3_ENCB_PIN),
]

pids = [SimplePID(kp=1.0, kd=0.1, ki=0.0, umax=255.0) for _ in range(NMOTORS_LOCAL)]

uart = UART(UART_ID, baudrate=UART_BAUD, tx=Pin(UART_TX), rx=Pin(UART_RX))

# targets received from the leader for motors 2/3
target = [0, 0]


def read_targets_from_leader():
    """
    Expects "t2,t3\n" from the leader. If nothing new arrived,
    target[] simply holds its previous values.
    """
    if uart.any():
        try:
            line = uart.readline()
            if line:
                parts = line.decode().strip().split(",")
                if len(parts) == 2:
                    target[0] = int(parts[0])
                    target[1] = int(parts[1])
        except (ValueError, UnicodeError):
            pass  # ignore a malformed/partial line, keep stale targets


def send_positions_to_leader(pos):
    msg = "{},{}\n".format(pos[0], pos[1])
    uart.write(msg)


def main():
    prev_t = utime.ticks_us()

    while True:
        curr_t = utime.ticks_us()
        delta_t = utime.ticks_diff(curr_t, prev_t) / 1.0e6
        prev_t = curr_t

        read_targets_from_leader()

        pos = [encoders[0].read(), encoders[1].read()]

        for k in range(NMOTORS_LOCAL):
            pwr, direction = pids[k].evaluate(pos[k], target[k], delta_t)
            motors[k].set(direction, pwr)

        send_positions_to_leader(pos)

        utime.sleep_ms(10)


if __name__ == "__main__":
    main()
