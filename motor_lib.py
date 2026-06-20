"""
------------------------------------------------------------------
Shared hardware classes for the leader/follower Core Hex Motor rig.
Import this module from both leader_main.py and follower_main.py.
------------------------------------------------------------------
Motor: REV Robotics Core Hex Motor (REV-41-1300)
Source: https://www.revrobotics.com/rev-41-1300/

    Voltage:          12V DC
    Free Speed:       125 RPM (at output shaft)
    Stall Torque:     3.2 N-m
    Stall Current:    4.4 A
    Gear Ratio:       72:1 (internal)
    Encoder:          12-pole magnetic quadrature
       - At the motor: 4 counts/rev
       - At the output: 288 counts/rev (already includes 72:1 reduction)
    Encoder is 3.3V/5V compatible -> safe to power from Pico 3V3(OUT).
    Channel A leads Channel B when positive voltage is applied to M+.
------------------------------------------------------------------
Driver: 7A Dual-Channel DC Motor Driver (DFRobot DRI0041/DRI0042 or
equivalent L298-replacement board) - one per Pico, drives 2 motors
Source: https://wiki.dfrobot.com/dri0041/

    Voltage supply:         7-24V DC (abs. limit 6.5-27V)
    Max continuous current:  7A per channel
    Peak current:            50A
    Logic level:             3.3V/5V compatible
                              (HIGH: 3.0-6.5V, LOW: 0-0.8V)
    Speed control:           PWM (min valid pulse width 5us)

    Pinout (per channel):
       ENA/ENB   -> PWM speed input
       IN1/IN2   -> Motor1 direction inputs
       IN3/IN4   -> Motor2 direction inputs
       OUT1/OUT2 -> Motor1 +/-
       OUT3/OUT4 -> Motor2 +/-
------------------------------------------------------------------
"""

from machine import Pin, PWM

PWM_FREQ_HZ = 20000          # RP2040 PWM, well within the driver's range
PWM_DUTY_MAX = 65535         # machine.PWM duty_u16 full scale

# ---------------- Core Hex Motor (REV-41-1300) constants ----------------
CORE_HEX_FREE_SPEED_RPM  = 125.0   # free speed at output shaft, 12V
CORE_HEX_STALL_TORQUE_NM = 3.2     # N-m
CORE_HEX_STALL_CURRENT_A = 4.4     # A
CORE_HEX_GEAR_RATIO      = 72.0    # internal gearbox ratio
CORE_HEX_CPR_OUTPUT      = 288.0   # encoder counts/rev AT THE OUTPUT SHAFT
CORE_HEX_CPR_MOTOR       = 4.0     # encoder counts/rev at the bare motor shaft

# ---------------- 7A Dual-Channel DC Motor Driver constants ----------------
DRIVER_MAX_CONTINUOUS_A = 7.0      # A, per channel
DRIVER_PEAK_A           = 50.0     # A, peak


# ------------------------------------------------------------------
# Simple PID, ported from the original SimplePID class
# ------------------------------------------------------------------
class SimplePID:
    def __init__(self, kp=1.0, kd=0.0, ki=0.0, umax=255.0):
        self.kp = kp
        self.kd = kd
        self.ki = ki
        self.umax = umax
        self.eprev = 0.0
        self.eintegral = 0.0

    def set_params(self, kp, kd, ki, umax):
        self.kp = kp
        self.kd = kd
        self.ki = ki
        self.umax = umax

    def evaluate(self, value, target, delta_t):
        # error
        e = target - value

        dedt = (e - self.eprev) / delta_t if delta_t > 0 else 0.0
        self.eintegral = self.eintegral + e * delta_t
        u = self.kp * e + self.kd * dedt + self.ki * self.eintegral

        # motor power (0..umax)
        pwr = abs(u)
        if pwr > self.umax:
            pwr = self.umax

        # motor direction
        direction = 1 if u >= 0 else -1

        self.eprev = e
        return int(pwr), direction


# ------------------------------------------------------------------
# Motor driver wrapper: drives one channel of the 7A driver
#   pwm  -> ENA/ENB (speed, via duty_u16)
#   in1  -> IN1/IN3 (direction)
#   in2  -> IN2/IN4 (direction)
# Truth table: IN1=H,IN2=L -> forward | IN1=L,IN2=H -> reverse
#              IN1=L,IN2=L -> coast/brake (both low)
# ------------------------------------------------------------------
class MotorChannel:
    def __init__(self, pwm_pin, in1_pin, in2_pin):
        self.pwm = PWM(Pin(pwm_pin))
        self.pwm.freq(PWM_FREQ_HZ)
        self.pwm.duty_u16(0)
        self.in1 = Pin(in1_pin, Pin.OUT)
        self.in2 = Pin(in2_pin, Pin.OUT)
        self.in1.value(0)
        self.in2.value(0)

    def set(self, direction, pwr_0_255):
        # scale 0-255 (PID range) up to duty_u16's 0-65535
        duty = int((pwr_0_255 / 255.0) * PWM_DUTY_MAX)
        if duty > PWM_DUTY_MAX:
            duty = PWM_DUTY_MAX
        if duty < 0:
            duty = 0
        self.pwm.duty_u16(duty)

        if direction == 1:
            self.in1.value(1)
            self.in2.value(0)
        elif direction == -1:
            self.in1.value(0)
            self.in2.value(1)
        else:
            self.in1.value(0)
            self.in2.value(0)


# ------------------------------------------------------------------
# Quadrature encoder reader (1x decoding: counts channel A rising
# edges, reads channel B to determine direction). The Core Hex
# encoder supports full 4x decoding if more resolution is needed.
# ------------------------------------------------------------------
class Encoder:
    def __init__(self, enca_pin, encb_pin):
        self.posi = 0
        self.enca = Pin(enca_pin, Pin.IN, Pin.PULL_UP)
        self.encb = Pin(encb_pin, Pin.IN, Pin.PULL_UP)
        self.enca.irq(trigger=Pin.IRQ_RISING, handler=self._on_rising)

    def _on_rising(self, pin):
        if self.encb.value() > 0:
            self.posi += 1
        else:
            self.posi -= 1

    def read(self):
        return self.posi
