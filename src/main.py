# main.py
# ----------------------------------------------------------
# VEX V5 Competition Code - Mecanum Drive + Utility Systems
# Includes: Drive, Intake, Outtake, and PID-controlled Bar
# ----------------------------------------------------------

from vex import *
import math


# ------------------ PID Controller ------------------
class PID:
    def __init__(self, kP=0.0, kI=0.0, kD=0.0, name="PID"):
        self.kP = kP
        self.kI = kI
        self.kD = kD
        self.name = name
        self.setpoint = 0
        self.error = 0
        self.prev_error = 0
        self.integral = 0
        self.derivative = 0
        self.output = 0
        self.integral_limit = 200

    def set_target(self, target):
        self.setpoint = target
        self.integral = 0
        self.prev_error = 0

    def update(self, current_value):
        self.error = self.setpoint - current_value
        self.integral += self.error
        if abs(self.integral) > self.integral_limit:
            self.integral = self.integral_limit * (1 if self.integral > 0 else -1)
        self.derivative = self.error - self.prev_error
        self.prev_error = self.error
        self.output = (self.kP * self.error) + (self.kI * self.integral) + (self.kD * self.derivative)
        return self.output# drive.py

# ------------------ Mecanum Drive (Updated for 2L/2R) ------------------
class MecanumDrive:
    # Now accepts a list of left motors and a list of right motors
    def __init__(self, left_motors, right_motors):
        self.left_motors = left_motors  # [FL, BL]
        self.right_motors = right_motors # [FR, BR]
        self.all_motors = self.left_motors + self.right_motors

    def set_power(self, fl, bl, fr, br):
        """Set drive power in percent (direct). FL, BL, FR, BR order."""
        self.left_motors[0].spin(FORWARD, fl, PERCENT)  # FL
        self.left_motors[1].spin(FORWARD, bl, PERCENT)  # BL
        self.right_motors[0].spin(FORWARD, fr, PERCENT) # FR
        self.right_motors[1].spin(FORWARD, br, PERCENT) # BR

    def stop(self):
        for m in self.all_motors:
            m.stop(BRAKE)

    def average_position(self):
        # Sums all 4 motor positions
        total = sum(m.position(DEGREES) for m in self.all_motors)
        return total / 4

    def reset_encoders(self):
        for m in self.all_motors:
            m.set_position(0, DEGREES)


# ------------------ Autonomous Helpers (Logic Updated for 4-wheel) ------------------

def drive_forward(drive, distance_in, wheel_diameter=4.125, pid_constants=(0.35,0.0,0.25)):
    drive.reset_encoders()
    pid = PID(*pid_constants, name="DrivePID")
    degrees_target = (distance_in / (math.pi * wheel_diameter)) * 360
    pid.set_target(degrees_target)

    while True:
        avg_pos = drive.average_position()
        power = pid.update(avg_pos)
        power = max(min(power, 100), -100)
        # All motors forward/backward
        drive.set_power(power, power, power, power)
        if abs(pid.error) < 10:
            break
        wait(20, MSEC)
    drive.stop()


def drive_backward(drive, distance_in, wheel_diameter=4.125, pid_constants=(0.35,0.0,0.25)):
    # Simply call drive_forward with a negative distance
    drive_forward(drive, -distance_in, wheel_diameter, pid_constants)


def strafe_left(drive, distance_in, wheel_diameter=4.125, pid_constants=(0.35,0.0,0.25)):
    drive.reset_encoders()
    pid = PID(*pid_constants, name="StrafePID")
    degrees_target = (distance_in / (math.pi * wheel_diameter)) * 360
    pid.set_target(degrees_target)

    while True:
        avg_pos = drive.average_position()
        power = pid.update(avg_pos)
        power = max(min(power, 100), -100)
        
        # Standard 4-wheel mecanum strafe left (FL/BR negative, FR/BL positive)
        fl = -power
        bl = power
        fr = power
        br = -power
        
        drive.set_power(fl, bl, fr, br)
        if abs(pid.error) < 10:
            break
        wait(20, MSEC)
    drive.stop()


def strafe_right(drive, distance_in, wheel_diameter=4.125, pid_constants=(0.35,0.0,0.25)):
    drive.reset_encoders()
    pid = PID(*pid_constants, name="StrafePID")
    degrees_target = (distance_in / (math.pi * wheel_diameter)) * 360
    pid.set_target(degrees_target)

    while True:
        avg_pos = drive.average_position()
        power = pid.update(avg_pos)
        power = max(min(power, 100), -100)
        
        # Standard 4-wheel mecanum strafe right (FL/BR positive, FR/BL negative)
        fl = power
        bl = -power
        fr = -power
        br = power
        
        drive.set_power(fl, bl, fr, br)
        if abs(pid.error) < 10:
            break
        wait(20, MSEC)
    drive.stop()


# ------------------ Turn Functions ------------------
def turn_left(drive, degrees, wheel_diameter=4.125, pid_constants=(0.35,0.0,0.25)):
    drive.reset_encoders()
    pid = PID(*pid_constants, name="TurnLeftPID")
    degrees_target = degrees * 1.5
    pid.set_target(degrees_target)

    while True:
        avg_pos = drive.average_position()
        power = pid.update(avg_pos)
        power = max(min(power, 80), -80)
        
        # Left wheels backward (-), Right wheels forward (+)
        fl = -power
        bl = -power
        fr = power
        br = power
        
        drive.set_power(fl, bl, fr, br)
        if abs(pid.error) < 10:
            break
        wait(20, MSEC)
    drive.stop()


def turn_right(drive, degrees, wheel_diameter=4.125, pid_constants=(0.35,0.0,0.25)):
    drive.reset_encoders()
    pid = PID(*pid_constants, name="TurnRightPID")
    degrees_target = degrees * 1.5
    pid.set_target(degrees_target)

    while True:
        avg_pos = drive.average_position()
        power = pid.update(avg_pos)
        power = max(min(power, 80), -80)
        
        # Left wheels forward (+), Right wheels backward (-)
        fl = power
        bl = power
        fr = -power
        br = -power
        
        drive.set_power(fl, bl, fr, br)
        if abs(pid.error) < 10:
            break
        wait(20, MSEC)
    drive.stop()

# utilities.py

class Intake:
    def __init__(self, motor: Motor):
        self.motor = motor
        self.motor.set_stopping(BRAKE)

    def spin_out(self, power=100):
        """Spin intake outward continuously."""
        self.motor.spin(FORWARD, power, PERCENT)

    def spin_in(self, power=100):
        """Spin intake inward continuously."""
        self.motor.spin(REVERSE, power, PERCENT)

    def move_turns(self, turns: float, speed=100):
        """Run intake for a set number of turns."""
        self.motor.spin_for(FORWARD, turns, TURNS, True)

    def stop(self):
        """Stop intake motor."""
        self.motor.stop()


class Outtake:
    def __init__(self, motor: Motor):
        self.motor = motor
        self.motor.set_stopping(BRAKE)

    def spin_in(self, power=100):
        """Spin outtake inward continuously."""
        self.motor.spin(FORWARD, power, PERCENT)

    def spin_out(self, power=100):
        """Spin outtake outward continuously."""
        self.motor.spin(REVERSE, power, PERCENT)

    def move_turns(self, turns: float, speed=100):
        """Run outtake for a set number of turns."""
        self.motor.spin_for(FORWARD, turns, TURNS, True)

    def stop(self):
        """Stop outtake motor."""
        self.motor.stop()


class Bar:
    def __init__(self, motor: Motor):
        self.motor = motor
        self.motor.set_stopping(HOLD)
        self.motor.reset_position()

        # Initialize PID (you can tune these later)
        self.pid = PID(kP=0.6, kI=0.0, kD=0.3, name="BarPID")
        self.target_deg = 0
        self.pid_active = False

    def set_target(self, degrees: float):
        """Set a target position (degrees) for the PID to hold."""
        self.target_deg = degrees
        self.pid.set_target(degrees)
        self.pid_active = True

    def update_pid(self):
        """Call this periodically (in driver or auton loop) to run PID."""
        if not self.pid_active:
            return

        current_pos = self.motor.position(DEGREES)
        power = self.pid.update(current_pos)
        power = max(min(power, 100), -100)  # Clamp to ±100%
        self.motor.spin(FORWARD, power, PERCENT)

    # REMOVED: move_to_degree and move_by_degree because they were blocking
    # (used 'True' in spin_to_position) and conflicted with the continuous PID loop.

    def hold_position(self):
        """Engage PID to hold current bar position."""
        current = self.motor.position(DEGREES)
        self.set_target(current)
        self.pid_active = True

    def stop(self):
        """Stop bar and disable PID."""
        self.pid_active = False
        self.motor.stop()

class Treads:
    def __init__(self, motor: Motor):
        self.motor = motor
        self.motor.set_stopping(BRAKE) # Use BRAKE for quick stops

    def spin_forward(self, power=100):
        """Spin treads forward continuously."""
        self.motor.spin(FORWARD, power, PERCENT)

    def spin_reverse(self, power=100):
        """Spin treads reverse continuously."""
        self.motor.spin(REVERSE, power, PERCENT)

    def stop(self):
        """Stop treads motor."""
        self.motor.stop()

# autonomous_routines.py
# High-level autonomous sequences

def auton(drive):
    drive_forward()
    drive_backward

# ------------------ Brain & Controller ------------------
brain = Brain()
controller = Controller()

# ------------------ Drive Motor Setup ------------------
# (Adjust ports and reversals if needed)
front_left   = Motor(Ports.PORT5, GearSetting.RATIO_18_1, False) # FL
back_left    = Motor(Ports.PORT6, GearSetting.RATIO_18_1, False) # BL
front_right  = Motor(Ports.PORT20, GearSetting.RATIO_18_1, True)  # FR
back_right   = Motor(Ports.PORT7, GearSetting.RATIO_18_1, True)  # BR

left_motors  = [front_left, back_left]
right_motors = [front_right, back_right]

# ------------------ Utility Motor Setup ------------------
intake_motor  = Motor(Ports.PORT10, GearSetting.RATIO_18_1, False)
outtake_motor = Motor(Ports.PORT4, GearSetting.RATIO_18_1, False)
bar_motor     = Motor(Ports.PORT8, GearSetting.RATIO_18_1, False)
treads_motor  = Motor(Ports.PORT2, GearSetting.RATIO_18_1, False)

# ------------------ Subsystem Initialization ------------------
drive   = MecanumDrive(left_motors, right_motors)
intake  = Intake(intake_motor)
outtake = Outtake(outtake_motor)
bar     = Bar(bar_motor)
treads_system = Treads(treads_motor)

# ------------------ Driver Control ------------------
def driver_control():
    brain.screen.clear_screen()
    brain.screen.print("Driver Control Active")

    while True:
        # --- Joystick Axes ---
        forward = controller.axis3.position()  # Left stick vertical
        strafe  = controller.axis4.position()  # Left stick horizontal
        rotate  = controller.axis1.position()  # Right stick horizontal

        # --- Mecanum Drive Control ---
        fl_power = max(min(forward + strafe + rotate, 100), -100)
        bl_power = max(min(forward - strafe + rotate, 100), -100)
        fr_power = max(min(forward - strafe - rotate, 100), -100)
        br_power = max(min(forward + strafe - rotate, 100), -100)

        drive.set_power(fl_power, bl_power, fr_power, br_power)

        if controller.buttonR1.pressing():
            intake.spin_in(100)
            treads_system.spin_reverse(30) 
            outtake.spin_in(50)

        elif controller.buttonR2.pressing():
            # SCORING/EJECT MODE: All motor commands directly in the 'elif' block
            # Intake & Treads spin inwards (same as intake mode)
            intake.spin_in(100)
            treads_system.spin_forward(30)
            
            # Outtake FLIPS to spin FORWARD for scoring
            outtake.spin_in(50) 
            
        else:
            # Stop all utility motors when neither button is pressed
            intake.stop()
            outtake.stop()
            treads_system.stop()

# --- Bar Control (L1 = up, L2 = down) ---
        if controller.buttonL1.pressing():
            bar.set_target(bar.target_deg + 5)
        elif controller.buttonL2.pressing():

            bar.set_target(bar.target_deg - 5)
        else:
            bar.hold_position()

        # Update PID loop for bar
        bar.update_pid() 

        wait(20, MSEC)
# ------------------ Autonomous ------------------
def autonomous():
    brain.screen.clear_screen()
    brain.screen.print("Autonomous Running")
    auton(drive, intake, outtake, bar)
    brain.screen.new_line()
    brain.screen.print("Autonomous Complete")

# ------------------ Competition Setup ------------------
comp = Competition(driver_control, autonomous)

# ------------------ Pre-Autonomous ------------------
def pre_auton():
    brain.screen.clear_screen()
    brain.screen.print("Pre-Autonomous Initialized")

pre_auton()
