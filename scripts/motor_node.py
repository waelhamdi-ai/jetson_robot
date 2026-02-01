#!/usr/bin/env python3

import rospy
from std_msgs.msg import Float32
import Jetson.GPIO as GPIO
import time

class MotorNode:
    def __init__(self):
        rospy.init_node('motor_node', anonymous=False)

        # ========== L298N PIN CONFIGURATION ==========
        # Using BOARD pin numbering (physical pin numbers)
        # Change these to match YOUR wiring!
        
        # Left Motor (Motor A)
        self.ENA = 32  # PWM pin for left motor speed (GPIO 12)
        self.IN1 = 29  # Direction pin 1 (GPIO 5)
        self.IN2 = 31  # Direction pin 2 (GPIO 6)
        
        # Right Motor (Motor B)
        self.ENB = 33  # PWM pin for right motor speed (GPIO 13)
        self.IN3 = 35  # Direction pin 1 (GPIO 19)
        self.IN4 = 37  # Direction pin 2 (GPIO 26)

        # ========== GPIO SETUP ==========
        GPIO.setmode(GPIO.BOARD)
        GPIO.setwarnings(False)

        # Setup direction pins as outputs
        GPIO.setup(self.IN1, GPIO.OUT)
        GPIO.setup(self.IN2, GPIO.OUT)
        GPIO.setup(self.IN3, GPIO.OUT)
        GPIO.setup(self.IN4, GPIO.OUT)

        # Setup PWM pins
        GPIO.setup(self.ENA, GPIO.OUT)
        GPIO.setup(self.ENB, GPIO.OUT)

        # Create PWM objects (frequency = 1000 Hz)
        self.pwm_left = GPIO.PWM(self.ENA, 1000)
        self.pwm_right = GPIO.PWM(self.ENB, 1000)

        # Start PWM with 0% duty cycle (stopped)
        self.pwm_left.start(0)
        self.pwm_right.start(0)

        # ========== CONFIGURATION ==========
        self.base_speed = 40  # Base speed (0-100%)
        self.turn_factor = 25  # How much to adjust speed when turning

        # Subscribe to steering commands
        self.sub = rospy.Subscriber("/robot/steering", Float32, self.callback)

        rospy.loginfo("🚗 Motor Node Started with L298N!")
        rospy.loginfo(f"   Left Motor:  ENA={self.ENA}, IN1={self.IN1}, IN2={self.IN2}")
        rospy.loginfo(f"   Right Motor: ENB={self.ENB}, IN3={self.IN3}, IN4={self.IN4}")

        # Cleanup on shutdown
        rospy.on_shutdown(self.cleanup)

    def set_motor_left(self, speed):
        """
        Set left motor speed and direction
        speed: -100 to 100 (negative = backward)
        """
        if speed >= 0:
            GPIO.output(self.IN1, GPIO.HIGH)
            GPIO.output(self.IN2, GPIO.LOW)
        else:
            GPIO.output(self.IN1, GPIO.LOW)
            GPIO.output(self.IN2, GPIO.HIGH)
        
        self.pwm_left.ChangeDutyCycle(min(abs(speed), 100))

    def set_motor_right(self, speed):
        """
        Set right motor speed and direction
        speed: -100 to 100 (negative = backward)
        """
        if speed >= 0:
            GPIO.output(self.IN3, GPIO.HIGH)
            GPIO.output(self.IN4, GPIO.LOW)
        else:
            GPIO.output(self.IN3, GPIO.LOW)
            GPIO.output(self.IN4, GPIO.HIGH)
        
        self.pwm_right.ChangeDutyCycle(min(abs(speed), 100))

    def stop_motors(self):
        """Stop both motors"""
        self.pwm_left.ChangeDutyCycle(0)
        self.pwm_right.ChangeDutyCycle(0)
        GPIO.output(self.IN1, GPIO.LOW)
        GPIO.output(self.IN2, GPIO.LOW)
        GPIO.output(self.IN3, GPIO.LOW)
        GPIO.output(self.IN4, GPIO.LOW)

    def callback(self, msg):
        """
        Receive steering command and control motors
        steering: -1.0 (left) to 1.0 (right)
        """
        steering = msg.data

        # Calculate differential drive speeds
        left_speed = self.base_speed + (steering * self.turn_factor)
        right_speed = self.base_speed - (steering * self.turn_factor)

        # Clamp speeds to valid range
        left_speed = max(0, min(100, left_speed))
        right_speed = max(0, min(100, right_speed))

        # Apply to motors
        self.set_motor_left(left_speed)
        self.set_motor_right(right_speed)

        rospy.logdebug(f"Motors -> L: {left_speed:.0f}% | R: {right_speed:.0f}%")

    def cleanup(self):
        """Clean up GPIO on shutdown"""
        rospy.loginfo("🛑 Stopping motors and cleaning up GPIO...")
        self.stop_motors()
        self.pwm_left.stop()
        self.pwm_right.stop()
        GPIO.cleanup()

if __name__ == "__main__":
    try:
        MotorNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
