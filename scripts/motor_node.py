#!/usr/bin/env python3

import rospy
from std_msgs.msg import Float32

class MotorNode:
    def __init__(self):
        rospy.init_node('motor_node', anonymous=False)
        
        # Subscribe to the steering topic from the Brain Node
        self.sub = rospy.Subscriber("/robot/steering", Float32, self.callback)
        
        # Configuration
        self.base_speed = 0.3  # 30% speed
        
        rospy.loginfo("🚗 Motor Node Started! Ready to move.")

    def callback(self, msg):
        steering = msg.data  # Value between -1.0 (Left) and 1.0 (Right)
        
        # Logic to calculate left and right motor speeds
        # If steering is 0 (straight), both motors run at base_speed
        # If steering is positive (right), left motor goes faster or right motor slows down
        
        left_motor = self.base_speed + (steering * 0.2)
        right_motor = self.base_speed - (steering * 0.2)
        
        # Ensure values stay between 0 and 1.0
        left_motor = max(0, min(1.0, left_motor))
        right_motor = max(0, min(1.0, right_motor))
        
        self.move_robot(left_motor, right_motor)

    def move_robot(self, left, right):
        """
        INSERT YOUR HARDWARE CODE HERE
        Example for PCA9685:
        pwm.set_pwm(0, 0, int(left * 4095))
        pwm.set_pwm(1, 0, int(right * 4095))
        """
        # For now, we just print the values to the terminal
        # rospy.loginfo(f"Motors -> Left: {left:.2f} | Right: {right:.2f}")
        pass

if __name__ == "__main__":
    try:
        MotorNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
