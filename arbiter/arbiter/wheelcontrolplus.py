#!/usr/bin/env python3
#
#   wheelcontrol_skeleton.py
#
#   Node:       /wheelcontrol
#   Publish:    /wheel_state            sensor_msgs/JointState
#               /wheel_desired          sensor_msgs/JointState
#   Subscribe:  /wheel_command          sensor_msgs/JointState
#
#   Other Inputs:   Encoder Channels (GPIO)
#   Other Outputs:  Motor Driver Commands (via I2C)
#
import rclpy
import smbus
import traceback

from math import pi

from arbiter.encoder import Encoder
from arbiter.driver  import Driver
from arbiter.gyro    import Gyro

from rclpy.node         import Node
from sensor_msgs.msg    import JointState

#
#   Constants
#
# Left/right definitions
LEFT   = 0
RIGHT  = 1
MOTORS = 2

LEFTNAME  = 'leftwheel'
RIGHTNAME = 'rightwheel'
MOTORNUM  = {LEFTNAME:LEFT, RIGHTNAME:RIGHT}
assert MOTORS == len(MOTORNUM)

# Desired loop rates
SERVORATE    = 200.0            
PUBLISHRATE  =  50.0
PUBLISHCYCLE = int(SERVORATE / PUBLISHRATE)

LEFT_ENCODER_COUNT  = 790.0
RIGHT_ENCODER_COUNT = 790.0

LEFT_WHEEL_SCALE  = (2.0 * pi) / (LEFT_ENCODER_COUNT)
RIGHT_WHEEL_SCALE = (2.0 * pi) / (RIGHT_ENCODER_COUNT)

TIMEOUT = 0.12
MAX_V = 25.0
MAX_A = 30.0

PWM_SLOPE = 12.0

AVG_PWM = 45
PWM_X_INT_L = AVG_PWM
PWM_X_INT_R = AVG_PWM
MAX_PWM = 255.0

T_FILTER = 0.1
T_FEEDBACK = 0.1
MAX_ERROR = pi


#
#   Utilities
#
def sat(x, limit):
    # Saturate the value to +/- the limit. 
    return min(max(x, -limit), limit)

def inflate(x, offset):
    # Add the offset in each direction, leaving just a tiny deadband.
    if   (x >  1.0): return (x + offset)
    elif (x < -1.0): return (x - offset)
    else:            return (x)


#
#   Wheel Control Node Class
#
class WheelControlNode(Node):
    # Initialization.
    def __init__(self, name):
        # Initialize the node, naming it as specified
        super().__init__(name)

        # Incoming commands.
        self.cmdvel  = [0.0, 0.0]
        self.cmdtime = [self.get_clock().now(), self.get_clock().now()]

        # Initialize any other state variables.
        # FIXME: WHAT VARIABLES DO YOU NEED TO INITIALIZE/SAVE?
        self.pos = [0.0, 0.0]
        self.vel = [0.0, 0.0]
        self.last_pos = [0.0, 0.0]

        self.pos_des = [0.0, 0.0]
        self.vel_des = [0.0, 0.0]
        self.pwm_des = [0.0, 0.0]

        self.pubcount = 0               # Publishing counter

        # Connect to the I2C bus #1.
        i2cbus = smbus.SMBus(1)
        
        # Initialize the I/O objects for the encoders/gyro/motors.
        self.encoder = Encoder()
        self.gyro = Gyro(i2cbus)
        self.driver = Driver(i2cbus)

        # Create object variables for omega and phi
        self.omega = 0
        self.phi = 0

        # Create the publishers for the actual and (internal) desired.
        self.pubdes = self.create_publisher(JointState, 'wheel_desired', 10)
        self.pubact = self.create_publisher(JointState, 'wheel_state',   10)

        # Create a subscriber to listen to wheel commands.
        self.subcmd = self.create_subscription(
            JointState, 'wheel_command', self.cb_cmdmsg, 10)

        # Create the timer to drive the node.
        self.lastnow = self.get_clock().now()
        self.timer   = self.create_timer(1/SERVORATE, self.cb_timer)
        rate         = 1e9 / self.timer.timer_period_ns

        # Report and return.
        self.get_logger().info("Wheel control running at %fHz" % rate)

    # Shutdown
    def shutdown(self):
        # Destroy the timer.
        self.timer.destroy()

        # Clean up the low level.
        self.driver.shutdown()
        self.encoder.shutdown()

        # Finally, shut down the node.
        self.destroy_node()


    # Command subscription callback
    def cb_cmdmsg(self, msg):
        # Check the message structure.
        assert len(msg.name) == len(msg.velocity), \
            "Wheel command msg name/velocity must have same length"

        # Note the current time (to timeout the command).
        now = self.get_clock().now()

        # Extract and save the velocity commands at this time.
        for i in range(len(msg.name)):
            mtr = MOTORNUM[msg.name[i]]
            # First set the velocity, then mark the time (so we don't
            # temporarily declare an old command as new).
            self.cmdvel[mtr]  = msg.velocity[i]
            self.cmdtime[mtr] = now


    # Timer callback
    def cb_timer(self):        
        # Grab the current time and measure dt.
        now = self.get_clock().now()
        dt  = (now - self.lastnow).nanoseconds * 1e-9
        self.lastnow = now
        assert dt > 0.0, f"Timer did not advance time (dt = {dt}s)!"

        # Integrate angular velocity into angular position
        (self.omega, _) = self.gyro.read()
        self.phi += dt * self.omega

        left_counts = self.encoder.left()
        right_counts = self.encoder.right()

        self.pos[LEFT] = left_counts * LEFT_WHEEL_SCALE
        self.pos[RIGHT] = right_counts * RIGHT_WHEEL_SCALE

        raw_vel_left = (self.pos[LEFT] - self.last_pos[LEFT]) / dt
        raw_vel_right = (self.pos[RIGHT] - self.last_pos[RIGHT]) / dt

        self.vel[LEFT] = self.vel[LEFT] + (dt / T_FILTER) * (raw_vel_left - self.vel[LEFT])
        self.vel[RIGHT] = self.vel[RIGHT] + (dt / T_FILTER) * (raw_vel_right - self.vel[RIGHT])

        self.last_pos[LEFT] = self.pos[LEFT]
        self.last_pos[RIGHT] = self.pos[RIGHT]

        for mtr in [LEFT, RIGHT]:
            time = (now - self.cmdtime[mtr]).nanoseconds * 1e-9
            if time > TIMEOUT:
                v_cmd = 0.0
            else:
                v_cmd = self.cmdvel[mtr]
            
            dv = v_cmd - self.vel_des[mtr]
            if dv > MAX_A * dt:
                self.vel_des[mtr] += MAX_A * dt
            elif dv < -MAX_A * dt:
                self.vel_des[mtr] -= MAX_A * dt
            else:
                self.vel_des[mtr] = v_cmd
            
            self.vel_des[mtr] = sat(self.vel_des[mtr], MAX_V)
            self.pos_des[mtr] = self.pos_des[mtr] + self.vel_des[mtr] * dt
            self.pos_des[mtr] = min(max(self.pos_des[mtr], self.pos[mtr] - MAX_ERROR), self.pos[mtr] + MAX_ERROR)

            feedback_v = (self.pos_des[mtr] - self.pos[mtr]) / T_FEEDBACK
            pwm = PWM_SLOPE * (self.vel_des[mtr] + feedback_v)
            if (self.vel_des[mtr] + feedback_v) > 0:
                if mtr == LEFT:
                    pwm += PWM_X_INT_L
                else:
                    pwm += PWM_X_INT_R
            if (self.vel_des[mtr] + feedback_v) < 0:
                if mtr == LEFT:
                    pwm -= PWM_X_INT_L
                else:
                    pwm -= PWM_X_INT_R
            self.pwm_des[mtr] = sat(pwm, MAX_PWM)


        # Send the PWM.
        try:
            self.driver.pwm(self.pwm_des[LEFT], self.pwm_des[RIGHT])
        except:
            self.get_logger().warn("Unable to commmand PWM!")

        # Publish the actual and desired wheel states.  The number
        # position/velocity/efforts elements should either match the
        # number of names or be zero.
        self.pubcount = (self.pubcount + 1) % PUBLISHCYCLE
        if not self.pubcount:
            # Publish actual state (including gyro)
            msg = JointState()
            msg.header.stamp = now.to_msg()
            msg.name         = [LEFTNAME, RIGHTNAME, 'gyro']
            msg.position     = [self.pos[LEFT], self.pos[RIGHT], self.phi]
            msg.velocity     = [self.vel[LEFT], self.vel[RIGHT], self.omega]
            msg.effort       = []
            self.pubact.publish(msg)

            # Publish desired state (wheels only)
            msg = JointState()
            msg.header.stamp = now.to_msg()
            msg.name         = [LEFTNAME, RIGHTNAME]
            msg.position     = [self.pos_des[LEFT], self.pos_des[RIGHT]]
            msg.velocity     = [self.vel_des[LEFT], self.vel_des[RIGHT]]
            msg.effort       = [self.pwm_des[LEFT], self.pwm_des[RIGHT]]
            self.pubdes.publish(msg)


#
#   Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Instantiate the DEMO node.
    node = WheelControlNode('wheelcontrol')

    # Spin the node until interrupted.
    try:
        rclpy.spin(node)
    except BaseException as ex:
        print("Ending due to exception: %s" % repr(ex))
        traceback.print_exc()

    # Shutdown the node and ROS.
    node.shutdown()
    rclpy.shutdown()

if __name__ == "__main__":
    main()