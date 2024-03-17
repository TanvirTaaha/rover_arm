import serial
import time
import argparse
from colorama import Fore, Style

import rospy
from prochesta_arm_motion.msg import SixJoints
from prochesta_arm_motion.srv import JointSrv, JointSrvResponse

# Settings for serial communication
PORT = "/dev/ttyACM0"  # Replace with your actual port name
BAUDRATE = 115200  # Adjust as needed
MSG_LEN = 45 # assuming 000.00_000.00_000.00_000.00_000.00_000.00\r\n # Although '\r' is 1 character not 2

class SerialCom(object):
    def __init__(self) -> None:
        super(SerialCom, self).__init__()

    def close_port(self):
        self.ser.close()

    def setup_serial(self):
        """Initializes serial communication with error handling."""
        rate_1 = rospy.Rate(1)
        while not rospy.is_shutdown():
            try:
                self.ser = serial.Serial(PORT, BAUDRATE, timeout=1)
                rospy.loginfo(
                    f"{Fore.GREEN}Serial connection established!{Style.RESET_ALL}"
                )
                return self.ser
            except serial.SerialException as e:
                rospy.logerr(f"Serial connection failed: {e}")
                rate_1.sleep()
                rospy.loginfo(f"{Fore.CYAN}Trying again in... 3{Style.RESET_ALL}")
                rate_1.sleep()
                rospy.loginfo(f"{Fore.CYAN}Trying again in... 2{Style.RESET_ALL}")
                rate_1.sleep()
                rospy.loginfo(f"{Fore.CYAN}Trying again in... 1{Style.RESET_ALL}")
                continue

    def send_data(self, data: str):
        """Sends 32-bit floating-point numbers, ensuring encoding and flushing."""
        # rospy.loginfo(data_bytes.encode('utf-8'))
        self.ser.write(data.encode("utf-8"))
        self.ser.flush()  # Ensure all data is sent

    def _receive_data(self) -> str:
        self.ser.readline() # to clear up if any, from previous transfer
        """Receives 32-bit floating-point numbers, handling byte alignment."""
        raw_bytes = self.ser.read(MSG_LEN)
        if len(raw_bytes) != MSG_LEN:
            rospy.logerr(f"Got malformed data{raw_bytes}")
            self._receive_data()
        # rospy.loginfo(f"{Fore.CYAN}raw_bytes:{raw_bytes}{Style.RESET_ALL}")
        # deco = raw_bytes.decode("utf-8")
        # rospy.loginfo(f"{Fore.CYAN}raw_bytes_decoded:{deco}{Style.RESET_ALL}")
        return raw_bytes.decode("utf-8")
    
    def receive_data(self) -> str:
        try:
            return self._receive_data()
        except serial.SerialException as e:
            rospy.logerr(f"Error receiving data: {e}")



serCom = SerialCom()


def cb_from_controller(msg: SixJoints):
    print("in subscription callback:")
    print(msg)
    data = f"{msg.joint1:.2f}"
    data += "_" + f"{msg.joint2:.2f}"
    data += "_" + f"{msg.joint3:.2f}"
    data += "_" + f"{msg.joint4:.2f}"
    data += "_" + f"{msg.joint5:.2f}"
    data += "_" + f"{msg.joint6:.2f}"
    rospy.loginfo(f"Got msg:{data}")
    serCom.send_data(data)


def service_server(request):
    if request.req != 1.0:
        rospy.logerr("Who dafuq sent this request!!??")
    rospy.loginfo("got request...........")
    res = JointSrvResponse()
    data = serCom.receive_data()
    rospy.loginfo(f"{Fore.CYAN}in_service_server:data:{data}{Style.RESET_ALL}")
    data = data.rstrip('_')
    try:
        float_data = [float(s) for s in data.split("_")]
    except Exception as e:
        rospy.logerr(f"Got malformed data:{e}")
        rospy.loginfo(f"{Fore.CYAN}Requesting again...{Style.RESET_ALL}")
        return service_server(request=request)
    res.joint1 = float_data[0]
    res.joint2 = float_data[1]
    res.joint3 = float_data[2]
    res.joint4 = float_data[3]
    res.joint5 = float_data[4]
    res.joint6 = float_data[5]
    rospy.loginfo("sending data")
    return res


def main(args):
    try:
        PORT = args.port
        rospy.init_node('hw_agent')
        serCom.setup_serial()
        rospy.Subscriber('controller_to_hw_agent', SixJoints, cb_from_controller, queue_size=10)
        rospy.Service('hw_agent_to_controller', JointSrv, service_server)

        rospy.spin()
    except serial.SerialException as e:
        rospy.logerr(f"Error receiving data: {e}")

if __name__ == "__main__":
    try:
        parser = argparse.ArgumentParser(description="Node for serial communication with rpi pico")
        parser.add_argument('-p', '--port', required=True, help="port where the rpi pico is connected")
        main(parser.parse_args())
    except rospy.ROSInterruptException:
        pass
    except KeyboardInterrupt:
        pass

    serCom.close_port()
