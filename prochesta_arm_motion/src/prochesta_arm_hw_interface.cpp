#include <prochesta_arm_motion/prochesta_arm_hw_interface.h>

ProchestaHWInterface::ProchestaHWInterface(ros::NodeHandle &nh) : _nh(nh)
{
    init();
    _controller_manager.reset(new controller_manager::ControllerManager(this, _nh));
    _loop_hz = 20;
    ros::Duration update_period = ros::Duration(1.0 / _loop_hz);

    // Because the callback func is a member func 4th parameter 'this' has to be passed to subscribe constructor
    sub = _nh.subscribe<prochesta_arm_motion::SixJoints>("/hw_agent_to_controller", 10, &ProchestaHWInterface::callback, this);
    pub = _nh.advertise<prochesta_arm_motion::SixJoints>("/controller_to_hw_agent", 10);

    _non_realtime_loop = _nh.createTimer(update_period, &ProchestaHWInterface::update, this);
}

ProchestaHWInterface::~ProchestaHWInterface()
{
}

void ProchestaHWInterface::callback(const prochesta_arm_motion::SixJoints::ConstPtr &msg)
{
    // Save the joints position values
    joints_read.joint1 = angles::from_degrees(msg->joint1);
    joints_read.joint2 = angles::from_degrees(msg->joint2);
    joints_read.joint3 = angles::from_degrees(msg->joint3);
    joints_read.joint4 = angles::from_degrees(msg->joint4);
    joints_read.joint5 = angles::from_degrees(msg->joint5);
    joints_read.joint6 = angles::from_degrees(msg->joint6);
    // ROS_INFO("%lf %lf %lf %lf %lf %lf", joints_read.joint1, joints_read.joint2, joints_read.joint3, joints_read.joint4, joints_read.joint5, joints_read.joint6);
}

void ProchestaHWInterface::init()
{
    _num_joints = 6;
    _joint_names[0] = "ArmBase__BaseShaft";
    _joint_names[1] = "BaseShaft__Shoulder";
    _joint_names[2] = "Shoulder__Elbow";
    _joint_names[3] = "Elbow__Yaw";
    _joint_names[4] = "Yaw__Pitch";
    _joint_names[5] = "Pitch__Roll";

    for (int i = 0; i < _num_joints; i++)
    {
        // Create and register joint state handles
        hardware_interface::JointStateHandle jointStateHandle(_joint_names[i], &_joint_positions[i], &_joint_velocities[i], &_joint_efforts[i]);
        _joint_state_interface.registerHandle(jointStateHandle);

        // Create a JointHandle (read and write) for each controllable joint
        // using the read-only joint handles within the JointStateInterface and
        // register them with the JointPositionInterface.
        hardware_interface::JointHandle jointPositionHandle(jointStateHandle, &_joint_position_commands[i]);
        _position_joint_interface.registerHandle(jointPositionHandle);
    }
    // Register the JointStateInterface containing the read only joints
    // with this robot's hardware_interface::RobotHW.
    registerInterface(&_joint_state_interface);
    // Register the JointPositionInterface containing the read/write joints
    // with this robot's hardware_interface::RobotHW.
    registerInterface(&_position_joint_interface);
    _joint_position_commands[0] = 0;
    _joint_position_commands[1] = 0;
    _joint_position_commands[2] = 0;
    _joint_position_commands[3] = 0;
    _joint_position_commands[4] = 0;
    _joint_position_commands[5] = 0;
}

void ProchestaHWInterface::update(const ros::TimerEvent &e)
{
    _elapsed_time = ros::Duration(e.current_real - e.last_real);
    read();
    _controller_manager->update(ros::Time::now(), _elapsed_time);
    write(_elapsed_time);
}

void ProchestaHWInterface::read()
{
    // Just copy the joints received from subscriber callback
    _joint_positions[0] = joints_read.joint1;
    _joint_positions[1] = joints_read.joint2;
    _joint_positions[2] = joints_read.joint3;
    _joint_positions[3] = joints_read.joint4;
    _joint_positions[4] = joints_read.joint5;
    _joint_positions[5] = joints_read.joint6;
}

void ProchestaHWInterface::write(ros::Duration elapsed_time)
{
    joints_pub.joint1 = angles::to_degrees(_joint_position_commands[0]);
    joints_pub.joint2 = angles::to_degrees(_joint_position_commands[1]);
    joints_pub.joint3 = angles::to_degrees(_joint_position_commands[2]);
    joints_pub.joint4 = angles::to_degrees(_joint_position_commands[3]);
    joints_pub.joint5 = angles::to_degrees(_joint_position_commands[4]);
    joints_pub.joint6 = angles::to_degrees(_joint_position_commands[5]);

    pub.publish(joints_pub);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "prochesta_arm_hw_interface");
    ros::NodeHandle nh;

    ros::MultiThreadedSpinner spinner(4);
    ProchestaHWInterface robot(nh);
    spinner.spin();
    return 0;
}