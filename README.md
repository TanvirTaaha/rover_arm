# rover_arm
## ROS commands and feedbacks for GUI:
1. Feedback is published in a rostopic named `arm_status_notify`https://github.com/InterplanetarCodebase/rover_arm/blob/3106fae73c1604f450965a6227ab4cd1f2a276f7/prochesta_arm_motion/scripts/hw_agent.py#L169
- type: std_msgs/Float64MultiArray
- message will contains 6 position values and the core temperature of raspberry pi pico
  ```
  [base, shoulder, elbow. yaw, pitch. roll, temp]
  ```
  yaw is not used

 - special angle values meaning:</br>(only for base, shoulder and elbow)
    ```
    900 = Encoder not connected
    800 or 801 or 802 = Magnet not connected
      801 = Magnet Low
      802 = Magnet High
    ```
  - temperature special value:
    ```
    -1 = Emergency stopped from pico BOOTSEL Button
    ```

2. Manual Commands:
   
   Manual commands can be provided in two ways:

   a) stop motion of one joint at a time</br>
   or,</br>
   b) continuous velocity motion(except for servos)
- topic name: `arm_cmd_to_hw_agent`
- type: std_msgs/String
- Format for "a) stop motion of one joint at a time":
  
  ```
  msg format = "m{joint_letter}_"
  joint_letter:
  b/B = base
  s/S = shoulder
  e/E = elbow
  r/R = roll
  p/P = pitch
  g/G = gripper
  t/T = press(solenoid)
  example: "mb_", "mP_" etc.
  ```
- Format for "b) continuous velocity motion(except for servos)": [see details](https://github.com/InterplanetarCodebase/rover_arm/blob/3106fae73c1604f450965a6227ab4cd1f2a276f7/prochesta_arm_motion/scripts/forward_kinematics.py#L11-L33)
  
  ```
  msg format = "m_127_0_0_0_0_0_0_2_"
  **Notice the underscore after 'm'.
  the numbers are axis values of joystick corresponding to different joints
  ```

3. All stop:</br>
- topic name: `arm_cmd_to_hw_agent`</br>
- type: std_msgs/String</br>
- msg:
  
  ```
  "m0_"
  ```
</br>
