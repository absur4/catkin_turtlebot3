#!/usr/bin/env python

import rospy
import time
import random
from moveit_ctrl.srv import JointMoveitCtrl, JointMoveitCtrlRequest
from tf.transformations import quaternion_from_euler

def call_joint_moveit_ctrl_arm(joint_states, max_velocity=0.5, max_acceleration=0.5):
    rospy.wait_for_service("joint_moveit_ctrl_arm")
    try:
        moveit_service = rospy.ServiceProxy("joint_moveit_ctrl_arm", JointMoveitCtrl)
        request = JointMoveitCtrlRequest()
        request.joint_states = joint_states
        request.gripper = 0.0
        request.max_velocity = max_velocity
        request.max_acceleration = max_acceleration

        response = moveit_service(request)
        if response.status:
            rospy.loginfo("Successfully executed joint_moveit_ctrl_arm")
        else:
            rospy.logwarn(f"Failed to execute joint_moveit_ctrl_arm, error code: {response.error_code}")
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call failed: {str(e)}")

def call_joint_moveit_ctrl_gripper(gripper_position, max_velocity=0.5, max_acceleration=0.5):
    rospy.wait_for_service("joint_moveit_ctrl_gripper")
    try:
        moveit_service = rospy.ServiceProxy("joint_moveit_ctrl_gripper", JointMoveitCtrl)
        request = JointMoveitCtrlRequest()
        request.joint_states = [0.0] * 6
        request.gripper = gripper_position
        request.max_velocity = max_velocity
        request.max_acceleration = max_acceleration

        response = moveit_service(request)
        if response.status:
            rospy.loginfo("Successfully executed joint_moveit_ctrl_gripper")
        else:
            rospy.logwarn(f"Failed to execute joint_moveit_ctrl_gripper, error code: {response.error_code}")
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call failed: {str(e)}")

def call_joint_moveit_ctrl_piper(joint_states, gripper_position, max_velocity=0.5, max_acceleration=0.5):
    rospy.wait_for_service("joint_moveit_ctrl_piper")
    try:
        moveit_service = rospy.ServiceProxy("joint_moveit_ctrl_piper", JointMoveitCtrl)
        request = JointMoveitCtrlRequest()
        request.joint_states = joint_states
        request.gripper = gripper_position
        request.max_velocity = max_velocity
        request.max_acceleration = max_acceleration

        response = moveit_service(request)
        if response.status:
            rospy.loginfo("Successfully executed joint_moveit_ctrl_piper")
        else:
            rospy.logwarn(f"Failed to execute joint_moveit_ctrl_piper, error code: {response.error_code}")
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call failed: {str(e)}")

def convert_endpose(endpose):
    if len(endpose) == 6:
        x, y, z, roll, pitch, yaw = endpose
        qx, qy, qz, qw = quaternion_from_euler(roll, pitch, yaw)
        return [x, y, z, qx, qy, qz, qw]

    elif len(endpose) == 7:
        return endpose  # 直接返回四元数

    else:
        raise ValueError("Invalid endpose format! Must be 6 (Euler) or 7 (Quaternion) values.")

def call_joint_moveit_ctrl_endpose(endpose, max_velocity=0.5, max_acceleration=0.5):
    rospy.wait_for_service("joint_moveit_ctrl_endpose")
    try:
        moveit_service = rospy.ServiceProxy("joint_moveit_ctrl_endpose", JointMoveitCtrl)
        request = JointMoveitCtrlRequest()
        
        request.joint_states = [0.0] * 6  # 填充6个关节状态
        request.gripper = 0.0
        request.max_velocity = max_velocity
        request.max_acceleration = max_acceleration
        request.joint_endpose = convert_endpose(endpose)  # 自动转换

        response = moveit_service(request)
        if response.status:
            rospy.loginfo("Successfully executed joint_moveit_ctrl_endpose")
        else:
            rospy.logwarn(f"Failed to execute joint_moveit_ctrl_endpose, error code: {response.error_code}")
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call failed: {str(e)}")

# 此处关节限制仅为测试使用，实际关节限制以READEME中为准
def randomval():
    arm_position = [
        random.uniform(-0.2, 0.2),  # 关节1
        random.uniform(0, 0.5),  # 关节2
        random.uniform(-0.5, 0),  # 关节3
        random.uniform(-0.2, 0.2),  # 关节4
        random.uniform(-0.2, 0.2),  # 关节5
        random.uniform(-0.2, 0.2)   # 关节6
    ]
    gripper_position = random.uniform(0, 0.035)

    return arm_position, gripper_position

def main():
    rospy.init_node("piper_rotate_and_grasp_with_home", anonymous=True)
    
    # 定义初始位置 (全 0 弧度)
    home_joint = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    
    # 90度左转对应的弧度
    left_90_joint = [1.57, 0.2, -0.2, 0.0, 0.0, 0.0]
    
    # 定义位姿 (注意：夹爪限位建议在 0.035 以内以防报错)
    pre_grasp_pose = [0.0, 0.450, 0.100, 0.0, 1.57, 1.57] 
    grasp_pose     = [0.0, 0.50, 0.05, 0.0, 1.57, 1.57]
    lift_pose      = [0.0, 0.30, 0.25, 0.0, 1.57, 1.57]
    
    rospy.loginfo("开始执行任务...")

    # 步骤 0: 旋转到位
    call_joint_moveit_ctrl_arm(left_90_joint, max_velocity=0.3)
    time.sleep(1)

    # 步骤 1: 张开夹爪 (注意：软件限位最大通常为 0.035)
    rospy.loginfo("步骤 1: 张开夹爪")
    call_joint_moveit_ctrl_gripper(0.035) 
    time.sleep(1)

    # ... 步骤 2-5: 执行抓取和抬起 (逻辑同你之前的脚本) ...
    rospy.loginfo("步骤 2-5: 正在抓取...")
    call_joint_moveit_ctrl_endpose(pre_grasp_pose, max_velocity=0.3)
    time.sleep(1)
    call_joint_moveit_ctrl_endpose(grasp_pose, max_velocity=0.2)
    time.sleep(1)
    call_joint_moveit_ctrl_gripper(0.01) # 闭合夹爪
    time.sleep(1)
    call_joint_moveit_ctrl_endpose(lift_pose, max_velocity=0.2)
    time.sleep(1)

    # ==========================================
    # 新增步骤 6: 释放物体并返回初始状态
    # ==========================================
    rospy.loginfo("步骤 6: 释放物体并返回初始状态")
    
    # 1. 再次张开夹爪释放物体
    call_joint_moveit_ctrl_gripper(0.035)
    time.sleep(1)
    
    # 2. 调用关节控制回到全 0 位置
    call_joint_moveit_ctrl_arm(home_joint, max_velocity=0.3)
    
    rospy.loginfo("任务完成，机械臂已归位！")

if __name__ == "__main__":
    main()
