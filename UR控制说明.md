`scripts/dual_arm_circle.py` 中的 `main()`是执行双臂协同抱持物体在空间中进行圆轨迹运动的程序。`main_ros()`是在RViz中仿真上述动作的程序。
我们以该场景为例说明如何对UR进行控制。

下面的程序创建了对两台UR的通信，并读取关节角反馈。
# 建立通信
```python
def main():
    # 这里使用了local import
    from connect_ur import UR_state, ur_connection_thread
    from forceControl import ForceSensor, ImpedanceController, sensor_connection_thread
   # Initialization of robots
    # 创建UR_state()类
    ur1 = UR_state()
    ur2 = UR_state()
    # 分别设置两台UR各自的IP地址
    ur1.setIP("192.168.0.1")
    ur2.setIP("192.168.0.2")
    # 连接并读取状态
    ur1.connect()
    ur2.connect()
    ur1.getState()
    ur2.getState()

    # 创建守护线程保证TCP持续通信，实时更新UR状态反馈。
    ur1_read = ur_connection_thread("ur1", ur1)
    ur1_read.setDaemon(True)
    ur1_read.start()

    ur2_read = ur_connection_thread("ur2", ur2)
    ur2_read.setDaemon(True)
    ur2_read.start()
    # 读取UR的关节角
    jointAngle1 = ur1.getJointPosition()
    jointAngle2 = ur2.getJointPosition()
    ur1.set_initial_configuration(jointAngle1)
    ur2.set_initial_configuration(jointAngle2)
    print("Initial position angle of robot1: ", jointAngle1)
    print("Initial position angle of robot2: ", jointAngle2)
```
# 点到点
下面的程序使得UR在关节空间内规划移动到指定位姿。
`UR_state.moveCartesian()`是对URscripts中`movej`的封装，上位机向UR指定终点位形，然后UR控制器进行关节空间轨迹规划，令UR从当前位形移动到目标位形，即关节空间内点到点的运动。
```python
    # 位姿的顺序为 [x, y, z, rx, ry, rz] 分别为空间位置和末端姿态的欧拉角（旋转顺序为ZYX），单位为 m, rad。
    pose1 = [T1_B[0], T1_B[1], T1_B[2], -PI/2, 0, 3*PI/4] 
    pose2 = [T2_B[0], T2_B[1], T2_B[2], -PI/2, 0, -PI/4]
    ur1.moveCartesian(pose1)
    ur2.moveCartesian(pose2)
```
# 连续运动
下面的程序令UR在笛卡尔空间进行伺服，`UR_state.servoCartesian()`是对UR scripts中`servoj()`的封装，该运动模式下轨迹完全由上位机指定，因此使用前务必确保轨迹正确。
```python
     for i in range(1,100):
        fz1 = -forceSensor1.F[2]
        fz2 = -forceSensor2.F[2]
       
        zt1, d_zt1 = ic1.ordinaryCompute(zt1,d_zt1, fz1, 5)
        dx, dy, dz = R_B1T1 @ np.array([0,0,zt1])
        pose1 = [T1_B[0]+dx, T1_B[1]+dy, T1_B[2]+dz, pose1[3], pose1[4], pose1[5]]

        zt2, d_zt2 = ic2.ordinaryCompute(zt2, d_zt2, fz2, 5)
        dx, dy, dz = R_B2T2 @ np.array([0,0,zt2])
        pose2 = [T2_B[0]+dx, T2_B[1]+dy, T2_B[2]+dz, pose2[3], pose2[4], pose2[5]]
        ur1.servoCartesian(pose1)
        ur2.servoCartesian(pose2)
        sleep(0.04)
```