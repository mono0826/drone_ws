该代码根据fast_drone修改而来

新增：
* (1)添加了仿真部分，可以进行仿真测试
* (2)添加了终端控制部分，可以进行终端控制
* (3)在PX4CtrlFSM.cpp中添加了geofence检查，在config/ctrl_param_fpv.yaml中设置是否使用geofence检查
* (4)在PX4CtrlFSM.cpp中添加了uav_info消息发布（话题为：/uav1/uav_info），可以发布当前无人机信息：auto_hover、auto_takeoff、auto_land、manual_ctrl、cmd_ctrl以及无人机收到的期望值和当前值

## 1.环境配置：

(1)install PX4-Autopilot

网上教程很多，这里就不赘述了

(2)install drone_ws

```
cd ~/
git clone https://gitee.com/nameiscs/drone_ws.git
cd drone_ws
catkin_make
source devel/setup.bash
```

添加环境变量

```
source ~/drone_ws/devel/setup.bash
source ~/drone_ws/src/simulator/gazeboSetup.bash
# px4 1.14以后
source ~/PX4-Autopilot/Tools/simulation/gazebo-classic/setup_gazebo.bash ~/PX4-Autopilot ~/PX4-Autopilot/build/px4_sitl_default
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:~/PX4-Autopilot
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic

export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:~/drone_ws/src/simulator/models
```

## 2.使用步骤

> **在使用前需要设置ctrl_param_fpv.yaml里面的参数**
>
> (1)根据需要设置uav_name and uav_id
> 
> (2)根据当前实验环境设置 no_RC 
>
> no_RC: true  # 无遥控器
>
> no_RC: false  # 有遥控器
> 
> (3)设置推力参数
>
> hover_percentage: 0.15  # Thrust percentage in Stabilize/Arco mode # *0.3 （在真机使用时，先设置一个较低值，待无人机起飞悬停之后，查看消息/uav_name/uav_id/uav_info中的thrust设置该参数）
>
> thrust_upth: 0.3 #  Thrust up threshold hover_percentage上限，仿真用0.55 （根据hover_percentage适当调整该参数）
>

### 2.1 启动控制节点

2.1.1 真机实验
```
roslaunch px4ctrl run_ctrl_exp.launch
```

2.1.2 gazebo仿真实验
```
roslaunch px4ctrl run_ctrl_sim.launch
```

### 2.2 启动终端控制节点
```
roslaunch px4ctrl terminal_ctrl.launch
```

在执行terminal_ctrl.launch的终端出现简易UI（右下角终端）

![alt text](images/1.png)

输入1，进行解锁（这里输入 1 之后无法解锁（不知道什么原因，这里推荐直接takeoff，底层控制代码会自动解锁））

输入2，进行起飞（这里会自动解锁，然后起飞，起飞高度在config/ctrl_param_fpv.yaml中设置）

输入3，进行运动，这里提供两种运动方式：
* 1：定点飞行，依次输入x,y,z坐标（这里yaw角固定为0），无人机将会运动到指定位置
* 2：圆形轨迹飞行，圆形轨迹参数：圆心坐标（0,0,1），半径1，yaw角步长0.1，无人机将会按照圆形轨迹飞行

输入4，进行降落

输入5，发布速度和加速度指令，根据fast_drone底层px4ctrl/src/controller.cpp中calculateControl函数，发布速度和加速度指令，和发布位置指令类似

操作视频
![alt text](images/2.gif)

4. 遥控器使用流程

（1）通道5打到最下面（进入hover模式），通道6打到最下面（进入cmd模式：可以发送指令给无人机）

（2）启动程序

（3）如需切换到手控，通道6打到最上面（退出cmd模式）

（4）通过遥杆控制无人机

over!

## 2025/5/17
（1）增加model <iris_realsense_camera>，可以读取相机话题，在相应的launch文件中，更改模型即可

```
<!-- <arg name="vehicle" default="iris_realsense_camera"/> -->
    <arg name="vehicle" default="sunray"/>
```
（2）为了在仿真中实现多机控制，可以通过执行以下指令
```
roslaunch simulator drone_sim_3uav.launch uav_name:=drone(根据需求更改)
```
控制1号机
```
roslaunch px4ctrl run_ctrl.launch uav_id:=1 uav_name:=drone
roslaunch px4ctrl terminal_ctrl.launch uav_id:=1 uav_name:=drone
```
控制2号机
```
roslaunch px4ctrl run_ctrl.launch uav_id:=2 uav_name:=drone
roslaunch px4ctrl terminal_ctrl.launch uav_id:=2 uav_name:=drone
```
依次类推，可以控制多个无人机。

（3）新增跑航迹点代码，在px4ctrl/config/waypoints.yaml中增加自己想要的航迹点，然后运行
```
roslaunch px4ctrl terminal_ctrl.launch
```
起飞成功之后，输入 **7** 即可运行航迹点


## issue
（1）如果启动
```
roslaunch simulator drone_sim_3uav.launch
```
报错

解决办法：
```
cd ~/.ros/sitl_sunray/etc/init.d-posix/airframes(注意这里不一定是sitl_sunray，有可能是sitl_sunray_0，可以根据自己实际情况更改)
```
在该文件夹下，查看一下是否有simulator/airframes/下的几个文件，没有的话将其复制放入文件夹下，重新打开launch文件
