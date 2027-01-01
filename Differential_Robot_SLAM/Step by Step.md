### Calibration

#### IMU Calibration

we can reduce the IMU systematic error with calibration for each sensor in IMU9250. systematic error :
* static bias, sensor should give us zero value when the sensor in stop.
* Thermal bias, thermal changer on chip can caused the bias value from gyroscope
* scale factor error, different sensitivity sensor from ideal sensor. A 1g acceleration might read as 0.98g or 1.02g.
* Missaligment attached error.
* Hard iron and soft iron distortion

How to Calibrate the IMU9250 Sensor?
- Put Sensor in stable area, no vibration, no tilted and facing upward (z in +1.0g)
- *Gyroscope Bias* : Calculate Bias Average in X,Y,Z axis within time span and several iteration
- *Acelerometer Bias* : Calculate Bias Average in Y and X axis within time span and several iteration. X and Y axis should 0.0g and Z axis should show 1.0g
- *Magnetometer Hard Iron* : Rotate the Sensor 360deg forming the number 8 along 3D axis during 15-20s. Check Minimun and Maximum for each axis. Offset -(max-min)/2

``See Folder /Testing_Part/MPU9250_Calibration``, so you can use this program to calibrate the imu sensor. 

if you have attached the sensor on the robot chassis, We can used several package to calibrate IMU Sensors:
[robot_calibration](https://github.com/mikeferguson/robot_calibration), provide Calibration package for 3D Camera Intrinsics and Extrinsics, Magnetometer, Wheel seperation and gyro z. In this robot we will use this package to compare lidar and wheel odometry result and corrected laser position in URDF file
```bash
ros2 run robot_calibration base_calibration_node --ros-args   -r odom:=/odom_wheel   -r imu:=/imu/raw   -r base_scan:=/scan   -p min_angle:=-0.05   -p max_angle:=0.05
```
[OdomLaserCalibraTool](https://github.com/MegviiRobot/OdomLaserCalibraTool), provide Extrinsic Calibration of a Odom and 2d Laser tool for differential mobile robot, available for ROS1 and ROS2

- [magnetometer_pipeline](https://wiki.ros.org/magnetometer_pipeline)
- [Nav2 Odometry Calibration](https://docs.nav2.org/jazzy/getting_started/nav2_behavior_trees/trees/odometry_calibration/odometry_calibration/#odometry-calibration)

**Reference**

* G.Štebe, P. Krapež, J. Podobnik, D. Kogoj, *Trajectory Tracking of an Oscillating Movement with a Low-Cost IMU in Geodetic Surveying Applications, Measurement* (2021), [doi:](https://doi.org/10.1016/j.measurement.2021.109207)
* https://www.bettlink.com/blog/imu-sensor-guide
* https://www.robocloudhub.tech/learn/blog/sensor-fusion

#### Madgwick Filter Algorithm

MPU9250 is 9DOF AHRS sensor that can provide accelerometer, gyroscope, and magnetometer, for each measurement have a limitations:

* **Accelerometer** provides linear acceleration in $x, y, z$ axis and gravity direction, can calculate roll and pitch but **it's noisy** because vibration and can't calculate **yaw/heading** caused gravity direction doens't change if the robot rotate in $z$ axis.
* **Gyroscope**, gives us agular velocity in $x,y,z$ axis. can calculate angular displacement $roll,pitch,yaw$ but acumulate drift bias even the robot literally stop
*  **Magnetometer**, provides strength of magnetic field in $x,y,z$ axis like digital compass that tell us north direction but very sensitive to magnetic interference local such as motor dc, high current cable, iron chassis

That's Why we Need a Filter:
* *complementary filter*, just using **high pass filter** for gyro and **low pass filter** for acce/mag. the Simplest filter but less than optimal to handle nonlinear system
* *kalman filter*, using mathematic calculation and statistic error to estimate optimal state using two step, **predict and update**, but still less than optimal for nonlinear system if still using kalman filter standart.
* *madgwick filter*, using gradient descent optimization approach in quaternion terms to calculate the orientation and avoid **gimbal lock problem**
* *mahony filter*, similiar like madgwick filter, but using **Proportional-Intergral Feedback loop**, so more complicated because using 2 tuning parameters variable rather than madgwick filter.
  

Madgwick filter combine advantages of them using mathematic calculation to estimate orientation in quaternion terms.

**Reference**
* Ma, M.; Song, Q.; Gu, Y.; Zhou, Z. *Use of Magnetic Field for Mitigating Gyroscope Errors for Indoor Pedestrian Positioning*. Sensors 2018, 18, 2592. https://doi.org/10.3390/s18082592. [Paper PDF](https://www.mdpi.com/1424-8220/18/8/2592)
* https://ahrs.readthedocs.io/en/stable/filters/madgwick.html
  
#### Odometry Calibration
Odometry is widely used method to estimate actual position relative to starting position. The output will use in EKF Localization simultaneously with IMU or various sensor (Sensor Fusion) to make Odometry more accurate. So we need to make sure if wheel odometry resulting correct value. 
 
There are two source error in odometry:
<p align="center">
    <img src="/images/odometry_error.png"
         alt="Odometry Error"
         width="90%" />
</p>

**1. Systematic Error**
- Unequal wheel diameters
- Wrong kinematic equation
- Average of both wheel diameters differs from nominal diameter
- Misalignment of wheels
- Uncertainty about the effective wheelbase (due to non-point wheel contact with the floor)
- Limited encoder resolution
- Limited encoder sampling rate

**2. Non Systematic Error**
- uneven floor
- Travel over uneven floors or Travel over unexpected objects on the floor
- Wheel-slippage due to:
• slippery floors
• over-acceleration
• fast turning (skidding)
• external forces (interaction with external bodies)
• internal forces (e.g., castor wheels)
• non-point wheel contact with the floor
  
Only Systematic error can solve with Calibration, We need to add algorithm to solve non systematic error (EKF etc).

**UMBmark** (*University of Michigan Benchmark*) is Calibration methode using Bidirectional square path to calibrate odometry caused systematic errors. For Improving last methode using Uni-directional Square Path that have disadvantages because one of these two caused error can have same final position.

step by step to calibrate odometry:
1. Define Nominal Parameter:
    - Wheel diameter nominal \(D_n\)
    - Wheelbase nominal \(b_n\)
    - Encoder resolution
    - Gear ratio
    - Encoder counts
2. Create Square Path 4x4m
3. Define Initial Position
```bash
Odometry:
x = 0
y = 0
theta = 0 
```
4. Move the Robot thought the square path 4x4m in Clockwise direction and make sure:
   - stop after each 4 m straight leg
   - make a total of four 90 -turns on the spot
   - run the vehicle slowly to avoid slippage.
Run only using Kinematic equation without Path Controller to make sure the robot follow the path.

5. Measure the Final Position to get return position error
6. Repeaat this step 3-5 in 5 times in CW direction and CCW Direction.
7. Calculate Center of gravitu in Both of Direction
8. Calculate UMBmark Error
9. Separate of Type A Error and Type B Error
10. Calculate Eb Wheelbase correction and Ed wheel diameter correction.
    
UMBmark is primarily designed to identify and compensate the two dominant systematic odometry errors in differential-drive mobile robots: unequal wheel diameters and uncertainty in the effective wheelbase. Other systematic errors, such as wheel misalignment, encoder resolution, and encoder sampling limitations, may contribute to the measured Type A and Type B errors but are not independently identified by the standard UMBmark procedure

<p align="center">
    <img src="/images/UMBmark.png"
         alt="UMBmark"
         width="80%" />
</p>

**Reference**

* J. Borenstein and L. Feng, *Measurement and Correction of Systematic Odometry Errors in Mobile Robots*, IEEE Transactions on Robotics and Automation, Vol. 12, No. 6, 1996, pp. 869-880.
  [Paper PDF](https://johnloomis.org/ece445/topics/odometry/borenstein/paper60.pdf)

* Changbae Jung and Woojin Chung, *Design of Test Tracks for Odometry Calibration of Wheeled Mobile Robots*, Adv Robotic Sy, 2011, Vol. 8, No. 4, 1-9.
  [Paper PDF](https://www.researchgate.net/publication/221915426_Design_of_Test_Tracks_for_Odometry_Calibration_of_Wheeled_Mobile_Robots)

#### Wheel Odometry Calibration
In this step we need to check the actual odometry wheel parameters to increase wheel odometry acuraccy. There are open source package [OdomLaserCalibraTool](https://github.com/MegviiRobot/OdomLaserCalibraTool) that can calculate wheel speed and LiDAR displacement relative as a quadratic equation without know the its previous trajectory to corrected simultaneous both left and right wheel radius, axle between wheel aka wheel base and LiDAR position on the robot. This package available for ROS1 and ROS2.

##### Build the Package
clone the repository or you can use from my this repository because i have modified the program to make this package easy to use in my project:
```bash
cd ~/ros2_ws/src
git clone https://github.com/MegviiRobot/OdomLaserCalibraTool.git
cd ..
colcon build
source install/setup.bash
```
##### Record a calibration run
run the command to record the message using rosbag which will use to calculate the correction:
```bash
ros2 bag record -o filename /scan /odom_wheel /cmd_vel
```
using joystick or teleop_twist_keyboard node to move the robot. For Better Analysis, i suggest to you to follow this step:
- run the robot in flat surface area and there are landmarks in environment that lidar can detect properly(avoid glass or steel etc).
- try with low speed first, 0.10 m/s and 0.20 rad/s is better if you use low cost lidar like RPLiDAR A1 to avoid failing scanning. 
- run the robot with various movement(rotate in place, linear movement). The algorithm needs this to calculate the result.
- save the bag after moving the robot.
- Do several calibration test to make sure the consistent result
  
Running the node to check rosbag file and calculate the value:
```bash
ros2 launch laser_odom_calibration example.launch.py \
  file_path:=/path/to/bags bagname:=rosbag \
  laser_topic:=scan odom_topic:=odom
```
and wait the process until show the output:
```bash
[io_test-1] [1798379305.724531]: Sync finished!
[io_test-1] [1798379305.726882]: Sync results saved!
[io_test-1] J: -0.13214
[io_test-1] 0.132498
[io_test-1] 
[io_test-1] -------Calibration Results-------
[io_test-1] Axle between wheels: 0.239151
[io_test-1] LiDAR-odom x: -0.00998935
[io_test-1] LiDAR-odom y: -0.00258419
[io_test-1] LiDAR-odom yaw: 0.0111074
[io_test-1] Left wheel radius: 0.0315778
[io_test-1] Right wheel radius: 0.0316223
[io_test-1] 
[io_test-1] -------Errors (std dev)-------
[io_test-1] LiDAR-odom x: 0.691754 mm
[io_test-1] LiDAR-odom y: 0.308252 mm
[io_test-1] LiDAR-odom yaw: 0.189252 deg
[io_test-1] 
[io_test-1] -------Uncertainty-------
[io_test-1] Uncertainty Left wheel radius : 0.118285 mm 
[io_test-1] Uncertainty Right wheel radius : 0.11714 mm 
[io_test-1] Uncertainty Axle between wheels : 1.02704 mm 
[io_test-1] Uncertainty LiDAR-odom-x : 0.266762 mm 
[io_test-1] Uncertainty LiDAR-odom-y : 0.63205 mm 
[io_test-1] Uncertainty LiDAR-odom-yaw : 0.0830923 deg 
[INFO] [io_test-1]: process has finished cleanly [pid 31457]
```
##### Validate and Apply the parameters
the result from this algorithm show the correction parameter for wheel odometry and Extrinsic 2D LiDAR parameters including the standart deviation and Uncertainty from the result. the Errors (std dev) shows how much the movement that predict from LiDAR and wheel odometry still different. Uncertainty show how certain the parameter result which solver result. I suggest to you just used the parameter result only if +-1mm and +-1deg for uncertainty result.

Change the parameters in `/src/my_robot_controller/config/robot_params.yaml` with this parameters:
```bash
[io_test-1] -------Calibration Results-------
[io_test-1] Axle between wheels: 0.239151
[io_test-1] Left wheel radius: 0.0315778
[io_test-1] Right wheel radius: 0.0316223
```
```bash
/**:
  ros__parameters:
    left_wheel_radius: 0.0320 ---> 0.0315778
    right_wheel_radius: 0.0320 ---> 0.0316223
    wheel_base: 0.235 ---> 0.239151
```
Don't forget to test the wheel odometry after change the parameters and compare the before and after calibration test. I suggest to you make the simple movement by driving 1m or 2m straight and turning 360deg in both direction, measure the actual distance and rotation.

#### Extrinsic 2D LiDAR Calibration

As we mention before, we can use `OdomLaserCalibraTool` to calibrate extrinsic parameter between a LiDAR and odometry, so in this project i still use this package to check LiDAR position relative from base link that we have define in URDF file. if you have run the command on previous step after recorded /scan and /wheel_odom topic in rosbag and move the robot with some variety movement (rotation in place, forward, backward, etc), we will get this output:
```bash
io_test-1] -------Calibration Results-------
[io_test-1] LiDAR-odom x: -0.00998935
[io_test-1] LiDAR-odom y: -0.00258419
[io_test-1] LiDAR-odom yaw: 0.0111074
```
we can put this value to `robot_params.yaml` to change RPLiDAR position on URDF file
<p align= "center">
     <img src= "/images/lidar_parameters.png"
     alt="lidar_parameters"
     width="60%" />
</p>

In URDF file, I used  input value for x,y,z and yaw of the lidar from lidar_mount parameters on `/src/my_robot_controller/config/robot_params.yaml`
```xml
<joint name="laser_joint"
         type="fixed">
    <parent link="base_link"/>
    <child link="laser_link"/>
    <origin xyz="${lidar.x} ${lidar.y} ${lidar.z}"
        rpy="0.0 0.0 ${lidar.yaw}"/> <!-- based on lidar position calibration-->
  </joint>
```

#### Setup and Tuning Extended Kalman Filter Localization Parameters

As we know, Dead reckoning have limitation since this methode have errors caused systematic and non systemetic error. Non systematic error can we reduce using sensor fusion algorithm with multi sensor (Encoder, IMU, GPS/GNSS, LiDAR, Camera). In this case, we will use ``robot_localization`` packages from ROS2 to implement *Extended Kalman Filter* as a sensor fusion algorithm.

<p align= "center">
  <img src= "/images/ekf_works.png"
  alt="ekf_works"
  width="100% " />
</p>

for better result /odometry/filtered from EKF as accurate as possible, lets try this step:
##### Measurement Covariance Tuning(Matriks R from Sensor Data)
EKF algorithm decide which sensor should more trusted based on covariance value for each data topic

#### Differential Drive Motion Model

Motion model used for Extended Kalman filter (EKF) to predict robot's position displacement based on initial position and motion input

for differential robot, we can simplfied state of robot: 

$$
\mathbf{x} =
\begin{bmatrix}
x \\
y \\
\theta
\end{bmatrix}
$$

with:

* $x$ : robot position on $X$ axis [m]
* $y$ : robot position on $Y$ axis [m]
* $\theta$ : robot orientation respect to $X$ axis [rad]

and the motion input:

$$
\mathbf{u} =
\begin{bmatrix}
v \\
\omega
\end{bmatrix}
$$

with:

* $v$ : linear velocity of the robot [m/s]
* $\omega$ : angular velocity of the robot [rad/s]

## 1. Continuous Motion Model

for differential-drive robot, we can write motion model as :

$$
\dot{x} = v\cos(\theta)
$$

$$
\dot{y} = v\sin(\theta)
$$

$$
\dot{\theta} = \omega
$$

or in matrics:

$$
\dot{\mathbf{x}} =
\begin{bmatrix}
v\cos(\theta) \\
v\sin(\theta) \\
\omega
\end{bmatrix}
$$

this model shows how linear speed  $v$  works along heading direction of the robot

---

## 2. Discrete Motion Model

Because the EKF works in discrete time, the motion model can be used to calculate the robot state at the next timestep.

With timestep $\Delta t$:

$$
x_{k+1}
=
x_k + v_k\cos(\theta_k)\Delta t
$$

$$
y_{k+1}
=
y_k + v_k\sin(\theta_k)\Delta t
$$

$$
\theta_{k+1}
=
\theta_k + \omega_k\Delta t
$$

Therefore:

$$
\mathbf{x}_{k+1}
=
f(\mathbf{x}_k,\mathbf{u}_k)
$$

where:

$$
f(\mathbf{x}_k,\mathbf{u}_k)
=
\begin{bmatrix}
x_k + v_k\cos(\theta_k)\Delta t \\
y_k + v_k\sin(\theta_k)\Delta t \\
\theta_k + \omega_k\Delta t
\end{bmatrix}
$$

---

## 3. Example Calculation

for example. state of the robot:

$$
x_k = 2.0\;m
$$

$$
y_k = 1.0\;m
$$

$$
\theta_k = 30^\circ
$$

with input:

$$
v_k = 0.5\;m/s
$$

$$
\omega_k = 0.2\;rad/s
$$

and:

$$
\Delta t = 0.1\;s
$$

So:

$$
x_{k+1}
=
2.0 + 0.5\cos(30^\circ)(0.1)
$$

$$
x_{k+1}\approx2.0433\;m
$$

for $Y$ axis:

$$
y_{k+1}
=
1.0 + 0.5\sin(30^\circ)(0.1)
$$

$$
y_{k+1}=1.025\;m
$$

Orientation:

$$
\theta_{k+1}
=
30^\circ + (0.2)(0.1)
$$

Because $\omega$ used rad/s:

$$
\theta_{k+1}
\approx31.15^\circ
$$

So, prediction state of the robot become:

$$
\mathbf{x}_{k+1}
\approx
\begin{bmatrix}
2.0433 \\
1.025 \\
31.15^\circ
\end{bmatrix}
$$

---

# 4. Jacobian Motion Model

Because motion model is nonlinear caused $\sin(\theta)$ and $\cos(\theta)$ function, EKF using Jacobian for local linearzation.

Jacobian terhadap state adalah:

$$
\mathbf{F}
=
\frac{\partial f}{\partial\mathbf{x}}
$$

Untuk motion model di atas:

$$
\mathbf{F}
=
\begin{bmatrix}
1 & 0 & -v\sin(\theta)\Delta t \\
0 & 1 & v\cos(\theta)\Delta t \\
0 & 0 & 1
\end{bmatrix}
$$

Matrix $\mathbf{F}$ menunjukkan bagaimana perubahan kecil pada state sebelumnya memengaruhi state berikutnya.

Sebagai contoh, terdapat hubungan:

$$
\frac{\partial x_{k+1}}{\partial\theta_k}
=
-v_k\sin(\theta_k)\Delta t
$$

dan:

$$
\frac{\partial y_{k+1}}{\partial\theta_k}
=
v_k\cos(\theta_k)\Delta t
$$

Artinya, **ketidakpastian pada yaw $\theta$ akan memengaruhi prediksi posisi $x$ dan $y$**.

---

# 5. Process Noise

Motion model tidak pernah sempurna. Kesalahan dapat berasal dari:

* wheel slip
* perbedaan diameter roda
* wheelbase yang tidak akurat
* encoder error
* kesalahan kecepatan roda
* permukaan lantai
* perubahan beban robot
* kesalahan model kinematika

Oleh karena itu EKF menggunakan process noise covariance:

$$
\mathbf{Q}
$$

Prediksi covariance dilakukan dengan:

$$
\mathbf{P}_{k+1}^{-}
=
\mathbf{F}_k
\mathbf{P}_k
\mathbf{F}_k^T
+
\mathbf{Q}_k
$$

di mana:

* $\mathbf{P}$ = covariance state
* $\mathbf{F}$ = Jacobian motion model
* $\mathbf{Q}$ = process noise covariance

Semakin besar nilai $\mathbf{Q}$ pada suatu state, semakin besar ketidakpastian model terhadap prediksi state tersebut.

---

# 6. Hubungan dengan Sensor Fusion

Pada robot differential drive, aliran sensor fusion dapat digambarkan sebagai:

```text
Wheel Encoder
     │
     ▼
Wheel Kinematics
     │
     ├── v
     └── ω
     │
     ▼
Motion Model
     │
     ▼
EKF Prediction
     │
     ├── x
     ├── y
     └── θ
     │
     │
     ├─────────────── IMU
     │                  │
     │                  ▼
     │             Measurement
     │                Update
     │                  │
     └──────────────────┘
             │
             ▼
       Fused Odometry
```

Pada sistem ini, encoder digunakan untuk mendapatkan kecepatan linear dan angular robot:

$$
v = \frac{v_R+v_L}{2}
$$

$$
\omega = \frac{v_R-v_L}{L}
$$

dengan:

* $v_R$ = kecepatan roda kanan
* $v_L$ = kecepatan roda kiri
* $L$ = jarak antara roda kiri dan kanan

Kemudian $v$ dan $\omega$ digunakan oleh motion model untuk memprediksi:

$$
x,\;y,\;\theta
$$

IMU kemudian memberikan informasi tambahan, misalnya yaw dan angular velocity, yang digunakan pada tahap **measurement update** EKF.

---

# 7. Ringkasan

Secara sederhana, proses sensor fusion dapat ditulis:

$$
Encoder
\rightarrow
(v,\omega)
\rightarrow
Motion\ Model
\rightarrow
Prediction
$$

kemudian:

$$
Prediction
+
IMU
\rightarrow
EKF\ Measurement\ Update
$$

Sehingga EKF menghasilkan estimasi:

$$
\boxed{
\mathbf{x}
=
[x,\;y,\;\theta]^T
}
$$

yang merupakan estimasi posisi dan orientasi robot setelah menggabungkan informasi dari model gerak dan sensor.


**Reference**

* Hartzer, & Saripalli. (2025). *EKF_CAL: Extended Kalman Filter-based Calibration and Localization*. Journal of Open Source Software, 10(109), 7793.
  [Paper PDF](https://joss.theoj.org/papers/10.21105/joss.07793)
