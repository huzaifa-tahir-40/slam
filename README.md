## 1.1 Introduction

Localization involves making the robot know where it is in the environment. Mapping involves building geometric structure of the environment using sensors like LiDAR and RGB cameras. By the end of 8-weeks internship localization was done using Extended Kalman Filter and simultaneous Mapping was done using Iterative Closest Point algorithm. Results included the differential drive mobile robot navigating itself towards the goal position while avoiding obstacles using an Artificial Potential Field.

## 2.1 Yahboom MicroROS V2

The Yahboom MicroROS V2 is a small two-wheel differential drive robot. Its control board runs micro-ROS, so the robot has no ROS computer of its own: the board sends its sensor data over Wi-Fi to a micro-ROS agent on a computer, and all the nodes of this project run on that computer.

### 2.1.1 Specifications

It is a differential drive equipped with:

1. 2D LiDAR (T-mini Plus)
2. Wheel encoders
3. IMU
4. ESP32 based micro-ROS control board

The firmware uses a wheel radius of 0.03375 m and a wheel separation of 0.1714 m. In this project the robot is limited to 0.15 m/s linear speed and 1.2 rad/s angular velocity. The control board reads the encoders, IMU and LiDAR, drives the motors, and publishes the wheel odometry on `/odom_raw`, the IMU on `/imu` and the LiDAR on `/scan`; it takes velocity commands on `/cmd_vel`.

## 3.1 Odometry

Odometry involves localizing the mobile robot's pose using movement of its wheels. The angular velocity of the wheels obtained from wheel encoders to inform where the robot is.

Consider the differential drive mobile robot as a rigid body in 2D plane:

<p align="center"><img src="images/fig03-rigid-body.png" alt="Figure 3" width="45%"></p>
<p align="center"><em>Figure 3</em></p>

As we know velocity of two points on the rigid body, we can determine the velocity of every point on the rigid body as shown in figure-4. But we are more interested in the Center of Mass as shown in figure-5.

<p align="center">
  <img src="images/fig04-velocities.png" alt="Figure 4" width="30%">
  <img src="images/fig05-center-of-mass.png" alt="Figure 5" width="30%">
  <img src="images/fig06-angular-velocity.png" alt="Figure 6" width="30%">
</p>
<p align="center"><em>Figure 4 &nbsp;&nbsp;&nbsp;&nbsp; Figure 5 &nbsp;&nbsp;&nbsp;&nbsp; Figure 6</em></p>

$$v_C = v_L + w \times r_L$$

$$v_C = v_R + w \times r_L$$

$$2v_C = v_L + v_R + w \times (r_L \times r_R)$$

$$v_C = \frac{v_L + v_R}{2}$$

Using simple geometry we can obtain linear and angular velocities in the cartesian plane:

$$
\dot{\boldsymbol{x}} = \begin{pmatrix}\dot{x}\\ \dot{y}\\ \dot{\theta}\end{pmatrix} =
\begin{pmatrix}\cos(\theta) & -\sin(\theta) & 0
\\ \sin(\theta) & \cos(\theta) & 0
\\ 0 & 0 & 1\end{pmatrix}
\begin{pmatrix}v\\ 0\\ w\end{pmatrix}
$$

And then use the forward Euler rule to get position of mobile robot w.r.t the origin where it started moving. With sampling $\Delta t$:

$$x_{k+1} = x_k + v_k \Delta t \cos\left(\theta_k + \frac{w_k \Delta t}{2}\right)$$

$$y_{k+1} = y_k + v_k \Delta t \sin\left(\theta_k + \frac{w_k \Delta t}{2}\right)$$

$$\theta_{k+1} = \theta_k + w_k \Delta t$$

Because of integration every measurement is expressed in a fixed frame. Let the fixed frame be $\{W\}$ and the moving frame be $\{B\}$ then we have the following discrete state space model of differential drive robot odometry:

$$^{W}x_{k+1} = {^{W}x_k} + v_k \Delta t \cos\left(^{W}\theta_k + \frac{w_k \Delta t}{2}\right)$$

$$^{W}y_{k+1} = {^{W}y_k} + v_k \Delta t \sin\left(^{W}\theta_k + \frac{w_k \Delta t}{2}\right)$$

$$^{W}\theta_{k+1} = {^{W}\theta_k} + w_k \Delta t$$

<p align="center"><img src="images/fig07-odometry-frames.png" alt="Figure 7" width="55%"></p>
<p align="center"><em>Figure 7</em></p>

### 3.1.1 Problems with Odometry

As we are integrating velocities to get position, any noise in wheel encoders is likely to accumulate. Also wheels can go little more further because of the slip on the floor or get slowed down because of rough path but the odometry model will still predict the robot to be moving with steady rate. This phenomenon of wheel slippage and accumulation of errors is also called Dead Reckoning in literature. So odometry alone is not a reliable estimate of robot's pose and we will need pose estimate from other sources.

### 3.2 Nodes used

The odometry itself is computed by the robot's control board and arrives on `/odom_raw`. The nodes of the `odom_cmd` package drive the robot and record the odometry:

| Node | What it does |
|---|---|
| `cmd_robot_path` | drives a closed path (square or circle) with timed velocity commands, without feedback |
| `cmd_robot` | drives to a list of goal points using the odometry pose as feedback |
| `logger` | writes the commanded velocity, the odometry pose, the wheel speeds and the IMU to a CSV file |

```bash
ros2 launch odom_cmd odom_log.launch.py      # cmd_robot_path + logger
```

## 4.1 Mapping using 2D LiDAR

Light Detection and Ranging (LiDAR) is a sensor that returns distance from obstacles using light.

Every measurement we get from the 2D LiDAR is in polar coordinates and is with respect to the LiDAR's frame. To make a map we would like to transform the LiDAR's measurements to cartesian and express them in the world. The accumulated x-y LiDAR points will serve as a map which can help the mobile robot localize itself in it. The following 2D map of the lab was created:

<p align="center">
  <img src="images/fig08-lab-map.png" alt="Figure 8" width="45%">
  <img src="images/fig09-map.png" alt="Figure 9" width="45%">
</p>
<p align="center"><em>Figure 8 - Map of the Lab in which I was working &nbsp;&nbsp;&nbsp;&nbsp; Figure 9 - Map</em></p>

As we load the map, shown in Figure-8 and Figure-9, it appears that it is away from the scan, shown in Figure-10. This happens when the initial pose of the robot is not in the map's origin and so the map needs to be transformed to where the robot is located.

<p align="center"><img src="images/fig10-map-transform-needed.png" alt="Figure 10" width="55%"></p>
<p align="center"><em>Figure 10 - Map or scan needs transformation</em></p>

If every x-y point on the map, w.r.t the world frame, is represented by a vector $\boldsymbol{p}$ then the map can be transformed using the initial pose of the robot. The initial pose includes a rotation matrix $R$ and scaling by translation vector $\mathbf{t}$.

$$\boldsymbol{p}_{map} = R^{T}(\boldsymbol{p}_{map} - \boldsymbol{t})$$

Following are the results:

<p align="center"><img src="images/fig11-transformed-map.png" alt="Figure 11" width="55%"></p>
<p align="center"><em>Figure 11 - Transformed map using initial pose</em></p>

So **effectively here I am transforming the map to match the scan.** To transform the scan instead, the following transform can be used on scan points.

$$\boldsymbol{p}_{scan} = t + R\. \boldsymbol{p}_{scan}$$

### 4.1.1 Using Iterative Closest Point Algorithm (ICP)

If $\{P\}$ is the previous scan and $\{Q\}$ is the next scan, then scan $\{Q\}$ looks little deviated because of LiDAR noise as shown in Figure-12. If this deviation is not taken into account, the drift continues to accumulate and moves the scan away from the map.

<p align="center">
  <img src="images/fig12-map-drift.png" alt="Figure 12" width="45%">
  <img src="images/fig13-icp-task.png" alt="Figure 13" width="45%">
</p>
<p align="center"><em>Figure 12 - The map drifts so it needs recursive correction &nbsp;&nbsp;&nbsp;&nbsp; Figure 13 - Task of ICP algorithm</em></p>

ICP (Iterative Closest Point) is a point-cloud registration algorithm introduced by Paul J. Besl and Neil D. McKay in 1992.[^1]

[^1]: Paul J. Besl and Neil D. McKay, "A Method for Registration of 3-D Shapes," *IEEE Transactions on Pattern Analysis and Machine Intelligence (PAMI)*, Vol. 14, No. 2, pp. 239–256, February 1992.

The ICP algorithm finds the transformation (rotation matrix R and translation vector t) such that we can transform the current scan to the previous scan. This is an optimization problem, and it turns out that the optimal rotation matrix between the consecutive scans can be found by the covariance between associated points:

$$K = \frac{1}{n}\sum_{j=1}^{n}(p_s^{(j)} - \mu_s)(q_s^{(j)} - \mu_s)^T$$

After obtaining $K$ we can get rotation between the consecutive scans using Singular Value Decomposition of $K$:

$$USV^T = K$$

If we ignore the scaling, then rotation matrix $R$ is:

$$^{P}R_Q = UV^T$$

To ensure that $R \in SO(2)$ the following relation is the most often used:

$$^{P}R_Q = U\begin{pmatrix}1 & 0\\ 0 & \det(U)\det(V)\end{pmatrix}V^T$$

And translation is:

$$^{P}t_Q = q_s - {^{P}R_Q}\,p_s$$

If the purpose is to transform the scan to match the map, then the scan points are transformed using the following relation (the superscript + means current scan and − means previous scan):

$$p_{scan}^{+} = {^{P}R_Q}\,p_{scan}^{-} + {^{P}t_Q}$$

If the purpose is to transform the map to match the scan then the map points are transformed using the following relation (the superscript + means current map and − means previous map):

$$p_{map}^{+} = {^{P}R_Q}^{T}(p_{map}^{-} - {^{P}t_Q})$$

In the results I transformed the map.

### 4.1.2 Data Association

Before implementing ICP algorithm, the algorithm should know which scan point correspond to which map point.

Given scan points $S = \{s_i\}_{i=1}^{N}$ and map points $M = \{m_j\}_{m=1}^{M}$ then correspondence for each scan point is:

$$j_i^{*} = \arg\min_{j}\lVert m_j - s_i \rVert^{2}$$

Then the correspondences are: $m_i = m_{j_i^{*}}$

<p align="center"><img src="images/fig14-data-association.png" alt="Figure 14" width="45%"></p>
<p align="center"><em>Figure 14</em></p>

### 4.1.3 Estimating Pose using ICP

From above after estimating $^{P}R_Q$ and $^{P}t_Q$ we can get $^{P}T_Q = \begin{pmatrix}^{P}R_Q & ^{P}t_Q\\ 0 & 1\end{pmatrix}$. If we have $^{W}T_P$ from another source (e.g. odometry) we can obtain the pose of the robot using the following relation:

$$^{W}T_Q = {^{W}T_P}\,{^{P}T_Q}$$

<p align="center">
  <img src="images/fig15-scans-p-q.png" alt="Figure 15" width="45%">
  <img src="images/fig16-transform-p-to-q.png" alt="Figure 16" width="45%">
</p>
<p align="center"><em>Figure 15 - Previous scan P and current scan Q &nbsp;&nbsp;&nbsp;&nbsp; Figure 16 - Transformation between</em></p>

<p align="center"><img src="images/fig17-icp-pose-estimation.png" alt="Figure 17" width="45%"></p>
<p align="center"><em>Figure 17 - Estimating pose using ICP</em></p>

### 4.2 Nodes used

All nodes are in the `lidar_odom` package.

| Node | What it does |
|---|---|
| `filter_lidar` | removes invalid and out-of-range returns from `/scan` and publishes `/scan_filtered` |
| `icp_mapping` | makes the map (4.1): places every scan with the odometry, corrects it with ICP against the map made so far, and saves `maps/map_<time>.csv` |
| `map_loader` | loads the saved map, transforms it with the initial pose given in RViz2, and publishes `/map_reference`, `/map_pointcloud` and `/scan_transformed` |
| `icp_localization_node` | estimates the pose of the robot by matching every scan to the map with ICP (4.1.1 to 4.1.3), published on `/icp/pose` |
| `logger` | writes the odometry and ICP poses to a CSV file |

```bash
ros2 launch lidar_odom make_map.launch.py    # making a map:   filter_lidar + icp_mapping
python3 use_map.py                           # use the newest saved map (copies it to map.csv)
ros2 launch lidar_odom lidar_pkg.launch.py   # ICP on the map: filter_lidar + map_loader + icp_localization_node + logger
```

## 5.1 Navigation and Obstacle Avoidance using Artificial Potential Field

Artificial Potential Field (APF) was first introduced by Oussama Khatib in 1986.[^2] This involved modeling the robot as a moving particle and the goal position generates an attractive potential, while obstacle generates repulsive potential.

[^2]: O. Khatib, "Real-Time Obstacle Avoidance for Manipulators and Mobile Robots," *The International Journal of Robotics Research*, 5(1), 90–98, 1986. DOI: 10.1177/027836498600500106

For obstacle avoidance and navigation towards the goal a custom Potential Field is designed that becomes the control law of the robot. The goal is to design:

$$U(q) = U_{att}(q) + U_{rep}(q)$$

Where $q$ contains x-y coordinates of the robot.

We can obtain the force of attraction and repulsion by taking negative gradients of these fields:

$$F(q) = -\nabla U_{att}(q) - \nabla U_{rep}(q)$$

### 5.1.1 Attractive Field

Take $q$ as position of robot and $q_{goal}$ as the goal position then the straightforward attractive force can be the distance squared between $q$ and $q_{goal}$ multiplied by the tunable gain $k_{att}$.

$$U_{att}(q) = \frac{1}{2}k_{att}\rho_{goal}^{2}(q) = \frac{1}{2}k_{att}\lVert q - q_{goal}\rVert^{2}$$

$$\nabla U_{att}(q) = k_{att}\rho_{goal}(q)\nabla\rho_{goal}(q) = \frac{1}{2}k_{att}(q - q_{goal})$$

For the correct attractive potential $U_{att}$ we set the following criterions:

1. It should go to zero when it reaches the desired position.
2. It should stay bounded as target position goes to infinity.

It is observed that the above attractive potential can go to infinity if the distance between $q$ and $q_{goal}$ was infinity which could force the robot to travel at infinity speed. So the simplest attractive potential does not obey the 2nd criterion. Also we don't want to clip the forces to zero at desired position because that can introduce discontinuities. What is really need is to get a linear relation, up to some threshold, when the robot is approaching close to goal it stops slowly while also appreciating continuity in the set bounds. That is why we use quadratic function in the attractive field equation.

$$
U_{att} =
\begin{cases}
\dfrac{1}{2}k_{att}\lVert q - q_{goal}\rVert^{2} & : \lVert q - q_{goal}\rVert \le d \\[6pt]
d\,k_{att}\lVert q - q_{goal}\rVert - \dfrac{1}{2}k_{att}d^{2} & : \lVert q - q_{goal}\rVert > d
\end{cases}
$$

$$
\nabla U_{att} =
\begin{cases}
\dfrac{1}{2}k_{att}(q - q_{goal}) & : \lVert q - q_{goal}\rVert \le d \\[6pt]
\dfrac{d\,k_{att}(q - q_{goal})}{\lVert q - q_{goal}\rVert} & : \lVert q - q_{goal}\rVert > d
\end{cases}
$$

Such that the gradient always show the following relation:

<p align="center"><img src="images/fig18-attractive-gradient.png" alt="Figure 18" width="50%"></p>
<p align="center"><em>Figure 18 - Required relation for attractive gradient</em></p>

$U_{att}$ is a global field, meaning it will act on the robot from anywhere.

### 5.1.2 Repulsive Potential Field

The goal of repulsive potential field $U_{rep}(q)$ is to keep the particle (robot) away from the obstacle (detected from the LiDAR scan). We require the repulsive force from the obstacle to be larger as particle (robot) comes closer.

Like $U_{att}$ is global field, we want $U_{rep}$ local such that it acts on the robot only when the robot is near the obstacle up to some threshold.

$$
U_{rep} =
\begin{cases}
\dfrac{1}{2}k_{rep}\left(\dfrac{1}{\rho_b(q)} - \dfrac{1}{\rho_0}\right)^{2} & : \rho_b(q) \le \rho_0 \\[6pt]
0 & : \rho_b(q) > \rho_0
\end{cases}
$$

Where $\rho_0$ is the region of influence and $\rho_b(q)$ is the point on the obstacle that is closest to the robot. When $\rho_b(q)$ is close to zero then $U_{rep}$ is infinity. We drop $U_{rep} = 0$ after $\rho_b(q) > \rho_0$. The gradient of repulsive potential is the following:

$$
\nabla U_{rep} =
\begin{cases}
\dfrac{1}{2}k_{rep}\left(\dfrac{1}{\rho_b(q)} - \dfrac{1}{\rho_0}\right)\dfrac{\nabla\rho_b(q)}{\rho_b(q)^{2}} & : \rho_b(q) \le \rho_0 \\[6pt]
0 & : \rho_b(q) > \rho_0
\end{cases}
$$

Where,

$$\nabla\rho_b(q) = \frac{q - b}{\lVert q - b\rVert}$$

### 5.1.3 Law of Control

The following block diagram shows the structure of how the APF node in ROS2 will work. APF node updates its pose using Odometry but it can also be done using state estimation algorithm like Extended Kalman Filter.

<p align="center"><img src="images/fig19-apf-process-diagram.png" alt="Figure 19" width="80%"></p>
<p align="center"><em>Figure 19 - Process diagram of APF</em></p>

We want the forces to become law of robot movement. After defining the force $F(q) = -\nabla U_{att}(q) - \nabla U_{rep}(q)$ we can define error terms using Odometry (or any other localization algorithm) and use proportional controller to update the position of robot. For better performance PD or PID controller can also be incorporated if the robot moves in an unstable way.

<p align="center"><img src="images/fig20-controller-block-diagram.png" alt="Figure 20" width="70%"></p>
<p align="center"><em>Figure 20 - Controller to move the robot</em></p>

### 5.2 Results

The algorithm was tested by setting a target position which moved the robot, in a stable way, towards the goal while avoiding the obstacle in the front. The results are given below:

<p align="center">
  <img src="images/fig21-results-photo.png" alt="Figure 21" width="30%">
  <img src="images/fig22-pose-animation.png" alt="Figure 22" width="55%">
</p>
<p align="center"><em>Figure 21 – Results &nbsp;&nbsp;&nbsp;&nbsp; Figure 22 – The robot reaches its goal position (1,0) while avoiding the obstacle</em></p>

<p align="center">
  <img src="images/fig23-attractive-field-plot.png" alt="Figure 23" width="30%">
  <img src="images/fig24-repulsive-field-plot.png" alt="Figure 24" width="30%">
  <img src="images/fig25-distance-error-plot.png" alt="Figure 25" width="30%">
</p>
<p align="center"><em>Figure 23 - Attractive field &nbsp;&nbsp;&nbsp;&nbsp; Figure 24 - Repulsive field &nbsp;&nbsp;&nbsp;&nbsp; Figure 25 - Distance error</em></p>

### 5.3 Nodes used

Both nodes are in the `apf_pkg` package.

| Node | What it does |
|---|---|
| `apf_node` | the planner: computes the attractive force from the goal (5.1.1) and the repulsive force from `/scan_filtered` (5.1.2), and publishes them on `/U_att` and `/U_rep` |
| `apf_controller` | the law of control (5.1.3): turns the force into linear and angular velocity on `/cmd_vel`, and stops the robot at the goal |
| `logger` | writes the pose, the forces and the commands to a CSV file |

```bash
ros2 launch apf_pkg apf_launch.launch.py     # apf_node + apf_controller + logger
```

The goal is given with "2D Goal Pose" in RViz2. The pose comes from the Extended Kalman Filter of section 6 when it is running (`pose_source:=ekf`), otherwise from the odometry.

## 6.1 Extended Kalman Filter

### 6.1.1 Minimum Mean-Squared Estimation

According to the minimum Mean-Squared estimator optimization, the best estimate of the random variable (or vector) $X = x_i$ given some measurement $Y = y_j$ is given by $E[X \mid Y = y]$ where:

$$E(X \mid Y = y) = \sum_i x_i\, P(X = x_i \mid Y = y)$$

So conditional expectation involves also knowing the joint distribution $P(X = x_i \mid Y = y)$.

### 6.1.2 For Gaussian Distributions

For Gaussian vectors, estimating the joint $P(X = x_i \mid Y = y)$ becomes easier as the Gaussian distributions is represented by two parameters 1) mean and 2) variance. Conditional expectation and conditional covariance of gaussian vectors is:

$$E(x_k \mid y_k) = E(x_k) + Cov(x_k, y_k)\,Cov(y_k)^{-1}\big(y_k - E(y_k)\big)$$

$$P_k = Cov(x_k \mid y_k) = Cov(x_k) - Cov(x_k, y_k)\,Cov(y_k)^{-1}\,Cov(y_k, x_k)$$

### 6.1.3 Extended Kalman Filter

Given the discrete-time nonlinear state-space model representing some state:

$$x = \boldsymbol{f}(\boldsymbol{x}, \boldsymbol{u}) + \boldsymbol{w_k}\,, \quad \boldsymbol{w_k} \in \mathcal{N}(\boldsymbol{0}, \boldsymbol{Q_k})$$

Where $\boldsymbol{Q_k} = Cov(\boldsymbol{w_k})$ is the process noise covariance.

#### 6.1.3.1 Linearization

We first linearize $\boldsymbol{f}(\boldsymbol{x},\boldsymbol{u})$ on operating points: $x_0$ and $u_0$.

$$f(x_k, u_k) \approx f(x_0, u_k) + \left.\frac{\partial f}{\partial x_k}\right|_{x_0,u_k}(x_k - x_0)$$

#### 6.1.3.2 Prediction Step

Using MMSE the best estimate of $x_k$ is given by conditional expectation. It turns out that the predicted state is just the measurement obtained at operating points.

$$\hat{x}_{k+1|k} = f(x_k, u_k)$$

In order to propagate uncertainty we also need the covariance of the predicted state.

$$P_{k+1|k} = F_k\,E\big((x - \hat{x}_k)(x - \hat{x}_k)^T \mid Y_k\big)\,F_k^T + E(w_k w_k^T \mid Y_k)$$

Using the conditional covariance of gaussian it turns out that the covariance of predicted state is:

$$P_{k+1|k} = F_k P_k F_k^T + G_k Q_k G_k^T$$

Where:

- $F_k = \dfrac{\partial f}{\partial x_k}$ is the Jacobian w.r.t state.
- $G_k = \dfrac{\partial f}{\partial u_k}$ is the Jacobian w.r.t input.

#### 6.1.3.3 Correction Step

Because the predicted state has flaws, the EKF requires a measurement model that will be taken as reference to correct the predicted state:

$$y_{k+1} = h(x_{k+1}, u_{k+1}) + v_{k+1}$$

Where $v_{k+1} \in \mathcal{N}(\boldsymbol{0}, \boldsymbol{M_k})$ is the measurement noise and $\boldsymbol{M_k}$ measurement noise covariance.

We also linearize $h(x_{k+1}, u_{k+1})$ and find that:

$$y_{k+1} = C\,x_{k+1} + v_{k+1}$$

Where $C = \left.\dfrac{\partial h}{\partial x_k}\right|_{x_{k+1|k}, u_{k+1}}(x_{k+1} - x_{k+1|k})$.

Using the previous result we use $\hat{x}_{k+1|k}$, $P_{k+1|k}$ to compute $\begin{pmatrix}\hat{x}_{k+1}\\ P_{k+1}\end{pmatrix}$.

For that we wish to compute the joint distribution:

$$
\begin{pmatrix}x_{k+1}\\ y_{k+1}\end{pmatrix}\Big|Y_k \sim
\mathcal{N}\left(
\begin{bmatrix}E(x_{k+1}\mid Y_k)\\ E(y_{k+1}\mid Y_k)\end{bmatrix},
\begin{bmatrix}Cov(x_{k+1},x_{k+1}\mid Y_k) & Cov(x_{k+1},y_{k+1}\mid Y_k)\\ Cov(y_{k+1},x_{k+1}\mid Y_k) & Cov(y_{k+1},y_{k+1}\mid Y_k)\end{bmatrix}
\right)
$$

To update expected value of state we use conditional expectation (like in the prediction step):

$$
\begin{bmatrix}E(x_{k+1}\mid Y_k)\\ E(y_{k+1}\mid Y_k)\end{bmatrix} = E(x_{k+1}, y_{k+1}\mid Y_k)
$$

$$
E(x_{k+1}, y_{k+1}\mid Y_k) = E(x_{k+1}\mid Y_k) + Cov(x_{k+1}, y_{k+1}\mid Y_k)\cdot Cov(y_{k+1}\mid Y_k)^{-1}\cdot\big(y_{k+1} - E(y_{k+1}\mid Y_k)\big) = \hat{x}_{k+1\mid k+1}
$$

Where:

- $E(x_{k+1}\mid Y_k) = \hat{x}_{k+1\mid k}$ — given by prediction step.
- $Cov(x_{k+1}, y_{k+1}\mid Y_k) = Cov(x_{k+1}, x_{k+1}\mid Y_k)\,C_{k+1}^T = P_{k+1\mid k}\,C_{k+1}^T$
- $Cov(y_{k+1}\mid Y_k)^{-1} = \big(C_{k+1}P_{k+1\mid k}C_{k+1}^T + Cov(v_{k+1})\big)^{-1}$
- $E(y_{k+1}\mid Y_k) = C_k\,\hat{x}_{k+1\mid k}$

We define the Kalman Gain $K_{k+1}$:

$$K_{k+1} = Cov(x_{k+1}, y_{k+1}\mid Y_k)\cdot Cov(y_{k+1}\mid Y_k)^{-1} = P_{k+1\mid k}C_{k+1}^T\big(C_{k+1}P_{k+1\mid k}C_{k+1}^T + Cov(v_{k+1})\big)^{-1}$$

Therefore, in the most simplistic way if the measurement model and state model predicted same values then the current state is equal to the predicted state. If they were not the same then the difference between $\big(y_{k+1} - E(y_{k+1}\mid Y_k)\big)$ is scaled by the Kalman gain $K_{k+1}$ and added to predicted state to provide the best estimate of the state:

$$\hat{x}_{k+1\mid k+1} = \hat{x}_{k+1\mid k} + K_{k+1}\big(y_{k+1} - E(y_{k+1}\mid Y_k)\big)$$

To be ready for the next time index we also need to propagate the covariance $P$ in the correction step:

$$P_{k+1\mid k+1} = P_{k+1\mid k} - P_{k+1\mid k}C_{k+1}^T\big(C_{k+1}P_{k+1\mid k}C_{k+1}^T + Cov(v_{k+1})\big)^{-1}C_{k+1}P_{k+1\mid k}$$

$$P_{k+1\mid k+1} = (I - K_{k+1}C_{k+1})\,P_{k+1\mid k}  $$

### 6.1.4 Filter Equations

#### 6.1.4.1 Odometry Prediction Model

We need to propagate uncertainty in Odometry using its state-space model. The uncertainty in odometry comes from wheel encoders.

The state-space model of odometry is:

$$
\dot{\boldsymbol{x}} = \begin{pmatrix}\dot{x}\\ \dot{y}\\ \dot{\theta}\end{pmatrix} =
\begin{pmatrix}\cos(\theta) & -\sin(\theta) & 0\\ \sin(\theta) & \cos(\theta) & 0\\ 0 & 0 & 1\end{pmatrix}
\begin{pmatrix}v\\ 0\\ w\end{pmatrix}
$$

$$
\begin{pmatrix}v\\ w\end{pmatrix} =
\begin{pmatrix}r_R/2 & r_L/2\\ r_R/2b & -r_L/2b\end{pmatrix}
\begin{pmatrix}\dot\varphi_R\\ \dot\varphi_L\end{pmatrix}
$$

Where:

- $r_R$ is radius of right wheel and $r_L$ is radius of left wheel.
- $\dot\varphi_R$ is angular velocity of right wheel and $\dot\varphi_L$ is angular velocity of left wheel.

Comparing the equations we get:

$$
\begin{pmatrix}\dot{x}\\ \dot{y}\\ \dot{\theta}\end{pmatrix} =
\begin{pmatrix}
\dfrac{r_R}{2}\cos\theta & \dfrac{r_L}{2}\cos\theta \\[6pt]
\dfrac{r_R}{2}\sin\theta & \dfrac{r_L}{2}\sin\theta \\[6pt]
\dfrac{r_R}{2b} & -\dfrac{r_L}{2b}
\end{pmatrix}
\begin{pmatrix}\dot\varphi_R\\ \dot\varphi_L\end{pmatrix}
$$

After performing forward Euler rule using sampling time $\Delta t$:

$$x_{k+1} = x_k + \Delta t\left(\dot\varphi_R\frac{r_R}{2}\cos\theta_k + \dot\varphi_L\frac{r_L}{2}\cos\theta_k\right)$$

$$y_{k+1} = y_k + \Delta t\left(\dot\varphi_R\frac{r_R}{2}\sin\theta_k + \dot\varphi_L\frac{r_L}{2}\sin\theta_k\right)$$

$$\theta_{k+1} = \theta_k + \Delta t\left(\dot\varphi_R\frac{r_R}{2b} - \dot\varphi_L\frac{r_L}{2b}\right)$$

The state-space is:

$$
f(x_{k+1}, u_k) =
\begin{pmatrix}
x_k + \Delta t\left(\dot\varphi_R\dfrac{r_R}{2}\cos\theta_k + \dot\varphi_L\dfrac{r_L}{2}\cos\theta_k\right) \\[8pt]
y_k + \Delta t\left(\dot\varphi_R\dfrac{r_R}{2}\sin\theta_k + \dot\varphi_L\dfrac{r_L}{2}\sin\theta_k\right) \\[8pt]
\theta_k + \Delta t\left(\dot\varphi_R\dfrac{r_R}{2b} - \dot\varphi_L\dfrac{r_L}{2b}\right)
\end{pmatrix}
$$

$$u_k = \begin{pmatrix}1 & 0\\ 0 & 1\end{pmatrix}\begin{pmatrix}\dot\varphi_R\\ \dot\varphi_L\end{pmatrix}$$

The Jacobians of state-space is:

$$
F_k = \frac{\partial f}{\partial x} =
\begin{pmatrix}
1 & 0 & -\Delta t\left(\dot\varphi_R\dfrac{r_R}{2}\sin\theta_k + \dot\varphi_L\dfrac{r_L}{2}\sin\theta_k\right) \\[8pt]
0 & 1 & \Delta t\left(\dot\varphi_R\dfrac{r_R}{2}\cos\theta_k + \dot\varphi_L\dfrac{r_L}{2}\cos\theta_k\right) \\[8pt]
0 & 0 & 1
\end{pmatrix}
$$

$$
G_k = \frac{\partial f}{\partial u} =
\begin{pmatrix}
\Delta t\dfrac{r_R}{2}\cos\theta_k & \Delta t\dfrac{r_L}{2}\cos\theta_k \\[8pt]
\Delta t\dfrac{r_R}{2}\sin\theta_k & \Delta t\dfrac{r_L}{2}\sin\theta_k \\[8pt]
\Delta t\dfrac{r_R}{2b} & -\Delta t\dfrac{r_L}{2b}
\end{pmatrix}
$$

Then covariance of odometry can be propagated using:

$$P_{k+1\mid k} = F_k P_k F_k^T + G_k Q_k G_k^T$$

#### 6.1.4.2 LiDAR Measurement Model

The LiDAR measurement model is required in the correction step of EKF.

$$\hat{x}_{k+1\mid k+1} = \hat{x}_{k+1\mid k} + K_{k+1}\big(y_{k+1} - E(y_{k+1}\mid Y_k)\big)$$

$E(y_{k+1}\mid Y_k) = C_k\,\hat{x}_{k+1\mid k}$ comes from odometry prediction above and $y_{k+1}$ is LiDAR measurement which comes from ICP algorithm. The ICP algorithm is estimating a member of $SE(2)$ with special properties.

$$^{W}T_Q = {^{W}T_P}\,{^{P}T_Q} \in SE(2)$$

Which is the reason why performing $\big(y_{k+1} - E(y_{k+1}\mid Y_k)\big)$ is not valid. The $\big(y_{k+1} - E(y_{k+1}\mid Y_k)\big)$ term must also be a member of $SE(2)$ group and the process proceeds towards treating Kalman Filter using Lie Algebra.

But for simplicity simpler measurement is assumed. Instead of $^{W}T_Q$ homogeneous transformation matrix we just obtain x-y position and yaw angle. Thus the measurement model of ICP pose estimation is:

$$
z_{meas} = C\begin{bmatrix}x_{icp}\\ y_{icp}\\ \theta_{icp}\end{bmatrix}
$$

Where the Jacobian $C$ is identity:

$$C = \begin{bmatrix}1 & 0 & 0\\ 0 & 1 & 0\\ 0 & 0 & 1\end{bmatrix}$$

Effectively the odometry and ICP algorithm estimates the same random variables and the resulting EKF is simpler.

As the Kalman Gain is:

$$K_{k+1} = P_{k+1\mid k}C_{k+1}^T\big(C_{k+1}P_{k+1\mid k}C_{k+1}^T + R\big)^{-1}$$

Where $R = Cov(v_{k+1})$ the covariance of measurement noise, better performance of Kalman Filter involve tuning the covariance matrix:

$$
R = \begin{pmatrix}\sigma_{xx} & 0 & 0\\ 0 & \sigma_{yy} & 0\\ 0 & 0 & \sigma_{\theta\theta}\end{pmatrix}
$$

Where $\sigma_{xx}$, $\sigma_{yy}$, and $\sigma_{\theta\theta}$ are variance of estimates of x-y position and yaw-angle.

- If we want EKF to trust a measurement less, we increase the variance of that measurement in $R$ matrix so that the corresponding Kalman gain is less for that measurement.
- If we want EKF to trust a measurement more, we decrease the variance of that measurement in $R$ matrix so that the corresponding Kalman gain is high for that measurement.

#### 6.1.4.3 Results

The first plot in Figure-26 shows the robot moving in a defined circular path, of which odometry gave good estimate. Since ICP algorithm doesn't work well for open environments, it gave bad estimates and also corrupted the EKF results. As a result we need to increase $\sigma_{xx}$ and $\sigma_{yy}$ and decrease $\sigma_{\theta\theta}$.

<p align="center"><img src="images/fig26-ekf-circular-path.png" alt="Figure 26" width="45%"></p>
<p align="center"><em>Figure 26</em></p>

After performing tuning the robot was set to move towards goal position using Artificial Potential Field and it was observed, shown in Figure-27, that the robot gets unstable at the goal position. Focusing on EKF results we see that the robot is now drifted EKF out of the map, because ICP was using odometry for guessing to converge to correct local minima.

<p align="center"><img src="images/fig27-ekf-drift.png" alt="Figure 27" width="45%"></p>
<p align="center"><em>Figure 27</em></p>

After correcting the convergence problem in the ICP algorithm, improved results were observed in the EKF, shown in Figure-28. However, the robot occasionally became partially stuck or slipped while crossing the boundaries between floor tiles, causing the wheel odometry to provide inaccurate estimates of the robot's motion. In these cases, the EKF relied more heavily on the yaw-angle estimate obtained from ICP, resulting in a better overall state estimate. Nevertheless, the localization accuracy was still not sufficient for reliable performance.

<p align="center"><img src="images/fig28-ekf-tuned.png" alt="Figure 28" width="45%"></p>
<p align="center"><em>Figure 28</em></p>

### 6.2 Process Noise Covariance

Obtaining process noise covariance is one of the toughest part of implementing a Kalman Filter. Normally it can be tuned but it can also be experimentally estimated which is what I have done.

<p align="center"><img src="images/fig29-process-noise-path.png" alt="Figure 29" width="55%"></p>
<p align="center"><em>Figure 29</em></p>

The robot was commanded to travel a defined path in both real and simulator (Gazebo) after that we obtain residuals:

$$
e_k^{W} = \begin{bmatrix}\dot\varphi_L^{(k)}\\ \dot\varphi_R^{(k)}\end{bmatrix}_{ref} - \begin{bmatrix}\widehat{\dot\varphi}_L^{(k)}\\ \widehat{\dot\varphi}_R^{(k)}\end{bmatrix}
$$

<p align="center"><img src="images/fig30-wheel-velocity-residuals.png" alt="Figure 30" width="80%"></p>
<p align="center"><em>Figure 30</em></p>

Then covariance of residuals can be obtained:

$$\hat{Q}_W = \frac{1}{N-1}\sum_k e_k^{W}(e_k^{W})^T$$

The following result was obtained using MATLAB:

<p align="center"><img src="images/fig31-qw-covariance.png" alt="Figure 31" width="35%"></p>
<p align="center"><em>Figure 31 - Process noise covariance of odometry</em></p>

### 6.3 Nodes used

Both filters are in the `ekf_pkg` package. They use the same odometry prediction model (6.1.4.1) and differ in the measurement.

| Node | What it does |
|---|---|
| `ekf_node` | prediction from the odometry, correction with the ICP pose on `/icp/pose`; publishes `/ekf_pred` |
| `ekf_with_mapping` | prediction from the odometry, correction by comparing the LiDAR scan directly with the map (the LiDAR measurement model of 6.1.4.2, no ICP); publishes `/ekf_pred_map` |
| `logger`, `logger_map` | write the odometry, measurement and filter poses to a CSV file, for `ekf_node` and `ekf_with_mapping` |

```bash
ros2 launch ekf_pkg ekf_pkg.launch.py        # ekf_node + logger
ros2 launch ekf_pkg ekf_pkg_map.launch.py    # ekf_with_mapping + logger_map
```

### 6.4 Launch files for the whole process

The `robot_bringup` package starts the nodes of sections 4, 5 and 6 together, so one command runs localization and navigation.

| Launch file | Nodes it starts | Use |
|---|---|---|
| `bringup.launch.py` | `filter_lidar`, `map_loader`, `icp_localization_node`, `ekf_node`, `apf_node`, `apf_controller`, loggers | ICP + EKF + potential field: the robot drives itself to the goal |
| `bringup_map.launch.py` | `filter_lidar`, `map_loader`, `ekf_with_mapping`, `apf_node`, `apf_controller`, loggers | scan-vs-map EKF + potential field, without ICP: the robot drives itself to the goal |
| `bringup_cmd.launch.py` | `filter_lidar`, `map_loader`, `icp_localization_node`, `ekf_node`, loggers | ICP + EKF only: localization while the robot is driven by hand |
| `bringup_cmd_no_icp.launch.py` | `filter_lidar`, `map_loader`, `ekf_with_mapping`, loggers | scan-vs-map EKF only: localization while the robot is driven by hand |
| `start_cmd.launch.py` | `cmd_robot_path`, `logger` | drives the square or circle path of section 3 |

The whole process on the robot:

```bash
# 1. make a map: drive the robot around the room, then stop with Ctrl+C (the map is saved)
ros2 launch lidar_odom make_map.launch.py
python3 use_map.py

# 2. localize and navigate on that map
ros2 launch robot_bringup bringup_map.launch.py       # or bringup.launch.py
```

After step 2, in RViz2 give the "2D Pose Estimate" where the robot is on the map and then a "2D Goal Pose". Add `move:=false` to compute everything without moving the robot.

## 7.1 Deliverables

This work is easily available on GitHub: [https://github.com/huzaifa-tahir-40/slam](https://github.com/huzaifa-tahir-40/slam)

It has 5 packages,

`apf_pkg` starts the artificial potential field for navigation and obstacle avoidance.

```bash
ros2 launch apf_pkg apf_launch.launch.py
```

`lidar_pkg` starts lidar filtering, ICP algorithm for recursive map updates and pose estimation, and map loader for loading and updating the map.

```bash
ros2 launch lidar_odom lidar_pkg.launch.py
```

`odom_cmd` can command the robot to travel a path using either open-loop and closed-loop control. The following command will make robot start moving in a defined path (currently circle).

```bash
ros2 launch odom_cmd odom_log.launch.py
```

`ekf_pkg` starts Extended Kalman Filter localization, uses odometry, from `/odom` topic, and LiDAR reference for correction. There are two EKF nodes, one node uses pose reference from the ICP algorithm on the topic `/icp/pose` and the other EKF node compares LiDAR measurements in polar coordinates on a fixed frame with landmarks on the map in the correction step.

```bash
ros2 launch ekf_pkg ekf_pkg.launch.py
ros2 launch ekf_pkg ekf_pkg_map.launch.py
```

Because all packages work together to achieve the purpose, the `robot_bringup` package runs other packages simultaneously. Initial pose from RViz2 will need to be published to make things work.

```bash
ros2 launch robot_bringup bringup.launch.py
ros2 launch robot_bringup bringup_map.launch.py
ros2 launch robot_bringup bringup_cmd.launch.py
ros2 launch robot_bringup bringup_cmd_no_icp.launch.py
ros2 launch robot_bringup start_cmd.launch.py
```

## 8.1 Debugging notes (December 2026)

The filter that "was not converging", the jumping map and the unstable potential field were
revisited four months after the internship. This section lists what was wrong, what was changed
and how to run the result. The equations of sections 3 to 6 are unchanged; what changed is how
they are fed. A longer version with the original and the fixed code side by side and with
figures is in [Debugging-Report.pdf](Debugging-Report.pdf).

### 8.1.1 How to run

```bash
cd <workspace>            # the folder that contains src/ and map.csv
colcon build && source install/setup.bash

# 1. make a map (drive the robot around, then save)
ros2 launch lidar_odom make_map.launch.py
ros2 service call /save_map std_srvs/srv/Trigger      # -> maps/map_<time>.csv, also saved on Ctrl+C
cp maps/map_<time>.csv map.csv

# 2. localise and navigate
ros2 launch robot_bringup bringup.launch.py            # ICP + EKF + APF
#   or  bringup_map.launch.py                          # scan-vs-map EKF + APF, no ICP
#   add  move:=false  for a dry run (forces are computed, the robot is not commanded)
#   add  use_sim_time:=true  in Gazebo,  csv_path:=/path/to/map.csv  for another map
#   the robot's settings (topics, wheel geometry, limits) come from
#        src/robot_bringup/config/microros_v2.yaml (8.1.4)
```

In RViz2 set the fixed frame to `odom`, show `/map_pointcloud` and `/scan`, give the
"2D Pose Estimate" where the robot is on the map and then a "2D Goal Pose".

The map is looked for in `$SLAM_WS`, else in the colcon workspace the packages were built in,
else in the current directory (the original code only worked in `~/apf_ws`). Logs go to
`<workspace>/my_logs/`.

| Topic | Frame | Meaning |
|---|---|---|
| `/map_reference` | `map` | saved map after the initial-pose transform (eq. of section 4.1). Never moves; ICP and the map EKF register against it |
| `/map_pointcloud` | `odom` | the same map moved on top of the scan (recursive update of section 4.1.1), for display |
| TF `map -> odom` | | the accumulated correction |
| `/icp/pose` | `map` | ICP pose, stamped with the stamp of the scan it was computed from |
| `/ekf_pred`, `/ekf_pred_map` | `map` | EKF with ICP pose measurement / EKF with scan-vs-map measurement |

### 8.1.2 What was wrong

**EKF (`ekf_node`) - why it did not converge**

1. The yaw innovation $\theta_{icp}-\hat\theta$ was not wrapped to $[-\pi,\pi)$. Near $\pm\pi$ the innovation was $2\pi$ (6.27 rad was recorded) and one update threw the state across the room.
2. The filter ran on a 50 Hz timer and applied the correction on every tick, but ICP delivers 10 poses per second: every measurement was fused about five times. The covariance shrank as if five independent sensors had been read, and the pose being fused was up to 0.2 s old while it was compared with the current prediction. Each ICP pose is now used once, and it is carried from the scan stamp to "now" with the filter's own dead reckoning before the update.
3. $G_kQG_k^T$ is of the order $10^{-10}$ per 20 ms step ($\Delta t\,r/2 \approx 3\cdot10^{-4}$, $Q\approx10^{-3}$). With nothing else added, $P$ collapsed, $K\to0$ and the filter repeated the odometry and could not recover from a wrong start. $Q$ only describes encoder noise; slip, tile joints and calibration are not in it. A motion-proportional term was added ($4\cdot10^{-4}\,\mathrm{m^2}$ per metre, $2\cdot10^{-4}\,\mathrm{rad^2}$ per radian) and tuned on the recorded bag until the innovations were white.
4. `/joint_states.velocity` on the robot used during the internship is the wheel surface speed in m/s, not rad/s (in Gazebo it is rad/s). The velocity terms of $F_k$ were therefore 30 times too small on the robot, and the state was propagated with the `/odom` twist while the covariance was propagated with the joint speeds. Wheel speeds are now reconstructed from pose increments (`/odom`) or encoder position increments (`/joint_states`), which are the same in both worlds.
5. $\hat Q_W$ of section 6.2 is ordered $[L,R]$, the columns of $G_k$ are $[R,L]$; the two diagonal entries were swapped.
6. $P=(I-KC)P$ loses symmetry and positive definiteness in floating point. Replaced by the Joseph form $P=(I-KC)P(I-KC)^T+KRK^T$ with a symmetrisation, and `inv` by `solve`.
7. $\Delta t$ came from the node's wall clock instead of the message stamps, so timer jitter went straight into the prediction.
8. `/initialpose` was only read at the first timer tick, which is always before the click in RViz: the filter started at the origin whatever the initial pose was.
9. Nothing rejected a bad measurement, and ICP published results that had not converged. There is now a $\chi^2$ gate on the normalised innovation (16.27, 3 dof) that reopens after three consecutive rejections.
10. The ICP covariance was $\mathrm{rmse}^2(J^TJ)^{-1}$ with floors of $10^{-3}$ and $10^{-5}$, unrelated to the real scatter (measured on the bag: 6 mm and 4 mrad). $R$ is now consistent with it (normalised innovation squared about 0.8 to 1.4 for 3 degrees of freedom).

**Recursive map update (`map_loader`, `icp_localization_node`) - why the map jumped**

1. The map loader re-published the moved map on `/map_pointcloud`, the same topic ICP used as its reference, and it always re-derived the moved map from the untouched CSV points. The pose ICP returned was relative to the moved map but was applied to the original one, so the map alternated between two positions on every scan (median jump 7 cm, up to 0.6 m on the bag) and took ICP and the EKF with it. The reference (`/map_reference`) and the display (`/map_pointcloud`) are now separate, and the correction is $C_k = T_{odom}(k)\,T_{icp}(k)^{-1}$, the closed form of $p^+_{map}=R^T(p^-_{map}-t)$.
2. The translation of that update was computed as $t_{odom}-R_{odom}\,t$; composing $T_{odom}T_{icp}^{-1}$ gives $t_{odom}-R_{odom}R^{T}t$. The missing $R^T$ grows with the heading difference between the map and the odometry frame. The update also used the latest odometry instead of the odometry at the stamp of the scan.
3. The ICP initial guess was the last EKF pose (itself made from ICP), with no motion between scans, and correspondences were gated at 0.1 m: one fast turn and ICP had no correspondences left. The guess is now the last pose moved by the odometry increment between the two scan stamps, with a coarse (0.4 m) then fine (0.1 m) gate.
4. The initial-pose transform assumed the robot was at the odometry origin and that the pose was clicked on the raw CSV rather than on the map as displayed.
5. Smaller ones: the early return of `icp_2d` returned 7 values where 9 were unpacked; the 3.2 cm LiDAR offset was ignored; the KD-tree of the map was rebuilt for every scan; the latched map was subscribed with a volatile QoS.

**Mapping (`icp_mapping`)**: scans were accumulated with raw odometry only (the latest `/odom` message, not the one at the stamp of the scan), so drift was baked into the map and walls were drawn several times. Each key-frame scan is now registered against the map built so far before it is inserted (`use_icp:=false` gives the old behaviour).

**LiDAR filter**: the MAD scale had a fallback of $10^{-6}$; on a smooth wall it rejected every point more than a few micrometres from the local median. The scale is now bounded below by the sensor noise.

**Scan-vs-map EKF (`ekf_with_mapping`)**: every return was paired with the nearest map point within 1 m and treated as a range and bearing measurement of that point, and one Kalman update was run per ray with all innovations computed at the prior. The nearest wall point is almost never the point the ray hit, and 200 sequential updates of the same error made the covariance collapse (reported $\sigma$ 0.4 mm at 14 cm real error). Now: expected range along the ray for wall points, range and bearing only for isolated objects, association gate 0.12 m, all returns of a scan fused in one iterated update.

**Artificial potential field**

1. The controller subscribed to `/ekf_pred` with the wrong message type, never received a pose and steered with $\theta=0$, while the planner used `/odom`. Both now take the same pose (`pose_source`).
2. The repulsive gradient was summed over every ray inside $\rho_0$: a wall seen by 60 rays pushed 60 times harder than a chair leg, and $|\nabla U_{rep}|$ reached 2700 against $|\nabla U_{att}|\approx0.25$. It is now taken from the closest point of each obstacle (section 5.1.2), with $\rho$ measured from the robot's surface and bounded below.
3. The stop condition was $|F|<10^{-6}$, which with $F=k_{att}(q-q_{goal})$ means a fraction of a micrometre from the goal: it never triggered. At the goal $F\to0$, $\mathrm{atan2}(F_y,F_x)$ is noise and the robot kept turning (Figure 27). The controller now stops inside 4 cm of the goal and restarts only beyond 8 cm.
4. $v=K_v|F|$ did not depend on the heading error, so the robot drove forward at full speed while pointing the wrong way, and $\omega$ was limited to $\pm5$ rad/s, far more than the robot can do. Now $v=\min(K_v|F|,v_{max})\max(0,\cos e_\theta)$.
5. Head-on obstacles are a local minimum of a pure potential field; a tangential component (`K_tan`, 0 to disable) leads the robot around them.
6. The gains were retuned for the corrected field: `K_att` 5 → 2, `K_rep` 2 → 0.001, `Kw` 0.5 → 1.5. `alpha` was declared but never used; it is now the low-pass factor applied to the force at every control step (0.25 at 20 Hz). See `apf_pkg/config/apf.yaml`.

**Infrastructure**: `tf_transformations` (not installed with ROS 2 Jazzy) is no longer needed; `bringup_map.launch.py` included a file that does not exist; `lidar_pkg_no_icp.launch.py` still started ICP; six logger nodes were all called `logger` (three of them run together in the bringup); the EKF logger read the 3x3 gain as 2x2; loggers wrote arrays with line breaks into CSV cells; the path driver counted timer ticks instead of time and drove two circles per loop; on Ctrl+C the last velocity command stayed active, because the stop message was sent after rclpy had already shut the context down (the four nodes that command velocity now handle SIGINT and SIGTERM themselves and send zero first).

### 8.1.3 Results

Recorded lab run (`my_bag`, 248 s), mean error after the robot starts moving, against an offline scan-to-map registration of every scan (itself accurate to about a centimetre):

| | position | heading |
|---|---|---|
| wheel odometry | 0.117 m | 0.199 rad |
| original ICP / EKF | 0.6 to 1.1 m (lost) | 0.3 to 0.9 rad |
| original `ekf_with_mapping` | 0.142 m | 0.019 rad |
| ICP | 0.008 m | 0.003 rad |
| EKF (`ekf_node`) | 0.007 m | 0.004 rad |
| EKF (`ekf_with_mapping`) | 0.011 m | 0.005 rad |

The displayed map now moves 4 mm (median) between updates instead of 7 cm.

The same bag played with `ros2 bag play` into the built nodes gives the same picture: ICP 0.007 m / 0.003 rad, `ekf_node` 0.007 m / 0.004 rad, `ekf_with_mapping` 0.010 m / 0.004 rad.

Mapping and navigation were tested in a 2D simulation (differential drive, LDS-02-like scan, odometry drift and slip): map points lie within 2.5 cm of the true walls (95th percentile; 11.3 cm before), and 15 of 15 navigation scenarios (obstacle head-on and offset, goal behind the robot, wrong initial pose, odometry not starting at zero) reach the goal within 4 cm without touching anything. The original code in the same standard scenario touches the obstacle and is still circling 1.18 m from the goal after 66 s.

The launch files were then run unchanged in Gazebo (a world with nine pillars), compared with Gazebo's true pose:

| Session | What was done | Result |
|---|---|---|
| 1: small map | map from one 0.35 m circle, then three goals with `bringup.launch.py` and `bringup_map.launch.py` | map points within 2.2 cm of the true pillar surfaces (95 %). Goals reached at 4.2, 3.7 and 1.8 cm. Filter error while driving 1.0 to 1.3 cm |
| 2: other start, imperfect initial pose | robot started elsewhere and turned by 2.4 rad; initial pose given 3.6 cm and 0.05 rad off; two goals | 6 mm and 5 mrad after anchoring. Goals reached at 3.3 and 2.8 cm. Filter error while driving 1.3 to 1.8 cm |
| 3: map of the whole area | the potential field (on odometry) drove a 7 m loop through the pillars while mapping; then five goals on the new map | mapping pose 5 mm (max 14 mm) while odometry was up to 32 cm and 0.19 rad off. Goals reached at 2.9 to 3.8 cm. Filter error 4 to 7 mm, max 16 mm |

In all sessions the smallest gap between the robot and a pillar was 9.7 cm, the commands stayed within 0.18 m/s and 1.5 rad/s, and no node raised an error. All four bringup launch files exit within one second of Ctrl+C, and the last message on `/cmd_vel` is zero.

Two things to keep in mind on the robot:

- **Map the whole area.** With the small map of sessions 1 and 2 the estimate was biased by 1.5 to 2 cm among the pillars, because the map only held the pillar faces seen from the mapping circle. With the full map of session 3 the bias disappeared.
- **The initial pose must be roughly right.** A click error of a few centimetres and a few degrees is corrected within seconds. With a grossly wrong pose (76° off in one test) ICP rejects every scan and the filter runs on odometry with a growing covariance; it does not jump to a wrong place, but it does not find the right one either. Give the pose again.

**Not tested on the real robot.** Localisation is verified on the recorded bag; mapping and navigation only in simulation, because the bag contains no navigation. For the first run on the robot use `move:=false` and watch `/U_att` and `/U_rep` while moving the robot by hand, then a low `v_max`.

Things that are still approximations: the scan is treated as taken at its header stamp (de-skewing made registration worse on the LDS-02 data, so it is off by default), the effective wheel separation measured on the bag is 0.175 m rather than 0.160 m (only matters with `input_source:=joint_states`), and the potential field remains a local method (the tangential term gets the robot round single obstacles, not out of a dead end).

The `build/`, `install/` and `log/` folders in this repository were made from the old code; run `colcon build` again before use.

### 8.1.4 Running on the Yahboom MicroROS V2 (the default robot)

Everything that depends on the robot is in one parameter file per robot, in `src/robot_bringup/config/`. Every launch file takes it with the `robot` argument. The default is `microros_v2`. `robot:=none` loads no file and leaves the values built into the nodes.

```bash
ros2 launch lidar_odom make_map.launch.py                 # 1. make a map
ros2 launch robot_bringup bringup_cmd.launch.py           # 2. localisation only
ros2 launch robot_bringup bringup.launch.py move:=false   # 3. + navigation, dry run
```

| | Yahboom MicroROS V2 |
|---|---|
| Wheel odometry | `/odom_raw`, best-effort, 10 Hz (`/odom` there is Yahboom's own IMU fusion) |
| Velocity command | `geometry_msgs/Twist` |
| LiDAR | T-mini Plus, 0.05 to 12 m |
| Wheel radius, wheel separation | 0.03375 m, 0.1714 m (firmware constants in Yahboom's course pages) |
| LiDAR mounting, robot radius | **placeholders** until read from the robot / measured |

The wheel geometry is only read by the EKF nodes. With `input_source:=odom` it cancels out of the predicted pose (the robot's firmware already turned the encoder pulses into `/odom_raw`); it only scales the small wheel-speed term of the process noise.

What changed in the nodes for this: odometry subscriptions are best-effort (a reliable subscription receives nothing from a best-effort publisher), `cmd_vel_stamped:=false` makes the controller and the path drivers publish a plain `Twist`, and `lidar_yaw` in `filter_lidar` turns the scan when the LiDAR's zero direction is not the robot's forward direction.

The LiDAR mounting cannot be taken from the documentation. With the robot's own bringup running (`ros2 launch microros_v2_bringup car_base.launch.py`), run

```bash
ros2 run robot_bringup probe_robot
```

It only listens. It prints the topics, rates, the type the robot expects on `/cmd_vel`, the clock offset, the LiDAR position from TF, and the lines to paste into `microros_v2.yaml`.

Tested by replaying the run recorded during the internship, re-shaped into the Yahboom topic layout (`/odom_raw` best-effort at 10 Hz, `Twist`): the ICP poses agree with the normal replay to 4 mm on average, which is the run-to-run repeatability. Also tested in Gazebo on a stand-in model of the robot (8.1.5). **Not tested on the Yahboom robot itself**, and not on ROS 2 Humble (the robot's virtual machine); the EKF noise values are still the ones tuned on the robot used during the internship.

### 8.1.5 The MicroROS V2 in Gazebo

Yahboom publishes no Gazebo model of this robot. `src/robot_bringup/sim/` holds a stand-in for Gazebo Harmonic (gz sim 8, with `ros_gz_sim` and `ros_gz_bridge`): a two-wheel robot with the firmware's wheel constants and the robot's ROS interface, and a 4 m x 3 m test room with five obstacles.

```bash
# terminal 1: Gazebo with the robot (gui:=false runs it without a window)
ros2 launch robot_bringup sim_microros_v2.launch.py track_error:=0.05

# terminal 2: build a map; drive with the keyboard (terminal 3), then save it
ros2 launch lidar_odom make_map.launch.py use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.6
ros2 service call /save_map std_srvs/srv/Trigger          # then copy the file to <workspace>/map.csv

# terminal 2 again: localise and navigate (RViz: "2D Pose Estimate", then "2D Goal Pose")
ros2 launch robot_bringup bringup.launch.py use_sim_time:=true
```

| Taken from the Yahboom documentation | Assumed (not in the documentation) |
|---|---|
| two driven wheels, diameter 67.5 mm, 0.1714 m apart | body outline (0.17 m x 0.12 m, inside 0.12 m of the wheel axis), rear castor, masses |
| `/cmd_vel` as `Twist`, limits 1.0 m/s and 6.0 rad/s | LiDAR position: on the wheel axis, or `lidar_x:=<m>` in front of it |
| `/odom_raw` from the wheels alone, 10 Hz, best-effort | LiDAR noise: 15 mm standard deviation |
| `/scan` with 360 rays, 0 degrees = front, 10 Hz, 0.12 to 8 m; `/imu` at 20 Hz | odometry error: `track_error:=0.05` makes `/odom_raw` over-read every turn by 5 % (0 = perfect odometry) |

`/ground_truth` is the true pose of the robot in the room; it exists in the simulation only and no node of the project reads it. It is what the numbers below are measured against.

<p align="center"><img src="images/fig32-gazebo-microros-v2.png" alt="Figure 32" width="95%"></p>

*Figure 32: navigation session in the simulated room (`track_error:=0.05`). Left: the map built in the mapping session (black) on the true walls (grey), the true path and the EKF estimate. Right: distance of each estimate from the true position.*

Results with the default robot file and `track_error:=0.05`:

| | |
|---|---|
| Mapping, 9.6 m tour | wheel odometry alone ends 0.54 m and 0.26 rad off; the mapping pose stays within 20 mm (6 mm on average) |
| Saved map | covers 96 % of the room's outline; its points lie 17 mm (median) from the true surfaces, with 15 mm LiDAR noise |
| Initial pose | robot started elsewhere and was moved first; the pose was given 36 mm and 50 mrad wrong; the first ICP results remove that error |
| Localisation while navigating | EKF position error 6 mm on average, 18 mm at most; heading error 33 mrad at most; wheel odometry alone: up to 0.44 m |
| Navigation | 6 of 6 goals reached, 25 to 37 mm from the true goal point (the controller stops inside 40 mm); never closer than 111 mm to a wall or obstacle |
| ICP | no scan rejected after the initial pose was given |

The same two sessions with the LiDAR of the model 45 mm in front of the wheel axis (`lidar_x:=0.045`):

| Robot file | Mapping pose error | EKF position error while navigating | Distance from the true goal when stopped |
|---|---|---|---|
| `lidar_offset_x` read with `probe_robot` (it printed 0.0450) | 5 mm on average, 16 mm at most | 4 mm on average, 14 mm at most | 27 to 31 mm |
| default file (`lidar_offset_x: 0.0`, wrong for this model) | 50 mm on average, 94 mm at most | 48 mm on average, 89 mm at most | 21 to 115 mm |

With the wrong value everything still runs and the goals still count as reached, but the robot believes it is up to twice the mounting error away from where it is. That is the reason to run `probe_robot` on the real robot before trusting positions.

What this simulation does not show: the real position of the LiDAR and the real size of the body; the real sensor noise and wheel slip; the distortion of a scan taken while the robot moves (Gazebo measures all 360 rays at the same instant, the real LiDAR needs 0.1 s for a turn); delays and lost messages of micro-ROS over Wi-Fi; ROS 2 Humble.

### 8.1.6 Wheel slip at an obstacle (run on the robot, 1 January 2027)

In the first run with `bringup_map.launch.py` on the robot, the robot touched an obstacle three times while turning on the spot. Each time the wheels turned 37 to 47 degrees further than the body (on open floor wheels and gyro agreed within 2 %). The filter took its heading from the wheels, ended up further from the map than the 12 cm within which a scan point is paired with a map point, and from then on repeated the odometry: it reported the goal reached about 1.7 m away from it.

What was changed:

| Change | File |
|---|---|
| The turn rate of the prediction comes from the gyro (`/imu`); the wheels give the distance. Without `/imu` the node says so and uses the wheels. `use_gyro`, `gyro_scale` (-1.0 if the IMU is mounted z down). | `ekf_node.py` (both filters) |
| When scans have not fitted the map for 10 scans in a row, the filter searches nearby (0.75 m, 90 degrees) for a pose where they do, with the pairing distance opened to 2, 4 and 8 times 12 cm. The pose is only taken if clearly more of the scan lies on the map there, and not if two poses fit equally well. `recover: false` turns it off. | `ekf_with_mapping.py` |
| Planner: `K_rep` 0.002, `Rho_knot` 0.35, `K_tan` 1.0, `max_rep` 1.0, the passing side is kept for 4 s. Controller: speed limited by the free distance straight ahead (`time_to_obstacle`, `stop_distance`), lower turn rate next to an obstacle. | `apf_node.py`, `apf_controller.py`, `apf.yaml` |
| `robot_radius` 0.12 -> 0.19: the body touched while the planner still counted 7 cm of free space. Still to be measured on the robot. | `microros_v2.yaml` |
| `/scan_transformed` (the scan in the map frame at the filter's pose) is published in every mode, reliably, so RViz shows it. | `map_loader.py` |
| New log columns: `omega_wheel` (EKF log), `clear_near`, `clear_ahead` (APF log). | the two `logger.py` |

Checked in Gazebo on the stand-in of 8.1.5 (true pose from `/ground_truth`):

| Test | Before | After |
|---|---|---|
| Robot held against a wall while the wheels turn on, three times, about 60 degrees of odometry heading each | heading 110 degrees and position 1 m off at the end, never recovers | heading at most 1.4 degrees off, 4 mm at the end |
| Same, gyro off and only the map search | - | heading follows the wheels during the slip, map found again within 1 to 2 s each time |
| Initial pose clicked 25 cm and 26 degrees off, robot standing | stays about 20 cm and 24 degrees off until the robot drives | map found after about 1 s, then 3 cm and 2 degrees |
| Four goals with an obstacle on the straight line | all reached, obstacles passed at 14 cm, closest 113 mm | all reached, obstacles passed at 22 cm, closest 116 mm (a box beside the wall), 90 s instead of 75 s |
| Six-goal tour of 8.1.5 | all reached in 61 s, closest 116 mm | all reached in 75 s, closest 150 mm; 8 s of hesitating in the gap between the partition and the cylinder |

Not covered: the simulated wheels slip either fully or not at all, the real body size is not known, and wheels that spin while the robot pushes straight against something (no rotation) are not seen by the gyro - the position is then up to 9 cm off and the scans remove it over about 10 s.

## Conclusion

During the internship I highly focused on understanding the Kalman Filter and learning ROS2. Everything implemented throughout the internship was self-learned during the internship period and then implemented. Though EKF was not properly tuned by the end of internship, ROS bag has been created to keep improving the project.
