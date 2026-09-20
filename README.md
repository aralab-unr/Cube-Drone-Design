# Cube-Drone: A Multi-sensor Hybrid Drone for Multi-Terrain Mobility, 3D Mapping, and Steel Structure Inspection
# Overall design & Modelling
We consider the Cube-Drone model as follows:
<p align="center">
  <img src="figures/cubemodel.png" alt="cubemodel" width="750">
</p>

The full dynamic model of the Cube-Drone is as follows:

```math
\begin{aligned}
m\ddot{x}
&=
(-s_{\psi}c_{\phi}+c_{\psi}s_{\theta}s_{\phi})F_y
+(s_{\psi}s_{\phi}+c_{\psi}s_{\theta}c_{\phi})U_1
-K_{dx}\dot{x}, \\[4pt]
m\ddot{y}
&=
(c_{\psi}c_{\phi}+s_{\psi}s_{\theta}s_{\phi})F_y
+(s_{\psi}s_{\theta}c_{\phi}-c_{\psi}s_{\phi})U_1
-K_{dy}\dot{y}, \\[4pt]
m\ddot{z}
&=
c_{\theta}s_{\phi}F_y
+c_{\theta}c_{\phi}U_1
-K_{dz}\dot{z}
-mg, \\[4pt]
I_{xx}\ddot{\phi}
&=
\dot{\theta}\dot{\psi}(I_{yy}-I_{zz})+U_2, \\[4pt]
I_{yy}\ddot{\theta}
&=
\dot{\psi}\dot{\phi}(I_{zz}-I_{xx})+U_3, \\[4pt]
I_{zz}\ddot{\psi}
&=
\dot{\phi}\dot{\theta}(I_{xx}-I_{yy})+U_4.
\end{aligned}
```
where the control inputs are $F_y, U_1, U_2, U_3, U_4$, $m$ is the mass of the Cube-Drone; $K_{dx}, K_{dy}, K_{dz}$ are the drag coefficients; $x, y, z$ denote the position of the robot; $\phi, \theta, \psi$ denote the roll, pitch, and yaw angles of the Cube-Drone, respectively; $I_{xx}, I_{yy}, I_{zz}$ are the rotational inertias; and $c$ and $s$ are the shorthand notations for cosine and sine, respectively.

The control allocation is defined as

```math
\begin{bmatrix}
F_y \\
U_1 \\
U_2 \\
U_3 \\
U_4
\end{bmatrix}
=
\begin{bmatrix}
0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & k_t & k_t \\
k_t & k_t & k_t & k_t & k_t & k_t & k_t & k_t & 0 & 0 \\
-l_y k_t & l_y k_t & -l_y k_t & l_y k_t & -l_y k_t & l_y k_t & -l_y k_t & l_y k_t & 0 & 0 \\
-l_x k_t & -l_x k_t & l_x k_t & l_x k_t & -l_x k_t & -l_x k_t & l_x k_t & l_x k_t & l_x k_d & -l_x k_d \\
k_d & -k_d & -k_d & k_d & k_d & -k_d & -k_d & k_d & -l_x k_t & l_x k_t
\end{bmatrix}
\begin{bmatrix}
w_1^2 \\
w_2^2 \\
w_3^2 \\
w_4^2 \\
w_5^2 \\
w_6^2 \\
w_7^2 \\
w_8^2 \\
w_9^2 \\
w_{10}^2
\end{bmatrix}
```

However, this model is over-actuated, and the Cube-Drone supports multiple operating modes. To evaluate the effectiveness of the proposed flight controller, we simplified the control allocation by determining the rotational speeds of the two side propellers from the lateral force $F_y$ commanded by the receiver. In addition, the rotational speeds of the main propellers were constrained as $w_1 = w_5, w_2 = w_6, w_3 = w_7, w_4 = w_8$. Under these constraints, the motor speeds of the Cube-Drone were selected as follows: 
```math
\begin{aligned}
\omega_{1} &= \omega_{5}
= -\sqrt{
\frac{
U_1 k_d l_x l_y
- U_2 k_d l_x
- U_3 k_d l_y
- U_4 k_t l_x l_y
}{
8 k_d k_t l_x l_y
}
}, \\[6pt]
\omega_{2} &= \omega_{6}
= \sqrt{
\frac{
U_1 k_d l_x l_y
+ U_2 k_d l_x
- U_3 k_d l_y
+ U_4 k_t l_x l_y
}{
8 k_d k_t l_x l_y
}
}, \\[6pt]
\omega_{3} &= \omega_{7}
= \sqrt{
\frac{
U_1 k_d l_x l_y
- U_2 k_d l_x
+ U_3 k_d l_y
+ U_4 k_t l_x l_y
}{
8 k_d k_t l_x l_y
}
}, \\[6pt]
\omega_{4} &= \omega_{8}
= -\sqrt{
\frac{
U_1 k_d l_x l_y
+ U_2 k_d l_x
+ U_3 k_d l_y
- U_4 k_t l_x l_y
}{
8 k_d k_t l_x l_y
}
}, \\[6pt]
\omega_{9} &= \omega_{10}
= \sqrt{\frac{F_y}{2k_t}}.
\end{aligned}
```

For the flight controller, we consider the NMPC as in that form: 
```math
\begin{aligned}
\min_{\mathbf{x}(\cdot),\,\mathbf{u}(\cdot)}
\quad
J\bigl(\mathbf{x}(\cdot),\mathbf{u}(\cdot)\bigr)
&=
\left\|
\mathbf{x}(t+T)-\mathbf{x}^{\mathrm{r}}(t+T)
\right\|_R^2
\\
&\quad+
\int_t^{t+T}
\left(
\left\|
\mathbf{x}(\tau)-\mathbf{x}^{\mathrm{r}}(\tau)
\right\|_P^2
+
\left\|
\mathbf{u}(\tau)-\mathbf{u}^{\mathrm{r}}(\tau)
\right\|_Q^2
\right)
\,d\tau,
\\[8pt]
\text{s.t.}\qquad
\mathbf{x}(t)
&=
\mathbf{x}_t,
\\[4pt]
\dot{\mathbf{x}}(\tau)
&=
\mathbf{f}
\bigl(
\mathbf{x}(\tau),
\mathbf{u}(\tau)
\bigr),
\qquad
\forall\,\tau\in[t,t+T],
\\[4pt]
\underline{\mathbf{u}}
&\leq
\mathbf{u}(\tau)
\leq
\overline{\mathbf{u}},
\qquad
\forall\,\tau\in[t,t+T],
\\[4pt]
\underline{\mathbf{x}}
&\leq
\mathbf{x}(\tau)
\leq
\overline{\mathbf{x}},
\qquad
\forall\,\tau\in[t,t+T].
\end{aligned}
```

Here, $\mathbf{x}$ and $\mathbf{u}$ denote the system state and control input, respectively, as defined in the dynamic model above. The state vector contains the translational and angular states of the Cube-Drone, while the desired attitude angles are generated from the first-order position errors. The variable $t$ denotes the current time of the NMPC, $\mathbf{x}_t$ represents the initial state corresponding to the current state of the robot, and $T$ denotes the prediction horizon.

The lower and upper bounds on the control inputs and system states are denoted by $\underline{\mathbf{u}}$, $\overline{\mathbf{u}}$, $\underline{\mathbf{x}}$, and $\overline{\mathbf{x}}$, respectively. The objective function is weighted by the positive-definite matrices $P$, $Q$, and $R$. Furthermore, $\mathbf{x}^{\mathrm{r}}$ and $\mathbf{u}^{\mathrm{r}}$ denote the reference state and reference control input, respectively, while the term $\|\mathbf{x}(t+T)-\mathbf{x}^{\mathrm{r}}(t+T)\|_R^2$ represents the terminal cost of the NMPC.

To reduce the NMPC solution time and improve solver convergence, the control sequence $\mathbf{u}^{\mathrm{r}}$ is warm-started using an initial guess generated by the Aggregated Hierarchical Sliding Mode Controller (AHSMC), as follows:

```math
\begin{aligned}
u_{1r}
&= u_{eqx} + u_{eqy} + u_{eqz} + u_{sw},
\\[6pt]
u_{eqx}
&=
\frac{
c_1(\dot{x}_r-\dot{x})+\ddot{x}_r-f_x
}{
b_x
},
\\[6pt]
u_{eqy}
&=
\frac{
c_2(\dot{y}_r-\dot{y})+\ddot{y}_r-f_y
}{
b_y
},
\\[6pt]
u_{eqz}
&=
\frac{
c_3(\dot{z}_r-\dot{z})+\ddot{z}_r-f_z
}{
b_z
},
\\[8pt]
u_{sw}
&=
-\frac{
\lambda_1\lambda_2 b_x(u_{eqy}+u_{eqz})
+\lambda_2 b_y(u_{eqx}+u_{eqz})
}{
\lambda_2\lambda_1 b_x+\lambda_2 b_y+b_z
}
\\
&\quad
-\frac{
b_z(u_{eqx}+u_{eqy})
-K_a S_3
-\eta\,\mathrm{sat}(S_3)
}{
\lambda_2\lambda_1 b_x+\lambda_2 b_y+b_z
},
\\[10pt]
u_{2r}
&=
\frac{1}{b_\phi}
\Big[
-K_y c_\phi \phi
-(c_\phi+K_y)\dot{\phi}
+K_y c_\phi \phi_r
+(c_\phi+K_y)\dot{\phi}_r
-f_\phi
-K_\phi\,\mathrm{sat}(s_\phi)
+\ddot{\phi}_r
\Big],
\\[8pt]
u_{3r}
&=
\frac{1}{b_\theta}
\Big[
-K_x c_\theta \theta
-(c_\theta+K_x)\dot{\theta}
+K_x c_\theta \theta_r
+(c_\theta+K_x)\dot{\theta}_r
-f_\theta
-K_\theta\,\mathrm{sat}(s_\theta)
+\ddot{\theta}_r
\Big],
\\[8pt]
u_{4r}
&=
\frac{1}{b_\psi}
\Big[
-K_z c_\psi \psi
-(c_\psi+K_z)\dot{\psi}
+K_z c_\psi \psi_r
+(c_\psi+K_z)\dot{\psi}_r
-f_\psi
-K_\psi\,\mathrm{sat}(s_\psi)
+\ddot{\psi}_r
\Big].
\end{aligned}
```

The choice of the control law is based on the definition of the sliding surface adopted from [23]([https://example.com](https://arxiv.org/abs/2504.02851)). This control law ensures system stability according to the Lyapunov stability condition. The AHSMC then provides the warm-start initial guess for the NMPC. Using this initial guess, the NMPC solves the optimal control problem (OCP) at each time step based on the current system state and generates the corresponding optimal control input.
For the flight controller we consider the NMPC in that form
# Simulation

## Software Requirements & Setup

The simulation is configured with the following setup:
- Ubuntu 22.04
- ROS2 Humble
- Gazebo 11
- Xarco-ROS-Humble (sudo apt install ros-humble-xacro)
- Gazebo_ros_pkgs (sudo apt install ros-humble-gazebo-ros-pkgs)
- ACADO Toolkit (https://acado.github.io/)


Follow these commands in order to install the simulation of for the Cube-Drone:

```shell
# Step 1: Create and build a colcon workspace:
$ mkdir -p ~/ros2_ws/src
$ cd ~/ros2_ws/
$ colcon build
$ echo "source ~/ros2_ws/devel/setup.bash" >> ~/.bashrc

# Step 2: Clone this repo into your workspace
$ cd ~/ros2_ws/src
Download the folder smcmpcquad or the smcnmpccube in the main branch

# Step 3: Build the colcon workspace for this package
$ cd ~/ros2_ws
$ colcon build
```
* Note that the package contains the code generation and includes the qpOASES library. If the user wants to use SM-NMPC for a different problem, they need to regenerate the code and replace it to the include folder.
* Note that this project uses a custom plugin. Users need to replace the plugin path in the file /urdf/cube.urdf.xacro at line 1009. Replace: plugin name="cubeplugin" filename="/home/yourcomputername/dev_ws/install/smcnmpccube/lib/smcnmpccube/libcubeplugin.so" with the correct path by changing the username to the name of your computer. Then rebuild the project again to run the simulation.

## Simulation results


To run the simulation for Cube-Drone, follow these commands:

```shell
# Step 1: Run the Gazebo model:
$ ros2 launch smcnmpccube model.launch.py

# Step 2: Run the controller
$ ros2 run smcnmpccube smcnmpccube
```
## Motor failure results

To run the motor failure scenario, the user needs to modify the plugin in the /src/cubeplugin.cc. Change the added throttle to 50% as described in the manuscript. For the Cube, comment out line 177 and uncomment line 179.

Then rebuild the project and run the simulation as in the normal cases described above.

# Experiments
## Hardware Setups
We used the following sensors to control the Cube-Drone:
- Teensy 4.1 
- MPU 6050
- Micoair MTF-02P optical flow and LiDAR sensor (MTF-02P), TF Mini 1.8.1 for inspection
- FrSky X8R radio receiver

We used the following hardware to collect the data for 3D mapping and steel inspection:
- NVIDIA Jetson Orin
- Velodyne VLP-16 Puck LiDAR Sensor
- ZED Mini Stereo Camera for image capture
- DC HOUSE Mini Electric Linear Actuator Stroke
- Ultrasonic Thickness Gauge
  
## Embedded library
To embed the controller onto the Teensy 4.1, the user must download the ArduinoSMNMPC folder. This folder contains the library for NMPC (Nonlinear Model Predictive Control) and the implemented code for the flying robot. The user must copy the code generation library into the libraries folder of the Arduino IDE and then upload the sketch smnmpccubeekf.ino to the Teensy 4.1. As discussed earlier, if the user wants to run their own NMPC controller for another system, they must generate the code according to the specific problem and then replace all the generated files in the library to update the embedded code. (Note that qpOASES is already included in the library.)

* Note: The embedded code may have some missing includes in the acado_qpoases_interface.cpp file. To fix this, change #include "INCLUDE/EXTRAS/SolutionAnalysis.hpp" to #include "SolutionAnalysis.hpp" and change #include "INCLUDE/QProblemB.hpp" to #include "QProblemB.hpp".
  
## Results
### Stability test
To evaluate the stability of the Cube-Drone, we conducted tests on motor failure scenarios as well as its ability to fly through a narrow culvert. The hardware setup for the motor failure case is shown below:
<p align="center">
  <img src="figures/failurehardware.png" alt="failure" width="750">
</p>
<p align="center">
  <img src="figures/performancecube.png" alt="performacne" width="750">
</p>
<p align="center">
  <img src="figures/pwmcube.png" alt="pwmnormanl" width="400">
  <img src="figures/pwmcubefailure.png" alt="pwmfailure" width="400">
</p>
The Cube-Drone flew through a narrow culvert:
<p align="center">
  <img src="figures/flyculvert3d.png" alt="flyculvert" width="900">
</p>
<p align="center">
  <img src="figures/imuculvertangular.png" alt="imuculvert" width="400">
  <img src="figures/imuculvertacc.png" alt="accculvert" width="400">
</p>

For the simulation results, we focus on the performance of our robot compared to other state-of-the-art controllers, the set point is set as [5, 5, 5], the Cube-Drone can track the desired trajectory even under motor failure, with only a small static error, demonstrating the stable capability of the robot:

### Control performance benchmark

| Methods | Settling time | ITAE | IAE | ISE | ITSE |
|---|---:|---:|---:|---:|---:|
| [Cascaded PID (Lopez-Sanchez and Moreno-Valenzuela, 2023)](https://www.sciencedirect.com/science/article/pii/S1367578823000640) | 4.9 | 883 | 52 | 53 | 929 |
| [SO-SMC (Zheng et al., 2014)](https://www.sciencedirect.com/science/article/pii/S0019057814000512) | **3.8** | 163 | 18 | 52 | 77 |
| [MPCC (Romero et al., 2022)](https://ieeexplore.ieee.org/abstract/document/9802523) | 9.8 | 259 | 28 | 72 | 179 |
| **SM-NMPC (ours)** | **3.8** | **44** | **15** | **51** | **62** |


### Multifunctional working mode test

We further evaluated the Cube-Drone’s capabilities in climbing walls, approaching ceilings, and swimming with added buoyancy.

<p align="center">
  <img src="figures/swimming.png" alt="swimming" width="450">
  <img src="figures/imuswimming.png" alt="imuswimming" width="350">
</p>
<p align="center">
  <img src="figures/ceilling.png" alt="ceilling" width="450">
  <img src="figures/imucelling.png" alt="imucelling" width="350">
</p>
<p align="center">
  <img src="figures/ground.png" alt="ground" width="450">
  <img src="figures/imuground.png" alt="imuground" width="350">
</p>
We also evaluated the Cube-Drone’s ability to transform from ground-running mode to flying mode in order to pass a stair, demonstrating the system’s adaptability to different terrain environments
<p align="center">
  <img src="figures/stair1.png" alt="stair1" width="800">
</p>
<p align="center">
  <img src="figures/orientationstair.png" alt="orientationstair" width="350">
  <img src="figures/positionstair.png" alt="positionstair" width="350">
</p>


### Data collection and mapping
In the SLAM algorithm, the IMM-GICP pipeline and notations are provided as:
<p align="center">
  <img src="figures/IMM-pipe-line.png" alt="failure" width="900">
</p>

<p align="center">
  <img src="figures/Notations.png" alt="failure" width="900">
</p>
To use the SLAM algorithm, follow the command:
```shell
$ ros2 launch lio_imm liom.launch.py \pointcloud_topic:=<\cloud topic> \imu_topic:=<\imu topic> \img_topic:=<\img topic>
```
<p align="center">
  <img src="figures/SLAM_results.png" alt="failure" width="900">
</p>

<p align="center">
  <img src="figures/slamcompare.png" alt="slamcompare" width="900">
</p>

### Inpsection
To validate this capability, we conducted experiments in three different locations:  
-Indoor inspection  
-Outdoor inspection  
-Closed-loop inspection on the campus bridge  
Since the UT sensor requires stable contact to acquire data, the Cube-Drone operates according to Algorithm 1.
<p align="center">
  <img src="figures/Algo1.png" alt="Algo1" width="500">
</p>

The data from the indoor inspection is as follows:
<p align="center">
  <img src="figures/indoorinspectioncube.png" alt="indoorinspectioncube" width="800">
</p>
<p align="center">
  <img src="figures/dataindoorinspection.png" alt="dataindoorinspectioncube" width="400">
</p>
The figure of outdoor inspection:
<p align="center">
  <img src="figures/outdoorinspectioncube.png" alt="outdoorinspectioncube" width="800">
</p>
The figure of bridge inspection:
<p align="center">
  <img src="figures/bridgeinspectioncube.png" alt="bridgeinspectioncube" width="800">
</p>

# Contact
- [Van Chung Nguyen](mailto:vanchungn@.unr.edu)
- [Hung La](mailto:hla@unr.edu)
