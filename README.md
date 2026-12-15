# ZeroTilt — An Experimental Approach to Feedback Control

## Project overview 

ZeroTilt is a single-axis self-leveling platform built using an Arduino Nano, MPU6050 IMU and a servo motor. The objective is to maintain the horizontal orientation of the platform despite changes in the inclination of its supporting structure.

This is achieved through a closed-loop feedback control system in which the MPU6050 continuously measures the platform's tilt, and the servo motor adjusts its orientation to minimize the deviation from horizontal.

The project explores experimental system modeling, sensor calibration, and the implementation and comparative evaluation of Proportional (P), Integral (I), Proportional-Integral (PI), and Proportional-Integral-Derivative (PID) controllers.

Based on the experimental observations, a PI controller was selected as the final solution, providing a practical balance between stability, responsiveness and implementation complexity.

![Demo](demo/ZeroTilt.gif)

## Hardware components

1. Arduino UNO
2. MPU6050 (Gy-521 3 Axis Analog Gyro Sensors+ 3 Axis Accelerometer Module)
3. Servo Motor
4. Mechanical assembly

## System architecture 

### Circuit diagram
![Circuit Diagram](images/circuit_diagram.svg)

### Hardware Assembly

Closed Loop Control Architecture
![Closed Loop Control Architecture](images/feedback-architecture.png)


Front View
![Front View of the Assembly](images/hw_frontview.jpg)

Top View
![Top View of the Assembly](images/hw_topview.jpg)



## Sensor Calibration and Drift Analysis

The MPU6050 IMU was used to estimate the angular orientation of the platform along the X-axis. Initial sensor calibration was performed using the `MPU6050_light` library to compensate for accelerometer and gyroscope offsets.

During preliminary testing, significant drift was observed in the orientation readings even when the sensor remained stationary. Since the accuracy of the feedback controller depends on reliable sensor measurements, resolving this issue was essential before implementing the control algorithm.

The investigation involved examining sensor calibration, sampling frequency, software filtering and potential interference from the servo motor.

The initial implementation contained a blocking delay of three seconds, resulting in infrequent sensor updates. This was replaced with a non-blocking timing mechanism using `millis()`, allowing `mpu.update()` to execute continuously while maintaining a separate control interval of 200 milliseconds.

The additional exponential moving average filter was also removed, and the sensor was tested independently by temporarily disconnecting the servo motor.

Following these changes, the orientation readings became relatively stable under stationary conditions and responded appropriately to changes in platform inclination.

This established a reliable foundation for the subsequent implementation and experimental evaluation of P, I, PI and PID controllers.


## System modeling — Experimentally deriving the relationship between servo angle and platform tilt.

The servo motor was rotated to vaious angle programmatically and the MPU X angle was measured. 

| Servo position| Measured X-angle |
| :--- | :---: |
| 60°	 | +26.80° |
| 75°	 | +13.67°	|
| 90°	 | +0.28° |
| 105°	 | −11.62° |
| 120°	 | −24.63°|

Please note that the neutral angle is 90&deg; Increasing servo angle decreases MPU6050 X-angle.

Slope = $\frac {−24.63 - 26.80} {120 - 60} \approx$ -0.857

$ \theta = \theta_{base} - 0.857(S-S_{0}) $

## Controller implementation — P, I, PI and PID.

My first experiment was to rotate the motor in proportion to the tilt of the MPU6050

$$ e = 0 - \theta_{measured} $$
$$ S_{new} = S_{current} - K e$$

$$ S_{new} = S_{current} + K \theta_{measured}$$

My initial thought was to experiment 1.167 ( 1/0.857) as the $K_{p}$ value, since the slope is -0.857.  But with that value the the system did not reach steady state and was oscillating heavily. 1.167 will work only in an ideal condition where the calculated gain corrects the entire error in a single iteration. I tried with various values and 0.2 gave the least oscillations.

The current equation $S_{n} = S_{n-1} + K \theta_{n}$ . Expanding the incremental correction equation over multiple iterations gives: $$S_{n} = S_{0} + K \sum_{i=1}^n\theta_{i}$$

Although the correction at each iteration is proportional to the measured tilt, the servo position accumulates these corrections over time. This makes the implementation equivalent to a discrete integral controller.

Introducing the control interval $\Delta t$:

$$K_{i} = \frac K {\Delta t}$$

For an incremental gain of 0.2 and a control interval of 200 milliseconds: 
$$
K_i=\frac{0.2}{0.2}=1.0
$$

The resulting time-dependent controller equation is:

$$ S_{new} = S_{current} + K_{i}  \theta {\Delta t}$$

As the platform is continously moving the predicted tilt will be $\theta_{current} + \omega \Delta t $
Therefore $\Delta S = K_{i} (\theta + \omega T) \Delta t$
| Component| Purpose |
| :--- | :---: |
| $K_{i} \theta \Delta t$	     | Correct the existing tilt |
|  $K_{i}  \omega T \Delta t$	 | Adjust the correction based on angular velocity	|

Although angular velocity was introduced into the incremental correction equation, integrating that velocity produces a proportional angle term.
The controller is therefore closely related to PI (Proportional Integral)Controller.

The next step was to introduce the derivative component
```
    integral += tilt * dt;

    float P = Kp * tilt;
    float I = Ki * integral;
    float D = Kd * omega;

    servoPosition = neutralPosition + P + I + D;
```

## Experimental results — Graphs, CSV data and performance comparison.
The following experiments were conducted with various controller configuration.

| Controller| $K_{p}$ | $K_{i}$ | $K_{d}$ |
| :--- | :---: |:--- | :---: |
| P	   | Non zero |zero |zero 
| I	 | zero | Non zero |zero |
| PI	 | Non zero | Non zero |zero |
| PID	 | Non zero | Non zero |Non zero |

### Stability Analysis of the Proportional Controller

Using the experimentally derived relationship between servo position and platform tilt:
$$
\theta_{n+1}=\theta_{base}-0.857(S_n-S_0)
$$

Substituting the proportional controller equation:

$$
S_n=S_0+K_p\theta_n
$$

gives:

$$
\theta_{n+1}=\theta_{base}-0.857K_p\theta_n
$$

At equilibrium:

$$
\theta_{ss}=\frac{\theta_{base}}{1+0.857K_p}
$$

Defining the deviation from equilibrium as:

$$
e_n=\theta_n-\theta_{ss}
$$

Subtracting the equilibrium equation from the discrete-time equation gives:

$$
e_{n+1}=-0.857K_pe_n
$$

For the deviation to converge to zero, the magnitude of the multiplier must be less than one.

$$
|-0.857K_p|<1
$$

For positive proportional gains:

$$
K_p<\frac{1}{0.857}\approx1.167
$$

The negative multiplier explains the alternating deviations around equilibrium, while its magnitude determines whether the oscillations decay or grow.

Experimentally, the platform stabilized at approximately −11° with a proportional gain of 1.167, whereas increasing the gain to 1.5 resulted in sustained oscillations.

These observations are consistent with the theoretical model. However, the derived stability boundary is an approximation that assumes instantaneous servo response and excludes actuator saturation, mechanical dynamics and sensor noise.

With $K_{p}$ was set to 0.2 , the platform did not return to horizontal.
S = 90 + 0.2 * 20 = 94&deg;
Since the slope is -0.857, if $\theta$ is the remaining tilt then

$\theta = 20 - 0.857 K_{p} \theta $

$\theta = \frac {20} {1+0.857K_{p}}$

For $K_{p}$ = 0.2,   $\theta$ = 17.07

The platform moved only 2.93&deg; which was barely noticeable.


In the I controller the $K_{i}$ was set to 1.0, the platform reached steady state in ~16 seconds, but it has oscillated little bit around the steady state.

In the PI Controller the values were $K_{p}$ = 0.2 , $K_{i}$ = 1.0 and $K_{d}$ = 0. It reached steady state in ~5 seconds and it was smoother.

For the PID controller, the values were $K_{p}$ = 0.2 , $K_{i}$ = 1.0.
With $K_{d}$ set to 1 / 0.5 it was hugely oscillating. With a value of 0.01 it was not steady when the platform stationary. When the value was set to 0.1 it took approxinmately 3.62 seconds from peak disturbance to a sustained tolerance band.

![Comparsion of various controllers](images/controller_comparison.png)


## Final design decision — Why PI was sufficient.

The experimental evaluation demonstrated that increasing controller complexity does not necessarily improve the performance of a physical control system.

The proportional controller exhibited steady-state error, while the integral controller eliminated this error but required a longer settling time.

The PI controller provided a smoother response, negligible steady-state error and an acceptable settling time for the platform.

Introducing the derivative component resulted in increased sensitivity to angular velocity fluctuations. Higher derivative gains produced significant oscillations, while lower gains introduced mild oscillations even under stationary conditions.

Based on these experimental observations, the PI controller was selected as the final implementation for ZeroTilt. It met the practical requirements of the platform without introducing the additional tuning complexity associated with derivative control.

## Limitations and future improvements
- Single-axis stabilization.
- Approximate linear system model.
- Manual disturbance application.
- Servo resolution and mechanical backlash.
- USB-powered servo and potential power fluctuations.
- Derivative filtering and anti-windup as potential improvements.
- Extension to two-axis stabilization.

## Key Learnings
- Reliable sensor measurements are fundamental to feedback control.
- Experimental calibration can provide a useful mathematical model of a physical system.
- An incremental correction algorithm can exhibit integral control behavior.
- Increasing controller gain does not necessarily improve stability.
- Theoretical models provide valuable insights but may not capture all physical system dynamics.
- The simplest controller that meets the system requirements is often the most appropriate engineering solution.