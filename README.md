# ZeroTilt — An Experimental Approach to Feedback Control

## Project overview 

ZeroTilt is a single-axis self-leveling platform built using an Arduino Nano, MPU6050 IMU and a servo motor. The objective is to maintain the horizontal orientation of the platform despite changes in the inclination of its supporting structure.

This is achieved through a closed-loop feedback control system in which the MPU6050 continuously measures the platform's tilt, and the servo motor adjusts its orientation to minimize the deviation from horizontal.

The project explores experimental system modeling, sensor calibration, and the implementation and comparative evaluation of Proportional (P), Integral (I), Proportional-Integral (PI), and Proportional-Integral-Derivative (PID) controllers.

Based on the experimental observations, a PI controller was selected as the final solution, providing a practical balance between stability, responsiveness and implementation complexity.

![Demo](demo/ZeroTilt.gif)

## Hardware components

1. Arduino Nano
2. MPU6050 (GY-521 six-axis IMU module with a three-axis gyroscope and a three-axis accelerometer)
3. Servo Motor
4. Mechanical assembly

## System architecture 

### Circuit diagram
![Circuit Diagram](images/circuit_diagram.png)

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

The servo motor was programmatically rotated to various angles and the MPU X angle was measured. 

| Servo position| Measured X-angle |
| :--- | :---: |
| 60°	 | +26.80° |
| 75°	 | +13.67°	|
| 90°	 | +0.28° |
| 105°	 | −11.62° |
| 120°	 | −24.63°|

Please note that the neutral angle is 90&deg; Increasing servo angle decreases MPU6050 X-angle.

Slope = $\frac {−24.63 - 26.80} {120 - 60} \approx$ -0.857

$\theta = \theta_{base} - 0.857(S-S_{0})$

This approximate linear model neglects the small calibration offset at the neutral servo position and assumes that the servo reaches its commanded position before the next measurement.

## Controller implementation — P, I, PI and PID.

My first experiment was to rotate the motor in proportion to the tilt of the MPU6050

$$ e = 0 - \theta_{measured} $$
$$ S_{new} = S_{current} - K e$$

$$ S_{new} = S_{current} + K \theta_{measured}$$

My initial approach was to experiment with an incremental correction gain of 1.167 (1/0.857), derived from the experimentally measured slope of −0.857.

The intuition was that this gain would correct the entire measured tilt in a single iteration under ideal conditions. However, the physical system exhibited significant oscillations and failed to stabilize.

After experimenting with different gain values, an incremental gain of 0.2, combined with a control interval of 200 milliseconds, produced a more stable response.

The current equation $S_{n} = S_{n-1} + K \theta_{n}$ . Expanding the incremental correction equation over multiple iterations gives: $$S_{n} = S_{0} + K \sum_{i=1}^n\theta_{i}$$

Although the correction at each iteration is proportional to the measured tilt, the servo position accumulates these corrections over time. This makes the implementation equivalent to a discrete integral controller.

Introducing the control interval $\Delta t$:

$$K_{i} = \frac K {\Delta t}$$

For an incremental gain of 0.2 and a control interval of 200 milliseconds

$$K_{i} = \frac{0.2}{0.2} = 1.0$$


The resulting time-dependent controller equation is:

$$ S_{new} = S_{current} + K_{i}  \theta_{new} {\Delta t}$$

As the platform is continuously moving the predicted tilt will be $\theta_{current} + \omega T $
Therefore $\Delta S = K_{i} (\theta + \omega T) \Delta t$ where T is the prediction horizon.

| Component| Purpose |
| :--- | :---: |
| $K_{i} \theta \Delta t$	     | Correct the existing tilt |
|  $K_{i}  \omega T \Delta t$	 | Adjust the correction based on angular velocity	|

Expanding the above equation:
$$\Delta S = K_{i} \theta \Delta t + K_{i} \omega T \Delta t$$

$S(t)=S(0)+K_{i}\int_0^t\theta(\tau)d\tau + K_{i}T[\theta(t)-\theta(0)]$

Since angular velocity is the derivative of angular position:
$$\int_{0}^t\omega(\tau)d\tau =\theta(t)-\theta(0)$$

The resulting controller has a proportional and an integral component, with an effective proportional gain of:
$$\boxed{K_p=K_iT}$$

In this experiment:
$$K_p=1.0\times0.2=0.2$$

Although angular velocity was introduced into the incremental correction equation, integrating that velocity produces a proportional angle term.
The controller is therefore closely related to PI (Proportional-Integral) controller.

The next step was to introduce the derivative component
```
    integral += tilt * dt;

    float P = Kp * tilt;
    float I = Ki * integral;
    float D = Kd * omega;

    servoPosition = neutralPosition + P + I + D;
```

## Experimental results — Graphs, CSV data and performance comparison.
The following experiments were conducted with various controller configurations.

| Controller| $K_{p}$ | $K_{i}$ | $K_{d}$ |
| :--- | :---: |:--- | :---: |
| P	   | Non zero |zero |zero 
| I	 | zero | Non zero |zero |
| PI	 | Non zero | Non zero |zero |
| PID	 | Non zero | Non zero |Non zero |

### Stability Analysis of the Proportional Controller

Using the experimentally derived relationship between servo position and platform tilt:
$$\theta_{n+1}=\theta_{base}-0.857(S_n-S_0)$$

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

Experimentally, the platform stabilized at approximately −11° with a proportional gain of 1.167,when tilted -20&deg; whereas increasing the gain to 1.5 resulted in sustained oscillations.

These observations are consistent with the theoretical model. However, the derived stability boundary is an approximation that assumes instantaneous servo response and excludes actuator saturation, mechanical dynamics and sensor noise.

When $K_{p}$ was set to 0.2, and tilt was 20&deg; the platform did not return to horizontal.
S = 90 + 0.2 * 20 = 94&deg;
Since the slope is -0.857, if $\theta$ is the remaining tilt then

$\theta = 20 - 0.857 K_{p} \theta $

$\theta = \frac {20} {1+0.857K_{p}}$

For $K_{p}$ = 0.2,   $\theta$ = 17.07

The theoretical steady-state correction was only 2.93°, leaving a residual tilt of approximately 17.07°. This explains why the platform exhibited very little correction at this proportional gain.


In the I controller the $K_{i}$ was set to 1.0, the platform reached steady state in ~16 seconds, but it exhibited mild oscillations around the equilibrium.

In the PI Controller the values were $K_{p}$ = 0.2 , $K_{i}$ = 1.0 and $K_{d}$ = 0. It reached steady state in ~5 seconds and it was smoother.

For the PID controller, the values were $K_{p}$ = 0.2 , $K_{i}$ = 1.0.
With $K_{d}$ set to 1 or 0.5 it exhibited significant oscillations. With a value of 0.01 it was not steady when the platform was stationary. When the value was set to 0.1 it took approximately 3.62 seconds from peak disturbance to a sustained tolerance band.

![Comparison of various controllers](images/controller_comparison1.png)

|Controller|	Kp|	Ki	|Kd|	Observed behavior|
| :--- | :---: |:--- | :---: |:---: |
P|	0.2|	0|	0|	Significant steady-state error|
P|	1.167|	0|	0|	Residual tilt of −11°|
P|	1.5|	0|	0|	Large oscillations|
I|	0|	1|	0|	Settling in ~16 s|
PI|	0.2|	1|	0|	Smooth response, settling in ~5 s|
PID|	0.2|	1|	0.01|	Steady-state oscillations|
PID|	0.2|	1|	0.1|	Mild oscillations|
PID|	0.2	|1|	0.5|	Large oscillations|
PID|	0.2|	1|	1.0|	Large oscillations|

Since disturbances were applied manually, the initial tilt magnitudes and disturbance profiles varied between experiments. The results therefore represent an exploratory comparison rather than a strictly controlled performance benchmark.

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
