# RC EKF correction record

Baseline bdfa19e. Odometry remains the preferred, tested default. This review concerns software contracts and algebra only.

## 1. Equations and contracts

Northeastern EECE5550, 07_Bayes_Filter_Implementations.pdf pp. 19–23 (linear and scalar examples), 29–32 (nonlinear prediction and update), and kalman_filter_algorithm.md use Σ=P, G=F, process R and measurement Q. Here Q is process and R measurement following EECE5554 IMU_Part_Four.pdf pp. 8–10 and kalman_filter.py (solve and Joseph form). Page 16 calls for noise identification.

1. x = [east, north, ψ, roll, pitch, vx, vy, r, bax, bay, bgz]. Positions in m, angles rad, body velocities m/s, rate rad/s, biases m/s² and rad/s. With T elapsed seconds and C the body-to-ENU yaw rotation, g advances p by C v T, ψ by rT modulo 2π and vx by (ax−bax)T. Other components hold. P⁻ = F P Fᵀ + Q (11×11), F = ∂g/∂x. Use wrap(gψ⁺−gψ⁻)/(2ε) for central differences.
2. Independent angular acceleration held over one interval contributes σ² d dᵀ on [ψ,r], d=[T²/2,T]ᵀ. Thus angle variance scales as T⁴, cross covariance as T³ and rate variance as T². This models within-step disturbance only, preserving the Euler mean. Both EKF modes change. Continuous white acceleration with spectral density q would give q[[T³/3,T²/2],[T²/2,T]], requiring different units and identification.
3. For m measurements, H (m×11) = ∂h/∂x, h_velocity=C v, Hψ=C[-vy,vx]ᵀ. Solve K(HP⁻Hᵀ+R)=P⁻Hᵀ. Add K(z−h) to x⁻ with angular residuals wrapped. P⁺=(I−KH)P⁻(I−KH)ᵀ+KRKᵀ. Each observation enters once.

## 2. Pseudocode

    load initial_covariance, process_noise, measurement_noise from ekf file root
    read vectors, cache raw minus offset only on success
    advance optional Mahony once using rad/s, derive Euler from that quaternion
    use monotonic dt and fresh finite IMU channels
    in GPS mode replace snapshot, require valid coordinates and increasing UTC time
    initialize once, consuming origin and gated speed/track
    predict using numerical_jacobian with yaw row wrapped and default_process_noise
    update roll, pitch, yaw, yaw rate
    consume new GPS position then gated velocity with positive accuracy or configured sigma

## 3. Equation check

Yaw row 2 has derivatives 1 and T in columns 2 and 7 even across ±π. The shared angular disturbance gives a PSD outer product. Position is ENU while velocity states are body-fixed, so the existing rotated GPS velocity and its analytic derivative agree. A repeated report would spuriously shrink P.

## 4. Implementation and limits

- ExtendedKalmanFilter.py reads file-level YAML sections ahead of legacy nested entries. Initial standard deviations are squared. Prediction wraps only the yaw output difference. Generic Euclidean differences, solve, Joseph and wrapped innovations remain. User-supplied Q still takes precedence.
- Controller.run starts GPS_System only in enabled GPS mode and stops it in finally. Controller.update copies the latest snapshot. Direct injection replaces the entire report. GPS_System replaces TPV fields including missing values, preserving SKY counts. GPS_Util defers the unrelated UTM import so the filter can use its time and numeric parsers.
- ExtendedKalmanFilter.consume_gps_fix reserves an increasing UTC timestamp for initialization or one correction pair. Require has_2d_fix, valid latitude and longitude, mode 2/3 if supplied and age 0–2 seconds. This provisional window spans two 1 Hz periods and assumes synchronized clocks. Use ISO gpsd timestamp (naive ISO interpreted as UTC) or aware timestamp_datetime. A valid position consumes its timestamp even without velocity. Later fragments, old fixes and future dates are skipped. Speed ≥0.2 m/s by default and finite course in [0,360] degrees enable velocity. Invalid or nonpositive accuracy falls back per field. Confirm device confidence levels and the isotropic speed approximation before trusting R. CSV GPS columns show the latest snapshot, not correction events.
- IMU getters return cached corrected vectors on failure. Odometry skips stale filter inputs, keeps trapezoids and exports imu_is_fresh. Controller skips the entire EKF tick if acceleration, gyro or orientation failed. Elapsed monotonic loop time replaces wall-clock differences (nominal 10 Hz plus processing overhead). Missing intervals are not reconstructed. A successful BNO read cannot prove a distinct hardware sample without a device sequence number. Odometry still integrates held values during outages.
- Optional Mahony uses the same raw samples and one quaternion step per tick. The supplied Adafruit BNO055 gyro contract and existing yaw-rate path use rad/s. Verify the installed driver on the target. No orientation source or axis convention changed.

## 5. Code check and owner decisions

The numerical tests check the lecture scalar posterior, analytic GPS H, wrapped F, covariance symmetry and PSD, YAML overrides and state order. Mocked tests cover TPV replacement, age, identity, velocity, initialization, invalid IMU reads, offset reuse, Mahony and both trapezoids. The enabled reader lifecycle was inspected statically. No Controller loop, hardware, field accuracy or simulation was tested.

- Position still adds 10⁻⁴ m² per tick, so growth per second depends on loop rate. Decide whether it represents independent integration error or body acceleration. For the latter use B = [T² C/2 stacked above T I] on [p_ENU,v_body], Q = B Σa Bᵀ including cross terms, replacing the existing velocity contribution. Independent per-step accelerations and bias slopes give variance σ²T² for their respective first integrals. Continuous noise densities require a different discretization. Tilt still uses roll measurement sigma times T for both axes, dimensionally unjustified without a time scale. Identify separate process rates or spectral densities before changing those terms.
- A rotating body requires dv_B/dt = Cᵀa_W − rJv_B with Jv=[−vy,vx]. This adds +r vy and −r vx to body derivatives. Decide between corrected body kinematics including calibrated lateral acceleration and an ENU velocity formulation. The existing simplified predictor, disabled tire update and 11 states remain. IMU-only position and velocity drift. Neither accelerometer bias is observable there, and bay is uncoupled even with GPS.
- Fused yaw and gyro r+bgz share sensor information. Independent sequential corrections may understate uncertainty. Validate their correlation, the yaw-rate approximation under tilt, body-axis signs, mounting offset, magnetic declination and true ENU alignment before changing the measurement model. Mahony Euler yaw also needs frame validation before GPS fusion.
