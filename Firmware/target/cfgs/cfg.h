#ifndef CFGS_CFG_H
#define CFGS_CFG_H

// Silences redefinition warnings when this file overrides the default target macros.
#pragma GCC system_header

/*
 * CM7 owns the debug UART: it inits the peripheral and runs the SerialLink TX
 * task, and the FreeRTOS objects guarding that link are CM7's. CM4 therefore
 * cannot drive the log sinks itself. It hands its output to CM7 through
 * SyncNotifyTaskUartOut, and the TX task drains that queue with
 * SyncProcessTasks().
 */
#define CFG_PRIMARY_LOGGER                   CM7_CPUID
#define CFG_LOGGER_SHOULD_BLOCK_ON_OVERWRITE 1U

/*
 * Compile-time log verbosity. The preprocessor removes every log call above
 * CFG_LOG_LEVEL. The call, its format string and its arguments all disappear
 * from the image; they are not merely suppressed at runtime.
 *
 * LOG_DATA and its derivatives sit at DEBUG. They carry no severity of their
 * own, they are the heaviest users of the link, and they are what the GUI
 * plots. Building below DEBUG therefore silently stops those plots updating.
 */
#define CFG_LOG_LEVEL_NONE                   0U
#define CFG_LOG_LEVEL_ERROR                  1U
#define CFG_LOG_LEVEL_WARN                   2U
#define CFG_LOG_LEVEL_INFO                   3U
#define CFG_LOG_LEVEL_DEBUG                  4U

#ifndef CFG_LOG_LEVEL /* -D CFG_LOG_LEVEL=n overrides (board.py --log-level) */
#define CFG_LOG_LEVEL CFG_LOG_LEVEL_DEBUG
#endif
#define LOG_DATA_TYPE_ATTITUDE               "attitude"
#define LOG_DATA_TYPE_PID_ATTITUDE           "pid_attitude"
#define LOG_DATA_TYPE_IMU_CALIB              "imu_calib"
#define LOG_DATA_TYPE_IMU_DATA               "imu_data"
#define LOG_DATA_TYPE_RAW_IMU_DATA           "imu_raw_data"
#define LOG_DATA_TYPE_ACTUATORS              "actuators"
#define LOG_DATA_TYPE_MAG_RAW                "mag_raw"

/*
 * How the flight controller is bolted into the airframe (common/align.h),
 * composed onto each sensor's own die placement (IMU_ALIGN / MAG_ALIGN in the
 * board header) to give the die-to-body rotation the device layer applies.
 *
 * It is split from those on purpose. The die placements are facts about the
 * PCB and differ per part. This one is a fact about the build and is shared by
 * every sensor on the board. Folding them into one constant per sensor would
 * mean that remounting the board required editing each of them in step, and
 * letting the IMU and mag drift out of agreement is exactly what breaks heading.
 */
#define CFG_BOARD_ALIGN                      eALIGN_CW0

/*
 * Magnetometer hard/soft-iron calibration: devices/mag.c publishes
 * W * (raw - b), in uT, where raw is the BODY-frame field after the die and
 * board rotations. It is done in the body frame because the iron doing the
 * distorting (motors, battery, wiring) is bolted to the airframe. Remounting the
 * board alone therefore keeps the calibration valid, as long as CFG_BOARD_ALIGN
 * is updated with it.
 *
 * Fit it with `python Scripts/board.py magcal` from a hand-tumble of the
 * complete airframe, logged by setting CFG_MAG_RAW_LOG_HZ below. The real build
 * carries identity until that has been done on the real vehicle.
 *
 * The SIL bridge distorts its field with a known hard/soft-iron model
 * (MAG_HARD_IRON_G / MAG_SOFT_IRON in Scripts/sim/bridge.py); the sim build
 * carries its exact inverse, so every SIL flight runs the calibrated path.
 */
#ifdef SIM_HIL
#define CFG_MAG_HARD_IRON_UT                 { 8.0F, -5.0F, 12.0F }
#define CFG_MAG_SOFT_IRON                    { { 0.953635F, -0.030630F, 0.019900F }, \
                                               { -0.030630F, 1.044355F, -0.041556F }, \
                                               { 0.019900F, -0.041556F, 0.982412F } }
#else
#define CFG_MAG_HARD_IRON_UT                 { 0.0F, 0.0F, 0.0F }
#define CFG_MAG_SOFT_IRON                    { { 1.0F, 0.0F, 0.0F }, \
                                               { 0.0F, 1.0F, 0.0F }, \
                                               { 0.0F, 0.0F, 1.0F } }
#endif

/*
 * Rate of the uncalibrated body-frame mag log (LOG_DATA_TYPE_MAG_RAW) that
 * `board.py magcal` fits. 0 turns it off. The log is one JSON line per sample on
 * the debug link and is wanted only for a calibration capture. It needs
 * --log-level debug.
 */
#define CFG_MAG_RAW_LOG_HZ                   0U

/*
 * Samples in the flight capture: one per rate-loop step (800 Hz) from the arm until
 * the buffer is full, kept after the disarm and restarted by the next arm. It is
 * plain RAM, read over SWD by `board.py bench capture`, because the debug UART
 * cannot carry 800 Hz. 0 compiles it out. A sample is 56 bytes, so 6400 (8 s,
 * 358 KB) fits in RAM_D1's 512 KB beside everything else.
 */
#define CFG_FLIGHT_CAPTURE_SAMPLES           0U

/*
 * Frames in the IMU FIFO capture, for a vibration spectrum above the 400 Hz an
 * 800 Hz loop can see. Non-zero runs accel and gyro at 3.2 kHz into the BMI323's
 * FIFO, drained in batches of 4 on its watermark interrupt, so Imu_Task still
 * wakes at 800 Hz. The average of each batch is the one sample it publishes, and
 * every raw frame goes into a RAM ring that `board.py bench imu-capture` (or
 * `bench arm --imu-capture`) freezes and reads over SWD. 0 compiles it out.
 *
 * The average stands in for the filter the part applies at an 800 Hz ODR, so
 * the rate loop sees much the same signal, but this is still a diagnostic
 * build. A frame is 12 bytes: 12800 (4 s, 150 KB) fits beside a
 * CFG_FLIGHT_CAPTURE_SAMPLES of 4096, not beside 6400.
 */
#define CFG_IMU_FIFO_CAPTURE_SAMPLES         0U

/*
 * Madgwick beta, expressed as the gyro measurement error it is derived from:
 * beta = sqrt(3/4) * DEG2RAD(this). Beta is the rate at which the ACCELEROMETER
 * is allowed to drag the estimate. It is not a noise figure. It says how much
 * this filter trusts gravity over the gyro.
 *
 * That trust is the problem, because for a rotorcraft in free flight the
 * accelerometer is not a gravity reference. Specific force points along the
 * thrust axis whatever the attitude, so the bank angle the accel implies works
 * out as (b/mg)*v, where b is the linear drag coefficient and m the mass. That
 * is a drag-scaled VELOCITY reading. It is correct only once drag has balanced
 * the tilted thrust and the vehicle has stopped accelerating. Angle mode closes
 * its loop on this estimate (guidance.c), so the faster beta drags it, the
 * harder the loop is driven by a signal that carries no attitude information.
 *
 * BETA IS NOT THE LEVER FOR THAT, although this comment used to claim it was.
 * The old argument ran like this: 5.0 gave 4.33 deg/s of slew whatever the size
 * of the error, while Betaflight's Mahony filter corrects at Kp*error
 * (imu_dcm_kp 0.25), so 1.4 "matches a reference implementation at typical
 * in-flight error". Both halves of that are wrong.
 *
 *   The comparison. Kp 0.25 is 14.3 deg/s per unit of sin(error). Betaflight
 *   therefore corrects at 0.25 deg/s for a 1 deg error but at 2.9 deg/s for
 *   11.5 deg, which is the error measured while translating. At that error
 *   Betaflight trusts the accel roughly TWICE as much as this filter, not less.
 *   The two curves cross near 5 deg, and that is the only place the old claim
 *   held.
 *
 *   The mechanism. The gain sets how fast the estimate converges on the
 *   apparent vertical. It does not choose where that vertical is. Both filters
 *   have the same fixed point, where the estimated "up" lines up with the
 *   measured specific force, so in trim the estimate ends up there at ANY gain.
 *   That is why cutting beta from 5.0 to 1.4 slowed the translation error
 *   without removing it, and why no further cut will.
 *
 * CFG_NAV_TRANS_ACCEL_* below moves the fixed point. Beta is now just a
 * convergence-rate knob again. With the reference corrected there is a case for
 * raising it, but that has not been measured, so it has not been raised.
 *
 * The cost of a low beta is convergence time, which the arming interlock pays
 * for: ARM_ATTITUDE_SETTLE_US wants 3 s of stillness after the estimate
 * settles. Measure the time to arm if this is lowered further.
 */
#define CFG_GYRO_MEASURE_ERROR_DEGS          1.4F
#define CFG_GYRO_MEASURE_DRIFT_DEGS          0.2F

/*
 * Horizontal estimator gains (common/filter.c HorizontalFilter_t), and the age
 * gate on the translational-acceleration correction (CFG_NAV_TRANS_ACCEL_*).
 *
 * THE FAULT. Beta above sets how FAST the attitude filter converges on the
 * accelerometer's apparent vertical. It does not choose where that vertical
 * is. Both this filter and Betaflight's Mahony have the same fixed point, where
 * the estimated "up" lines up with the measured specific force, so in trim the
 * estimate ends up wherever the accel points, at any gain. That is why cutting
 * beta from 5.0 to 1.4 slowed the error without removing it, and why no further
 * cut will. The fix has to move the fixed point: subtract the vehicle's own
 * translational acceleration so that what is left really is gravity.
 *
 * WHERE THE NUMBER COMES FROM. Not from this filter. The horizontal filter
 * integrates the IMU and lets GPS correct the result, and Nav publishes its
 * position and velocity; its velocity also gates the correction on speed. Its
 * bias state was tried as the source of the correction, as the smoother
 * alternative to differencing GPS velocity, and dropped because it closes a loop
 * with the attitude filter. CFG_NAV_TRANS_ACCEL_* below has the measurements;
 * the correction is the differenced GPS velocity.
 *
 * THE GAINS are the standard critically-damped pair for a time constant T:
 * kVel = 2/T, kBias = 1/T^2, with T = 2 s. That is long enough to average out
 * the receiver's noise, and short enough to track the transient the error lives
 * in, which lasts a few seconds. kPos only trims position and is deliberately
 * slack, because nothing flies on position yet.
 *
 * MAX_BIAS is far larger than the vertical filter's 2.0, and for a different
 * reason. Here the bias absorbs ATTITUDE error, not a part's offset. A tilt
 * error theta leaks g*sin(theta) into the rotated horizontal accel, so 5.0
 * covers about 30 deg, the whole of CFG_ANGLE_MAX_DEG. Clamping tighter would
 * stop the state doing the job it exists for.
 *
 * MAX_AGE_MS drops the CORRECTION when fixes stop arriving (Nav_HorizAidValid).
 * The filter keeps integrating either way, but an acceleration that no fix has
 * refreshed for half a second must not keep rotating the gravity reference.
 *
 * MIN_SPEED is not read by anything. The speed gate described here uses
 * CFG_NAV_TRANS_ACCEL_MIN_SPEED_MPS. The error being removed is (b/mg)*v, so it
 * VANISHES as the vehicle stops translating. The noise in the correction does
 * not vanish, because it comes from the receiver's 0.1 m/s velocity noise and
 * is there at any speed. Below the gate speed there is nothing to correct and
 * everything to inject, and 0.17 m/s^2 of injected horizontal accel is one
 * degree of false tilt.
 *
 * Measured cost of not having it: on the ground, stationary, with the
 * correction ungated, the attitude estimate wandered several degrees instead
 * of settling, and the vehicle NEVER ARMED, because mission.c wants the
 * estimate held within 1.0 deg for 3 s. The gate uses the FILTER's velocity
 * rather than the raw fix, because the filter's velocity is smoothed by the
 * same filter this feeds.
 */
#define CFG_NAV_HORIZ_K_POS                  0.5F
#define CFG_NAV_HORIZ_K_VEL                  1.0F
#define CFG_NAV_HORIZ_K_BIAS                 0.25F
#define CFG_NAV_HORIZ_MAX_BIAS_MPS2          5.0F
#define CFG_NAV_HORIZ_AID_MAX_AGE_MS         500U
#define CFG_NAV_HORIZ_AID_MIN_SPEED_MPS      1.0F

/*
 * The worst 1-sigma accuracy (NAV-PVT hAcc / vAcc, metres) at which Nav still
 * uses a fix, horizontally and for the baro offset. An M8 under open sky
 * reports ~1-2 m horizontal and ~2-4 m vertical; it reports tens of metres
 * while acquiring and when it is losing satellites, which is what these keep
 * out of the estimate. The SIL's receiver reports 2 and 4 (bridge.py
 * GPS_H_ACC_M), so the SIL never trips these gates.
 */
#define CFG_NAV_GPS_MAX_H_ACC_M              5.0F
#define CFG_NAV_GPS_MAX_V_ACC_M              8.0F

/*
 * The translational-acceleration correction for the beta error above, found by
 * differencing the GPS velocity.
 *
 * WHY NOT USE THE HORIZONTAL FILTER'S BIAS, which is smoother and already
 * there? To correct attitude USING translation, the translation estimate must
 * not itself depend on attitude, or the correction becomes self-referential.
 * The filter's (accelNed - accelBias) fails that on both terms. accelNed is the
 * accel rotated through qEst, and accelBias is driven by the velocity
 * innovation that the same rotated accel feeds. Wiring it that way closed the
 * horizontal filter and the attitude filter around each other, both with time
 * constants of seconds. That measured 4.6-5.4 deg of estimate error with the
 * vehicle oscillating at 5.7 deg peak-to-peak, against 2.9 deg for the
 * differencing below, on the same plan at the same 489 Hz loop rate.
 *
 * Differencing GPS velocity is noisier and open-loop. That trade is the whole
 * point: it cannot feed back.
 *
 * CUTOFF balances noise against lag, and it was swept, not guessed. The
 * receiver reports velocity at 10 Hz with sigma = 0.1 m/s (SensorGps.xml), which
 * differences to 1.4 m/s^2 of noise against a ~2 m/s^2 signal. Below is one
 * run per cutoff of acceptance.yaml without long_trim_hold, with tilt error
 * measured against FDM truth:
 *
 *   cutoff Hz   gates failed   tilt rms / max deg   limited by
 *      0.20          9            1.32 / 5.01       lag
 *      0.50          0            0.90 / 3.79       balanced
 *      0.80          1            0.76 / 3.42       heading (5.75 deg in descend)
 *
 * An older sweep favoured 0.2 Hz and saw a 1 Hz cutoff depart in a hover. Its
 * SIL accelerometer was missing the omega x v term, so only its warning carries
 * over: do not raise this without re-flying it. At 0.3 m/s of velocity noise the
 * heading error reaches ~11 deg at both 0.2 and 0.5 Hz, so that fault does not
 * come from this cutoff.
 *
 * MIN_SPEED: the error is (b/mg)*v and vanishes as the vehicle stops
 * translating, while the noise does not. Below this there is nothing to correct
 * and everything to inject.
 *
 * MAX_MPS2 is a glitch guard, not a tuning value. This airframe cannot pull more
 * than g*tan(CFG_ANGLE_MAX_DEG) = 5.7 m/s^2 laterally. An over-range reading
 * DISABLES the correction rather than clipping it, because clipping would
 * quietly keep applying a bad direction at a legal size.
 */
#define CFG_NAV_TRANS_ACCEL_CUTOFF_HZ        0.5F
#define CFG_NAV_TRANS_ACCEL_MIN_SPEED_MPS    1.0F
#define CFG_NAV_TRANS_ACCEL_MAX_MPS2         8.0F

/*
 * The factor beta is multiplied by when the correction above is NOT available:
 * no fix, a stale fix, or an out-of-range reading.
 *
 * READ THIS BEFORE TUNING IT. This is damage limitation, not a fix, and it
 * cannot be made into one. Without an independent velocity source there is no
 * signal on this vehicle that separates "the accelerometer is pointing at a
 * false vertical because we are translating" from "the accelerometer is right
 * and the estimate has drifted". That is why the residual monitor in nav.c
 * only monitors and does not gate. The two cases want opposite responses, and
 * the number below picks one point between them for the whole flight:
 *
 *   toward 0   the estimate coasts on the gyro. The translation error
 *              shrinks, and any real attitude error - bias, a yaw scale
 *              error, a knock - persists longer because nothing is pulling
 *              it back.
 *   toward 1   the accelerometer keeps its authority, and so does the
 *              translation error.
 *
 * Rejected along the way: gating on the residual itself. The residual reads
 * large in both cases, so suppressing the accel on it would freeze a genuinely
 * wrong estimate precisely when it most needs correcting. A gyro-rate term was
 * rejected too, because it addresses a rotation-scale error, not this one.
 *
 * 0.5 is a STARTING POINT, not a measured value. Halving beta halves the rate
 * the estimate is dragged at, which is the only thing it is claimed to do.
 * Measuring it needs a rig whose achieved loop rate is stable from run to run
 * (CONTROL_RATE_FLOOR in bridge.py) and a --gps-stop probe.
 */
#define CFG_NAV_ACCEL_TRUST_UNAIDED          0.5F

/*
 * Vertical complementary filter (common/filter.c), as the standard third-order
 * set for a time constant T: kAlt = 3/T, kVel = 3/T^2, kBias = 1/T^3.
 *
 * T = 1 s. That trades roughly a second of lag behind a step in TRUE altitude
 * for heavy suppression of baro noise, which is the right way round here: the
 * accel path already carries the fast response, so all the baro has to do is
 * stop it drifting. Shorten T only if the baro turns out quieter than expected
 * on real hardware. The SIL's baro noise (2.0 Pa white, SensorBaro.xml) is a
 * model, not a measured part, so the SIL cannot answer that.
 *
 * The bias clamp is deliberately loose. 2 m/s^2 is far beyond any healthy IMU
 * (a good part sits under 0.5), so it never fights a real bias; it exists only
 * to stop the integrator running away if the datum is wrong or the part failed.
 */
#define CFG_ALT_FILTER_K_ALT                 3.0F
#define CFG_ALT_FILTER_K_VEL                 3.0F
#define CFG_ALT_FILTER_K_BIAS                1.0F
#define CFG_ALT_FILTER_MAX_BIAS_MPS2         2.0F

/*
 * Baro offset against GPS altitude (BaroOffset_t, common/filter.h).
 *
 * tau trades GPS noise against lag on baro drift. At 100 s the SIL's 3 m GGA
 * noise leaves ~0.07 m on the offset, and its 0.05 Pa/s baro drift (~4 mm/s)
 * is tracked ~0.4 m behind. Real GPS altitude error is correlated over
 * minutes rather than white, so hardware may want it longer.
 *
 * The datum window averages that noise out of the GPS altitude of the boot
 * datum: 10 s is 100 fixes from the BN-880 at 10 Hz, ~0.3 m on white 3 m noise.
 */
#define CFG_BARO_OFFSET_TAU_S                100.0F
#define CFG_BARO_OFFSET_DATUM_S              10.0F

/*
 * Rate-loop PID.
 *
 * The output IS the normalised mixer command: -1.0 .. +1.0 spans full actuator
 * travel, which is exactly what mixer.c consumes. Error is in deg/s, so every
 * gain has units of "mixer command per deg/s of rate error".
 *
 * The clip is symmetric because a non-negative lower bound leaves every axis
 * unable to correct a negative error, which is not a controller.
 *
 * Gains are the previous values divided by 180. control.c used to clip the PID
 * to +/-5 and then divide by CONTROL_MAX_RATE_DEG_S (180), so the mixer could
 * never see more than 5/180 = 2.8% of travel on any axis. Folding that 180 into
 * the gains keeps the small-signal response identical to what was there before
 * while giving the loop its full authority back. This change on its own implies
 * no retune.
 *
 * ROLL/PITCH D are 1/10 of the rescaled values, from a measured sweep against
 * the SIL flight model. The actuators are extremely powerful relative to the
 * inertias: full differential thrust gives ~9900 deg/s^2 of roll against
 * ixx = 0.012. The D term therefore closes an almost-algebraic loop (one with
 * almost no lag between command and response) of gain Kd*G, where G is the
 * plant gain. At the old value Kd*G was ~2.8 for roll and ~1.0 for pitch, i.e.
 * >= 1, and the loop limit-cycled at the sample rate. A 10 deg/s disturbance
 * grew to 745 deg/s and the vehicle departed the instant it armed.
 *
 * The stability boundary sits between 0.2x and 0.25x, but 0.2x is stable only
 * at 400 Hz and diverges at 200 and 100 Hz. 0.1x is stable at all three with
 * ~2x margin. That matters because the loop rate follows the IMU and is not
 * fixed. YAW D is left alone: its Kd*G is ~0.007, nowhere near the boundary.
 *
 * ROLL/PITCH D are then halved again, from the bench. On the real airframe the
 * SIL value sustained a 47 Hz oscillation: a lightly damped structural mode
 * that the rigid FDM cannot have, which the 60 Hz D-term filter barely
 * attenuates. Roll gyro noise went from 0.3 to 8 deg/s rms and the roll output
 * swung -0.4..+0.6 at 47 Hz. 3/4 of that value was quiet and 1/2 is used, for
 * margin, because the mode will move once the vehicle is off the bench.
 *
 * Measured at the SIL value, before that halving (20 deg/s disturbance, no
 * overshoot, identical at 100/200/400 Hz): roll settles in 0.67 s, yaw 0.12 s,
 * pitch 1.47 s.
 *
 * Pitch is the slow axis because its plant gain is ~2.8x lower than roll's.
 * Raising its P would even that out, but pitch authority depends entirely on
 * the ESTIMATED 60 mm rotor height above the CG in tiltrotor.xml. Measure that
 * before tuning pitch, or the gain is fitted to a guess.
 *
 * CAVEAT: the FDM has no actuator dynamics, so the tilt servos move instantly.
 * Real servo lag eats phase margin, so treat these as a starting point for a
 * bench/flight tune, not a finished one, and do not raise P blind.
 *
 * CFG_PID_INTEGRAL_LIMIT is in OUTPUT units: it caps how much of the actuator
 * the integrator may claim, independent of the I gain. It used to bound the
 * accumulated error (25 error-seconds), which at these gains let the I-term
 * reach only ~4% of travel; 0.3 gives it enough authority to trim a steady
 * disturbance without letting it dominate the loop.
 */
#define CFG_PID_MAX_VALUE                    1.0F
#define CFG_PID_MIN_VALUE                    (-CFG_PID_MAX_VALUE)
#define CFG_PID_ROLL_P                       0.00111111F
#define CFG_PID_ROLL_I                       0.00166667F
#define CFG_PID_ROLL_D                       0.0000138889F
#define CFG_PID_PITCH_P                      0.00111111F
#define CFG_PID_PITCH_I                      0.00166667F
#define CFG_PID_PITCH_D                      0.0000138889F
#define CFG_PID_YAW_P                        0.00166667F
#define CFG_PID_YAW_I                        0.00027778F
#define CFG_PID_YAW_D                        0.00000083F

/*
 * D-term low-pass corner, in Hz, applied to the measurement the derivative is
 * taken from (common/pid.c). 0 disables it and restores the previous
 * bit-for-bit behaviour.
 *
 * This is NOT a substitute for filtering the gyro itself, and it does not make
 * one unnecessary. The two do different jobs:
 *
 *   - P has flat gain against frequency and I has FALLING gain, so I actually
 *     attenuates noise. D differentiates: its gain RISES at +20 dB/decade, so it
 *     is the only term that amplifies whatever the sensor path leaves behind.
 *   - Filtering is paid for in phase lag, and lag at crossover is the scarce
 *     resource. Filtering the shared gyro hard enough to satisfy D would charge
 *     that lag to P and to the attitude estimator, neither of which needs it.
 *     Betaflight splits it for exactly this reason: the gyro low-pass sits at
 *     250-500 Hz (deliberately mild) and the D-term low-pass at 75-150 Hz
 *     (aggressive). It is the same signal with two cutoffs, because the terms
 *     differ in noise gain.
 *
 * What the sensor path does today, which this filter cannot substitute for: the
 * BMI323 is set to an output data rate (ODR) of 800 Hz, with bandwidth
 * ODR/2 = 400 Hz and 16x averaging (drivers/imu/bmi323.c), and devices/imu.c is
 * still a documented pass-through. The ODR EQUALS the control-loop rate, so
 * there is no oversampling. Anything above 400 Hz has already aliased into the
 * band by the time any software sees it, and no filter here or in imu.c can
 * undo that. Fixing it means raising the ODR above the loop rate, which is a
 * sensor-layer change.
 *
 * Measured on the host against the same JSBSim tiltrotor the gains were swept
 * on, with gyro noise injected at the READING (the FDM state stays clean, which
 * is what sensor noise actually is). At 400 Hz, 3 deg/s RMS noise, recovering a
 * 10 deg/s roll disturbance:
 *
 *     fc (Hz)   D-term RMS   servo activity   settle (clean gyro)
 *        off       0.0564         0.1384            0.128 s
 *         30       0.0124         0.0383            0.130 s
 *         60       0.0203         0.0562            0.130 s
 *        100       0.0273         0.0722            0.130 s
 *
 * So 60 Hz cuts the D term's noise RMS by ~64% (its energy by ~87%) and the
 * resulting servo activity by ~59%, and costs 2 ms of settling time on a clean
 * gyro. At 10 deg/s
 * of noise (a badly balanced prop) the unfiltered loop is driven to 25.9 deg/s
 * peak by noise alone, against the 10 deg/s disturbance. Filtered, it reaches
 * 15.3.
 *
 * Do NOT read that table as "lower is better". Settling barely moves across the
 * whole range because neither the FDM nor the host replica has any actuator
 * dynamics, so neither can charge a filter for phase lag, and lag is what a low
 * cutoff spends. A PT1 (first-order low-pass) lags by atan(f/fc). At 5 Hz that
 * is 4.8 deg with this 60 Hz cutoff, but 9.5 deg with a 30 Hz cutoff and 14 deg
 * with 20 Hz, and real servo lag adds to it. 60 Hz takes most of the available
 * noise rejection while leaving the phase budget mostly intact. Going lower
 * needs a model that can put a price on the lag.
 *
 * The SIL's gyro noise (Scripts/sim/jsbsim/systems/SensorGyro.xml) is white and
 * representative, so it shows the filter working but not where the cutoff
 * belongs. Re-tune against a real gyro's noise spectrum on the bench.
 */
#define CFG_PID_DTERM_LPF_HZ                 60.0F
/*
 * PT1 low-pass on rate.gyro only (tasks/imu/imu_task.c); Nav's sensors.imu
 * stays wideband. This filter sits ahead of P and I, which the D-term filter
 * above deliberately leaves raw, so it is set well above 60 Hz and costs 1.9 deg
 * of lag at 5 Hz. Its job is the noise on P; it is not there to do the D
 * filter's job a second time. There is no notch filter, because at an 800 Hz
 * sample rate most prop noise is above the Nyquist frequency (ControlResearch
 * section 2.4). The D cutoff's caveat applies here too: re-tune against a bench
 * gyro spectrum.
 */
#define CFG_GYRO_LPF_HZ                      150.0F
/*
 * Angle mode. The roll and pitch sticks command a BANK ANGLE, not a rate: an
 * outer P loop turns the angle error into the rate setpoint the rate PIDs above
 * already close on (guidance.c). With the stick centred the vehicle therefore
 * holds LEVEL instead of merely stopping its rotation. The bank a pilot can
 * reach, and so the vertical thrust it costs, is bounded. The yaw stick instead
 * moves a heading target (altitude_control.c), which CFG_ANGLE_YAW_P below
 * holds.
 *
 * Units: rad/s of rate demand per rad of attitude error, the same number as
 * deg/s per deg. The error is the quaternion error in the body frame
 * (attitude_control.c), which matches the Euler angle error for small angles.
 *
 * Swept on the host against the JSBSim tiltrotor at 100/200/400 Hz (the loop is
 * IMU-paced, so one rate proves nothing), driving the real pid.c and mixer.c
 * including the tilt servos' rate limit and lag. These are the fastest values
 * that still give ZERO overshoot on a full-scale 30 deg step:
 *
 *              step to 30 deg   recover 45 deg   overshoot
 *   roll         0.57 s           0.62 s          0.00 deg
 *   pitch        2.24 s           2.48 s          0.00 deg
 *
 * The two differ because the plants do, and the gap is not cosmetic. Pitch acts
 * through the tilt servos, which are rate-limited and lagged, and its plant gain
 * is ~2.8x lower, so roll's 4.0 would cost pitch 5-7 deg of overshoot. Do not
 * raise pitch to match roll without measuring the rotor height first. Pitch
 * authority scales linearly with it, and it is still an estimate (see
 * tiltrotor.xml).
 *
 * Motor and ESC lag are also unmodelled. Roll comes from differential THRUST,
 * which the FDM applies instantly, so roll's margin here is optimistic in a way
 * that pitch's is not. Re-check roll against a real airframe before raising it.
 */
#define CFG_ANGLE_ROLL_P                     4.0F
#define CFG_ANGLE_PITCH_P                    2.0F

/*
 * Heading-hold gain, in 1/s, which gives a 1 s time constant. It is slow on
 * purpose. It only has to remove drift and bring the heading back after a
 * disturbance, because a commanded turn is carried by the yaw-rate feedforward,
 * and yaw acts through differential rotor tilt, the weakest axis. The gain also
 * sets how heavily a combined error weights heading against tilt
 * (ATTITUDE_YAW_WEIGHT, attitude_control.c).
 */
#define CFG_ANGLE_YAW_P                      1.0F

/*
 * How far the heading target may run ahead of the vehicle, in degrees. At
 * CFG_ANGLE_YAW_P that is at most 0.52 rad/s of catch-up on top of the
 * feedforward, which the yaw axis can deliver; a target allowed to run further
 * would keep the vehicle turning after the stick centred.
 */
#define CFG_YAW_MAX_LEAD_DEG                 30.0F

/*
 * Bank/pitch ceiling in angle mode, in degrees. Full stick commands exactly
 * this. Lift scales with cos(angle), so 30 deg costs 13% of vertical thrust,
 * comfortably inside this airframe's 2:1 thrust margin. The bound is the point.
 * In the rate loop this replaced, any stick input left a permanent bank, and
 * nothing limited the lift that bank cost.
 */
#define CFG_ANGLE_MAX_DEG                    30.0F

/*
 * Altitude-hold gains. Error is in METRES, and the output is normalised throttle
 * trim about CFG_HOVER_THROTTLE. The previous values (~1/1800) were scaled for
 * other units: they gave 0.0006 of throttle for a 1 m error and could not hold
 * anything.
 *
 * Swept on the host against the JSBSim tiltrotor at 100/200/400 Hz (the loop is
 * IMU-paced, so one rate proves nothing), with the MEASUREMENT NOISE MODELLED
 * (see CFG_ALT_HOLD_VZ_DAMPING for why that matters). On a 5 m step from the
 * ground: 0.38 m overshoot, zero steady-state error, 0.02 m of ripple.
 *
 * D is zero deliberately, and must stay zero. This axis takes its damping from
 * CFG_ALT_HOLD_VZ_DAMPING instead; a non-zero D here differentiates the baro
 * correction steps and does nothing else useful.
 */
#define CFG_PID_THROTTLE_P                   0.50F
#define CFG_PID_THROTTLE_I                   0.20F
#define CFG_PID_THROTTLE_D                   0.00F
#define CFG_PID_INTEGRAL_LIMIT               0.3F

#define CFG_MOTOR_MIN_THROTTLE               0.05F // 5% throttle
#define CFG_MOTOR_MAX_THROTTLE               1.00F // 100% throttle
#define CFG_MOTOR_STARTUP_THROTTLE           0.25F // 25% throttle

/*
 * BLHeli_S settings the FC writes to every ESC at boot, through the ESC's
 * bootloader on the motor wire (drivers/motor/blheli/). An ESC is only written
 * when what it holds differs; anything not listed here is left as it is.
 *
 * These are the raw values BLHeli Configurator stores, not the labels it shows,
 * and they start at the BLHeli_S defaults. Before flashing, check them against
 * what your ESCs hold now, DIRECTION especially: the first boot with a battery
 * connected makes the ESCs match this block.
 *
 * DIRECTION is per motor: 1 normal, 2 reversed. The bidirectional modes (3, 4)
 * are rejected at compile time because dshot.c maps throttle onto the whole
 * 48-2047 range, which in bidirectional mode spans both directions.
 */
#define CFG_ESC_MOTOR_1_DIRECTION            1U
#define CFG_ESC_MOTOR_2_DIRECTION            1U
#define CFG_ESC_STARTUP_POWER                9U  // 1-13 = 0.031-1.50; 9 = 0.50
#define CFG_ESC_COMMUTATION_TIMING           3U  // 1 low .. 5 high; 3 = medium
#define CFG_ESC_DEMAG_COMPENSATION           2U  // 1 off, 2 low, 3 high
#define CFG_ESC_TEMPERATURE_PROTECTION       7U  // 0 off, 1-7 = 80-140 C (on/off only on BLHeli_S < 16.3)
#define CFG_ESC_LOW_RPM_POWER_PROTECTION     1U  // 0 off, 1 on
#define CFG_ESC_BRAKE_ON_STOP                0U  // 0 off, 1 on

/*
 * Mixer output band. It is a separate setting from the CFG_MOTOR_* values above,
 * which are a clip the DShot driver applies on its own (dshot.c). The mixer
 * desaturates against this band, so the driver clip must never be narrower
 * than it, or the driver will re-clip the differential this band exists to
 * protect. Both are 0.05-1.00 today.
 *
 * The idle floor is what keeps roll available at low throttle: differential
 * thrust is the only roll effector on a bicopter and a motor commanded to zero
 * has none. Props therefore spin whenever the vehicle is ARMED, not just when
 * the throttle stick is raised.
 */
#define CFG_MIXER_IDLE_THROTTLE              0.05F
#define CFG_MIXER_MAX_THROTTLE               1.00F

/*
 * Altitude hold.
 *
 * CFG_HOVER_THROTTLE is the collective this airframe needs to hold height,
 * and it is a FEEDFORWARD; the throttle PID only trims around it. Without it
 * the integrator has to manufacture the whole hover thrust itself, which is
 * slow and saturates against CFG_PID_INTEGRAL_LIMIT (0.3) well before it
 * gets there.
 *
 * 0.50 is MEASURED, not nominal: stepping the JSBSim tiltrotor open-loop
 * gives +0.09 m/s at 0.50 and +3.02 m/s at 0.55, so the trim point is 0.50
 * and the response either side is steep. Re-measure for a real airframe.
 */
#define CFG_HOVER_THROTTLE                   0.50F

/*
 * Throttle-stick authority in ALTITUDE_HOLD: full deflection walks the target
 * altitude at this rate. The stick commands a RATE, not a height, which is
 * what makes centre mean "hold" rather than "descend to the bottom of the
 * range".
 */
#define CFG_ALT_HOLD_CLIMB_RATE_MPS          1.0F

/*
 * Stick travel either side of centre that still counts as centred. CRSF
 * quantises to ~1 us and no real transmitter sits exactly on 1500, so without
 * a deadband the target creeps whenever the pilot is not touching the stick.
 */
#define CFG_ALT_HOLD_STICK_DEADBAND          0.05F

/*
 * Climb above the altitude captured at arming that counts as airborne. Until
 * then the vehicle is on its gear and cannot answer an attitude or altitude
 * error, so every integrator is held at zero (altitude_control.c). 0.5 m is
 * clear of the estimate's ~0.2 m error at rest, and takes half a second at full
 * climb stick.
 */
#define CFG_TAKEOFF_ALT_M                    0.5F

/*
 * Vertical damping, in throttle per m/s of climb-rate ERROR. This is the
 * altitude loop's D term, taken from the nav filter's climb rate rather than by
 * differentiating its altitude. That is why CFG_PID_THROTTLE_D is 0.
 *
 * It acts on the climb-rate error, not on the climb rate itself:
 * altitude_control.c subtracts the COMMANDED climb rate (the rate the altitude
 * target is walking at) before applying this gain. The term is therefore zero in a climb the loop is tracking, and
 * only fights vertical motion the pilot did not ask for. Against raw vz this
 * gain opposed the commanded climb too. That cost 0.5 of throttle at the full
 * 1 m/s stick and left the vehicle half a metre under its own target for the
 * whole climb.
 *
 * Taking the rate from the filter rather than differentiating altitude is not
 * cosmetic; it is the whole difference between the loop working and not. Both
 * are estimates of the same quantity, but the altitude estimate STEPS when a
 * baro correction lands: measured in the SIL, 0.041 m between 50 Hz
 * corrections. Differentiated over one 2.5 ms control tick, that reads as
 * 16.4 m/s, so a D of 0.50 asked for 8.2 of throttle trim against a PID output
 * clip of 1.0. The term simply sat on the clip and pinned the motors at 1.000 on
 * 6% of frames. nav vel_ned is accelerometer-aided and smooth, and the same
 * damping taken from it saturates on 0.5% of frames.
 *
 * Do not be tempted to drop the damping instead: thrust to altitude is a
 * double integrator, and a host sweep with this term removed oscillates 6.5 m
 * peak to peak or diverges outright.
 */
#define CFG_ALT_HOLD_VZ_DAMPING              0.50F

/*
 * Ceiling on total tilt-servo deflection, in normalised travel where 1.0 is full
 * mechanical travel (90 deg on the sim backend, drivers/servo/sim.c). Pitch and
 * yaw share the tilt servos at weight 1.0 each and each PID output spans +/-1, so
 * an unbounded sum reaches +/-2 and pins the rotors horizontal on any saturated
 * rate loop.
 *
 * It is the threshold at which Mixer_MixServos scales the whole servo set down,
 * not a per-servo clip: the servos carry a shared pitch/yaw decomposition, and
 * clipping them one at a time attenuates the two axes by wildly different
 * amounts. See the comment there.
 *
 * 0.3333 is +/-30 deg, and it DOES bind in normal flight. That was measured, not
 * assumed. Without the limit, the `hover` plan peaks at 0.760 rad (43.5 deg) on
 * the takeoff transient. With it, the deflection peaks at the limit and hover
 * still passes with the same altitude tracking (0.44 m nav error against a
 * 1.5 m budget). Raise it if a measured airframe turns out to need the extra
 * travel, but do not assume the loop only asks for this much when something has
 * gone wrong.
 */
#define CFG_MIXER_SERVO_TRAVEL_LIMIT         0.3333F

#endif // CFGS_CFG_H