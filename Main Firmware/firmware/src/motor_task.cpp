#include <SimpleFOC.h>

#include "motor_task.h"
#if SENSOR_MT6701
#include "mt6701_sensor.h"
#elif SENSOR_TLV
#include "tlv_sensor.h"
#elif SENSOR_MAQ430
#include "maq430_sensor.h"
#endif

#include "motors/motor_config.h"
#include "util.h"

static const float DEAD_ZONE_DETENT_PERCENT = 0.2;
static const float DEAD_ZONE_RAD = 1 * _PI / 180;

static const float IDLE_VELOCITY_EWMA_ALPHA = 0.001;
static const float IDLE_VELOCITY_RAD_PER_SEC = 0.05;
static const uint32_t IDLE_CORRECTION_DELAY_MILLIS = 500;
static const float IDLE_CORRECTION_MAX_ANGLE_RAD = 5 * PI / 180;
static const float IDLE_CORRECTION_RATE_ALPHA = 0.0005;

MotorTask::MotorTask(const uint8_t task_core, Configuration &configuration) : Task("Motor", 4000, 1, task_core), configuration_(configuration)
{
    queue_ = xQueueCreate(5, sizeof(Command));
    assert(queue_ != NULL);
}

MotorTask::~MotorTask() {}

#if SENSOR_TLV
TlvSensor encoder = TlvSensor();
#elif SENSOR_MT6701
MT6701Sensor encoder = MT6701Sensor();
#elif SENSOR_MAQ430
MagneticSensorSPI encoder = MagneticSensorSPI(MAQ430_SPI, PIN_MAQ_SS);
#endif

void MotorTask::run()
{

    driver.voltage_power_supply = 5;
    driver.init();

#if SENSOR_TLV
    encoder.init(&Wire, false);
#elif SENSOR_MT6701
    encoder.init();
#elif SENSOR_MAQ430
    SPIClass *spi = new SPIClass(HSPI);
    spi->begin(PIN_MAQ_SCK, PIN_MAQ_MISO, PIN_MAQ_MOSI, PIN_MAQ_SS);
    encoder.init(spi);
#endif

    motor.linkDriver(&driver);

    motor.controller = MotionControlType::torque;
    motor.voltage_limit = FOC_VOLTAGE_LIMIT;
    motor.velocity_limit = 10000;
    motor.phase_resistance = 7;
    // motor.current_limit = 0.3;
    motor.linkSensor(&encoder);

    // Not actually using the velocity loop built into SimpleFOC; but I'm using those PID variables
    // to run PID for torque (and SimpleFOC studio supports updating them easily over serial for tuning)
    motor.PID_velocity.P = FOC_PID_P;
    motor.PID_velocity.I = FOC_PID_I;
    motor.PID_velocity.D = FOC_PID_D;
    motor.LPF_velocity.Tf = 0.01; // Low pass filter, unit is seconds - default is 0.005
    motor.PID_velocity.output_ramp = FOC_PID_OUTPUT_RAMP;
    motor.PID_velocity.limit = FOC_PID_LIMIT;

#ifdef FOC_LPF
    motor.LPF_angle.Tf = FOC_LPF;
#endif

    motor.init();

    encoder.update();
    delay(10);

    PB_PersistentConfiguration c = configuration_.get();
    motor.pole_pairs = c.motor.calibrated ? c.motor.pole_pairs : 7;
    motor.initFOC(c.motor.zero_electrical_offset, c.motor.direction_cw ? Direction::CW : Direction::CCW);

    motor.monitor_downsample = 0; // disable monitor at first - optional

    // disableCore0WDT();

    // Used to preserve torque-control parameters during freewheeling and return-to-zero,
    // which use velocity and positional control, respectively.
    float previousPangle = 0;
    float previousDangle = 0;
    float previousRamp = 0;
    float previousTf = 0;
    float previousP = 0;
    float previousI = 0;
    float previousD = 0;

    // Alternative mode with simulated momentum, activated by the ControlsTask (as of now...)
    // Uses velocity control. When false, torque control is used instead.
    // Always switches the SmartKnobConfig to the Freewheeling preset.
    // Do not write outside startFreewheeling() and stopFreewheeling()
    bool freewheeling_mode_active = false;
    bool freewheeling_locked = true; // When false, update target speed to match actual speed. When true, hold last target speed.
    uint32_t freewheel_last_speed_update_timestamp = 0;

    float current_detent_center = motor.shaft_angle;
    PB_SmartKnobConfig config = {
        .position = 0,
        .sub_position_unit = 0,
        .position_nonce = 0,
        .min_position = 0,
        .max_position = 1,
        .position_width_radians = 60 * _PI / 180,
        .detent_strength_unit = 0,
    };
    int32_t current_position = 0;
    float latest_sub_position_unit = 0;

    float idle_check_velocity_ewma = 0;
    uint32_t last_idle_start = 0;
    uint32_t last_publish = 0;

    post_zero_lockout_timer_ = xTimerCreate("Knob zero lockout", pdMS_TO_TICKS(100), pdFALSE, this, MotorTask::postZeroLockoutStaticTimerCallback);

    while (1)
    {
        motor.loopFOC();

        if (freewheeling_mode_active)
            motor.move();

        // Check queue for pending requests from other tasks
        Command command;
        if (xQueueReceive(queue_, &command, 0) == pdTRUE)
        {
            switch (command.command_type)
            {
            case CommandType::CALIBRATE:
                calibrate();
                break;
            case CommandType::CONFIG:
            {
                // Check new config for validity
                PB_SmartKnobConfig &new_config = command.data.config;
                if (new_config.detent_strength_unit < 0)
                {
                    log("Ignoring invalid config: detent_strength_unit cannot be negative");
                    break;
                }
                if (new_config.endstop_strength_unit < 0)
                {
                    log("Ignoring invalid config: endstop_strength_unit cannot be negative");
                    break;
                }
                if (new_config.snap_point < 0.5)
                {
                    log("Ignoring invalid config: snap_point must be >= 0.5 for stability");
                    break;
                }
                if (new_config.detent_positions_count > COUNT_OF(new_config.detent_positions))
                {
                    log("Ignoring invalid config: detent_positions_count is too large");
                    break;
                }
                if (new_config.snap_point_bias < 0)
                {
                    log("Ignoring invalid config: snap_point_bias cannot be negative or there is risk of instability");
                    break;
                }

                // Change haptic input mode
                bool position_updated = false;
                if (new_config.position != config.position || new_config.sub_position_unit != config.sub_position_unit || new_config.position_nonce != config.position_nonce)
                {
                    log("applying position change");
                    current_position = new_config.position;
                    position_updated = true;
                }

                if (new_config.min_position <= new_config.max_position)
                {
                    // Only check bounds if min/max indicate bounds are active (min >= max)
                    if (current_position < new_config.min_position)
                    {
                        current_position = new_config.min_position;
                        log("adjusting position to min");
                    }
                    else if (current_position > new_config.max_position)
                    {
                        current_position = new_config.max_position;
                        log("adjusting position to max");
                    }
                }

                if (position_updated || new_config.position_width_radians != config.position_width_radians)
                {
                    log("adjusting detent center");
                    float new_sub_position = position_updated ? new_config.sub_position_unit : latest_sub_position_unit;
#if SK_INVERT_ROTATION
                    float shaft_angle = -motor.shaft_angle;
#else
                    float shaft_angle = motor.shaft_angle;
#endif
                    current_detent_center = shaft_angle + new_sub_position * new_config.position_width_radians;
                }
                config = new_config;
                log("Got new config");

                // Update derivative factor of torque controller based on detent width.
                // If the D factor is large on coarse detents, the motor ends up making noise because the P&D factors amplify the noise from the sensor.
                // This is a piecewise linear function so that fine detents (small width) get a higher D factor and coarse detents get a small D factor.
                // Fine detents need a nonzero D factor to artificially create "clicks" each time a new value is reached (the P factor is small
                // for fine detents due to the smaller angular errors, and the existing P factor doesn't work well for very small angle changes (easy to
                // get runaway due to sensor noise & lag)).
                // TODO: consider eliminating this D factor entirely and just "play" a hardcoded haptic "click" (e.g. a quick burst of torque in each
                // direction) whenever the position changes when the detent width is too small for the P factor to work well.
                const float derivative_lower_strength = config.detent_strength_unit * 0.08;
                const float derivative_upper_strength = config.detent_strength_unit * 0.02;
                const float derivative_position_width_lower = radians(3);
                const float derivative_position_width_upper = radians(8);
                const float raw = derivative_lower_strength + (derivative_upper_strength - derivative_lower_strength) / (derivative_position_width_upper - derivative_position_width_lower) * (config.position_width_radians - derivative_position_width_lower);
                // When there are intermittent detents (set via detent_positions), disable derivative factor as this adds extra "clicks" when nearing
                // a detent.
                motor.PID_velocity.D = config.detent_positions_count > 0 ? 0 : CLAMP(raw, min(derivative_lower_strength, derivative_upper_strength), max(derivative_lower_strength, derivative_upper_strength));
                break;
            }
            case CommandType::HAPTIC:
            {
                if (freewheeling_mode_active)
                {
                    log("Tried to do a haptic click while freewheeling. User can't feel it, so not doing it.");
                    break;
                }

                // Play a hardcoded haptic "click"
                float strength = command.data.haptic.press ? 5 : 1.5;
                motor.move(strength);
                for (uint8_t i = 0; i < 3; i++)
                {
                    motor.loopFOC();
                    delay(1);
                }
                motor.move(-strength);
                for (uint8_t i = 0; i < 3; i++)
                {
                    motor.loopFOC();
                    delay(1);
                }
                motor.move(0);
                motor.loopFOC();
                break;
            }
            case CommandType::RETURN_TO_ZERO:
            {
                // Move the knob the shortest distance necessary to put the buttons in their original locations
                // (so technically this doesn't actually zero the knob)

                // TODO: Keep this from accidentally activating freewheeling

                if (freewheeling_mode_active)
                {
                    log("!! ERROR! Tried to zero during freewheeling. There's no reason to do this. Halting. !!");
                    while (true)
                        delay(100);
                }

                float originalAngle = motor.shaftAngle();
                float angleOfNearestHomePosition = originalAngle;
                float physicalAngleWithoutTurns = fmod(angleOfNearestHomePosition, _2PI);

                snprintf(buf_, sizeof(buf_), "Current angle: %f", angleOfNearestHomePosition);
                log(buf_);
                snprintf(buf_, sizeof(buf_), "Current angle (mod 2pi): %f", physicalAngleWithoutTurns);
                log(buf_);

                float deadband = 0.05;

                if (fabsf(physicalAngleWithoutTurns) < deadband or (_2PI - fabsf(physicalAngleWithoutTurns) < deadband))
                {
                    // log("Close to zero already, not returning");
                }
                else
                {
                    log("Returning to zero");

                    // Figure out the shortest distance to move such that the knob is oriented to the original position
                    // (so buttons are in their original locations)
                    if (fabsf(physicalAngleWithoutTurns) > _PI)
                    {
                        if (angleOfNearestHomePosition < 0)
                            angleOfNearestHomePosition -= physicalAngleWithoutTurns + _2PI;
                        else
                            angleOfNearestHomePosition += _2PI - physicalAngleWithoutTurns;
                    }
                    else
                    {
                        if (angleOfNearestHomePosition < 0)
                            angleOfNearestHomePosition -= physicalAngleWithoutTurns;
                        else
                            angleOfNearestHomePosition -= physicalAngleWithoutTurns;
                    }

                    snprintf(buf_, sizeof(buf_), "Moving to angle: %f", angleOfNearestHomePosition);
                    log(buf_);

                    previousPangle = motor.P_angle.P;
                    previousDangle = motor.P_angle.D;
                    previousRamp = motor.PID_velocity.output_ramp;
                    // previousTf = motor.LPF_velocity.Tf;
                    previousP = motor.PID_velocity.P;
                    previousI = motor.PID_velocity.I;
                    previousD = motor.PID_velocity.D;

                    motor.P_angle.P = 25;
                    motor.P_angle.I = 1;
                    motor.P_angle.D = 0.01;
                    motor.PID_velocity.output_ramp = 2000;
                    motor.PID_velocity.P = 4;
                    motor.PID_velocity.I = 0;
                    motor.PID_velocity.D = 0.1;

                    // Give the motor a tiny nudge to unstick any cogging
                    motor.P_angle.reset();
                    motor.PID_velocity.reset();
                    motor.controller = MotionControlType::velocity_openloop;
                    for (int i = 0; i < 30; i++)
                    {
                        motor.move(originalAngle < angleOfNearestHomePosition ? 50 : -50);
                        motor.loopFOC();
                        delay(1);
                    }
                    motor.move(0);

                    motor.P_angle.reset();
                    // motor.PID_velocity.reset();

                    motor.controller = MotionControlType::angle;

                    float distanceToMove = fabsf(motor.shaftAngle() - angleOfNearestHomePosition);
                    int estimated_time_to_move = (int)lerp(distanceToMove, 0, _PI, 100, 400); // TODO: consolidate magic numbers

                    snprintf(buf_, sizeof(buf_), "Must move %0.2f rad - should take %i ms", distanceToMove, estimated_time_to_move);
                    log(buf_);

                    unsigned long start_time = millis();
                    while (millis() - start_time <= estimated_time_to_move && fabsf(motor.shaftAngle() - angleOfNearestHomePosition) > deadband)
                    {
                        // TODO: Abort if user is touching the knob's top

                        motor.move(angleOfNearestHomePosition);
                        motor.loopFOC();
                        delayMicroseconds(100); // Delay is required to make OpenRTOS work
                    }

                    unsigned long stability_start_time = 0;
                    for (int i = 0; i < 100; i++)
                    {
                        motor.move(angleOfNearestHomePosition);
                        motor.loopFOC();
                        delayMicroseconds(1);

                        if (motor.shaftVelocity() < 0.01)
                        {
                            if (stability_start_time == 0)
                                stability_start_time = millis();
                        }
                        else
                        {
                            stability_start_time = 0;
                        }

                        if (millis() - stability_start_time > 100 && stability_start_time > 0)
                        {
                            log("Knob is stable");
                            break;
                        }
                    }

                    snprintf(buf_, sizeof(buf_), "Zeroed in %i ms. Returning to torque control", millis() - start_time);
                    log(buf_);

                    motor.P_angle.P = previousPangle;
                    motor.P_angle.D = previousDangle;
                    motor.PID_velocity.output_ramp = previousRamp;
                    motor.PID_velocity.P = previousP;
                    motor.PID_velocity.I = previousI;
                    motor.PID_velocity.D = previousD;

                    motor.P_angle.reset();
                    motor.PID_velocity.reset();
                    motor.target = 0;

                    motor.controller = MotionControlType::torque;

                    if (xTimerStart(post_zero_lockout_timer_, 0) == pdPASS)
                        post_zero_lockout_enabled_ = true;
                    else
                        log("Something went really really bad");
                }

                break;
            }
            case CommandType::START_FREEWHEELING:
            {
                if (freewheeling_mode_active)
                {
                    log("! Redundant call to start freewheeling. Ignoring!");
                    break;
                }

                log("Starting freewheeling, switching to velocity control");

                previousPangle = motor.P_angle.P;
                previousDangle = motor.P_angle.D;
                previousRamp = motor.PID_velocity.output_ramp;
                previousTf = motor.LPF_velocity.Tf;
                previousP = motor.PID_velocity.P;
                previousI = motor.PID_velocity.I;
                previousD = motor.PID_velocity.D;

                // TODO: Verify these parameters
                // motor.P_angle.P = 30;
                // motor.PID_velocity.output_ramp = 2000;
                motor.LPF_velocity.Tf = 0.001;
                motor.PID_velocity.P = 0.1;
                motor.PID_velocity.I = 0.6;
                motor.PID_velocity.D = 0;

                motor.P_angle.reset();
                motor.PID_velocity.reset();

                motor.controller = MotionControlType::velocity;

                snprintf(buf_, sizeof(buf_), "Starting velocity: %f", motor.shaftVelocity());
                log(buf_);

                // motor.move(copysignf(40, motor.shaftVelocity())); // Preserve current direction but max out the speed
                motor.move(motor.shaftVelocity());

                freewheeling_mode_active = true;
                freewheeling_locked = true; // Defaults to true
                freewheel_last_speed_update_timestamp = 0;

                // The caller needs to supply a SmartKnobConfig - we'll use its "detent" params to determine when to send commands to Premiere.
                // We already have to do this to inject a config[] from interface_task.cpp, but maybe we'll want the ability
                // to select between a few different options instead of hardcoding in a fixed behavior. <-- Also centralizes the "magic numbers"
                setConfig(command.data.config);

                break;
            }
            case CommandType::STOP_FREEWHEELING:
            {
                if (!freewheeling_mode_active)
                {
                    log("! Redundant call to stop freewheeling. Ignoring!");
                    break;
                }

                log("Stopping freewheeling, returning to torque control");

                motor.move(0); // Stop the knob just to be sure. User should have already stopped the knob by hand.

                motor.P_angle.P = previousPangle;
                motor.P_angle.D = previousDangle;
                motor.PID_velocity.output_ramp = previousRamp;
                motor.LPF_velocity.Tf = previousTf;
                motor.PID_velocity.P = previousP;
                motor.PID_velocity.I = previousI;
                motor.PID_velocity.D = previousD;

                motor.P_angle.reset();
                motor.PID_velocity.reset();
                motor.target = 0;
                motor.controller = MotionControlType::torque;

                freewheeling_mode_active = false;

                // The caller needs to supply a SmartKnobConfig - we'll use its "detent" params to determine when to send commands to Premiere.
                // We already have to do this to inject a config[] from interface_task.cpp, but maybe we'll want the ability
                // to select between a few different options instead of hardcoding in a fixed behavior. <-- Also centralizes the "magic numbers"
                setConfig(command.data.config);

                break;
            }
            case CommandType::UNLOCK_FREEWHEELING:
                freewheeling_locked = false;
                break;
            case CommandType::LOCK_FREEWHEELING:
                freewheeling_locked = true;
                break;
            }
        }

        // If we are not moving and we're close to the center (but not exactly there), slowly adjust the centerpoint to match the current position
        idle_check_velocity_ewma = motor.shaft_velocity * IDLE_VELOCITY_EWMA_ALPHA + idle_check_velocity_ewma * (1 - IDLE_VELOCITY_EWMA_ALPHA);
        if (fabsf(idle_check_velocity_ewma) > IDLE_VELOCITY_RAD_PER_SEC)
        {
            last_idle_start = 0;
        }
        else
        {
            if (last_idle_start == 0)
            {
                last_idle_start = millis();
            }
        }
        if (last_idle_start > 0 && millis() - last_idle_start > IDLE_CORRECTION_DELAY_MILLIS && fabsf(motor.shaft_angle - current_detent_center) < IDLE_CORRECTION_MAX_ANGLE_RAD)
        {
            current_detent_center = motor.shaft_angle * IDLE_CORRECTION_RATE_ALPHA + current_detent_center * (1 - IDLE_CORRECTION_RATE_ALPHA);
        }

        // Check where we are relative to the current nearest detent; update our position if we've moved far enough to snap to another detent
        float angle_to_detent_center = motor.shaft_angle - current_detent_center;
#if SK_INVERT_ROTATION
        angle_to_detent_center = -motor.shaft_angle - current_detent_center;
#endif

        float snap_point_radians = config.position_width_radians * config.snap_point;
        float bias_radians = config.position_width_radians * config.snap_point_bias;
        float snap_point_radians_decrease = snap_point_radians + (current_position <= 0 ? bias_radians : -bias_radians);
        float snap_point_radians_increase = -snap_point_radians + (current_position >= 0 ? -bias_radians : bias_radians);

        int32_t num_positions = config.max_position - config.min_position + 1;
        if (angle_to_detent_center > snap_point_radians_decrease && (num_positions <= 0 || current_position > config.min_position))
        {
            current_detent_center += config.position_width_radians;
            angle_to_detent_center -= config.position_width_radians;
            current_position--;
        }
        else if (angle_to_detent_center < snap_point_radians_increase && (num_positions <= 0 || current_position < config.max_position))
        {
            current_detent_center -= config.position_width_radians;
            angle_to_detent_center += config.position_width_radians;
            current_position++;
        }

        latest_sub_position_unit = -angle_to_detent_center / config.position_width_radians;

        float dead_zone_adjustment = CLAMP(
            angle_to_detent_center,
            fmaxf(-config.position_width_radians * DEAD_ZONE_DETENT_PERCENT, -DEAD_ZONE_RAD),
            fminf(config.position_width_radians * DEAD_ZONE_DETENT_PERCENT, DEAD_ZONE_RAD));

        bool out_of_bounds = num_positions > 0 && ((angle_to_detent_center > 0 && current_position == config.min_position) || (angle_to_detent_center < 0 && current_position == config.max_position));
        motor.PID_velocity.limit = 10; // out_of_bounds ? 10 : 3;
        motor.PID_velocity.P = out_of_bounds ? config.endstop_strength_unit * 4 : config.detent_strength_unit * 4;

        // Apply motor torque based on our angle to the nearest detent (detent strength, etc is handled by the PID_velocity parameters)
        if (fabsf(motor.shaft_velocity) > 60)
        {
            if (!freewheeling_mode_active) // Can't apply torque while freewheeling
            {
                // Don't apply torque if velocity is too high (helps avoid positive feedback loop/runaway)
                motor.move(0);
            }
        }
        else
        {
            float input = -angle_to_detent_center + dead_zone_adjustment;
            if (!out_of_bounds && config.detent_positions_count > 0)
            {
                bool in_detent = false;
                for (uint8_t i = 0; i < config.detent_positions_count; i++)
                {
                    if (config.detent_positions[i] == current_position)
                    {
                        in_detent = true;
                        break;
                    }
                }
                if (!in_detent)
                {
                    input = 0;
                }
            }
            float torque = motor.PID_velocity(input);
#if SK_INVERT_ROTATION
            torque = -torque;
#endif
            if (!freewheeling_mode_active)
            {
                motor.move(torque);
            }
        }

        if (freewheeling_mode_active && !freewheeling_locked && (millis() - freewheel_last_speed_update_timestamp) >= 25) // TODO consolidate magic
        {
            snprintf(buf_, sizeof(buf_), "Velocity: %f   Target: %f", motor.shaft_velocity, motor.shaft_velocity_sp);
            log(buf_);

            // TODO: Freewheeling needs work. The simple way I'm debouncing touch input is too unresponsive to work here.
            // As a stopgap, unlocking freewheeling only allows speed to reduce

#define dampingFactor 0.99

            if (fabsf(motor.shaft_velocity) < fabsf(motor.shaft_velocity_sp))
                motor.move((motor.shaft_velocity_sp * (1.0 - dampingFactor)) + (motor.shaft_velocity * dampingFactor)); // While unlocked, user can ~~adjust~~ reduce speed by hand

            freewheel_last_speed_update_timestamp = millis();
        }

        // Publish current status to other registered tasks periodically
        if (millis() - last_publish > 5)
        {
            publish({.current_position = current_position,
                     .sub_position_unit = latest_sub_position_unit,
                     .has_config = true,
                     .config = config,
                     .current_velocity = motor.shaft_velocity,
                     .readings_are_untrustworthy = post_zero_lockout_enabled_});
            last_publish = millis();
        }

        delayMicroseconds(1000);
    }
}

void MotorTask::setConfig(const PB_SmartKnobConfig &config)
{
    Command command = {
        .command_type = CommandType::CONFIG,
        .data = {
            .config = config,
        }};
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::playHaptic(bool press)
{
    Command command = {
        .command_type = CommandType::HAPTIC,
        .data = {
            .haptic = {
                .press = press,
            },
        }};
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::postZeroLockoutTimerCallback(TimerHandle_t xTimer)
{
    log("Post-zero lockout released");
    post_zero_lockout_enabled_ = false;
}

void MotorTask::postZeroLockoutStaticTimerCallback(TimerHandle_t xTimer)
{
    // We're storing the ControlsTask pointer as the timer ID for convenience
    MotorTask *thisInstance = static_cast<MotorTask *>(pvTimerGetTimerID(xTimer));
    if (thisInstance != nullptr)
    {
        thisInstance->postZeroLockoutTimerCallback(xTimer);
    }
}

void MotorTask::returnToZero()
{
    Command command = {
        .command_type = CommandType::RETURN_TO_ZERO,
        .data = {
            .unused = 0,
        }};
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::startFreewheeling(PB_SmartKnobConfig &freewheelConfig)
{
    Command command = {
        .command_type = CommandType::START_FREEWHEELING,
        .data = {
            .config = freewheelConfig,
        }};
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::stopFreewheeling(PB_SmartKnobConfig &postFreewheelConfig)
{
    Command command = {
        .command_type = CommandType::STOP_FREEWHEELING,
        .data = {
            .config = postFreewheelConfig,
        }};
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::unlockFreewheeling()
{
    Command command = {
        .command_type = CommandType::UNLOCK_FREEWHEELING,
        .data = {
            .unused = 0,
        }};
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::lockFreewheeling()
{
    Command command = {
        .command_type = CommandType::LOCK_FREEWHEELING,
        .data = {
            .unused = 0,
        }};
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::runCalibration()
{
    Command command = {
        .command_type = CommandType::CALIBRATE,
        .data = {
            .unused = 0,
        }};
    xQueueSend(queue_, &command, portMAX_DELAY);
}

void MotorTask::addListener(QueueHandle_t queue)
{
    listeners_.push_back(queue);
}

void MotorTask::publish(const PB_SmartKnobState &state)
{
    for (auto listener : listeners_)
    {
        xQueueOverwrite(listener, &state);
    }
}

void MotorTask::calibrate()
{
    // SimpleFOC is supposed to be able to determine this automatically (if you omit params to initFOC), but
    // it seems to have a bug (or I've misconfigured it) that gets both the offset and direction very wrong!
    // So this value is based on experimentation.
    // TODO: dig into SimpleFOC calibration and find/fix the issue

    log("\n\n\nStarting calibration, please DO NOT TOUCH MOTOR until complete!");
    delay(1000);

    motor.controller = MotionControlType::angle_openloop;
    motor.pole_pairs = 1;
    motor.initFOC(0, Direction::CW);

    float a = 0;

    motor.voltage_limit = FOC_VOLTAGE_LIMIT;
    motor.move(a);

    // #### Determine direction motor rotates relative to angle sensor
    for (uint8_t i = 0; i < 200; i++)
    {
        encoder.update();
        motor.move(a);
        delay(1);
    }
    float start_sensor = encoder.getAngle();

    for (; a < 3 * _2PI; a += 0.01)
    {
        encoder.update();
        motor.move(a);
        delay(1);
    }

    for (uint8_t i = 0; i < 200; i++)
    {
        encoder.update();
        delay(1);
    }
    float end_sensor = encoder.getAngle();

    motor.voltage_limit = 0;
    motor.move(a);

    log("");

    float movement_angle = fabsf(end_sensor - start_sensor);
    if (movement_angle < radians(30) || movement_angle > radians(180))
    {
        snprintf(buf_, sizeof(buf_), "ERROR! Unexpected sensor change: start=%.2f end=%.2f", start_sensor, end_sensor);
        log(buf_);
        return;
    }

    log("Sensor measures positive for positive motor rotation:");
    if (end_sensor > start_sensor)
    {
        log("YES, Direction=CW");
        motor.initFOC(0, Direction::CW);
    }
    else
    {
        log("NO, Direction=CCW");
        motor.initFOC(0, Direction::CCW);
    }
    snprintf(buf_, sizeof(buf_), "  (start was %.1f, end was %.1f)", start_sensor, end_sensor);
    log(buf_);

    // #### Determine pole-pairs
    // Rotate 20 electrical revolutions and measure mechanical angle traveled, to calculate pole-pairs
    uint8_t electrical_revolutions = 20;
    snprintf(buf_, sizeof(buf_), "Going to measure %d electrical revolutions...", electrical_revolutions);
    log(buf_);
    motor.voltage_limit = FOC_VOLTAGE_LIMIT;
    motor.move(a);
    log("Going to electrical zero...");
    float destination = a + _2PI;
    for (; a < destination; a += 0.03)
    {
        encoder.update();
        motor.move(a);
        delay(1);
    }
    log("pause..."); // Let momentum settle...
    for (uint16_t i = 0; i < 1000; i++)
    {
        encoder.update();
        delay(1);
    }
    log("Measuring...");

    start_sensor = motor.sensor_direction * encoder.getAngle();
    destination = a + electrical_revolutions * _2PI;
    for (; a < destination; a += 0.03)
    {
        encoder.update();
        motor.move(a);
        delay(1);
    }
    for (uint16_t i = 0; i < 1000; i++)
    {
        encoder.update();
        motor.move(a);
        delay(1);
    }
    end_sensor = motor.sensor_direction * encoder.getAngle();
    motor.voltage_limit = 0;
    motor.move(a);

    if (fabsf(motor.shaft_angle - motor.target) > 1 * PI / 180)
    {
        log("ERROR: motor did not reach target!");
        while (1)
        {
        }
    }

    float electrical_per_mechanical = electrical_revolutions * _2PI / (end_sensor - start_sensor);
    snprintf(buf_, sizeof(buf_), "Electrical angle / mechanical angle (i.e. pole pairs) = %.2f", electrical_per_mechanical);
    log(buf_);

    if (electrical_per_mechanical < 3 || electrical_per_mechanical > 12)
    {
        snprintf(buf_, sizeof(buf_), "ERROR! Unexpected calculated pole pairs: %.2f", electrical_per_mechanical);
        log(buf_);
        return;
    }

    int measured_pole_pairs = (int)round(electrical_per_mechanical);
    snprintf(buf_, sizeof(buf_), "Pole pairs detected: %d. Overriding with 7", measured_pole_pairs);
    log(buf_);

    measured_pole_pairs = 7;

    delay(1000);

    // #### Determine mechanical offset to electrical zero
    // Measure mechanical angle at every electrical zero for several revolutions
    motor.voltage_limit = FOC_VOLTAGE_LIMIT;
    motor.move(a);
    float offset_x = 0;
    float offset_y = 0;
    float destination1 = (floor(a / _2PI) + measured_pole_pairs / 2.) * _2PI;
    float destination2 = (floor(a / _2PI)) * _2PI;
    for (; a < destination1; a += 0.4)
    {
        motor.move(a);
        delay(100);
        for (uint8_t i = 0; i < 100; i++)
        {
            encoder.update();
            delay(1);
        }
        float real_electrical_angle = _normalizeAngle(a);
        float measured_electrical_angle = _normalizeAngle((float)(motor.sensor_direction * measured_pole_pairs) * encoder.getMechanicalAngle() - 0);

        float offset_angle = measured_electrical_angle - real_electrical_angle;
        offset_x += cosf(offset_angle);
        offset_y += sinf(offset_angle);

        snprintf(buf_, sizeof(buf_), "%.2f, %.2f, %.2f", degrees(real_electrical_angle), degrees(measured_electrical_angle), degrees(_normalizeAngle(offset_angle)));
        log(buf_);
    }
    for (; a > destination2; a -= 0.4)
    {
        motor.move(a);
        delay(100);
        for (uint8_t i = 0; i < 100; i++)
        {
            encoder.update();
            delay(1);
        }
        float real_electrical_angle = _normalizeAngle(a);
        float measured_electrical_angle = _normalizeAngle((float)(motor.sensor_direction * measured_pole_pairs) * encoder.getMechanicalAngle() - 0);

        float offset_angle = measured_electrical_angle - real_electrical_angle;
        offset_x += cosf(offset_angle);
        offset_y += sinf(offset_angle);

        snprintf(buf_, sizeof(buf_), "%.2f, %.2f, %.2f", degrees(real_electrical_angle), degrees(measured_electrical_angle), degrees(_normalizeAngle(offset_angle)));
        log(buf_);
    }
    motor.voltage_limit = 0;
    motor.move(a);

    float avg_offset_angle = atan2f(offset_y, offset_x);

    // #### Apply settings
    motor.pole_pairs = measured_pole_pairs;
    motor.zero_electric_angle = avg_offset_angle + _3PI_2;
    motor.voltage_limit = FOC_VOLTAGE_LIMIT;
    motor.controller = MotionControlType::torque;

    log("");
    log("RESULTS:");
    snprintf(buf_, sizeof(buf_), "  ZERO_ELECTRICAL_OFFSET: %.2f", motor.zero_electric_angle);
    log(buf_);
    if (motor.sensor_direction == Direction::CW)
    {
        log("  FOC_DIRECTION: Direction::CW");
    }
    else
    {
        log("  FOC_DIRECTION: Direction::CCW");
    }
    snprintf(buf_, sizeof(buf_), "  MOTOR_POLE_PAIRS: %d", motor.pole_pairs);
    log(buf_);

    log("");
    log("Saving to persistent configuration...");
    PB_MotorCalibration calibration = {
        .calibrated = true,
        .zero_electrical_offset = motor.zero_electric_angle,
        .direction_cw = motor.sensor_direction == Direction::CW,
        .pole_pairs = motor.pole_pairs,
    };
    if (configuration_.setMotorCalibrationAndSave(calibration))
    {
        log("Success!");
    }
}

void MotorTask::checkSensorError()
{
#if SENSOR_TLV
    if (encoder.getAndClearError())
    {
        log("LOCKED!");
    }
#elif SENSOR_MT6701
    MT6701Error error = encoder.getAndClearError();
    if (error.error)
    {
        snprintf(buf_, sizeof(buf_), "CRC error. Received %d; calculated %d", error.received_crc, error.calculated_crc);
        log(buf_);
    }
#endif
}

void MotorTask::setLogger(Logger *logger)
{
    logger_ = logger;
}

void MotorTask::log(const char *msg)
{
    if (logger_ != nullptr)
    {
        logger_->log(msg);
    }
}
