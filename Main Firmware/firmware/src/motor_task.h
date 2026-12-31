#pragma once

#include <Arduino.h>
#include <SimpleFOC.h>
#include <vector>

#include "configuration.h"
#include "logger.h"
#include "proto_gen/smartknob.pb.h"
#include "task.h"

enum class CommandType
{
    CALIBRATE,
    CONFIG,
    HAPTIC,
    RETURN_TO_ZERO,
    START_FREEWHEELING,
    STOP_FREEWHEELING,
    LOCK_FREEWHEELING,
    UNLOCK_FREEWHEELING,
};

struct HapticData
{
    bool press;
};

struct Command
{
    CommandType command_type;
    union CommandData
    {
        uint8_t unused;
        PB_SmartKnobConfig config;
        HapticData haptic;
    };
    CommandData data;
};

class MotorTask : public Task<MotorTask>
{
    friend class Task<MotorTask>; // Allow base Task to invoke protected run()

public:
    MotorTask(const uint8_t task_core, Configuration &configuration);
    ~MotorTask();

    void setConfig(const PB_SmartKnobConfig &config);
    void playHaptic(bool press);
    void returnToZero();
    void startFreewheeling(PB_SmartKnobConfig &freewheelConfig);    // This class doesn't have access to the configs in interface_task
    void stopFreewheeling(PB_SmartKnobConfig &postFreewheelConfig); // Makes sure none of the freewheeling params bleed over into whatever's next
    void unlockFreewheeling();
    void lockFreewheeling();
    void runCalibration();

    void addListener(QueueHandle_t queue);
    void setLogger(Logger *logger);

    void postZeroLockoutTimerCallback(TimerHandle_t xTimer);
    static void postZeroLockoutStaticTimerCallback(TimerHandle_t xTimer);

protected:
    void run();

private:
    Configuration &configuration_;
    QueueHandle_t queue_;
    Logger *logger_;
    std::vector<QueueHandle_t> listeners_;
    char buf_[72];

    TimerHandle_t post_zero_lockout_timer_;
    bool post_zero_lockout_enabled_ = false;

    // BLDC motor & driver instance
    BLDCMotor motor = BLDCMotor(1);
    BLDCDriver6PWM driver = BLDCDriver6PWM(PIN_UH, PIN_UL, PIN_VH, PIN_VL, PIN_WH, PIN_WL);

    void publish(const PB_SmartKnobState &state);
    void calibrate();
    void checkSensorError();
    void log(const char *msg);
};
