#pragma once

#include <AceButton.h>
#include <Arduino.h>

#include "configuration.h"
#include "display_task.h"
#include "logger.h"
#include "motor_task.h"
#include "serial/serial_protocol_plaintext.h"
#include "serial/serial_protocol_protobuf.h"
#include "serial/uart_stream.h"
#include "task.h"

#ifndef SK_FORCE_UART_STREAM
#define SK_FORCE_UART_STREAM 1
#endif

enum class HAPTIC_CONFIGURATIONS
{
    FREEWHEELING,
    BOUNDED_0_10_CONFIG,
    MULTI_REV,
    TOGGLE,
    SPRING_LOADED,
    FINE_NO_DETENTS,
    FINE_WITH_DETENTS,
    COARSE_STRONG_DETENTS,
    COARSE_WEAK_DETENTS,
    MAGNETIC_DETENTS,
    SHUTTLE,
    SUPER_FINE_FREEWHEELING,
};

class InterfaceTask : public Task<InterfaceTask>, public Logger
{
    friend class Task<InterfaceTask>; // Allow base Task to invoke protected run()

public:
    InterfaceTask(const uint8_t task_core, MotorTask &motor_task, DisplayTask *display_task);
    virtual ~InterfaceTask();

    void log(const char *msg) override;
    void setConfiguration(Configuration *configuration);
    PB_SmartKnobConfig &getHardcodedSmartKnobConfig(HAPTIC_CONFIGURATIONS haptic_configuration);
    void applyHapticConfiguration(HAPTIC_CONFIGURATIONS haptic_configuration);
    void applyHapticConfiguration(PB_SmartKnobConfig &config, bool from_remote);

protected:
    void run();

private:
#if defined(CONFIG_IDF_TARGET_ESP32S3) && !SK_FORCE_UART_STREAM
    HWCDC stream_;
#else
    UartStream stream_;
#endif
    MotorTask &motor_task_;
    DisplayTask *display_task_;
    char buf_[128];

    SemaphoreHandle_t mutex_;
    Configuration *configuration_ = nullptr; // protected by mutex_

    PB_PersistentConfiguration configuration_value_;
    bool configuration_loaded_ = false;

    uint8_t strain_calibration_step_ = 0;
    int32_t strain_reading_ = 0;

    SerialProtocol *current_protocol_ = nullptr;
    bool remote_controlled_ = false;
    int current_config_ = 6;
    uint8_t press_count_ = 1;

    PB_SmartKnobState latest_state_ = {};
    PB_SmartKnobConfig latest_config_ = {};

    QueueHandle_t log_queue_;
    QueueHandle_t knob_state_queue_;
    SerialProtocolPlaintext plaintext_protocol_;
    SerialProtocolProtobuf proto_protocol_;

    void changeConfig(bool next);
    void updateHardware();
    void publishState();
};
