#pragma once

#include <Arduino.h>
#include <vector>

#include <Keypad.h>
#include "USB.h"
#include "USBHIDKeyboard.h"
#include "USBHIDMouse.h"
#include <SimpleFOC.h>

#include "logger.h"
#include "task.h"
#include "motor_task.h"
#include "interface_task.h"
#include "serial/uart_stream.h"

#define KEYPAD_ROWS 7
#define KEYPAD_COLS 4

// This has to be global due to Arduino's bullshit interrupt binding
extern Encoder thumbwheel_;
void initializeThumbwheel();

// TODO: Get this out of here, and probably change its name
// Which job the knob is doing - affects physical control being emulated, as well as what it does
enum class KnobBehaviorMode
{
    NONE,           // Used to track grace period. Knob should never be in this state under any circumstances
    FRAME_STEPPING, // Fine w/ strong detents, for precisely moving between frames
    SCRUBBING,      // Medium w/ no detents, for zipping down the timeline
    TOUCH_COMMAND,  // Coarse w/ strong detents, for making adjustments
    // TODO: ^^ Handle touch commands w/ different haptic behaviors
    SHUTTLE,      // Spring-loaded w/ detents, for playing at various speeds
    FREEWHEELING, // Momentum mode
};

enum class KnobButtonLayer
{
    BASIC_FX,
    COLOR_1,
    COLOR_2,
    TIMELINE,
    ANIMATION,
    CROP,
    HOME
};

typedef struct _ControlsState
{
    // I don't have time to do this with a bitfield
    // 1 means key is depressed
    bool keys_pressed[28] = {false};

    bool thumbwheel_pressed;
    float thumbwheel_position; // Populated by OpenFOC's Encoder class. No idea why they picked float instead of long

    bool knob_button_is_currently_held; // Premature optimization is the root of all evil
    byte knob_button_currently_held_position;
    byte knob_button_currently_held_layer;

    bool knob_top_touched;    // Rim and knurled area - user is being delicate
    bool knob_bottom_touched; // Lower ring - user is really manhandling that knob

    // Lasts for one ControlsState object, cuz these are transitory press/release click events
    // Should these stick around until they're handled?
    bool touchscreen_button_was_just_clicked;
    byte touchscreen_button_just_clicked_position;
    byte touchscreen_button_just_clicked_row;   // 0 is the lower row, 1 is the upper, Ignore when Panel is 0
    byte touchscreen_button_just_clicked_panel; // Swipe left and right to access panels. 0 is shortcut bar, 1 is red, 2 is green, 3 is blue

    // TODO: For real deal w/ plugin, replace this with something more sophisticated.
    // This should be fine for the HID version, in which every command is a one-off
    int knob_delta;       // Clockwise = 1, ccw = -1, neither = 0
    bool knob_is_at_zero; // Used to send the Stop Shuttling command
    float knob_velocity;  // Shaft_velocity when the knob was last turned
} ControlsState;

// Polls human-interface controls that aren't the knob - keypad, encoder, and touchscreens
// TODO: Put the knob interpretation and HID output somewhere else
class ControlsTask : public Task<ControlsTask>
{
    friend class Task<ControlsTask>; // Allow base Task to invoke protected run()

public:
    ControlsTask(const uint8_t task_core, MotorTask &motor_task, InterfaceTask &interface_task);
    ~ControlsTask();

    void setLogger(Logger *logger);

    void handleState(const PB_SmartKnobState &state);

    void autoZeroTimerCallback(TimerHandle_t xTimer);
    static void autoZeroStaticTimerCallback(TimerHandle_t xTimer);

protected:
    void run();

private:
    MotorTask &motor_task_;
    InterfaceTask &interface_task_;

    Logger *logger_;
    void log(const char *msg);
    char buf_[128];

    KnobBehaviorMode knobBehavior = KnobBehaviorMode::FRAME_STEPPING;

    PB_SmartKnobState latest_knob_state_ = {};
    QueueHandle_t knob_state_queue_;

    TimerHandle_t auto_zero_timer_;
    bool auto_home_timer_expired_ = false;

    UartStream knob_;
    UartStream touchscreen_;

    const char keymap_[KEYPAD_ROWS][KEYPAD_COLS] = {
        /* Keys are in no particular order.
         * I just plugged the wires in at random
         * and figured it out later */
        {10, 5, 14, 22},
        {7, 9, 18, 17},
        {1, 13, 20, 16},
        {6, 12, 19, 21},
        {0, 8, 15, 23},
        {11, 4, 255, 255},
        {2, 3, 255, 255}};

    byte colPins_[KEYPAD_COLS] = {PIN_KEYPAD_COL_0, PIN_KEYPAD_COL_1, PIN_KEYPAD_COL_2, PIN_KEYPAD_COL_3};
    byte rowPins_[KEYPAD_ROWS] = {PIN_KEYPAD_ROW_0, PIN_KEYPAD_ROW_1, PIN_KEYPAD_ROW_2, PIN_KEYPAD_ROW_3, PIN_KEYPAD_ROW_4, PIN_KEYPAD_ROW_5, PIN_KEYPAD_ROW_6};

    Keypad kpd_ = Keypad(makeKeymap(keymap_), rowPins_, colPins_, KEYPAD_ROWS, KEYPAD_COLS);

    ControlsState last_controls_state_ = {};

    USBHIDKeyboard keyboard_out_;
    USBHIDMouse mouse_out_;

    /* Convenience functions to help send keystrokes */
    void holdCtrlAndPrint(char leChar);
    void holdAltAndPrint(char leChar);
    // This one isn't strictly necessary, cuz we can just type an upper-case letter, but it makes it more obvious
    void holdShiftAndPrint(char leChar);
    void holdCtrlShiftAndPrint(char leChar);
    void holdCtrlAltAndPrint(char leChar);
    void holdAltShiftAndPrint(char leChar);
    void holdCtrlAltShiftAndPrint(char leChar);
    void keyPrintSpecial(char leKey);
    void markerMacro(char letterPartOfTheHotkey);
};
