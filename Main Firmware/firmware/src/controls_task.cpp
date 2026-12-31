#include "util.h"
#include "controls_task.h"
#include <SimpleFOC.h>

Encoder thumbwheel_ = Encoder((uint8_t)PIN_ENCODER_A, (uint8_t)PIN_ENCODER_B, 24);

void onA()
{
    thumbwheel_.handleA();
}

void onB()
{
    thumbwheel_.handleB();
}

void initializeThumbwheel()
{
    thumbwheel_.quadrature = Quadrature::ON;
    thumbwheel_.pullup = Pullup::USE_INTERN;
    thumbwheel_.enableInterrupts(onA, onB);
    thumbwheel_.init();
}

ControlsTask::ControlsTask(const uint8_t task_core, MotorTask &motor_task, InterfaceTask &interface_task) : Task("Controls", 4000, 1, task_core), motor_task_(motor_task), interface_task_(interface_task), knob_(UART_NUM_1, PIN_KNOB_RX, PIN_KNOB_TX, 115200), touchscreen_(UART_NUM_2, PIN_TOUCHSCREEN_RX, PIN_TOUCHSCREEN_TX, 115200)
{
    // queue_ = xQueueCreate(5, sizeof(Command));
    // assert(queue_ != NULL);

    knob_state_queue_ = xQueueCreate(1, sizeof(PB_SmartKnobState));
    assert(knob_state_queue_ != NULL);
}

ControlsTask::~ControlsTask() {}

void ControlsTask::autoZeroTimerCallback(TimerHandle_t xTimer)
{
    motor_task_.returnToZero();
    auto_home_timer_expired_ = true;
}

void ControlsTask::autoZeroStaticTimerCallback(TimerHandle_t xTimer)
{
    // We're storing the ControlsTask pointer as the timer ID for convenience
    ControlsTask *thisInstance = static_cast<ControlsTask *>(pvTimerGetTimerID(xTimer));
    if (thisInstance != nullptr)
    {
        thisInstance->autoZeroTimerCallback(xTimer);
    }
}

void ControlsTask::run()
{
    // TODO: Add sleep mode to prevent burn-in and let motor cool

    // These represent millis() when various parameters last changed.
    // Helps stabilize state transitions
    uint32_t knob_top_touch_change_timestamp;
    uint32_t knob_bottom_touch_change_timestamp;

    pinMode(PIN_ENCODER_CLICK, INPUT_PULLUP);

    knob_.begin();
    while (knob_.available())
        knob_.read();

    touchscreen_.begin();
    while (touchscreen_.available())
        touchscreen_.read();

    keyboard_out_.begin();
    mouse_out_.begin();
    USB.begin();

    // while (!USB)
    //     delay(100);

    motor_task_.addListener(knob_state_queue_);

    auto_zero_timer_ = xTimerCreate("Knob auto zero", pdMS_TO_TICKS(300), pdFALSE, this, ControlsTask::autoZeroStaticTimerCallback);

    bool shiftKeyHeld = false;
    bool ctrlKeyHeld = false;
    bool altKeyHeld = false;
    bool shuttleStopHotkeySentAfterShuttleStopped = true; // Keeps knob from sending redundant "shuttle stop" keys when between knob reports

    // Already done in interface_task
    // interface_task_.applyHapticConfiguration(HAPTIC_CONFIGURATIONS::FINE_WITH_DETENTS);

    // For stability, most knob-behavior changes must remain in the state for a bit before they take effect
    unsigned long knob_behavior_change_grace_period_start_time = 0;
    KnobBehaviorMode knob_behavior_waiting_for_grace_period = KnobBehaviorMode::NONE;

// TODO: Put this in the magic-number storage system, and set different ones per behavior transition
#define GRACE_PERIOD_MS 50

    while (1)
    {
        ControlsState current_controls_state = {};

        if (digitalRead(PIN_ENCODER_CLICK) == LOW)
        {
            current_controls_state.thumbwheel_pressed = true;

            if (!last_controls_state_.thumbwheel_pressed)
            {
                log("Encoder clicked");
            }
        }

        // Assume no key's state changed
        for (int i = 0; i < 28; i++)
            current_controls_state.keys_pressed[i] = last_controls_state_.keys_pressed[i];
        // ...then see how true that is

        if (kpd_.getKeys())
        {
            for (int i = 0; i < LIST_MAX; i++) // ONLY TEN ACTIVE KEYS ARE TRACKED
            {
                if (kpd_.key[i].stateChanged) // Only find keys that have changed state
                {
                    if (kpd_.key[i].kchar < 255)
                    {
                        switch (kpd_.key[i].kstate)
                        { // Report active key state : IDLE, PRESSED, HOLD, or RELEASED
                        case PRESSED:
                            snprintf(buf_, sizeof(buf_), "Key %i PRESSED", kpd_.key[i].kchar);
                            log(buf_);
                            current_controls_state.keys_pressed[kpd_.key[i].kchar] = true;
                            break;

                        case RELEASED:
                            snprintf(buf_, sizeof(buf_), "Key %i RELEASED", kpd_.key[i].kchar);
                            log(buf_);
                            current_controls_state.keys_pressed[kpd_.key[i].kchar] = false;
                            break;

                        default:
                            break;
                        }
                    }
                }
            }
        }

        float thumbwheel_reading = thumbwheel_.getAngle(); // Don't immediately update the controls_state - wait til it's changed enough

        // if (thumbwheel_reading != last_controls_state_.thumbwheel_position)
        // {
        //     snprintf(buf_, sizeof(buf_), "TW reading: %.2f, Last state: %.2f", thumbwheel_reading, last_controls_state_.thumbwheel_position);
        //     log(buf_);
        // }

        if (fabsf(thumbwheel_reading - last_controls_state_.thumbwheel_position) >= 0.12)
        {
            // Thumbwheel has turned enough to register a detent.
            // Remember, it's a quadrature encoder and changes multiple times per detent
            current_controls_state.thumbwheel_position = thumbwheel_reading;

            if (current_controls_state.thumbwheel_position > last_controls_state_.thumbwheel_position)
            {
                log("Thumbwheel down");
                motor_task_.playHaptic(true);
                motor_task_.playHaptic(false);
            }
            else if (current_controls_state.thumbwheel_position < last_controls_state_.thumbwheel_position)
            {
                log("Thumbwheel up");
                motor_task_.playHaptic(false);
                motor_task_.playHaptic(true);
            }
        }
        else
            current_controls_state.thumbwheel_position = last_controls_state_.thumbwheel_position;

        // Knob continues being held/pressed until explicitly released
        // Watch out for dropped states! Maybe I should repeat the transmissions...
        current_controls_state.knob_top_touched = last_controls_state_.knob_top_touched;
        current_controls_state.knob_bottom_touched = last_controls_state_.knob_bottom_touched;
        current_controls_state.knob_button_is_currently_held = last_controls_state_.knob_button_is_currently_held;
        current_controls_state.knob_button_currently_held_layer = last_controls_state_.knob_button_currently_held_layer;
        current_controls_state.knob_button_currently_held_position = last_controls_state_.knob_button_currently_held_position;
        // This can be overwritten by an incoming transmission, but that's fine.
        // We won't get a transmission every cycle.

        while (knob_.available())
        {
            char c = knob_.read();
            byte screen = 255;
            byte position = 255;

            switch (c)
            {
            case 'g':
                log("Knob grabbed high");

                if (!last_controls_state_.knob_top_touched)
                {
                    knob_top_touch_change_timestamp = millis();
                }

                current_controls_state.knob_top_touched = true;
                break;

            case 'd':
                log("Knob released high");

                if (last_controls_state_.knob_top_touched)
                {
                    knob_top_touch_change_timestamp = millis();
                }

                current_controls_state.knob_top_touched = false;
                break;

            case 'G':
                log("Knob grabbed low");

                if (!last_controls_state_.knob_bottom_touched)
                {
                    knob_bottom_touch_change_timestamp = millis();
                }

                current_controls_state.knob_bottom_touched = true;
                break;

            case 'D':
                log("Knob released low");

                if (last_controls_state_.knob_bottom_touched)
                {
                    knob_bottom_touch_change_timestamp = millis();
                }

                current_controls_state.knob_bottom_touched = false;
                break;

            case 'P':
                // TODO: Receive entire line before parsing
                screen = knob_.read() - '0'; // Filthy ASCII offset hack beloved by noobs
                position = knob_.read() - '0';

                if (screen == 7) // This is a placeholder for all nav buttons
                {
                    log("Holding a nav button! Should we zero?");

                    if (fabsf(latest_knob_state_.current_position) <= 0.02) // TODO deal with magic numbers
                        log("Nah, close enough");
                    else
                    {
                        log("Yes. Do it.");
                        motor_task_.returnToZero();
                    }
                }
                else
                {
                    motor_task_.playHaptic(true);
                    snprintf(buf_, sizeof(buf_), "Holding knob button %d of screen %d", position, screen);
                    log(buf_);
                    current_controls_state.knob_button_is_currently_held = true;
                    current_controls_state.knob_button_currently_held_layer = screen;
                    current_controls_state.knob_button_currently_held_position = position;
                }
                break;

            case 'R':
                //  Button ID isn't sent on release - already thought of taht
                log("Knob button released");
                // motor_task_.playHaptic(false);
                current_controls_state.knob_button_is_currently_held = false;
                current_controls_state.knob_button_currently_held_layer = 0;
                current_controls_state.knob_button_currently_held_position = 0;
                break;

            default:
                // Don't log these, most are newlines and cr's
                break;
            }
        }

        // Handle touch panel input. It only uses the Button Press opcode
        while (touchscreen_.available())
        {
            char c = touchscreen_.read();
            if (c == 'B') // Button press
            {
                // TODO: Receive entire line before parsing
                byte screen = touchscreen_.read() - '0';
                byte row = touchscreen_.read() - '0';
                byte position = touchscreen_.read() - '0';
                snprintf(buf_, sizeof(buf_), "Touched screen %d, row %d, position %d", screen, row, position);
                log(buf_);

                current_controls_state.touchscreen_button_was_just_clicked = true;
                current_controls_state.touchscreen_button_just_clicked_panel = screen;
                current_controls_state.touchscreen_button_just_clicked_row = row;
                current_controls_state.touchscreen_button_just_clicked_position = position;

                motor_task_.playHaptic(true);
                motor_task_.playHaptic(false);
            }
        }

        // Handle periodic updates from the knob
        // TODO: Put this somewhere else

        PB_SmartKnobState knob_state;

        if (xQueueReceive(knob_state_queue_, &knob_state, 0) == pdTRUE)
        {
            if (latest_knob_state_.current_position != knob_state.current_position)
            {
                // Until we have a control surface plugin, we'll ignore the amount of turn and just use the direction.
                // We're limited on how frequently we can send keystrokes.
                if (latest_knob_state_.current_position > knob_state.current_position)
                {
                    // TODO: Log levels?
                    // log("Turned knob clockwise");
                    current_controls_state.knob_delta = -1;
                }
                else
                {
                    // log("Turned knob counterclockwise");
                    current_controls_state.knob_delta = 1;
                }
            }

            // This seems sloppy and redundant. Should I just use knob_state to figure out the keystrokes,
            // or does it need to be here to sync or something?
            if (latest_knob_state_.current_position == 0)
                current_controls_state.knob_is_at_zero = true;

            current_controls_state.knob_velocity = knob_state.current_velocity;
            latest_knob_state_ = knob_state;
        }
        else
            current_controls_state.knob_velocity = last_controls_state_.knob_velocity;

        // While freewheeling, ignore all knob touch sensors, so user can adjust the speed.
        // Exit flywheeling exclusively by halting the knob by hand.
        if (knobBehavior == KnobBehaviorMode::FREEWHEELING)
        {
            bool switchedDirection = false;

            if (last_controls_state_.knob_velocity > 0 && current_controls_state.knob_velocity < 0)
                switchedDirection = true;
            else if (last_controls_state_.knob_velocity < 0 && current_controls_state.knob_velocity > 0)
                switchedDirection = true;

            if (switchedDirection || fabsf(current_controls_state.knob_velocity) <= 3) // TODO: Move magic number somewhere more prominent
            {
                snprintf(buf_, sizeof(buf_), "current v: %.2f, last v: %.2f. Switched? %u", current_controls_state.knob_velocity, last_controls_state_.knob_velocity, switchedDirection);
                log(buf_);

                if (knob_behavior_waiting_for_grace_period != KnobBehaviorMode::FRAME_STEPPING && !switchedDirection)
                {
                    knob_behavior_waiting_for_grace_period = KnobBehaviorMode::FRAME_STEPPING;
                    knob_behavior_change_grace_period_start_time = millis();
                }
                else if (switchedDirection || millis() - knob_behavior_change_grace_period_start_time >= GRACE_PERIOD_MS)
                {
                    log("Knob stopped. Switching from freewheeling to stepping.");
                    knobBehavior = KnobBehaviorMode::FRAME_STEPPING;
                    motor_task_.stopFreewheeling(interface_task_.getHardcodedSmartKnobConfig(HAPTIC_CONFIGURATIONS::FINE_WITH_DETENTS)); // Does this need to block?

                    for (int i = 0; i < 3; i++)
                    {
                        if (i == 0)
                            delay(50);
                        motor_task_.playHaptic(true);
                        delay(10);
                        motor_task_.playHaptic(false);
                    }
                }
            }
            else
            {
                knob_behavior_waiting_for_grace_period = KnobBehaviorMode::NONE;

                if ((current_controls_state.knob_top_touched || current_controls_state.knob_bottom_touched) &&
                    !last_controls_state_.knob_top_touched && !last_controls_state_.knob_bottom_touched)
                {
                    log("Touched knob while freewheeling - unlocking");
                    // TODO: Make "friction" slow knob by a fixed amount - this doesn't seem to be working
                    motor_task_.unlockFreewheeling();
                }
                else if (!current_controls_state.knob_top_touched && !current_controls_state.knob_bottom_touched &&
                         (last_controls_state_.knob_top_touched || last_controls_state_.knob_bottom_touched))
                {
                    // TODO: Improve touch debouncing so it plays nice with touch state transitions
                    log("Released knob while freewheeling - locking");
                    motor_task_.lockFreewheeling();
                }
            }
        }
        else
        {
            // If not freewheeling, top priority is shuttling, cuz you're smooshing your whole hand all over the knob
            if (current_controls_state.knob_bottom_touched)
            {
                if (knobBehavior != KnobBehaviorMode::SHUTTLE)
                {
                    // TODO: Entering shuttle mode should set the current knob position to zero
                    // As it stands, entering shuttle mode while knob is turned can allow shuttle to move at ludicrous speeds,
                    // because it uses deltas instead of actual position.

                    log("Knob is getting grabbed. Switching to shuttle");
                    knobBehavior = KnobBehaviorMode::SHUTTLE;
                    interface_task_.applyHapticConfiguration(HAPTIC_CONFIGURATIONS::SHUTTLE);
                    shuttleStopHotkeySentAfterShuttleStopped = false;
                }
            }
            else
            {
                if (knobBehavior == KnobBehaviorMode::SHUTTLE)
                {
                    // TODO: Prevent inertia imparted by releasing knob fast so it snaps back, from triggering Freewheeling mode. Maybe a simple lockout?
                    if (shuttleStopHotkeySentAfterShuttleStopped) // Shuttle maintains playback speed when released. Only change modes when it's at zero.
                    {
                        log("Knob released at zero. Returning to frame stepping");
                        knobBehavior = KnobBehaviorMode::FRAME_STEPPING;
                        interface_task_.applyHapticConfiguration(HAPTIC_CONFIGURATIONS::FINE_WITH_DETENTS);
                    }
                }
                else if (current_controls_state.knob_button_is_currently_held)
                {
                    if (knobBehavior != KnobBehaviorMode::TOUCH_COMMAND)
                    {
                        // TODO: When knob is off-center, rotate touch commands as if knob already homed. If user is invoking them, they're not looking at the icons.
                        log("Knob button is now held. Switching to touch command");
                        knobBehavior = KnobBehaviorMode::TOUCH_COMMAND;
                        interface_task_.applyHapticConfiguration(HAPTIC_CONFIGURATIONS::COARSE_WEAK_DETENTS);
                    }
                }
                else
                {
                    if (knobBehavior == KnobBehaviorMode::TOUCH_COMMAND)
                    {
                        // TODO: Handle touch button scrubbing --> freewheeling transition
                        log("Knob button no longer held, zeroing and switching to frame stepping");
                        motor_task_.returnToZero();
                        delay(300); // Not sure if this is the best way to do this. Maybe do a blocking return-to-zero?
                        knobBehavior = KnobBehaviorMode::FRAME_STEPPING;
                        interface_task_.applyHapticConfiguration(HAPTIC_CONFIGURATIONS::FINE_WITH_DETENTS);
                    }
                    else if (fabsf(current_controls_state.knob_velocity) >= 8) // TODO Need to adjust this after adding grace period
                    {                                                          // TODO move this magic number somewhere easier to find
                        if (knobBehavior != KnobBehaviorMode::SCRUBBING)
                        {
                            log("Gotta go fast. Switching to scrubbing");
                            knobBehavior = KnobBehaviorMode::SCRUBBING;
                            interface_task_.applyHapticConfiguration(HAPTIC_CONFIGURATIONS::FREEWHEELING);
                        }
                    }
                    else
                    {
                        if (knobBehavior == KnobBehaviorMode::SCRUBBING)
                        {
                            // The deadband between step --> scrub and scrub --> step is important!
                            // The hysteresis prevents weird behavior on the borderline.
                            if (fabsf(current_controls_state.knob_velocity) < 7) // TODO: Move magic numbers
                            {
                                log("Slowed down, switching to frame stepping");
                                knobBehavior = KnobBehaviorMode::FRAME_STEPPING;
                                interface_task_.applyHapticConfiguration(HAPTIC_CONFIGURATIONS::FINE_WITH_DETENTS);
                                // TODO: Consolidate the links between behaviors and haptic configs
                            }
                        }
                        else if (knobBehavior != KnobBehaviorMode::FRAME_STEPPING)
                        {
                            log("Nothing else to do, back to frame stepping");
                            knobBehavior = KnobBehaviorMode::FRAME_STEPPING;
                            interface_task_.applyHapticConfiguration(HAPTIC_CONFIGURATIONS::FINE_WITH_DETENTS);
                        }
                    }
                }
            }
        }

        // TODO: Add a grace period between state transitions (especially scrubbing --> stepping)
        // (reversing direction momentarily drops from scrubbing to stepping)

        if (knobBehavior == KnobBehaviorMode::FRAME_STEPPING || knobBehavior == KnobBehaviorMode::SCRUBBING)
        {
            if (current_controls_state.knob_top_touched)
            {
                if (xTimerStop(auto_zero_timer_, 0) != pdPASS)
                    log("Something went really REALLY REEEEALLY bad");

                auto_home_timer_expired_ = false;
            }
            else
            {
                if (millis() - knob_top_touch_change_timestamp > 50 && fabsf(current_controls_state.knob_velocity) >= 15) // TODO: Consolidate magic numbers
                {
                    log("Released knob while it's really hauling ass. Switching to freewheeling");
                    knobBehavior = KnobBehaviorMode::FREEWHEELING;
                    motor_task_.startFreewheeling(interface_task_.getHardcodedSmartKnobConfig(HAPTIC_CONFIGURATIONS::SUPER_FINE_FREEWHEELING)); // Does this need to block?
                }
                else
                {
                    // Reset position of knob if it's been left alone for a while,
                    // so it's oriented to use touch commands eyes-free.
                    // This timer is disabled whenever knob is touched or its state changes.
                    if (!auto_home_timer_expired_ && xTimerIsTimerActive(auto_zero_timer_) == pdFALSE)
                    {
                        log("Starting auto-zero timer");
                        // Should this be xTimerReset?
                        if (xTimerStart(auto_zero_timer_, 0) != pdPASS)
                            log("Something went really bad");
                    }
                }
            }
        }
        else
        {
            if (xTimerStop(auto_zero_timer_, 0) != pdPASS)
                log("Something went really REALLY bad");

            auto_home_timer_expired_ = false;
        }

        // Espressif's USBHIDKeyboard library only supports six-key rollover! (Plus modifiers, they're free)
        // Remember that the modifiers will fuck with each other. Maybe we should use a queue to send them one by one?

        // Don't waste time building a keymap or macro system or whatever. Gotta go fast.

        // Modifiers would interfere with hotkeys, so if any of them are in effect, skip everything else.
        // Don't waste time working around this limitation - the control surface plugin will void it

        // The pressRaw is a workaround for a bug that I thought had been fixed years ago
        // (ESP doesn't send a key report that's all modifiers)
        // Note that HID_KEY_ALT_LEFT is not the same as KEY_LEFT_ALT and vice versa

        if (current_controls_state.keys_pressed[15] && !altKeyHeld)
        {
            keyboard_out_.pressRaw(HID_KEY_ALT_LEFT);
            altKeyHeld = true;
        }
        else if (!current_controls_state.keys_pressed[15] && altKeyHeld)
        {
            keyboard_out_.releaseRaw(HID_KEY_ALT_LEFT);
            altKeyHeld = false;
        }

        if (current_controls_state.keys_pressed[19] && !ctrlKeyHeld)
        {
            keyboard_out_.pressRaw(HID_KEY_CONTROL_LEFT);
            ctrlKeyHeld = true;
        }
        else if (!current_controls_state.keys_pressed[19] && ctrlKeyHeld)
        {
            keyboard_out_.releaseRaw(HID_KEY_CONTROL_LEFT);
            ctrlKeyHeld = false;
        }

        bool fnLayer = false;

        // These are SHIFT keys. When held, other non-modifier keys invoke their alternate functions.
        // If none of those keys are also held, OR if a modifier key is also held, it acts like a keyboard's Shift key.
        if (current_controls_state.keys_pressed[20] || current_controls_state.keys_pressed[21])
        {
            if ((altKeyHeld || ctrlKeyHeld))
            {
                // Layer Shift key always acts as a keyboard Shift key if another modifier key is pressed
                if (!shiftKeyHeld)
                {
                    keyboard_out_.pressRaw(HID_KEY_SHIFT_LEFT);
                    shiftKeyHeld = true;
                }
            }
            else
            {
                if (current_controls_state.knob_button_is_currently_held ||
                    current_controls_state.thumbwheel_position != last_controls_state_.thumbwheel_position ||
                    current_controls_state.thumbwheel_pressed)
                    fnLayer = true;

                // Figure out if a non-modifier key is being held too
                for (int i = 0; i < 24; i++)
                {
                    if (fnLayer)
                        break;

                    // These are modifier keys - not relevant
                    if (i == 15 || i == 19 || i == 20 || i == 21)
                        continue;

                    if (current_controls_state.keys_pressed[i])
                        fnLayer = true;
                }

                if (fnLayer)
                {
                    // Shift key is acting like a layer shift - it can't also act as a keyboard Shift.
                    if (shiftKeyHeld)
                    {
                        keyboard_out_.releaseRaw(HID_KEY_SHIFT_LEFT);
                        shiftKeyHeld = false;
                    }
                }
                else
                {
                    // Only the Shift key (and maybe some modifiers) are pressed.
                    // Make it act like a Shift key.

                    if (!shiftKeyHeld)
                    {
                        keyboard_out_.pressRaw(HID_KEY_SHIFT_LEFT);
                        shiftKeyHeld = true;
                    }
                }
            }
        }
        else
        {
            if (shiftKeyHeld)
            {
                keyboard_out_.releaseRaw(HID_KEY_SHIFT_LEFT);
                shiftKeyHeld = false;
            }
        }

        // If a modifier key is held, do not interpret any other controls, including panel + knob.
        // (It'll screw with the hotkeys)
        // TODO: Lock panel and knob touchscreen when a modifier key is down?
        // TODO: Lock keys when shuttling? Lock keys when freewheeling?
        // TODO: Track shuttling separately so it can be applied when modifier key is released?
        if (!shiftKeyHeld && !ctrlKeyHeld && !altKeyHeld)
        {
            fnLayer = current_controls_state.keys_pressed[20] || current_controls_state.keys_pressed[21];

            /* Handle non-modifier mechanical keys */
            if (current_controls_state.keys_pressed[0] && !last_controls_state_.keys_pressed[0])
            {
                if (fnLayer)
                {
                    // Add Orange marker (Custom keybind)
                    markerMacro('5');
                }
                else
                {
                    // Add Red marker (Custom Keybind)
                    markerMacro('2');
                }
            }

            if (current_controls_state.keys_pressed[1] && !last_controls_state_.keys_pressed[1])
            {
                if (fnLayer)
                {
                    // Add White marker (custom keybind)
                    markerMacro('6');
                }
                else
                {
                    // Add Green marker (custom keybind)
                    markerMacro('3');
                }
            }

            if (current_controls_state.keys_pressed[2] && !last_controls_state_.keys_pressed[2])
            {
                if (fnLayer)
                {
                    // Add Teal marker (custom keybind)
                    markerMacro('7');
                }
                else
                {
                    // Add Blue marker (custom keybind)
                    markerMacro('4');
                }
            }

            if (current_controls_state.keys_pressed[3] && !last_controls_state_.keys_pressed[3])
            {
                if (fnLayer)
                {
                    // Clear
                    keyPrintSpecial(KEY_DELETE);
                }
                else
                {
                    // Ripple delete
                    holdShiftAndPrint(KEY_DELETE);
                }
            }

            if (current_controls_state.keys_pressed[4] && !last_controls_state_.keys_pressed[4])
            {
                if (fnLayer)
                {
                    // Trim prev edit to playhead (no ripple)
                    holdCtrlAltAndPrint('q');
                }
                else
                {
                    // Ripple trim previous edit to playhead
                    keyboard_out_.print('q');
                }
            }

            if (current_controls_state.keys_pressed[5] && !last_controls_state_.keys_pressed[5])
            {
                if (fnLayer)
                {
                    // Trim next edit to playhead (no ripple)
                    holdCtrlAltAndPrint('w');
                }
                else
                {
                    // Ripple trim next edit to playhead
                    keyboard_out_.print('w');
                }
            }

            if (current_controls_state.keys_pressed[6] && !last_controls_state_.keys_pressed[6])
            {
                if (fnLayer)
                {
                    // Redo
                    holdCtrlShiftAndPrint('z');
                }
                else
                {
                    // Undo
                    holdCtrlAndPrint('z');
                }
            }

            if (current_controls_state.keys_pressed[7] && !last_controls_state_.keys_pressed[7])
            {
                if (fnLayer)
                {
                    // Markers panel (custom keybind)
                    holdShiftAndPrint('/');
                }
                else
                {
                    // Clear Selected marker
                    holdCtrlAltAndPrint('m');
                }
            }

            if (current_controls_state.keys_pressed[8] && !last_controls_state_.keys_pressed[8])
            {
                if (fnLayer)
                {
                    // Trim previous edit to playhead
                    holdCtrlAltAndPrint('q');
                }
                else
                {
                    // Extend previous edit to playhead
                    holdShiftAndPrint('q');
                }
            }

            if (current_controls_state.keys_pressed[9] && !last_controls_state_.keys_pressed[9])
            {
                if (fnLayer)
                {
                    // Trim next edit to playhead
                    holdCtrlAltAndPrint('w');
                }
                else
                {
                    // Extend next edit to playhead
                    holdShiftAndPrint('w');
                }
            }

            if (current_controls_state.keys_pressed[10] && !last_controls_state_.keys_pressed[10])
            {
                if (fnLayer)
                {
                    // Slip tool
                    keyboard_out_.print('y');
                }
                else
                {
                    // Rate Stretch tool
                    keyboard_out_.print('r');
                }
            }

            if (current_controls_state.keys_pressed[11] && !last_controls_state_.keys_pressed[11])
            {
                if (fnLayer)
                {
                    // Track select forward tool
                    keyboard_out_.print('a');
                }
                else
                {
                    // Selection tool
                    keyboard_out_.print('v');
                }
            }

            if (current_controls_state.keys_pressed[12] && !last_controls_state_.keys_pressed[12])
            {
                if (fnLayer)
                {
                    // Not assigned
                }
                else
                {
                    // Clear In and Out
                    holdCtrlShiftAndPrint('x');
                }
            }

            if (current_controls_state.keys_pressed[13] && !last_controls_state_.keys_pressed[13])
            {
                if (fnLayer)
                {
                    // Render Selection (custom keybind)
                    holdAltAndPrint(KEY_RETURN);
                }
                else
                {
                    // Play from In to Out
                    // Note this doesn't work unless Looped Playback is enabled separately
                    holdCtrlShiftAndPrint(' ');
                }
            }

            if (current_controls_state.keys_pressed[14] && !last_controls_state_.keys_pressed[14])
            {
                if (fnLayer)
                {
                    // Render effects in work area (custom keybind)
                    holdShiftAndPrint(KEY_RETURN);
                }
                else
                {
                    // Render Entire Work Area (custom keybind)
                    keyPrintSpecial(KEY_RETURN);
                }
            }

            // 15 is already handled - it's a modifier

            if (current_controls_state.keys_pressed[16] && !last_controls_state_.keys_pressed[16])
            {
                if (fnLayer)
                {
                    // Go to In
                    holdShiftAndPrint('i');
                }
                else
                {
                    // Mark In
                    keyboard_out_.print('i');
                }
            }

            if (current_controls_state.keys_pressed[17] && !last_controls_state_.keys_pressed[17])
            {
                if (fnLayer)
                {
                    // Go to Out
                    holdShiftAndPrint('o');
                }
                else
                {
                    // Mark Out
                    keyboard_out_.print('o');
                }
            }

            if (current_controls_state.keys_pressed[18] && !last_controls_state_.keys_pressed[18])
            {
                // Play/Pause

                if (knobBehavior == KnobBehaviorMode::SHUTTLE)
                {
                    // TODO: Something is keeping the knob stuck in shuttle mode, possibly when invoking stepping/scrubbing when shuttle is not homed
                    if (!shuttleStopHotkeySentAfterShuttleStopped)
                    {
                        log("Special case: Pressing Play/Pause while shuttling resets shuttle to paused (zero)");

                        keyboard_out_.print('k');
                        motor_task_.returnToZero();
                        delay(300); // TODO: Make auto zero block
                        shuttleStopHotkeySentAfterShuttleStopped = true;
                    }
                }
                else if (fnLayer)
                {
                    // Play Around
                    holdShiftAndPrint('k');
                }
                else
                    // Play/Pause
                    keyboard_out_.print(' ');
            }

            // 15 and 19 are modifiers and were handled earlier

            // 20 and 21 are Fn layer shift keys and were also handled earlier

            if (current_controls_state.keys_pressed[22] && !last_controls_state_.keys_pressed[22])
            {
                if (fnLayer)
                {
                    // Save marker
                    keyPrintSpecial(KEY_TAB);
                    delay(100);
                    keyPrintSpecial(KEY_TAB);
                    delay(100);
                    keyboard_out_.print(' ');
                }
                else
                {
                    // Save project
                    holdCtrlAndPrint('s');
                }
            }

            if (current_controls_state.keys_pressed[23] && !last_controls_state_.keys_pressed[23])
            {
                if (fnLayer)
                {
                    // Apply default transition
                    holdCtrlAndPrint('d');
                }
                else
                {
                    // Add Edit
                    holdCtrlAndPrint('k');
                }
            }

            /* Handle scroll wheel */

            if (current_controls_state.thumbwheel_position < last_controls_state_.thumbwheel_position)
            {
                // TODO: Should we figure out if the wheel has moved more than one detent?
                if (fnLayer)
                {
                    // keyboard_out_.pressRaw(HID_KEY_CONTROL_LEFT);
                    // delay(10);
                    // mouse_out_.move(0, 0, 1);
                    // keyboard_out_.releaseRaw(HID_KEY_CONTROL_LEFT);

                    // Regular scroll wheel
                    mouse_out_.move(0, 0, 1);
                }
                else
                    // Zoom in
                    keyboard_out_.print('=');
            }
            else if (current_controls_state.thumbwheel_position > last_controls_state_.thumbwheel_position)
            {
                if (fnLayer)
                {
                    // keyboard_out_.pressRaw(HID_KEY_CONTROL_LEFT);
                    // delay(20);
                    // mouse_out_.move(0, 0, -1);
                    // keyboard_out_.releaseRaw(HID_KEY_CONTROL_LEFT)

                    // Regular scroll wheel
                    mouse_out_.move(0, 0, -1);
                }
                else
                    // Zoom out
                    keyboard_out_.print('-');
            }

            if (current_controls_state.thumbwheel_pressed && !last_controls_state_.thumbwheel_pressed)
            {
                // Zoom to Sequence (custom keybind)
                keyboard_out_.print('/');
            }

            /* Deal with the knob */

            // Some of these commands are impossible to implement using keyboard shortcuts.
            // We'll need to come back to them in the plugin version.
            // Use functional commands for the video. Don't fake knob actions we can't do
            if (!knob_state.readings_are_untrustworthy)
            {
                if (knobBehavior == KnobBehaviorMode::FRAME_STEPPING)
                {
                    if (current_controls_state.knob_delta < 0)
                    {
                        // Step one frame forward
                        keyPrintSpecial(KEY_RIGHT_ARROW);
                    }
                    else if (current_controls_state.knob_delta > 0)
                    {
                        // Step one frame backward
                        keyPrintSpecial(KEY_LEFT_ARROW);
                    }
                }
                else if (knobBehavior == KnobBehaviorMode::SCRUBBING || knobBehavior == KnobBehaviorMode::FREEWHEELING)
                {
                    // TODO: Add hysteresis to this. Maybe just add a "fast scrubbing" behavior mode?
                    // TODO: (might make more sense to not mess with this if we're going to do MIDI)
                    if (fabsf(current_controls_state.knob_velocity) >= 15) // TODO magic number
                    {
                        // Step many frames at a time when turning knob fast
                        if (current_controls_state.knob_delta < 0)
                        {
                            // Step forward many frames
                            holdShiftAndPrint(KEY_RIGHT_ARROW);
                        }
                        else if (current_controls_state.knob_delta > 0)
                        {
                            // Step backward many frames
                            holdShiftAndPrint(KEY_LEFT_ARROW);
                        }
                    }
                    else
                    {
                        // Step one frame at a time when turning knob slowly
                        // TODO: Add actual acceleration
                        // TODO: Honestly just replace this with MIDI
                        if (current_controls_state.knob_delta < 0)
                        {
                            // Step one frame forward
                            keyPrintSpecial(KEY_RIGHT_ARROW);
                        }
                        else if (current_controls_state.knob_delta > 0)
                        {
                            // Step one frame backward
                            keyPrintSpecial(KEY_LEFT_ARROW);
                        }
                    }
                }
                else if (knobBehavior == KnobBehaviorMode::SHUTTLE)
                {
                    // FYI: If we've left the Shuttle state, the Shuttle Stop shortcut has already been sent
                    if (current_controls_state.knob_is_at_zero && !shuttleStopHotkeySentAfterShuttleStopped)
                    {
                        log("Shuttle is at zero - sending stop");
                        keyboard_out_.print('k');
                        delay(10);
                        shuttleStopHotkeySentAfterShuttleStopped = true;
                    }
                    // else if (fnLayer)
                    // {
                    //     if (current_controls_state.knob_delta < 0)
                    //     {
                    //         // Shuttle slow right
                    //         log("Shuttling slow right");
                    //         holdShiftAndPrint('l');
                    //         shuttleStopHotkeySentAfterShuttleStopped = false;
                    //     }
                    //     else if (current_controls_state.knob_delta > 0)
                    //     {
                    //         // Shuttle slow left
                    //         log("Shuttling slow left");
                    //         holdShiftAndPrint('j');
                    //         shuttleStopHotkeySentAfterShuttleStopped = false;
                    //     }
                    // }
                    else
                    {
                        if (current_controls_state.knob_delta < 0)
                        {
                            // Shuttle right
                            log("Shuttling right");
                            keyboard_out_.print('l');
                            shuttleStopHotkeySentAfterShuttleStopped = false;
                        }
                        else if (current_controls_state.knob_delta > 0)
                        {
                            // Shuttle left
                            log("Shuttling left");
                            keyboard_out_.print('j');
                            shuttleStopHotkeySentAfterShuttleStopped = false;
                        }
                    }
                }
                else if (knobBehavior == KnobBehaviorMode::TOUCH_COMMAND)
                {
                    switch (static_cast<KnobButtonLayer>(current_controls_state.knob_button_currently_held_layer))
                    {
                    case KnobButtonLayer::HOME:
                        switch (current_controls_state.knob_button_currently_held_position)
                        {
                        case 0:
                            if (current_controls_state.knob_delta < 0)
                            {
                                // Step one frame forward
                                keyPrintSpecial(KEY_RIGHT_ARROW);
                            }
                            else if (current_controls_state.knob_delta > 0)
                            {
                                // Step one frame backward
                                keyPrintSpecial(KEY_LEFT_ARROW);
                            }

                            break;
                        case 1:
                            if (current_controls_state.knob_delta > 0)
                            {
                                // Go to previous marker
                                holdCtrlShiftAndPrint('m');
                            }
                            else if (current_controls_state.knob_delta < 0)
                            {
                                // Go to next marker
                                holdShiftAndPrint('m');
                            }
                            break;
                        case 2:
                            if (fnLayer)
                            {
                                if (current_controls_state.knob_delta > 0)
                                {
                                    // Slip clip selection left five frames
                                    holdCtrlAltShiftAndPrint(KEY_LEFT_ARROW);
                                }
                                else if (current_controls_state.knob_delta < 0)
                                {
                                    // Slip clip selection right five frames
                                    holdCtrlAltShiftAndPrint(KEY_RIGHT_ARROW);
                                }
                            }
                            else
                            {
                                if (current_controls_state.knob_delta > 0)
                                {
                                    // Slip clip selection left one frame
                                    holdCtrlAltAndPrint(KEY_LEFT_ARROW);
                                }
                                else if (current_controls_state.knob_delta < 0)
                                {
                                    // Slip clip selection right one frame
                                    holdCtrlAltAndPrint(KEY_RIGHT_ARROW);
                                }
                            }
                            break;
                        case 3:
                            if (current_controls_state.knob_delta > 0)
                            {
                                // Select previous keyframe
                                holdCtrlAltShiftAndPrint(KEY_DOWN_ARROW);
                            }
                            else if (current_controls_state.knob_delta < 0)
                            {
                                // Select next keyframe
                                holdCtrlAltShiftAndPrint(KEY_UP_ARROW);
                            }
                            break;
                        case 4:
                            if (fnLayer)
                            {
                                if (current_controls_state.knob_delta > 0)
                                {
                                    // Trim backward many frames
                                    holdCtrlShiftAndPrint(KEY_LEFT_ARROW);
                                }
                                else if (current_controls_state.knob_delta < 0)
                                {
                                    // Trim forward many frames
                                    holdCtrlShiftAndPrint(KEY_RIGHT_ARROW);
                                }
                            }
                            else
                            {
                                if (current_controls_state.knob_delta > 0)
                                {
                                    // Trim backward one frame
                                    holdCtrlAndPrint(KEY_LEFT_ARROW);
                                }
                                else if (current_controls_state.knob_delta < 0)
                                {
                                    // Trim forward one frame
                                    holdCtrlAndPrint(KEY_RIGHT_ARROW);
                                }
                            }

                            // if (fnLayer)
                            // {
                            //     if (current_controls_state.knob_delta > 0)
                            //     {
                            //         // Nudge clip selection left five frames
                            //         holdAltShiftAndPrint(KEY_LEFT_ARROW);
                            //     }
                            //     else if (current_controls_state.knob_delta < 0)
                            //     {
                            //         // Nudge clip selection right five frames
                            //         holdAltShiftAndPrint(KEY_RIGHT_ARROW);
                            //     }
                            // }
                            // else
                            // {
                            //     if (current_controls_state.knob_delta > 0)
                            //     {
                            //         // Nudge clip selection left one frame
                            //         holdAltAndPrint(KEY_LEFT_ARROW);
                            //     }
                            //     else if (current_controls_state.knob_delta < 0)
                            //     {
                            //         // Nudge clip selection right one frame
                            //         holdAltAndPrint(KEY_RIGHT_ARROW);
                            //     }
                            // }
                            break;

                        case 5:
                            if (current_controls_state.knob_delta > 0)
                                // Jump to previous cut
                                keyPrintSpecial(KEY_UP_ARROW);
                            else if (current_controls_state.knob_delta < 0)
                                // Jump to next cut
                                keyPrintSpecial(KEY_DOWN_ARROW);

                            break;
                        }
                        break;

                    case KnobButtonLayer::BASIC_FX:
                        // None of these can be implemented with shortcuts
                        break;

                    case KnobButtonLayer::COLOR_1:
                        // None of these can be implemented with shortcuts
                        break;

                    case KnobButtonLayer::COLOR_2:
                        // None of these can be implemented with shortcuts
                        break;

                    case KnobButtonLayer::TIMELINE:
                        // TODO: Implement more of these, all Timeline Layer commands should all be possible
                        switch (current_controls_state.knob_button_currently_held_position)
                        {
                        case 0:
                            if (current_controls_state.knob_delta > 0)
                            {
                                // Decrease video tracks height
                                holdCtrlAndPrint('=');
                            }
                            else if (current_controls_state.knob_delta < 0)
                            {
                                // Increase video tracks height
                                holdCtrlAndPrint('-');
                            }
                            break;

                        case 1:
                            // TODO: Hit escape before sending focus commands, in case user is editing text

                            // Focus timeline
                            holdShiftAndPrint('3'); // (not listed in bindings)

                            if (current_controls_state.knob_delta > 0)
                            {
                                // Scroll timeline left
                                mouse_out_.move(0, 0, -1);
                            }
                            else if (current_controls_state.knob_delta < 0)
                            {
                                // Scroll timeline right
                                mouse_out_.move(0, 0, 1);
                            }
                            break;

                        case 2:
                            // FYI, this affects the in-app clip thumbnails, that's it
                            if (current_controls_state.knob_delta > 0)
                            {
                                // Move poster frame 10 frames back (custom keybind)
                                holdCtrlAltAndPrint('p');
                            }
                            else if (current_controls_state.knob_delta < 0)
                            {
                                // Move poster frame 10 frames forward (custom keybind)
                                holdAltAndPrint('p');
                            }
                            break;

                        case 3:
                            if (current_controls_state.knob_delta > 0)
                            {
                                // Decrease audio tracks height
                                holdAltAndPrint('-');
                            }
                            else if (current_controls_state.knob_delta < 0)
                            {
                                // Increase audio tracks height
                                holdAltAndPrint('=');
                            }
                            break;

                        case 4:
                            // Not sure what to do with this - it's got the "slow playback" icon
                            break;

                        case 5:
                            // Also focus timeline? (Shift+3, not listed in bindings)

                            if (current_controls_state.knob_delta > 0)
                            {
                                // Scroll timeline down (ctrl + Scroll wheel up)
                                keyboard_out_.pressRaw(HID_KEY_CONTROL_LEFT);
                                delay(10);
                                mouse_out_.move(0, 0, 1);
                                keyboard_out_.releaseRaw(HID_KEY_CONTROL_LEFT);
                            }
                            else if (current_controls_state.knob_delta < 0)
                            {
                                // Scroll timeline up (ctrl + Scroll wheel down)
                                keyboard_out_.pressRaw(HID_KEY_CONTROL_LEFT);
                                delay(10);
                                mouse_out_.move(0, 0, -1);
                                keyboard_out_.releaseRaw(HID_KEY_CONTROL_LEFT);
                            }
                            break;
                        }

                        break;

                    case KnobButtonLayer::ANIMATION:
                        switch (current_controls_state.knob_button_currently_held_position)
                        {
                        case 0:
                            if (fnLayer)
                            {
                                if (current_controls_state.knob_delta > 0)
                                {
                                    // Move video keyframe 10 frames earlier (custom keybind)
                                    holdAltShiftAndPrint('i');
                                }
                                else if (current_controls_state.knob_delta < 0)
                                {
                                    // Move video keyframe 10 frames later (custom keybind)
                                    holdAltShiftAndPrint('o');
                                }
                            }
                            else
                            {
                                if (current_controls_state.knob_delta > 0)
                                {
                                    // Move video keyframe one frame earlier (custom keybind)
                                    holdAltAndPrint('i');
                                }
                                else if (current_controls_state.knob_delta < 0)
                                {
                                    // Move video keyframe one frame later (custom keybind)
                                    holdAltAndPrint('o');
                                }
                            }
                            break;

                        case 1:
                            if (fnLayer)
                            {
                                if (current_controls_state.knob_delta > 0)
                                {
                                    // Move audio keyframe 10 frames earlier (custom keybind)
                                    holdAltShiftAndPrint('q');
                                }
                                else if (current_controls_state.knob_delta < 0)
                                {
                                    // Move audio keyframe 10 frames later (custom keybind)
                                    holdAltShiftAndPrint('w');
                                }
                            }
                            else
                            {
                                if (current_controls_state.knob_delta > 0)
                                {
                                    // Move audio keyframe one frame earlier (custom keybind)
                                    holdAltAndPrint('q');
                                }
                                else if (current_controls_state.knob_delta < 0)
                                {
                                    // Move audio keyframe one frame later (custom keybind)
                                    holdAltAndPrint('w');
                                }
                            }
                            break;

                        case 2:
                            // "Effects" icon - no idea what to do with this
                            break;

                        case 3:
                            if (current_controls_state.knob_delta > 0)
                            {
                                // Select previous keyframe (custom keybind)
                                holdCtrlAltShiftAndPrint(KEY_DOWN_ARROW);
                            }
                            else if (current_controls_state.knob_delta < 0)
                            {
                                // Select next keyframe (custom keybind)
                                holdCtrlAltShiftAndPrint(KEY_UP_ARROW);
                            }
                            break;

                        case 4:
                            // "Slow playback icon" - no intention for this one either
                            break;

                        case 5:
                            // "Insert space" icon - forgot what I was going to do with this
                            break;
                        }
                        break;

                    case KnobButtonLayer::CROP:
                        // Can't implement any of these with hotkeys either
                        break;

                    default:
                        break;
                    }
                }
            }

            /* Deal with panel buttons */

            if (current_controls_state.touchscreen_button_was_just_clicked)
            {
                switch (current_controls_state.touchscreen_button_just_clicked_panel)
                {
                case 0:
                    // This is the non-moving shortcut row up top.
                    // All of these focus different panels
                    switch (current_controls_state.touchscreen_button_just_clicked_position)
                    {
                    case 0:
                        // Project panel
                        holdShiftAndPrint('1');
                        break;

                    case 1:
                        // Effect controls panel
                        // TODO: Swap this with button 2 ("Clip FX") on the GUI
                        holdShiftAndPrint('5');
                        break;

                    case 2:
                        // Effects panel
                        holdShiftAndPrint('7');
                        break;

                    case 3:
                        // Source monitor panel
                        holdShiftAndPrint('2');
                        break;

                    case 4:
                        // Project monitor panel
                        holdShiftAndPrint('4');
                        break;

                    case 5:
                        // Audio track mixer panel
                        holdShiftAndPrint('6');
                        break;

                    case 6:
                        // Markers panel (custom keybind)
                        holdShiftAndPrint('/');
                        break;

                    case 7:
                        // Timeline panel
                        holdShiftAndPrint('3');
                        break;

                    default:
                        break;
                    }

                    break;
                case 1:
                    if (current_controls_state.touchscreen_button_just_clicked_row)
                    {
                        // Top row
                        switch (current_controls_state.touchscreen_button_just_clicked_position)
                        {
                        case 0:
                            // Focus Text panel (custom shortcut)
                            holdAltShiftAndPrint('t');
                            delay(50);
                            // Deselect search bar
                            keyPrintSpecial(KEY_ESC);
                            delay(25);
                            // Open source transcript
                            holdShiftAndPrint('z');
                            break;

                        case 1:
                            // Focus Text panel (custom shortcut)
                            holdAltShiftAndPrint('t');
                            delay(50);
                            // Deselect search bar
                            keyPrintSpecial(KEY_ESC);
                            delay(25);
                            // Open program transcript
                            holdShiftAndPrint('x');
                            break;

                        case 2:
                            // Match frame
                            keyboard_out_.print('f');
                            break;

                        case 3:
                            // Cut
                            holdCtrlAndPrint('x');
                            break;

                        case 4:
                            // Copy
                            holdCtrlAndPrint('c');
                            break;

                        case 5:
                            // Sync clips (custom keybind)
                            holdAltShiftAndPrint('s');
                            break;

                        default:
                            break;
                        }
                    }
                    else
                    {
                        // Bottom row
                        switch (current_controls_state.touchscreen_button_just_clicked_position)
                        {
                        case 0:
                            // Save marker
                            keyPrintSpecial(KEY_TAB);
                            delay(100);
                            keyPrintSpecial(KEY_TAB);
                            delay(100);
                            keyboard_out_.print(' ');
                            break;

                        case 1:
                            // Fill frame (custom keybind)
                            holdAltShiftAndPrint('=');
                            break;

                        case 2:
                            // Clip speed/duration
                            holdCtrlAndPrint('r');
                            break;

                        case 3:
                            // Text tool
                            keyboard_out_.print('t');
                            break;

                        case 4:
                            // Paste insert
                            holdCtrlShiftAndPrint('v');
                            break;

                        case 5:
                            // Paste normal (overwrite)
                            holdCtrlAndPrint('v');
                            break;

                        case 6:
                            // Clip --> Nest (custom keybind)
                            holdAltAndPrint('n');
                            break;

                        default:
                            break;
                        }
                    }
                    break;

                case 2:
                    if (current_controls_state.touchscreen_button_just_clicked_row)
                    {
                        // Top row
                        switch (current_controls_state.touchscreen_button_just_clicked_position)
                        {
                        case 0:
                            // Copy effects - can't implement
                            break;

                        case 1:
                            // Increase font size by 10 or whatever
                            holdCtrlAltShiftAndPrint(KEY_RIGHT_ARROW);
                            break;

                        case 2:
                            // Video keyframe value down (custom keybind)
                            holdAltShiftAndPrint('[');
                            break;

                        case 3:
                            // Video keyframe value up (custom keybind)
                            holdAltShiftAndPrint(']');
                            break;

                        case 4:
                            // Ease in (custom keybind)
                            holdAltAndPrint('e');
                            break;

                        case 5:
                            // Ease out (custom keybind)
                            holdAltShiftAndPrint('e');
                            break;

                        default:
                            break;
                        }
                    }
                    else
                    {
                        // Bottom row
                        switch (current_controls_state.touchscreen_button_just_clicked_position)
                        {
                        case 0:
                            // Paste effects - can't implement
                            break;

                        case 1:
                            // Reduce font size by 5
                            holdCtrlAltShiftAndPrint(KEY_LEFT_ARROW);
                            break;

                        case 2:
                            // Add/delete video keyframe (custom keybind)
                            holdAltAndPrint('k');
                            break;

                        case 3:
                            // Add/Delete audio keyframe (custom keybind)
                            holdAltShiftAndPrint('k');
                            break;

                        case 4:
                            // Show only keyframed properties (custom keybind)
                            holdCtrlAltShiftAndPrint('k');
                            break;

                        case 5:
                            // Linear spatial (custom keybind)
                            holdAltAndPrint('d');
                            break;

                        case 6:
                            // Auto Bezier spatial (custom keybind)
                            holdAltAndPrint('f');
                            break;

                        default:
                            break;
                        }
                    }
                    break;

                case 3:
                    if (current_controls_state.touchscreen_button_just_clicked_row)
                    {
                        // TODO: See if Excalibur will do the job

                        // Top row
                        switch (current_controls_state.touchscreen_button_just_clicked_position)
                        {
                        case 0:
                            // Bupkis
                            break;

                        case 1:
                            // Apply warp stabilizer
                            break;

                        case 2:
                            // Punch in effect preset
                            break;

                        case 3:
                            // Punch WAY in effect preset
                            break;

                        case 4:
                            // Vignette Upper 720 preset
                            break;

                        case 5:
                            // Vignette Upper 1080 preset
                            break;

                        default:
                            break;
                        }
                    }
                    else
                    {
                        // Bottom row
                        switch (current_controls_state.touchscreen_button_just_clicked_position)
                        {
                        case 0:
                            // Big-ass lower third template (like in every filaments)
                            break;

                        case 1:
                            // Open Assets folder in Windows Explorer
                            keyboard_out_.press(KEY_LEFT_GUI);
                            keyboard_out_.press('r');
                            delay(20);
                            keyboard_out_.releaseAll();

                            delay(100);

                            keyboard_out_.print("\%USERPROFILE%\\Dropbox\\Projects\\Ongoing Projects\\Videos\\Assets");
                            keyPrintSpecial(KEY_RETURN);

                            break;

                        case 2:
                            // Insert interference SFX
                            break;

                        case 3:
                            // Insert normal callout template
                            break;

                        case 4:
                            // Insert URL callout template
                            break;

                        case 5:
                            // Fill frame and apply vignette lower preset
                            break;

                        case 6:
                            // Insert video credit LT template
                            break;

                        default:
                            break;
                        }
                    }
                    break;
                }
            }
        }

        last_controls_state_ = current_controls_state;

        delay(1);
    }
}

void ControlsTask::holdCtrlAndPrint(char leChar)
{
    keyboard_out_.press(KEY_LEFT_CTRL);
    keyboard_out_.press(leChar);
    delay(20);
    keyboard_out_.releaseAll();
}

void ControlsTask::holdAltAndPrint(char leChar)
{
    keyboard_out_.press(KEY_LEFT_ALT);
    keyboard_out_.press(leChar);
    delay(20);
    keyboard_out_.releaseAll();
}

void ControlsTask::holdShiftAndPrint(char leChar)
{
    keyboard_out_.press(KEY_LEFT_SHIFT);
    keyboard_out_.press(leChar);
    delay(20);
    keyboard_out_.releaseAll();
}

void ControlsTask::holdCtrlShiftAndPrint(char leChar)
{
    keyboard_out_.press(KEY_LEFT_CTRL);
    keyboard_out_.press(KEY_LEFT_SHIFT);
    keyboard_out_.press(leChar);
    delay(20);
    keyboard_out_.releaseAll();
}

void ControlsTask::holdCtrlAltAndPrint(char leChar)
{
    keyboard_out_.press(KEY_LEFT_CTRL);
    keyboard_out_.press(KEY_LEFT_ALT);
    keyboard_out_.press(leChar);
    delay(20);
    keyboard_out_.releaseAll();
}

void ControlsTask::holdAltShiftAndPrint(char leChar)
{
    keyboard_out_.press(KEY_LEFT_ALT);
    keyboard_out_.press(KEY_LEFT_SHIFT);
    keyboard_out_.press(leChar);
    delay(20);
    keyboard_out_.releaseAll();
}

void ControlsTask::holdCtrlAltShiftAndPrint(char leChar)
{
    keyboard_out_.press(KEY_LEFT_CTRL);
    keyboard_out_.press(KEY_LEFT_ALT);
    keyboard_out_.press(KEY_LEFT_SHIFT);
    keyboard_out_.press(leChar);
    delay(20);
    keyboard_out_.releaseAll();
}

void ControlsTask::keyPrintSpecial(char leKey)
{
    keyboard_out_.press(leKey);
    delay(20);
    keyboard_out_.releaseAll();
}

void ControlsTask::markerMacro(char letterPartOfTheHotkey)
{
    /*  2: Red
        3: Green
        4: Blue
        5: Orange
        6: White
        7: Teal
        */

    keyboard_out_.releaseAll();

    // Focus Timeline panel
    // (Removed temporarily because if you're already focused on it, it'll switch tabs)
    // holdShiftAndPrint('3');
    // delay(25);

    // Create the marker
    holdCtrlAltShiftAndPrint(letterPartOfTheHotkey);
    delay(25);

    // Edit Marker (custom hotkey)
    holdCtrlAltShiftAndPrint('=');
    delay(50);

    // Tab into the edit description field
    keyPrintSpecial(KEY_TAB);
}

void ControlsTask::setLogger(Logger *logger)
{
    logger_ = logger;
}

void ControlsTask::handleState(const PB_SmartKnobState &state)
{
}

void ControlsTask::log(const char *msg)
{
    if (logger_ != nullptr)
    {
        logger_->log(msg);
    }
}
