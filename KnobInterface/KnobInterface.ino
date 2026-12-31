/*
USB CDC: Enabled
Flash size: 16Mb
Partition: 16M flash
PSRam: OPI PSRAM
*/

#include <Arduino.h>
#include <stdint.h>

#include "src/Display_ST77916.h"
#include "src/I2C_Driver.h"
#include "src/TCA9554PWR.h"
#include "src/LVGL_Driver.h"

#include "src/ui-exports-GETS-DELETED/ui.h"

// Threshold is relative to a baseline that's
// automatically maintained by the ESP32S3 itself, prob ~57000.
// It's NOT an absolute value!
#define TOUCH_THRESHOLD_TOP 5000
#define TOUCH_THRESHOLD_BOTTOM 20000

// Milliseconds
#define TOUCH_DEBOUNCE 100

#define NAV_BUTTON_PLACEHOLDER 7
#define FX_LAYER 0
#define COLOR_LAYER_1 1
#define COLOR_LAYER_2 2
#define TIMELINE_LAYER 3
#define ANIMATION_LAYER 4
#define CROP_LAYER 5
#define HOME_LAYER 6

/* Button ID's:
        0
      5   1
      4   2
        3
*/


//bool currentPressIsForNavigation = false;  // This inhibits the "Released" signal when the corresponding Press was irrelevant

bool knobTopWasGripped = false;
unsigned long lastTopChangeTimestamp;
bool topHasStabilized = true;

bool knobBottomWasGripped = false;
unsigned long lastBottomChangeTimestamp;
bool bottomHasStabilized = true;

void fuggedaboudit() {
  byte me;
}

static void ui_refresh_timer_cb(lv_timer_t *timer) {
  LV_UNUSED(timer);

  // todo update shit i guess
}

static void Driver_Init() {
  // TODO: Shorten "short click" threshold time
  // lv_indev_set_long_press_time(indev, ms)

  I2C_Init();
  TCA9554PWR_Init(0x00);
  Backlight_Init();
  LCD_Init();
  Lvgl_Init();

  ui_init();
}


void setup() {
  Serial.begin(115200);
  Serial0.begin(115200);
  delay(500);

  unsigned long t0 = millis();
  while (!Serial && (millis() - t0) < 3000) {
    delay(10);
  }

  Serial.println();
  Serial.println("Booting LVGL...");

  Driver_Init();

  if (lvgl_port_lock(1000)) {
    //build_ui();
    lvgl_port_unlock();
  }


  // while (true) {
    // Serial.println(touchRead(6), DEC);
    // delay(100);
  // }


  /*
    We're not actually using the interrupts, but attaching a function
    causes the ESP to poll the touch pins asynchronously. 
    Then, we can use the non-blocking call touchInterruptGetLastStatus()
    instead of the blocking call touchRead().
  */
  touchAttachInterrupt(6, fuggedaboudit, TOUCH_THRESHOLD_TOP);
  touchAttachInterrupt(9, fuggedaboudit, TOUCH_THRESHOLD_BOTTOM);
}

void loop() {
  // TODO: Automatically return to the home layer. Layer select menu should disappear very quickly, other layers should be multiple minutes..?

  Lvgl_Loop();

  if (touchInterruptGetLastStatus(6)) {
    if (!knobTopWasGripped) {
      Serial.println("Gripped top");
      lastTopChangeTimestamp = millis();
      topHasStabilized = false;
    }
    knobTopWasGripped = true;
  } else {
    if (knobTopWasGripped) {
      Serial.println("Dropped top");
      lastTopChangeTimestamp = millis();
      topHasStabilized = false;
    }
    knobTopWasGripped = false;
  }

  if (touchInterruptGetLastStatus(9)) {
    if (!knobBottomWasGripped) {
      Serial.println("Gripped bottom");
      lastBottomChangeTimestamp = millis();
      bottomHasStabilized = false;
    }
    knobBottomWasGripped = true;
  } else {
    if (knobBottomWasGripped) {
      Serial.println("Dropped bottom");
      lastBottomChangeTimestamp = millis();
      bottomHasStabilized = false;
    }
    knobBottomWasGripped = false;
  }

  if (!topHasStabilized && millis() - lastTopChangeTimestamp >= TOUCH_DEBOUNCE) {
    Serial.println("Top stabilized");
    if (knobTopWasGripped) Serial0.println('g');
    else Serial0.println('d');
    topHasStabilized = true;
  }

  if (!bottomHasStabilized && millis() - lastBottomChangeTimestamp >= TOUCH_DEBOUNCE) {
    Serial.println("Bottom stabilized");
    if (knobBottomWasGripped) Serial0.println('G');
    else Serial0.println('D');
    bottomHasStabilized = true;
  }
}


void bringToFront(lv_event_t *e) {
  lv_obj_t *origin = (lv_obj_t *)lv_event_get_target(e);

  /*
  if (origin != ui_roundbutton6 && origin != ui_roundbutton13 && origin != ui_roundbutton7 &&
  origin != ui_roundbutton7 && origin != ui_ruondbutton8 && origin != ui_roundbutton9 &&
  origin != ui_roundbutton10 && origin != ui_roundbutton11 && origin != ui_roundbutton12 &&
  origin != ui_roundbutton55 && origin != ui_roundbutton27 && origin)
  */

  lv_obj_move_foreground(origin);
}


void buttonPressed(lv_event_t *e) {
  lv_obj_t *origin = (lv_obj_t *)lv_event_get_target(e);

  if (origin == ui_roundbutton)
    doTheThing(HOME_LAYER, 0);

  else if (origin == ui_roundbutton1)
    doTheThing(HOME_LAYER, 1);

  else if (origin == ui_roundbutton2)
    doTheThing(HOME_LAYER, 2);

  else if (origin == ui_roundbutton3)
    doTheThing(HOME_LAYER, 3);

  else if (origin == ui_roundbutton4)
    doTheThing(HOME_LAYER, 4);

  else if (origin == ui_roundbutton5)
    doTheThing(HOME_LAYER, 5);

  /************************************/

  else if (origin == ui_roundbutton49)
    doTheThing(FX_LAYER, 0);

  else if (origin == ui_roundbutton50)
    doTheThing(FX_LAYER, 1);

  else if (origin == ui_roundbutton51)
    doTheThing(FX_LAYER, 2);

  else if (origin == ui_roundbutton52)
    doTheThing(FX_LAYER, 3);

  else if (origin == ui_roundbutton53)
    doTheThing(FX_LAYER, 4);

  else if (origin == ui_roundbutton54)
    doTheThing(FX_LAYER, 5);

  /**********************************/

  else if (origin == ui_roundbutton21)
    doTheThing(COLOR_LAYER_1, 0);

  else if (origin == ui_roundbutton22)
    doTheThing(COLOR_LAYER_1, 1);

  else if (origin == ui_roundbutton23)
    doTheThing(COLOR_LAYER_1, 2);

  else if (origin == ui_roundbutton24)
    doTheThing(COLOR_LAYER_1, 3);

  else if (origin == ui_roundbutton25)
    doTheThing(COLOR_LAYER_1, 4);

  else if (origin == ui_roundbutton26)
    doTheThing(COLOR_LAYER_1, 5);

  /**********************************/

  else if (origin == ui_roundbutton28)
    doTheThing(COLOR_LAYER_2, 0);

  else if (origin == ui_roundbutton29)
    doTheThing(COLOR_LAYER_2, 1);

  else if (origin == ui_roundbutton30)
    doTheThing(COLOR_LAYER_2, 2);

  else if (origin == ui_roundbutton31)
    doTheThing(COLOR_LAYER_2, 3);

  else if (origin == ui_roundbutton32)
    doTheThing(COLOR_LAYER_2, 4);

  else if (origin == ui_roundbutton33)
    doTheThing(COLOR_LAYER_2, 5);

  /***********************************/

  else if (origin == ui_roundbutton35)
    doTheThing(TIMELINE_LAYER, 0);

  else if (origin == ui_roundbutton36)
    doTheThing(TIMELINE_LAYER, 1);

  else if (origin == ui_roundbutton37)
    doTheThing(TIMELINE_LAYER, 2);

  else if (origin == ui_roundbutton38)
    doTheThing(TIMELINE_LAYER, 3);

  else if (origin == ui_roundbutton39)
    doTheThing(TIMELINE_LAYER, 4);

  else if (origin == ui_roundbutton40)
    doTheThing(TIMELINE_LAYER, 5);

  /************************************/

  else if (origin == ui_roundbutton42)
    doTheThing(ANIMATION_LAYER, 0);

  else if (origin == ui_roundbutton43)
    doTheThing(ANIMATION_LAYER, 1);

  else if (origin == ui_roundbutton44)
    doTheThing(ANIMATION_LAYER, 2);

  else if (origin == ui_roundbutton45)
    doTheThing(ANIMATION_LAYER, 3);

  else if (origin == ui_roundbutton46)
    doTheThing(ANIMATION_LAYER, 4);

  else if (origin == ui_roundbutton47)
    doTheThing(ANIMATION_LAYER, 5);

  /************************************/

  else if (origin == ui_roundbutton14)
    doTheThing(CROP_LAYER, 0);

  else if (origin == ui_roundbutton15)
    doTheThing(CROP_LAYER, 1);

  else if (origin == ui_roundbutton16)
    doTheThing(CROP_LAYER, 2);

  else if (origin == ui_roundbutton17)
    doTheThing(CROP_LAYER, 3);

  else if (origin == ui_roundbutton18)
    doTheThing(CROP_LAYER, 4);

  else if (origin == ui_roundbutton19)
    doTheThing(CROP_LAYER, 5);

  else {
    // Serial.println("Nav button");
    //currentPressIsForNavigation = true;
    doTheThing(NAV_BUTTON_PLACEHOLDER, NAV_BUTTON_PLACEHOLDER);
  }
}


void doTheThing(byte screen, byte button) {
  if (screen == NAV_BUTTON_PLACEHOLDER) {
    Serial.println("Pressed a nav button");
  } else {
    Serial.print("Pressed screen ");
    Serial.print(screen);
    Serial.print(", button ");
    Serial.print(button);
    Serial.println();
  }

  Serial0.print('P');
  Serial0.print(screen);
  Serial0.print(button);
  Serial0.println();
}


void buttonReleased(lv_event_t *e) {
  //if (!currentPressIsForNavigation) {
  Serial.println("Released");
  Serial0.println('R');
  //}
  //currentPressIsForNavigation = false;
}