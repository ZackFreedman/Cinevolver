# Cinevolver Prototype
***Customizable Interface for Nonlinearly Editing Voidstar Lab's Videos for Everyone to Replicate***

A video-editing control surface that uses force-feedback haptics and touch sensors to give you all the transport controls, all the time. 

**CRITICAL WARNING:** This is a prototype and still in active development. It is not mature enough to prepare documentation, and the electronics are not stable enough to lock in. **This repo DOES NOT contain enough resources to build a Cinevolver.** It has all the printable files and source code, but you will need to figure out the electronics and provisioning/assembly process yourself. 

Contents:
- Main Firmware: Arduino firmware that reads controls, controls the motor, and sends keystrokes, meant to run on a Waveshare ESP32-S3-DEV-KIT-N8R8
- KnobInterface: Arduino firmware and Squareline Studio project for the knob itself, meant to run on a Waveshare ESP32-S3-Touch-LCD-1.85C
- Touch Panel: Arduino firmware and Squareline Studio project for the large touchscreen panel, meant to run on an Elecrow CrowPanel Advance 7.0-HMI ESP32
- CinevolverUsbPdConfiguration: Meant to run on any Arduino connected to a SparkFun Power Delivery Board over I2C to prepare the USB module for installation. **The USB-PD board is meant to be connected to a step-down regulator to 5V.** Running 9 or 12V to the Cinevolver's components will destroy them.
- Printable Files: Ready-to-print STL's. Everything but the ThumbwheelAxle and can be run in PLA at default parameters for most printers. Most, but not all, parts can be printed without supports.

This project was derived from:
- SmartKnob by Scott Bezek, used as permitted by MIT 2.0 license
- THQWGD001 by Taro-Hayashi, used as permitted by CC-BY 4.0 license
- ESP32-S3-Touch-LCD-1.85C Example, used as permitted by MIT 2.0 license
- HMI-BigInch7 by Elecrow, permission assumed by virtue of it being reference designs and examples

(c) 2026 Zack Freedman and Voidstar Lab.
Main firmware licensed MIT 2.0
Graphics and fonts are distributed as permitted by relevant licenses.
Remaining assets are licensed CC-BY-NC-SA 4.0
