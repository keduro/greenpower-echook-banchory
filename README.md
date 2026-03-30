# eChookBanchoryGreenpower
The eChook is a custom designed board (by eChook.uk) used to collect sensor data from 
electric cars participating in the Greenpower Education Trust challenge. The data collected
includes battery voltage, current, motor rpm, speed, throttle, brake, and temperatures. 
The data is communicated over bluetooth to an Android device where it can be displayed 
and further uploaded to the cloud using the OMNI telemetry app.

This version of the code is based on an earlier version of the eChook code (https://github.com/eChook/eChook-Arduino-Nano) 
with some refactoring and enhancements:
1. Use of DS18B20 one wire digital temperature sensors rather than thermistors
2. Storage of calibration data and parameters in EEPROM rather than hardcoded in separate header file
3. Command line interface to allow updating of calibration data and parameters
4. Speed controller throttle controlled using DS3502 I2C Digital 10K Potentiometer
5. Current limiting, power ramp up, and wheel slip traction control implemented in software
6. Current sensor connected to a ADS1015 I2C 4 channel ADC. This gives 12 bit resolution (vs. 10 bit on Nano) and correctly provides 
   a suitable load for the HAIS 50-P current sensor reference output as spec. in the data sheet (vs. a 10k ohm load on eChook board)
      
This version of the code only runs on the Arduino Nano Every due to dynamic memory requirements.

## Arduino code
This repository contains the Arduino code for the eChook Nano board upgraded with an Arduino Nano every.

## Changes
A description of all changes other than minor changes is maintained in the header of 
eChookBanchoryGreenpower.ino, the source code file.

## Modifications
This code is shared under the GPL-3.0 licence - see LICENCE. You are 
welcome to use this code as-is, or to take parts of the code for your
own use in other eChook implementations. If you have modifications that 
you would like to have added and shared with others
then get in contact with us and we will add them here. 
Pull requests are welcome, however they must not break the original functionality
and requests will be merged at the developers' discretion.

## Support
Please contact us at mailto:omni@banchory-greenpower.org

## Links
https://www.greenpower.co.uk/

https://www.echook.uk/

https://github.com/eChook/eChook-Arduino-Nano

