/* 
    This code runs on an eChook.uk board collecting electric car sensor data and
    transmitting over bluetooth to the eChook or OMNI telemetary app.
    Copyright (C) 2026  Keith Roberts

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

//===============================================================================================================================================
// eChookBanchoryGreenpower
// ------------------------
//
//  The eChook GPS (GreenPower Telemetry) is a data logging and telemetry system developed for electric cars competing in the Greenpower race
//  series. It was originally developed by the JLR Driven and weChook teams, and is now developed and supported by https:///www.echook.uk.
//  This version of the code is based on the stock eChook code (https://github.com/eChook/eChook-Arduino-Nano) and with some refactoring and
//  enhancements:
//    1. Use of DS18B20 one wire digital temperature sensors rather than thermistors
//    2. Optical speed sensing rather than hall effect switches and magnets (though this does not impact the code)
//    3. Storage of calibration data and parameters in EEPROM rather than hardcoded in separate header file
//    4. Command line interface to allow updating of calibration data and parameters
//    5. Speed controller throttle controlled using DS3502 I2C Digital 10K Potentiometer
//    6. Current limiting, power ramp up, and wheel slip traction control implemented in software
//    7. Current sensor connected to a ADS1015 I2C 4 channel ADC. This gives 12 bit resolution (vs. 10 bit on Nano) and correctly provides 
//       a suitable load for the HAIS 50-P current sensor reference output as spec. in the data sheet (vs. a 10k ohm load on eChook board)
//       
//  This version of the code only runs on the Arduino Nano Every due to dynamic memory requirements. Additional benefit is that having the 
//  bluetooth HC-05 on Serial1 allows the Nano Every to be reprogrammed whilst still plugged into the Arduino board.
//  Portions of the code have been copied from the stock eChook code and updated to reflect coding standards in use.
//
//  Author          Date              Notes
//  Keith Roberts   December 2022     Original
//  Keith Roberts   February 2023     Added ADS1015 ADC handling for current sensing; added CLI access through BT connection
//  Keith Roberts   March 2023        Changed launch acknowledgement to use D6 instead of D5
//  Keith Roberts   April 2023        Changed damping factor on current limiting to prevent such aggresive reduction in throttle, 
//                                    updated throttle top end dead band to 5% i.e. actual throttle >= 95 mapped to applied throttle 100
//  Keith Roberts   May 2023          Updated wheelspin threshold as initial acceleration was greater than orignially coded resulting
//                                    in wheelspin detection triggering and cutting throttle.
//                                    Changed damping factor on current limiting again, based on observed behaviour being too aggressive.
//  Keith Roberts   May 2024          Added EEPROM_OFFSET to allow using other areas of EEPROM - to mitigate against EEPROM corruption.
//  Keith Roberts   January 2025      Still getting EEPROM corruption randomly at startup causing panic. Add hex dump of EEPROM configuration
//                  February 2025     to assist with investigation. Still cannot absolutely confirm cause. Discovered when connected to 
//                                    development machine that Nano Every is reset twice each time a change is made, once after the upload
//                                    completes, and then again shortly after when the serial monitor connects. This made debugging changes to 
//                                    EEPROM difficult as EEPROM was updated first time code ran after upload but with no serial messages and the
//                                    original EEPROM content was not shown. Resolved this by adding a delay at the very start of setup() to 
//                                    ensure code execution after upload didn't get as far as updating the EEPROM content before the Nano Every
//                                    was reset when the serial monitor connected and code execution started again. 
//                                    Suspicion now is that powering on the eChook in the car may not be a clean application of power resulting 
//                                    in brown outs, or multiple resets and somehow these may corrupt the EEPROM. To mitigate against this have 
//                                    now (a) added delay at start of setup() as mentioned above, (b) added code to maintain two copies of the 
//                                    configuration in EEPROM, (c) added code to track number of startups, and commands to display and reset the
//                                    count.  
//  Keith Roberts August 2025         Added current offset in addition to current multiplier in configuration to allow removal of non-zero
//                                    current reported when no current flowing through current sensor.   
//  Keith Roberts September 2025      Filter out any temperatures greater than 80 degC - thus ignoring spurious readings from sensor 
//  Keith Roberts September 2025      Added auto current offset calculation - determines current offset when throttle zero and RPM zero
//                                    (This is currently commented out due to spurious results during testing!)
//
//===============================================================================================================================================
//
// Arduino Nano (Every) pin usage:
//  pin 01  TX      transmit to HC-05 bluetooth module
//  pin 02  RX      receive from HC-05 bluetooth module
//  pin 03  RST
//  pin 04  GND
//  pin 05  D2      motor rpm
//  pin 06  D3      wheel rpm
//  pin 07  D4      one wire temperature sensors
//  pin 08  D5      (eChook PWM output, not used)
//  pin 09  D6      launch acknowledgement
//  pin 10  D7      brake
//  pin 11  D8      launch button
//  pin 12  D9      enable to HC-05 bluetooth module
//  pin 13  D10
//  pin 14  D11
//  pin 15  D12     cycle button
//  pin 16  D13     onboard LED
//  pin 17  +3.3
//  pin 18  Aref
//  pin 19  A0      total battery voltage
//  pin 20  A1
//  pin 21  A2      current
//  pin 22  A3      actual throttle input
//  pin 23  A4 SDA  I2C - throttle control digital potentiometer and current sensing ADC
//  pin 24  A5 SCL  I2C - throttle control digital potentiometer and current sensing ADC
//  pin 25  A6
//  pin 26  A7      lower battery voltage
//  pin 27  +5
//  pin 28  RST
//  pin 29  GND
//  pin 30  VIN
//
//===============================================================================================================================================
// References
//  eChook            Open source data logging and telemetry system designed specifically for Greenpower teams https:///www.echook.uk
//  alignas           FORCE struct fields onto 4 byte boundaries https://en.cppreference.com/w/cpp/language/alignas
//  DS18B20           One-wire temperature sensors https://lastminuteengineers.com/multiple-ds18b20-arduino-tutorial/
//  DS3502            I2C digital potentiometer https://learn.adafruit.com/ds3502-i2c-potentiometer/
//  Arduino_CRC32     32 bit CRC code https://github.com/arduino-libraries/Arduino_CRC32
//  HAIS 50-P         Current sensor data sheet https://www.farnell.com/datasheets/1685541.pdf 
//  ADS1015           I2C 4 channel 12 bit ADC https://learn.adafruit.com/adafruit-4-channel-adc-breakouts/overview 
//
//===============================================================================================================================================
// Library headers:

#include <Bounce2.h>
#include <Messenger.h>
#include <EEPROM.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_DS3502.h>
#include <Adafruit_ADS1X15.h>
#include <Arduino_CRC32.h>
#include <avr/sleep.h>
#include <avr/wdt.h>

//-----------------------------------------------------------------------------------------------------------------------------------------------
// Defines
#define array_length(x) (sizeof(x) / sizeof(*x))

//-----------------------------------------------------------------------------------------------------------------------------------------------
// Global constants:

const long SERIAL_BAUDRATE = 115200;                    // used for both serial to HC05 bluetooth adapter and over USB
const long HC05_ATMODE_BAUDRATE = 38400;                // HC05 bluetooth adapter baudrate when in AT mode
const unsigned long SHORT_DATA_TRANSMIT_INTERVAL = 250; // short data transmit interval in ms
const unsigned long TEMPERATURE_READ_INTERVAL = 1000;   // temperature read interval in ms
const unsigned long WATCHDOG_RESET_INTERVAL = 3000;     // watchdog reset interval in ms

const float TEMPERATURE_FILTER = 80.0;                  // temperatures above this value will not be recorded

                                                        // Nano Every has 256 bytes of real (non-emulated) ROM
const int EEPROM_MAX_CONFIG_SIZE = 126;                 // maximum size of config to allow two copies to be stored in EEPROM
const int EEPROM_CONFIG_COPY0_ADDRESS = 0;              // address in EEPROM of first copy of configuration
const int EEPROM_CONFIG_COPY1_ADDRESS = 126;            // address in EEPROM of second copy of configuration
const int EEPROM_RESTART_COUNT_ADDRESS = 254;           // address in EEPROM of 16 bit eChook startup count

const char SPEED_ID = 's';                              // data item identifiers for sending out over  bluetooth to phone
const char MOTOR_ID = 'm';
const char CURRENT_ID = 'i';
const char VOLTAGE_ID = 'v';
const char VOLTAGE_LOWER_ID = 'w';
const char THROTTLE_INPUT_ID = 't';
const char THROTTLE_ACTUAL_ID = 'd';
const char TEMP1_ID = 'a';
const char TEMP2_ID = 'b';
const char TEMP3_ID = 'c';
const char LAUNCH_MODE_ID = 'L';
const char CYCLE_VIEW_ID = 'C';
const char GEAR_RATIO_ID = 'r';
const char BRAKE_PRESSED_ID = 'B';

//-----------------------------------------------------------------------------------------------------------------------------------------------
// Analogue input pins:

const int VTOTAL_IN_PIN     = A0;     // analog input pin for total battery voltage (across both batteries in series)
const int AMPS_IN_PIN       = A2;     // analog input pin for current draw (if not using ADS1015 I2C ADC)
const int THROTTLE_IN_PIN   = A3;     // analog input pin for the throttle
const int VLOWER_IN_PIN     = A7;     // analog input pin for the lower battery voltage (battery between ground and 12V)

//-----------------------------------------------------------------------------------------------------------------------------------------------
// Digital input and output pins:

const int MOTOR_RPM_PIN     = 2;      // digital interrupt for motor speed pulses
const int WHEEL_RPM_PIN     = 3;      // digital interrupt for wheel (axle) speed pulses
const int ONEWIRE_PIN       = 4;      // digital input/output pin for one wire digital temperatures
const int LAUNCH_ACK_PIN    = 6;      // digital output pin for acknowledging launch button pressed
const int BRAKE_IN_PIN      = 7;      // digital input pin for brake applied
const int LAUNCH_BTN_IN_PIN = 8;      // digital input pin for launch mode button
const int HC05_ENABLE_PIN   = 9;      // digital output pin for HC-05 enable
const int CYCLE_BTN_IN_PIN  = 12;     // digital input pin for cycle view button
const int LED               = 13;     // digital output pin for onbooard LED

//-----------------------------------------------------------------------------------------------------------------------------------------------
// Global objects:
Bounce            LaunchButtonDebounce = Bounce();
Bounce            CycleButtonDebounce = Bounce();
Bounce            BrakeDebounce = Bounce();
Messenger         USBMessenger;                 // messenger object used for parsing command lines from USB interface
Messenger         BTMessenger;                  // messenger object used for parsing command lines from Bluetooth interface
OneWire           OneWire(ONEWIRE_PIN);         // one wire bus
DallasTemperature TempSensors(&OneWire);        // one wire digital temperature sensors
Adafruit_DS3502   DS3502 = Adafruit_DS3502();   // I2C digital potentiometer for throttle control
Adafruit_ADS1015  ADS1015 = Adafruit_ADS1015(); // I2C 4 channel 12 bit ADC
Arduino_CRC32     CRC32;                        // CRC calculator

//-----------------------------------------------------------------------------------------------------------------------------------------------
// Global shared variables - configuration parameters

struct /*alignas(4)*/ Config_t {    // Unclear what the problem is - was failing to save / load EEPROM when sizeof(Config_t) was 116, which should be ok)
  uint32_t      ConfigVersion;                  // *** N.B.: Update each time Config structure changed to force saving of new structure to EEPROM
  float         WheelCircumference;             // wheel circumference in meters to allow speed to be calculated
  bool          EnableCurrentLimit;             // enable or disable current limiting
  float         CurrentLimit;                   // current limit for soft(er) start
  bool          EnableSoftStart;                // enable ramping up power to provide soft start and (hopefully) eliminate wheel spin!
  float         SoftStart;                      // soft start power ramp up time in seconds
  bool          EnableTractionControl;          // enable or disable traction control i.e. reducing throttle if driven wheel spins
  float         TractionControl;                // traction control period for which motor is stopped when wheel slip detected
  char          BlueToothName[16];              // bluetooth adapter name, typically name of car
  char          BlueToothPassword[16];          // bluetooth password, typically 1234
  int           WheelSensors;                   // number of magnets or optical 'interruptors' on wheel
  int           MotorSensors;                   // number of magnets or optical 'interruptors' on motor
  bool          InvertBrake;                    // invert brake output value - needed if brake input is normally low
  float         ReferenceVoltage;               // voltage independently measured on arduino +5 rail
  float         VTotalMultiplier;               // correction multiplier to make eChook indicated value match independently measured value
  float         VLowerMultiplier;               // correction multiplier to make eChook indicated value match independently measured value
  bool          AutoCurrentOffset;              // enable automatic update of current offset when throttle is zero and rpm is zero
  float         CurrentOffset;                  // correction offset to make eChook indicated value zero when no current flowing
  float         CurrentMultiplier;              // correction multiplier to make eChook indicated value match independently measured value
  float         ThrottleMultiplier;             // throttle multiplier to ensure range indicated is 0 to 100
  DeviceAddress Temperature1Address;            // address of first  DS18B20 temperature sensor
  DeviceAddress Temperature2Address;            // address of second DS18B20 temperature sensor
  DeviceAddress Temperature3Address;            // address of third  DS18B20 temperature sensor
  uint32_t      CRC;                            // CRC for above configuration parameters. This must be final field in Config
};

Config_t ConfigMaster = {                       // Master copy of config used for initial saving of config to EEPROM
  0x0031,  // <-- Configuration Version
  1.559, true, 70.0, true, 2.0, false, 0.1, "eChook", "1234", 6, 3, true, 5.0, 1.0, 1.0, false, 0.0, 1.0, 1.0
};
Config_t Config;                                // Working copy of config into which config from EEPROM is restored

//-----------------------------------------------------------------------------------------------------------------------------------------------
// Global shared variables - sensor values

struct alignas(4) {
  float BatteryVoltageTotal;  // total battery voltage across both batteries (V)
  float BatteryVoltageLower;  // battery voltage across the lower battery (V)
  float InputThrottle;        // throttle input (0 to 100)
  float Current;              // current (A)
  float MotorRPM;             // motor RPM
  float WheelRPM;             // wheel RPM
  float Temperature1;         // temperature 1 (°C)
  float Temperature2;         // temperature 2 (°C)
  float Temperature3;         // temperature 3 (°C)
  float Brake;                // brake (0 - off, 100 - on)
} Sensors = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

//-----------------------------------------------------------------------------------------------------------------------------------------------
// Global shared variables - calculated values

struct alignas(4) {
  float ActualThrottle;       // software determined actual throttle applied to motor controller
  float WheelSpeed;           // wheel speed (m/s)
  float GearRatio;            // gear ratio
  bool  LaunchButtonPressed;  // launch button pressed 
} Calculated = { 0.0, 0.0, 0.0, false };

//-----------------------------------------------------------------------------------------------------------------------------------------------
// Global shared volatile variables - set by interrupt service routines

volatile struct alignas(4) {
  volatile unsigned long MotorInterruptCount;
  volatile unsigned long WheelInterruptCount;
} Volatiles = { 0UL, 0UL };

//-----------------------------------------------------------------------------------------------------------------------------------------------
// Global shared variables - devices 

struct alignas(4) {
  bool  DS18B20;              // true if DS18B20 one wire temperature sensors found
  bool  DS3502;               // true if DS3502 digital potentiometer found
  bool  ADS1015;              // true if ADS1015 ADC found
} Devices = { false, false, false };

//-----------------------------------------------------------------------------------------------------------------------------------------------
// Global shared variables - others

bool EnableDataTransmit = true;   // set to false to suspend data transmission over bluetooth when in CLI mode
float AutoCurrentOffset = 0.0;    // automatically calculated current offset (if option enabled)

//===============================================================================================================================================
// Main program: setup
//===============================================================================================================================================

void setup() {

  uint16_t startupCount;
  EEPROM.get(EEPROM_RESTART_COUNT_ADDRESS, startupCount);   // increment the number of times the eChook sketch has been started
  startupCount++;                                           // this can be useful when debugging potentially unexpected restarts 
  EEPROM.put(EEPROM_RESTART_COUNT_ADDRESS, startupCount);   // due to power issues.
  delay(1000);                                              // delay to ensure that if uploading from IDE that sketch doesn't get as far as 
                                                            // updating EEPROM before the reset caused by connecting to the serial monitor

  pinMode(MOTOR_RPM_PIN,        INPUT_PULLUP);              // setup pin modes for digital inputs and outputs
  pinMode(WHEEL_RPM_PIN,        INPUT_PULLUP);
  pinMode(BRAKE_IN_PIN,         INPUT_PULLUP);
  pinMode(LAUNCH_BTN_IN_PIN,    INPUT_PULLUP);
  pinMode(CYCLE_BTN_IN_PIN,     INPUT_PULLUP);
  pinMode(LAUNCH_ACK_PIN,       OUTPUT);
  digitalWrite(LAUNCH_ACK_PIN,  LOW);
  pinMode(LED,                  OUTPUT);
  digitalWrite(LED,             LOW);
  pinMode(HC05_ENABLE_PIN,      INPUT_PULLUP);              // pullup to high          start with HC05 enable pulled high to force into AT mode
  pinMode(HC05_ENABLE_PIN,      OUTPUT);                    // output still high
  digitalWrite(HC05_ENABLE_PIN, HIGH);                      // output definitely high!

  attachInterrupt(MOTOR_RPM_PIN, MotorRPMISR, RISING);      // motor speed interrupt
  attachInterrupt(WHEEL_RPM_PIN, WheelRPMISR, RISING);      // wheel speed interrupt

  Serial.begin(SERIAL_BAUDRATE);                            // begin serial (to USB)
  while (!Serial) { delay(50); }                            // wait for serial (to USB) to initialise
  Serial.println(); Serial.println();                       // print welcome banner
  Serial.println(F("Banchory Greenpower eChook (Arduino Nano Every)"));
  Serial.print(F("Startup count: "));
  Serial.println(startupCount);

  SetupWatchdog();                                          // set up watchdog - forces system restart if code locks up

  LaunchButtonDebounce.attach(LAUNCH_BTN_IN_PIN);           // initialize the debouncers
  LaunchButtonDebounce.interval(50);
  CycleButtonDebounce.attach(CYCLE_BTN_IN_PIN);
  CycleButtonDebounce.interval(50);
  BrakeDebounce.attach(BRAKE_IN_PIN);
  BrakeDebounce.interval(50);

  LoadConfig();                                             // get config from EEPROM or use default values as appropriate

  USBMessenger.attach(USBMessageHandler);                   // attach handlers for CLI parsing
  BTMessenger.attach(BTMessageHandler);

  TempSensors.begin();                                      // begin temperature sensors
  Devices.DS18B20 = (TempSensors.getDS18Count() > 0);
  if (Devices.DS18B20) {
    TempSensors.setWaitForConversion(false);                // ensure async reading of temperature sensors
  }

  Devices.DS3502 = DS3502.begin();                          // begin I2C digital potentiometer
  if (Devices.DS3502) {
    DS3502.setWiperDefault(0);                              // ensure always zero throttle on power up
  }

  Devices.ADS1015 = ADS1015.begin();                        // begin I2C ADC
  if (Devices.ADS1015) {
    ADS1015.setGain(GAIN_TWO);                              // 2x gain, +/- 2.048V, 1 bit = 1mV
  }

  PrintDevices(Serial);                                     // print out status of devices

  if (CheckBtAtMode()) ConfigureBluetooth();                // checks if HC-05 is in AT mode, and if so, configure accordingly
}

//===============================================================================================================================================
// Main program: loop
//===============================================================================================================================================

void loop() {

  static unsigned long  lastShortDataSendTime   = 0UL;      // keep track of when last sent data over bluetooth
  static unsigned long  lastTemperatureReadTime = 0UL;      // keep track of when last requested temperatures from temperature sensors
  static unsigned long  lastKickWatchdogTime    = 0UL;      // kepp track of when last reset the watchdog timer
  static int            loopCounter = 0;

  if (millis() - lastKickWatchdogTime > WATCHDOG_RESET_INTERVAL) {    // keep reseting the watchdog
    lastKickWatchdogTime = millis();
    KickWatchdog(); 
  }

  {                                                         // check if launch button, cycle button, brake have changed state
    int launchButtonState = LOW;
    int cycleButtonState  = LOW;
    int brakeState        = LOW;

    if (ReadLaunchButton(launchButtonState)) {              // check if launch button changed state
      if (launchButtonState == HIGH) {
        digitalWrite(LAUNCH_ACK_PIN, HIGH);                 // acknowledge launch button has been pressed
        Calculated.LaunchButtonPressed = true;
      }
      SendData(LAUNCH_MODE_ID, launchButtonState);          // send changed state
    }

    if (ReadCycleButton(cycleButtonState)) {                // check if cycle view button changed state 
      SendData(CYCLE_VIEW_ID, cycleButtonState);            // send changed state
    }

    if (ReadBrake(brakeState)) {                            // check if brake changed state
      Sensors.Brake = brakeState == HIGH ? 100.0 : 0.0;     // note brake state for use in throttle calculations
      SendData(BRAKE_PRESSED_ID, Sensors.Brake);            // send changed state
    }
  }
  
  Sensors.InputThrottle = ReadInputThrottle();              // read input throttle, current, and motor rpm every loop for use
  Sensors.Current = (Devices.ADS1015 ? ReadCurrent():0.0);  // in calculating actual throttle
                                                            // would also like to read motor RPM every loop, but that won't work
                                                            // as not sufficient interrupts 
                                                            // e.g. 1000RPM x 3 interrupts / 60 = 50 interrupts per second
                                                            // so only read motor RPM every 250ms - see below
  
  if (   Calculated.LaunchButtonPressed                     // clear launch button pressed 
       && Sensors.InputThrottle > 50.0) {                   // if input throttle is greater than 50%
    digitalWrite(LAUNCH_ACK_PIN, LOW);
    Calculated.LaunchButtonPressed = false;
  }

  Calculated.ActualThrottle = CalculateActualThrottle(      // calculate actual throttle to be applied
                                Sensors.InputThrottle, 
                                Sensors.Brake, 
                                Sensors.MotorRPM, 
                                Sensors.Current, 
                                Calculated.ActualThrottle);

  if (Devices.DS3502) {                                                   // if the I2C digital potentiometer was found
    int throttle = (int)(Calculated.ActualThrottle * 1.274);              // then set to calculated throttle value
    DS3502.setWiper(throttle);                                            // scaled from 0..100 to 1..127
  }

  if (millis() - lastTemperatureReadTime > TEMPERATURE_READ_INTERVAL) {   // only request temperature readings periodically
    lastTemperatureReadTime = millis();
    TempSensors.requestTemperatures(); 
  }

  /*
  if (   Config.AutoCurrentOffset                                         // if motor is stopped then calculate 
      && Sensors.InputThrottle < 0.05                                     // auto current offset
      && Sensors.MotorRPM < 10.0) {
        if (Sensors.Current > 0.01) {
          AutoCurrentOffset = Sensors.Current;
        }
        //Serial.print(">>> Current is: ");
        //Serial.print(Sensors.Current, 2);
        //Serial.print("; setting autocurrentoffset to: ");
        //Serial.println(AutoCurrentOffset, 2);
  }
  */

  if (millis() - lastShortDataSendTime > SHORT_DATA_TRANSMIT_INTERVAL) {  // i.e. if 250ms have passed since this code last ran
    lastShortDataSendTime = millis();
    loopCounter++;

    SendData(THROTTLE_INPUT_ID, Sensors.InputThrottle);                   // send more quickly changing values every 250ms
    SendData(THROTTLE_ACTUAL_ID, Calculated.ActualThrottle);
    SendData(CURRENT_ID, Sensors.Current);

    switch (loopCounter) {                                                // only send more slowly changing values every second
      case 1:
        Sensors.BatteryVoltageTotal = ReadVoltageTotal();                     
        SendData(VOLTAGE_ID, Sensors.BatteryVoltageTotal);
        Sensors.BatteryVoltageLower = ReadVoltageLower();
        SendData(VOLTAGE_LOWER_ID, Sensors.BatteryVoltageLower);
        digitalWrite(LED, HIGH);                                          // blinkenlights to provide reassurance the loop is running :-)
        break;

      case 2:
        {
          float temp = ReadTemperature1();
          if (temp <= TEMPERATURE_FILTER) Sensors.Temperature1 = temp;
          temp = ReadTemperature2();
          if (temp <= TEMPERATURE_FILTER) Sensors.Temperature2 = temp;
        }
        SendData(TEMP1_ID, Sensors.Temperature1);
        SendData(TEMP2_ID, Sensors.Temperature2);
        break;

      case 3:
        {
          float temp = ReadTemperature3();
          if (temp <= TEMPERATURE_FILTER) Sensors.Temperature3 = temp;
        }
        SendData(TEMP3_ID, Sensors.Temperature3);
        digitalWrite(LED, LOW);
        break;

      case 4:
        loopCounter = 0;
        Sensors.MotorRPM = ReadMotorRPM();
        SendData(MOTOR_ID, Sensors.MotorRPM);
        Sensors.WheelRPM = ReadWheelRPM();
        Calculated.WheelSpeed = CalculateWheelSpeed(Sensors.WheelRPM);
        SendData(SPEED_ID, Calculated.WheelSpeed);
        Calculated.GearRatio = CalculateGearRatio(Sensors.MotorRPM, Sensors.WheelRPM);
        SendData(GEAR_RATIO_ID, Calculated.GearRatio);
        break;
    }
  }

  ProcessCommandLine();  // check for commands received over USB, and action
}

//===============================================================================================================================================
// Interrupt Service Routines (ISRs)
//===============================================================================================================================================

void MotorRPMISR() { Volatiles.MotorInterruptCount++; }

void WheelRPMISR() { Volatiles.WheelInterruptCount++; }

//===============================================================================================================================================
// Reading sensors
//===============================================================================================================================================

bool ReadLaunchButton(int& State) {
  LaunchButtonDebounce.update();                                // debounce launch button
  if (LaunchButtonDebounce.changed()) {                         // check if state has changed
    State = LaunchButtonDebounce.read() ? LOW : HIGH;           // if so, return new state n.b. if read is high, button is released
    return true;                        
  }
  return false;
}

bool ReadCycleButton(int& State) {
  CycleButtonDebounce.update();                                 // debounce cycle view button
  if (CycleButtonDebounce.changed()) {                          // check if state has changed
    State = CycleButtonDebounce.read() ? LOW : HIGH;            // if so, return new state n.b. if read is high, button is released
    return true;
  }
  return false;
}

bool ReadBrake(int& State) {
  BrakeDebounce.update();                                       // debounce brake input
  if (BrakeDebounce.changed()) {                                // check if state has changed
    State = BrakeDebounce.read() ? LOW : HIGH;                  // if so, get new state
    if (Config.InvertBrake) State = State == LOW ? HIGH : LOW;  // take account of inverting brake if required    
    return true;
  }
  return false;
}

float ReadInputThrottle() {
  float throttle = analogRead(THROTTLE_IN_PIN);
  throttle = (throttle / 1023) * 100.0;                         // gives the throttle as a percentage
  throttle *= Config.ThrottleMultiplier;                        // apply any correction to ensure throttle gives full 0 to 100 range
  throttle = constrain(throttle, 0.0, 100.0);                   // constrain to range 0 to 100
  return throttle;
}

const float VOLTAGE_DIVIDER = (82000.0 + 16000.0) / 16000.0;    // reflects potential divider on board using 82k and 16k resistors

float ReadVoltageTotal() {
  float voltage = analogRead(VTOTAL_IN_PIN);
  voltage = (voltage / 1023) * Config.ReferenceVoltage;         // this gives the actual voltage seen on the input pin
  voltage *= VOLTAGE_DIVIDER;                                   // gives 'actual' input voltage across the potential divider
  voltage *= Config.VTotalMultiplier;                           // correct for any inaccuracies in resistor values 
  return voltage;                                               // - compare measured voltage against good meter to determine correction
}

float ReadVoltageLower() {
  float voltage = analogRead(VLOWER_IN_PIN);
  voltage = (voltage / 1023) * Config.ReferenceVoltage;         // this gives the actual voltage seen on the input pin
  voltage *= VOLTAGE_DIVIDER;                                   // gives 'actual' input voltage across the potential divider
  voltage *= Config.VLowerMultiplier;                           // correct for any inaccuracies in resistor values 
  return voltage;                                               // - compare measured voltage against good meter to determine correction
}

float ReadCurrent() {
  const int SMOOTHING_POINTS = 10;                              // no. of current points to average to provide smoothing
  static float smoothingArray[SMOOTHING_POINTS];                // array in which to hold current values to be smoothed
  static int smoothingIndex = 0;                                // index into smoothing array

  int16_t diffV = -ADS1015.readADC_Differential_0_1();          // read differential voltage between ADC 0 (current sensor reference output voltage)
                                                                // and ADC 1 (current sensor output voltage), each bit = 1mv (for GAIN_TWO)
                                                                // i.e. differential voltage is in mv  
                                                                // N.B. differential is ADC 0 - ADC 1, hence negating the differential 
  if (diffV < 0) diffV = 0;                                     // remove occasional jitter noticed when zero current flowing and diffV giving -1
  float current = 50.0 / 0.625 * (diffV / 1000.0);              // HAIS 50-P datasheet: Vout = Vref + 0.625 ( Current / 50)
                                                                // rearranging gives: Current = 50 / 0.625 * (Vout - Vref), 
                                                                //   where (Vout -  Vref) = differential voltage i.e. diffV / 1000 to get in volts
  current -= Config.CurrentOffset;                              // remove any non-zero current offset to ensure zero reading when no current flowing
  current -= AutoCurrentOffset;                                 // remove automatcially calculated current offset
  current *= Config.CurrentMultiplier;                          // - compare measured current against good meter to determine correction

  smoothingArray[smoothingIndex] = current;                     // insert latest current into smoothing array 
  smoothingIndex++;                                             // advance index at which current is inserted
  if (smoothingIndex >= SMOOTHING_POINTS) smoothingIndex = 0;   // wrap index around array i.e. use as circular buffer

  current = 0.0;                                                // average the current values in the smoothing array
  for (int i = 0; i < SMOOTHING_POINTS; i++)
    current += smoothingArray[i];
  current /= SMOOTHING_POINTS;

  return current;
}

float ReadTemperature1() {
  if (Config.Temperature1Address[0] == 0) return 0.0;
  return TempSensors.getTempC(Config.Temperature1Address);
}

float ReadTemperature2() {
  if (Config.Temperature2Address[0] == 0) return 0.0;
  return TempSensors.getTempC(Config.Temperature2Address);
}

float ReadTemperature3() {
  if (Config.Temperature3Address[0] == 0) return 0.0;
  return TempSensors.getTempC(Config.Temperature3Address);
}

float ReadMotorRPM() {
  static unsigned long lastReadMotorRPMTime = 0;                                      // keep track between calls of when ReadMotorRPM was last called
  unsigned long readMotorRPMTime = millis();                                          // get current time

  unsigned long motorInterruptCount = Volatiles.MotorInterruptCount;                  // get interrupt count now so that value doesn't change during calcs
  Volatiles.MotorInterruptCount = 0;                                                  // and reset interrupt count

  float motorRevolutions = (float)(motorInterruptCount) / Config.MotorSensors;        // number of revolutions of motor shaft since last time called
  float timeDiff = (readMotorRPMTime - lastReadMotorRPMTime) / 1000.0;                // time difference in seconds
  timeDiff /= 60.0;                                                                   // time difference in minutes

  float rpm = motorRevolutions / timeDiff;                                            // calculate rpm

  lastReadMotorRPMTime = readMotorRPMTime;                                           // save readMotorRPMTime for use next time called
  
  return rpm;
}

float ReadWheelRPM() {
  static unsigned long lastReadWheelRPMTime = 0;                                      // keep track between calls of when ReadWheelRPM was last called
  unsigned long readWheelRPMTime = millis();                                          // get current time

  unsigned long wheelInterruptCount = Volatiles.WheelInterruptCount;                  // get interrupt count now so that value doesn't change during calcs
  Volatiles.WheelInterruptCount = 0;                                                  // and reset interrupt count

  float wheelRevolutions = (float)(wheelInterruptCount) / Config.WheelSensors;        // number of revolutions of wheel axle since last time called
  float timeDiff = (readWheelRPMTime - lastReadWheelRPMTime) / 1000.0;                // time difference in seconds
  timeDiff /= 60.0;                                                                   // time difference in minutes

  float rpm = wheelRevolutions / timeDiff;                                            // calculate rpm

  lastReadWheelRPMTime = readWheelRPMTime;                                            // save readWheelRPMTime for use next time called
  
  return rpm;
}

float CalculateActualThrottle(float InputThrottle, float Brake, float MotorRPM,       // pass through to ManageActualThrottle
                              float Current, float ActualThrottle) {
  return ManageActualThrottle(InputThrottle, Brake, MotorRPM, Current, ActualThrottle);
}

float CalculateWheelSpeed(float WheelRPM) {
  float distancePerMinute = WheelRPM * Config.WheelCircumference;
  float distancePerSecond = distancePerMinute / 60.0;                                 // distancePerSecond aka speed
  return distancePerSecond;
}

float CalculateGearRatio(float MotorRPM, float WheelRPM) {
  return MotorRPM / WheelRPM;
}

//===============================================================================================================================================
// Throttle calculations taking account of current limiting, soft start, and traction control
//===============================================================================================================================================

float ManageActualThrottle(float InputThrottle, float Brake, float MotorRPM, float Current, float ActualThrottle) {

  float inputThrottle  = 0.0;                                                 // the value from the physical throttle
  float actualThrottle = 0.0;                                                 // the new actual throttle value being calculated
  bool throttleDone = false;                                                  // set to true once actual throttle setting has been determined

  {                                                                           // BLOCK: condition input throttle value
    const float THROTTLE_LOWER_DEADBAND       =   5.0 ;                       // deadband at bottom of throttle range as a percentage
    const float THROTTLE_UPPER_DEADBAND       =   5.0 ;                       // deadband at top of throttle range as a percentage
    inputThrottle = constrain((int)InputThrottle, 0.0, 100.0);                // constrain input throttle to 0..100
    if (inputThrottle <= THROTTLE_LOWER_DEADBAND) inputThrottle = 0.0;        // ignore bottom of throttle range in case doesn't quite go to 0
    if (inputThrottle >= (100-THROTTLE_UPPER_DEADBAND)) inputThrottle = 100.0;// ignore top of throttle range in case doesn't quite to to 100
  }

  {                                                                           // BLOCK: remove throttle if brake is applied
    const float BRAKE_THRESHOLD               =  50.0 ;                       // threshold value above which brake is deemed to be applied
    if (!throttleDone && (Brake > BRAKE_THRESHOLD)) {                         // check if brake is applied
      actualThrottle = 0.0;                                                   // if so, throttle to zero
      throttleDone = true;                                                    // and we are done
    } else {                                                                  // otherwise
      actualThrottle = inputThrottle;                                         // set actual throttle value to input throttle value, for now
    }
  }

  {                                                                           // BLOCK: soft starting i.e. ramp throttle at start
    const float SOFTSTART_THROTTLE_MINIMUM        =  35.0 ;                   // minimum throttle value for soft start                     
    const float SOFTSTART_RPM_MAXIMUM             = 400.0 ;                   // maximum motor RPM value for soft start
    static bool          softStarting             = false ;                   // true if in the process of soft starting
    static bool          softStartingDone         = false;                    // true if completed soft start (reset when throttle reduced)
    static unsigned long softStartMillis          = 0UL   ;                   // millis at which soft start commenced
    static float         softStartInitialThrottle =   0.0 ;                   // throttle when soft start commenceed
    if (!throttleDone && Config.EnableSoftStart) {                            // check if soft start is enabled
      if (   (!softStarting && !softStartingDone)                             // if so, and not already in soft start, then check criteria
          && (actualThrottle >= SOFTSTART_THROTTLE_MINIMUM)                   // actual throttle must be higher than specified minimum
          && (MotorRPM <= SOFTSTART_RPM_MAXIMUM)) {                           // and motor RPM must be less than specificed maximum
        softStarting = true;                                                  // the latter avoids softstarting kicking in at higher speeds
        softStartMillis = millis();  
        softStartInitialThrottle = actualThrottle;
      }
      if (softStartingDone && actualThrottle <= SOFTSTART_THROTTLE_MINIMUM) { // reset soft staring done if the throttle has been reduced
        softStartingDone = false;
      }
      if (softStarting) {                                                     // if soft starting then 
        unsigned long now = millis();                                         // get current milliseconds since start
        if ((now-softStartMillis) > (Config.SoftStart * 1000.0)) {            // check if we have completed the soft start ramp up
          softStarting = false;                                               // have completed soft start ramp, so no longer soft starting
          softStartingDone = true;
          softStartMillis = 0UL;
          softStartInitialThrottle = 0.0;
        } else {                                                              // haven't completed soft start ramp
          float deltaThrottle = actualThrottle - softStartInitialThrottle;    // determine delta between initial and current throttle
          if (deltaThrottle > 0.0) {                                          // if positive
            deltaThrottle *= (   (now-softStartMillis)                        // scale delta based on time through ramp period
                               / (Config.SoftStart * 1000.0));
            actualThrottle = softStartInitialThrottle + deltaThrottle;        // add scaled delta to initial throttle
          }
        }
      }
    }
  }

  {                                                                           // BLOCK: traction control
    const int WHEELSPIN_THRESHOLD = 750;                                      // Threshold value in motor RPM change in one second. 
                                                                              // Simulator shows maximum RPM change / second to be <~ 600
                                                                              // for initial acceleration. Anything greater than the threshold
                                                                              // indicates that the driving wheel(s) have lost traction 
                                                                              // resulting in a sudden increase in motor RPM.
                                                                              // MotorRPM is updated every 250ms in the main loop, whereas this 
                                                                              // function gets called every loop iteration, therefore MotorRPM 
                                                                              // will change in a step wise fashion. Wheel spin is determined
                                                                              // to have occured when the latest MotorRPM value has increased 
                                                                              // significantly compared to the previous MotorRPM value.
    const float THROTTLE_MULTIPLIER = 0.8;                                    // factor applied to input throttle whilst traction control active
    static bool          tractionControlActive = false ;                      // true if traction control is currently active
    static unsigned long tractionControlMillis = 0UL   ;                      // millis at which traction control commenced
    static int           previousMotorRPM;                                    // previous motor RPM 
    if (!throttleDone && Config.EnableTractionControl) {                      // check if traction control is enabled
      int motorRPM = (int)MotorRPM;
      int deltaRPM = motorRPM - previousMotorRPM;                             // determine change in RPM values
      previousMotorRPM = motorRPM;
      if (!tractionControlActive && (deltaRPM > WHEELSPIN_THRESHOLD / 4)) {   // if change is greater than threshold
        tractionControlActive = true;                                         // (divide by four as RPM values every 250ms)
        tractionControlMillis = millis();                                     // then activate traction control
      }
      if (tractionControlActive) {                                            // if traction control active then
        unsigned long now = millis();                                         // get current milliseconds since start
        if ((now-tractionControlMillis) > (Config.TractionControl * 1000.0)) {// check if we have completed the traction control "timeout"
          tractionControlActive = false;                                      // have completed traction control "timeout", so no longer active
          tractionControlMillis = 0UL;
        } else {                                                              // haven't completed traction control "timout"
          actualThrottle = inputThrottle * THROTTLE_MULTIPLIER ;              // reduce actual throttle         
        }
      }
    }
  }

  {                                                                           // BLOCK: current limiting
    const float CURRENT_LIMIT_FACTOR          =   0.99;                       // factor applied to throttle setting to force current limiting
    if (!throttleDone && Config.EnableCurrentLimit                                          // check if current limiting is enabled
        &&  (Current > Config.CurrentLimit)) {                                              // and the current limit is exceeded            
      actualThrottle = ActualThrottle * CURRENT_LIMIT_FACTOR;                               // reduce throttle value from previous value
      actualThrottle = ( inputThrottle < actualThrottle ? inputThrottle : actualThrottle);  // account for  in put throttle being lower
    }
  }

  return actualThrottle;                                                      // finally return the newly calculated actual throttle value
}

//===============================================================================================================================================
// Config in EEPROM
//===============================================================================================================================================

int ReadConfig() {                                                            // read config from EEPROM, checking CRC, try both copies
  uint32_t crc;
  EEPROM.get(EEPROM_CONFIG_COPY0_ADDRESS, Config);  
  crc = CRC32.calc((uint8_t const *)&Config, sizeof(Config) - 4);
  if (crc == Config.CRC) return 0;
  EEPROM.get(EEPROM_CONFIG_COPY1_ADDRESS, Config);
  crc = CRC32.calc((uint8_t const *)&Config, sizeof(Config) - 4);
  if (crc == Config.CRC) return 1;
  return -1;                                                                  // return -1 if neither copy read and had correct CRC
}

void SaveConfig() { 
  uint32_t const crc = CRC32.calc((uint8_t const *)&Config, sizeof(Config) - 4);    // calculate config CRC
  Config.CRC = crc;                                                                 // store CRC
  EEPROM.put(EEPROM_CONFIG_COPY0_ADDRESS, Config);                                  // save two copies of the config to EEPROM
  EEPROM.put(EEPROM_CONFIG_COPY1_ADDRESS, Config); 
}

void SaveConfigMaster() { 
  uint32_t const crc = CRC32.calc((uint8_t const *)&ConfigMaster, sizeof(ConfigMaster) - 4);  // calculate config CRC
  ConfigMaster.CRC = crc;                                                                     // store CRC
  EEPROM.put(EEPROM_CONFIG_COPY0_ADDRESS, ConfigMaster);                                      // save two copies of the config master to EEPROM
  EEPROM.put(EEPROM_CONFIG_COPY0_ADDRESS, ConfigMaster); 
}

void LoadConfig()
{
  bool forceEEPROMSave = false; 

  Serial.print(F("Config size: "));
  Serial.println(sizeof(Config));
  if (sizeof(Config) > EEPROM_MAX_CONFIG_SIZE) {                                    // cannot proceed if two copies of config don't fit in EEPROM
    Panic(F("Cannot continue, config too large to store two copies in EEPROM."));
  }

  Serial.println(F("Reading config from EEPROM")); 
  int copyRead = ReadConfig();                                                               
  if (copyRead >=0) {
    Serial.print(F("Successfully read config from EEPROM, copy: "));
    Serial.println(copyRead);
    HexDump(F("Config read from EEPROM"), (uint8_t const *)&Config, sizeof(Config));
  } else {
    Serial.println(F("Failed to read config from EEPROM (EEPROM may be empty), will save config as defined in code to EEPROM"));
    HexDumpEEPROM();
    forceEEPROMSave = true;
  }
  
  Serial.print(F("Config version in code: "));
  Serial.println(ConfigMaster.ConfigVersion, HEX);
  Serial.print(F("Config version in EEPROM: "));
  Serial.println(Config.ConfigVersion, HEX);

  if (Config.ConfigVersion != ConfigMaster.ConfigVersion || forceEEPROMSave) {
    Serial.println(F("Saving config defined in code to EEPROM as versions differ"));
    SaveConfigMaster();
    Serial.println(F("Re-reading config from EEPROM"));
    copyRead = ReadConfig();
    if (copyRead >= 0) {
      Serial.print(F("Successfully re-read config from EEPROM, copy: "));
      Serial.println(copyRead);
    } else {
      HexDumpEEPROM();
      Panic(F("Cannot continue, CRC checks failed on both copies of config."));
    }                                                               
  }
  SaveConfig();           // save back to both copies in case first was corrupt
}

void HexDump(const __FlashStringHelper* String, uint8_t const * ptr, int size) {
  Serial.print(F("Dump - "));
  Serial.print(String);
  for (int i = 0; i < size; i++) {
    if ((i % 16) == 0) {
      Serial.println();
      Serial.print("0x");
      if (i < 0x1000) Serial.print('0');
      if (i < 0x100 ) Serial.print('0');
      if (i < 0x10  ) Serial.print('0');
      Serial.print(i, HEX);
      Serial.print(':');
    }
    uint8_t v = ptr[i];
    Serial.print(" 0x");
    if (v < 0x10) Serial.print('0');
    Serial.print(v, HEX);
  }
  Serial.println();
}

void HexDumpEEPROM() {
  struct alignas(4) { uint8_t byte[256]; } EEPROMimage;
  EEPROM.get(0, EEPROMimage);                                                       // read all of EEPROM
  HexDump(F("EEPROM data"), (uint8_t const *)&EEPROMimage, sizeof(EEPROMimage));
}

//===============================================================================================================================================
// System control
//===============================================================================================================================================

void SetupWatchdog() {        
  if (RSTCTRL.RSTFR & RSTCTRL_WDRF_bm) {       // if watch dog reset flag is set, then been reset by the watchdog
    Serial.println(F("Reset by watchdog."));
  }
  RSTCTRL.RSTFR |= RSTCTRL_WDRF_bm;           // clear watchdog reset flag
  wdt_enable(WDT_PERIOD_4KCLK_gc);            // enable wathdog - 4KCLK gives 4 seconds watchdog timeout
}

void KickWatchdog() { wdt_reset(); }            // resets watchdog timer, needs calling before 4 second timeout 

void Panic(const __FlashStringHelper* String) { // called when can no longer proceed; usage: Panic(F("cannot continue"))
  Serial.print(F("Panic: "));
  Serial.println(String);
  Serial.println(F("Entering deep sleep."));
  Serial.flush();
  delay(500);
  cli();                                        // disable interrupts to prevent being woken up
  wdt_disable();                                // disable watchdog so it doesn't cause restart 
  sleep_enable();
  sleep_cpu();
}

//===============================================================================================================================================
// Command line handling
//===============================================================================================================================================

void ProcessCommandLine() {
  while (Serial.available()) {                  // check for any characters available on the USB serial interface
    char c = Serial.read();
    if (c != 13) Serial.write(c);
    else Serial.println();
    USBMessenger.process(c);                    // process the characters
  }
  while (Serial1.available()) {                 // check for any characters available on the Bluetooth serial interface 
    char c = Serial1.read();
    if (c != 13) Serial1.write(c);
    else Serial1.println();
    BTMessenger.process(c);                     // process the characters 
  }
}

void USBMessageHandler() {
  MessageHandler(USBMessenger, Serial);  
}

void BTMessageHandler() {
  MessageHandler(BTMessenger, Serial1);
}

void MessageHandler(Messenger &messenger, HardwareSerial &serial) { 
  DeviceAddress address;
  int tIndex;
  uint16_t startupCount;
  bool changed = false;
  if (!messenger.available()) {
    PrintConfig(serial);
  } else if (messenger.checkString("wc")) {
    Config.WheelCircumference = messenger.readDouble();
    changed = true;
  } else if (messenger.checkString("eil")) {
    Config.EnableCurrentLimit = messenger.checkString("on");
    changed = true;
  } else if (messenger.checkString("il")) {
    Config.CurrentLimit = messenger.readDouble();
    changed = true;
  } else if (messenger.checkString("ess")) {
    Config.EnableSoftStart = messenger.checkString("on");
    changed = true;
  } else if (messenger.checkString("ss")) {
    Config.SoftStart = messenger.readDouble();
    changed = true;
  } else if (messenger.checkString("etc")) {
    Config.EnableTractionControl = messenger.checkString("on");
    changed = true;
  } else if (messenger.checkString("tc")) {
    Config.TractionControl = messenger.readDouble();
    changed = true;
  } else if (messenger.checkString("btn")) {
    messenger.copyString(Config.BlueToothName, array_length(Config.BlueToothName));
    changed = true;
  } else if (messenger.checkString("btp")) {
    messenger.copyString(Config.BlueToothPassword, array_length(Config.BlueToothPassword));
    changed = true;
  } else if (messenger.checkString("ws")) {
    Config.WheelSensors = messenger.readInt();
    changed = true;
  } else if (messenger.checkString("ms")) {
    Config.MotorSensors = messenger.readInt();
    changed = true;
  } else if (messenger.checkString("ib")) {
    Config.InvertBrake = messenger.checkString("on");
    changed = true;
  } else if (messenger.checkString("rv")) {
    Config.ReferenceVoltage = messenger.readDouble();
    changed = true;
  } else if (messenger.checkString("vtm")) {
    Config.VTotalMultiplier = messenger.readDouble();
    changed = true;
  } else if (messenger.checkString("vlm")) {
    Config.VLowerMultiplier = messenger.readDouble();
    changed = true;
  } else if (messenger.checkString("aco")) {
    Config.AutoCurrentOffset = messenger.checkString("on");
    changed = true;
  } else if (messenger.checkString("co")) {
    Config.CurrentOffset = messenger.readDouble();
    changed = true;
  } else if (messenger.checkString("cm")) {
    Config.CurrentMultiplier = messenger.readDouble();
    changed = true;
  } else if (messenger.checkString("thm")) {
    Config.ThrottleMultiplier = messenger.readDouble();
    changed = true;
  } else if (messenger.checkString("t1")) {
    tIndex = messenger.readInt();
    TempSensors.getAddress(address, tIndex);
    memcpy(Config.Temperature1Address, address, 8);
    changed = true;
  } else if (messenger.checkString("t2")) {
    tIndex = messenger.readInt();
    TempSensors.getAddress(address, tIndex);
    memcpy(Config.Temperature2Address, address, 8);
    changed = true;
  } else if (messenger.checkString("t3")) {
    tIndex = messenger.readInt();
    TempSensors.getAddress(address, tIndex);
    memcpy(Config.Temperature3Address, address, 8);
    changed = true;
  } else if (messenger.checkString("tscan")) {
    Scan1WireDevices(serial);
  } else if (messenger.checkString("dev")) {
    PrintDevices(serial);
  } else if (messenger.checkString("txd")) {  
    while (serial.available()) char c = serial.read();      // clear any characters in input buffer
    EnableDataTransmit = messenger.checkString("on");
  } else if (messenger.checkString("st")) {
    EEPROM.get(EEPROM_RESTART_COUNT_ADDRESS, startupCount);
    Serial.print("Restart count: ");
    Serial.println(startupCount);
  } else if (messenger.checkString("rstst")) {
    startupCount = 0;
    EEPROM.put(EEPROM_RESTART_COUNT_ADDRESS, startupCount);
    Serial.println("Restart count reset to zero");
  } else if (messenger.checkString("eeprom")) {
    HexDumpEEPROM();
  } else {
    char badCommand[16];
    messenger.copyString(badCommand, array_length(badCommand));
    serial.print(F("Command \""));
    serial.print(badCommand);
    serial.println(F("\" not recognised."));
  }
  if (changed) {
    SaveConfig();
    PrintConfig(serial);
  }
}

void PrintConfig(HardwareSerial &serial) {
  serial.println(F("----------------------------------------------------------------"));
  serial.println(F("Command Function                      Units     Value"));
  serial.println(F("----------------------------------------------------------------"));
  serial.print  (F("wc      Wheel circumference           m         ")); serial.println(Config.WheelCircumference, 4);
  serial.print  (F("eil     Enable current limit          on|off    ")); serial.println(Config.EnableCurrentLimit ? F("on") : F("off"));
  serial.print  (F("il      Current limit                 A         ")); serial.println(Config.CurrentLimit, 1);
  serial.print  (F("ess     Enable soft start             on|off    ")); serial.println(Config.EnableSoftStart ? F("on") : F("off"));
  serial.print  (F("ss      Soft start ramp up time       s         ")); serial.println(Config.SoftStart, 3);
  serial.print  (F("etc     Enable traction control       on|off    ")); serial.println(Config.EnableTractionControl ? F("on") : F("off"));
  serial.print  (F("tc      Traction control off time     s         ")); serial.println(Config.TractionControl, 3);
  serial.print  (F("btn     Bluetooth name                          ")); serial.println(Config.BlueToothName);
  serial.print  (F("btp     Bluetooth password                      ")); serial.println(Config.BlueToothPassword);
  serial.print  (F("ws      Wheel sensors                           ")); serial.println(Config.WheelSensors);
  serial.print  (F("ms      Motor sensors                           ")); serial.println(Config.MotorSensors);
  serial.print  (F("ib      Invert brake                  on|off    ")); serial.println(Config.InvertBrake ? F("on") : F("off"));
  serial.print  (F("rv      Reference voltage             V         ")); serial.println(Config.ReferenceVoltage, 3);
  serial.print  (F("vtm     Total voltage multiplier                ")); serial.println(Config.VTotalMultiplier, 4);
  serial.print  (F("vlm     Lower voltage multiplier                ")); serial.println(Config.VLowerMultiplier, 4);
  serial.print  (F("aco     Automatic current offset      on|off    ")); serial.println(Config.AutoCurrentOffset ? F("on") : F("off"));
  serial.print  (F("co      Current offset                          ")); serial.println(Config.CurrentOffset, 4);
  serial.print  (F("cm      Current multiplier                      ")); serial.println(Config.CurrentMultiplier, 4);
  serial.print  (F("thm     Throttle multiplier                     ")); serial.println(Config.ThrottleMultiplier, 4);
  serial.print  (F("tscan   Scan available temperature sensors      ")); serial.println();
  serial.print  (F("t1      Temp 1 sensor address (see below)       ")); Print1WireDeviceAddress(Config.Temperature1Address, serial); serial.println();
  serial.print  (F("t2      Temp 2 sensor address (see below)       ")); Print1WireDeviceAddress(Config.Temperature2Address, serial); serial.println();
  serial.print  (F("t3      Temp 3 sensor address (see below)       ")); Print1WireDeviceAddress(Config.Temperature3Address, serial); serial.println();
  serial.print  (F("dev     Print devices found                     ")); serial.println();
  serial.print  (F("txd     Enable bluetooth data sending on|off    ")); serial.println(EnableDataTransmit ? F("on") : F("off"));
  serial.print  (F("st      Show count of eChook sketch starts      ")); serial.println();
  serial.print  (F("rstst   Reset eChook sketch start counter       ")); serial.println();
  serial.print  (F("eeprom  Dump contents of EEPROM                 ")); serial.println();
  serial.println(F("----------------------------------------------------------------"));
  serial.println(F("To change values, enter command and new value e.g. il 80"));
  serial.println(F("To change temperature sensors addresses first enter the tscan"));
  serial.println(F("command, then use the index with t1, t2, t3 commands e.g. t1 2"));
  serial.println(F("Note: Bluetooth name/password changes only take effect after"));
  serial.println(F("      eChook is powered down then powered up"));
  serial.println(F("----------------------------------------------------------------"));
}

void Print1WireDeviceAddress(DeviceAddress address, HardwareSerial &serial)
{
  for (int i = 0; i < 8; i++)
  {
    if (address[i] < 0x10) serial.print(F("0"));
    serial.print(address[i], HEX);
  }
}

void Scan1WireDevices(HardwareSerial &serial)
{
  DeviceAddress address;
  int deviceCount = TempSensors.getDeviceCount();
  serial.print(deviceCount);
  serial.println(F(" temperature sensors found."));
  if (deviceCount > 0)
  {
    TempSensors.requestTemperatures();
    for (int i = 0; i < deviceCount; i++)
    {
      serial.print(F("index: "));
      serial.print(i);
      serial.print(F(", address: "));
      TempSensors.getAddress(address, i);
      Print1WireDeviceAddress(address, serial);
      serial.print(F(", temperature: "));
      serial.print(TempSensors.getTempC(address));
      serial.println(F(" degC")); 
    }
  } 
}

void PrintDevices(HardwareSerial &serial) {

  if (Devices.DS18B20) {
    serial.print(TempSensors.getDS18Count());
  } else {
    serial.print(F("No"));
  }
  serial.println(F(" DS18B20 one wire temperature sensor(s) found"));

  serial.print(F("DS3502 digital potentiometer "));
  serial.println(Devices.DS3502 ? F("found") : F("not found"));

  serial.print(F("ADS1015 ADC "));
  serial.println(Devices.ADS1015 ? F("found") : F("not found"));

}

//===============================================================================================================================================
// Packeting up of data for Bluetooth transmission.
//===============================================================================================================================================

void SendData(char ID, byte dataByte1, byte dataByte2) { 
  if (EnableDataTransmit) {                                 // data transmission is suspended when in CLI mode
    Serial1.print('{');
    Serial1.print(ID);
    Serial1.write(dataByte1);
    Serial1.write(dataByte2);
    Serial1.print('}');
  }
}

void SendData(char ID, float value) {
  byte b1;
  byte b2;
  if (value == 0) {  // handle zero special case
    b1 = 0xFF;
    b2 = 0xFF;
  } else if (value <= 127) {  // values < 128 are sent as float
    int integer = (int)value;
    int decimal = (int)((value - (float)integer) * 100);
    b1 = (byte)integer;
    b2 = (byte)decimal;
    if (integer == 0) b1 = 0xFF;
    if (decimal == 0) b2 = 0xFF;
  } else {  // values >= 128 are sent as integer
    int hundreds = (int)(value / 100);
    int tens = (int)(value - (hundreds * 100));
    b1 = (byte)hundreds | 0x80;
    b2 = (byte)tens;
    if (hundreds == 0) b1 = 0xFF;
    if (tens == 0) b2 = 0xFF;
  }
  SendData(ID, (byte)b1, (byte)b2);
}

void SendData(char ID, int value) {
  byte b1;
  byte b2;
  if (value == 0) {  // handle zero special case
    b1 = 0xFF;
    b2 = 0xFF;
  } else if (value <= 127) {  // values < 128 are sent as float
    b1 = (byte)value;
    b2 = 0xFF;  // in this case we know there is no decimal component
  } else {      // values >= 128 are sent as integer
    int hundreds = (int)(value / 100);
    int tens = (int)(value - (hundreds * 100));
    b1 = (byte)hundreds | 0x80;
    b2 = (byte)tens;
    if (hundreds == 0) b1 = 0xFF;
    if (tens == 0) b2 = 0xFF;
  }
  SendData(ID, (byte)b1, (byte)b2);
}

//===============================================================================================================================================
// HC-05 Bluetooth module handling configuration - significantly refactored from stock code, and set password now works!
//===============================================================================================================================================

bool CheckBtAtMode() {                                  // checks if the HC-05 Bluetooth module is in AT mode

  bool atMode = false;
  String response;

  delay(1000);                                          // give HC-05 time to start up properly

  Serial1.begin(HC05_ATMODE_BAUDRATE);                  // AT mode baud rate
  while (!Serial1) {}                                   // wait for serial1 to initialise

  response = ExecuteHC05Command("AT");                  // execute HC05 AT command and get response
  atMode = response.equals("OK");

  Serial1.begin(SERIAL_BAUDRATE);                       // reset baud rate
  while (!Serial1) {}                                   // wait while serial1 is initialising

  return (atMode);
}

void ConfigureBluetooth() {                             // assumes AT mode has been confirmed.

  bool btNameSet;
  bool btBaudSet;
  bool btPasswordSet;
  String command;
  String response;

  Serial1.begin(HC05_ATMODE_BAUDRATE);                  // AT mode baud rate
  while (!Serial1) {}                                   // wait for serial1 to initialise

  command = String("AT+NAME=") + Config.BlueToothName;  // command to set bluetooth name
  response = ExecuteHC05Command(command);               // execute HC05 AT command and get response
  btNameSet = response.equals("OK");

  command = String("AT+UART=") + SERIAL_BAUDRATE + ",0,0";  // command to set bluetooth baud rate
  response = ExecuteHC05Command(command);                   // execute HC05 AT command and get response
  btBaudSet = response.equals("OK");

  command = String("AT+PSWD=\"")
            + Config.BlueToothPassword + "\"";          // command to set bluetooth password
  response = ExecuteHC05Command(command);               // execute HC05 AT command and get response
  btPasswordSet = response.equals("OK");

  if (btBaudSet && btNameSet && btPasswordSet) {        // check all operations completed successfully
    delay(200);
    digitalWrite(HC05_ENABLE_PIN, LOW);                 // turn off HC-05 AT mode
    delay(200);
    response = ExecuteHC05Command("AT+RESET");          // command to reset HC-05
    delay(1000);                                        // delay to allow reset to complete
  }

  Serial1.begin(SERIAL_BAUDRATE);                       // reset baud rate
  while (!Serial1) {}                                   // wait while serial1 is initialising
}

String ExecuteHC05Command(String command) {             // executes an AT command and returns the response
  Serial.print(F("HC05  command: "));
  Serial.println(command);
  while (Serial1.available()) char c = Serial1.read();  // ensure nothing left to be read from the HC-05
  Serial1.print(command);                               // send command to HC-05
  Serial1.print("\r\n");                                // cause command to be executed
  Serial1.setTimeout(500);                              // set timeout to allow HC05 to respond
  String response = Serial1.readStringUntil('\n');      // get response
  response.trim();                                      // remove any trailing white space (inc. \r)
  Serial.print(F("HC05 response: "));
  Serial.println(response);
  return response;
}
