/***************************************************
  This is a library for the Adafruit PT100/P1000 RTD Sensor w/MAX31865

  Designed specifically to work with the Adafruit RTD Sensor
  ----> https://www.adafruit.com/products/3328

  This example lets the MAX31865 measure continuously and picks up the latest
  value without waiting, so loop() stays free for other work.

  The bias current stays on in this mode, so the sensor warms itself slightly.
  Use the max31865 example if that matters more than speed.
 ****************************************************/

#include <Adafruit_MAX31865.h>

// Use software SPI: CS, DI, DO, CLK
Adafruit_MAX31865 thermo = Adafruit_MAX31865(10, 11, 12, 13);
// use hardware SPI, just pass in the CS pin
// Adafruit_MAX31865 thermo = Adafruit_MAX31865(10);

// The value of the Rref resistor. Use 430.0 for PT100 and 4300.0 for PT1000
#define RREF 430.0
// The 'nominal' 0-degrees-C resistance of the sensor
// 100.0 for PT100, 1000.0 for PT1000
#define RNOMINAL 100.0

#define PRINT_INTERVAL_MS 250

unsigned long lastPrint = 0;
unsigned long loops = 0;

void setup() {
  Serial.begin(115200);
  Serial.println("Adafruit MAX31865 PT100 continuous mode test!");

  thermo.begin(MAX31865_3WIRE); // set to 2WIRE or 4WIRE as necessary

  // Start measuring continuously
  thermo.enableBias(true);
  delay(10); // let the bias voltage settle
  thermo.autoConvert(true);
  delay(65); // first conversion
}

void loop() {
  loops++; // your own code can run here, nothing below waits

  if (millis() - lastPrint < PRINT_INTERVAL_MS) {
    return;
  }
  lastPrint = millis();

  // temperature() and readRTD() would start a single measurement and switch the
  // bias off, so use these two instead
  uint16_t rtd = thermo.readRTDContinuous();
  float temperature = thermo.calculateTemperature(rtd, RNOMINAL, RREF);

  Serial.print("Temperature = ");
  Serial.print(temperature);
  Serial.print("   loop() ran ");
  Serial.print(loops);
  Serial.println(" times");
  loops = 0;

  // Only read the fault flags, the default fault check ends continuous mode
  uint8_t fault = thermo.readFault(MAX31865_FAULT_NONE);
  if (fault) {
    Serial.print("Fault 0x");
    Serial.println(fault, HEX);
    thermo.clearFault();
  }
}
