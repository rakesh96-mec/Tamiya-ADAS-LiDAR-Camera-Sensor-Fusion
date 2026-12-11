/*
  Logitech F710 -> Jetson Orin Nano -> Arduino Nano -> ESC + steering servo

  INPUTS FROM JETSON (3.3 V PWM, common ground required):
    Arduino D2 / INT0 <- Jetson physical pin 33 (throttle, pwmchip2/pwm0)
    Arduino D3 / INT1 <- Jetson physical pin 32 (steering, pwmchip3/pwm0)

  OUTPUTS FROM ARDUINO (5 V servo-style pulses):
    Arduino D9  -> ESC signal (white wire)
    Arduino D10 -> steering servo signal

  Safety:
    - No valid input for 150 ms: ESC neutral and steering centred.
    - Invalid pulse widths are ignored.
    - Servo library generates the 50 Hz outputs.
*/

#include <Servo.h>

const uint8_t THROTTLE_INPUT_PIN = 2;  // INT0
const uint8_t STEERING_INPUT_PIN = 3;  // INT1
const uint8_t ESC_OUTPUT_PIN = 9;
const uint8_t STEERING_OUTPUT_PIN = 10;

const uint16_t ESC_REVERSE_US = 1350;
const uint16_t ESC_NEUTRAL_US = 1500;
const uint16_t ESC_FORWARD_US = 1650;

const uint16_t STEERING_MIN_US = 1300;
const uint16_t STEERING_CENTER_US = 1600;
const uint16_t STEERING_MAX_US = 1900;

const uint32_t SIGNAL_TIMEOUT_US = 150000UL; // 150 ms

Servo esc;
Servo steeringServo;

// Values written by the interrupt routines.
volatile uint32_t throttleRiseUs = 0;
volatile uint32_t steeringRiseUs = 0;
volatile uint16_t throttlePulseUs = ESC_NEUTRAL_US;
volatile uint16_t steeringPulseUs = STEERING_CENTER_US;
volatile uint32_t throttleLastUpdateUs = 0;
volatile uint32_t steeringLastUpdateUs = 0;

void throttleEdgeISR() {
  const uint32_t now = micros();

  if (digitalRead(THROTTLE_INPUT_PIN) == HIGH) {
    throttleRiseUs = now;
  } else {
    const uint32_t width = now - throttleRiseUs;
    if (width >= 900 && width <= 2100) {
      throttlePulseUs = (uint16_t)width;
      throttleLastUpdateUs = now;
    }
  }
}

void steeringEdgeISR() {
  const uint32_t now = micros();

  if (digitalRead(STEERING_INPUT_PIN) == HIGH) {
    steeringRiseUs = now;
  } else {
    const uint32_t width = now - steeringRiseUs;
    if (width >= 900 && width <= 2100) {
      steeringPulseUs = (uint16_t)width;
      steeringLastUpdateUs = now;
    }
  }
}

void setup() {
  pinMode(THROTTLE_INPUT_PIN, INPUT);
  pinMode(STEERING_INPUT_PIN, INPUT);

  esc.attach(ESC_OUTPUT_PIN);
  steeringServo.attach(STEERING_OUTPUT_PIN);

  // Establish safe outputs immediately.
  esc.writeMicroseconds(ESC_NEUTRAL_US);
  steeringServo.writeMicroseconds(STEERING_CENTER_US);

  attachInterrupt(digitalPinToInterrupt(THROTTLE_INPUT_PIN),
                  throttleEdgeISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(STEERING_INPUT_PIN),
                  steeringEdgeISR, CHANGE);
}

void loop() {
  uint16_t throttle;
  uint16_t steering;
  uint32_t throttleStamp;
  uint32_t steeringStamp;

  // Copy 32-bit timestamps and 16-bit pulse values atomically on AVR.
  noInterrupts();
  throttle = throttlePulseUs;
  steering = steeringPulseUs;
  throttleStamp = throttleLastUpdateUs;
  steeringStamp = steeringLastUpdateUs;
  interrupts();

  const uint32_t now = micros();

  if (throttleStamp == 0 || (uint32_t)(now - throttleStamp) > SIGNAL_TIMEOUT_US) {
    throttle = ESC_NEUTRAL_US;
  }

  if (steeringStamp == 0 || (uint32_t)(now - steeringStamp) > SIGNAL_TIMEOUT_US) {
    steering = STEERING_CENTER_US;
  }

  // Constrain outputs to the deliberately limited test range.
  throttle = constrain(throttle, ESC_REVERSE_US, ESC_FORWARD_US);
  steering = constrain(steering, STEERING_MIN_US, STEERING_MAX_US);

  esc.writeMicroseconds(throttle);
  steeringServo.writeMicroseconds(steering);

  delay(5);
}
