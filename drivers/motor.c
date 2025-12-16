// // // motor.h - Public API for the motor driver
// // #ifndef MOTOR_H
// // #define MOTOR_H
// // void motor_init(void);
// // void motor_forward(void);
// // void motor_backward(void);
// // void motor_turn_left(void);
// // void motor_turn_right(void);
// // void motor_stop(void);
// // #endif

// // motor.c - Implementation
// #include "motor.h"
// #include "gpio.h"
// // TODO: Define all the motor pin connections using #define
// #define IN1_PIN GPIO_PORT_D, 2
// #define IN2_PIN GPIO_PORT_D, 4
// #define IN3_PIN GPIO_PORT_D, 7
// #define IN4_PIN GPIO_PORT_C, 1
// #define GPIO_OUTPUT GPIO_PIN_OUTPUT
// #define ENA_PIN GPIO_PORT_D, 6 // OC0A
// #define ENB_PIN GPIO_PORT_D, 5 // OC0B

// void motor_init(void) {
//     // TODO: Use gpio_set_direction to configure all motor pins as outputs.
//     gpio_set_direction(IN1_PIN, GPIO_OUTPUT);
//     gpio_set_direction(IN2_PIN, GPIO_OUTPUT);
//     gpio_set_direction(IN3_PIN, GPIO_OUTPUT);
//     gpio_set_direction(IN4_PIN, GPIO_OUTPUT);

//     gpio_set_direction(ENA_PIN, GPIO_OUTPUT);
//     gpio_set_direction(ENB_PIN, GPIO_OUTPUT);

//     // gpio_set_direction(GPIO_PORT_D, 6, GPIO_PIN_OUTPUT);
//     // gpio_set_direction(GPIO_PORT_D, 5, GPIO_PIN_OUTPUT);

//     // Configure Timer0 for Fast PWM mode
//     // TODO: Set WGM01 and WGM00 for Fast PWM.
//     TCCR0A |= (1 << WGM01) | (1 << WGM00);
//     // TODO: Set COM0A1 and COM0B1 for non-inverting output on OC0A and OC0B.
//     TCCR0A |= (1 << COM0A1) | (1 << COM0B1);
//     // TODO: Set prescaler (e.g., 64) using CS01 and CS00 bits in TCCR0B.
//     TCCR0B |= (1 << CS01) | (1 << CS00); // Prescaler = 64

//     // Set initial speed (duty cycle) to 0. OCR0A/B can be 0-255.
//     OCR0A = 0; // Left motor speed
//     OCR0B = 0; // Right motor speed
// }

// void motor_set_speed(uint8_t speedA, uint8_t speedB) {
//     OCR0A = speedA;
//     OCR0B = speedB;
// }

// void motor_forward(void) {
//     // TODO: Use gpio_write to set IN1=H, IN2=L, IN3=H, IN4=L
//     gpio_write(IN1_PIN, GPIO_PIN_LOW);
//     gpio_write(IN2_PIN, GPIO_PIN_HIGH);
//     gpio_write(IN3_PIN, GPIO_PIN_LOW);
//     gpio_write(IN4_PIN, GPIO_PIN_HIGH);
// }
// // TODO: Implement the rest of the functions (backward, left, right, stop).
// void motor_backward(void) {
//     // Set IN1=L, IN2=H, IN3=L, IN4=H
//     gpio_write(IN1_PIN, GPIO_PIN_HIGH);
//     gpio_write(IN2_PIN, GPIO_PIN_LOW);
//     gpio_write(IN3_PIN, GPIO_PIN_HIGH);
//     gpio_write(IN4_PIN, GPIO_PIN_LOW);
// }

// void motor_turn_left(void) {
//     // Set IN1=L, IN2=H, IN3=H, IN4=L
//     gpio_write(IN1_PIN, GPIO_PIN_LOW);
//     gpio_write(IN2_PIN, GPIO_PIN_LOW);
//     gpio_write(IN3_PIN, GPIO_PIN_LOW);
//     gpio_write(IN4_PIN, GPIO_PIN_HIGH);
// }

// void motor_turn_right(void) {
//     // Set IN1=H, IN2=L, IN3=L, IN4=H
//     gpio_write(IN1_PIN, GPIO_PIN_LOW);
//     gpio_write(IN2_PIN, GPIO_PIN_HIGH);
//     gpio_write(IN3_PIN, GPIO_PIN_LOW);
//     gpio_write(IN4_PIN, GPIO_PIN_LOW);
// }

// void motor_stop(void) {
//     // Set IN1=L, IN2=L, IN3=L, IN4=L
//     gpio_write(IN1_PIN, GPIO_PIN_LOW);
//     gpio_write(IN2_PIN, GPIO_PIN_LOW);
//     gpio_write(IN3_PIN, GPIO_PIN_LOW);
//     gpio_write(IN4_PIN, GPIO_PIN_LOW);
// }

// motor.c - Implementation for Arduino Motor Shield
#include "motor.h"
#include "gpio.h"
#include <avr/io.h>

// Define motor pin connections for Arduino Shield
#define DIR_LEFT_PORT   GPIO_PORT_D
#define DIR_LEFT_PIN    2              // Direction control for left motor
#define DIR_RIGHT_PORT  GPIO_PORT_D
#define DIR_RIGHT_PIN   4              // Direction control for right motor
#define PWM_LEFT_PORT   GPIO_PORT_D
#define PWM_LEFT_PIN    5              // PD5 - OC0B (left motor speed)
#define PWM_RIGHT_PORT  GPIO_PORT_D
#define PWM_RIGHT_PIN   6              // PD6 - OC0A (right motor speed)

#define GPIO_OUTPUT GPIO_PIN_OUTPUT

void motor_init(void) {
    // Configure all motor pins as outputs
    gpio_set_direction(DIR_LEFT_PORT, DIR_LEFT_PIN, GPIO_OUTPUT);
    gpio_set_direction(DIR_RIGHT_PORT, DIR_RIGHT_PIN, GPIO_OUTPUT);
    gpio_set_direction(PWM_LEFT_PORT, PWM_LEFT_PIN, GPIO_OUTPUT);
    gpio_set_direction(PWM_RIGHT_PORT, PWM_RIGHT_PIN, GPIO_OUTPUT);

    // Configure Timer0 for Fast PWM mode
    TCCR0A |= (1 << WGM01) | (1 << WGM00);  // Fast PWM mode
    TCCR0A |= (1 << COM0A1) | (1 << COM0B1); // Non-inverting PWM on OC0A and OC0B
    TCCR0B |= (1 << CS01) | (1 << CS00);     // Prescaler = 64

    // Set initial speed (duty cycle) to 0
    OCR0A = 0; // Right motor speed (OC0A = PD6)
    OCR0B = 0; // Left motor speed (OC0B = PD5)
    
    // Initialize all pins to known state
    motor_stop();
}

void motor_set_speed(uint8_t speedA, uint8_t speedB) {
    // speedA controls right motor (OC0A)
    // speedB controls left motor (OC0B)
    OCR0A = speedA; // Right motor
    OCR0B = speedB; // Left motor
}

void motor_forward(void) {
    // Left Motor: DIR_LEFT = HIGH | Right Motor: DIR_RIGHT = LOW
    gpio_write(DIR_LEFT_PORT, DIR_LEFT_PIN, GPIO_PIN_HIGH);
    gpio_write(DIR_RIGHT_PORT, DIR_RIGHT_PIN, GPIO_PIN_LOW);
}

void motor_backward(void) {
    // Left Motor: DIR_LEFT = LOW | Right Motor: DIR_RIGHT = HIGH
    gpio_write(DIR_LEFT_PORT, DIR_LEFT_PIN, GPIO_PIN_LOW);
    gpio_write(DIR_RIGHT_PORT, DIR_RIGHT_PIN, GPIO_PIN_HIGH);
}

void motor_turn_left(void) {
    // Stop left motor, move right motor forward
    gpio_write(DIR_RIGHT_PORT, DIR_RIGHT_PIN, GPIO_PIN_HIGH);  // Right forward
    gpio_write(DIR_LEFT_PORT, DIR_LEFT_PIN, GPIO_PIN_HIGH);
    // Note: In your main code, you call motor_set_speed() before turn functions
    // So we don't set OCR values here - they're controlled externally
    // Just set the direction
}

void motor_turn_right(void) {
    // Stop right motor, move left motor forward  
    gpio_write(DIR_LEFT_PORT, DIR_LEFT_PIN, GPIO_PIN_LOW);   // Left forward
    gpio_write(DIR_RIGHT_PORT, DIR_RIGHT_PIN, GPIO_PIN_LOW);
    // Note: In your main code, you call motor_set_speed() before turn functions
    // So we don't set OCR values here - they're controlled externally
    // Just set the direction
}

void motor_stop(void) {
    // Stop both motors by setting PWM to 0
    OCR0A = 0; // Right motor
    OCR0B = 0; // Left motor
    
    // Set direction pins to known state
    gpio_write(DIR_LEFT_PORT, DIR_LEFT_PIN, GPIO_PIN_LOW);
    gpio_write(DIR_RIGHT_PORT, DIR_RIGHT_PIN, GPIO_PIN_LOW);
}