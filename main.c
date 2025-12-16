#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <avr/eeprom.h>
#include <avr/sleep.h>

#include <stdio.h>

#include "drivers/motor.h"
#include "drivers/sensor.h"
#include "drivers/gpio.h"
#include "drivers/uart.h"
#include "drivers/servo.h"

// -------------------------------------------------------
// MILLISECOND TIMER (using Timer1 overflow)
// -------------------------------------------------------
static volatile uint32_t timer_millis_count = 0;
static volatile uint32_t timer_overflow_count = 0;

ISR(TIMER1_OVF_vect) {
    timer_overflow_count++;
    timer_millis_count += 33; 
}

static void timer_init(void) {
    TIMSK1 |= (1 << TOIE1);  
    timer_millis_count = 0;
    timer_overflow_count = 0;
}

uint32_t timer_millis(void) {
    uint32_t m;
    uint8_t sreg = SREG;
    cli();
    m = timer_millis_count;
    SREG = sreg;
    return m;
}

// -------------------------------------------------------
// FSM and Robot Parameters
// -------------------------------------------------------
typedef enum { IDLE, FORWARD, TURN_LEFT, TURN_RIGHT, CHECK_FRONT, CHECK_RIGHT, PIVOT_LEFT, PIVOT_RIGHT } RobotState;

uint16_t g_target_distance_cm = 15;
uint16_t EEMEM g_target_distance_eeprom;

#define DISTANCE_THRESHOLD_CM 0
#define MOTOR_SPEED 80
#define NO_WALL_THRESHOLD_CM 100  // Distance threshold to determine if there's no wall

volatile RobotState currentState = FORWARD;
volatile RobotState previousState = FORWARD;

// -------------------------------------------------------
// TIMING PARAMETERS (in milliseconds)
// -------------------------------------------------------
#define CHECK_FRONT_DURATION_MS   100
#define CHECK_RIGHT_DURATION_MS   500  // Changed to 500ms as requested
#define PIVOT_DURATION_MS        350
#define CHECK_FRONT_INTERVAL_MS   700

// Timing state variables
static uint32_t check_front_start_time = 0;
static uint32_t check_right_start_time = 0;
static uint32_t pivot_start_time = 0;
static uint32_t last_check_front_time = 0;

// -------------------------------------------------------
// Settings Load (EEPROM)
// -------------------------------------------------------
void settings_load(void)
{
    uint16_t stored_distance = eeprom_read_word(&g_target_distance_eeprom);

    if (stored_distance == 0xFFFF) {
        eeprom_update_word(&g_target_distance_eeprom, g_target_distance_cm);
    } else {
        g_target_distance_cm = stored_distance;
    }

    if (g_target_distance_cm < 5)   g_target_distance_cm = 5;
    if (g_target_distance_cm > 200) g_target_distance_cm = 200;

    printf("Target distance set to %u cm\n", g_target_distance_cm);
}

// -------------------------------------------------------
// UART RX ISR
// -------------------------------------------------------
ISR(USART_RX_vect)
{
    unsigned char command = UDR0;

    if (command == 's') {
        currentState = FORWARD;
        last_check_front_time = timer_millis();  // Reset check timer
        printf("COMMAND: START\n");
    }
    else if (command == 'p') {
        currentState = IDLE;
        printf("COMMAND: STOP\n");
    }
    else if (command == '+') {
        if (++g_target_distance_cm > 200)
            g_target_distance_cm = 200;
        printf("Target distance: %u cm\n", g_target_distance_cm);
    }
    else if (command == '-') {
        if (g_target_distance_cm > 5)
            g_target_distance_cm--;
        printf("Target distance: %u cm\n", g_target_distance_cm);
    }
    else if (command == 'w') {
        eeprom_update_word(&g_target_distance_eeprom, g_target_distance_cm);
        printf("Saved %u cm to EEPROM\n", g_target_distance_cm);
    }
}

// -------------------------------------------------------
// Wall Follower FSM (with millisecond timing)
// -------------------------------------------------------
void wall_follower_fsm(uint16_t distance_cm)
{
    uint32_t current_time = timer_millis();

    if (currentState != IDLE && 
        currentState != CHECK_FRONT && 
        currentState != CHECK_RIGHT &&
        currentState != PIVOT_LEFT && 
        currentState != PIVOT_RIGHT) {
        
        if ((current_time - last_check_front_time) >= CHECK_FRONT_INTERVAL_MS) {
            previousState = currentState;
            currentState = CHECK_FRONT;
            check_front_start_time = current_time;
            last_check_front_time = current_time;
        }
    }

    // -------- State Transition Logic --------
    switch (currentState) {

        case FORWARD:
            if (distance_cm < g_target_distance_cm - DISTANCE_THRESHOLD_CM)
                currentState = TURN_LEFT;
            else if (distance_cm > g_target_distance_cm + DISTANCE_THRESHOLD_CM)
                currentState = TURN_RIGHT;
            break;

        case TURN_LEFT:
            if (distance_cm > g_target_distance_cm) {
                currentState = FORWARD;
            }
            break;
        
        case TURN_RIGHT:
            if (distance_cm < g_target_distance_cm)
                currentState = FORWARD;
            break;

        case CHECK_FRONT:
            if ((current_time - check_front_start_time) >= CHECK_FRONT_DURATION_MS) {
                if (distance_cm < (g_target_distance_cm)) {
                    // Wall detected in front, check right side
                    currentState = PIVOT_LEFT;
                    pivot_start_time = current_time;
                } 
                else {
                    // No wall in front, continue previous state
                    currentState = previousState;
                }
            }
            break;

        case CHECK_RIGHT:
            if ((current_time - check_right_start_time) >= CHECK_RIGHT_DURATION_MS) {
                if (distance_cm < g_target_distance_cm + 10) {
                    // Wall on the right, pivot left
                    currentState = PIVOT_LEFT;
                    pivot_start_time = current_time;
                } else {
                    // No wall on the right, pivot right
                    currentState = PIVOT_RIGHT;
                    pivot_start_time = current_time;
                }
            }
            break;

        case PIVOT_LEFT:
            if ((current_time - pivot_start_time) >= PIVOT_DURATION_MS) {
                currentState = previousState;
                last_check_front_time = current_time;
            }
            break;

        case PIVOT_RIGHT:
            if ((current_time - pivot_start_time) >= PIVOT_DURATION_MS) {
                currentState = previousState;
                last_check_front_time = current_time;
            }
            break;

        case IDLE:
            motor_stop();
            // printf("Sleeping… send 's' to start.\n");

            wdt_disable();
            set_sleep_mode(SLEEP_MODE_IDLE);
            sleep_enable();
            sleep_cpu();
            sleep_disable();
            wdt_enable(WDTO_1S);

            // printf("Woke up!\n");
            break;
    }

    // -------- State Action Logic --------
    switch (currentState) {

        case FORWARD:
            servo_set_angle(25);
            motor_set_speed(MOTOR_SPEED, MOTOR_SPEED);
            motor_forward();
            break;

        case TURN_LEFT:
            servo_set_angle(25);
            // motor_set_speed(0, MOTOR_SPEED);
            motor_set_speed(0, MOTOR_SPEED);
            motor_forward();
            break;

        case TURN_RIGHT:
            servo_set_angle(25);
            motor_set_speed(MOTOR_SPEED, MOTOR_SPEED / 3);
            motor_forward();
            break;

        case PIVOT_LEFT:
            servo_set_angle(25);
            motor_set_speed(MOTOR_SPEED, MOTOR_SPEED);
            motor_turn_left();
            break;

        case PIVOT_RIGHT:
            servo_set_angle(25);
            motor_set_speed(MOTOR_SPEED, MOTOR_SPEED);
            motor_turn_right();
            break;

        case CHECK_FRONT:
            servo_set_angle(90);  // Look forward
            // motor_stop();  // Stop during check
            motor_set_speed(MOTOR_SPEED, MOTOR_SPEED);
            motor_forward();
            break;

        case CHECK_RIGHT:
            servo_set_angle(15);  // Look right 
            motor_stop();  // Stop during check
            break;

        case IDLE:
            motor_stop();
            break;
    }
}

// -------------------------------------------------------
// Sensor Processing
// -------------------------------------------------------
void sensor_process(void)
{
    if (sensor_is_measurement_complete()) {

        uint16_t pw = sensor_get_pulse_width();
        uint16_t raw_distance = pw / 116; 

        printf("Raw:%u cm State:%d Time:%lu\r\n",
               raw_distance, currentState, timer_millis());

        wall_follower_fsm(raw_distance);

        sensor_trigger();
    }
}

// -------------------------------------------------------
// MAIN
// -------------------------------------------------------
int main(void)
{
    motor_init();
    uart_init();
    sensor_init();
    servo_init();
    timer_init();  // Initialize millisecond timer
    sei();

    settings_load();

    wdt_enable(WDTO_1S);
    printf("System Ready.\n");

    // Initialize timing
    last_check_front_time = timer_millis();
    
    sensor_trigger();

    while (1) {
        sensor_process();
        wdt_reset();
    }
}