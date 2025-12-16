#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include "gpio.h"
#include "sensor.h"

// Define Trig pin connections
#define TRIG_PORT PORTD
#define TRIG_PIN  PD7
#define ECHO_PORT PORTB
#define ECHO_PIN  PB0

// Timeout configuration
#define SENSOR_TIMEOUT_MS 100  // 100ms timeout

// Define volatile global variables
volatile uint16_t pulse_width = 0;
volatile uint8_t measurement_complete = 0;

static uint32_t last_trigger_time = 0;  // Track when we triggered

// External millisecond timer function (from main.c)
// We need to declare it here so sensor.c can use it
extern uint32_t timer_millis(void);

// -----------------------------------------------------------------------------
// TIMER1 INPUT CAPTURE INTERRUPT (ICU)
// -----------------------------------------------------------------------------
ISR(TIMER1_CAPT_vect) {
    static uint16_t start_time = 0;

    if (TCCR1B & (1 << ICES1)) {
        // Rising edge detected
        start_time = ICR1;
        TCCR1B &= ~(1 << ICES1); // Switch to falling edge
    } else {
        // Falling edge detected
        pulse_width = ICR1 - start_time;
        measurement_complete = 1;

        // Prepare for next measurement
        TCCR1B |= (1 << ICES1);  // Back to rising edge
    }
}

// -----------------------------------------------------------------------------
// SENSOR INIT
// -----------------------------------------------------------------------------
void sensor_init(void) {
    gpio_set_direction(GPIO_PORT_D, TRIG_PIN, GPIO_PIN_OUTPUT);
    gpio_set_direction(GPIO_PORT_B, ECHO_PIN, GPIO_PIN_INPUT);

    TCCR1A = 0; 
    TCCR1B = (1 << CS11) | (1 << ICES1);   // Prescaler 8, rising edge
    TIMSK1 = (1 << ICIE1);                 // Enable ICU interrupt
    
    // Note: timer_init() in main.c will also enable TOIE1 for the overflow interrupt
}

// -----------------------------------------------------------------------------
// TRIGGER SENSOR (with ICU reset)
// -----------------------------------------------------------------------------
void sensor_trigger(void) {
    // Reset ICU to RISING EDGE (prevents stale falling-edge lock)
    TCCR1B |= (1 << ICES1);

    // Clear previous measurement
    measurement_complete = 0;
    pulse_width = 0;

    // Record trigger time
    last_trigger_time = timer_millis();

    // Send 10us trigger pulse
    gpio_write(GPIO_PORT_D, TRIG_PIN, GPIO_PIN_HIGH);
    _delay_us(10);
    gpio_write(GPIO_PORT_D, TRIG_PIN, GPIO_PIN_LOW);
}

// -----------------------------------------------------------------------------
// TIMEOUT PROTECTION (using millisecond timer)
// -----------------------------------------------------------------------------
static void sensor_check_timeout(void) {
    if (!measurement_complete) {
        uint32_t elapsed = timer_millis() - last_trigger_time;
        
        if (elapsed >= SENSOR_TIMEOUT_MS) {
            // Timeout occurred - force recovery
            TCCR1B |= (1 << ICES1);     // Reset ICU edge
            measurement_complete = 1;    // Force completion
            pulse_width = 0;             // Invalid reading
            
            // Retrigger immediately to resume operation
            sensor_trigger();
        }
    }
}

// -----------------------------------------------------------------------------
// CHECK MEASUREMENT COMPLETE
// -----------------------------------------------------------------------------
uint8_t sensor_is_measurement_complete(void) {
    // Check for timeout every time user polls
    sensor_check_timeout();
    
    return measurement_complete;
}

// -----------------------------------------------------------------------------
// GET MEASURED PULSE WIDTH
// -----------------------------------------------------------------------------
uint16_t sensor_get_pulse_width(void) {
    return pulse_width;
}