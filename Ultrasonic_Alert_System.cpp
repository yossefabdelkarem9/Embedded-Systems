#include <avr/interrupt.h>
#include <stdlib.h>

const int TRIG_PIN   = 9;
const int ECHO_PIN   = 8;
const int LED_PIN    = 13;
const int BUZZER_PIN = 13;

enum EchoState {
  WAITING_FOR_RISING,
  WAITING_FOR_FALLING,
  MEASUREMENT_COMPLETE
};

volatile EchoState echo_state = WAITING_FOR_RISING;
volatile uint32_t overflow_count = 0;
volatile uint32_t start_total_ticks = 0;
volatile uint32_t end_total_ticks = 0;
volatile bool measurement_ready = false;

int simulated_distance_cm = 30;
float latest_distance_cm = 100.0f;

// Alert timing state (non-blocking)
unsigned long last_alert_toggle = 0;
bool alert_pin_state = false;

void setup_timer1() {
  cli();
  TCCR1A = 0;
  TCCR1B = (1 << CS11); // Prescaler = 8 -> 2 MHz (0.5 us per tick at 16 MHz)
  TCNT1 = 0;
  TIFR1 = (1 << TOV1);
  TIMSK1 = (1 << TOIE1);
  sei();
}

void setup_pcint0() {
  cli();
  PCICR |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT0); // Pin 8 (PB0 / PCINT0)
  sei();
}

void send_trigger() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
}

unsigned long get_alert_interval_ms(float dist_cm) {
  if (dist_cm <= 5.0f) {
    return 60UL;
  }
  if (dist_cm >= 60.0f) {
    return 1000UL;
  }
  long mapped = map((long)dist_cm, 5, 60, 70, 800);
  return (unsigned long)mapped;
}

void update_alert(unsigned long now) {
  unsigned long interval = get_alert_interval_ms(latest_distance_cm);

  if (now - last_alert_toggle >= interval) {
    last_alert_toggle = now;
    alert_pin_state = !alert_pin_state;

    digitalWrite(LED_PIN, alert_pin_state ? HIGH : LOW);

    // Sound alert when obstacle is closer than 40 cm
    if (latest_distance_cm < 40.0f) {
      digitalWrite(BUZZER_PIN, alert_pin_state ? HIGH : LOW);
    } else {
      digitalWrite(BUZZER_PIN, LOW);
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("=== Non-Blocking Ultrasonic Alert System Ready ===");
  Serial.println("Send 'd <cm>' to update expected simulation distance");

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(LED_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  setup_timer1();
  setup_pcint0();
}

ISR(TIMER1_OVF_vect) {
  overflow_count++;
}

ISR(PCINT0_vect) {
  uint8_t echo_val = (PINB & (1 << PB0)) ? HIGH : LOW;

  switch (echo_state) {
    case WAITING_FOR_RISING:
      if (echo_val == HIGH) {
        uint16_t t_cnt = TCNT1;
        uint32_t ovf = overflow_count;
        if ((TIFR1 & (1 << TOV1)) && (t_cnt < 0x8000)) {
          ovf++;
        }
        start_total_ticks = (ovf << 16) | t_cnt;
        echo_state = WAITING_FOR_FALLING;
      }
      break;

    case WAITING_FOR_FALLING:
      if (echo_val == LOW) {
        uint16_t t_cnt = TCNT1;
        uint32_t ovf = overflow_count;
        if ((TIFR1 & (1 << TOV1)) && (t_cnt < 0x8000)) {
          ovf++;
        }
        end_total_ticks = (ovf << 16) | t_cnt;
        echo_state = MEASUREMENT_COMPLETE;
        measurement_ready = true;
      }
      break;

    case MEASUREMENT_COMPLETE:
    default:
      break;
  }
}

void loop() {
  unsigned long now = millis();

  static unsigned long last_trigger = 0;
  if (now - last_trigger >= 100) {
    last_trigger = now;
    if (echo_state != WAITING_FOR_FALLING) {
      echo_state = WAITING_FOR_RISING;
    }
    send_trigger();
  }

  update_alert(now);

  if (measurement_ready) {
    cli();
    uint32_t s_ticks = start_total_ticks;
    uint32_t e_ticks = end_total_ticks;
    measurement_ready = false;
    echo_state = WAITING_FOR_RISING;
    sei();

    uint32_t duration_ticks = (e_ticks >= s_ticks)
                                ? (e_ticks - s_ticks)
                                : ((0xFFFFFFFFUL - s_ticks) + e_ticks + 1UL);

    float duration_us = duration_ticks * 0.5f;
    float distance_cm = (duration_us * 0.0343f) / 2.0f;

    if (distance_cm > 1.0f && distance_cm < 450.0f) {
      latest_distance_cm = distance_cm;
    }

    float error_cm = fabs(distance_cm - simulated_distance_cm);

    Serial.print("Measured: ");
    Serial.print(distance_cm, 2);
    Serial.print(" cm | Expected: ");
    Serial.print(simulated_distance_cm);
    Serial.print(" cm | Error: ");
    Serial.print(error_cm, 2);
    Serial.println(" cm");
  }

  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.startsWith("d")) {
      int val = cmd.substring(1).toInt();
      if (val > 0) {
        simulated_distance_cm = val;
        Serial.print("Simulated distance set to: ");
        Serial.print(simulated_distance_cm);
        Serial.println(" cm");
      }
    }
  }
}

//V2
