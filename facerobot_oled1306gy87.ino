// ==========================================
// REGISTER BARE-METAL ESP32
// ==========================================
#define GPIO_OUT_W1TS_REG    (*(volatile uint32_t*)(0x3FF44008))
#define GPIO_OUT_W1TC_REG    (*(volatile uint32_t*)(0x3FF4400C))
#define GPIO_ENABLE_W1TS_REG (*(volatile uint32_t*)(0x3FF44024))
#define GPIO_ENABLE_W1TC_REG (*(volatile uint32_t*)(0x3FF44028))
#define GPIO_IN_REG          (*(volatile uint32_t*)(0x3FF4403C))

#define SDA_PIN 21
#define SCL_PIN 22
#define LED_PIN 18
#define BTN_PIN 0

// Pin reset OLED
#define OLED_RST_PIN 23

// Pin power supply untuk GY-87
#define GY87_PWR_PIN 13

#define OLED_ADDR 0x78

#include <Wire.h>
#include <math.h>

// Pin I2C untuk MPU-6050
#define MPU6050_SDA 14
#define MPU6050_SCL 12

#define MPU6050_ADDR 0x68

// Register MPU-6050
#define REG_WHO_AM_I      0x75
#define REG_PWR_MGMT_1    0x6B
#define REG_ACCEL_CONFIG  0x1C
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_XOUT_H  0x3B

// ==========================================
// PENGATURAN SENSITIFITAS
// ==========================================
#define ACCEL_THRESHOLD_HIGH 1.8
#define ACCEL_THRESHOLD_LOW 0.5
#define STABLE_TIME_US 1000000
#define ACCEL_CLOSING_TIME 50000
#define ACCEL_OPENING_TIME 50000

// ==========================================
// POSISI MATA
// ==========================================
#define EYE_LEFT_X 26
#define EYE_RIGHT_X 78
#define EYE_PAGE_START 3

// ==========================================
// BITMAP MATA (24x24)
// ==========================================
const uint8_t eye_open[3][24] = {
  { 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF },
  { 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF },
  { 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF }
};

const uint8_t eye_half[3][24] = {
  { 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF },
  { 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF },
  { 0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00 }
};

const uint8_t eye_closed[3][24] = {
  { 0x00,0x00,0x00,0x00,0x00,0x80,0xC0,0xE0,
    0x70,0x38,0x1C,0x0E,0x07,0x03,0x01,0x80,
    0xC0,0xE0,0x70,0x38,0x1C,0x0E,0x07,0x03 },
  { 0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00 },
  { 0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00 }
};

// ==========================================
// STATE ANIMASI
// ==========================================
enum AnimState {
  IDLE_OPEN,
  HALF_CLOSING,
  FULLY_CLOSED,
  OPENING,
  LOOK_RIGHT,
  LOOK_CENTER_R,
  LOOK_LEFT,
  LOOK_CENTER_L,
  BLINK_HALF,
  BLINK_CLOSED,
  BLINK_OPEN,
  ACCEL_CLOSING,
  ACCEL_CLOSED,
  ACCEL_OPENING
};

// ==========================================
// VARIABEL GLOBAL
// ==========================================
bool animating = false;
AnimState state = IDLE_OPEN;
uint32_t phase_start_time = 0;
uint32_t phase_duration = 0;
bool prev_button = false;
uint32_t press_start_time = 0;
bool do_look = false;

bool accel_triggered = false;
uint32_t stable_start_time = 0;
bool was_above_threshold = false;
bool mpu_initialized = false;

// ==========================================
// KECEPATAN I2C DINAMIS
// ==========================================
// Awal: lambat (aman untuk inisialisasi)
volatile uint32_t i2c_delay_low_cycles = 2 * 240;   // 2 µs
volatile uint32_t i2c_delay_high_cycles = 5 * 240;  // 5 µs

// ==========================================
// FUNGSI DASAR: DELAY & I2C BIT-BANGING
// ==========================================
inline uint32_t get_ccount() {
    uint32_t ccount_val;
    __asm__ __volatile__("rsr %0, ccount" : "=a"(ccount_val));
    return ccount_val;
}

void baremetal_delay_us(uint32_t us) {
    uint32_t start = get_ccount();
    uint32_t cycles = us * 240;
    while ((get_ccount() - start) < cycles) {
        __asm__ __volatile__("nop");
    }
}

inline void i2c_set_high(uint8_t pin) {
    GPIO_ENABLE_W1TC_REG = (1 << pin);  // lepas output -> high-Z (pull-up)
    uint32_t start = get_ccount();
    while ((get_ccount() - start) < i2c_delay_high_cycles) {
        __asm__ __volatile__("nop");
    }
}

inline void i2c_set_low(uint8_t pin) {
    GPIO_OUT_W1TC_REG = (1 << pin);     // set low
    GPIO_ENABLE_W1TS_REG = (1 << pin);  // aktifkan output
    uint32_t start = get_ccount();
    while ((get_ccount() - start) < i2c_delay_low_cycles) {
        __asm__ __volatile__("nop");
    }
}

void i2c_start() {
    i2c_set_high(SDA_PIN);
    i2c_set_high(SCL_PIN);
    i2c_set_low(SDA_PIN);
    i2c_set_low(SCL_PIN);
}

void i2c_stop() {
    i2c_set_low(SDA_PIN);
    i2c_set_high(SCL_PIN);
    i2c_set_high(SDA_PIN);
}

bool i2c_write_byte(uint8_t data) {
    for (int i = 7; i >= 0; i--) {
        if (data & (1 << i)) i2c_set_high(SDA_PIN);
        else i2c_set_low(SDA_PIN);
        i2c_set_high(SCL_PIN);
        i2c_set_low(SCL_PIN);
    }
    i2c_set_high(SDA_PIN);
    i2c_set_high(SCL_PIN);
    bool ack = !(GPIO_IN_REG & (1 << SDA_PIN));
    i2c_set_low(SCL_PIN);
    return ack;
}

// ==========================================
// OLED – RESET HARDWARE
// ==========================================
void oled_hardware_reset() {
    GPIO_ENABLE_W1TS_REG = (1 << OLED_RST_PIN);
    GPIO_OUT_W1TC_REG = (1 << OLED_RST_PIN);
    baremetal_delay_us(10000);
    GPIO_OUT_W1TS_REG = (1 << OLED_RST_PIN);
    baremetal_delay_us(150000);
}

// ==========================================
// OLED – KIRIM COMMAND / DATA
// ==========================================
void oled_cmd(uint8_t cmd) {
    i2c_start();
    i2c_write_byte(OLED_ADDR);
    i2c_write_byte(0x00);
    i2c_write_byte(cmd);
    i2c_stop();
}

void oled_write_data_buffer(const uint8_t *data, uint16_t len) {
    i2c_start();
    if (!i2c_write_byte(OLED_ADDR)) { i2c_stop(); return; }
    if (!i2c_write_byte(0x40))     { i2c_stop(); return; }
    for (uint16_t i = 0; i < len; i++) {
        if (!i2c_write_byte(data[i])) {
            i2c_stop();
            return;
        }
    }
    i2c_stop();
}

void oled_set_cursor(uint8_t col, uint8_t page) {
    oled_cmd(0xB0 + page);
    oled_cmd(0x00 | (col & 0x0F));
    oled_cmd(0x10 | ((col >> 4) & 0x0F));
}

// ==========================================
// OLED – RESET SOFTWARE & INIT
// ==========================================
void oled_software_reset() {
    oled_cmd(0xAE);
    oled_cmd(0xD5); oled_cmd(0x80);
    oled_cmd(0xA8); oled_cmd(0x3F);
    oled_cmd(0xD3); oled_cmd(0x00);
    oled_cmd(0x40);
    oled_cmd(0xA1);
    oled_cmd(0xC8);
    oled_cmd(0xDA); oled_cmd(0x12);
    oled_cmd(0x81); oled_cmd(0x7F);
    oled_cmd(0xA4);
    oled_cmd(0xA6);
    oled_cmd(0xD5); oled_cmd(0x80);
    oled_cmd(0x8D); oled_cmd(0x14);
    oled_cmd(0x20); oled_cmd(0x00);
}

void oled_init() {
    oled_hardware_reset();
    oled_software_reset();
    oled_clear();
    oled_cmd(0xAF);
    baremetal_delay_us(100000);
}

void oled_clear() {
    for (uint8_t p = 0; p < 8; p++) {
        oled_set_cursor(0, p);
        static const uint8_t zeros[128] = {0};
        oled_write_data_buffer(zeros, 128);
    }
}

void oled_clear_eye_area() {
    for (uint8_t p = EYE_PAGE_START; p < EYE_PAGE_START + 3; p++) {
        oled_set_cursor(0, p);
        static const uint8_t zeros[128] = {0};
        oled_write_data_buffer(zeros, 128);
    }
}

// ==========================================
// FUNGSI GAMBAR MATA
// ==========================================
void draw_eyes_with_offset(int8_t offset) {
    uint8_t x_left  = EYE_LEFT_X + offset;
    uint8_t x_right = EYE_RIGHT_X + offset;
    for (uint8_t p = 0; p < 3; p++) {
        oled_set_cursor(x_left, EYE_PAGE_START + p);
        oled_write_data_buffer(eye_open[p], 24);
        oled_set_cursor(x_right, EYE_PAGE_START + p);
        oled_write_data_buffer(eye_open[p], 24);
    }
}

void display_phase(AnimState phase) {
    const uint8_t (*bitmap)[24] = nullptr;
    switch (phase) {
        case IDLE_OPEN:   case OPENING:   case BLINK_OPEN:  case ACCEL_OPENING: bitmap = eye_open;   break;
        case HALF_CLOSING:case BLINK_HALF: case ACCEL_CLOSING: bitmap = eye_half;   break;
        case FULLY_CLOSED:case BLINK_CLOSED: case ACCEL_CLOSED: bitmap = eye_closed; break;
        default: return;
    }
    if (bitmap) {
        oled_clear_eye_area();
        for (uint8_t p = 0; p < 3; p++) {
            oled_set_cursor(EYE_LEFT_X, EYE_PAGE_START + p);
            oled_write_data_buffer(bitmap[p], 24);
            oled_set_cursor(EYE_RIGHT_X, EYE_PAGE_START + p);
            oled_write_data_buffer(bitmap[p], 24);
        }
    }
}

void display_look_phase(AnimState look_state) {
    oled_clear_eye_area();
    switch (look_state) {
        case LOOK_RIGHT:    draw_eyes_with_offset(8);  break;
        case LOOK_CENTER_R:
        case LOOK_CENTER_L: draw_eyes_with_offset(0);  break;
        case LOOK_LEFT:     draw_eyes_with_offset(-8); break;
        default: break;
    }
}

// ==========================================
// UBAH KECEPATAN I2C
// ==========================================
void set_i2c_speed(bool slow) {
    if (slow) {
        i2c_delay_low_cycles = 2 * 240;   // 2 µs
        i2c_delay_high_cycles = 5 * 240;  // 5 µs
    } else {
        // Mode cepat: ≈ 500 kHz
        i2c_delay_low_cycles = 1 * 240;   // 1 µs
        i2c_delay_high_cycles = 1 * 240;  // 1 µs
    }
}

// ==========================================
// FUNGSI MPU-6050 (Hardware I2C)
// ==========================================
bool mpu6050_write_reg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return (Wire.endTransmission() == 0);
}

uint8_t mpu6050_read_reg(uint8_t reg) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)1);
  if (Wire.available()) return Wire.read();
  return 0xFF;
}

bool mpu6050_read_bytes(uint8_t reg, uint8_t* buffer, uint8_t len) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(MPU6050_ADDR, len);
  for (uint8_t i = 0; i < len; i++) {
    if (Wire.available()) buffer[i] = Wire.read();
    else return false;
  }
  return true;
}

bool init_mpu6050() {
  Serial.begin(115200);
  delay(100);
  Serial.println("Initializing MPU-6050...");
  pinMode(GY87_PWR_PIN, OUTPUT);
  digitalWrite(GY87_PWR_PIN, HIGH);
  delay(100);
  Wire.begin(MPU6050_SDA, MPU6050_SCL);
  Wire.setClock(400000);
  delay(100);

  uint8_t whoami = mpu6050_read_reg(REG_WHO_AM_I);
  if (whoami != 0x68 && whoami != 0x69) {
    Serial.println("MPU-6050 not found!");
    return false;
  }
  mpu6050_write_reg(REG_PWR_MGMT_1, 0x80); delay(100);
  mpu6050_write_reg(REG_PWR_MGMT_1, 0x00); delay(100);
  mpu6050_write_reg(REG_ACCEL_CONFIG, 0x10); delay(10);
  mpu6050_write_reg(REG_GYRO_CONFIG, 0x00); delay(10);
  Serial.println("MPU-6050 ready.");
  return true;
}

float get_accel_magnitude() {
  if (!mpu_initialized) return -1.0;
  uint8_t accel_data[6];
  if (!mpu6050_read_bytes(REG_ACCEL_XOUT_H, accel_data, 6)) return -1.0;
  int16_t ax = (int16_t)(accel_data[0] << 8 | accel_data[1]);
  int16_t ay = (int16_t)(accel_data[2] << 8 | accel_data[3]);
  int16_t az = (int16_t)(accel_data[4] << 8 | accel_data[5]);
  float ax_g = ax / 4096.0;
  float ay_g = ay / 4096.0;
  float az_g = az / 4096.0;
  return sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
}

// ==========================================
// SETUP
// ==========================================
void setup() {
    pinMode(SDA_PIN, INPUT_PULLUP);
    pinMode(SCL_PIN, INPUT_PULLUP);
    GPIO_ENABLE_W1TS_REG = (1 << LED_PIN);
    GPIO_OUT_W1TC_REG = (1 << LED_PIN);
    GPIO_ENABLE_W1TC_REG = (1 << BTN_PIN); // input

    // === OLED inisialisasi dengan timing lambat (aman) ===
    oled_init();
    display_phase(IDLE_OPEN);

    // === Setelah OLED siap, percepat komunikasi I2C ===
    set_i2c_speed(false);  // false = cepat (1 µs / 1 µs)

    // === MPU-6050 ===
    mpu_initialized = init_mpu6050();
    if (mpu_initialized) {
        for (int i = 0; i < 3; i++) {
            GPIO_OUT_W1TS_REG = (1 << LED_PIN); delay(100);
            GPIO_OUT_W1TC_REG = (1 << LED_PIN); delay(100);
        }
    } else {
        while (1) {
            GPIO_OUT_W1TS_REG = (1 << LED_PIN); delay(500);
            GPIO_OUT_W1TC_REG = (1 << LED_PIN); delay(500);
        }
    }
}

// ==========================================
// LOOP UTAMA (dipercepat dengan delay(1))
// ==========================================
void loop() {
    bool btn = !(GPIO_IN_REG & (1 << BTN_PIN));
    bool press_edge = btn && !prev_button;
    bool release_edge = !btn && prev_button;

    float accel_mag = get_accel_magnitude();
    bool high_accel = false;
    if (accel_mag > 0) {
        high_accel = (accel_mag > ACCEL_THRESHOLD_HIGH || accel_mag < ACCEL_THRESHOLD_LOW);
    }

    // Deteksi akselerasi tinggi (falling/shock)
    if (!animating && high_accel && !was_above_threshold) {
        animating = true;
        accel_triggered = true;
        state = ACCEL_CLOSING;
        phase_start_time = get_ccount();
        phase_duration = ACCEL_CLOSING_TIME;
        GPIO_OUT_W1TS_REG = (1 << LED_PIN);
        display_phase(ACCEL_CLOSING);
    }

    if (high_accel) {
        was_above_threshold = true;
        stable_start_time = 0;
    } else if (was_above_threshold && !high_accel) {
        if (stable_start_time == 0) stable_start_time = get_ccount();
    }

    // Tombol ditekan
    if (!animating && press_edge) {
        animating = true;
        accel_triggered = false;
        state = HALF_CLOSING;
        phase_start_time = get_ccount();
        phase_duration = 150000;
        press_start_time = phase_start_time;
        do_look = false;
        GPIO_OUT_W1TS_REG = (1 << LED_PIN);
        display_phase(HALF_CLOSING);
    }

    // Tombol dilepas
    if (animating && !accel_triggered && release_edge) {
        uint32_t press_duration = (get_ccount() - press_start_time) / 240;
        if (press_duration >= 1000000) do_look = true;
        state = OPENING;
        phase_start_time = get_ccount();
        phase_duration = 100000;
        display_phase(OPENING);
    }

    // Update state animasi
    if (animating) {
        uint32_t now = get_ccount();
        uint32_t elapsed_us = (now - phase_start_time) / 240;

        // Jika mata tertutup karena akselerasi, cek kestabilan
        if (state == ACCEL_CLOSED && accel_triggered) {
            if (!high_accel && stable_start_time > 0) {
                uint32_t stable_time = (now - stable_start_time) / 240;
                if (stable_time >= STABLE_TIME_US) {
                    state = ACCEL_OPENING;
                    phase_start_time = now;
                    phase_duration = ACCEL_OPENING_TIME;
                    display_phase(ACCEL_OPENING);
                    was_above_threshold = false;
                    stable_start_time = 0;
                }
            }
        }

        // Pergantian fase berdasarkan waktu
        if (elapsed_us >= phase_duration) {
            switch (state) {
                case HALF_CLOSING:
                    state = FULLY_CLOSED;
                    display_phase(FULLY_CLOSED);
                    break;
                case ACCEL_CLOSING:
                    state = ACCEL_CLOSED;
                    display_phase(ACCEL_CLOSED);
                    break;
                case ACCEL_CLOSED: break;
                case ACCEL_OPENING:
                    animating = false;
                    accel_triggered = false;
                    state = IDLE_OPEN;
                    GPIO_OUT_W1TC_REG = (1 << LED_PIN);
                    break;
                case OPENING:
                    if (do_look) {
                        state = LOOK_RIGHT;
                        phase_duration = 300000;
                        display_look_phase(LOOK_RIGHT);
                    } else {
                        animating = false;
                        state = IDLE_OPEN;
                        GPIO_OUT_W1TC_REG = (1 << LED_PIN);
                    }
                    break;
                case LOOK_RIGHT:
                    state = LOOK_CENTER_R;
                    phase_duration = 300000;
                    display_look_phase(LOOK_CENTER_R);
                    break;
                case LOOK_CENTER_R:
                    state = LOOK_LEFT;
                    phase_duration = 300000;
                    display_look_phase(LOOK_LEFT);
                    break;
                case LOOK_LEFT:
                    state = LOOK_CENTER_L;
                    phase_duration = 300000;
                    display_look_phase(LOOK_CENTER_L);
                    break;
                case LOOK_CENTER_L:
                    state = BLINK_HALF;
                    phase_duration = 100000;
                    display_phase(BLINK_HALF);
                    break;
                case BLINK_HALF:
                    state = BLINK_CLOSED;
                    phase_duration = 100000;
                    display_phase(BLINK_CLOSED);
                    break;
                case BLINK_CLOSED:
                    state = BLINK_OPEN;
                    phase_duration = 100000;
                    display_phase(BLINK_OPEN);
                    break;
                case BLINK_OPEN:
                    animating = false;
                    state = IDLE_OPEN;
                    GPIO_OUT_W1TC_REG = (1 << LED_PIN);
                    break;
                default: break;
            }
            phase_start_time = now;
        }
    }

    prev_button = btn;
    delay(1);  // loop ~1000 Hz, dulu delay(10)
}