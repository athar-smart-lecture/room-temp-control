/* =====================================================================
 *  Smart Room Temperature Control  -  DHT11 + OLED version
 *  Automatic Control course project  |  Arduino Nano (ATmega328P)
 *
 *  Sensor   : DHT11 -> D2
 *  Heater   : 12 V relay module -> D8
 *  Fan      : TIP122 (PWM) -> D9
 *  Display  : 128x64 I2C OLED -> A4 (SDA), A5 (SCL), address 0x3C
 *  Setpoint : 10k potentiometer on A0 (20 .. 34 C dial)
 *
 *  Control law : on/off (bang-bang) with the original 1 C hysteresis,
 *                one sensor sample every 2 s, and a non-blocking millis()
 *                scheduler (no delay() in loop).
 *
 *  Libraries (Arduino IDE > Library Manager):
 *    - DHT sensor library (Adafruit)
 *    - Adafruit Unified Sensor (Adafruit, dependency)
 *    - U8g2 (olikraus)
 * ===================================================================== */

#include <Wire.h>
#include <U8g2lib.h>
#include <DHT.h>

/* ------------------------- hardware pins ------------------------- */
#define DHT_PIN        2          /* DHT11 data line                  */
#define DHT_MODEL      DHT11
#define RELAY_PIN      8          /* heater, relay module IN          */
#define FAN_PIN        9          /* TIP122 base, PWM (Timer1)        */
#define POT_PIN        A0         /* setpoint potentiometer wiper     */
#define OLED_ADDR      0x3C       /* 7-bit I2C address                */

/* Most relay modules switch ON when the input is LOW.
   If your module is active HIGH, set this to 0.                      */
#define RELAY_ACTIVE_LOW 1

/* ----------------------- control settings ------------------------ */
#define SP_MIN         20         /* pot fully counter-clockwise, C   */
#define SP_MAX         34         /* pot fully clockwise, C           */
#define HYST            1         /* hysteresis, 1 C = one DHT11 step */
#define FAN_SPAN        3         /* C above fan start for full speed */
#define FAN_MIN_DUTY   80         /* lowest PWM that still spins it   */
#define SAMPLE_MS    2000UL       /* DHT11 needs >= 1 s between reads */
#define DISPLAY_MS     400UL      /* display refresh period           */
#define SPLASH_MS    1200UL       /* startup message on the OLED      */

/* Display constructor switch: use exactly one line below.
   This active SSD1306 line is for the confirmed 0.96 inch panel.
   If using the 1.3 inch SH1106 panel instead, swap the comment markers. */
U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);  // active: SSD1306 0.96 inch
// U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE); // alternative: SH1106 1.3 inch

DHT dht(DHT_PIN, DHT_MODEL);

/* --------------------------- state ------------------------------ */
bool  heaterOn  = false;
int   fanDuty   = 0;
int   setpoint  = 25;
int   tempC     = 0;
int   humid     = 0;
bool  sensorOk  = true;
unsigned long tSample = 0;
unsigned long tDisplay = 0;
unsigned long tSplash = 0;

/* --------------------------- helpers ---------------------------- */

/* Drive the relay with the correct polarity. */
void relayWrite(bool on) {
#if RELAY_ACTIVE_LOW
  digitalWrite(RELAY_PIN, on ? LOW : HIGH);
#else
  digitalWrite(RELAY_PIN, on ? HIGH : LOW);
#endif
}

/* Setpoint dial: 0..1023 from the pot -> SP_MIN..SP_MAX degrees. */
int readSetpoint() {
  int raw = analogRead(POT_PIN);      /* wiper of the setpoint dial   */
  return map(raw, 0, 1023, SP_MIN, SP_MAX);
}

/* ------------------------- control logic ------------------------- */
/* Runs on every new sample. Pure decision code, no waiting. */
void controlStep() {
  if (!sensorOk) {
    /* Sensor fault: fail safe. Heater off, fan off. */
    heaterOn = false;
    fanDuty  = 0;
  } else {
    /* ---- heater: ON at (SP-1) or below, OFF at SP or above ---- */
    if (tempC <= setpoint - HYST)      heaterOn = true;
    else if (tempC >= setpoint)        heaterOn = false;
    /* inside the 1 C band the heater keeps its previous state */

    /* ---- fan: ON at (SP+2) or above, OFF at (SP+1) or below ---- */
    if (tempC >= setpoint + HYST + 1) {
      int err = tempC - (setpoint + HYST);          /* 1, 2, 3 ...  */
      fanDuty = FAN_MIN_DUTY + (err * (255 - FAN_MIN_DUTY)) / FAN_SPAN;
      if (fanDuty > 255) fanDuty = 255;
    } else if (tempC <= setpoint + HYST) {
      fanDuty = 0;
    }

    /* ---- interlock: never heat and cool at the same time ------ */
    if (heaterOn) fanDuty = 0;
  }

  relayWrite(heaterOn);
  analogWrite(FAN_PIN, fanDuty);
}

/* ---------------------------- display --------------------------- */
void drawDisplay() {
  char tempText[12];
  char line[24];

  oled.clearBuffer();
  if (!sensorOk) {
    oled.setFont(u8g2_font_7x14_tf);
    oled.drawStr(0, 17, "SENSOR ERROR");
    oled.setFont(u8g2_font_6x10_tf);
    snprintf(line, sizeof(line), "SP: %d C", setpoint);
    oled.drawStr(0, 37, line);
    oled.drawStr(0, 57, "SAFE OFF");
  } else {
    /* Large temperature, with the degree symbol rendered as UTF-8. */
    snprintf(tempText, sizeof(tempText), "%d\xC2\xB0C", tempC);
    oled.setFont(u8g2_font_logisoso24_tf);
    oled.drawUTF8(0, 27, tempText);

    oled.setFont(u8g2_font_6x10_tf);
    snprintf(line, sizeof(line), "H:%d%%", humid);
    oled.drawStr(88, 24, line);

    snprintf(line, sizeof(line), "SP: %d C", setpoint);
    oled.drawStr(0, 43, line);

    if (heaterOn) {
      oled.drawStr(0, 61, "HEAT");
    } else if (fanDuty > 0) {
      snprintf(line, sizeof(line), "FAN %d%%", (fanDuty * 100) / 255);
      oled.drawStr(0, 61, line);
    } else {
      oled.drawStr(0, 61, "IDLE");
    }
  }
  oled.sendBuffer();
}

/* ---------------------------- setup ----------------------------- */
void setup() {
  pinMode(RELAY_PIN, OUTPUT);
  relayWrite(false);                  /* heater OFF first, always     */
  pinMode(FAN_PIN, OUTPUT);
  analogWrite(FAN_PIN, 0);

  Serial.begin(9600);
  dht.begin();

  oled.setI2CAddress(OLED_ADDR << 1); /* U8g2 takes the 8-bit address */
  oled.begin();
  oled.clearBuffer();
  oled.setFont(u8g2_font_7x14_tf);
  oled.drawStr(0, 22, "Room Temp Control");
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 45, "DHT11 ready");
  oled.sendBuffer();

  tSplash = millis();
  tDisplay = millis();
  tSample = millis() - SAMPLE_MS;     /* force a sample on the 1st loop */
}

/* ----------------------------- loop ----------------------------- */
void loop() {
  unsigned long now = millis();

  /* ---- 1) sample the sensor and run the control law ------------ */
  if (now - tSample >= SAMPLE_MS) {
    tSample = now;

    float t = dht.readTemperature();   /* one transaction on the bus */
    float h = dht.readHumidity();      /* served from the same read  */

    if (isnan(t) || isnan(h)) {
      sensorOk = false;                /* keep last values, safe off */
    } else {
      sensorOk = true;
      tempC = (int)(t + 0.5);          /* DHT11 resolution is 1 C    */
      humid = (int)(h + 0.5);
    }

    setpoint = readSetpoint();
    controlStep();

    /* ---- 2) one line on the serial monitor for the report ------ */
    Serial.print("T=");      Serial.print(tempC);
    Serial.print("C  H=");   Serial.print(humid);
    Serial.print("%  SP=");  Serial.print(setpoint);
    Serial.print("C  ");     Serial.print(heaterOn ? "HEAT" : "----");
    Serial.print("  fan=");  Serial.print((fanDuty * 100) / 255);
    Serial.println("%");
  }

  /* ---- 3) redraw the full-buffer OLED at the existing interval -- */
  if (now - tSplash >= SPLASH_MS && now - tDisplay >= DISPLAY_MS) {
    tDisplay = now;
    drawDisplay();
  }
}
