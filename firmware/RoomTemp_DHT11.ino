/* =====================================================================
 *  Smart Room Temperature Control  -  DHT11 version
 *  Automatic Control course project  |  Arduino Nano (ATmega328P)
 *
 *  Sensor   : DHT11  (temperature 0..50 C, 1 C resolution, +/-2 C)
 *  Heater   : 2 x 10R 10W resistors  ->  12 V relay module  ->  D8
 *  Fan      : 12 V fan  ->  TIP122 (PWM)  ->  D9
 *  Display  : LCD1602 + PCF8574 I2C backpack  ->  A4 (SDA), A5 (SCL)
 *  Setpoint : 10k potentiometer on A0   (20 .. 34 C)
 *
 *  Control law : on/off (bang-bang) with 1 C hysteresis on both
 *                actuators, one sensor sample every 2 s, and a
 *                non-blocking millis() scheduler (no delay() in loop).
 *
 *  Libraries (Arduino IDE > Library Manager):
 *    - DHT sensor library            (Adafruit)
 *    - Adafruit Unified Sensor       (Adafruit, dependency)
 *    - LiquidCrystal I2C             (Frank de Brabander)
 * ===================================================================== */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>

/* ------------------------- hardware pins ------------------------- */
#define DHT_PIN        2          /* DHT11 data line                  */
#define DHT_MODEL      DHT11
#define RELAY_PIN      8          /* heater, relay module IN          */
#define FAN_PIN        9          /* TIP122 base, PWM (Timer1)        */
#define POT_PIN        A0         /* setpoint potentiometer wiper     */
#define LCD_ADDR       0x27       /* 0x27 = PCF8574, 0x3F = PCF8574A  */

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
#define LCD_MS        400UL       /* display refresh period           */
#define SPLASH_MS    1200UL       /* startup message on the LCD       */

LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);
DHT dht(DHT_PIN, DHT_MODEL);

/* --------------------------- state ------------------------------ */
bool  heaterOn  = false;
int   fanDuty   = 0;
int   setpoint  = 25;
int   tempC     = 0;
int   humid     = 0;
bool  sensorOk  = true;
unsigned long tSample = 0;
unsigned long tLcd    = 0;
unsigned long tSplash = 0;
char  line1[17], line2[17], old1[17] = "", old2[17] = "";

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
  int raw = analogRead(POT_PIN);
  return map(raw, 0, 1023, SP_MIN, SP_MAX);
}

/* Pad a string with spaces up to 16 characters, so that no leftover
   character from a longer previous message stays on the LCD. */
void pad16(char *s) {
  int n = (int)strlen(s);
  while (n < 16) s[n++] = ' ';
  s[16] = '\0';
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
void updateLcd() {
  if (!sensorOk) {
    snprintf(line1, sizeof(line1), "SENSOR ERROR");
    snprintf(line2, sizeof(line2), "SP:%2d  SAFE OFF", setpoint);
  } else {
    snprintf(line1, sizeof(line1), "T:%2dC H:%2d%%", tempC, humid);
    if (heaterOn)
      snprintf(line2, sizeof(line2), "SP:%2d HEAT ON", setpoint);
    else if (fanDuty > 0)
      snprintf(line2, sizeof(line2), "SP:%2d FAN %3d%%", setpoint,
               (fanDuty * 100) / 255);
    else
      snprintf(line2, sizeof(line2), "SP:%2d IDLE", setpoint);
  }
  pad16(line1);
  pad16(line2);

  if (strcmp(line1, old1) != 0) {
    lcd.setCursor(0, 0);
    lcd.print(line1);
    strcpy(old1, line1);
  }
  if (strcmp(line2, old2) != 0) {
    lcd.setCursor(0, 1);
    lcd.print(line2);
    strcpy(old2, line2);
  }
}

/* ---------------------------- setup ----------------------------- */
void setup() {
  pinMode(RELAY_PIN, OUTPUT);
  relayWrite(false);                  /* heater OFF first, always     */
  pinMode(FAN_PIN, OUTPUT);
  analogWrite(FAN_PIN, 0);

  Serial.begin(9600);
  dht.begin();

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Room Temp Control");
  lcd.setCursor(0, 1);
  lcd.print("DHT11  ready");

  tSplash = millis();
  tLcd    = millis();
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

  /* ---- 3) refresh the LCD (only changed characters are sent) --- */
  if (now - tSplash >= SPLASH_MS && now - tLcd >= LCD_MS) {
    tLcd = now;
    updateLcd();
  }
}
