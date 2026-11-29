// ESP32-S3 port of the original BC170725.c firmware.
#include <Arduino.h>
#include <Wire.h>
#include <OneWire.h>
#include <esp_random.h>
#include <string.h>

// pins (ESP32-S3 DevKit, proposed wiring)
const int PIN_HC595_LATCH = 4;
const int PIN_HC595_CLOCK = 5;
const int PIN_HC595_DATA = 6;
const int PIN_KEY1 = 7;
const int PIN_KEY2 = 15;
const int PIN_DS3231_SDA = 8;
const int PIN_DS3231_SCL = 9;
const int PIN_DS18B20 = 16;
const int PIN_ENCODER_A = 17;
const int PIN_ENCODER_B = 18;

const uint8_t DS3231_ADDR = 0x68;
const uint8_t DOT = 10;
const uint8_t BLANK = 11;
const uint32_t DEBOUNCE_MS = 20;
const uint32_t LONG_PRESS_MS = 1000;
const uint32_t RANDOM_DURATION_MS = 5000;
const uint32_t RANDOM_STEP_MS = 60;
const uint32_t REFRESH_STEP_MS = 100;
const uint32_t REFRESH_DURATION_MS = 5000;
const uint32_t TEMP_CONVERT_MS = 750;
const uint32_t RTC_READ_MS = 200;
const int RANDOM_MIN_FIRST = 0;
const int RANDOM_MAX_FIRST = 2;
const int ENCODER_STEPS = 4;
const int ENCODER_DIRECTION = 1;

OneWire sensor(PIN_DS18B20);
uint8_t rtime[3] = {0, 0, 0}; // second, minute, hour
uint8_t rdate[3] = {1, 1, 26}; // day, month, year (2000-2099)
uint8_t numbuff[7] = {0, 3, 3, 7, 1, 8, 7};
uint8_t datbuff[8];
uint8_t disbuff[11];
uint8_t lastFrame[11];
bool frameSent = false;
uint8_t flagd = 0; // three clocks, number, date, temperature
bool flags = false;
int wei = 0;
bool rtcValid = false;
bool rtcNeedsSet = false;
uint32_t lastRtcReadMs = 0;
uint32_t lastRefreshMinute = 0xFFFFFFFFUL;

bool randomActive = false;
uint32_t randomStartMs = 0;
uint32_t randomLastStepMs = 0;
bool flaga = false;
uint32_t refreshStartMs = 0;

bool tempValid = false;
bool tempConverting = false;
uint32_t tempStartMs = 0;
uint32_t tempRetryMs = 0;
int16_t rawTemp = 0;

const int buttonPins[2] = {PIN_KEY1, PIN_KEY2};
int buttonRaw[2] = {HIGH, HIGH};
int buttonStable[2] = {HIGH, HIGH};
uint32_t buttonChanged[2] = {0, 0};
uint32_t key2DownMs = 0;
bool key2LongHandled = false;
int encoderLast = 3;
int encoderCount = 0;

// send display data, most significant bit first
void HC595_WDat(uint8_t dat)
{
    for (int i = 0; i < 8; i++)
    {
        digitalWrite(PIN_HC595_CLOCK, LOW);
        digitalWrite(PIN_HC595_DATA, (dat & 0x80) != 0);
        digitalWrite(PIN_HC595_CLOCK, HIGH);
        dat <<= 1;
    }
    digitalWrite(PIN_HC595_CLOCK, LOW);
}

void encodeDisplay()
{
    memset(disbuff, 0, sizeof(disbuff));
    for (int i = 0; i < 8; i++)
    {
        int digit = datbuff[i];
        if (digit > DOT)
        {
            continue;
        }
        if (digit < 10)
        {
            digit = (digit + 9) % 10;
        }
        int bit = i * 11 + digit;
        disbuff[bit / 8] |= 1U << (bit % 8);
    }
}

void display()
{
    encodeDisplay();
    if (frameSent && memcmp(disbuff, lastFrame, sizeof(disbuff)) == 0)
    {
        return;
    }
    digitalWrite(PIN_HC595_LATCH, LOW);
    for (int i = 0; i < 11; i++)
    {
        HC595_WDat(disbuff[i]);
    }
    digitalWrite(PIN_HC595_LATCH, HIGH);
    memcpy(lastFrame, disbuff, sizeof(disbuff));
    frameSent = true;
}

uint8_t bcdToDec(uint8_t val)
{
    return (val / 16) * 10 + val % 16;
}

uint8_t decToBcd(uint8_t val)
{
    return (val / 10) * 16 + val % 10;
}

bool validBcd(uint8_t val)
{
    return (val & 15) <= 9 && (val >> 4) <= 9;
}

int daysInMonth(int month, int year)
{
    const int days[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
    if (month < 1 || month > 12)
    {
        return 0;
    }
    if (month == 2 && year % 4 == 0)
    {
        return 29;
    }
    return days[month - 1];
}

bool validDate(const uint8_t d[])
{
    return d[2] <= 99 && d[0] >= 1 && d[0] <= daysInMonth(d[1], d[2]);
}

bool validTime(const uint8_t t[])
{
    return t[0] < 60 && t[1] < 60 && t[2] < 24;
}

int weekday(const uint8_t d[])
{
    int total = 6; // 2000-01-01 was Saturday; Sunday = 1
    for (int y = 0; y < d[2]; y++)
    {
        total += 365;
        if (y % 4 == 0) total++;
    }
    for (int m = 1; m < d[1]; m++)
    {
        total += daysInMonth(m, d[2]);
    }
    return (total + d[0] - 1) % 7 + 1;
}

// RTC reads and writes report bus errors
bool rtcRead(uint8_t reg, uint8_t data[], int count)
{
    Wire.beginTransmission(DS3231_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(DS3231_ADDR, (uint8_t)count) != (size_t)count) return false;
    for (int i = 0; i < count; i++)
    {
        if (!Wire.available()) return false;
        data[i] = Wire.read();
    }
    return true;
}

bool rtcWrite(uint8_t reg, const uint8_t data[], int count)
{
    Wire.beginTransmission(DS3231_ADDR);
    Wire.write(reg);
    for (int i = 0; i < count; i++) Wire.write(data[i]);
    return Wire.endTransmission() == 0;
}

bool DS3231_WTime(const uint8_t t[])
{
    if (!validTime(t)) return false;
    uint8_t data[3] = {decToBcd(t[0]), decToBcd(t[1]), decToBcd(t[2])};
    return rtcWrite(0, data, 3);
}

bool DS3231_WDate(const uint8_t d[])
{
    if (!validDate(d)) return false;
    uint8_t data[4] = {(uint8_t)weekday(d), decToBcd(d[0]), decToBcd(d[1]), decToBcd(d[2])};
    return rtcWrite(3, data, 4);
}

bool DS3231_RTime()
{
    uint8_t b[7];
    uint8_t status;
    if (!rtcRead(0x0F, &status, 1)) return false;
    if (status & 0x80)
    {
        rtcNeedsSet = true;
        return false;
    }
    rtcNeedsSet = false;
    if (!rtcRead(0, b, 7)) return false;
    uint8_t h = b[2] & 0x3F;
    if (b[2] & 0x40)
    {
        h = b[2] & 0x1F;
        if (!validBcd(h) || bcdToDec(h) < 1 || bcdToDec(h) > 12) return false;
        h = bcdToDec(h) % 12;
        if (b[2] & 0x20) h += 12;
    }
    else
    {
        if (!validBcd(h)) return false;
        h = bcdToDec(h);
    }
    if ((b[5] & 0x80) || !validBcd(b[0] & 0x7F) || !validBcd(b[1] & 0x7F) ||
        !validBcd(b[4] & 0x3F) || !validBcd(b[5] & 0x1F) || !validBcd(b[6])) return false;
    uint8_t t[3] = {bcdToDec(b[0] & 0x7F), bcdToDec(b[1] & 0x7F), h};
    uint8_t d[3] = {bcdToDec(b[4] & 0x3F), bcdToDec(b[5] & 0x1F), bcdToDec(b[6])};
    if (!validTime(t) || !validDate(d)) return false;
    memcpy(rtime, t, 3);
    memcpy(rdate, d, 3);
    return true;
}

// only set a stopped clock, using the sketch's build time
bool DS3231_Init()
{
    uint8_t status;
    if (!rtcRead(0x0F, &status, 1)) return false;
    if (!(status & 0x80)) return DS3231_RTime();
    rtcNeedsSet = true;
    const char *months = "JanFebMarAprMayJunJulAugSepOctNovDec";
    const char *date = __DATE__;
    const char *time = __TIME__;
    uint8_t t[3] = {(uint8_t)((time[6]-'0')*10+time[7]-'0'),
                    (uint8_t)((time[3]-'0')*10+time[4]-'0'),
                    (uint8_t)((time[0]-'0')*10+time[1]-'0')};
    uint8_t d[3] = {0,0,(uint8_t)((date[9]-'0')*10+date[10]-'0')};
    d[0] = date[5]-'0';
    if (date[4] != ' ') d[0] += (date[4]-'0')*10;
    for (int i = 0; i < 12; i++)
    {
        if (strncmp(date, months + i*3, 3) == 0) d[1] = i+1;
    }
    uint8_t control;
    if (!rtcRead(0x0E, &control, 1)) return false;
    control &= 0x7F;
    if (!rtcWrite(0x0E, &control, 1)) return false;
    if (!DS3231_WTime(t) || !DS3231_WDate(d)) return false;
    status &= 0x7F;
    if (!rtcWrite(0x0F, &status, 1)) return false;
    Serial.println("RTC initialized from build time; check local time.");
    return DS3231_RTime();
}

// temperature conversion runs without a long delay
void updateTemperature(uint32_t now)
{
    if (!tempConverting)
    {
        if (now - tempRetryMs < 1000) return;
        tempRetryMs = now;
        if (!sensor.reset())
        {
            tempValid = false;
            return;
        }
        sensor.skip();
        sensor.write(0x44);
        tempStartMs = millis();
        tempConverting = true;
        return;
    }
    if (now - tempStartMs < TEMP_CONVERT_MS) return;
    tempConverting = false;
    tempValid = false;
    if (!sensor.reset()) return;
    sensor.skip();
    sensor.write(0xBE);
    uint8_t data[9];
    for (int i = 0; i < 9; i++) data[i] = sensor.read();
    if (OneWire::crc8(data, 8) != data[8]) return;
    // reject a stuck-low bus and invalid DS18B20 configuration
    if ((data[4] & 0x9F) != 0x1F || data[5] != 0xFF || data[7] != 0x10) return;
    int16_t raw = (int16_t)((uint16_t)data[1] << 8 | data[0]);
    if (raw < -55*16 || raw > 125*16) return;
    rawTemp = raw;
    tempValid = true;
}

void showTimeMode()
{
    if (!rtcValid && !flags) return;
    if (flagd == 0)
    {
        datbuff[0] = rtime[2]/10;
        datbuff[1] = rtime[2]%10;
        datbuff[2] = DOT;
        datbuff[3] = rtime[1]/10;
        datbuff[4] = rtime[1]%10;
        datbuff[5] = DOT;
        datbuff[6] = rtime[0]/10;
        datbuff[7] = rtime[0]%10;
    }
    else
    {
        datbuff[0] = flagd-1;
        datbuff[1] = DOT;
        datbuff[2] = rtime[2]/10;
        datbuff[3] = rtime[2]%10;
        datbuff[4] = rtime[1]/10;
        datbuff[5] = rtime[1]%10;
        datbuff[6] = rtime[0]/10;
        datbuff[7] = rtime[0]%10;
    }
}

void showDateMode()
{
    if (!rtcValid && !flags) return;
    datbuff[0] = 2;
    datbuff[1] = 0;
    datbuff[2] = rdate[2]/10;
    datbuff[3] = rdate[2]%10;
    datbuff[4] = rdate[1]/10;
    datbuff[5] = rdate[1]%10;
    datbuff[6] = rdate[0]/10;
    datbuff[7] = rdate[0]%10;
}

void showNumberMode()
{
    datbuff[0] = numbuff[0];
    datbuff[1] = DOT;
    for (int i = 0; i < 6; i++) datbuff[i+2] = numbuff[i+1];
}

void showTempMode()
{
    if (!tempValid) return;
    int magnitude = rawTemp;
    if (magnitude < 0) magnitude = -magnitude;
    int whole = magnitude/16;
    int fraction = (magnitude%16)*625;
    int start = 0;
    // a leading dot marks negative temperatures; tubes have no minus sign
    if (rawTemp < 0)
    {
        datbuff[0] = DOT;
        start = 1;
    }
    else if (whole >= 100)
    {
        datbuff[0] = whole/100;
        start = 1;
    }
    datbuff[start] = (whole/10)%10;
    datbuff[start+1] = whole%10;
    datbuff[start+2] = DOT;
    datbuff[start+3] = fraction/1000;
    datbuff[start+4] = (fraction/100)%10;
    datbuff[start+5] = (fraction/10)%10;
    datbuff[start+6] = fraction%10;
    if (start == 0) datbuff[7] = 0;
}

void process()
{
    memset(datbuff, BLANK, sizeof(datbuff));
    if (flagd < 3) showTimeMode();
    else if (flagd == 3) showNumberMode();
    else if (flagd == 4) showDateMode();
    else if (flagd == 5) showTempMode();
}

void generateNumber()
{
    numbuff[0] = random(RANDOM_MIN_FIRST, RANDOM_MAX_FIRST+1);
    for (int i = 1; i < 7; i++) numbuff[i] = random(0, 10);
}

void startRandomAnimation()
{
    flags = false;
    flaga = false;
    flagd = 3;
    randomActive = true;
    randomStartMs = millis();
    randomLastStepMs = randomStartMs;
    generateNumber();
}

void updateRandomAnimation(uint32_t now)
{
    if (now - randomStartMs >= RANDOM_DURATION_MS)
    {
        generateNumber();
        randomActive = false;
    }
    else if (now - randomLastStepMs >= RANDOM_STEP_MS)
    {
        randomLastStepMs = now;
        generateNumber();
    }
}

int readEncoder()
{
    const int transitions[16] = {0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};
    int current = digitalRead(PIN_ENCODER_A)*2 + digitalRead(PIN_ENCODER_B);
    if (current != encoderLast)
    {
        if ((current ^ encoderLast) == 3) encoderCount = 0;
        else encoderCount += transitions[encoderLast*4+current];
        encoderLast = current;
    }
    if (encoderCount >= ENCODER_STEPS)
    {
        encoderCount = 0;
        return ENCODER_DIRECTION;
    }
    if (encoderCount <= -ENCODER_STEPS)
    {
        encoderCount = 0;
        return -ENCODER_DIRECTION;
    }
    return 0;
}

int wrap(int value, int change, int low, int high)
{
    value += change;
    if (value > high) return low;
    if (value < low) return high;
    return value;
}

void handleSettings(int change)
{
    if (change == 0) return;
    if (flagd < 3)
    {
        int field = 2-wei;
        int limit = 59;
        if (field == 2) limit = 23;
        rtime[field] = wrap(rtime[field], change, 0, limit);
    }
    else if (flagd == 3)
    {
        numbuff[wei] = wrap(numbuff[wei], change, 0, 9);
    }
    else if (flagd == 4)
    {
        if (wei == 0) rdate[2] = wrap(rdate[2], change, 0, 99);
        else if (wei == 1) rdate[1] = wrap(rdate[1], change, 1, 12);
        else rdate[0] = wrap(rdate[0], change, 1, daysInMonth(rdate[1], rdate[2]));
        int maxDay = daysInMonth(rdate[1], rdate[2]);
        if (rdate[0] > maxDay) rdate[0] = maxDay;
    }
}

bool saveSettings()
{
    if (flagd == 3) return true;
    if (rtcNeedsSet)
    {
        // save both fields before clearing an oscillator-stop error
        uint8_t status;
        uint8_t control;
        if (!rtcRead(0x0E, &control, 1) || !rtcRead(0x0F, &status, 1)) return false;
        control &= 0x7F;
        if (!rtcWrite(0x0E, &control, 1)) return false;
        if (!DS3231_WTime(rtime) || !DS3231_WDate(rdate)) return false;
        status &= 0x7F;
        if (!rtcWrite(0x0F, &status, 1)) return false;
        rtcNeedsSet = false;
    }
    else if (flagd < 3)
    {
        if (!DS3231_WTime(rtime)) return false;
    }
    else if (!DS3231_WDate(rdate)) return false;
    rtcValid = DS3231_RTime();
    return rtcValid;
}

void settingsPress()
{
    if (randomActive || flagd == 5) return;
    flaga = false;
    if (!flags)
    {
        if (flagd != 3) rtcValid = DS3231_RTime();
        flags = true;
        wei = 0;
        encoderCount = 0;
        return;
    }
    int fields = 3;
    if (flagd == 3) fields = 7;
    if (wei+1 < fields) wei++;
    else if (saveSettings()) flags = false;
    else Serial.println("RTC save failed; press KEY1 to retry.");
}

// debounce both edges; a hold never counts as a short press
void checkButtons(uint32_t now)
{
    for (int i = 0; i < 2; i++)
    {
        int raw = digitalRead(buttonPins[i]);
        if (raw != buttonRaw[i])
        {
            buttonRaw[i] = raw;
            buttonChanged[i] = now;
        }
        if (raw != buttonStable[i] && now-buttonChanged[i] >= DEBOUNCE_MS)
        {
            buttonStable[i] = raw;
            if (i == 0 && raw == LOW) settingsPress();
            if (i == 1 && raw == LOW)
            {
                key2DownMs = buttonChanged[i];
                key2LongHandled = false;
            }
            if (i == 1 && raw == HIGH && !key2LongHandled)
            {
                if (buttonChanged[i]-key2DownMs >= LONG_PRESS_MS)
                {
                    if (!randomActive) startRandomAnimation();
                }
                else if (!flags && !randomActive)
                {
                    flaga = false;
                    flagd = (flagd+1)%6;
                }
            }
        }
    }
    if (buttonStable[1] == LOW && buttonRaw[1] == LOW && !key2LongHandled && now-key2DownMs >= LONG_PRESS_MS)
    {
        key2LongHandled = true;
        if (!randomActive) startRandomAnimation();
    }
}

// one refresh per scheduled minute, even after changing modes
void scheduleRefresh(uint32_t now)
{
    if (!rtcValid || flags || randomActive || flaga || rtime[0] != 0) return;
    int minute = rtime[1];
    if (flagd < 3 && minute%10 != 5) return;
    if (flagd >= 3 && minute%5 != 0) return;
    uint32_t key = (((((uint32_t)rdate[2]*12+rdate[1])*32+rdate[0])*24+rtime[2])*60)+minute;
    if (key == lastRefreshMinute) return;
    lastRefreshMinute = key;
    refreshStartMs = now;
    flaga = true;
}

void setup()
{
    Serial.begin(115200);
    pinMode(PIN_HC595_LATCH, OUTPUT);
    pinMode(PIN_HC595_CLOCK, OUTPUT);
    pinMode(PIN_HC595_DATA, OUTPUT);
    digitalWrite(PIN_HC595_LATCH, LOW);
    digitalWrite(PIN_HC595_CLOCK, LOW);
    digitalWrite(PIN_HC595_DATA, LOW);
    memset(datbuff, BLANK, sizeof(datbuff));
    display();
    for (int i = 0; i < 2; i++) pinMode(buttonPins[i], INPUT_PULLUP);
    pinMode(PIN_ENCODER_A, INPUT_PULLUP);
    pinMode(PIN_ENCODER_B, INPUT_PULLUP);
    encoderLast = digitalRead(PIN_ENCODER_A)*2+digitalRead(PIN_ENCODER_B);
    Wire.begin(PIN_DS3231_SDA, PIN_DS3231_SCL, 100000);
    Wire.setTimeOut(20);
    randomSeed(esp_random());
    rtcValid = DS3231_Init();
    lastRtcReadMs = millis();
    tempRetryMs = millis()-1000;
    process();
    display();
}

void loop()
{
    uint32_t now = millis();
    checkButtons(now);
    int change = readEncoder();
    if (flags) handleSettings(change);
    else encoderCount = 0;
    if (!flags && !randomActive && now-lastRtcReadMs >= RTC_READ_MS)
    {
        lastRtcReadMs = now;
        rtcValid = DS3231_RTime();
        scheduleRefresh(now);
    }
    if (randomActive) updateRandomAnimation(millis());
    else updateTemperature(millis());
    if (flaga && millis()-refreshStartMs >= REFRESH_DURATION_MS) flaga = false;
    if (flaga)
    {
        int digit = ((millis()-refreshStartMs)/REFRESH_STEP_MS)%10;
        memset(datbuff, digit, sizeof(datbuff));
    }
    else process();
    display();
    delay(1);
}
