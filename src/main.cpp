#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include "Config.h"

// =====================================================
// Carrinho_ESP32C3_TX
// =====================================================
// Pacote UDP (mesmo do G29 + ganho):
//   S:<0-180>,A:<0-100>,F:<0-100>,R:<0|1>,G:<0-100>
//
// Throttle (1 pot):
//   acima do centro  → frente  (A>0, R=0)
//   centro           → neutro  (A=0, F=0, R=0)
//   abaixo do centro → ré      (A>0, R=1)
//
// Botões:
//   GYRO_UP / GYRO_DOWN → ajustam G (salvo na NVS)
//
// Serial: c=calibrar  s=mostrar  r=reset  h=ajuda
// =====================================================

WiFiUDP udp;
Preferences prefs;

unsigned long lastTx = 0;
unsigned long lastWifiTry = 0;
unsigned long lastBtnUp = 0;
unsigned long lastBtnDown = 0;

struct Calib {
    int steerMin;
    int steerCenter;
    int steerMax;
    int throttleMin;
    int throttleCenter;
    int throttleMax;
};

Calib cal;
int gyroGain = GYRO_GAIN_DEFAULT;

static int readAdcAvg(int pin)
{
    long sum = 0;
    for (int i = 0; i < ADC_SAMPLES; i++) {
        sum += analogRead(pin);
        delayMicroseconds(200);
    }
    return (int)(sum / ADC_SAMPLES);
}

static void loadCalibDefaults()
{
    cal.steerMin = STEER_ADC_MIN;
    cal.steerCenter = STEER_ADC_CENTER;
    cal.steerMax = STEER_ADC_MAX;
    cal.throttleMin = THROTTLE_ADC_MIN;
    cal.throttleCenter = THROTTLE_ADC_CENTER;
    cal.throttleMax = THROTTLE_ADC_MAX;
    gyroGain = GYRO_GAIN_DEFAULT;
}

static void saveCalib()
{
    prefs.begin("txcal", false);
    prefs.putInt("smin", cal.steerMin);
    prefs.putInt("scen", cal.steerCenter);
    prefs.putInt("smax", cal.steerMax);
    prefs.putInt("tmin", cal.throttleMin);
    prefs.putInt("tcen", cal.throttleCenter);
    prefs.putInt("tmax", cal.throttleMax);
    prefs.putInt("gain", gyroGain);
    prefs.end();
}

static void loadCalib()
{
    prefs.begin("txcal", true);
    if (prefs.isKey("smin")) {
        cal.steerMin = prefs.getInt("smin", STEER_ADC_MIN);
        cal.steerCenter = prefs.getInt("scen", STEER_ADC_CENTER);
        cal.steerMax = prefs.getInt("smax", STEER_ADC_MAX);
        cal.throttleMin = prefs.getInt("tmin", THROTTLE_ADC_MIN);
        cal.throttleCenter = prefs.getInt("tcen", THROTTLE_ADC_CENTER);
        cal.throttleMax = prefs.getInt("tmax", THROTTLE_ADC_MAX);
        gyroGain = prefs.getInt("gain", GYRO_GAIN_DEFAULT);
    } else {
        loadCalibDefaults();
    }
    prefs.end();
    gyroGain = constrain(gyroGain, GYRO_GAIN_MIN, GYRO_GAIN_MAX);
}

static void printCalib()
{
    Serial.println();
    Serial.println("--- Calibracao atual ---");
    Serial.printf("STEER min/cen/max     %d / %d / %d\n",
                  cal.steerMin, cal.steerCenter, cal.steerMax);
    Serial.printf("THROTTLE min/cen/max  %d / %d / %d\n",
                  cal.throttleMin, cal.throttleCenter, cal.throttleMax);
    Serial.printf("GYRO_GAIN             %d\n", gyroGain);
    Serial.printf("THROTTLE_SWAP_FWD_REV %s\n",
                  THROTTLE_SWAP_FWD_REV ? "true" : "false");
    Serial.println("------------------------");
}

static int waitStableSample(int pin, const char* prompt)
{
    Serial.println();
    Serial.println(prompt);
    Serial.println("Pressione GYRO+ (GPIO5) ou Enter no Serial...");

    while (true) {
        const int raw = readAdcAvg(pin);
        Serial.printf("  ADC=%4d\r", raw);

        if (digitalRead(PIN_BTN_GYRO_UP) == LOW) {
            delay(50);
            while (digitalRead(PIN_BTN_GYRO_UP) == LOW) delay(10);
            Serial.printf("\n  capturado: %d\n", raw);
            delay(200);
            return raw;
        }
        if (Serial.available()) {
            while (Serial.available()) Serial.read();
            Serial.printf("\n  capturado: %d\n", raw);
            return raw;
        }
        delay(40);
    }
}

static void runCalibration()
{
    Serial.println();
    Serial.println("================================");
    Serial.println(" CALIBRACAO");
    Serial.println("================================");

    cal.steerCenter = waitStableSample(PIN_POT_STEER,
        "[1/6] DIRECAO no CENTRO");
    int left = waitStableSample(PIN_POT_STEER,
        "[2/6] DIRECAO EXTREMO ESQUERDO");
    int right = waitStableSample(PIN_POT_STEER,
        "[3/6] DIRECAO EXTREMO DIREITO");

    cal.steerMin = min(left, right);
    cal.steerMax = max(left, right);
    cal.steerCenter = constrain(cal.steerCenter, cal.steerMin, cal.steerMax);

    cal.throttleCenter = waitStableSample(PIN_POT_THROTTLE,
        "[4/6] THROTTLE no MEIO (neutro)");
    int tLow = waitStableSample(PIN_POT_THROTTLE,
        "[5/6] THROTTLE no FUNDO (extremo 1)");
    int tHigh = waitStableSample(PIN_POT_THROTTLE,
        "[6/6] THROTTLE no TOPO (extremo 2)");

    cal.throttleMin = min(tLow, tHigh);
    cal.throttleMax = max(tLow, tHigh);
    cal.throttleCenter = constrain(cal.throttleCenter, cal.throttleMin, cal.throttleMax);

    saveCalib();
    printCalib();
    Serial.println("Salvo na flash (NVS).");
}

// Direção 0–180
static int readSteerDeg()
{
    int raw = readAdcAvg(PIN_POT_STEER);
    if (STEER_INVERT) raw = 4095 - raw;

    int deg;
    if (raw <= cal.steerCenter) {
        deg = map(raw, cal.steerMin, cal.steerCenter, 0, 90);
    } else {
        deg = map(raw, cal.steerCenter, cal.steerMax, 90, 180);
    }
    deg = constrain(deg, 0, 180);
    if (abs(deg - 90) <= STEER_DEADZONE_DEG) deg = 90;
    return deg;
}

// Throttle 3 zonas → A, F, R
struct ThrottleCmd {
    int a;
    int f;
    int r;
};

static ThrottleCmd readThrottle3Way()
{
    // Centro do pot = sempre neutro (A=0, R=0, F=0).
    // Extremos = frente ou ré; THROTTLE_SWAP_FWD_REV troca os lados.
    ThrottleCmd out{0, 0, 0};
    const int raw = readAdcAvg(PIN_POT_THROTTLE);

    const int cen = cal.throttleCenter;
    const int dz = THROTTLE_CENTER_DEADZONE;

    if (raw > cen + dz) {
        // Zona "acima do centro" no ADC
        int a = map(raw, cen + dz, cal.throttleMax, 0, 100);
        a = constrain(a, 0, 100);
        out.a = a;
        out.f = 0;
        out.r = THROTTLE_SWAP_FWD_REV ? 1 : 0;  // normal=frente, swap=ré
    } else if (raw < cen - dz) {
        // Zona "abaixo do centro" no ADC
        int a = map(raw, cen - dz, cal.throttleMin, 0, 100);
        a = constrain(a, 0, 100);
        out.a = a;
        out.f = 0;
        out.r = THROTTLE_SWAP_FWD_REV ? 0 : 1;  // normal=ré, swap=frente
    } else {
        // Meio: neutro / freio (sempre)
        out.a = 0;
        out.r = 0;
        out.f = 0;
    }
    return out;
}

static void handleGyroButtons()
{
    const unsigned long now = millis();
    const unsigned long debounce = 250;

    if (digitalRead(PIN_BTN_GYRO_UP) == LOW && now - lastBtnUp > debounce) {
        lastBtnUp = now;
        gyroGain = constrain(gyroGain + GYRO_GAIN_STEP, GYRO_GAIN_MIN, GYRO_GAIN_MAX);
        saveCalib();
        Serial.printf("Gyro gain: %d\n", gyroGain);
    }
    if (digitalRead(PIN_BTN_GYRO_DOWN) == LOW && now - lastBtnDown > debounce) {
        lastBtnDown = now;
        gyroGain = constrain(gyroGain - GYRO_GAIN_STEP, GYRO_GAIN_MIN, GYRO_GAIN_MAX);
        saveCalib();
        Serial.printf("Gyro gain: %d\n", gyroGain);
    }
}

static void connectWiFi()
{
    if (WiFi.status() == WL_CONNECTED) return;
    if (millis() - lastWifiTry < WIFI_RETRY_MS && lastWifiTry != 0) return;
    lastWifiTry = millis();
    Serial.println("Conectando direto ao Carrinho...");

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    delay(100);

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}


static void sendPacket(int s, int a, int f, int r, int g)
{
    char buf[80];
    snprintf(buf, sizeof(buf), "S:%d,A:%d,F:%d,R:%d,G:%d", s, a, f, r, g);

    if (!udp.beginPacket(CAR_IP, UDP_PORT)) {
        Serial.println("ERRO beginPacket");
        delay(20);
        return;
    }
    udp.write(reinterpret_cast<const uint8_t*>(buf), strlen(buf));
    if (udp.endPacket() == 0) {
        Serial.println("ERRO endPacket (nao enviou)");
        delay(20); // Evita esgotar a memória LwIP (errno 12)
    }
}


static void handleSerial()
{
    if (!Serial.available()) return;
    const char c = (char)Serial.read();
    while (Serial.available()) Serial.read();

    switch (c) {
    case 'c': case 'C': runCalibration(); break;
    case 's': case 'S': printCalib(); break;
    case 'r': case 'R':
        loadCalibDefaults();
        saveCalib();
        Serial.println("Reset Config.h");
        printCalib();
        break;
    case 'h': case 'H': case '?':
        Serial.println("c=calibrar  s=mostrar  r=reset  h=ajuda");
        break;
    default: break;
    }
}

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println();
    Serial.println("================================");
    Serial.println(" CONTROLE FISICO - ESP32-C3 TX");
    Serial.println(" Throttle 3 zonas + gyro gain");
    Serial.println("================================");

    pinMode(PIN_BTN_GYRO_DOWN, INPUT_PULLUP);
    pinMode(PIN_BTN_GYRO_UP, INPUT_PULLUP);
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    loadCalib();
    printCalib();

    delay(200);
    if (digitalRead(PIN_BTN_GYRO_DOWN) == LOW &&
        digitalRead(PIN_BTN_GYRO_UP) == LOW) {
        Serial.println("Botoes no boot → calibracao");
        runCalibration();
    }

    connectWiFi();
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) {
        delay(400);
        Serial.print(".");
        handleSerial();
    }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) {
        WiFi.setSleep(false);
        WiFi.setTxPower(WIFI_POWER_15dBm);
        Serial.print("Wi-Fi OK ");
        Serial.println(WiFi.localIP()); // Confirme no Serial se imprimiu 192.168.0.116!
    }
    udp.begin(4211);
}

void loop()
{
    handleSerial();
    handleGyroButtons();

    if (WiFi.status() != WL_CONNECTED) {
        connectWiFi();
        delay(50);
        return;
    }
    // Garante log e configuração mesmo se conectar no loop()
    static bool wifiConfigured = false;
    if (!wifiConfigured) {
        wifiConfigured = true;
        WiFi.setSleep(false);
        WiFi.setTxPower(WIFI_POWER_15dBm);
        Serial.print("Wi-Fi OK: ");
        Serial.println(WiFi.localIP());
    }

    if (millis() - lastTx < TX_INTERVAL_MS) return;
    lastTx = millis();

    const int steer = readSteerDeg();
    const ThrottleCmd th = readThrottle3Way();

    sendPacket(steer, th.a, th.f, th.r, gyroGain);

    static unsigned long lastLog = 0;
    if (millis() - lastLog >= 1000) {   // 1 segundo
        lastLog = millis();
        Serial.printf("TX -> %s:%d  S:%3d A:%3d R:%d G:%3d\n",
                    CAR_IP.toString().c_str(), UDP_PORT,
                    steer, th.a, th.r, gyroGain);
    }
}
