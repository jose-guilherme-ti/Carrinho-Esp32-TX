#pragma once

#include "secrets.h"

// ========================================
// PINOS DO CONTROLE (ESP32-C3 transmissor)
// ========================================
#define PIN_POT_STEER     2   // potenciômetro direção
#define PIN_POT_THROTTLE  3   // pot: frente / neutro / ré
#define PIN_BTN_GYRO_DOWN 4   // reduz ganho do gyro
#define PIN_BTN_GYRO_UP   5   // aumenta ganho do gyro

// ========================================
// CALIBRAÇÃO PADRÃO (fallback se não houver NVS)
// ========================================
#define STEER_ADC_MIN       0
#define STEER_ADC_CENTER    2048
#define STEER_ADC_MAX       4095

#define THROTTLE_ADC_MIN    0
#define THROTTLE_ADC_CENTER 2048
#define THROTTLE_ADC_MAX    4095

// Zona morta direção (graus em torno de 90)
#define STEER_DEADZONE_DEG  3

// Zona morta do throttle em torno do centro (ADC counts)
// O MEIO do pot continua sempre neutro/freio (A=0, R=0)
#define THROTTLE_CENTER_DEADZONE  250

// true = inverte só a direção (esquerda/direita)
#define STEER_INVERT        false

// true = troca FRENTE <-> RÉ nos extremos do pot
// O centro permanece neutro (não inverte o "meio")
#define THROTTLE_SWAP_FWD_REV  true

// Ganho do gyro enviado no pacote (0–100)
#define GYRO_GAIN_DEFAULT   65
#define GYRO_GAIN_STEP      5
#define GYRO_GAIN_MIN       0
#define GYRO_GAIN_MAX       100

#define ADC_SAMPLES         8
#define TX_INTERVAL_MS      30
#define WIFI_RETRY_MS       5000
