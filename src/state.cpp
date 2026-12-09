#include "state.h"
#include "config.h"

State state = IDLE;
Mode  currentMode = COOL;

float targetTemp  = 0.0f;
int   currentPWM  = 0;
int   pwmMax      = PWM_MAX_VAL;
float tempPeltier = -1000.0f;   // "no reading yet" — treated invalid until first good sample
float tempBoard   = -1000.0f;

float pidIntegral  = 0.0f;
float pidLastError = 0.0f;
float pidDerivFilt = 0.0f;
unsigned long pidLastTime = 0;

unsigned long lastRampTick = 0;
unsigned long lastPIDTick  = 0;
unsigned long lastPrint    = 0;

bool fanManual = false;
bool fanState  = false;
FanCooldown fanCooldown;

uint8_t         runId       = 0;
float           reachedBand = DEFAULT_REACHED_BAND_C;
ReachedDetector reached;
bool            inBandNow   = false;

Config cfg;

String serialBuf = "";
