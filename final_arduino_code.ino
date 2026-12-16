  /*
  * 서울상상나라 '쏴아' 물놀이 - v2.2 통합 최종 버전
  * (시각장애인 접근성 강화 + v2.2 ML/BASE 평가 + 트랙 매핑 + 한글 시리얼)
  * 보드: Arduino Uno / Nano (ATmega328P)
  *
  * [배선 요약]
  *  - 통신선 1 (하드웨어 I2C A4=SDA / A5=SCL): 센서0 물총(0x68, AD0=GND), 센서1 1번공(0x69, AD0=3.3V)
  *  - 통신선 2 (소프트웨어 I2C D12=SDA / D13=SCL): 센서2 2번공(0x68, AD0=GND), 센서3 3번공(0x69, AD0=3.3V)
  *  - 시작 버튼: D2 / 점수 버튼: D3(1점), D4(2점), D7(3점)
  *  - 진동모터 1/2/3 (좌/중/우): D5 / D6 / D9
  *  - 피에조 스피커: D8
  *  - DFPlayer Mini: Arduino D10 <- DF TX, Arduino D11 -> (1kΩ) -> DF RX
  *
  * [시리얼 모니터 115200 명령]
  *  n : 새 체험 시작 (D2 버튼과 동일)
  *  m : 모드 전환 (ML 학습 모드 <-> BASE 고정 규칙 비교 모드)
  *  z : 현재 물총 방향을 0도로 설정 + 자이로 영점 재보정 (드리프트 해결)
  *  1/2/3 : 물총이 공 1/2/3을 겨눌 때 입력 -> 각도 저장(EEPROM)
  *  t : SD카드 실제 트랙(1~8번) 하나씩 재생 테스트 (TRACK_MAP 확인용)
  *  d : 실시간 자이로 값 출력 ON/OFF (기본 OFF)
  *  s : 현재 센서 상태 1회 출력
  *  p : ML vs BASE 효율 지표 및 학습 상태 한글 표 출력
  *  R : 학습 및 평가 데이터 전체 초기화
  */

  #include <Wire.h>
  #include <SoftwareSerial.h>
  #include <EEPROM.h>
  #include <math.h>
  #include <string.h>

  // ===================== 핀 =====================
  const uint8_t PIN_BTN_START    = 2;           // 시작 버튼 D2
  const uint8_t PIN_BTN_SCORE[3] = {3, 4, 7};   // 1점/2점/3점 버튼 D3/D4/D7
  const uint8_t PIN_MOTOR[3]     = {5, 6, 9};   // 진동모터 1/2/3 (좌/중/우) D5/D6/D9
  const uint8_t PIN_TONE         = 8;           // 피에조 스피커 D8
  const uint8_t PIN_DF_RX        = 10;          // Arduino D10 <- DFPlayer TX
  const uint8_t PIN_DF_TX        = 11;          // Arduino D11 -> (1k옴 권장) -> DFPlayer RX
  SoftwareSerial dfSerial(PIN_DF_RX, PIN_DF_TX);

  // ===================== DFPlayer 트랙 매핑 =====================
  // 논리 번호(1~6) -> SD카드 실제 재생 번호 매핑
  // 순서: {1:오른쪽, 2:왼쪽, 3:천천히, 4:높이, 5:시작, 6:종료}
  // 't' 키로 실제 트랙 번호를 확인한 뒤 4번째 숫자 등 틀어진 자리만 수정하세요.
  const uint8_t TRACK_MAP[6] = {2, 3, 4, 8};

  // ===================== 센서 설정 =====================
  const uint8_t SENSOR_BUS[4]  = {0, 0, 1, 1};              // 0=하드웨어 I2C, 1=소프트웨어 I2C
  const uint8_t SENSOR_ADDR[4] = {0x68, 0x69, 0x68, 0x69};  // AD0=GND -> 0x68, AD0=3.3V -> 0x69
  const uint8_t CH_GUN         = 0;                         // 물총 센서 번호 (공 i 는 센서 i+1)
  const uint8_t SOFT_SDA_PIN   = 12;                        // 소프트웨어 I2C SDA (D12)
  const uint8_t SOFT_SCL_PIN   = 13;                        // 소프트웨어 I2C SCL (D13)
  #define GUN_YAW_AXIS 2                                    // 좌우 회전 자이로 축 (0=X, 1=Y, 2=Z)
  const float AIM_SIGN = 1.0f;                              // 오른쪽으로 돌릴 때 yaw가 줄어들면 -1.0
  const float GYRO_LSB = 65.5f;                             // +-500 deg/s

  // ===================== 시각장애인 근접 진동 및 v2.2 튜닝 =====================
  const float   HINT_DEG        = 14.0f;  // 목표 ±14도 이내: 근접 진동 + ML 촉각 탐색 타이머 정지 구간
  const float   LOCK_DEG        = 3.5f;   // 목표 ±3.5도 이내: 정조준 완료 연속 진동(Lock-on)
  const uint8_t PROX_PWM_MIN    = 100;    // 근접 시작 진동 세기
  const uint8_t PROX_PWM_LOCK   = 205;    // 정조준(Lock-on) 세기 (명중 255와 구분)
  const bool    PROX_ALL_MOTORS = false;  // false: 공 위치별 모터(좌/중/우)만 진동, true: 3개 동시

  const float    HIT_DPS           = 25.0f;
  const float    QUIET_DPS         = 8.0f;
  const uint16_t QUIET_HOLD_MS     = 1000;
  const uint16_t HIT_CONFIRM_MS    = 60;
  const float    GYRO_DEADBAND_DPS = 3.5f;                  // 드리프트 방지 데드밴드
  const float    STILL_DPS         = 3.5f;                  // 정지 시 자동 영점 보정 기준
  const float    AMP_FULL_DPS      = 120.0f;
  const float    VIB_TAU_S         = 1.2f;
  const float    VIB_OFF           = 0.08f;
  const uint8_t  PWM_MIN           = 95;
  const uint16_t STEP_MS[3]        = {300, 250, 200};
  const uint16_t NOTE_HZ[3]        = {262, 330, 392};       // 도/미/솔 (C4/E4/G4)
  const uint16_t TONE_MS           = 350;
  const float    SIDE_MARGIN_DEG   = 8.0f;

  // v2.2 임계값 완화 (회전 6.5도, 감속 15%, priorRate > 5.0)
  const float    MOVE_DEG          = 6.5f;
  const float    SLOW_PRIOR_MIN    = 5.0f;
  const float    SLOW_RATIO        = 0.85f;                 // 기존 속도 대비 15% 이상 감속

  const unsigned long SPEECH_MS         = 2500;
  const unsigned long OBS_MS            = 5000;
  const unsigned long COOLDOWN_EXTRA_MS = 500;
  const unsigned long START_GRACE_MS    = 4000;
  const unsigned long BASE_DWELL_MS     = 4000;             // BASE 비교 모드 고정 대기시간(4초)
  const float    ALPHA             = 0.3f;
  const uint8_t  EPS_PCT           = 10;
  const uint8_t  DF_VOLUME         = 25;
  const unsigned long SENSOR_PERIOD_US  = 10000;            // 100Hz
  const unsigned long HIT_COOLDOWN_MS = 1500; // 맞은 뒤 1.5초간 같은 공 재인식 금지
  unsigned long lastBallHitMs[3] = {0, 0, 0};

  // ===================== 학습 및 평가 구조 (v2.2) =====================
  enum { MODE_ML = 0, MODE_BASE = 1 };
  enum { EV_LEFT = 0, EV_RIGHT, EV_MISS1, EV_MISS2, EV_MISS3, N_EV };
  enum { PH_RIGHT = 0, PH_LEFT, PH_SLOW, PH_HIGHER, N_PH };
  const uint8_t N_DW = 5;
  const uint16_t DWELL_OPT_MS[N_DW] = {3000, 5000, 7000, 9000, 12000}; // v2.2 대기시간 후보 상향

  struct Eval {
    uint16_t sessions;
    uint16_t evals;
    uint16_t succ;
    uint16_t hits;
    uint16_t prompts;
    uint16_t scoreSum;
  };

  const uint32_t MAGIC = 0xA7C0DE22UL; // v2.2 구조체 버전 식별자
  struct Store {
    uint32_t magic;
    float    angle[3];
    float    q[N_EV][N_PH];
    uint16_t n[N_EV][N_PH];
    float    dq[N_EV][N_DW];
    uint8_t  dn[N_EV][N_DW];
    uint16_t sessions;
    Eval     eval[2]; // 0=ML, 1=BASE
  } store;

  uint8_t curMode = MODE_ML;

  // ===================== 한글 이름 출력 도우미 (SRAM 절약용) =====================
  void printEvName(uint8_t ev) {
    switch (ev) {
      case EV_LEFT:  Serial.print(F("왼쪽 바깥 치우침")); break;
      case EV_RIGHT: Serial.print(F("오른쪽 바깥 치우침")); break;
      case EV_MISS1: Serial.print(F("1번 공 미명중")); break;
      case EV_MISS2: Serial.print(F("2번 공 미명중")); break;
      case EV_MISS3: Serial.print(F("3번 공 미명중")); break;
      default:       Serial.print(F("알 수 없는 상황")); break;
    }
  }

  void printPhName(uint8_t ph) {
    switch (ph) {
      case PH_RIGHT:  Serial.print(F("[1] 오른쪽으로 돌려봐요")); break;
      case PH_LEFT:   Serial.print(F("[2] 왼쪽으로 돌려봐요")); break;
      case PH_SLOW:   Serial.print(F("[3] 조금 더 천천히 돌려보세요")); break;
      case PH_HIGHER: Serial.print(F("[4] 공이 높을수록 음도 높아져요")); break;
      default:        Serial.print(F("알 수 없는 멘트")); break;
    }
  }

  void saveStore() { EEPROM.put(0, store); }

  void resetStore() {
    memset(&store, 0, sizeof(store));
    store.magic = MAGIC;
    store.angle[0] = -20; store.angle[1] = 0; store.angle[2] = 20;
    for (uint8_t e = 0; e < N_EV; e++) {
      for (uint8_t p = 0; p < N_PH; p++) store.q[e][p] = 0.5f;
      for (uint8_t d = 0; d < N_DW; d++) store.dq[e][d] = 0.5f;
    }
    saveStore();
  }

  void loadStore() {
    EEPROM.get(0, store);
    if (store.magic != MAGIC) resetStore();
  }

  // ===================== 센서 =====================
  float bias[4][3] = {{0}};
  float rate[4][3] = {{0}};
  bool sensorReadOK[4] = {false, false, false, false};
  float ballMag[3];
  float yaw = 0, gunRate = 0, rateEma = 0;

  bool hitCandidate[3] = {false, false, false};
  unsigned long hitCandidateSince[3] = {0, 0, 0};

  static void bytesToGyro(const uint8_t *b, float out[3]) {
    for (uint8_t k = 0; k < 3; k++) {
      int16_t raw = (int16_t)(((uint16_t)b[2 * k] << 8) | b[2 * k + 1]);
      out[k] = (float)raw / GYRO_LSB;
    }
  }

  // ---------- 통신선 1: 하드웨어 I2C (A4/A5) ----------
  bool hwWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg); Wire.write(val);
    return Wire.endTransmission() == 0;
  }

  bool hwReadGyro(uint8_t addr, float out[3]) {
    Wire.beginTransmission(addr);
    Wire.write((uint8_t)0x43);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr, (uint8_t)6) != 6) return false;
    uint8_t b[6];
    for (uint8_t i = 0; i < 6; i++) b[i] = (uint8_t)Wire.read();
    bytesToGyro(b, out);
    return true;
  }

  // ---------- 통신선 2: 소프트웨어 I2C (D12/D13) ----------
  static inline void sdaRelease() { pinMode(SOFT_SDA_PIN, INPUT_PULLUP); }
  static inline void sdaLow()     { digitalWrite(SOFT_SDA_PIN, LOW); pinMode(SOFT_SDA_PIN, OUTPUT); }
  static inline bool sdaRead()    { return digitalRead(SOFT_SDA_PIN) == HIGH; }
  static inline void sclLow()     { digitalWrite(SOFT_SCL_PIN, LOW); pinMode(SOFT_SCL_PIN, OUTPUT); }
  static inline bool sclRelease() {
    pinMode(SOFT_SCL_PIN, INPUT_PULLUP);
    for (uint8_t t = 0; t < 200; t++) {
      if (digitalRead(SOFT_SCL_PIN) == HIGH) return true;
      delayMicroseconds(1);
    }
    return false;
  }
  static inline void sDelay() { delayMicroseconds(4); }

  void softI2CInit() { sdaRelease(); sclRelease(); }

  void sStart() {
    sdaRelease(); sclRelease(); sDelay();
    sdaLow(); sDelay(); sclLow();
  }

  void sStop() {
    sdaLow(); sDelay(); sclRelease(); sDelay(); sdaRelease(); sDelay();
  }

  bool sWrite(uint8_t value) {
    for (uint8_t i = 0; i < 8; i++) {
      if (value & 0x80) sdaRelease(); else sdaLow();
      sDelay();
      if (!sclRelease()) { sclLow(); sdaRelease(); return false; }
      sDelay(); sclLow();
      value <<= 1;
    }
    sdaRelease(); sDelay();
    if (!sclRelease()) { sclLow(); return false; }
    sDelay();
    bool ack = !sdaRead();
    sclLow();
    return ack;
  }

  uint8_t sRead(bool sendAck) {
    uint8_t value = 0;
    sdaRelease();
    for (uint8_t i = 0; i < 8; i++) {
      sDelay(); sclRelease(); sDelay();
      value = (uint8_t)((value << 1) | (sdaRead() ? 1 : 0));
      sclLow();
    }
    if (sendAck) sdaLow(); else sdaRelease();
    sDelay(); sclRelease(); sDelay(); sclLow(); sdaRelease();
    return value;
  }

  bool softWriteReg(uint8_t addr, uint8_t reg, uint8_t value) {
    sStart();
    bool ok = sWrite((uint8_t)(addr << 1));
    if (ok) ok = sWrite(reg);
    if (ok) ok = sWrite(value);
    sStop();
    return ok;
  }

  bool softReadGyro(uint8_t addr, float out[3]) {
    sStart();
    bool ok = sWrite((uint8_t)(addr << 1));
    if (ok) ok = sWrite((uint8_t)0x43);
    if (!ok) { sStop(); return false; }

    sStart();
    if (!sWrite((uint8_t)((addr << 1) | 1))) { sStop(); return false; }

    uint8_t b[6];
    for (uint8_t i = 0; i < 6; i++) b[i] = sRead(i < 5);
    sStop();
    bytesToGyro(b, out);
    return true;
  }

  bool imuWrite(uint8_t s, uint8_t reg, uint8_t val) {
    return SENSOR_BUS[s] == 0 ? hwWriteReg(SENSOR_ADDR[s], reg, val) : softWriteReg(SENSOR_ADDR[s], reg, val);
  }

  bool imuReadGyro(uint8_t s, float out[3]) {
    return SENSOR_BUS[s] == 0 ? hwReadGyro(SENSOR_ADDR[s], out) : softReadGyro(SENSOR_ADDR[s], out);
  }

  void initSensors() {
    Serial.println(F("=== 센서 초기화 시작 ==="));
    for (uint8_t ch = 0; ch < 4; ch++) {
      bool ok = imuWrite(ch, 0x6B, 0x01) && imuWrite(ch, 0x1A, 0x03) && imuWrite(ch, 0x1B, 0x08);
      if (ch == 0) Serial.print(F("  물총 센서 (MPU #0): "));
      else { Serial.print(F("  ")); Serial.print(ch); Serial.print(F("번 공 센서 (MPU #")); Serial.print(ch); Serial.print(F("): ")); }
      Serial.println(ok ? F("정상 연결") : F("연결 실패 (배선/AD0 확인)"));
    }
    delay(100);
  }

  void calibrateBias() {
    Serial.println(F("자이로 영점 보정 중... (잠시 움직이지 마세요)"));
    for (uint8_t ch = 0; ch < 4; ch++) {
      float sum[3] = {0, 0, 0}; uint8_t cnt = 0;
      for (uint8_t i = 0; i < 150; i++) {
        float g[3] = {0, 0, 0};
        if (imuReadGyro(ch, g)) {
          for (uint8_t k = 0; k < 3; k++) sum[k] += g[k];
          cnt++;
        }
        delay(5);
      }
      for (uint8_t k = 0; k < 3; k++) bias[ch][k] = cnt ? sum[k] / cnt : 0;
    }
    Serial.println(F("영점 보정 완료!"));
  }

  // ===================== 소리 (DFPlayer) =====================
  void dfSend(uint8_t cmd, uint16_t param) {
    uint8_t f[10] = {0x7E, 0xFF, 0x06, cmd, 0x00, (uint8_t)(param >> 8), (uint8_t)(param & 0xFF), 0, 0, 0xEF};
    int16_t sum = 0;
    for (uint8_t i = 1; i <= 6; i++) sum += f[i];
    sum = -sum;
    f[7] = (uint8_t)(sum >> 8); f[8] = (uint8_t)(sum & 0xFF);
    dfSerial.write(f, 10);
  }

  void dfPlay(uint16_t track) {
    if (track >= 1 && track <= 4) {
      dfSend(0x03, TRACK_MAP[track - 1]);
    }
  }

  // ===================== 세션 상태 =====================
  bool sessionActive = false;
  unsigned long cooldownUntil = 0, toneUntil = 0;
  unsigned long dwellMs[N_EV];
  uint8_t dwellArm[N_EV];
  unsigned long sideMs[2];
  unsigned long noHitMs = 0;          // v2.2 단일 통합 무명중 타이머
  bool ballHit[3] = {false, false, false};

  uint8_t fires[N_EV], evals[N_EV], succ[N_EV];
  uint16_t sessHits = 0, sessPrompts = 0;
  struct Pair { uint8_t ev, ph; };
  Pair usedPairs[24]; uint8_t usedN = 0;
  int8_t lastHitIdx = -1;

  bool armed[3], quiet[3];
  unsigned long quietSince[3];

  // 진동(명중 파도타기 + 근접 맥동) 상태 변수
  float vibEnv = 0; int8_t vibBall = -1; uint8_t vibIdx = 0; unsigned long vibStepMs = 0;
  unsigned long proxToggleMs = 0;
  bool proxPulseOn = false;
  int8_t lastProxBall = -1;

  struct Obs {
    bool active, started, achieved, anyHit;
    uint8_t ev, ph;
    unsigned long tStart, tEnd;
    float yaw0, priorRate, sum, maxD, minD;
    uint16_t n;
    int8_t lastHitBefore;
  } obs;

  bool debugOn = false;

  // ---------- v2.2 촉각 탐색 및 이벤트 분류 도우미 ----------
  bool isInTactileScan() {
    for (uint8_t i = 0; i < 3; i++) {
      if (fabs(yaw - store.angle[i]) <= HINT_DEG) return true;
    }
    return false;
  }

  uint8_t classifyMissEvent() {
    int8_t bestIdx = -1;
    float bestDist = 1e9f;

    // 1순위: 아직 맞추지 못한 공 중 현재 물총 각도와 가장 가까운 공
    for (uint8_t i = 0; i < 3; i++) {
      if (!ballHit[i]) {
        float d = fabs(yaw - store.angle[i]);
        if (d < bestDist) { bestDist = d; bestIdx = i; }
      }
    }
    // 2순위: 3개 공을 모두 한 번 이상 맞췄다면 전체 중 현재 조준에 가장 가까운 공
    if (bestIdx < 0) {
      for (uint8_t i = 0; i < 3; i++) {
        float d = fabs(yaw - store.angle[i]);
        if (d < bestDist) { bestDist = d; bestIdx = i; }
      }
    }
    return (uint8_t)(EV_MISS1 + bestIdx);
  }

  // ---------- 학습 / BASE 정책 ----------
  uint8_t chooseArm(float *q, uint8_t k) {
    if (random(100) < EPS_PCT) return random(k);
    float best = -1e9f; uint8_t bi = 0;
    for (uint8_t i = 0; i < k; i++) {
      float v = q[i] + random(0, 1000) / 1.0e6f;
      if (v > best) { best = v; bi = i; }
    }
    return bi;
  }

  uint8_t chooseBasePhrase(uint8_t ev) {
    switch (ev) {
      case EV_LEFT:  return PH_RIGHT;
      case EV_RIGHT: return PH_LEFT;
      case EV_MISS1: return PH_SLOW;
      case EV_MISS2: return PH_HIGHER;
      case EV_MISS3: return PH_HIGHER;
      default:       return PH_SLOW;
    }
  }

  void motorsOff() { for (uint8_t m = 0; m < 3; m++) analogWrite(PIN_MOTOR[m], 0); }

  void startTactileCue() {
    for (uint8_t k = 0; k < 2; k++) {
      for (uint8_t m = 0; m < 3; m++) analogWrite(PIN_MOTOR[m], 180);
      delay(90);
      motorsOff();
      delay(80);
    }
  }

  // ---------- 세션 시작/종료 ----------
  void startSession(unsigned long now) {
    motorsOff(); noTone(PIN_TONE); vibEnv = 0; vibBall = -1;
    lastProxBall = -1; proxPulseOn = false;
    yaw = 0;
    sessionActive = true;
    memset(fires, 0, sizeof(fires)); memset(evals, 0, sizeof(evals)); memset(succ, 0, sizeof(succ));
    sessHits = 0; sessPrompts = 0;
    usedN = 0; lastHitIdx = -1;
    noHitMs = 0;
    sideMs[0] = sideMs[1] = 0;
    for (uint8_t i = 0; i < 3; i++) {
      ballHit[i] = false;
      hitCandidate[i] = false;
      hitCandidateSince[i] = 0;
    }
    obs.active = false;
    cooldownUntil = now + START_GRACE_MS;
    for (uint8_t e = 0; e < N_EV; e++) {
      dwellArm[e] = chooseArm(store.dq[e], N_DW);
      dwellMs[e] = DWELL_OPT_MS[dwellArm[e]];
    }
    //dfPlay(5);
    startTactileCue();
    Serial.print(F("\n========== 체험 세션 시작 ["));
    Serial.print(curMode == MODE_ML ? F("ML 학습 모드") : F("BASE 비교 모드"));
    Serial.println(F("] =========="));
  }

  void endSession(uint8_t score) {
    sessionActive = false;
    motorsOff(); noTone(PIN_TONE); vibEnv = 0; vibBall = -1;
    lastProxBall = -1; proxPulseOn = false;
    obs.active = false;

    uint16_t totEval = 0, totSucc = 0;
    for (uint8_t e = 0; e < N_EV; e++) {
      totEval += evals[e];
      totSucc += succ[e];
    }

    // ML 모드일 때만 Q값/대기시간 학습 업데이트
    if (curMode == MODE_ML) {
      float rS = (score - 1) / 2.0f;
      for (uint8_t i = 0; i < usedN; i++) {
        float &q = store.q[usedPairs[i].ev][usedPairs[i].ph];
        q += ALPHA * (rS - q);
      }
      for (uint8_t e = 0; e < N_EV; e++) {
        if (fires[e] == 0) continue;
        float sr = evals[e] ? (float)succ[e] / evals[e] : 0.5f;
        float r = 0.5f * rS + 0.5f * sr;
        float &dq = store.dq[e][dwellArm[e]];
        dq += ALPHA * (r - dq);
        if (store.dn[e][dwellArm[e]] < 255) store.dn[e][dwellArm[e]]++;
      }
    }

    // v2.2 평가 지표 누적 (ML / BASE 별도 기록)
    Eval &ev = store.eval[curMode];
    ev.sessions++;
    ev.evals    += totEval;
    ev.succ     += totSucc;
    ev.hits     += sessHits;
    ev.prompts  += sessPrompts;
    ev.scoreSum += score;
    store.sessions++;
    saveStore();
    //dfPlay(6);

    Serial.print(F("\n========== 체험 세션 종료 ["));
    Serial.print(curMode == MODE_ML ? F("ML") : F("BASE"));
    Serial.println(F("] =========="));
    Serial.print(F("  만족도 점수      : ")); Serial.print(score); Serial.println(F("점"));
    Serial.print(F("  행동 교정 성공률 : ")); Serial.print(totSucc); Serial.print(F("/")); Serial.print(totEval);
    if (totEval > 0) {
      Serial.print(F(" (")); Serial.print((totSucc * 100.0f) / totEval, 1); Serial.print(F("%)"));
    }
    Serial.println();
    Serial.print(F("  명중 / 음성개입  : ")); Serial.print(sessHits); Serial.print(F("회 / "));
    Serial.print(sessPrompts); Serial.println(F("회"));
    Serial.print(F("  개입당 명중 효율 : "));
    if (sessPrompts > 0) {
      Serial.print((float)sessHits / sessPrompts, 2); Serial.println(F(" (명중/개입)"));
    } else {
      Serial.println(F("개입 없이 완료"));
    }
    Serial.print(F("  누적 세션 수     : ")); Serial.print(store.sessions); Serial.println(F("회 (저장 완료)"));
    Serial.println(F("  (다시 시작: D2 버튼 또는 'n' / 모드 전환: 'm')"));
    Serial.println(F("==========================================="));
  }

  // ---------- 공 맞춤 ----------
  void onHit(uint8_t i, float mag, unsigned long now) {
    lastBallHitMs[i] = now;
    tone(PIN_TONE, NOTE_HZ[i], TONE_MS);
    toneUntil = now + TONE_MS;
    vibBall = i; vibIdx = 0; vibStepMs = now;
    float a = constrain(mag / AMP_FULL_DPS, 0.0f, 1.0f);
    if (a > vibEnv) vibEnv = a;

    ballHit[i] = true;
    noHitMs = 0;
    sessHits++;

    if (obs.active && obs.started) {
      obs.anyHit = true; // v2.2 관찰 중 어떤 공이든 명중 시 즉시 성공 인정
      if (obs.ph == PH_HIGHER && (int8_t)i > obs.lastHitBefore) obs.achieved = true;
    }
    lastHitIdx = i;

    Serial.print(F("[명중] ")); Serial.print(i + 1); Serial.print(F("번 공 맞춤! (흔들림 세기: "));
    Serial.print(mag, 1); Serial.println(F(" deg/s)"));
  }

  // ---------- 멘트 이후 행동 변화 평가 (v2.2 완화 기준 + 보편 명중 인정) ----------
  void finishObs(unsigned long now) {
    bool ok = obs.anyHit;
    if (!ok) {
      switch (obs.ph) {
        case PH_RIGHT:  ok = (obs.maxD >= MOVE_DEG); break;
        case PH_LEFT:   ok = (obs.minD <= -MOVE_DEG); break;
        case PH_SLOW: {
          float avg = obs.n ? obs.sum / obs.n : 0;
          ok = (obs.priorRate > SLOW_PRIOR_MIN && avg < obs.priorRate * SLOW_RATIO);
          break;
        }
        case PH_HIGHER: ok = obs.achieved; break;
      }
    }

    if (curMode == MODE_ML) {
      float &q = store.q[obs.ev][obs.ph];
      q += ALPHA * ((ok ? 1.0f : 0.0f) - q);
      if (store.n[obs.ev][obs.ph] < 65535) store.n[obs.ev][obs.ph]++;
      saveStore();
    }
    evals[obs.ev]++; if (ok) succ[obs.ev]++;
    obs.active = false;
    cooldownUntil = now + COOLDOWN_EXTRA_MS;

    Serial.print(F("[결과] 상황: ")); printEvName(obs.ev);
    Serial.print(F(" | 멘트: ")); printPhName(obs.ph);
    Serial.print(F(" -> "));
    if (obs.anyHit) Serial.println(F("성공! (관찰 중 공 명중)"));
    else            Serial.println(ok ? F("성공! (행동 변화 감지)") : F("변화 없음"));
  }

  void updateObservation(unsigned long now) {
    if (!obs.active || now < obs.tStart) return;
    if (!obs.started) { obs.started = true; obs.yaw0 = yaw; }
    float d = yaw - obs.yaw0;
    if (d > obs.maxD) obs.maxD = d;
    if (d < obs.minD) obs.minD = d;
    obs.sum += fabs(gunRate); obs.n++;
    if (obs.anyHit || now >= obs.tEnd) finishObs(now);
  }

  // ---------- 상황 감지 + 멘트 선택 ----------
  void fireEvent(uint8_t ev, unsigned long now) {
    if (now < toneUntil) return;
    uint8_t ph = (curMode == MODE_ML) ? chooseArm(store.q[ev], N_PH) : chooseBasePhrase(ev);
    dfPlay(ph + 1);
    fires[ev]++;
    sessPrompts++;
    if (usedN < 24) { usedPairs[usedN].ev = ev; usedPairs[usedN].ph = ph; usedN++; }

    obs.active = true; obs.started = false; obs.achieved = false; obs.anyHit = false;
    obs.ev = ev; obs.ph = ph;
    obs.tStart = now + SPEECH_MS; obs.tEnd = obs.tStart + OBS_MS;
    obs.priorRate = rateEma; obs.sum = 0; obs.n = 0; obs.maxD = 0; obs.minD = 0;
    obs.lastHitBefore = lastHitIdx;
    cooldownUntil = obs.tEnd + COOLDOWN_EXTRA_MS;
    sideMs[0] = sideMs[1] = 0;
    noHitMs = 0;

    unsigned long usedDwell = (curMode == MODE_ML) ? dwellMs[ev] : BASE_DWELL_MS;
    Serial.print(F("[안내] 상황: ")); printEvName(ev);
    Serial.print(F(" (대기 ")); Serial.print(usedDwell / 1000.0f, 1);
    Serial.print(F("초) -> 멘트: ")); printPhName(ph);
    Serial.println();
  }

  void evaluateEvents(unsigned long now, unsigned long dtMs) {
    if (obs.active || now < cooldownUntil) {
      sideMs[0] = sideMs[1] = 0;
      noHitMs = 0;
      return;
    }

    bool L = yaw < store.angle[0] - SIDE_MARGIN_DEG;
    bool R = yaw > store.angle[2] + SIDE_MARGIN_DEG;
    sideMs[0] = L ? sideMs[0] + dtMs : 0;
    sideMs[1] = R ? sideMs[1] + dtMs : 0;

    // v2.2: ML 모드에서 목표 ±10도 촉각 탐색 중에는 무명중 타이머 일시정지 (BASE는 미정지)
    bool activelyScanning = isInTactileScan() && (fabs(gunRate) > 0.0f);
    if (curMode == MODE_BASE || !activelyScanning) {
      noHitMs += dtMs;
    } 

    uint8_t missEv = classifyMissEvent();
    unsigned long dLeft  = (curMode == MODE_ML) ? dwellMs[EV_LEFT]  : BASE_DWELL_MS;
    unsigned long dRight = (curMode == MODE_ML) ? dwellMs[EV_RIGHT] : BASE_DWELL_MS;
    unsigned long dMiss  = (curMode == MODE_ML) ? dwellMs[missEv]   : BASE_DWELL_MS;

    float best = 1.0f; int8_t bestEv = -1;
    float r = (float)sideMs[0] / dLeft;  if (r >= best) { best = r; bestEv = EV_LEFT; }
    r = (float)sideMs[1] / dRight;       if (r >= best) { best = r; bestEv = EV_RIGHT; }
    r = (float)noHitMs / dMiss;          if (r >= best) { best = r; bestEv = missEv; }

    if (bestEv >= 0) fireEvent(bestEv, now);
  }

  // ---------- 센서 갱신 ----------
  void updateSensors(float dt, unsigned long now) {
    for (uint8_t ch = 0; ch < 4; ch++) {
      float g[3] = {0, 0, 0};
      sensorReadOK[ch] = imuReadGyro(ch, g);
      for (uint8_t axis = 0; axis < 3; axis++) {
        rate[ch][axis] = sensorReadOK[ch] ? g[axis] : 0.0f;
      }
    }

    float raw = rate[CH_GUN][GUN_YAW_AXIS];
    float diff = raw - bias[CH_GUN][GUN_YAW_AXIS];
    if (fabs(diff) < STILL_DPS) bias[CH_GUN][GUN_YAW_AXIS] += diff * 0.002f;
    float r = AIM_SIGN * diff;
    if (fabs(r) < GYRO_DEADBAND_DPS) r = 0;
    gunRate = r;
    yaw += r * dt;
    float k = dt / 3.0f; if (k > 1) k = 1;
    rateEma += (fabs(r) - rateEma) * k;

    for (uint8_t i = 0; i < 3; i++) {
      float s = 0;
      for (uint8_t a = 0; a < 3; a++) {
        float d = rate[i + 1][a] - bias[i + 1][a];
        if (fabs(d) < GYRO_DEADBAND_DPS) d = 0;
        s += d * d;
      }
      ballMag[i] = sqrt(s);
      if (!armed[i]) {
        if (ballMag[i] < QUIET_DPS) {
          if (!quiet[i]) {
            quiet[i] = true;
            quietSince[i] = now;
          } else if (now - quietSince[i] >= QUIET_HOLD_MS) {
            armed[i] = true;
            hitCandidate[i] = false;
          }
        } else {
          quiet[i] = false;
        }
      // ▼ 기존: } else if (sessionActive) {
      } else if (sessionActive && (now - lastBallHitMs[i] >= HIT_COOLDOWN_MS)) {
        if (ballMag[i] >= HIT_DPS) {
          if (!hitCandidate[i]) {
            hitCandidate[i] = true;
            hitCandidateSince[i] = now;
          } else if (now - hitCandidateSince[i] >= HIT_CONFIRM_MS) {
            onHit(i, ballMag[i], now);
            armed[i] = false;
            quiet[i] = false;
            hitCandidate[i] = false;
          }
        } else {
          hitCandidate[i] = false;
        }
      }
    }
  }

  // ---------- 진동 (명중 파도타기 + 시각장애인용 근접 맥동/정조준) ----------
  void updateVibration(float dt, unsigned long now) {
    if (!sessionActive) {
      vibEnv = 0; lastProxBall = -1; proxPulseOn = false;
      motorsOff();
      return;
    }

    // 1순위: 공 명중 시 파도타기 진동
    vibEnv *= expf(-dt / VIB_TAU_S);
    if (vibBall >= 0) {
      float a = constrain(ballMag[vibBall] / AMP_FULL_DPS, 0.0f, 1.0f);
      if (a > vibEnv) vibEnv = a;
    }
    if (vibEnv >= VIB_OFF && vibBall >= 0 && vibBall <= 2) {
      if (now - vibStepMs >= STEP_MS[vibBall]) {
        vibStepMs = now;
        vibIdx = (vibIdx + 1) % 3;
      }
      uint8_t pwm = PWM_MIN + (uint8_t)(vibEnv * (255 - PWM_MIN));
      for (uint8_t m = 0; m < 3; m++) analogWrite(PIN_MOTOR[m], m == vibIdx ? pwm : 0);
      lastProxBall = -1;
      return;
    }
    vibEnv = 0;

    // 2순위: 목표 ±10도(HINT_DEG) 이내 근접 맥동 / ±3.5도 정조준 연속 진동
    int8_t nearBall = -1;
    float minDiff = HINT_DEG;
    for (uint8_t i = 0; i < 3; i++) {
      float diff = fabs(yaw - store.angle[i]);
      if (diff <= minDiff) {
        minDiff = diff;
        nearBall = i;
      }
    }

    if (nearBall < 0) {
      lastProxBall = -1;
      proxPulseOn = false;
      motorsOff();
      return;
    }

    uint8_t outPwm = 0;
    if (minDiff <= LOCK_DEG) {
      outPwm = PROX_PWM_LOCK;
      proxPulseOn = true;
    } else {
      if (nearBall != lastProxBall) {
        lastProxBall = nearBall;
        proxPulseOn = true;
        proxToggleMs = now;
      }
      float prox = 1.0f - ((minDiff - LOCK_DEG) / (HINT_DEG - LOCK_DEG));
      prox = constrain(prox, 0.0f, 1.0f);
      uint16_t halfPeriodMs = 220 - (uint16_t)(prox * 155.0f);
      if (now - proxToggleMs >= halfPeriodMs) {
        proxToggleMs = now;
        proxPulseOn = !proxPulseOn;
      }
      outPwm = proxPulseOn ? (PROX_PWM_MIN + (uint8_t)(prox * (PROX_PWM_LOCK - PROX_PWM_MIN))) : 0;
    }

    for (uint8_t m = 0; m < 3; m++) {
      bool activeMotor = PROX_ALL_MOTORS ? true : (m == nearBall);
      analogWrite(PIN_MOTOR[m], activeMotor ? outPwm : 0);
    }
  }

  // ===================== 버튼 =====================
  bool btnStartLast = false;
  unsigned long btnStartChangedAt = 0;
  bool btnScoreLast[3] = {false, false, false};
  unsigned long btnScoreChangedAt[3] = {0, 0, 0};

  bool pressed(uint8_t pin, bool &lastState, unsigned long &lastChangeTime) {
    bool currentState = (digitalRead(pin) == LOW);
    unsigned long now = millis();
    if (currentState != lastState && now - lastChangeTime > 30) {
      lastState = currentState;
      lastChangeTime = now;
      return currentState;
    }
    return false;
  }

  void handleButtons() {
    if (pressed(PIN_BTN_START, btnStartLast, btnStartChangedAt)) {
      startSession(millis());
      return;
    }
    if (!sessionActive) return;
    for (uint8_t i = 0; i < 3; i++) {
      if (pressed(PIN_BTN_SCORE[i], btnScoreLast[i], btnScoreChangedAt[i])) {
        endSession(i + 1);
        break;
      }
    }
  }

  // ===================== 시리얼 명령 =====================
  void printEvalRow(const __FlashStringHelper *label, const Eval &ev) {
    Serial.print(F("  ")); Serial.print(label);
    Serial.print(F(" | 세션:")); Serial.print(ev.sessions);
    Serial.print(F(" | 성공률:"));
    if (ev.evals > 0) { Serial.print((ev.succ * 100.0f) / ev.evals, 1); Serial.print(F("%")); }
    else              { Serial.print(F("-")); }
    Serial.print(F(" | 평균점수:"));
    if (ev.sessions > 0) Serial.print((float)ev.scoreSum / ev.sessions, 2);
    else                 Serial.print(F("-"));
    Serial.print(F(" | 세션당명중:"));
    if (ev.sessions > 0) Serial.print((float)ev.hits / ev.sessions, 2);
    else                 Serial.print(F("-"));
    Serial.print(F(" | 개입당명중효율:"));
    if (ev.prompts > 0)  Serial.print((float)ev.hits / ev.prompts, 2);
    else                 Serial.print(F("-"));
    Serial.println();
  }

  void printState() {
    Serial.println(F("\n--- 현재 학습 및 효율 비교 상태 (v2.2) ---"));
    Serial.print(F("현재 모드: ")); Serial.println(curMode == MODE_ML ? F("ML 학습 모드") : F("BASE 비교 모드"));
    Serial.print(F("저장된 공 각도 (1/2/3번): "));
    for (uint8_t i = 0; i < 3; i++) { Serial.print(store.angle[i], 1); Serial.print(F("도 ")); }
    Serial.println();

    Serial.println(F("[모드별 효율 비교 (hits/prompts & 세션당 명중)]"));
    printEvalRow(F("ML  "), store.eval[MODE_ML]);
    printEvalRow(F("BASE"), store.eval[MODE_BASE]);

    Serial.println(F("[상황별 멘트 점수 (1:우, 2:좌, 3:천천히, 4:높이) | 대기시간 점수 (3/5/7/9/12초)]"));
    for (uint8_t e = 0; e < N_EV; e++) {
      Serial.print(F("  ")); printEvName(e); Serial.print(F(" : "));
      for (uint8_t p = 0; p < N_PH; p++) { Serial.print(store.q[e][p], 2); Serial.print(' '); }
      Serial.print(F(" | 대기: "));
      for (uint8_t d = 0; d < N_DW; d++) { Serial.print(store.dq[e][d], 2); Serial.print(' '); }
      Serial.println();
    }
    Serial.println(F("------------------------------------------"));
  }

  void printSensorSnapshot() {
    Serial.println(F("---- 센서 상태 확인 (deg/s) ----"));
    for (uint8_t ch = 0; ch < 4; ch++) {
      if (ch == 0) Serial.print(F("물총 (#0)"));
      else { Serial.print(ch); Serial.print(F("번 공 (#")); Serial.print(ch); Serial.print(F(")")); }
      Serial.print(F(" [")); Serial.print(SENSOR_BUS[ch] == 0 ? F("A4/A5") : F("D12/D13"));
      Serial.print(F(" 0x")); Serial.print(SENSOR_ADDR[ch], HEX); Serial.print(F("] "));
      Serial.print(sensorReadOK[ch] ? F("정상") : F("읽기 실패"));
      if (sensorReadOK[ch]) {
        Serial.print(F(" | 보정값 X=")); Serial.print(rate[ch][0] - bias[ch][0], 1);
        Serial.print(F(" Y=")); Serial.print(rate[ch][1] - bias[ch][1], 1);
        Serial.print(F(" Z=")); Serial.print(rate[ch][2] - bias[ch][2], 1);
      }
      Serial.println();
    }
    Serial.print(F("물총 각도=")); Serial.print(yaw, 1);
    Serial.print(F("도 | 회전속도=")); Serial.print(gunRate, 1);
    Serial.print(F(" deg/s | 촉각탐색중=")); Serial.println(isInTactileScan() ? F("예(타이머정지)") : F("아니오"));
    Serial.print(F("공 흔들림 [1, 2, 3번]="));
    Serial.print(ballMag[0], 1); Serial.print(F(", "));
    Serial.print(ballMag[1], 1); Serial.print(F(", "));
    Serial.println(ballMag[2], 1);
    Serial.println(F("--------------------------------"));
  }

  void handleSerial() {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == 'n' || c == 'N') {
        startSession(millis());
      }
      else if (c == 'm' || c == 'M') {
        curMode = (curMode == MODE_ML) ? MODE_BASE : MODE_ML;
        Serial.print(F("[모드 전환] 현재 모드: "));
        Serial.println(curMode == MODE_ML ? F("ML 학습 모드 (촉각탐색 타이머 정지 ON)") : F("BASE 비교 모드 (고정 4초, 타이머 미정지)"));
      }
      else if (c == 'z') {
        yaw = 0;
        float sum = 0; uint8_t cnt = 0;
        for (uint8_t i = 0; i < 40; i++) {
          float g[3] = {0, 0, 0};
          if (imuReadGyro(CH_GUN, g)) { sum += g[GUN_YAW_AXIS]; cnt++; }
          delay(3);
        }
        if (cnt > 0) bias[CH_GUN][GUN_YAW_AXIS] = sum / cnt;
        Serial.println(F("[설정] 물총 0도 및 자이로 영점을 다시 맞췄습니다."));
      }
      else if (c >= '1' && c <= '3') {
        store.angle[c - '1'] = yaw; saveStore();
        Serial.print(F("[설정] ")); Serial.print(c); Serial.print(F("번 공 조준 각도 저장: "));
        Serial.print(yaw, 1); Serial.println(F("도"));
      }
      else if (c == 't' || c == 'T') {
        static uint8_t testTrack = 0;
        testTrack = (testTrack % 8) + 1;
        dfSend(0x03, testTrack);
        Serial.print(F("[트랙 테스트] SD카드 실제 ")); Serial.print(testTrack); Serial.println(F("번 트랙 재생"));
      }
      else if (c == 'p') printState();
      else if (c == 'd') {
        debugOn = !debugOn;
        Serial.println(debugOn ? F("[모드] 실시간 자이로 출력 ON") : F("[모드] 실시간 자이로 출력 OFF"));
        if (debugOn) printSensorSnapshot();
      }
      else if (c == 's') printSensorSnapshot();
      else if (c == '?') {
        Serial.println(F("[명령어] n=새 시작, m=ML/BASE 전환, z=0도+영점, 1/2/3=공 각도 저장, t=SD트랙 확인, d=실시간 자이로, s=센서확인, p=효율/학습표, R=초기화"));
      }
      else if (c == 'R') { resetStore(); Serial.println(F("[초기화] 모든 학습 및 평가 데이터를 초기화했습니다.")); }
    }
  }

  void debugPrint(unsigned long now) {
    static unsigned long last = 0;
    if (!debugOn || now - last < 100) return;
    last = now;

    Serial.println(F("--- 실시간 자이로 (deg/s) ---"));
    Serial.print(F("물총  "));
    if (sensorReadOK[0]) {
      Serial.print(F("X=")); Serial.print(rate[0][0] - bias[0][0], 1);
      Serial.print(F(" Y=")); Serial.print(rate[0][1] - bias[0][1], 1);
      Serial.print(F(" Z=")); Serial.print(rate[0][2] - bias[0][2], 1);
      Serial.print(F(" | 각도=")); Serial.print(yaw, 1); Serial.print(F("도"));
      if (isInTactileScan()) Serial.print(F(" [촉각탐색]"));
    } else {
      Serial.print(F("읽기 실패"));
    }
    Serial.println();

    for (uint8_t i = 0; i < 3; i++) {
      uint8_t ch = i + 1;
      Serial.print(i + 1); Serial.print(F("번 공 "));
      if (!sensorReadOK[ch]) {
        Serial.println(F("읽기 실패"));
        continue;
      }
      Serial.print(F("흔들림=")); Serial.print(ballMag[i], 1);
      Serial.print(F(" / ")); Serial.print(HIT_DPS, 1);
      Serial.print(F(" | 상태="));
      if (armed[i] && hitCandidate[i]) Serial.println(F("판정중"));
      else if (armed[i])               Serial.println(F("대기"));
      else                             Serial.println(F("안정화중"));
    }
    Serial.println(F("-----------------------------"));
  }

  // ===================== setup / loop =====================
  unsigned long lastSensorUs = 0;

  void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println(F("\n=== '쏴아' 물놀이 시스템 부팅 (v2.2 시각장애인 접근성 통합 버전) ==="));

    pinMode(PIN_BTN_START, INPUT_PULLUP);
    for (uint8_t i = 0; i < 3; i++) {
      pinMode(PIN_BTN_SCORE[i], INPUT_PULLUP);
      pinMode(PIN_MOTOR[i], OUTPUT);
      analogWrite(PIN_MOTOR[i], 0);
    }
    randomSeed(analogRead(A0) + micros());

    Wire.begin();
    Wire.setClock(100000);
    Wire.setWireTimeout(3000, true);             // I2C 멈춤 방지 안전장치
    softI2CInit();
    initSensors();
    calibrateBias();

    dfSerial.begin(9600);
    delay(1000);
    dfSend(0x09, 2);  delay(300);
    dfSend(0x06, DF_VOLUME); delay(100);

    loadStore();
    Serial.println(F("준비 완료! (도움말: ? / 새 시작: D2 또는 n / ML↔BASE 전환: m / 트랙 확인: t)"));
    printState();
    lastSensorUs = micros();

    startSession(millis());
  }

  void loop() {
    unsigned long nowMs = millis();
    unsigned long nowUs = micros();

    handleSerial();
    handleButtons();

    if (nowUs - lastSensorUs >= SENSOR_PERIOD_US) {
      float dt = (nowUs - lastSensorUs) * 1e-6f;
      lastSensorUs = nowUs;
      if (dt > 0.1f) dt = 0.1f;
      updateSensors(dt, nowMs);
      if (sessionActive) {
        updateObservation(nowMs);
        evaluateEvents(nowMs, (unsigned long)(dt * 1000.0f + 0.5f));
      }
      updateVibration(dt, nowMs);
    }
    debugPrint(nowMs);
  }