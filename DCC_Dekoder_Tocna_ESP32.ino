/* ============================================================================
 * PROJEKT:   DCC_Tocna_TT_24Pozic_ESP32 (Verze pro ESP32 D1 R32)
 * POPIS:     DCC dekodér pro točnu TT (24 pozic po 15°, volitelné aktivní koleje)
 *            - Volitelný ozubený převod (počet zubů motoru / mostu)
 *            - Nejkratší dráha otáčení (Shortest Path) + jednosměrný dojezd (Anti-Backlash)
 *            - Automatické přepólování mostu (bistabilní relé Front/Back)
 *            - Chytrá 3 tlačítka (krátký stisk = kolej/180°, dlouhý = krokování/Home)
 *            - Blokové adresování (CV1/CV9) a ladění přes CV Direct
 * HARDWARE:  ESP32 D1 R32 + 6N137 na GPIO 27 + ULN2003 (GPIO 16, 17, 25, 26)
 * Autor:     Pavel Rybovič (upraveno pro ESP32)
 * ============================================================================ */

#include <NmraDcc.h>
#include <EEPROM.h>
#include <AccelStepper.h>

// ============================================================================
// 1. NASTAVENÍ MECHANICKÉHO PŘEVODU TOČNY
// ============================================================================
// Počet zubů ozubených kol (pro přímý náhon bez převodu nastav oba na 1):
#define GEAR_MOTOR_TEETH   1L   // Počet zubů kolečka na motoru 28BYJ-48
#define GEAR_BRIDGE_TEETH  1L   // Počet zubů kola na trubičce mostu

// Automatický výpočet kroků podle převodu
#define MOTOR_BASE_STEPS 4096L // Půlkrok 28BYJ-48 (64 kroků * převodovka 64)
#define FULL_TURN_STEPS  ((MOTOR_BASE_STEPS * GEAR_BRIDGE_TEETH) / GEAR_MOTOR_TEETH)
#define HALF_TURN_STEPS  (FULL_TURN_STEPS / 2L)
#define STEP_15_DEG      (FULL_TURN_STEPS / 24L) // Přesný rozestup 15° (360° / 24 = 15°)

// ============================================================================
// 2. TABULKA VŠECH 24 POZIC PO 15° (NEPOUŽITÉ POZICE STAČÍ ZAKOMENTOVAT //)
// ============================================================================
// Každý odkomentovaný řádek dostane postupně svou DCC adresu (od CV1 dál):
const long trackBaseSteps[] = {
  STEP_15_DEG * 0L,   // Pozice 1  (0°)   - např. 1. stání výtopny
  STEP_15_DEG * 1L,   // Pozice 2  (15°)  - např. 2. stání výtopny
  STEP_15_DEG * 2L,   // Pozice 3  (30°)  - např. 3. stání výtopny
  STEP_15_DEG * 3L,   // Pozice 4  (45°)  - např. 4. stání výtopny
  STEP_15_DEG * 4L,   // Pozice 5  (60°)
  STEP_15_DEG * 5L,   // Pozice 6  (75°)
  STEP_15_DEG * 6L,   // Pozice 7  (90°)
  STEP_15_DEG * 7L,   // Pozice 8  (105°)
  STEP_15_DEG * 8L,   // Pozice 9  (120°)
  STEP_15_DEG * 9L,   // Pozice 10 (135°)
  STEP_15_DEG * 10L,  // Pozice 11 (150°) - např. 1. příjezdová kolej
  STEP_15_DEG * 11L,  // Pozice 12 (165°) - např. 2. příjezdová kolej
  STEP_15_DEG * 12L,  // Pozice 13 (180°) - např. 3. příjezdová kolej
  STEP_15_DEG * 13L,  // Pozice 14 (195°)
  STEP_15_DEG * 14L,  // Pozice 15 (210°)
  STEP_15_DEG * 15L,  // Pozice 16 (225°)
  STEP_15_DEG * 16L,  // Pozice 17 (240°)
  STEP_15_DEG * 17L,  // Pozice 18 (255°)
  STEP_15_DEG * 18L,  // Pozice 19 (270°)
  STEP_15_DEG * 19L,  // Pozice 20 (285°)
  STEP_15_DEG * 20L,  // Pozice 21 (300°)
  STEP_15_DEG * 21L,  // Pozice 22 (315°)
  STEP_15_DEG * 22L,  // Pozice 23 (330°)
  STEP_15_DEG * 23L   // Pozice 24 (345°)
};

// Automatický výpočet počtu aktivních kolejí podle odkomentovaných řádků:
#define NUM_TRACKS (sizeof(trackBaseSteps) / sizeof(trackBaseSteps[0]))

// ============================================================================
// 3. BEZPEČNÉ PINY NA DESCE ESP32 D1 R32
// ============================================================================
#define DCC_PIN      27   // GPIO 27 (na desce D1 R32 označeno jako D6 / IO27)
#define ACK_TEST_LED 2    // Vestavěná modrá LED na desce D1 R32 (indikace CV zápisu)

// Motor 28BYJ-48 + ULN2003
#define MOTOR_IN1 16      // IN1
#define MOTOR_IN2 17      // IN2
#define MOTOR_IN3 25      // IN3
#define MOTOR_IN4 26      // IN4

// Koncový snímač Home (Hallův senzor) a bistabilní relé přepólování mostu
#define HOME_SENSOR_PIN          13   // Má interní pull-up
#define HOME_SENSOR_ACTIVE_STATE LOW
#define RELAY_FRONT_PIN          14   // Impuls pro relé FRONT
#define RELAY_BACK_PIN           18   // Impuls pro relé BACK

// Ruční ovládací panel (3 tlačítka proti GND + kontrolka polohy / S88)
#define BUTTON_LEFT  19   // Tlačítko VLEVO (interní pull-up)
#define BUTTON_RIGHT 21   // Tlačítko VPRAVO (interní pull-up)
#define BUTTON_TURN  22   // Tlačítko OTOČIT 180° / HOME (interní pull-up)
#define POSITION_LED 23   // Kontrolka dosažení polohy / zpětné hlášení S88

// ============================================================================
// 4. KONFIGURACE CV A EEPROM
// ============================================================================
#define CV_ACCESSORY_DECODER_ADDRESS_LSB 1
#define CV_ACCESSORY_DECODER_ADDRESS_MSB 9
#define CV_VERSION_ID      7
#define CV_MANUFACTURER_ID 8
#define CV_29_CONFIG       29

#define CV_TT_BACKLASH     240  // Vůle převodovky (kroky pro jednosměrný dojezd, výchozí 25)
#define CV_TT_HOME_LSB     241  // Poloha snímače Home LSB
#define CV_TT_HOME_MSB     242  // Poloha snímače Home MSB
#define CV_TT_SPEED        243  // Rychlost motoru * 10 kroků/s (výchozí 50 -> 500 kroků/s)

#define EEPROM_SIZE          1024
#define EEPROM_MAGIC_ADDRESS 720
#define EEPROM_MAGIC_VALUE   0xC6
#define BUILD_SIGNATURE_ADDR 920

// Pořadí pinů IN1, IN3, IN2, IN4 je správně pro 28BYJ-48 v půlkrokovém režimu
AccelStepper stepper1(AccelStepper::HALF4WIRE, MOTOR_IN1, MOTOR_IN3, MOTOR_IN2, MOTOR_IN4);
NmraDcc Dcc;

// Proměnné načítané z CV
uint8_t  cvBacklash = 25;
int16_t  cvHomePos  = 0;
uint16_t cvSpeed    = 500;

// Stav točny a jednosměrného dojezdu
uint8_t  currentTrackIdx    = 0;
bool     currentIsBack      = false;
bool     lastIsRunningState = false;
uint32_t relayTimerTick     = 0;
bool     lastPolarityBack   = false;

// Pomocné proměnné pro Anti-Backlash
bool     pendingBacklashReturn = false;
long     finalTargetSteps      = 0;

// Proměnné pro chytrá tlačítka
uint32_t btnPressStart[3]  = {0, 0, 0};
bool     btnWasPressed[3]  = {false, false, false};
bool     btnLongHandled[3] = {false, false, false};
uint32_t lastJogMillis     = 0;

// ============================================================================
// POMOCNÉ FUNKCE EEPROM A CV
// ============================================================================
void eepromUpdate(int addr, uint8_t val) {
  if (EEPROM.read(addr) != val) {
    EEPROM.write(addr, val);
    EEPROM.commit();
  }
}

void setFactoryCV(uint16_t cv, uint8_t value) {
  if (Dcc.getCV(cv) != value) {
    Dcc.setCV(cv, value);
  }
}

void initializeFactoryEEPROM() {
  if (EEPROM.read(EEPROM_MAGIC_ADDRESS) == EEPROM_MAGIC_VALUE) return;

  setFactoryCV(CV_ACCESSORY_DECODER_ADDRESS_LSB, 0x01); // Základní blok = 1
  setFactoryCV(CV_ACCESSORY_DECODER_ADDRESS_MSB, 0x00);
  setFactoryCV(CV_VERSION_ID, 0x03);
  setFactoryCV(CV_MANUFACTURER_ID, 0x0D);
  setFactoryCV(CV_29_CONFIG, 0x80);

  setFactoryCV(CV_TT_BACKLASH, 25);
  setFactoryCV(CV_TT_HOME_LSB, 0);
  setFactoryCV(CV_TT_HOME_MSB, 0);
  setFactoryCV(CV_TT_SPEED,    50); // 50 * 10 = 500 kroků/s

  eepromUpdate(EEPROM_MAGIC_ADDRESS, EEPROM_MAGIC_VALUE);
}

void forceFactoryReset() {
  eepromUpdate(EEPROM_MAGIC_ADDRESS, 0x00);
  initializeFactoryEEPROM();
}

bool isFreshUpload() {
  const char buildTime[] = __DATE__ " " __TIME__;
  bool mismatch = false;
  for (uint8_t i = 0; i < sizeof(buildTime); i++) {
    if (EEPROM.read(BUILD_SIGNATURE_ADDR + i) != buildTime[i]) {
      mismatch = true;
      break;
    }
  }
  if (mismatch) {
    for (uint8_t i = 0; i < sizeof(buildTime); i++) {
      EEPROM.write(BUILD_SIGNATURE_ADDR + i, buildTime[i]);
    }
    EEPROM.commit();
    return true;
  }
  return false;
}

void loadAllCVs() {
  cvBacklash = Dcc.getCV(CV_TT_BACKLASH);
  uint16_t rawHome = Dcc.getCV(CV_TT_HOME_LSB) | ((uint16_t)Dcc.getCV(CV_TT_HOME_MSB) << 8);
  cvHomePos = (int16_t)rawHome;

  uint8_t spd = Dcc.getCV(CV_TT_SPEED);
  if (spd < 5) spd = 5;
  cvSpeed = (uint16_t)spd * 10;

  stepper1.setMaxSpeed(cvSpeed);
  stepper1.setAcceleration(cvSpeed / 2.0);
}

// ============================================================================
// LOGIKA POHYBU TOČNY (SHORTEST PATH + ANTI-BACKLASH + POLARITA)
// ============================================================================
long normalizeAngleSteps(long steps) {
  long mod = steps % FULL_TURN_STEPS;
  if (mod < 0) mod += FULL_TURN_STEPS;
  return mod;
}

void setBridgePolarity(bool backDirection) {
  if (backDirection == lastPolarityBack) return;
  lastPolarityBack = backDirection;

  if (backDirection) {
    digitalWrite(RELAY_BACK_PIN, HIGH);
    Serial.println("-> Prepolovani mostu: BACK (180 st.)");
  } else {
    digitalWrite(RELAY_FRONT_PIN, HIGH);
    Serial.println("-> Prepolovani mostu: FRONT (0 st.)");
  }
  relayTimerTick = millis();
}

void goToTrack(uint8_t trackIdx, bool backDirection) {
  if (trackIdx >= NUM_TRACKS) return;

  currentTrackIdx = trackIdx;
  currentIsBack   = backDirection;

  long desiredMod = trackBaseSteps[trackIdx] + (backDirection ? HALF_TURN_STEPS : 0L);
  desiredMod = normalizeAngleSteps(desiredMod);

  long currentPos = stepper1.currentPosition();
  long currentMod = normalizeAngleSteps(currentPos);
  long delta = desiredMod - currentMod;

  if (delta > HALF_TURN_STEPS) {
    delta -= FULL_TURN_STEPS;
  } else if (delta < -HALF_TURN_STEPS) {
    delta += FULL_TURN_STEPS;
  }

  if (delta == 0 && !stepper1.isRunning()) return;

  long targetAbsolute = currentPos + delta;

  digitalWrite(POSITION_LED, LOW);
  stepper1.enableOutputs();

  if (delta < 0 && cvBacklash > 0) {
    pendingBacklashReturn = true;
    finalTargetSteps = targetAbsolute;
    stepper1.moveTo(targetAbsolute - cvBacklash);
  } else {
    pendingBacklashReturn = false;
    finalTargetSteps = targetAbsolute;
    stepper1.moveTo(targetAbsolute);
  }

  Serial.print("* Tocna -> Aktivni kolej #"); Serial.print(trackIdx + 1);
Serial.print(backDirection ? " [BACK]" : " [FRONT]");
Serial.print(" | Cilovy uhel: "); Serial.print((desiredMod * 360L) / FULL_TURN_STEPS);
Serial.print(" st. | Posun: "); Serial.print(delta); Serial.println(" kroku");
}
bool moveToHomePosition() {
Serial.println("Kalibrace: Hledam Home snimac...");
pinMode(HOME_SENSOR_PIN, INPUT_PULLUP);
digitalWrite(POSITION_LED, LOW);
stepper1.enableOutputs();
stepper1.move(FULL_TURN_STEPS * 2L);
unsigned long startTime = millis();
unsigned long triggerStart = 0;
while (true) {
stepper1.run();
Dcc.process();
yield(); // Ochrana proti Task Watchdog resetu na ESP32
if (digitalRead(HOME_SENSOR_PIN) == HOME_SENSOR_ACTIVE_STATE) {
if (triggerStart == 0) {
triggerStart = millis();
} else if (millis() - triggerStart >= 15) {
// Snímač je sepnutý souvisle 15 ms -> skutečný průjezd, žádné rušení
break;
}
} else {
triggerStart = 0;
}
if (millis() - startTime > 30000) {
Serial.println("CHYBA: Home snimac nenalezen (timeout 30s)!");
stepper1.stop();
stepper1.disableOutputs();
return false;
}
}
stepper1.stop();
stepper1.setCurrentPosition(cvHomePos);
pendingBacklashReturn = false;
Serial.print("Home nalezen! Referencni poloha nastavena na: ");
Serial.println(cvHomePos);
return true;
}
// ============================================================================
// NMRA DCC CALLBACKY
// ============================================================================
void notifyCVAck(void) {
digitalWrite(ACK_TEST_LED, HIGH);
delay(6);
digitalWrite(ACK_TEST_LED, LOW);
}
void notifyCVChange(uint16_t CV, uint8_t Value) {
Serial.print("CV "); Serial.print(CV);
Serial.print(" -> "); Serial.println(Value);
if ((CV == 10 && Value == 33) || (CV == CV_MANUFACTURER_ID && (Value == 8 || Value == 33))) {
Serial.println("-> TOVARNI RESET TOCNY!");
forceFactoryReset();
loadAllCVs();
return;
}
if (CV == CV_ACCESSORY_DECODER_ADDRESS_LSB || CV == CV_ACCESSORY_DECODER_ADDRESS_MSB) {
Serial.print("-> Nova zakladni adresa bloku: "); Serial.println(Dcc.getAddr());
return;
}
if (CV == CV_TT_BACKLASH) {
cvBacklash = Value;
} else if (CV == CV_TT_HOME_LSB || CV == CV_TT_HOME_MSB || CV == CV_TT_SPEED) {
loadAllCVs();
}
}
void notifyDccAccState(uint16_t Addr, uint16_t BoardAddr, uint8_t OutputAddr, uint8_t State) {
uint16_t baseBoardAddr = Dcc.getAddr();
uint8_t numBlocks = (NUM_TRACKS + 3) / 4;
if (BoardAddr >= baseBoardAddr && BoardAddr < (baseBoardAddr + numBlocks)) {
uint8_t blockIndex  = BoardAddr - baseBoardAddr;
uint8_t localOutput = OutputAddr / 2;
uint8_t trackIdx    = (blockIndex * 4) + localOutput;
bool    isBack      = (OutputAddr % 2) != 0;
if (trackIdx < NUM_TRACKS && State != 0) {
goToTrack(trackIdx, isBack);
}
}
}
// ============================================================================
// CHYTRÉ OVLÁDÁNÍ 3 TLAČÍTEK (KRÁTKÝ A DLOUHÝ STISK)
// ============================================================================
void handleButtons() {
const uint8_t pins[3] = {BUTTON_LEFT, BUTTON_RIGHT, BUTTON_TURN};
uint32_t now = millis();
for (uint8_t i = 0; i < 3; i++) {
bool pressed = (digitalRead(pins[i]) == LOW);
if (pressed && !btnWasPressed[i]) {
btnWasPressed[i]  = true;
btnLongHandled[i] = false;
btnPressStart[i]  = now;
} else if (pressed && btnWasPressed[i]) {
if (i == 0 || i == 1) {
if ((now - btnPressStart[i] > 600) && (now - lastJogMillis > 35)) {
btnLongHandled[i] = true;
lastJogMillis = now;
digitalWrite(POSITION_LED, LOW);
stepper1.enableOutputs();
stepper1.move(i == 0 ? -1 : 1);
}
} else if (i == 2) {
if ((now - btnPressStart[i] > 2000) && !btnLongHandled[i]) {
btnLongHandled[i] = true;
if (moveToHomePosition()) {
goToTrack(0, false);
}
}
}
} else if (!pressed && btnWasPressed[i]) {
if (!btnLongHandled[i] && (now - btnPressStart[i] > 40)) {
if (i == 0) {
uint8_t prev = (currentTrackIdx == 0) ? (NUM_TRACKS - 1) : (currentTrackIdx - 1);
goToTrack(prev, currentIsBack);
} else if (i == 1) {
uint8_t next = (currentTrackIdx == NUM_TRACKS - 1) ? 0 : (currentTrackIdx + 1);
goToTrack(next, currentIsBack);
} else if (i == 2) {
goToTrack(currentTrackIdx, !currentIsBack);
}
}
btnWasPressed[i] = false;
}
}
}
// ============================================================================
// SETUP A LOOP
// ============================================================================
void setup() {
Serial.begin(115200);
delay(200);
if (!EEPROM.begin(EEPROM_SIZE)) {
Serial.println("CHYBA: Nepodarilo se inicializovat EEPROM!");
}
pinMode(ACK_TEST_LED, OUTPUT);
digitalWrite(ACK_TEST_LED, LOW);
pinMode(RELAY_FRONT_PIN, OUTPUT);
pinMode(RELAY_BACK_PIN, OUTPUT);
digitalWrite(RELAY_FRONT_PIN, LOW);
digitalWrite(RELAY_BACK_PIN, LOW);
pinMode(BUTTON_LEFT, INPUT_PULLUP);
pinMode(BUTTON_RIGHT, INPUT_PULLUP);
pinMode(BUTTON_TURN, INPUT_PULLUP);
pinMode(POSITION_LED, OUTPUT);
digitalWrite(POSITION_LED, LOW);
Serial.println("\n=== DCC Tocna TT na ESP32 D1 R32 (24 pozic po 15 st. + Prevod + Shortest Path) ===");
Serial.print("Aktivnich koleji: "); Serial.print(NUM_TRACKS);
Serial.print(" | Prevod: "); Serial.print(GEAR_MOTOR_TEETH);
Serial.print(":"); Serial.println(GEAR_BRIDGE_TEETH);
// Vypnutý interní pull-up (používáme externí 1k5 na 3.3V)
Dcc.pin(digitalPinToInterrupt(DCC_PIN), DCC_PIN, 0);
Dcc.init(MAN_ID_DIY, 1, FLAGS_DCC_ACCESSORY_DECODER, 0);
if (isFreshUpload()) {
forceFactoryReset();
} else {
initializeFactoryEEPROM();
}
loadAllCVs();
uint16_t startAccAddr = ((Dcc.getAddr() - 1) * 4) + 1;
Serial.print("Zakladni blok (CV1): "); Serial.print(Dcc.getAddr());
Serial.print(" -> DCC adresy aktivnich koleji: "); Serial.print(startAccAddr);
Serial.print(" .. "); Serial.println(startAccAddr + NUM_TRACKS - 1);
if (moveToHomePosition()) {
goToTrack(0, false);
}
}
void loop() {
Dcc.process();
stepper1.run();
if (stepper1.isRunning() != lastIsRunningState) {
lastIsRunningState = stepper1.isRunning();
if (!lastIsRunningState) {
if (pendingBacklashReturn) {
pendingBacklashReturn = false;
stepper1.moveTo(finalTargetSteps);
lastIsRunningState = true;
} else {
stepper1.disableOutputs();
setBridgePolarity(currentIsBack);
digitalWrite(POSITION_LED, HIGH);
Serial.println("Tocna v cilove poloze (civky vypnuty, kontrolka ON).");
}
}
}
if (digitalRead(RELAY_BACK_PIN) == HIGH && (millis() - relayTimerTick > 50)) {
digitalWrite(RELAY_BACK_PIN, LOW);
}
if (digitalRead(RELAY_FRONT_PIN) == HIGH && (millis() - relayTimerTick > 50)) {
digitalWrite(RELAY_FRONT_PIN, LOW);
}
handleButtons();
}
