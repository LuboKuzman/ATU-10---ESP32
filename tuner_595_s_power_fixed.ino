// =====================================================================================
// ESP32 automatický anténny tuner (ATU) – L-článok, 10× C + 10× L + prepínač topológie
// OPRAVENÁ VERZIA. Zapojenie pinov a knižnice sú totožné s pôvodným programom,
// takže sketch sa dá nahrať do existujúceho hardvéru bez zmeny zapojenia.
//
// Prehľad opráv (podrobne pri jednotlivých funkciách, označené "OPRAVA"):
//  1) Bez RF signálu (fwd < 0,1 V) sa ladenie nikdy nespúšťa; pri strate RF počas
//     ladenia sa ladenie bezpečne preruší a obnoví sa posledný platný stav relé.
//  2) Ochrana proti nekonečnému preladovaniu, ak sa anténa nedá zladiť pod prah SWR.
//  3) Koeficient odrazu rho je obmedzený na 0..0,99 → SWR nikdy nie je záporné.
//  4) Jemné hľadanie má pevný stred okna (centerL/centerC), okno sa počas behu neposúva.
//  5) Synchronizácia jadier: mutex chráni outputState, piny 74HC595 aj ADC1;
//     namiesto vTaskSuspend/vTaskResume sa používajú task notifikácie (bez súbehu).
//  6) GPIO34: správne INPUT (nemá interný pull-up) + poznámky k strapping pinom.
//  7) Bypass: OLED ukazuje skutočný stav (0 pF / 0 uH), po vypnutí sa obnoví naladenie,
//     stlačenie počas ladenia ladenie okamžite preruší.
//  8) Chýbajúci OLED už program nezastaví – tuner beží ďalej, chyba ide na Serial.
// =====================================================================================

#include <Arduino.h>  // Pri Arduino IDE sa vkladá automaticky; uvedené kvôli prehľadnosti (FreeRTOS typy)

// Zahŕňanie potrebných knižníc pre komunikáciu I2C a OLED displej
#include <Wire.h>  // Knižnica pre protokol I2C, používaná pre komunikáciu s OLED (ESP32 predvolene SDA = GPIO21, SCL = GPIO22)
#include <Adafruit_GFX.h>  // Grafická knižnica pre kreslenie na displejoch
#include <Adafruit_SSD1306.h>  // Špecifická knižnica pre OLED displeje SSD1306

// Definícia konštánt pre počet kondenzátorov a cievok
#define NUM_C 10  // Počet kondenzátorov v binárnom poli (10 bitov, až 1023 kombinácií)
#define NUM_L 10  // Počet cievok v binárnom poli (10 bitov, až 1023 kombinácií)

// Definícia pinov pre shift registre (74HC595)
// POZNÁMKA K HARDVÉRU:
//  - GPIO2 a GPIO5 sú na ESP32 "strapping" piny (čítajú sa pri štarte čipu). GPIO2 musí byť
//    pri nahrávaní firmvéru LOW alebo voľný, GPIO5 pri štarte krátko kmitá. Vstupy 74HC595 sú
//    vysokoimpedančné, takže to zvyčajne neprekáža – nepridávajte na tieto piny pull-up.
//  - Piny 74HC595 OE (13) a SRCLR (10) ESP32 neriadi: zapojte natvrdo OE → GND a SRCLR → VCC.
//    Do inicializácie v setup() preto môžu byť výstupy registrov náhodné (krátke cvaknutie relé).
//  - Medzi 74HC595 a cievky relé patria budiče (napr. ULN2003), 74HC595 relé priamo neutiahne.
const int dataPin = 2;   // GPIO pin pre dátový vstup (SER)
const int clockPin = 4;  // GPIO pin pre hodinový signál (SRCLK)
const int latchPin = 5;  // GPIO pin pre latch (RCLK)

#define NUM_REGISTERS 3  // Počet shift registrov (3 pre 24 bitov, dostatočné pre 21 bitov)

// Globálny stav výstupov (bitové pole: bity 0-9: C, 10-19: L, 20: switch)
// Poradie v kaskáde: updateOutputs() posiela najprv bajt 0 (C0–C7), potom bajt 1 (C8–C9, L0–L5)
// a nakoniec bajt 2 (L6–L9, bit 20 = prepínač, bity 21–23 nevyužité). Bajt 0 teda skončí
// v POSLEDNOM (3.) registri – najďalej od ESP32, bajt 2 v PRVOM registri (pripojenom na GPIO2).
// Prístup k outputState je chránený mutexom hwMutex (pozri nižšie).
uint32_t outputState = 0;

// Definícia pinov pre ďalšie hardvérové komponenty
#define FWD_ADC 36     // ADC pin pre forward voltage z SWR mostíka (tandem match) – GPIO36/VP, ADC1_CH0, iba vstup
#define REV_ADC 39     // ADC pin pre reflected voltage z SWR mostíka – GPIO39/VN, ADC1_CH3, iba vstup
#define BYPASS_BTN 34   // GPIO pin pre tlačidlo bypass (aktívne low)
// OPRAVA: GPIO34–39 sú na ESP32 iba vstupné a NEMAJÚ interný pull-up ani pull-down.
// Pôvodné INPUT_PULLUP na GPIO34 nemalo žiadny účinok a pin plával (náhodné prepínanie bypassu).
// Pripojte EXTERNÝ rezistor 10 kΩ z GPIO34 na +3,3 V a tlačidlo z GPIO34 na GND.
// (Alternatíva: presunúť tlačidlo na GPIO25–GPIO33 a použiť INPUT_PULLUP.)
#define OLED_RESET -1  // Reset pin OLED (nepoužívaný, nastavený na -1 pre softvérový reset)
#define OLED_ADDR 0x3C // I2C adresa OLED (niektoré moduly majú 0x3D)

// Inicializácia objektu OLED displeja
// Parametre: šírka, výška, I2C wire, reset pin
Adafruit_SSD1306 display(128, 64, &Wire, OLED_RESET);

// Polia reálnych hodnôt pre jednotlivé kondenzátory a cievky (binárne vážené)
// Upravte tieto hodnoty podľa vašich skutočných komponentov v tuneri
const float C_values[NUM_C] = {2.2, 5.0, 10.0, 22.0, 47.0, 100.0, 220.0, 470.0, 1000.0, 2200.0};  // Hodnoty v pF
const float L_values[NUM_L] = { 0.05, 0.1, 0.2, 0.4, 0.8, 1.6, 3.2, 6.4, 12.8, 25.6};  // Hodnoty v µH

// Kalibračná konštanta pre meranie výkonu
// Upravte podľa vášho SWR mostíka (tandem match); typicky Power = k * fwd^2
// Príklad: pre 100W max, kalibrujte experimentálne
const float powerCalibration = 100.0;  // Kalibračná konštanta (W / V^2)

// Prahy a časovania (pôvodné hodnoty zachované, nové pomenované konštanty)
const float RF_MIN_VOLTAGE = 0.1f;        // Pod týmto forward napätím (≈ 1 W) sa RF považuje za neprítomné
const float RHO_MAX = 0.99f;              // OPRAVA: horná hranica rho → max. SWR = 1,99/0,01 = 199
const float SWR_TARGET = 1.1f;            // Cieľ ladenia – pri dosiahnutí sa hľadanie hneď ukončí
const float SWR_RETUNE_DELTA = 0.5f;      // O koľko sa musí SWR zmeniť, aby sa po neúspechu znova ladilo
const uint32_t RETUNE_COOLDOWN_MS = 30000; // Min. pauza po neúspešnom ladení pred ďalším automatickým pokusom
const int RELAY_SETTLE_MS = 10;           // Čas na stabilizáciu relé pred meraním
const int MEASURE_PERIOD_MS = 500;        // Perióda monitorovacej úlohy
const int DEBOUNCE_MS = 200;              // Ošetrenie zákmitov tlačidla

// Globálne premenné pre handly úloh (multitasking FreeRTOS)
TaskHandle_t TaskMeasure, TaskTune;  // Handly pre úlohy merania a ladenia

// OPRAVA (synchronizácia jadier): jeden mutex chráni outputState, piny 74HC595 (shiftOut),
// ADC1 a zdieľané premenné bestL/bestC/bestSwitch/lastSwr/lastPower. Jadro 0 a jadro 1
// tak nikdy nepristupujú k hardvéru ani k stavu súčasne.
SemaphoreHandle_t hwMutex;

// Globálne príznaky a prahy
volatile bool autoMode = true;  // Príznak pre automatický režim ladenia (predvolene true)
volatile bool bypass = false;   // Príznak pre režim bypass (všetky relé vypnuté)
float swrThreshold = 1.5;  // Prah SWR, nad ktorým sa spustí ladenie v automatickom režime
int bestL = 0, bestC = 0, bestSwitch = 0;  // Najlepšie (aktuálne aplikované) hodnoty: indukčnosť, kapacita, stav prepínača
float minSWR = 999.0;  // Minimálne SWR nájdené počas posledného ladenia (999 = zatiaľ nič)

volatile bool isTuning = false;     // true, kým beží tuneTask (measureTask vtedy nemeria ani nepíše do registrov)
volatile bool abortTune = false;    // Žiadosť o okamžité prerušenie ladenia (stlačený bypass)
float lastSwr = 999.0, lastPower = 0.0;  // Posledné namerané hodnoty (aj počas ladenia) pre OLED
bool lastHasSignal = false;          // Bol pri poslednom meraní prítomný RF signál?
bool oledOk = false;                 // OPRAVA: OLED je voliteľný – ak chýba, tuner beží ďalej

// Ochrana proti nekonečnému preladovaniu (OPRAVA č. 2)
bool tuneLockout = false;            // true = posledné ladenie nedosiahlo prah, automatika čaká
float lockoutSwr = 0.0;              // SWR, s ktorým ladenie skončilo
uint32_t lockoutSince = 0;           // Kedy (millis) zámok vznikol

// Funkcia na aktualizáciu výstupov cez shift registre
// Volajúci MUSÍ držať hwMutex.
void updateOutputs() {
  digitalWrite(latchPin, LOW);
  for (int i = 0; i < NUM_REGISTERS; i++) {
    byte b = (outputState >> (i * 8)) & 0xFF;  // i = 0 → bajt 0 (C0–C7) ide prvý a skončí v poslednom registri
    shiftOut(dataPin, clockPin, MSBFIRST, b);
  }
  digitalWrite(latchPin, HIGH);  // Nábežná hrana RCLK prenesie dáta naraz na všetky výstupy (relé sa prepnú súčasne)
}

// Funkcia na nastavenie indukčnosti (bity 10-19)
void setInductance(int value) {
  outputState = (outputState & ~(0x3FFUL << 10)) | ((value & 0x3FFUL) << 10);
}

// Funkcia na nastavenie kapacity (bity 0-9)
void setCapacitance(int value) {
  outputState = (outputState & ~0x3FFUL) | (value & 0x3FFUL);
}

// Funkcia na nastavenie prepínača topológie (bit 20)
// 0 = "C in" (kondenzátory pred cievkami), 1 = "C out" (kondenzátory za cievkami)
void setSwitch(bool state) {
  if (state) {
    outputState |= (1UL << 20);
  } else {
    outputState &= ~(1UL << 20);
  }
}

// Pomocná funkcia: nastaví celý stav relé naraz a pošle ho do registrov (volajúci drží hwMutex)
void applyRelays(int sw, int l, int c) {
  setSwitch(sw);
  setInductance(l);
  setCapacitance(c);
  updateOutputs();
}

// Funkcia na meranie SWR (Standing Wave Ratio) a výkonu
// Používa priemerovanie na redukciu šumu ADC na ESP32
// Vráti SWR a výkon cez referencie (out parametre)
// OPRAVA: návratová hodnota = true, ak je prítomný RF signál (fwd >= 0,1 V, t. j. ≥ 1 W).
// Volajúci MUSÍ držať hwMutex (ADC1 nesmú čítať obe jadrá naraz).
bool getMeasurements(float &swr, float &power) {
  int fwdSum = 0, revSum = 0;  // Súčty pre priemerovanie
  for (int i = 0; i < 10; i++) {  // Vzatie 10 vzoriek pre priemerovanie
    fwdSum += analogRead(FWD_ADC);  // Čítanie forward voltage ADC
    revSum += analogRead(REV_ADC);  // Čítanie reflected voltage ADC
    delay(1);  // Krátke oneskorenie medzi vzorkami pre stabilitu
  }
  // Priemer a prevod na napätie (ESP32 ADC: 12-bit, 0-4095, referenčné 3.3V)
  // Upravte škálovanie napätia, ak váš mostík má iné výstupné úrovne
  // Pozn.: ADC ESP32 je nelineárny pri krajoch rozsahu (pod ~0,15 V a nad ~2,5 V);
  // pre presnejšie meranie možno použiť analogReadMilliVolts().
  float fwd = fwdSum / 10.0f / 4095.0f * 3.3f;  // Priemerné forward napätie
  float rev = revSum / 10.0f / 4095.0f * 3.3f;  // Priemerné reflected napätie

  // Výpočet výkonu z forward napätia (Power ≈ k * fwd^2)
  power = powerCalibration * fwd * fwd;

  if (fwd < RF_MIN_VOLTAGE) {  // Ak žiadny signál (nízke forward)
    swr = 999.0;    // Vysoké SWR na indikáciu žiadneho výkonu (nikdy však nespustí ladenie – pozri hasSignal)
    power = 0.0;    // Nulový výkon
    return false;   // OPRAVA: bez RF signálu
  }
  float rho = rev / fwd;  // Koeficient odrazu
  // OPRAVA: pri rev > fwd (šum, prehodené vstupy mostíka) vychádzalo záporné SWR, ktoré
  // falošne splnilo "swr < 1.1" a ukončilo ladenie. rho preto obmedzíme na 0..0,99.
  if (rho < 0.0f) rho = 0.0f;
  if (rho > RHO_MAX) rho = RHO_MAX;
  swr = (1.0f + rho) / (1.0f - rho);  // Vzorec SWR; vďaka obmedzeniu rho nehrozí delenie nulou (max. 199)
  return true;
}

// Funkcia na výpočet reálnej kapacity v pF na základe binárneho indexu
float getRealCapacitance(int value) {
  float realC = 0.0;
  for (int i = 0; i < NUM_C; i++) {
    if ((value >> i) & 1) {  // Ak bit je 1, pridaj hodnotu
      realC += C_values[i];
    }
  }
  return realC;
}

// Funkcia na výpočet reálnej indukčnosti v µH na základe binárneho indexu
float getRealInductance(int value) {
  float realL = 0.0;
  for (int i = 0; i < NUM_L; i++) {
    if ((value >> i) & 1) {  // Ak bit je 1, pridaj hodnotu
      realL += L_values[i];
    }
  }
  return realL;
}

// Funkcia na aktualizáciu OLED displeja s aktuálnym stavom
// Zobrazuje SWR, výkon, reálne hodnoty L v µH a C v pF, topológiu, režim a stav bypass
// OPRAVA: v bypasse sa zobrazí skutočný stav relé (0 uH, 0 pF), počas ladenia "Ladenie...".
void updateDisplay(float swr, float power, int L_idx, int C_idx, bool sw) {
  if (!oledOk) return;  // OPRAVA: bez displeja nič nekreslíme (tuner beží ďalej)
  if (bypass) {         // V bypasse sú všetky relé vypnuté → zobraz nuly
    L_idx = 0;
    C_idx = 0;
    sw = false;
  }
  float realL = getRealInductance(L_idx);  // Vypočítaj reálnu indukčnosť
  float realC = getRealCapacitance(C_idx); // Vypočítaj reálnu kapacitu

  display.clearDisplay();  // Vyčistenie bufferu displeja
  display.setTextSize(1);  // Menšia veľkosť textu, aby sa vošlo viac (upravte podľa potreby)
  display.setTextColor(SSD1306_WHITE);  // Biely text na čiernom pozadí
  display.setCursor(0, 0);  // Začiatok vľavo hore
  display.print("SWR: ");  // Štítok pre SWR
  if (power <= 0.0f) display.print("---");  // Bez RF nemá SWR zmysel
  else display.print(swr, 1);   // Vypíš SWR s 1 desatinným miestom
  display.print("  Pwr: "); // Štítok pre výkon
  display.print(power, 1); // Vypíš výkon s 1 desatinným miestom
  display.println(" W");   // Jednotka W
  display.print("L: ");    // Štítok pre indukčnosť
  display.print(realL, 2); // Vypíš reálnu hodnotu s 2 desatinnými miestami (najmenšia cievka 0,05 µH)
  display.print(" uH  ");  // Jednotka µH (použi 'u' pre µ ak font podporuje)
  display.print("C: ");    // Štítok pre kapacitu
  display.print(realC, 0); // Vypíš reálnu hodnotu ako celé číslo (pF)
  display.println(" pF");  // Jednotka pF
  display.print("Topo: "); // Štítok pre topológiu
  display.print(sw ? "C out" : "C in");  // "C out" ak kondenzátory po, "C in" ak pred
  display.print("  ");     // Medzera
  display.println(autoMode ? "Auto" : "Man");  // Zobraziť auto alebo manuálny režim
  if (bypass) display.println("BYPASS");          // Indikovať, ak je bypass aktívny
  else if (isTuning) display.println("Ladenie..."); // Indikovať prebiehajúce ladenie
  else if (tuneLockout) display.println("Nezladene (cakam)"); // Posledné ladenie nedosiahlo prah
  display.display();  // Odoslať buffer na hardvér displeja
}

// Úloha pre kontinuálne meranie SWR a monitorovanie (beží na jadre 0)
// Táto úloha periodicky kontroluje SWR, aktualizuje displej, spracováva tlačidlo bypass a spúšťa ladenie ak je potrebné
// OPRAVA: počas ladenia (isTuning) nemeria a nepíše do registrov – iba zobrazuje snímku
// hodnôt, ktoré namerala ladiaca úloha. Všetok prístup k hardvéru je pod hwMutex.
void measureTask(void *pvParameters) {
  (void)pvParameters;
  bool wasBypass = false;
  for (;;) {  // Nekonečný cyklus pre úlohu
    float swr = 999.0f, power = 0.0f;
    bool hasSignal = false;
    int dL, dC, dSw;

    if (xSemaphoreTake(hwMutex, portMAX_DELAY) == pdTRUE) {
      if (bypass) {  // Ak je aktívny režim bypass
        applyRelays(0, 0, 0);  // Vypnúť všetky cievky, kondenzátory a reset prepínača na predvolený
      } else if (wasBypass) {
        // OPRAVA: po vypnutí bypassu obnov posledné naladenie
        applyRelays(bestSwitch, bestL, bestC);
      }
      wasBypass = bypass;

      if (!isTuning) {
        hasSignal = getMeasurements(swr, power);  // Zmeraj SWR a výkon
        lastSwr = swr;
        lastPower = power;
        lastHasSignal = hasSignal;
      } else {
        swr = lastSwr;          // Počas ladenia iba snímka z tuneTask
        power = lastPower;
        hasSignal = lastHasSignal;
      }
      dL = bestL; dC = bestC; dSw = bestSwitch;  // Konzistentná kópia pre displej
      xSemaphoreGive(hwMutex);
    } else {
      dL = 0; dC = 0; dSw = 0;
    }

    updateDisplay(swr, power, dL, dC, dSw);  // Aktualizuj OLED s aktuálnymi hodnotami

    // OPRAVA č. 2: uvoľnenie zámku proti preladovaniu – keď RF zmizne (nové vysielanie/pásmo)
    // alebo po uplynutí pauzy sa SWR výrazne zmení.
    if (tuneLockout) {
      if (!hasSignal) {
        tuneLockout = false;
      } else if ((millis() - lockoutSince) > RETUNE_COOLDOWN_MS &&
                 fabsf(swr - lockoutSwr) > SWR_RETUNE_DELTA) {
        tuneLockout = false;
      }
    }

    // OPRAVA č. 1: ladiť len pri prítomnom RF signáli (pôvodne swr = 999 bez RF spúšťalo ladenie stále dokola)
    if (autoMode && hasSignal && swr > swrThreshold && !bypass && !isTuning && !tuneLockout) {
      // Obnov úlohu ladenia na spustenie hľadania lepšieho zladenia
      // OPRAVA č. 5: task notifikácia namiesto vTaskResume – nestratí sa ani sa nespustí dvakrát
      isTuning = true;
      abortTune = false;
      xTaskNotifyGive(TaskTune);
    }

    // Kontrola tlačidla bypass (s debounce)
    if (digitalRead(BYPASS_BTN) == LOW) {  // Tlačidlo stlačené (aktívne low, externý pull-up 10 kΩ!)
      bypass = !bypass;  // Prepni príznak bypass
      if (bypass && isTuning) abortTune = true;  // OPRAVA: bypass počas ladenia ladenie okamžite preruší
      vTaskDelay(DEBOUNCE_MS / portTICK_PERIOD_MS);  // Oneskorenie debounce na zabránenie viacerých spustení
      while (digitalRead(BYPASS_BTN) == LOW) {       // Počkaj na uvoľnenie, aby držanie neprepínalo dokola
        vTaskDelay(20 / portTICK_PERIOD_MS);
      }
    }
    // Oneskorenie úlohy: počkaj 500ms bez blokovania jadra (kompatibilné s FreeRTOS)
    vTaskDelay(MEASURE_PERIOD_MS / portTICK_PERIOD_MS);
  }
}

// Jeden krok ladenia: nastaví relé, počká na ustálenie a zmeria SWR – celé pod mutexom.
// Vráti false, ak treba ladenie prerušiť (bypass alebo strata RF signálu).
bool tuneStep(int sw, int l, int c, float &swr) {
  if (abortTune || bypass) return false;
  bool hasSignal = false;
  float power = 0.0f;
  if (xSemaphoreTake(hwMutex, portMAX_DELAY) == pdTRUE) {
    applyRelays(sw, l, c);  // Jedno updateOutputs() na krok (pôvodne sa volalo až 3×)
    vTaskDelay(RELAY_SETTLE_MS / portTICK_PERIOD_MS);  // Čas na stabilizáciu relé a merania
    hasSignal = getMeasurements(swr, power);  // Zmeraj SWR
    lastSwr = swr;            // Snímka pre OLED (measureTask počas ladenia nemeria)
    lastPower = power;
    lastHasSignal = hasSignal;
    xSemaphoreGive(hwMutex);
  }
  return hasSignal && !abortTune && !bypass;  // OPRAVA č. 1: pri strate RF ladenie prerušíme
}

// Úloha pre ladenie (beží na jadre 1, čaká na notifikáciu kým nie je potrebná)
void tuneTask(void *pvParameters) {
  (void)pvParameters;
  for (;;) {  // Nekonečný cyklus pre úlohu
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // Čakaj na spustenie (OPRAVA: namiesto vTaskSuspend(NULL))

    // Uložíme pôvodný stav – pri prerušení sa k nemu vrátime (relé ostanú v známom stave)
    int prevL, prevC, prevSw;
    xSemaphoreTake(hwMutex, portMAX_DELAY);
    prevL = bestL; prevC = bestC; prevSw = bestSwitch;
    xSemaphoreGive(hwMutex);

    // Kandidáti sa hľadajú lokálne; do globálnych bestL/bestC/bestSwitch sa zapíšu až na konci.
    float candSWR = 999.0f;  // Reset minimálneho SWR na vysokú hodnotu
    int candL = prevL, candC = prevC, candSw = prevSw;
    bool aborted = false;
    bool reached = false;
    float swr = 999.0f;

    // Hrubé hľadanie: kroky po 16 (4 bity) pre rýchlosť
    // = 64 hodnôt L × 64 hodnôt C × 2 topológie = max. 8 192 krokov (~20 ms/krok)
    for (int sw = 0; sw < 2 && !aborted && !reached; sw++) {  // Cyklus cez obe topológie (0 a 1)
      for (int l = 0; l < 1024 && !aborted && !reached; l += 16) {  // Cyklus cez indukčnosť v krokoch 16
        for (int c = 0; c < 1024; c += 16) {  // Cyklus cez kapacitu v krokoch 16
          if (!tuneStep(sw, l, c, swr)) { aborted = true; break; }
          if (swr < candSWR) {  // Ak lepšie ako doterajšie minimum
            candSWR = swr;  // Aktualizuj minimum
            candL = l;      // Ulož najlepšiu indukčnosť
            candC = c;      // Ulož najlepšiu kapacitu
            candSw = sw;    // Ulož najlepší stav prepínača
          }
          if (swr < SWR_TARGET) { reached = true; break; }  // Ak SWR dostatočne nízke, skonči predčasne
        }
      }
    }

    // Jemné hľadanie okolo najlepšieho: ±32 v krokoch 1 (max. 65 × 65 = 4 225 krokov)
    // OPRAVA č. 4: stred okna je pevný (centerL/centerC). Pôvodne sa počítalo bestL + dl,
    // pričom bestL sa v cykle prepisoval → okno sa posúvalo a niektoré hodnoty sa preskočili.
    if (!aborted && !reached) {
      const int centerL = candL;
      const int centerC = candC;
      for (int dl = -32; dl <= 32 && !aborted && !reached; dl++) {  // Delta pre indukčnosť
        int l = centerL + dl;  // Nová hodnota L
        if (l < 0 || l > 1023) continue;  // Preskoč ak mimo rozsahu
        for (int dc = -32; dc <= 32; dc++) {  // Delta pre kapacitu
          int c = centerC + dc;  // Nová hodnota C
          if (c < 0 || c > 1023) continue;  // Preskoč ak mimo rozsahu
          if (!tuneStep(candSw, l, c, swr)) { aborted = true; break; }
          if (swr < candSWR) {  // Ak lepšie
            candSWR = swr;  // Aktualizuj
            candL = l;      // Ulož
            candC = c;      // Ulož
          }
          if (swr < SWR_TARGET) { reached = true; break; }  // Skonči ak dobré
        }
      }
    }

    // Záver (pôvodne návestie done:) – aplikácia výsledku
    xSemaphoreTake(hwMutex, portMAX_DELAY);
    if (aborted) {
      // Prerušené (bypass alebo strata RF): ponechaj posledné platné naladenie.
      // V bypasse relé hneď vypne measureTask; inak sa obnoví pôvodný stav.
      if (!bypass) applyRelays(prevSw, prevL, prevC);
    } else {
      bestL = candL; bestC = candC; bestSwitch = candSw;
      minSWR = candSWR;
      if (!bypass) applyRelays(bestSwitch, bestL, bestC);  // Nastav najlepší prepínač, L a C
      // OPRAVA č. 2: ak sa ani najlepší stav nedostal pod prah, zablokuj automatické
      // preladenie, kým RF nezmizne alebo sa SWR výrazne nezmení (inak by sa ladilo stále dokola).
      if (minSWR > swrThreshold) {
        tuneLockout = true;
        lockoutSwr = minSWR;
        lockoutSince = millis();
      }
    }
    xSemaphoreGive(hwMutex);

    Serial.print(aborted ? "Ladenie prerusene, SWR: " : "Ladenie hotove, min. SWR: ");
    Serial.print(candSWR, 2);
    Serial.println("");

    abortTune = false;
    isTuning = false;  // measureTask znova začne merať
  }
}

void setup() {
  Serial.begin(115200);  // Inicializácia sériovej komunikácie pre debug
  // Inicializácia pinov pre shift registre
  pinMode(dataPin, OUTPUT);
  pinMode(clockPin, OUTPUT);
  pinMode(latchPin, OUTPUT);
  digitalWrite(latchPin, HIGH);  // Začni s high (žiadna zmena pred shift)

  // OPRAVA: GPIO34 nemá interný pull-up → obyčajný vstup + externý 10 kΩ na 3,3 V
  pinMode(BYPASS_BTN, INPUT);  // Nastav pin tlačidla ako vstup

  hwMutex = xSemaphoreCreateMutex();  // Mutex pre hardvér a zdieľaný stav (pred spustením úloh!)

  // Inicializácia výstupov na 0 (hneď na začiatku, aby relé nezostali v náhodnom stave)
  setInductance(0);
  setCapacitance(0);
  setSwitch(0);
  updateOutputs();

  // Inicializácia OLED
  // OPRAVA: pri zlyhaní sa program už nezastaví v for(;;); – tuner funguje aj bez displeja
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);  // Spustenie na adrese 0x3C
  if (!oledOk) {
    Serial.println(F("OLED zlyhal – pokracujem bez displeja"));  // Chyba ak zlyhá
  } else {
    display.clearDisplay();  // Vyčistenie displeja
    display.display();       // Zobrazenie prázdneho
  }

  // Vytvorenie úloh
  // Úloha ladenia sa vytvára prvá, aby jej handle existoval skôr, než ho measureTask použije.
  xTaskCreatePinnedToCore(tuneTask, "Tune", 10000, NULL, 1, &TaskTune, 1);  // Úloha ladenia na jadre 1 (čaká na notifikáciu)
  xTaskCreatePinnedToCore(measureTask, "Measure", 10000, NULL, 1, &TaskMeasure, 0);  // Úloha merania na jadre 0
}

void loop() {
  // Prázdny cyklus, všetko sa deje v úlohách FreeRTOS
  vTaskDelay(1000 / portTICK_PERIOD_MS);  // Uvoľni procesor (loop beží ako samostatná úloha na jadre 1)
}
