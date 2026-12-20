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
//
// RÝCHLA VERZIA (optimalizácie, označené "ZRÝCHLENIE"):
//  A) ADC: 8 rýchlych vzoriek bez delay(1), orezaný priemer (bez max/min) → ~0,5 ms namiesto ~10 ms.
//  B) Relé: ak sa nový stav zhoduje s tým, čo už je v registroch, nič sa neposiela a nečaká sa.
//  C) Ladenie: kontrola priamej cesty (L=0, C=0) → logaritmická hrubá mriežka 10×10×2 (max. 200 krokov)
//     → viacúrovňový zostup po súradniciach s krokmi 64, 32, 16, 8, 4, 2, 1 (presnosť 1 LSB).
//     Najhorší prípad ~3 s namiesto ~4 min 8 s, typicky 0,5–1,5 s.
//  D) Tlačidlo Bypass sa číta každých 50 ms, OLED sa obnovuje každých 250 ms, I2C beží na 400 kHz.
//  E) Na Serial sa po každom ladení vypíše počet krokov, čas v ms a výsledok.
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
// ZRÝCHLENIE: stav, ktorý je naposledy zapísaný (zachytený) v 74HC595. 0xFFFFFFFF = neznámy → prvý zápis prebehne vždy.
uint32_t latchedState = 0xFFFFFFFFUL;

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
const float SWR_GOOD_ENOUGH = 1.1f;       // Cieľ ladenia – pri dosiahnutí sa hľadanie hneď ukončí
const float SWR_RETUNE_DELTA = 0.5f;      // O koľko sa musí SWR zmeniť, aby sa po neúspechu znova ladilo
const uint32_t RETUNE_COOLDOWN_MS = 30000; // Min. pauza po neúspešnom ladení pred ďalším automatickým pokusom
// Čas na stabilizáciu relé pred meraním. Omron G2R-1-E: prítah typ. 7–8 ms, max. 15 ms.
// Podľa vašich relé môžete nastaviť 8 až 15 ms (menej = rýchlejšie, ale riziko merania počas zákmitu).
const int RELAY_SETTLE_MS = 10;
const int ADC_SAMPLES = 8;                // ZRÝCHLENIE: počet rýchlych vzoriek ADC (krajné 2 sa zahodia)
const int ADC_SAMPLE_GAP_US = 20;         // ZRÝCHLENIE: medzera medzi vzorkami v µs (namiesto delay(1) = 1000 µs)
const int BTN_POLL_MS = 50;               // ZRÝCHLENIE: perióda čítania tlačidla Bypass (pôvodne 500 ms)
const int OLED_REFRESH_MS = 250;          // Perióda merania a obnovy OLED v pokoji (I2C zostane málo vyťažené)
const int MAX_MOVES_PER_AXIS = 4;         // Max. posunov jedným smerom na os a úroveň kroku (poistka času)

// ZRÝCHLENIE: logaritmická hrubá mriežka pre 10-bitové banky L aj C.
// Lineárny krok 16 dával 64 bodov na os (tisíce krokov), krok 64 by zas preskočil malé hodnoty
// potrebné na 10/15/20 m. Logaritmické rozostupy pokryjú husto malé hodnoty (0, 4, 10, 22 …)
// aj veľké až po 1023 – iba 10 bodmi na os.
const int COARSE_GRID[10] = {0, 4, 10, 22, 45, 90, 180, 340, 620, 1023};
const int FINE_STEPS[7] = {64, 32, 16, 8, 4, 2, 1};  // Úrovne kroku pre zostup po súradniciach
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
  latchedState = outputState;    // ZRÝCHLENIE: zapamätaj si, čo je v registroch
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
// ZRÝCHLENIE: ak sú požadované 3 bajty totožné s tými, ktoré už sú v registroch, nič sa neposiela.
// Vráti true, ak sa relé naozaj prepli (vtedy treba čakať na ustálenie).
bool applyRelays(int sw, int l, int c) {
  setSwitch(sw);
  setInductance(l);
  setCapacitance(c);
  if (outputState == latchedState) return false;
  updateOutputs();
  return true;
}

// Funkcia na meranie SWR (Standing Wave Ratio) a výkonu
// Používa priemerovanie na redukciu šumu ADC na ESP32
// Vráti SWR a výkon cez referencie (out parametre)
// OPRAVA: návratová hodnota = true, ak je prítomný RF signál (fwd >= 0,1 V, t. j. ≥ 1 W).
// Volajúci MUSÍ držať hwMutex (ADC1 nesmú čítať obe jadrá naraz).
bool getMeasurements(float &swr, float &power) {
  // Pôvodne: 10 vzoriek s delay(1) medzi nimi = ~10 ms na meranie (pri tisícoch krokov ladenia minúty).
  // ZRÝCHLENIE: 8 rýchlych vzoriek s 20 µs medzerou, FWD a REV sa čítajú striedavo (rovnaký okamih),
  // najvyššia a najnižšia vzorka sa zahodí (odolnosť voči špičkám pri prepínaní a RF šumu),
  // priemer sa robí zo stredných 6 vzoriek. Celé meranie trvá ~0,4–0,5 ms.
  int fwdSum = 0, revSum = 0;  // Súčty pre priemerovanie
  int fMin = 4095, fMax = 0, rMin = 4095, rMax = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) {
    int f = analogRead(FWD_ADC);  // Čítanie forward voltage ADC
    int r = analogRead(REV_ADC);  // Čítanie reflected voltage ADC
    fwdSum += f; revSum += r;
    if (f < fMin) fMin = f;
    if (f > fMax) fMax = f;
    if (r < rMin) rMin = r;
    if (r > rMax) rMax = r;
    if (i < ADC_SAMPLES - 1) delayMicroseconds(ADC_SAMPLE_GAP_US);  // Krátka medzera namiesto 1 ms
  }
  fwdSum -= fMin + fMax;  // Orezaný priemer: zahoď krajné hodnoty
  revSum -= rMin + rMax;
  const float n = (float)(ADC_SAMPLES - 2);
  // Priemer a prevod na napätie (ESP32 ADC: 12-bit, 0-4095, referenčné 3.3V)
  // Upravte škálovanie napätia, ak váš mostík má iné výstupné úrovne
  // Pozn.: ADC ESP32 je nelineárny pri krajoch rozsahu (pod ~0,15 V a nad ~2,5 V);
  // pre presnejšie meranie možno použiť analogReadMilliVolts().
  float fwd = fwdSum / n / 4095.0f * 3.3f;  // Priemerné forward napätie
  float rev = revSum / n / 4095.0f * 3.3f;  // Priemerné reflected napätie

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
// ZRÝCHLENIE: cyklus beží každých 50 ms (rýchla odozva tlačidla Bypass), meranie a OLED každých 250 ms
// alebo hneď po zmene bypassu.
void measureTask(void *pvParameters) {
  (void)pvParameters;
  bool wasBypass = false;
  uint32_t lastRefresh = 0;
  for (;;) {  // Nekonečný cyklus pre úlohu
    bool bypassChanged = (bypass != wasBypass);
    if (bypassChanged || (millis() - lastRefresh) >= (uint32_t)OLED_REFRESH_MS) {
      lastRefresh = millis();
      float swr = 999.0f, power = 0.0f;
      bool hasSignal = false;
      int dL = 0, dC = 0, dSw = 0;

      if (xSemaphoreTake(hwMutex, portMAX_DELAY) == pdTRUE) {
        if (bypass) {  // Ak je aktívny režim bypass
          applyRelays(0, 0, 0);  // Vypnúť všetky cievky, kondenzátory a reset prepínača na predvolený
        } else if (wasBypass && !isTuning) {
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
      }

      updateDisplay(swr, power, dL, dC, dSw);  // Aktualizuj OLED s aktuálnymi hodnotami

      // OPRAVA č. 2: uvoľnenie zámku proti preladovaniu – keď RF zmizne (nové vysielanie/pásmo)
      // alebo po uplynutí pauzy sa SWR výrazne zmení.
      if (tuneLockout && !isTuning) {
        if (!hasSignal) {
          tuneLockout = false;
        } else if ((millis() - lockoutSince) > RETUNE_COOLDOWN_MS &&
                   fabsf(swr - lockoutSwr) > SWR_RETUNE_DELTA) {
          tuneLockout = false;
        }
      }

      // OPRAVA č. 1: ladiť len pri prítomnom RF signáli
      if (autoMode && hasSignal && swr > swrThreshold && !bypass && !isTuning && !tuneLockout) {
        // Obnov úlohu ladenia na spustenie hľadania lepšieho zladenia
        // OPRAVA č. 5: task notifikácia namiesto vTaskResume – nestratí sa ani sa nespustí dvakrát
        isTuning = true;
        abortTune = false;
        xTaskNotifyGive(TaskTune);
      }
    }

    // Kontrola tlačidla bypass (s debounce) – ZRÝCHLENIE: každých 50 ms
    if (digitalRead(BYPASS_BTN) == LOW) {  // Tlačidlo stlačené (aktívne low, externý pull-up 10 kΩ!)
      bypass = !bypass;  // Prepni príznak bypass
      if (bypass && isTuning) abortTune = true;  // OPRAVA: bypass počas ladenia ladenie okamžite preruší
      vTaskDelay(DEBOUNCE_MS / portTICK_PERIOD_MS);  // Oneskorenie debounce na zabránenie viacerých spustení
      while (digitalRead(BYPASS_BTN) == LOW) {       // Počkaj na uvoľnenie, aby držanie neprepínalo dokola
        vTaskDelay(20 / portTICK_PERIOD_MS);
      }
    }
    // Oneskorenie úlohy bez blokovania jadra (kompatibilné s FreeRTOS)
    vTaskDelay(BTN_POLL_MS / portTICK_PERIOD_MS);
  }
}

// ---- Stav prebiehajúceho ladenia (používa iba tuneTask na jadre 1) ----
float candSWR = 999.0f;               // Najlepšie SWR v tomto ladení
int candL = 0, candC = 0, candSw = 0; // Najlepší kandidát (do bestL/bestC/bestSwitch sa zapíše až na konci)
int tuneSteps = 0;                    // Počet meraní (krokov) v tomto ladení – pre telemetriu
bool tuneReached = false;             // Dosiahnuté SWR < SWR_GOOD_ENOUGH

// Jeden krok ladenia: nastaví relé, počká na ustálenie a zmeria SWR – celé pod mutexom.
// Vráti false, ak treba ladenie prerušiť (bypass alebo strata RF signálu).
// ZRÝCHLENIE: ak sa relé nemenia, nečaká sa RELAY_SETTLE_MS, iba sa zmeria (~0,5 ms).
bool tuneStep(int sw, int l, int c, float &swr) {
  if (abortTune || bypass) return false;
  bool hasSignal = false;
  float power = 0.0f;
  if (xSemaphoreTake(hwMutex, portMAX_DELAY) == pdTRUE) {
    if (applyRelays(sw, l, c)) {  // Jedno updateOutputs() na krok, a to len pri zmene
      vTaskDelay(RELAY_SETTLE_MS / portTICK_PERIOD_MS);  // Čas na stabilizáciu relé a merania
    }
    hasSignal = getMeasurements(swr, power);  // Zmeraj SWR
    lastSwr = swr;            // Snímka pre OLED (measureTask počas ladenia nemeria)
    lastPower = power;
    lastHasSignal = hasSignal;
    xSemaphoreGive(hwMutex);
  }
  tuneSteps++;
  return hasSignal && !abortTune && !bypass;  // OPRAVA č. 1: pri strate RF ladenie prerušíme
}

// Vyskúša jeden bod a prípadne ho uloží ako najlepší kandidát.
// Návrat: -1 = prerušiť ladenie, 1 = bod je lepší (zlepšenie), 0 = nie je lepší.
int probe(int sw, int l, int c) {
  if (l < 0) l = 0;
  if (l > 1023) l = 1023;
  if (c < 0) c = 0;
  if (c > 1023) c = 1023;
  float swr = 999.0f;
  if (!tuneStep(sw, l, c, swr)) return -1;
  int improved = 0;
  if (swr < candSWR) {  // Ak lepšie ako doterajšie minimum
    candSWR = swr;  // Aktualizuj minimum
    candL = l;      // Ulož najlepšiu indukčnosť
    candC = c;      // Ulož najlepšiu kapacitu
    candSw = sw;    // Ulož najlepší stav prepínača
    improved = 1;
  }
  if (swr < SWR_GOOD_ENOUGH) tuneReached = true;  // Ak SWR dostatočne nízke, skonči predčasne
  return improved;
}

// Zostup po jednej osi (axis 0 = L, 1 = C) s daným krokom.
// Skúsi +krok; ak sa zlepší, pokračuje tým smerom (max. MAX_MOVES_PER_AXIS), inak skúsi -krok.
// Návrat false = ladenie prerušiť.
bool descendAxis(int axis, int step) {
  for (int dir = 1; dir >= -1; dir -= 2) {
    int moves = 0;
    while (moves < MAX_MOVES_PER_AXIS && !tuneReached) {
      int l = candL, c = candC;
      if (axis == 0) l += dir * step; else c += dir * step;
      if (l < 0 || l > 1023 || c < 0 || c > 1023) break;  // Mimo rozsahu banky
      int res = probe(candSw, l, c);
      if (res < 0) return false;
      if (res == 0) break;  // Neprinieslo zlepšenie → koniec tohto smeru
      moves++;
    }
    if (moves > 0 || tuneReached) break;  // Smer +krok pomohol → opačný smer netreba skúšať
  }
  return true;
}

// Úloha pre ladenie (beží na jadre 1, čaká na notifikáciu kým nie je potrebná)
// ZRÝCHLENIE: pôvodná hrubá mriežka s krokom 16 (8 192 krokov) + jemné okno ±32 (4 225 krokov)
// trvala v najhoršom prípade ~4 min 8 s. Nový postup má max. ~290 krokov (~3 s).
void tuneTask(void *pvParameters) {
  (void)pvParameters;
  for (;;) {  // Nekonečný cyklus pre úlohu
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // Čakaj na spustenie (OPRAVA: namiesto vTaskSuspend(NULL))
    uint32_t tStart = millis();

    // Uložíme pôvodný stav – pri prerušení sa k nemu vrátime (relé ostanú v známom stave)
    int prevL, prevC, prevSw;
    xSemaphoreTake(hwMutex, portMAX_DELAY);
    prevL = bestL; prevC = bestC; prevSw = bestSwitch;
    xSemaphoreGive(hwMutex);

    candSWR = 999.0f;  // Reset minimálneho SWR na vysokú hodnotu
    candL = prevL; candC = prevC; candSw = prevSw;
    tuneSteps = 0;
    tuneReached = false;
    bool aborted = false;

    // FÁZA 0 – ZRÝCHLENIE: priama cesta (L = 0, C = 0). Prispôsobená anténa skončí po 1 kroku.
    if (probe(0, 0, 0) < 0) aborted = true;

    // FÁZA 1 – logaritmická hrubá mriežka: 2 topológie × 10 L × 10 C = max. 200 krokov.
    // C sa prechádza "hadíkom" (striedavo hore a dole), aby sa pri zmene L prepínalo čo najmenej relé.
    for (int sw = 0; sw < 2 && !aborted && !tuneReached; sw++) {  // Cyklus cez obe topológie (0 a 1)
      for (int li = 0; li < 10 && !aborted && !tuneReached; li++) {  // Cyklus cez indukčnosť
        for (int k = 0; k < 10; k++) {  // Cyklus cez kapacitu
          int ci = (li % 2 == 0) ? k : (9 - k);
          if (probe(sw, COARSE_GRID[li], COARSE_GRID[ci]) < 0) { aborted = true; break; }
          if (tuneReached) break;
        }
      }
    }

    // FÁZA 2 – viacúrovňový zostup po súradniciach (64 → 32 → … → 1) okolo najlepšieho bodu.
    // Topológia ostáva zamknutá na najlepšej z fázy 1 (obe už boli vyskúšané).
    // OPRAVA č. 4 je tu splnená automaticky: každý pohyb vychádza z aktuálneho najlepšieho bodu
    // a krok sa zmenšuje, takže nehrozí posúvanie pevného okna ani preskakovanie hodnôt.
    for (int s = 0; s < 7 && !aborted && !tuneReached; s++) {
      if (!descendAxis(0, FINE_STEPS[s])) { aborted = true; break; }  // Os L
      if (tuneReached) break;
      if (!descendAxis(1, FINE_STEPS[s])) { aborted = true; break; }  // Os C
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
      // preladenie, kým RF nezmizne alebo sa SWR výrazne nezmení.
      if (minSWR > swrThreshold) {
        tuneLockout = true;
        lockoutSwr = minSWR;
        lockoutSince = millis();
      }
    }
    xSemaphoreGive(hwMutex);

    // ZRÝCHLENIE: telemetria na Serial – počet krokov, čas a výsledok
    uint32_t elapsed = millis() - tStart;
    Serial.print(aborted ? "Ladenie prerusene" : "Ladenie hotove");
    Serial.print(" | kroky: ");   Serial.print((float)tuneSteps, 0);
    Serial.print(" | cas ms: ");  Serial.print((float)elapsed, 0);
    Serial.print(" | SWR: ");     Serial.print(candSWR, 2);
    Serial.print(" | L uH: ");    Serial.print(getRealInductance(candL), 2);
    Serial.print(" | C pF: ");    Serial.print(getRealCapacitance(candC), 0);
    Serial.println(candSw ? " | C out" : " | C in");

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

  // ZRÝCHLENIE: explicitné nastavenie ADC – 12 bitov (0–4095) a útlm 11 dB (rozsah ~0–3,3 V),
  // aby prevod raw / 4095 * 3,3 a kalibrácia powerCalibration sedeli nezávisle od verzie jadra.
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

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
    Wire.setClock(400000);   // ZRÝCHLENIE: I2C Fast Mode 400 kHz → obnova OLED ~7 ms namiesto ~28 ms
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
