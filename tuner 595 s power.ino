// Zahŕňanie potrebných knižníc pre komunikáciu I2C a OLED displej
#include <Wire.h>  // Knižnica pre protokol I2C, používaná pre komunikáciu s OLED
#include <Adafruit_GFX.h>  // Grafická knižnica pre kreslenie na displejoch
#include <Adafruit_SSD1306.h>  // Špecifická knižnica pre OLED displeje SSD1306

// Definícia konštánt pre počet kondenzátorov a cievok
#define NUM_C 10  // Počet kondenzátorov v binárnom poli (10 bitov, až 1023 kombinácií)
#define NUM_L 10  // Počet cievok v binárnom poli (10 bitov, až 1023 kombinácií)

// Definícia pinov pre shift registre (74HC595)
const int dataPin = 2;   // GPIO pin pre dátový vstup (SER)
const int clockPin = 4;  // GPIO pin pre hodinový signál (SRCLK)
const int latchPin = 5;  // GPIO pin pre latch (RCLK)

#define NUM_REGISTERS 3  // Počet shift registrov (3 pre 24 bitov, dostatočné pre 21 bitov)

// Globálny stav výstupov (bitové pole: bity 0-9: C, 10-19: L, 20: switch)
uint32_t outputState = 0;

// Definícia pinov pre ďalšie hardvérové komponenty
#define FWD_ADC 36     // ADC pin pre forward voltage z SWR mostíka (tandem match)
#define REV_ADC 39     // ADC pin pre reflected voltage z SWR mostíka
#define BYPASS_BTN 0   // GPIO pin pre tlačidlo bypass (aktívne low, použite interný pull-up)
#define OLED_RESET -1  // Reset pin OLED (nepoužívaný, nastavený na -1 pre softvérový reset)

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

// Globálne premenné pre handly úloh (multitasking FreeRTOS)
TaskHandle_t TaskMeasure, TaskTune;  // Handly pre úlohy merania a ladenia

// Globálne príznaky a prahy
bool autoMode = true;  // Príznak pre automatický režim ladenia (predvolene true)
bool bypass = false;   // Príznak pre režim bypass (všetky relé vypnuté)
float swrThreshold = 1.5;  // Prah SWR, nad ktorým sa spustí ladenie v automatickom režime
int bestL = 0, bestC = 0, bestSwitch = 0;  // Najlepšie hodnoty nájdené počas ladenia (indukčnosť, kapacita, stav prepínača)
float minSWR = 999.0;  // Počiatočná vysoká hodnota pre minimálne SWR na sledovanie najlepšieho počas hľadania

// Funkcia na aktualizáciu výstupov cez shift registre
void updateOutputs() {
  digitalWrite(latchPin, LOW);
  for (int i = 0; i < NUM_REGISTERS; i++) {
    byte b = (outputState >> (i * 8)) & 0xFF;
    shiftOut(dataPin, clockPin, MSBFIRST, b);
  }
  digitalWrite(latchPin, HIGH);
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
void setSwitch(bool state) {
  if (state) {
    outputState |= (1UL << 20);
  } else {
    outputState &= ~(1UL << 20);
  }
}

// Funkcia na meranie SWR (Standing Wave Ratio) a výkonu
// Používa priemerovanie na redukciu šumu ADC na ESP32
// Vráti SWR a výkon cez referencie (out parametre)
void getMeasurements(float &swr, float &power) {
  int fwdSum = 0, revSum = 0;  // Súčty pre priemerovanie
  for (int i = 0; i < 10; i++) {  // Vzatie 10 vzoriek pre priemerovanie
    fwdSum += analogRead(FWD_ADC);  // Čítanie forward voltage ADC
    revSum += analogRead(REV_ADC);  // Čítanie reflected voltage ADC
    delay(1);  // Krátke oneskorenie medzi vzorkami pre stabilitu
  }
  // Priemer a prevod na napätie (ESP32 ADC: 12-bit, 0-4095, referenčné 3.3V)
  // Upravte škálovanie napätia, ak váš mostík má iné výstupné úrovne
  float fwd = fwdSum / 10.0 / 4095.0 * 3.3;  // Priemerné forward napätie
  float rev = revSum / 10.0 / 4095.0 * 3.3;  // Priemerné reflected napätie
  
  // Výpočet výkonu z forward napätia (Power ≈ k * fwd^2)
  power = powerCalibration * fwd * fwd;
  
  if (fwd < 0.1) {  // Ak žiadny signál (nízke forward)
    swr = 999.0;    // Vysoké SWR na indikáciu žiadneho výkonu
    power = 0.0;    // Nulový výkon
    return;
  }
  float rho = rev / fwd;  // Koeficient odrazu
  swr = (1 + rho) / (1 - rho + 0.0001);  // Vzorec SWR, pridajte malé epsilon na zabránenie delenia nulou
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
void updateDisplay(float swr, float power, int L_idx, int C_idx, bool sw) {
  float realL = getRealInductance(L_idx);  // Vypočítaj reálnu indukčnosť
  float realC = getRealCapacitance(C_idx); // Vypočítaj reálnu kapacitu

  display.clearDisplay();  // Vyčistenie bufferu displeja
  display.setTextSize(1);  // Menšia veľkosť textu, aby sa vošlo viac (upravte podľa potreby)
  display.setTextColor(SSD1306_WHITE);  // Biely text na čiernom pozadí
  display.setCursor(0, 0);  // Začiatok vľavo hore
  display.print("SWR: ");  // Štítok pre SWR
  display.print(swr, 1);   // Vypíš SWR s 1 desatinným miestom
  display.print("  Pwr: "); // Štítok pre výkon
  display.print(power, 1); // Vypíš výkon s 1 desatinným miestom
  display.println(" W");   // Jednotka W
  display.print("L: ");    // Štítok pre indukčnosť
  display.print(realL, 1); // Vypíš reálnu hodnotu s 1 desatinným miestom
  display.print(" uH  ");  // Jednotka µH (použi 'u' pre µ ak font podporuje)
  display.print("C: ");    // Štítok pre kapacitu
  display.print(realC, 0); // Vypíš reálnu hodnotu ako celé číslo (pF)
  display.println(" pF");  // Jednotka pF
  display.print("Topo: "); // Štítok pre topológiu
  display.print(sw ? "C out" : "C in");  // "C out" ak kondenzátory po, "C in" ak pred
  display.print("  ");     // Medzera
  display.print(autoMode ? "Auto" : "Man");  // Zobraziť auto alebo manuálny režim
  display.print(bypass ? " Bypass" : "");    // Indikovať, ak je bypass aktívny
  display.display();  // Odoslať buffer na hardvér displeja
}

// Úloha pre kontinuálne meranie SWR a monitorovanie (beží na jadre 0)
// Táto úloha periodicky kontroluje SWR, aktualizuje displej, spracováva tlačidlo bypass a spúšťa ladenie ak je potrebné
void measureTask(void *pvParameters) {
  for (;;) {  // Nekonečný cyklus pre úlohu
    if (bypass) {  // Ak je aktívny režim bypass
      setInductance(0);   // Vypnúť všetky cievky
      setCapacitance(0);  // Vypnúť všetky kondenzátory
      setSwitch(0);       // Reset prepínača na predvolený
      updateOutputs();    // Aktualizuj výstupy
    }
    float swr, power;
    getMeasurements(swr, power);  // Zmeraj SWR a výkon
    updateDisplay(swr, power, bestL, bestC, bestSwitch);  // Aktualizuj OLED s aktuálnymi hodnotami
    if (autoMode && swr > swrThreshold && !bypass) {  // Ak auto režim, vysoké SWR a nie bypass
      // Obnov úlohu ladenia na spustenie hľadania lepšieho zladenia
      vTaskResume(TaskTune);
    }
    // Kontrola tlačidla bypass (s debounce)
    if (digitalRead(BYPASS_BTN) == LOW) {  // Tlačidlo stlačené (aktívne low)
      bypass = !bypass;  // Prepni príznak bypass
      delay(200);        // Oneskorenie debounce na zabránenie viacerých spustení
    }
    // Oneskorenie úlohy: počkaj 500ms bez blokovania jadra (kompatibilné s FreeRTOS)
    vTaskDelay(500 / portTICK_PERIOD_MS);
  }
}

// Úloha pre ladenie (beží na jadre 1, pozastavená kým nie je potrebná)
void tuneTask(void *pvParameters) {
  for (;;) {  // Nekonečný cyklus pre úlohu
    vTaskSuspend(NULL);  // Čakaj na obnovenie (resume)
    minSWR = 999.0;  // Reset minimálneho SWR na vysokú hodnotu
    // Hrubé hľadanie: kroky po 16 (4 bity) pre rýchlosť
    for (int sw = 0; sw < 2; sw++) {  // Cyklus cez obe topológie (0 a 1)
      setSwitch(sw);  // Nastav topológiu
      updateOutputs();  // Aktualizuj výstupy
      for (int l = 0; l < 1024; l += 16) {  // Cyklus cez indukčnosť v krokoch 16
        setInductance(l);  // Nastav indukčnosť
        updateOutputs();  // Aktualizuj výstupy
        for (int c = 0; c < 1024; c += 16) {  // Cyklus cez kapacitu v krokoch 16
          setCapacitance(c);  // Nastav kapacitu
          updateOutputs();  // Aktualizuj výstupy
          delay(10);  // Čas na stabilizáciu relé a merania
          float swr, power;  // Nepoužívame power v ladení, ale voláme pre konzistenciu
          getMeasurements(swr, power);  // Zmeraj SWR
          if (swr < minSWR) {  // Ak lepšie ako doterajšie minimum
            minSWR = swr;  // Aktualizuj minimum
            bestL = l;     // Ulož najlepšiu indukčnosť
            bestC = c;     // Ulož najlepšiu kapacitu
            bestSwitch = sw;  // Ulož najlepší stav prepínača
          }
          if (swr < 1.1) goto done;  // Ak SWR dostatočne nízke, skonči predčasne
        }
      }
    }
    // Jemné hľadanie okolo najlepšieho: ±32 v krokoch 1
    setSwitch(bestSwitch);  // Nastav najlepší prepínač pre jemné hľadanie
    updateOutputs();  // Aktualizuj výstupy
    for (int dl = -32; dl <= 32; dl++) {  // Delta pre indukčnosť
      int l = bestL + dl;  // Nová hodnota L
      if (l < 0 || l > 1023) continue;  // Preskoč ak mimo rozsahu
      setInductance(l);  // Nastav
      updateOutputs();  // Aktualizuj výstupy
      for (int dc = -32; dc <= 32; dc++) {  // Delta pre kapacitu
        int c = bestC + dc;  // Nová hodnota C
        if (c < 0 || c > 1023) continue;  // Preskoč ak mimo rozsahu
        setCapacitance(c);  // Nastav
        updateOutputs();  // Aktualizuj výstupy
        delay(10);  // Stabilizácia
        float swr, power;
        getMeasurements(swr, power);  // Meraj
        if (swr < minSWR) {  // Ak lepšie
          minSWR = swr;  // Aktualizuj
          bestL = l;     // Ulož
          bestC = c;     // Ulož
        }
        if (swr < 1.1) goto done;  // Skonči ak dobré
      }
    }
  done:  // Štítok pre predčasný koniec
    setSwitch(bestSwitch);  // Nastav najlepší prepínač
    setInductance(bestL);   // Nastav najlepšiu indukčnosť
    setCapacitance(bestC);  // Nastav najlepšiu kapacitu
    updateOutputs();  // Aktualizuj výstupy
  }
}

void setup() {
  Serial.begin(115200);  // Inicializácia sériovej komunikácie pre debug
  // Inicializácia pinov pre shift registre
  pinMode(dataPin, OUTPUT);
  pinMode(clockPin, OUTPUT);
  pinMode(latchPin, OUTPUT);
  digitalWrite(latchPin, HIGH);  // Začni s high (žiadna zmena pred shift)
  
  pinMode(BYPASS_BTN, INPUT_PULLUP);  // Nastav pin tlačidla ako vstup s pull-up
  
  // Inicializácia OLED
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {  // Spustenie na adrese 0x3C
    Serial.println(F("OLED zlyhal"));  // Chyba ak zlyhá
    for (;;);  // Nekonečný cyklus (zastav program)
  }
  display.clearDisplay();  // Vyčistenie displeja
  display.display();       // Zobrazenie prázdneho
  
  // Inicializácia výstupov na 0
  setInductance(0);
  setCapacitance(0);
  setSwitch(0);
  updateOutputs();
  
  // Vytvorenie úloh
  xTaskCreatePinnedToCore(measureTask, "Measure", 10000, NULL, 1, &TaskMeasure, 0);  // Úloha merania na jadre 0
  xTaskCreatePinnedToCore(tuneTask, "Tune", 10000, NULL, 1, &TaskTune, 1);  // Úloha ladenia na jadre 1
  vTaskSuspend(TaskTune);  // Pozastav úlohu ladenia kým nie je potrebná
}

void loop() {
  // Prázdny cyklus, všetko sa deje v úlohách FreeRTOS
}