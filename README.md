// ======================================================================
// ======================================================================
// ATU ESP32-C3 – VERZIA 4 (atu_c3_v4.ino)
// Zoznam zmien (každá zmena v kóde je označená // OPRAVA:):
//  1) Ladenie je ohraničené: preruší sa pri strate výkonu (FWD < MIN_PWR_ADC),
//     po uplynutí TUNE_TIMEOUT_MS alebo stlačením tlačidla. Po prerušení sa
//     nastaví najlepší doteraz nájdený stav (alebo pôvodný) a OLED zobrazí dôvod.
//  2) Žiadne nekonečné preladzovanie: stav ladenia (NALADENÉ / NEÚSPECH).
//     Automatické ladenie sa znova spustí až po novom vysielaní (výkon klesne
//     pod prah a vráti sa) alebo pri výraznej zmene ČSV po úspešnom ladení.
//     Dlhé stlačenie stále vynúti ladenie.
//  3) Chýbajúci OLED nezastaví program – príznak oledOK, displej sa preskočí.
//  4) fineSearch nemeria dvakrát tie isté body na okrajoch rozsahu.
//  5) ZMENA: displej ukazuje skutočnú indukčnosť (nH/uH) a kapacitu (pF/nF)
//     podľa tabuliek L_NH[] a C_PF[].
//  6) ZMENA: hlavná obrazovka – L a C dvojnásobným písmom v poradí podľa
//     zapojenia (CL: najprv C, LC: najprv L); zrušené riadky "bity",
//     "L:.. C:.. CL/LC" a nápoveda tlačidla (Short=BYP Long=TUNE).
//  7) ZMENA: počas ladenia displej priebežne ukazuje stranu a fázu, čas,
//     ČSV v aktuálnom bode, aktuálne C a L a najlepšie ČSV; prekreslenie
//     najviac raz za TUNE_DISP_MS; I2C zrýchlené na 400 kHz.
//  8) ZMENA: FWD a REV sa na displeji ukazujú ako napätie na pinoch ADC v mV
//     (kalibrované analogReadMilliVolts); výpočet ČSV a prahy ostávajú na surovom ADC.
//  9) ZMENA: malý riadok (FWD/REV, pri ladení najlepšie ČSV) presunutý pod ČSV
//     na y=24, hodnoty C a L posunuté nižšie na y=32 a y=48.
//  POZNÁMKA: relé sa prepínajú pod výkonom – laď pri NÍZKOM výkone (napr. 5–10 W).
// 10) ZMENA: hľadá sa NAJLEPŠÍ bod, nie prvý dobrý. Hrubé aj jemné hľadanie sa
//     už nekončia pri prvom bode s ČSV < SWR_GOOD (1,2) a hrubé hľadanie nemá
//     predčasné ukončenie „pri zhoršení“. Predčasné ukončenie je povolené len
//     pri výbornom ČSV <= SWR_EXCELLENT (1,05). Ak strana CL skončí s ČSV
//     <= SWR_EXCELLENT, strana LC sa už neskúša (úspora času).
// 11) ZMENA: celé hrubé hľadanie s krokom 8 by malo 128×128 = 16384 bodov, čo je
//     pri ~20 ms na bod asi 5–6 minút na jednu stranu – oveľa viac ako
//     TUNE_TIMEOUT_MS (60 s). Preto je hrubé hľadanie viacúrovňové:
//       a) celý rozsah L×C s krokom COARSE_WIDE_STEP (64)  → 16×16 = 256 bodov
//       b) okolie ±64 okolo najlepšieho bodu s krokom 16   → najviac 9×9 bodov
//       c) okolie ±16 okolo najlepšieho bodu s krokom COARSE_STEP (8) → najviac 5×5
//     potom jemné hľadanie ±16 s krokom 1 ako doteraz (najviac 33×33 bodov).
//     Každá úroveň si pamätá najlepší bod a na konci nastaví relé naň.
// 12) ZMENA: testovací režim relé – ak je tlačidlo (GPIO10) držané pri zapnutí,
//     postupne sa zapína vždy len jedno relé: L1..L10, C1..C10, SW=CL, SW=LC.
//     Krátke stlačenie = ďalšie relé, dlhé stlačenie = koniec testu a normálna
//     prevádzka. OLED ukazuje názov a hodnotu relé, bity L a C (10 znakov)
//     a zapojenie CL/LC.
// 13) OPRAVA: v testovacom režime riadok C ukazoval kapacitu namiesto bitov –
//     teraz ukazuje 10 bitov C (opravené už vo verzii 2).
// 14) ZMENA: pamäť poslednej naladenej kombinácie v NVS (knižnica Preferences,
//     vnútorná flash ESP32). Po skončení ladenia sa kombinácia, na ktorej ostali
//     relé, uloží, ak sa 5 s (NVS_SAVE_DELAY_MS) nezmenila a líši sa od uloženej
//     (ochrana flash pred opotrebovaním). Ukladá sa len po dokončenom ladení,
//     nie počas ladenia, nie v BYPASS a nie v testovacom režime.
//     Po zapnutí sa uložená kombinácia načíta (kontrola rozsahu a kontrolného
//     kľúča) a nastaví do relé; ak nič uložené nie je, ostáva 0/0/0.
// 15) ZMENA: rýchle doladenie – ak je pri spustení ladenia nastavená nenulová
//     kombinácia (posledná naladená alebo načítaná z NVS), najprv sa na tej istej
//     strane prehľadá okolie ±QUICK_RANGE1 (8) s krokom 1, a ak ČSV nie je
//     <= SWR_GOOD (1,2), ešte zvyšok okolia ±QUICK_RANGE2 (16 = COARSE_STEP×2).
//     Ak je výsledok <= SWR_GOOD, ladenie skončí (OK) bez úplného hľadania.
//     Inak pokračuje úplné hľadanie z verzie 2 (obe strany, 3 úrovne + jemné).
//     Body rýchleho doladenia sa tiež započítavajú do najlepšieho bodu (tBest).
//     Platí aj pre vynútené ladenie dlhým stlačením.
//     Prečo najprv ±8: okolie ±8 má najviac 17×17 = 289 bodov (~6 s), kým celé
//     ±16 má 33×33 = 1089 bodov (~22 s). Pri malej zmene (rovnaké pásmo) stačí
//     ±8; väčšie okolie sa prehľadá len ak treba.
// 16) KOMENTÁRE: doplnené rozsiahle vysvetľujúce komentáre pre začiatočníkov.
// 17) ZMENA: pamäť 8 posledných naladených kombinácií v NVS (banka slotov, LRU).
//     Namiesto jednej kombinácie sa ukladá až MEM_SLOTS (8) kombinácií L/C/SW,
//     zoradených od naposledy použitej (slot 0) po najstaršiu (slot 7).
//     Po zapnutí sa nastaví slot 0 (rovnako ako predtým posledná kombinácia).
//     Ukladá sa len po ÚSPEŠNOM ladení (stav NALADENÉ, ČSV <= SWR_TUNE_THRESH),
//     stále až po 5 s bez zmeny. Pri ukladaní sa hľadá podobný slot (rovnaké SW
//     a L aj C sa líšia najviac o MEM_DEDUP_DELTA = 16 krokov) – ten sa prepíše
//     novou kombináciou a presunie na začiatok. Inak sa nová kombinácia vloží
//     na začiatok a najstaršia (slot 7) vypadne. Ak je slot 0 už rovnaký,
//     do NVS sa nezapisuje (ochrana flash).
//     Pri ladení: najprv rýchle doladenie okolo aktuálnej kombinácie (malý posun
//     ČSV). Ak nedá ČSV <= SWR_GOOD (1,2), alebo ak rýchle doladenie nebolo
//     (kombinácia 0/0), najprv sa vyskúša až 8 uložených slotov (tuneFromMemory,
//     asi 0,16 s). Ak niektorý dá ČSV <= 1,2, ladenie hneď skončí. Ak najlepší
//     slot dá ČSV <= MEM_WARM_SWR (2,5), použije sa ako východisko pre rýchle
//     doladenie okolo neho. Až keď ani to nepomôže, spustí sa úplné hľadanie.
//     Staré údaje (jedna kombinácia, kľúč NVS_MAGIC) sa pri prvom štarte
//     prenesú do slotu 0. Nový formát má vlastný kľúč NVS_MAGIC_V2 a vlastné
//     mená "slots"/"cnt", takže sa staré a nové údaje nepomiešajú.
//     Logika, hodnoty, názvy a texty na displeji sú NEZMENENÉ.
//     SWR_CHANGE_FACTOR = 1.25 – zmena od Luba (predtým 1.5).
// ======================================================================
