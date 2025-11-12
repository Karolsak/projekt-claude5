# 🚗⚡ Zaawansowany Symulator Pojazdu Elektrycznego

Szczegółowy i mocno zaawansowany model sterowania samochodem elektrycznym w Pythonie z uwzględnieniem zużycia energii, zarządzania baterią, sterowaniem PID i Fuzzy Logic.

## 📋 Spis treści

- [Funkcje](#-funkcje)
- [Instalacja](#-instalacja)
- [Uruchomienie](#-uruchomienie)
- [Architektura systemu](#-architektura-systemu)
- [Dokumentacja modułów](#-dokumentacja-modułów)
- [Tryby sterowania](#-tryby-sterowania)
- [Profile jazdy](#-profile-jazdy)
- [Analiza ekonomiczna](#-analiza-ekonomiczna)
- [Parametry do dostrajania](#-parametry-do-dostrajania)

## ✨ Funkcje

### 🎛️ Sterowanie
- **Tryb manualny**: Bezpośrednie sterowanie gazem i hamulcem za pomocą suwaków
- **Regulator PID**: Automatyczne utrzymywanie zadanej prędkości
- **Logika rozmyta (Fuzzy Logic)**: Inteligentne zarządzanie energią

### 🔋 System zarządzania baterią (BMS)
- Realistyczna symulacja baterii litowo-jonowej (75 kWh)
- Obliczanie SOC (State of Charge)
- Model termiczny z chłodzeniem
- Degradacja baterii w czasie
- Obliczanie strat rezystancyjnych (I²R)
- Efektywność zależna od temperatury

### 🚙 Dynamika pojazdu
- Kompletny model fizyczny:
  - Siła napędowa silnika
  - Opór toczenia
  - Opór powietrza (aerodynamiczny)
  - Hamowanie mechaniczne
  - Regeneracja energii
- Realistyczne parametry (masa, Cd, powierzchnia czołowa)
- Symulacja silnika elektrycznego (150 kW, 310 Nm)

### 📊 Wizualizacja (Tkinter)
- 4 wykresy w czasie rzeczywistym:
  1. **Prędkość pojazdu** (z wartością zadaną dla PID)
  2. **Moc i SOC baterii** (podwójna oś Y)
  3. **Temperatura baterii** (z progami ostrzegawczymi)
  4. **Bilans energii** (zużycie, regeneracja, bilans)
- Wskaźniki cyfrowe:
  - Prędkość [km/h]
  - Moc [kW]
  - SOC [%]
  - Temperatura baterii [°C]

### 💰 Moduł ekonomiczny
- Koszty podróży (energia + utrzymanie)
- Porównanie z pojazdem spalinowym
- Roczne koszty eksploatacji
- Oszczędności CO₂
- Statystyki zużycia energii
- Efektywność regeneracji

### 🎮 Profile jazdy
- **🏙 Miasto**: Częste zatrzymania, prędkość 30-50 km/h
- **🛣 Autostrada**: Stała prędkość ~120 km/h
- **🏎 Sport**: Agresywna jazda, wysokie przyspieszenia
- **🌱 Eco**: Ekonomiczna jazda, niskie zużycie

## 🔧 Instalacja

### Wymagania
- Python 3.8 lub nowszy
- pip (menedżer pakietów)

### Instalacja zależności

```bash
pip install -r requirements.txt
```

Zainstalowane zostaną:
- `numpy` - obliczenia numeryczne
- `matplotlib` - wizualizacja danych
- `scikit-fuzzy` - logika rozmyta
- `tkinter` - interfejs graficzny (zazwyczaj wbudowany w Python)

## 🚀 Uruchomienie

```bash
python ev_simulation.py
```

Po uruchomieniu otworzy się okno GUI z pełną symulacją.

## 🏗️ Architektura systemu

### Diagram klas

```
EVSimulationGUI (główna aplikacja)
├── ElectricVehicle (model pojazdu)
│   ├── BatteryManagementSystem (zarządzanie baterią)
│   └── calculate_forces() (fizyka pojazdu)
├── PIDController (regulator PID)
├── FuzzyLogicController (logika rozmyta)
└── EconomicCalculator (analizy ekonomiczne)
```

## 📚 Dokumentacja modułów

### 1. PIDController

Klasyczny regulator PID z anti-windup.

```python
class PIDController:
    def __init__(self, kp, ki, kd, setpoint=0)
    def compute(self, measurement, dt) -> float
    def set_setpoint(self, setpoint)
    def reset()
```

**Parametry:**
- `kp`: Wzmocnienie proporcjonalne (0-2)
- `ki`: Wzmocnienie całkujące (0-1)
- `kd`: Wzmocnienie różniczkujące (0-0.5)

**Zastosowanie:**
- Utrzymywanie zadanej prędkości
- Kompensacja zakłóceń (wzniesienia, wiatr)

### 2. FuzzyLogicController

Sterownik oparty na logice rozmytej.

**Zmienne wejściowe:**
- `battery_soc`: Stan naładowania [0-100%]
- `power_demand`: Zapotrzebowanie na moc [0-100%]
- `speed`: Prędkość pojazdu [0-200 km/h]

**Zmienna wyjściowa:**
- `power_output`: Optymalna moc wyjściowa [0-100%]

**Funkcje przynależności:**
- SOC: {low, medium, high}
- Power Demand: {low, medium, high}
- Speed: {slow, medium, fast}
- Power Output: {very_low, low, medium, high, very_high}

**Reguły rozmyte (przykłady):**
```
IF battery_soc is low AND power_demand is high THEN power_output is medium
IF battery_soc is high AND power_demand is high THEN power_output is very_high
IF speed is fast AND battery_soc is low THEN power_output is low
```

### 3. BatteryManagementSystem

Zaawansowany model baterii litowo-jonowej.

**Parametry:**
- Pojemność: 75 kWh
- Napięcie nominalne: 400 V
- Opór wewnętrzny: 0.05 Ω
- Pojemność termiczna: 15000 J/K

**Modelowane zjawiska:**
- Rozładowanie/ładowanie
- Straty I²R (ciepło)
- Model termiczny z chłodzeniem
- Degradacja (cykle, temperatura)
- Efektywność zależna od temperatury:
  - < 0°C: 85%
  - 0-15°C: 90%
  - 15-35°C: 98% (optymalna)
  - 35-45°C: 95%
  - \> 45°C: 90%

### 4. ElectricVehicle

Kompletny model dynamiki pojazdu.

**Parametry fizyczne:**
```python
masa = 1800 kg
powierzchnia_czolowa = 2.3 m²
wspolczynnik_oporu = 0.28
opor_toczenia = 0.012
promien_kola = 0.35 m
```

**Model silnika:**
```python
moc_max = 150 kW
moment_max = 310 Nm
efektywnosc = 92%
przekladnia = 9.73
```

**Obliczane siły:**
1. **Siła napędowa**: F = (P × η_motor × η_trans) / v
2. **Opór toczenia**: F_roll = C_rr × m × g
3. **Opór powietrza**: F_drag = 0.5 × ρ × C_d × A × v²
4. **Siła hamowania**: F_brake = brake × m × g × 0.8
5. **Regeneracja**: P_regen = F_regen × v × η_regen

**Równanie ruchu:**
```
F_net = F_drive - F_brake - F_roll - F_drag
a = F_net / m
v = v + a × dt
s = s + v × dt
```

### 5. EconomicCalculator

Moduł analiz ekonomicznych.

**Parametry (PLN):**
```python
cena_energii = 0.80 PLN/kWh (dzienna)
cena_energii_nocna = 0.45 PLN/kWh
utrzymanie = 0.15 PLN/km
ubezpieczenie = 2400 PLN/rok
rejestracja = 180 PLN/rok
```

**Porównanie z pojazdem spalinowym:**
```python
cena_paliwa = 6.50 PLN/L
zuzycie = 7.5 L/100km
utrzymanie_spalinowe = 0.45 PLN/km
```

**Kalkulacje:**
- Koszt podróży
- Koszty roczne (15000 km/rok)
- Oszczędności vs. ICE
- Emisja CO₂ (2.31 kg CO₂/L paliwa)

## 🎮 Tryby sterowania

### 1. Tryb manualny
- Bezpośrednie sterowanie suwakami
- **Gaz (Throttle)**: 0-100%
- **Hamulec (Brake)**: 0-100%
- Regeneracja aktywna przy hamowaniu > 1 km/h

### 2. Tryb PID
- Automatyczne utrzymywanie zadanej prędkości
- Ustawienia:
  - **Prędkość zadana**: 0-120 km/h
  - **Kp**: Wzmocnienie proporcjonalne
  - **Ki**: Wzmocnienie całkujące (z anti-windup)
  - **Kd**: Wzmocnienie różniczkujące

**Dostrajanie PID:**
- Zwiększ **Kp** dla szybszej reakcji
- Zwiększ **Ki** dla eliminacji uchybu ustalonego
- Zwiększ **Kd** dla tłumienia oscylacji
- Start: Kp=0.5, Ki=0.1, Kd=0.05

### 3. Tryb Fuzzy Logic
- Inteligentne zarządzanie energią
- Optymalizacja na podstawie:
  - Stanu baterii (SOC)
  - Zapotrzebowania na moc
  - Prędkości pojazdu
- Automatyczna adaptacja do profilu jazdy
- Oszczędzanie energii przy niskim SOC

## 🛣️ Profile jazdy

### 🏙 Miasto (City)
- Cykl 60s z zatrzymaniami
- Prędkość: 30-50 km/h
- Częste hamowania
- Wysoka regeneracja

### 🛣 Autostrada (Highway)
- Stała prędkość ~120 km/h
- Niskie zużycie na km
- Optymalna efektywność przy 100-120 km/h

### 🏎 Sport
- Agresywne przyspieszenia
- Prędkości > 150 km/h
- Wysokie zużycie energii
- Test maksymalnej mocy

### 🌱 Eco
- Łagodne przyspieszenia
- Umiarkowane prędkości
- Minimalne zużycie energii
- Maksymalizacja zasięgu

## 💰 Analiza ekonomiczna

### Wyświetlane dane

**Statystyki jazdy:**
- Dystans [km]
- Zużycie energii [kWh]
- Energia odzyskana [kWh]
- Średnie zużycie [kWh/100km]
- Procent regeneracji

**Koszty podróży:**
- Koszt energii [PLN]
- Koszt utrzymania [PLN]
- Koszt całkowity [PLN]
- Koszt na km [PLN/km]

**Porównanie ICE vs EV:**
- Oszczędności [PLN]
- Oszczędności [%]
- Uniknięta emisja CO₂ [kg]

**Roczne koszty (15000 km):**
- Energia
- Utrzymanie
- Koszty stałe
- Suma

### Przykładowe wyniki

**Profil miejski (100 km):**
```
Zużycie: 18 kWh/100km
Koszt energii: ~14 PLN
Oszczędności vs. ICE: ~35 PLN (70%)
CO₂ saved: ~13 kg
```

**Autostrada (100 km):**
```
Zużycie: 22 kWh/100km
Koszt energii: ~18 PLN
Oszczędności vs. ICE: ~31 PLN (65%)
CO₂ saved: ~13 kg
```

## ⚙️ Parametry do dostrajania

### Parametry pojazdu

**Masa [1200-2500 kg]**
- Niższa masa → lepsze przyspieszenie, mniejsze zużycie
- Wyższa masa → większe zużycie, lepsza stabilność

**Współczynnik oporu Cd [0.20-0.40]**
- Niższy Cd → mniejszy opór powietrza → większy zasięg
- Tesla Model 3: Cd = 0.23
- SUV: Cd = 0.35-0.40

### Parametry PID prędkości

**Kp [0-2]** - Proporcjonalny
- Domyślnie: 0.5
- Wyższy → szybsza reakcja, ale oscylacje
- Niższy → wolniejsza reakcja, stabilny

**Ki [0-1]** - Całkujący
- Domyślnie: 0.1
- Eliminuje uchyb ustalony
- Zbyt wysoki → niestabilność

**Kd [0-0.5]** - Różniczkujący
- Domyślnie: 0.05
- Tłumi oscylacje
- Poprawia stabilność

### Zaawansowane dostrajanie

**Metoda Zieglera-Nicholsa:**
1. Ustaw Ki=0, Kd=0
2. Zwiększaj Kp aż do oscylacji
3. Zanotuj Kp_kryt i okres T_osc
4. Oblicz:
   - Kp = 0.6 × Kp_kryt
   - Ki = 1.2 × Kp_kryt / T_osc
   - Kd = 0.075 × Kp_kryt × T_osc

## 🔬 Szczegóły techniczne

### Integracja numeryczna
- Metoda: Euler explicit
- Krok czasowy: dt = 0.05s (50ms)
- Częstotliwość odświeżania: 20 Hz

### Ograniczenia fizyczne
- Prędkość max: 200 km/h
- Przyspieszenie max: ~2.5 m/s²
- Hamowanie max: ~8 m/s² (0.8g)
- Prąd max: 300 A
- Moc regeneracji max: 50 kW

### Warunki graniczne
- SOC: 0-100%
- Temperatura baterii: -20 do 60°C
- Napięcie: 85-100% nominału

## 📈 Przykłady użycia

### Test 1: Porównanie trybów sterowania

```
1. Uruchom symulację w trybie MANUAL
2. Ustaw profil MIASTO
3. Obserwuj zużycie przez 2 minuty
4. Zmień na tryb PID (prędkość 50 km/h)
5. Porównaj efektywność
6. Przełącz na FUZZY LOGIC
7. Zaobserwuj optymalizację energii
```

### Test 2: Wpływ parametrów pojazdu

```
1. Ustaw masę 1200 kg, Cd = 0.23
2. Profil AUTOSTRADA, 2 minuty
3. Zanotuj zużycie [kWh/100km]
4. Zmień masę na 2500 kg
5. Powtórz test
6. Porównaj różnicę w zużyciu
```

### Test 3: Dostrajanie PID

```
1. Tryb PID, prędkość zadana 80 km/h
2. Start z Kp=0.2, Ki=0, Kd=0
3. Obserwuj reakcję (zbyt wolna)
4. Zwiększ Kp do 1.0 (oscylacje)
5. Dodaj Kd=0.1 (stabilizacja)
6. Dodaj Ki=0.05 (eliminacja uchybu)
7. Fine-tune dla optymalnej odpowiedzi
```

## 🐛 Rozwiązywanie problemów

### Symulacja działa wolno
- Zmniejsz history_length (linia 441)
- Ogranicz liczbę wykresów
- Zwiększ dt (mniej dokładne)

### Oscylacje w trybie PID
- Zmniejsz Kp
- Zwiększ Kd
- Zmniejsz Ki

### Błędy Fuzzy Logic
- Sprawdź zakresy wejściowe (0-100)
- Zainstaluj ponownie scikit-fuzzy
- Restart symulacji

### Bateria się nie ładuje (regeneracja)
- Sprawdź prędkość (> 1 km/h)
- Naciśnij hamulec (> 0%)
- SOC < 100%
- Temperatura baterii OK

## 📊 Wyjście i eksport danych

Historia danych jest przechowywana w:
```python
self.time_history
self.speed_history
self.power_history
self.soc_history
self.temp_history
self.efficiency_history
```

Można je wyeksportować modyfikując metodę `update_simulation()`.

## 🤝 Wkład i rozwój

### Możliwe rozszerzenia

1. **Topografia terenu**
   - Wzniesienia/zjazdy
   - Wpływ grawitacji

2. **Warunki pogodowe**
   - Temperatura otoczenia
   - Wiatr (opór)
   - Deszcz (opór toczenia)

3. **Różne chemia baterii**
   - LiFePO4
   - NMC
   - Solid-state

4. **Planowanie trasy**
   - Optymalizacja zasięgu
   - Lokalizacja ładowarek
   - Predykcja zużycia

5. **Eksport danych**
   - CSV, JSON
   - Raporty PDF
   - Wykresy do publikacji

## 📄 Licencja

Ten projekt jest dostępny na licencji MIT.

## 👨‍💻 Autor

Stworzony z wykorzystaniem Python, NumPy, Matplotlib i scikit-fuzzy.

## 📞 Kontakt

W razie pytań lub problemów, otwórz Issue w repozytorium.

---

**Enjoy simulating! 🚗⚡**
