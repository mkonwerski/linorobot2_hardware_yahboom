# Checklist konfiguracji i uruchomienia robota (Yahboom ESP32-S3)

Ten fork nie używa `calibration/` (tylko Teensy) ani web-configuratora z upstreamu
(hippo5329/linorobot2_hardware) — konfiguracja to wyłącznie `config/config.h`,
a proces bring-upu idzie przez `test_motors` → `test_sensors` → `firmware`.

Stan wyjściowy: piny ustawione, kierunek obrotu kół (`MOTORx_INV`) potwierdzony poprawny.

## Etap 1 — Enkodery (`test_motors`)
- [x] `cd test_motors && pio run --target upload && pio device monitor -b 921600`
- [x] Dla każdego silnika osobno: zadać PWM/RPM, sprawdzić czy licznik enkodera rośnie przy jeździe do przodu
- [x] Jeśli licznik maleje przy jeździe do przodu → przełączyć `MOTORx_ENCODER_INV`
- [x] Zweryfikować `COUNTS_PER_REV1-4` — 5x ręczny obrót każdego koła: 1461,1461,1464,1464 ticks → ~292.5 avg, było 450 (błąd >35%). Poprawiono wszystkie 4 na 293 w `config/config.h:42-45`

## Etap 2 — IMU i sensory (`test_sensors`)
- [x] `cd test_sensors && pio run --target upload && pio device monitor -b 921600`
- [x] Skan I2C — `ICM42670P` widoczny na `SDA_PIN`/`SCL_PIN`
- [x] Robot nieruchomy — żyroskop po zerowaniu małych kątów oscyluje blisko zera — pierwotnie bias ~0.22 rad/s (16x za duży), znaleziono i naprawiono brak skalowania FSR w `readGyroscope()` (`firmware/lib/imu/imu.cpp`), po fixie bias ~0
- [x] Sonar (jeśli `ECHO_PIN`/`TRIG_PIN` zdefiniowane) — odczyt dystansu zgodny z realną przeszkodą — pudełko ~20cm → `RANGE 0.20m`; sporadyczne `inf` przy niektórych odbiciach (typowe dla HC-SR04, do obserwacji)
- [x] Bateria — odczyt zgodny z multimetrem; poprawiono mnożnik w `BATTERY_ADJUST` (config.h:152) — było 12.96V vs 12.43V zmierzone, skalibrowano na 3.865

## Etap 3 — Pełne firmware + micro-ROS
- [x] `cd firmware && pio run --target upload && pio device monitor -b 921600`
- [x] Obserwować przejścia stanu: `WAITING_AGENT → AGENT_AVAILABLE → AGENT_CONNECTED` — potwierdzone przez `micro_ros_agent` (participant + 4 publishery + 4 subskrybenty utworzone)
- [x] Odpalić micro-ROS agenta na RPi (ten sam port/baudrate 921600) — `ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600`
- [x] `ros2 topic list` — sprawdzić `odom/unfiltered`, `imu/data`, `battery`, ew. `sonar`, oraz że `cmd_vel` przyjmuje komendy — wszystkie topiki obecne (`/servo1` brak, bo `SERVO_GPIO_S1` niezdefiniowany w config.h — zgodne z oczekiwaniem); `cmd_vel` 0.1m/s do przodu przez 10s → wszystkie 4 koła kręciły się do przodu, `odom/unfiltered` poprawnie śledził ruch (x≈0.93m, minimalny dryf y)

## Etap 4 — Kinematyka i teleop
- [x] `teleop_twist_keyboard` (lub inny) — "do przodu" faktycznie jedzie do przodu, "w lewo" skręca w lewo (SKID_STEER) — potwierdzone, oba kierunki poprawne

## Etap 5 — Strojenie PID
- [x] Robot jedzie po podłodze (nie na podstawce) — zabezpieczyć min. 2-3m wolnej przestrzeni bez przeszkód/schodów i uruchamiać komendy z ograniczonym czasem/dystansem, żeby nie gonić robota bez końca
- [x] Zadać stałą prędkość liniową bez kątowej, ograniczoną do np. 3-4s jazdy (przy 0.2 m/s to ~0.6-0.8m): `ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" -r 10 --times 30`
  (`--times N` = liczba wysłanych wiadomości; przy `-r 10` N=30 → 3s. Bez `--times` publikacja trwa w nieskończoność aż do Ctrl+C — robot jedzie cały czas)
- [x] Firmware ma wbudowany watchdog na `cmd_vel` (`firmware/src/firmware.cpp:181-188`) — jeśli przez ≥200ms nie przyjdzie żadna wiadomość, `twist_msg` jest zerowany automatycznie, więc robot sam zatrzyma się chwilę po zakończeniu `--times`; nie trzeba jawnie wysyłać zerowego twista — potwierdzone, robot zatrzymywał się sam po każdym teście
- [x] `ros2 topic echo /odom/unfiltered` (pole `twist.twist.linear.x`) — zmierzone: z gainami startowymi (K_P=0.6/K_I=0.8/K_D=0.5) przeregulowanie ~39% (peak 0.278 m/s przy zadanych 0.2 m/s) w <250ms, potem opadało do wartości zadanej
- [x] Powtórzyć dla samej prędkości kątowej (obrót w miejscu), np. `{angular: {z: 0.5}}` — obserwować `twist.twist.angular.z` — z finalnymi gainami: średnia 0.501 rad/s (zadane 0.5), odchylenie ~0.081 (16% CV) — szum typowy dla poślizgu kół przy skręcie w miejscu (SKID_STEER), a nie niestabilność regulatora; brak narastającej oscylacji, czyste zatrzymanie
- [xexi] Opcjonalnie: `ros2 bag record /odom/unfiltered /cmd_vel` + `rqt_plot` albo PlotJuggler zamiast czytania surowego `echo`, żeby łatwiej ocenić kształt odpowiedzi (przeregulowanie, czas ustalenia, oscylacje) — pominięte, surowy `echo` + analiza offline wystarczyły
- [x] Kryteria akceptacji: brak trwałych oscylacji wokół wartości zadanej, czas narastania rzędu <1s, brak szarpania przy starcie/zatrzymaniu (skok `cmd_vel` z 0 i do 0) — spełnione finalnymi gainami
- [x] Iteracja na `K_P`/`K_I`/`K_D` w `config/config.h:59-61` (start: K_P=0.6, K_I=0.8, K_D=0.5):
  - Oscylacje wokół zadanej prędkości → zmniejszyć `K_P`
  - Wolne dochodzenie do zadanej prędkości / stały uchyb → zwiększyć `K_I`
  - Przeregulowanie / szarpanie start-stop → dostroić `K_D`
- [x] Po każdej zmianie gainów: `pio run --target upload`, powtórzyć test na tej samej prędkości zadanej dla porównania — 4 iteracje: (0.6/0.8/0.5)→39% overshoot, (0.5/0.4/0.7)→34%, (0.4/0.3/0.9)→26%, (0.35/0.25/1.0)→22% — przeregulowanie malało, czas narastania rósł tylko nieznacznie (~250ms→~460ms), dalsze zwiększanie K_D (do 1.1) dawało już marginalną poprawę (21%) kosztem wolniejszego narastania → punkt malejących korzyści, zatrzymano na (0.35/0.25/1.0)
- [x] Zanotować finalne wartości `K_P`/`K_I`/`K_D` i krótki opis zaobserwowanego zachowania (analogicznie do wpisów w Etapach 1-4) — finalne: **K_P=0.35, K_I=0.25, K_D=1.0** (`config/config.h:59-61`). Ustalona prędkość liniowa: narastanie do zadanej ~450-500ms, przeregulowanie ~22% zanikające w <1s, brak trwałej oscylacji (resztkowy szum ±17% to kwantyzacja enkodera przy 293 ticks/obrót @ 50Hz, nie niestabilność), czysty start/stop bez szarpania. Prędkość kątowa: średnia dokładność w normie, szum wyższy (~16% CV) z powodu poślizgu kół przy skręcie w miejscu (spodziewane dla SKID_STEER)

## Etap 6 — Walidacja odometrii
- [x] Przejechać 1 m prosto i porównać z `/odom/unfiltered` → korygować `WHEEL_DIAMETER` przy rozbieżności. **2026-12-19:** trzy przejazdy 1 m wg odometrii (0.15 m/s), pomiar miarką od taśmy do osi przedniego koła: 105.4/106.2/106.5 cm przy odometrii 102.7/102.9/103.4 cm → `WHEEL_DIAMETER` 0.0657 → **0.0676** (rozrzut ±0.3%). Równolegle HC-SR04 (różnica odległości od ściany przed/po) dawał systematycznie ~2 cm mniej (103.2/104.6/104.4) — robot ściąga w lewo ok. 3.5° na metr, więc sonar mierzy tylko składową prostopadłą do ściany; do kalibracji przyjęto miarkę. Uwagi: (1) sonar wymagał podniesienia `TIMEOUT` w `range.cpp` z 5000 do 10000 µs (zasięg 0.81 → ~1.6 m); (2) HC-SR04 zwraca echo tylko w ~1/3 pomiarów, a źle ustawiony widzi podłogę na ~55–59 cm; (3) powtarzalne ściąganie w lewo ~3.5°/m do zbadania osobno. **Weryfikacja po kalibracji (2026-12-19):** przejazd 1 m (0.15 m/s) przy `WHEEL_DIAMETER` 0.0676 — odometria 102.3 cm, miarka 102.3 cm (zgodność 100%); sonar 99.6 cm (echo 4/16 i 6/16); odometria yaw +2.7° (ściąganie w lewo potwierdzone)
- [ ] Wykonać pełny obrót 360° i porównać → korygować `LR_WHEELS_DISTANCE` przy rozbieżności

## Etap 7 — Peryferia opcjonalne (testować pojedynczo)
- [x] Buzzer (`BUZZER_PIN=46`) — `ros2 topic pub /buzzer std_msgs/msg/UInt16 "{data: 200}" --once`, piknięcie 200ms słyszalne i poprawne
- [x] LED WS2812 (`LED_WS_PIN=8`, 6 diod) — sekwencja `/led_color` czerwony→zielony→niebieski→wyłączony przez `ros2 topic pub`, wszystkie 6 diod zaświeciło we właściwych kolorach (COLOR_ORDER=GRB poprawny), zgasły na końcu
- [x] Serwa (`SERVO_GPIO_S2=21`, tilt) — sekwencja `/servo2` -20°(min)→50°(max)→0°(domyślna), płynny ruch w obu kierunkach bez szarpania; SERVO_GPIO_S1 niezdefiniowany w config.h, więc nie testowane (brak topicu `/servo1`, zgodne z oczekiwaniem)
- [x] Alarm (`alarmSet` — ALARM_START/ALARM_LOW_BATTERY/ALARM_ERROR/ALARM_ROS_LOST) — brak topicu do ręcznego wywołania (wołane tylko wewnętrznie), więc zweryfikowano częściowo przez naturalne wystąpienia dziś wieczorem: `ALARM_START` (pojedyncze piknięcie 100ms przy każdym boot/flashu, wielokrotnie potwierdzone), `ALARM_ROS_LOST` (powtarzające się piknięcia przy zabijaniu `micro_ros_agent` podczas testów, potwierdzone działa). `ALARM_LOW_BATTERY` (bateria 12.33V, daleko od progu 11.76V) i `ALARM_ERROR` nie przetestowane — wymagałyby celowego wymuszenia degradacji stanu, odłożone do naturalnego wystąpienia w eksploatacji. Uwaga: zauważono błąd priorytetów w `alarm.cpp:30` — `ALARM_NONE` (priorytet 0) nigdy nie nadpisuje `ALARM_ROS_LOST` (priorytet 1), więc raz uruchomiony alarm ROS_LOST nie cichnie programowo po odzyskaniu połączenia, tylko przy resecie sprzętowym — do rozważenia jako osobna poprawka. **Naprawione (2026-12-17):** (1) dodano `alarmClear()` w `lib/alarm`, wołane po ponownym połączeniu z agentem; (2) `buzzerHandle()`/`alarmHandle()` przeniesione z `controlCallback()` do `loop()` — wcześniej timer sterowania działał tylko przy połączonym agencie, więc ROS_LOST piszczał dopiero *po* ponownym połączeniu (i już nie cichł), a przy braku agenta była cisza; (3) buzzer i alarmy liczą czas przez `millis()` zamiast ticków (wcześniej wszystkie czasy były 2x dłuższe: ticki po 10ms wołane co 20ms). Zweryfikowane na sprzęcie: cisza po połączeniu, podwójne piknięcia co ~3s po Ctrl+C na launchu, cisza po ponownym połączeniu. Uwaga: `ALARM_LOW_BATTERY`/`ALARM_ERROR` liczone z `BATTERY_MIN`/`BATTERY_MAX` (obecnie 6.0/8.4V = 2S), nie z `BATTERY_DIP` — przy baterii ~12.4V procent zawsze 100%, więc ochrona baterii nie działa do czasu poprawy progów
- [x] Syslog (`USE_SYSLOG`) — **DZIAŁA po podłączeniu anteny (2026-12-17):** oryginalny kod `WiFiMulti` (bez poprawki `WiFi.begin()`) łączy się od razu, RSSI **-55 dBm** (wcześniej -88..-91), IP 192.168.18.117. `config.h`: `WIFI_AP_LIST` tylko z siecią 2.4GHz, `USE_SYSLOG`, `SYSLOG_SERVER {192,168,18,121}`, `SYSLOG_PORT 5140`. Logi `initWifis ...`, `Init Servo S2 GPIO 21`, `setup Ready` odebrane na RPi. Wcześniejsza historia: **przyczyna znaleziona: brak anteny na ESP32-S3, nie problem firmware/config/danych.** Historia dochodzenia: RPi siedzi na `toya47706822_5GHz` (5GHz) — ESP32-S3 obsługuje tylko 2.4GHz, przełączono na `toya47706822` (2.4GHz). Pierwsze testy przez `WiFiMulti` dawały `Connecting Failed (6)`, zinterpretowane najpierw błędnie jako odmowa autoryzacji — źródła `WiFiMulti.cpp` pokazały że to tylko `WL_DISCONNECTED` po 5s limicie z narzutem re-skanowania (2-4s) na każdą próbę. Naprawiono w `firmware/lib/wifi/wifis.cpp`: `WiFiMulti` → proste `WiFi.begin()` z retry co 5s w 30s oknie (przy okazji uproszczono `config.h`: `WIFI_AP_LIST {{...},{NULL}}` → płaskie `WIFI_SSID`/`WIFI_PASSWORD`, mniej podatne na literówki). Mimo poprawki nadal brak połączenia → napisano osobny minimalny szkic diagnostyczny (`WiFi.onEvent` + skan) poza głównym firmware dla szybszej iteracji (build ~16s vs ~30s, flash ~10s vs ~13s, bez reszty peryferiów). Wynik jednoznaczny: `STA_DISCONNECTED reason=39` (`WIFI_REASON_TIMEOUT`, generyczny ESP-IDF) + RSSI **-88 do -91 dBm** (granica szumu) nawet blisko routera. **Zidentyfikowana przyczyna: brak podłączonej anteny zewnętrznej (złącze U.FL/IPEX) na płytce ESP32-S3.** Reszta pipeline'u (config.h, build, flash, kod wifis.cpp, `SYSLOG_SERVER`/`SYSLOG_PORT` 192.168.18.121:5140) zweryfikowana jako poprawna — do zrobienia: podłączyć antenę fizycznie, potem powtórzyć test. **Uwaga:** zmiany WiFi/Syslog w `config.h` i `firmware/lib/wifi/wifis.cpp` (w tym poprawka `WiFiMulti`→`WiFi.begin()`) zostały wycofane na prośbę użytkownika — firmware wrócił do stanu bez WiFi/Syslog. Do odtworzenia przy następnym podejściu (po podłączeniu anteny).
- [x] Watchdog (`WDT_TIMEOUT`) — zweryfikowany osobnym minimalnym szkicem (`esp_task_wdt_init`/`add`/`reset`, timeout 5s): karmienie 3s → celowe zawieszenie pętli → `task_wdt: Task watchdog got triggered ... Aborting` po ~5s → reset → `esp_reset_reason() == ESP_RST_TASK_WDT` potwierdzone na starcie. Pełny, samopotwierdzający się cykl powtórzony 3x

## Etap 8 — Test zabezpieczeń (po przeniesieniu poprawek z upstream `safety-hardening`)
- [x] Utrata agenta w trakcie jazdy (2026-12-18): jazda 0.1 m/s, `kill -9` własnego agenta po ~4 s, czas do `agent disconnected` z syslogu. **Przed poprawką 2.123 s** — publikacje reliable czekały na ACK do 1000 ms (`RMW_UXRCE_PUBLISH_RELIABLE_TIMEOUT`), blokując callback sterowania, więc limit `cmd_vel` nie działał i silniki jechały dalej z ostatnim PWM. **Po ustawieniu `PUBLISH_SESSION_TIMEOUT_MS` 50 ms: 0.280 s**, odometria w normalnej pracy nadal 50 Hz. Alarm ROS_LOST pika po rozłączeniu i cichnie po ponownym połączeniu; odometria bez skoku po reconnect
- Uwaga do testów: Ctrl+C na launchu nie nadaje się do pomiaru (zamykanie trwa, agent ma `respawn=True`) — używać własnego agenta i `kill -9`

 (nie dotyczą tego forku)
- Brak wielu plików `config/custom/*_config.h` — jest tylko `config/config.h`
- Brak transportu WiFi dla micro-ROS (`AGENT_IP`/`AGENT_PORT`) — tylko serial/USB. WiFi (`WIFI_SSID`/`WIFI_PASSWORD`) służy wyłącznie do opcjonalnego syslogu, nie do transportu micro-ROS
- Brak magnetometru (`USE_*_MAG`, `MAG_BIAS`) — usunięty z kodu
- Brak generycznego sterownika 2-IN (L298N/TB6612) — tylko jeden sterownik silników: AT8236 na płytce (podwójne PWM IN_A/IN_B, bez pinu enable; upstream nazywa ten schemat `USE_BTS7960_MOTOR_DRIVER`, bo BTS7960 steruje się tak samo — potwierdzone wzrokowo na płytce 2026-12-17, to AT8236, nie BTS7960)
- Brak wyboru MCU (Pico/ESP32/ESP32-S2) — zablokowane na Yahboom ESP32-S3
- Brak Arduino OTA
