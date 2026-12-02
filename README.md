# NeuraFlow RC Car Firmware

Firmware ESP32 (ESP-IDF 6.1) dla autka RC: serwo skrętu, regulator silnika (gaz), światła i apka web po Wi-Fi.

## Piny

| GPIO | Funkcja |
| ---- | ------- |
| 13 | Sygnał regulatora Hobbywing QuicRun 1625 (PWM 50 Hz, 1000–1500–2000 µs) |
| 18 | Sygnał serwa EMAX ES08MD II (PWM 50 Hz) |
| 4 | Światła przez tranzystor (PWM 5 kHz) |
| 21 / 22 | I2C SDA / SCL — zarezerwowane (MPU-6050, INA219) |
| 25 | Pasek WS2812 — zarezerwowany |

Wszystkie stałe są w `main/board.h`.

## Podłączenie gazu i serwa

```
akumulator ──► regulator QuicRun ──► silnik

przewód regulatora (3 żyły):
  sygnał (biały/żółty) ──► ESP32 GPIO13
  czerwony (BEC 6 V)   ──► serwo (+)        nie do ESP32, gdy płytka jest na USB
  czarny (GND)         ──► serwo (−)  i  ESP32 GND

serwo sygnał ──► ESP32 GPIO18
```

Regulator uzbraja się na neutralu przez 3 s po starcie płytki; do tego czasu gaz jest ignorowany.
Włącz najpierw ESP32, potem regulator (albo oba naraz), z kołami w powietrzu.

## Budowanie i wgrywanie

```
idf.py set-target esp32      # tylko za pierwszym razem
idf.py build
idf.py -p COM4 -b 115200 flash monitor
```

Na 460800 wgrywanie potrafiło się zrywać, stąd `-b 115200`.

## Sterowanie

Sieć Wi-Fi `neuraflow-rc`, hasło `neuraflow`, strona `http://192.168.4.1`.

- Drążek: góra/dół to gaz, lewo/prawo to skręt. „Limit gazu” skaluje gaz po stronie strony.
- Hamulec i wstecz obsługuje sam regulator: pierwsze pociągnięcie w dół hamuje, drugie po powrocie na neutral włącza wstecz.
- Kalibracja skrętu: suwak i przyciski ±1/±5/±20 µs trzymają pozycję serwa, zapis trzech punktów trafia do NVS. Bez kalibracji serwo pracuje w zakresie 1350–1650 µs.
- „Pełne lewo / prawo” trzyma skręt w firmware przez maks. 60 s (`BOARD_STEER_HOLD_MS`).

## Zabezpieczenia

- 250 ms bez komend (`BOARD_LINK_TIMEOUT_MS`): gaz na neutral, skręt na środek.
- Gaz jest zablokowany w trybie kalibracji i w „Teście skrętu”.
- Utrata łącza w trakcie kalibracji wyłącza tryb kalibracji.

## Protokół WebSocket (`/ws`)

| Wiadomość | Znaczenie |
| --------- | --------- |
| `{"t":0.3,"s":-0.5}` | gaz i skręt, −1…1, ok. 30 Hz |
| `{"cmd":"calib","on":true}` | tryb kalibracji |
| `{"cmd":"calib_us","us":1420}` | impuls serwa w kalibracji |
| `{"cmd":"cal","point":"left"}` | zapamiętaj punkt (`left` / `center` / `right`) |
| `{"cmd":"save"}` | zapisz kalibrację |
| `{"cmd":"invert","on":true}` | odwróć skręt |
| `{"cmd":"hold","dir":-1}` | trzymaj pełny skręt (−1 / 0 / 1) |
| `{"cmd":"steer_test","on":true}` | blokada gazu na czas testu skrętu |
| `{"cmd":"lights","mode":"blink","bri":80,"hz":2}` | światła (`off` / `solid` / `blink`) |

Firmware co 200 ms wysyła status: `us, left, center, right, cal, inv, calib, calerr, armed, esc, test, hold, hold_s, light, bri, hz`.
