# Capture Motion on ESP

## Budowanie i wgrywanie (PlatformIO CLI)

Projekt korzysta z jednego środowiska PlatformIO (`framework = espidf`), a wybór roli płytki odbywa się przez zmienną środowiskową **`BOARD_ROLE`**.

Dostępne role: `thigh`, `knee`, `leg`, `central`.

## Wgrywanie na płytkę

```bash
# Kolano
BOARD_ROLE=knee pio run -t upload

# Udo
BOARD_ROLE=thigh pio run -t upload

# Noga / stopa
BOARD_ROLE=leg pio run -t upload

# Centrala
BOARD_ROLE=central pio run -t upload
```

## Determinizm działania systemu czujnika

### Architektura zadań

System składa się z trzech głównych zadań wykonujących się współbieżnie:

| Zadanie | Priorytet | Opis |
|---------|-----------|------|
| `imu_acquire` | 8 | Odczyt danych z czujnika IMU z częstotliwością 100 Hz |
| `imu_filter` | 7 | Filtracja Mahony'ego i decymacja (wyślij co 2. próbkę) |
| `spp_task` | 5 (lub 6*) | Transmisja przez Bluetooth SPP |

**\* SPP task dynamicznie podnosi priorytet do 6 podczas przesyłania danych.**

### Kluczowe założenia projektowe

1. **Oddzielenie acquisition od filtering**
   - Zadanie `imu_acquire` ma najwyższy priorytet (8) dla minimalnego jittera
   - Zadanie `imu_filter` przetwarza dane z małą opóźnionością
   - Kopuły buforowe (queue) między zadaniami

2. **Deterministyczny czas wykonania filtru**
   - Funkcja `mahony_update()` ma zawsze stały czas wykonania
   - Wszystkie ścieżki kodu są wykonywane w czasie ograniczonym

3. **Dynamiczne priorytety SPP**
   - Gdy połączono i są dane do wysłania, priorytet SPP rośnie z 5 do 6
   - Zapobiega to utknięciu danych w buforze

### Oczekiwana wydajność

- **Częstotliwość próbkowania:** 100 Hz (co 10 ms)
- **Częstotliwość transmisji:** 50 Hz (co 20 ms)
- **Jitter transmisji:** < 1 ms RMS

## Obsługa rozłączeń i automatyczne odzyskiwanie połączenia

System jest zaprojektowany z mechanizmem automatycznego odzyskiwania połączenia Bluetooth SPP między czujnikami a centralą.

### Jak to działa

**Na stronie czujnika (sensor):**
- Gdy połączenie zostanie przerwane, czujnik automatycznie zaczyna skanowanie w poszukiwaniu centrali
- Wykorzystywany jest **eksponencjalny backoff**: początkowo skan co 1 sekundę, po nieudanym połączeniu interwał się wydłuża (2s → 4s → 8s → 16s → 30s → maks.)
- Czujnik kontynuuje odczyt danych IMU nawet przy braku połączenia (dane są buforowane)
- Po nawiązaniu połączenia wykonywany jest serwis sync (5 szybkich wymian SYNC_REQ/SYNC_RESP) dla zsynchronizowania zegarów
- Na pierwsze uruchomienie nie generuje błędu "SPP disconnected" - logowany jest specjalny komunikat "Scanning for central (first connection)"

**Na stronie centrali:**
- Gdy czujnik się rozłączy, centrala loguje rozłączenie z adresem BDA i numerem sensora
- Centrala kontynuuje pracę z pozostałymi czujnikami (partial frames)
- Wyjście JSON zawiera pola `null` dla rozłączonych czujników (np. `"s2":null`)
- Nie następuje forced reconnect - czujniki łączą się same

### Przykład wyjścia JSON z czujnikiem rozłączonym

```json
{"ts_ms":123456,"mask":5,"s1":[0.1,0.2,0.3,0.4],"s2":null,"s3":[0.5,0.6,0.7,0.8]}
```

W tym przykładzie czujnik nr 2 (kolano) jest rozłączony, a dane z czujników 1 (udo) i 3 (stopa) są nadal transmitowane.
