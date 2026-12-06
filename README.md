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
