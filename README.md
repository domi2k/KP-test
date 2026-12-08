# Parcel Scanner

| Komenda | Działanie |
| --- | --- |
| `uv sync` | Instaluje zależności. |
| `uv run scanner ports` | Pokazuje dostępne porty. |
| `uv run scanner ping --port COM5` | Sprawdza połączenie z ESP32. |
| `uv run scanner status --port COM5` | Pokazuje stan i pozycję silnika. |
| `uv run scanner capture --port COM5 --seconds 10` | Zapisuje pomiary bez ruchu do `data/`. |
| `uv run scanner jog --port COM5 --steps 256 --speed 100` | Przesuwa silnik o 256 półkroków. |
| `uv run scanner scan --port COM5 --label box` | Obraca platformę i zapisuje pomiary do `data/`. |
| `uv run scanner stop --port COM5` | Przerywa ruch lub pomiar. W trwającej komendzie użyj Ctrl+C. |
| `uv run scanner summary data/SESJA` | Wyświetla statystyki zapisanych pomiarów. |
| `uv run scanner calibrate --empty data/PUSTA_SESJA --side-radius-cm 45 --platform-radius-cm 28 --side-height-cm 3` | Tworzy kalibrację z pomiaru pustej platformy. Wstaw własne wymiary w cm. |
| `uv run scanner dimensions data/SESJA --calibration calibration.json` | Oblicza wymiary paczki z zapisanego skanu. |
