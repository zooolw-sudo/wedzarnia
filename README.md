# Wędzarnia

Sterownik wędzarni na ESP32 i aplikacja na tablet z Androidem:

- 4 sondy mięsa i 1 sonda komory (NTC 100 kΩ / B 3950 – ok. 110 kΩ w temperaturze pokojowej, sondy zgodne z ThermoPro),
- regulacja temperatury komory grzałką 230 V przez przekaźnik SSR,
- automatyczny koniec: gdy mięso dojdzie do zadanej temperatury, ESP32 wyłącza grzałkę, a tablet daje alarm,
- podgląd na żywo, wykres z całego procesu (do 12 h), szacowany czas dojścia do celu.

Sterowanie odbywa się w ESP32. Tablet tylko wyświetla i zmienia ustawienia, więc wyłączony tablet albo zanik WiFi nie przerywają wędzenia.

- **Aplikacja na Androida:** [pobierz wedzarnia.apk](https://github.com/zooolw-sudo/wedzarnia/releases/latest/download/wedzarnia.apk) (buduje się sama po każdej zmianie w `main`, jak Pogoda Buk)
- **Program ESP32:** [`esp32/wedzarnia/wedzarnia.ino`](esp32/wedzarnia/wedzarnia.ino)

## Części

| Część | Ilość | Uwagi |
|---|---|---|
| ESP32 DevKit (WROOM-32, 38 pin) | 1 | przy słabym WiFi przy wędzarni: wersja WROOM-32U z anteną zewnętrzną |
| Sonda NTC 100 kΩ / B 3950 (zgodna z ThermoPro) | 5 | wtyk jack, przewód w oplocie stalowym |
| Gniazdo jack do sondy | 5 | dopasuj średnicę do wtyku sondy |
| Rezystor 47 kΩ 1% | 5 | patrz „Dobór rezystora” |
| Kondensator 100 nF | 5 | |
| Tranzystor BC547 (albo 2N2222) | 1 | |
| Rezystory 1 kΩ i 10 kΩ | po 1 | sterownik SSR |
| Przekaźnik SSR-40DA + radiator | 1 | wejście 3–32 V DC, wyjście 24–380 V AC |
| Termik bezpieczeństwa NC, ok. 130 °C | 1 | na prąd grzałki, montowany w komorze |
| Wyłącznik nadprądowy B10 | 1 | dla grzałki do 2 kW |
| Zasilacz 230 V → 5 V, min. 1 A | 1 | np. HLK-5M05 albo ładowarka USB |
| *Opcjonalnie:* ogniwa 18650 + moduł ładowania 5 V | 2 + 1 | podtrzymanie przy zaniku prądu, np. IP5306 |
| *Opcjonalnie:* rezystory 100 kΩ 1% + kondensator 100 nF | 2 + 1 | pomiar poziomu akumulatora |

## Podłączenie

![Schemat 1: sondy, ESP32 i sterowanie SSR](docs/schemat-1-sondy-esp32-ssr.png)

![Schemat 2: obwód 230 V grzałki](docs/schemat-2-obwod-230v.png)

![Schemat 3: podłączenie sond i SSR krok po kroku](docs/schemat-3-podlaczenie-sond-i-ssr.png)

| Element | Pin ESP32 |
|---|---|
| S1 (mięso) | GPIO32 |
| S2 (mięso) | GPIO33 |
| S3 (mięso) | GPIO34 |
| S4 (mięso) | GPIO35 |
| K (komora) | GPIO36 (VP) |
| Sterownik SSR | GPIO26 |
| Zasilanie | VIN (5 V), GND |
| Akumulator (opcjonalnie) | GPIO39 (VN) przez dzielnik 100k/100k |
| Dioda WiFi na obudowie (opcjonalnie) | GPIO25 przez tranzystor BC547 |

**Kanał sondy (5×):** 3V3 → 47 kΩ → pin ESP32 → sonda → GND, kondensator 100 nF między pinem a GND.

**Sterownik SSR:** GPIO26 → 1 kΩ → baza BC547, 10 kΩ baza–GND (grzałka zostaje wyłączona przy starcie ESP32), emiter → GND, kolektor → SSR 4 (−), SSR 3 (+) → 5 V.

**230 V:** L → wyłącznik B10 → termik NC → SSR 1 → SSR 2 → grzałka → N. Zasilacz 5 V za wyłącznikiem, przed termikiem. Obudowa wędzarni do PE.

Termik jest konieczny. Uszkodzony SSR zwykle zwiera na stałe, a wtedy tylko termik wyłączy grzałkę.

### Akumulator i pomiar baterii (opcjonalnie)

![Schemat 4: zasilanie z akumulatora i pomiar baterii](docs/schemat-4-akumulator.png)

Dwa ogniwa 18650 3200 mAh połączone równolegle wystarczą na ok. 20 h pracy sterownika (ok. 150 mA przy 5 V). Akumulator zasila tylko elektronikę: grzałka 230 V przy zaniku prądu i tak nie grzeje, ale sondy dalej mierzą, a tablet pokazuje temperatury. Zanik prądu dłuższy niż 20 min w trakcie wędzenia kończy się awarią „komora się nie nagrzewa”.

**Pomiar:** B+ ogniw → 100 kΩ → GPIO39 (VN) → 100 kΩ → GND, 100 nF między VN a GND. Na płytce VN nie jest połączony, więc elementy przylutuj od spodu do pola gniazda U1 (4. pin rzędu A, licząc od 3V3; GND to 14. pin tego rzędu). Aplikacja pokazuje wtedy poziom w nagłówku, a w ustawieniach napięcie i kalibrację (wpisz napięcie zmierzone miernikiem na ogniwach). Przy 20% i 10% tablet daje ostrzeżenie. Bez dzielnika wskaźnik baterii się nie pokazuje. W trakcie ładowania procent jest zawyżony, bo napięcie ogniw jest wtedy wyższe.

### Diody sygnalizacyjne na obudowie (opcjonalnie)

![Schemat 6: diody sygnalizacyjne](docs/schemat-6-diody.png)

Dwie niebieskie diody w oprawkach na obudowie, obie zasilane z 5 V. Do obecnej płytki (v1.0 nie ma na nie miejsca) idą trzy przewody: +5V, GND i GPIO25.

- **Zasilanie:** zacisk +5V złącza J6 → 470 Ω → anoda diody, katoda → GND. Świeci, gdy jest 5 V z zasilacza (sam kabel USB jej nie zapali, bo blokuje go dioda D1). Działa bez udziału programu.
- **WiFi:** +5V → 470 Ω → anoda diody, katoda → kolektor BC547, emiter → GND. Sterowanie: GPIO25 → 1 kΩ → baza BC547, 10 kΩ między bazą a GND (dioda nie mignie przy starcie). Pin ESP32 daje tylko 3,3 V, a to za mało dla niebieskiej diody, więc pin tylko włącza tranzystor, a prąd płynie z 5 V.
- GPIO25 nie ma ścieżki na płytce: przewód przylutuj od spodu do 9. pada rzędu A gniazda ESP32, licząc od kwadratowego 3V3 (tuż obok pada IO26 ze ścieżką do SSR – bez mostka cyną).
- GND: przewód pod śrubę GND złącza J6, razem z przewodem zasilacza. Tranzystor i rezystory przylutuj przy diodach i zaizoluj koszulką.
- BC547 trzymany płaską stroną do siebie, nóżkami w dół: od lewej C, B, E.

| Dioda WiFi | Znaczenie |
|---|---|
| świeci | sterownik jest w sieci domowej |
| miga wolno (co 0,5 s) | łączy się z siecią domową albo ją zgubił |
| miga szybko | działa sieć konfiguracyjna Wedzarnia-ESP32 |
| zgaszona | brak zasilania albo program nie wystartował |

470 Ω daje ok. 4 mA, czyli wyraźne, ale nie oślepiające światło. Jaśniej: 220 Ω, ciemniej: 1 kΩ (zmieniaj oba rezystory, żeby diody świeciły tak samo). Obsługę diody WiFi ma program od wersji 1.3.1.

### Dobór rezystora

Zmierz multimetrem rezystancję sondy w temperaturze pokojowej:

- ok. 100 kΩ (125 kΩ w 20 °C, 110 kΩ w 23 °C) → 47 kΩ (domyślnie – tak mają sondy zgodne z ThermoPro),
- ok. 10 kΩ → 4,7 kΩ, ok. 1 MΩ → 470 kΩ; zmień wtedy `R_FIX`, `NTC_R25` i `NTC_BETA` w programie,
- kilka Ω → to termopara, ten układ się nie nada.

Zasada: rezystor ≈ połowa rezystancji sondy w 25 °C. Wtedy pomiar działa od zimnego mięsa z lodówki do ok. 130 °C w komorze.

## Program ESP32

1. Arduino IDE, pakiet płytek „esp32” (Espressif, wersja 2.0.x), płytka **ESP32 Dev Module**, Narzędzia → Partition Scheme: **Default 4MB with spiffs** (dwa miejsca na program – potrzebne do aktualizacji przez WiFi – i pamięć na receptury i archiwum).
2. Otwórz `esp32/wedzarnia/wedzarnia.ino` i wgraj kablem USB. Dodatkowe biblioteki nie są potrzebne. Kablem wystarczy wgrać raz – kolejne wersje idą przez WiFi.
3. Pierwsze uruchomienie: ESP32 tworzy sieć **Wedzarnia-ESP32** (hasło `wedzarnia`). Połącz się z nią telefonem, otwórz `192.168.4.1/wifi`, wybierz domowe WiFi i wpisz hasło.
4. Po restarcie sterownik jest pod adresem `http://wedzarnia.local` (albo IP z routera). Aplikacja znajdzie go sama.

Przycisk BOOT przytrzymany 5 s (poza wędzeniem) kasuje WiFi i znów uruchamia sieć konfiguracyjną. Gdy domowe WiFi zniknie na dłużej niż 30 s, ESP32 też włącza własną sieć, a tablet może się z nią połączyć bezpośrednio.

Dioda na płytce: świeci = grzałka włączona, miga = brak połączenia z WiFi.

## Aktualizacja programu przez WiFi

Od wersji 1.1.0 sterownik aktualizuje się bez kabla. Aplikacja ma w sobie program zbudowany z tej samej wersji kodu, więc ESP32 nie potrzebuje internetu.

1. Ustawienia → Sterownik → **Program sterownika**: wersja w sterowniku i w aplikacji. Gdy aplikacja ma nowszą, pojawia się podpowiedź i przycisk **Aktualizuj**.
2. Aktualizuj → potwierdź. Aplikacja wysyła program z paskiem postępu (ok. 820 kB), sterownik sprawdza sumę kontrolną, zapisuje program w drugim miejscu i uruchamia się ponownie.
3. Gdy sterownik zgłosi się z nową wersją, aplikacja pokazuje „Gotowe”.

**Wybierz plik…** wgrywa dowolny plik `wedzarnia.bin` (z GitHuba: Releases → *Program sterownika ESP32*, albo z Arduino IDE: Szkic → Eksportuj skompilowany plik binarny). Z komputera: strona `http://wedzarnia.local/update`.

Zabezpieczenia:
- w trakcie wędzenia aktualizacja jest zablokowana, a na czas zapisu grzałka jest wyłączona;
- przerwane wysyłanie, zły plik albo zła suma kontrolna – stary program zostaje i działa dalej;
- nowy program musi się zgłosić (zapytanie aplikacji albo połączenie z WiFi) – jeśli w ciągu 5 minut tego nie zrobi albo się zawiesi, ESP32 sam wraca do poprzedniej wersji.

Numer wersji jest w `FW_VERSION` na początku `wedzarnia.ino` – przy każdej zmianie programu trzeba go podnieść.

## Kalibracja

W aplikacji: Ustawienia → Sondy → Kalibracja sond. Tabela pokazuje odczyt i stan kalibracji każdej sondy (fabryczna / 1 punkt / 2 punkty).

**Każda sonda osobno** – przycisk **Kalibruj** przy sondzie otwiera okno z dużym odczytem na żywo i wskaźnikiem stabilności (odczyt stabilny = zmiana do 0,3 °C przez 20 s):

1. Końcówka sondy (3–4 cm) do wody z dużą ilością lodu, mieszaj, poczekaj na „stabilny” → **0 °C**.
2. Do wrzątku (sonda nie dotyka garnka) → **100 °C**. Sterownik wyliczy z dwóch punktów krzywą (beta) tej sondy.
3. Zamiast 0/100 °C możesz wpisać temperaturę z termometru wzorcowego. Jeden punkt tylko przesuwa krzywą; punkty muszą być odległe o co najmniej 15 °C, inaczej nowy zastępuje poprzedni.
4. **Następna ›** przechodzi do kolejnej sondy. **Przywróć fabryczną** kasuje kalibrację tylko tej sondy.

**Wszystkie naraz** – sondy razem w tej samej wodzie → **Punkt 0 °C**, potem **Punkt 100 °C**. Każda sonda i tak dostaje własną krzywą.

Kalibracja jest zablokowana w trakcie wędzenia i zapisuje się w ESP32 (zostaje po wyłączeniu zasilania).

## Jak działa regulacja

Tryb wybierasz w **Ustawienia → Proces → Regulacja komory**:

- **Histereza** (domyślnie): grzałka włącza się, gdy komora spadnie poniżej zadanej − ½ histerezy, i wyłącza powyżej zadanej + ½ histerezy. Między włączeniami jest co najmniej 10 s przerwy. Prosto, ale temperatura faluje o kilka stopni.
- **PID**: sterownik liczy moc grzałki 0–100 % i podaje ją przez SSR w oknie 10 s (np. 40 % = 4 s grzania, 6 s przerwy; najkrótszy impuls 200 ms). Komora trzyma się zadanej z dokładnością ok. ±0,5 °C. W aplikacji widać wtedy „Grzałka 62 %” i średnią moc z 15 minut.

### Automatyczne strojenie PID

Każda wędzarnia ma inną grzałkę, izolację i pojemność, więc nastawy PID najlepiej dobrać na Twojej wędzarni:

1. Ustaw zadaną komory na typową temperaturę wędzenia (np. 75 °C), zamknij drzwi, bez mięsa albo z wsadem, jaki zwykle wędzisz.
2. **Ustawienia → Proces → Regulacja PID → Strój automatycznie.**
3. Sterownik nagrzewa komorę, a potem 4 razy przełącza grzałkę wokół zadanej (±0,5 °C) i mierzy, jak szybko i jak mocno komora reaguje (metoda przekaźnikowa Åströma–Hägglunda, nastawy wg Tyreusa–Luybena). Trwa to zwykle 20–60 minut. **Nie otwieraj w tym czasie drzwi.**
4. Na koniec tablet pokaże „Strojenie zakończone” z nowymi nastawami, a tryb przełączy się na PID.

Strojenie przerywa przycisk STOP, awaria albo limit czasu (4 h, albo 90 min bez przełączenia grzałki — np. za słaba grzałka). Nastawy zapisują się w ESP32. Przycisk **Domyślne** przywraca nastawy fabryczne. W trakcie strojenia działają zabezpieczenia komory (przegrzanie, brak odczytu, grzałka bez efektu).

### Wspólne dla obu trybów

- **Cel sondy:** sonda z celem „—” służy tylko do podglądu. Sonda podłączona w trakcie wędzenia też się liczy.
- **Koniec:** gdy wszystkie sondy z celem dojdą (albo dowolna, do wyboru w ustawieniach). Grzałka OFF, alarm na tablecie.
- **Zabezpieczenia:** przegrzanie komory (domyślnie 140 °C), brak odczytu komory przez 5 min, grzałka pracuje 20 min bez przerwy, a komora stoi daleko poniżej zadanej (sonda komory wypadła?), maksymalny czas (domyślnie 12 h). Zawieszony program restartuje watchdog. Bez odczytu komory grzałka jest zawsze wyłączona. Po restarcie ESP32 wędzenie nie wznawia się samo.

## Szpilka na wykresie

Dotknij wykresu w dowolnym miejscu – pojawi się czerwona szpilka (jak w Radiu RMF) z godziną, czasem od startu i temperaturami komory i wszystkich sond w tej chwili, a pod spodem praca grzałki i etap programu. Przeciągnij palcem, żeby ją przesunąć; przy prawej krawędzi szpilka pokazuje „teraz” i idzie za bieżącym odczytem. ✕ chowa szpilkę. Działa też na wykresie partii w archiwum.

## Programy i receptury

**Start** pyta, jak wędzimy:

- **Bez programu** – jak dotąd: zadana komory, cele sond, koniec gdy wszystkie (albo dowolna) sondy dojdą do celu.
- **Receptura** – program z etapami (do 8), np. osuszanie → wędzenie → pieczenie. Każdy etap ma:
  - temperaturę komory – stałą albo **Delta-T** (komora = najzimniejsza sonda mięsa + X °C, najwyżej podana temperatura; mniejszy ubytek masy przy parzeniu),
  - warunek końca: **czas**, **dowolna sonda** ≥ °C, **wszystkie sondy** ≥ °C, **P70** ≥ min albo **ręcznie** (przycisk Dalej),
  - opcję „czekaj na potwierdzenie” – po etapie sterownik trzyma temperaturę i czeka na **Dalej** (np. dołożenie zrębków).

Sterownik sam przechodzi między etapami – tablet może być wyłączony, a zanik WiFi niczego nie przerywa. W programie liczą się sondy **z celem** (cel „—” = sonda tylko do podglądu). „Zakończ etap teraz” przechodzi od razu dalej. Przyciski −/+ zmieniają temperaturę bieżącego etapu.

Receptury są w pamięci ESP32 (przycisk **Receptury**): lista ostatnio używanych na górze, Edytuj, Duplikuj, Usuń, eksport i import pliku jako kopia zapasowa. Na start są trzy **przykłady** (boczek, kiełbasa, szynka Delta-T) – dopasuj je do swoich przepisów.

## P70 – pasteryzacja

Dla każdej sondy sterownik liczy co sekundę, ile minut „odpowiednika 70 °C” zebrał środek mięsa: sekunda w temperaturze T daje 10^((T−70)/z) s (domyślnie z = 10 °C; poniżej 50 °C nie liczymy). 70 °C przez 2 min = 2 min P70, 80 °C przez 1 min = 10 min. Na karcie sondy widać licznik i „✓” po przekroczeniu progu (domyślnie 2 min, Ustawienia → P70). P70 może kończyć etap programu.

## Archiwum partii i raporty

Każde wędzenie zapisuje się samo w pamięci ESP32 jako partia z numerem (np. `2026-12-02-1`): punkt co minutę ze wszystkich sond, zadana komory, praca grzałki, etapy z godzinami, zdarzenia, P70, kWh i koszt. Zapis idzie na bieżąco, więc po zaniku prądu partia zostaje (z adnotacją „przerwane – restart”). Menu ☰ → Archiwum: wyszukiwanie, wykres, tabela etapów i wyników, notatka, ocena, waga przed/po → ubytek masy, **porównanie** dwóch partii na jednym wykresie, **PDF** (systemowe „Zapisz jako PDF”) i **CSV** do Excela (Udostępnij). Pamięć (1,4 MB) mieści ok. 100–150 długich wędzeń; przy 75 % najstarsze partie usuwają się same.

## Alarmy i powiadomienia

Oprócz końca i awarii: sonda X °C przed celem, zmiana etapu, etap czeka na potwierdzenie, sonda wypadła z mięsa (spadek o 8 °C w minutę przy gorącej komorze) albo odłączona, komora odbiega od zadanej dłużej niż 5 min, brak połączenia ze sterownikiem. Każdy alarm włączysz/wyłączysz osobno (Ustawienia → Alarmy). **Powiadomienia w tle** (Android): w trakcie wędzenia aplikacja pokazuje stałe powiadomienie z temperaturą komory i wysyła alarmy także przy zablokowanym telefonie i zamkniętej aplikacji (tylko w sieci domowej).

Szacowany czas do celu liczy model nagrzewania (temperatura mięsa dąży do temperatury komory), a przy **zastoju** (temperatura stoi w okolicy 55–78 °C – normalne dla dużych kawałków) pokazuje przedział zamiast mylącej liczby. W programie widać godzinę końca całego programu.

## Energia

Licznik kWh i kosztu z czasu pracy grzałki i jej mocy (Ustawienia → Proces → Energia: moc w W i cena za kWh) – na ekranie w trakcie wędzenia, w archiwum i w raporcie, plus licznik całkowity wędzarni. Dokładność zależy od podanej mocy (sprawdź watomierzem).

## PIN i tryb tablicy

**PIN** (Ustawienia → Sterownik → PIN, 4–8 cyfr) blokuje start, stop, ustawienia, kalibrację, aktualizację, WiFi, receptury i usuwanie partii – także z przeglądarki. Podgląd działa bez PIN-u. Aplikacja pamięta PIN przez 10 min albo stale na wybranym urządzeniu. 5 błędnych prób = minuta blokady. Zapomniany PIN: przytrzymaj **BOOT** 5 s (kasuje PIN i WiFi).

**Tryb tablicy** (przycisk **Tablica**): duże cyfry komory i sond, etap programu, bez przycisków; ekran nie gaśnie, nocą (22–6) przyciemnia się, a alarm go rozjaśnia.

## API (dla ciekawych)

| Adres | Opis |
|---|---|
| `GET /api/state` | stan: temperatury, nastawy, grzałka, akumulator (`bat`: napięcie i %, `null` = brak), WiFi |
| `GET /api/history` | wykres: punkt co minutę (temperatury ×10, % pracy grzałki) |
| `POST /api/cmd?do=start\|stop\|ack\|tune` | start, stop, potwierdzenie końca/awarii, automatyczne strojenie PID |
| `POST /api/set?k=75&h=2&t1=68&…&end=0&maxmin=720&kmax=140` | nastawy |
| `POST /api/set?mode=1` | regulacja: `0` histereza, `1` PID; w `/api/state`: `mode`, `out` (moc %), `pid` (`kp`, `ki`, `kd`, `tuned`), `tune` (postęp strojenia albo `null`) |
| `POST /api/set?kp=6&ki=0.01&kd=120` | ręczne nastawy PID (`kp` w %/°C, `ki` w %/(°C·s), `kd` w %·s/°C); `pidreset=1` = domyślne |
| `POST /api/cal?t=100` | punkt kalibracji (wszystkie sondy) |
| `POST /api/cal?t=0&p=1` | punkt kalibracji tylko jednej sondy (p: 0–3 = S1–S4, 4 = komora) |
| `POST /api/cal?reset=1[&p=1]` | kalibracja fabryczna (wszystkich albo jednej sondy) |
| `GET /api/cal` | stan kalibracji: punkty `c1`, `c2`, `beta`, odczyt `t`, `r`, `v` |
| `POST /api/set?batv=3.92` | kalibracja napięcia akumulatora (`batv=0` kasuje) |
| `GET /` | prosty podgląd w przeglądarce |
| `GET /wifi` | ustawienia WiFi |
| `POST /api/ota?size=…&md5=…` | nowy program (multipart, plik .bin), potem restart; `fw` w `/api/state` = wersja |
| `GET /update` | aktualizacja programu z przeglądarki |
| `POST /api/cmd?do=start&prog=…&pn=…&rec=…&t=…&tz=…&nm=…` | start programu: etapy `nazwa\|komora\|deltaT\|warunek\|wartość\|czekaj` rozdzielone `;` (warunek: 0 czas, 1 dowolna sonda, 2 wszystkie, 3 P70, 4 ręcznie); `t` czas uniksowy, `tz` strefa w min, `nm` nazwy sond `A\|B\|C\|D` |
| `POST /api/cmd?do=next` | następny etap (potwierdzenie albo zakończenie etapu ręcznie) |
| `GET /api/state` – nowe pola | `prog` (etapy, bieżący `i`, `wait`, `el`, początki `ss`), `p[].p70`, `p[].goal`, `en` (kWh), `al`, `pin`, `evs` (ostatnie 8 zdarzeń z typem), `batch` |
| `POST /api/set?w=2000&pr=1.1&z=10&p70=2&near=5&dev=8` | moc grzałki, cena kWh, P70, progi alarmów; `etot=1` zeruje licznik całkowity |
| `POST /api/set?newpin=1234` | ustaw PIN (pusty = wyłącz); zmiany wymagają `&pin=…` |
| `GET /api/rec`, `POST /api/rec?id=X` (JSON), `/api/rec?id=X&del=1` | receptury |
| `GET /api/batches`, `GET /api/batch?id=X[&note=1]`, `POST /api/batch?id=X&note=1`, `/api/batch?id=X&del=1` | archiwum partii (CSV), notatki |
