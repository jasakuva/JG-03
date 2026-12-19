# JG-03 – firmwaren arkkitehtuuri

Tämä dokumentti kuvaa JG-03-gyrofirmwaren rakenteen sellaisena kuin se on 19.12.2026 (commit `c2ce80d` + committoimattomat muutokset: BLE-korjaukset ja JG-01:n säätöketjun siirto, tiedostot `src/JG03Control.*`, `src/JG03ServoOut.*`, `src/main.cpp` ym.).

JG-03 on JG-01:n sisarfirmware toiselle harrastukselle. Laitteisto (mikrokontrolleri ja anturi) on vaihtunut, mutta laitteen täytyy puhua **samaa BLE-protokollaa samalle JasaGyro-mobiiliapille** kuin JG-01. Mobiiliappiin ei tehdä muutoksia, vaan firmware mukautuu appiin.

Tietoisesti pois jätetty JG-01:stä: **datalokitus** ja **tuplaservojärjestelmä** (dual servo). Appin näihin liittyvät komennot vastaavat "tynkävastauksella" tai virheellä, jotta appi ei kaadu.

---

## 1. Laitteisto ja kehitysympäristö

| Asia | JG-01 (referenssi) | JG-03 |
|---|---|---|
| MCU | ESP32 / ESP32-S3 | Seeed XIAO nRF52840 (Sense) |
| BLE-pino | ESP32 Arduino BLE (Bluedroid) | Adafruit Bluefruit (Nordic SoftDevice S140 7.3.0) |
| Anturi | SCH16T | LSM6DS3TR-C (sisäänrakennettu IMU, I2C `Wire1`, osoite `0x6A`) |
| RC-sisääntulo | i.BUS / PWM | 2 × PWM (ohjaus + gain) |
| Servot | 1–2 | 1 |
| Tiedostojärjestelmä | ESP32 Preferences / FS | Adafruit LittleFS (`InternalFS`) |
| OTA | BLE OTA | Ei tuettu (`ota_not_supported`) |

Build: PlatformIO, `platformio.ini`, ympäristö `seeed_xiao_nrf52840_sense`
(`platform = Seeed-Studio/platform-seeedboards`, `board = seeed-xiao-afruitnrf52-nrf52840`, `framework = arduino`).

### Pinnit

| Pinni | Käyttö |
|---|---|
| `D0` | Ohjauskanavan PWM-sisääntulo (`JG03PwmIn`: GPIOTE → PPI → TIMER3 CC[0]) |
| `D1` | Gain-kanavan PWM-sisääntulo (`JG03PwmIn`: GPIOTE → PPI → TIMER3 CC[1]) |
| `D2` | Servolähtö, oma PWM-moduuli jatkuvalla DMA-toistolla (`JG03ServoOut`), 1 µs tarkkuus, taajuus `servo_hz` |
| `PIN_LSM6DS3TR_C_POWER` | IMU:n käyttöjännite (HIGH = päällä) |
| `Wire1` | IMU:n I2C, 400 kHz |
| `LED_BUILTIN` | Heartbeat: vilkkuu 1 Hz kun `loop()` pyörii, 5 Hz EPA-asetustilassa |

---

## 2. Lohkokaavio

```mermaid
flowchart TB
    subgraph HW["Laitteisto"]
        RX["RC-vastaanotin"]
        IMU["LSM6DS3TR-C IMU<br/>(I2C Wire1, 0x6A)"]
        SERVO["Ohjausservo"]
        PHONE["JasaGyro-mobiiliappi<br/>(iOS / Android / Windows)"]
    end

    subgraph FW["JG-03 firmware (XIAO nRF52840)"]
        direction TB
        ISR["PWM-keskeytykset<br/>controlPwmIsr / gainPwmIsr<br/>(main.cpp)"]
        CTRL["Ohjaussilmukka 400 Hz<br/>loop() (main.cpp)<br/>säätöketju JG03Control"]
        IMUDRV["IMU-ajuri<br/>initializeImu / readImu<br/>(main.cpp)"]
        PARAMS["Parametrit RAM:ssa<br/>JG01ControlParams<br/>(JG01ControlParams.*)"]
        STORE["Profiilitallennus<br/>LittleFS / InternalFS<br/>(JG01SettingsStore.*)"]
        API["Komentorajapinta<br/>JG01SettingsApi::handle<br/>(JG01SettingsApi.*)"]
        BLE["BLE-kuljetus + auth<br/>(JG01Ble.*)<br/>Bluefruit / SoftDevice"]
        SER["USB-sarjaportti<br/>CSV-telemetria 5 Hz"]
    end

    RX -- "PWM D0, D1" --> ISR
    ISR -- "pulssileveydet (volatile)" --> CTRL
    IMU <-- "I2C" --> IMUDRV
    IMUDRV -- "gx, gy, gz, ax, ay, az, T" --> CTRL
    CTRL -- "PWM D2 (JG03ServoOut)" --> SERVO
    PARAMS -- "kaikki säätöparametrit + EPA" --> CTRL
    CTRL --> SER

    PHONE <-- "BLE GATT<br/>JSON-komennot / notifyt" --> BLE
    BLE -- "auth, get/set (legacy)" --> PARAMS
    BLE -- "muut komennot" --> API
    API <--> PARAMS
    API -- "EPA-tila, live-ohjausarvo" --> CTRL
    API <--> STORE
    STORE <--> PARAMS
```

---

## 3. Moduulit

| Tiedosto | Vastuu |
|---|---|
| `src/main.cpp` | `setup()` ja `loop()`: alustukset, PWM-keskeytykset, IMU-ajuri ja kiihtyvyyskalibrointi, 400 Hz ajastus, servolähtö, CSV-telemetria sarjaporttiin, heartbeat-ledi. |
| `src/JG03Control.h/.cpp` | JG-01:n säätöketju (`controlTask`) siirrettynä: suodattimet, PID, drift detector, steering priority, expo, span-prioriteetit, sivukiihtyvyys, hidastukset, EPA. Ei laitteistokutsuja, joten logiikan voi testata PC:llä. |
| `src/JG03ServoOut.h/.cpp` | Servopulssi nRF52:n PWM-oheislaitteella: 1 MHz kello, jakso 1 000 000 / `servo_hz`, sekvenssi toistuu raudassa ja uusi arvo luetaan DMA:lla seuraavan jakson alussa (ei katkaistuja pulsseja). |
| `src/JG03PwmIn.h/.cpp` | RC-pulssien mittaus rautapohjaisesti: reunan aika tallentuu TIMER3:n capture-rekisteriin PPI:n kautta, joten BLE:n aiheuttama keskeytysviive ei näy mittauksessa. |
| `src/JG01Ble.h/.cpp` | BLE-palvelu ja -tunnisteet, mainostus, yhteys- ja kirjoitustapahtumat, salasana-auth, vastausten lähetys (notify) ja paloittelu. |
| `src/JG01SettingsApi.h/.cpp` | JSON-komentojen tulkinta (`get_info`, `list_params`, `set_param`, profiilit, EPA ym.) ja vastaukset JG-01:n kanssa yhteensopivassa muodossa. |
| `src/JG01ControlParams.h/.cpp` | Parametrirakenne `JG01ControlParams` (nimet samat kuin JG-01:ssä), get/set nimen perusteella, arvoalueiden tarkistus, `list_params`-JSON. |
| `src/JG01SettingsStore.h/.cpp` | Profiilien (4 kpl) tallennus ja lataus LittleFS:ään tekstitiedostoina, aktiivisen profiilin vaihto, kopiointi. |

Nimissä oleva etuliite `JG01` on tarkoituksellinen: nimet kertovat, että kyseessä on JG-01:n protokollan ja parametrien toteutus.

---

## 4. Käynnistys (`setup()`)

1. Ledi ja `Serial` (USB CDC, 115200), tulostetaan `BOOT`.
2. `jg01StoreBegin()` avaa LittleFS:n.
3. `jg01LoadActive()` lataa aktiivisen profiilin (`/jg01_p0.txt`). Jos tiedostoa ei ole, käytetään oletusarvoja ja ne tallennetaan.
4. `JG01Ble::begin()` käynnistää BLE:n (ks. luku 6). Jos `device_pwd` on tyhjä, salasanaksi asetetaan `12345678`. Laitteen nimi on `device_ssid` (oletus `JASAGYRO-01`, varalla `JG03`).
5. PWM-keskeytykset pinneille `D0` ja `D1`.
6. Servolähtö pinniin `D2` laitteisto-PWM:llä taajuudella `servo_hz`, keskiasento 1500 µs.
7. IMU:n virta päälle, `Wire1` 400 kHz, `initializeImu()`. Jos IMU ei vastaa, yritetään uudestaan sekunnin välein `loop()`issa.
8. Jos IMU vastasi: `calibrateAccel()` (enintään ~3 s, ks. luku 5).
9. Säätöketjun tila nollataan (`JG03Control::reset()`) ja 400 Hz ajastus käynnistyy.

---

## 5. Ohjaussilmukka (`loop()`) ja säätöketju

`loop()` ajetaan Arduinon pääsilmukkatehtävässä. Säätö ajetaan **2,5 ms välein (400 Hz)** kuten JG-01:ssä (`JG03Control::LoopPeriodUs`). Sama taajuus on tärkeä, koska osa parametreista on määritelty "per kierros" (`max_d_corr`, `rollmaxcorr`), ja niiden merkitys pysyy näin samana kuin JG-01:ssä. Jos silmukka jää yli 10 ms jälkeen (esim. pitkä blokkaava kutsu), ajastus nollataan eikä kierroksia yritetä kuroa kiinni.

```mermaid
flowchart TD
    A["loop()"] --> B["Ledi: 1 Hz heartbeat / 5 Hz EPA-tila"]
    B --> C{"IMU valmis?"}
    C -- "ei, ja 1 s kulunut" --> C2["initializeImu() uudelleen"]
    C --> D{"2,5 ms kulunut?"}
    C2 --> D
    D -- "ei" --> Z["return"]
    D -- "kyllä" --> E["readRcInputs()<br/>ohjaus + gain, kelpoisuus erikseen"]
    E --> F["readImu()<br/>14 tavua yhdellä I2C-luvulla"]
    F --> G["JG03Control::step()<br/>koko säätöketju"]
    G --> H["servoOutput.setHz(servo_hz)<br/>servoOutput.writeMicroseconds()"]
    H --> K["CSV sarjaporttiin 200 ms välein"]
```

### RC-sisääntulot
- Mittaus on rautapohjainen (`JG03PwmIn`): jokainen reuna laukaisee GPIOTE-tapahtuman, joka PPI:n kautta tallentaa TIMER3:n (1 MHz) arvon capture-rekisteriin heti reunalla. Keskeytys lukee vain tallennetun arvon ja pinnin tilan (ylhäällä = nouseva reuna, alhaalla = laskeva), joten sen oma viive ei vaikuta tulokseen, kunhan se ehtii ennen seuraavaa reunaa (≥ 800 µs). Aiempi `micros()`-keskeytysmittaus heilui BLE:n (SoftDevice) takia kymmeniä–satoja µs.
- Hyväksytään 800–2200 µs pulssit (kuten JG-01).
- Kanava on kelvollinen, kun siltä on tullut hyväksytty pulssi alle 100 ms sitten. Kanavat arvioidaan **erikseen** kuten JG-01:ssä:
  - ohjauskanava puuttuu → ohjaukseksi 1500 µs
  - gain-kanava puuttuu → 1000 µs eli gyro pois päältä, ohjaus kulkee silti läpi
- Vastaanottimen gain = (gain_us − 1000) / 1000, rajattu 0…1.

### IMU (LSM6DS3TR-C)
- `CTRL1_XL = 0x78`: kiihtyvyys 833 Hz, ±4 g.
- `CTRL2_G = 0x78`: gyro 833 Hz, ±1000 °/s (35 m°/s/LSB). Aiempi ±250 °/s olisi saturoitunut driftissä.
- `CTRL3_C = 0x44`: BDU + automaattinen rekisteriosoitteen kasvatus.
- Luetaan 14 tavua yhdellä kertaa alkaen `OUT_TEMP_L` (0x20): lämpö, gyro xyz, kiihtyvyys xyz. Yksiköt muunnetaan JG-01:n yksiköiksi (°/s ja m/s²), jotta parametrit (esim. `acc_lat_multip`) toimivat samoin.
- Käynnistyksessä `calibrateAccel()`: jos auto on paikallaan (gyro < 2 °/s, kiihtyvyyden muutos < 0,1 m/s²), kiihtyvyyden lepoarvo tallennetaan sivukiihtyvyystermin nollakohdaksi. Muuten (3 s jälkeen) jatketaan ilman sitä. Vastaa JG-01:n `calibrateImu()`-funktiota.

### Säätöketju (`JG03Control::step`)
Sama järjestys ja kaavat kuin JG-01:n `controlTask`issa (`JG-01/src/rc_drift_gyro_01.ino`):

```mermaid
flowchart TD
    S["Ohjaus-PWM"] --> R["steer_in_reverse (EPA-keskikohdan ympäri)"]
    R --> SL["LPF steer_in_lp_hz"]
    SL --> N["Normalisointi EPA:lla -1…0…+1"]
    I["IMU gz, ax"] --> IF["LPF imu_r_filt_hz / imu_a12_filt_hz / imu_a3_filt_hz"]
    IF --> O["imu_orientation (0…7)"]
    O --> P["P: LPF gyro_lp_hz"]
    O --> D["D: derivaatta + LPF derivative_lp_hz"]
    N --> DD["Drift detector dd_min_steer, dd_min_yaw"]
    P --> DD
    DD --> PID["corr = (1 + drift/10 × dd_multiplier) × gain × vastaanottimen gain × (pid_p × P + pid_d × D)"]
    P --> PID
    D --> PID
    PID --> SP["steering_prio: jaetaan (1 + |dOhjaus/dt| / 2 × steering_prio)"]
    SP --> EX["Expo correction_exp (150 µs pysyy 150 µs:nä)"]
    EX --> S1["Span-prioriteetti 1: steer_prio_thr, steer_prio_str"]
    S1 --> S2["Span-prioriteetti 2: st_prio_2_th, st_prio_2_gain"]
    S2 --> AL["+ sivukiihtyvyys × acc_lat_multip (±50 µs)"]
    AL --> RM["Hidastus 1: huipun pito rollmaxcorr"]
    RM --> CL["Hidastus 2: LPF corr_lp_hz"]
    CL --> MD["Hidastus 3: muutos max. max_d_corr µs / kierros"]
    MD --> OUT["servo = ohjaus + corr"]
    SL --> OUT
    OUT --> EPA["Rajaus EPA low…high (ei EPA-tilassa)"]
    EPA --> OL["LPF steer_out_lp_hz"]
    OL --> SV["Servo (turvaraja 800–2200 µs)"]
```

Tärkeimmät parametrit:

| Ryhmä | Parametrit | Toiminta |
|---|---|---|
| Perus-gain | `gain` | Kerroin koko korjaukselle. Etumerkki kääntää gyron suunnan. 0 = gyro pois. Lisäksi kerrotaan vastaanottimen gain-kanavalla. |
| PID | `pid_p`, `pid_d` | µs per °/s ja µs per °/s² (suodatetusta yaw-nopeudesta ja sen derivaatasta). |
| Prioriteetti | `steering_prio` | Nopea ohjausliike pienentää korjausta. |
| | `steer_prio_thr`, `steer_prio_str` | Korjauksen osa, joka ylittää `thr` × EPA-alueen, pienennetään `str`-kertoimella. |
| | `st_prio_2_th`, `st_prio_2_gain` | Korjausta pienennetään lineaarisesti, kun ohjaus ylittää `th` (0…1) täyttä lukkoa kohti. |
| Expo | `correction_exp` | sign × \|corr\|^exp × 150 / 150^exp. 1 = lineaarinen. |
| Hidastukset | `rollmaxcorr` | Viimeisten N kierroksen suurin korjaus pidetään ja liu'utetaan takaisin (0 = pois). |
| | `corr_lp_hz` | Lopullisen korjauksen alipäästö (0 = ei suodatusta). |
| | `max_d_corr` | Korjauksen suurin muutos µs per 2,5 ms kierros. **0 jäädyttää korjauksen nollaan** (kuten JG-01). |
| Drift | `dd_min_steer`, `dd_min_yaw`, `dd_multiplier` | Kun auto kääntyy ohjausta vastaan, korjausta voimistetaan enintään (1 + `dd_multiplier`/10)-kertaiseksi. |
| Suodattimet | `gyro_lp_hz`, `derivative_lp_hz`, `steer_in_lp_hz`, `steer_out_lp_hz` | 1. kertaluvun alipäästöt (0 = ei suodatusta). |
| IMU | `imu_orientation`, `imu_r_filt_hz`, `imu_a12_filt_hz`, `imu_a3_filt_hz` | Asennussuunta (8 vaihtoehtoa). JG-01:ssä suodattimet olivat SCH16T-anturin omia, JG-03:ssa ne tehdään ohjelmallisesti samoilla rajataajuuksilla. |
| Sivukiihtyvyys | `acc_lat_multip` | µs per m/s², rajattu ±50 µs. Oletus 0 = pois. |
| Servo | `servo_hz` | 200/250/300/333/400 Hz, vaihtuu lennosta. |

Parametreja ei kopioida silmukassa, vaan `step()` lukee ne suoraan `jg01Params`-rakenteesta joka kierroksella. Siksi apista muutettu arvo vaikuttaa heti seuraavalla kierroksella, myös suodattimien rajataajuudet.

Ei siirretty (JG-01:ssäkään ei vaikuta säätöön): `gyro_avg`, `wobble_det_a`, `ReturnDamping`. Ei siirretty tarkoituksella: dual servo, lokitus, i.BUS ja profiilin vaihto RC-kanavalla (`receiver_input_mode`, `profile_switch_channel` tallentuvat, mutta JG-03:ssa on vain PWM-sisääntulot).

### EPA
- Normalisointi ja rajaus käyttävät arvoja `epa_low_us`, `epa_center_us`, `epa_high_us`. Jos arvot eivät ole järjestyksessä low < center < high (800–2200), käytetään varalla 1100/1500/1900.
- Kalibrointi apista (EPA-sivu): `enter_epa` laittaa EPA-tilan päälle (rajaus pois, ledi 5 Hz), `capture_epa` tallentaa suodatetun ohjausarvon kohtaan `low`/`center`/`high` RAM:iin, `save_epa` tallentaa profiiliin ja `exit_epa` palauttaa rajauksen. Kaasun pisteet (`t_low` jne.) hyväksytään, mutta niitä ei mitata, koska JG-03:ssa ei ole kaasusisääntuloa.

### Telemetria
Sarjaporttiin tulostetaan 200 ms välein CSV-rivi:
`time_ms,control_us,gain_us,rc_valid,ax_ms2,ay_ms2,az_ms2,gx_dps,gy_dps,gz_dps,yaw_rate_dps,temp_c,servo_us,corr_us,steer_norm,drift,loop_max_us`.
`rc_valid`: 1 = ohjaus OK, 2 = gain OK, 3 = molemmat. `loop_max_us` on pisin säätökierros edellisen rivin jälkeen: jos se on lähellä tai yli 2500, jokin (esim. IMU:n I2C) blokkaa. IMU-virheessä tulostetaan `IMU_READ_ERROR`. BLE-tapahtumat tulostetaan `BLE:`-alkuisina riveinä (debug, ks. luku 6.5).

---

## 6. BLE-rajapinta (`JG01Ble`)

### 6.1 GATT-palvelu
UUID:t ovat appin "sopimus", ja niiden on oltava täsmälleen samat kuin JG-01:ssä ja apissa (`JG-01/jasagyro_app/lib/main.dart`). **Älä muuta niitä.**

| Tunniste | UUID | Ominaisuudet | Käyttö |
|---|---|---|---|
| Palvelu | `7f2c0001-8f4d-4b6a-9b2a-0f5a6d7e0001` | | Asetuspalvelu, mainostetaan advertising-paketissa |
| RX | `7f2c0002-8f4d-4b6a-9b2a-0f5a6d7e0001` | Write, Write without response | Appi → laite: JSON-komento |
| TX | `7f2c0003-8f4d-4b6a-9b2a-0f5a6d7e0001` | Read, Notify | Laite → appi: JSON-vastaus |
| OTA control | `7f2c0004-8f4d-4b6a-9b2a-0f5a6d7e0001` | Write | Olemassa yhteensopivuuden vuoksi, ei käytössä |
| OTA data | `7f2c0005-8f4d-4b6a-9b2a-0f5a6d7e0001` | Write | Olemassa yhteensopivuuden vuoksi, ei käytössä |

- Mainostus: palvelun UUID advertising-paketissa, nimi scan response -paketissa. Appi suodattaa mobiilissa palvelun UUID:n perusteella.
- Mainostusväli 20–152,5 ms, mainostus jatkuu automaattisesti yhteyden katkettua.
- `Bluefruit.configUuid128Count(5)`: viidelle 128-bittiselle UUID:lle varataan paikat.

### 6.2 MTU ja paloittelu
- `Bluefruit.configPrphBandwidth(BANDWIDTH_MAX)` kutsutaan **ennen** `Bluefruit.begin()`-kutsua. Tällöin ATT MTU voi olla 247 (iOS neuvottelee tyypillisesti 185). Ilman tätä MTU on 23 ja yli 20 tavun vastaukset katkeavat, jolloin appi ei saa auth-vastausta.
- Vastaus ≤ 96 tavua lähetetään yhtenä notifikaationa.
- Pidempi vastaus paloitellaan JG-01:n tapaan 96 tavun osiin, 20 ms välein:
  ```json
  {"type":"chunk","seq":0,"last":false,"data":"...escapattu osa..."}
  ```
  Appi kokoaa osat ja tulkitsee kokonaisuuden, kun `last` on `true`.

### 6.3 Pyyntöjen käsittely (säikeistys)

```mermaid
sequenceDiagram
    participant App as Mobiiliappi
    participant SD as SoftDevice + BLE-task
    participant CB as Bluefruit Callback-task<br/>(onWrite → processRequest)
    participant MAIN as Arduino loop()

    App->>SD: Write RX {"cmd":"auth","password":"..."}
    SD-->>App: Write response (ATT)
    SD->>CB: write-tapahtuma
    CB->>CB: processRequest()
    CB->>SD: tx.notify({"ok":true,"cmd":"auth"})
    SD-->>App: Notify TX
    Note over MAIN: Ohjaussilmukka pyörii erikseen - BLE ei riipu siitä
```

- Komennot käsitellään **suoraan Bluefruitin callback-tehtävässä** (`onWrite` → `processRequest`), eivät `loop()`issa. Tämä on salasanakorjauksen ratkaiseva osa: aiemmin pyyntö vain merkittiin odottamaan, ja jos `loop()` ei ehtinyt tai jumitti, appi ei koskaan saanut vastausta ja kysyi salasanaa uudestaan.
- `JG01Ble::loop()` on nykyään tyhjä, ja se on jätetty paikalleen rajapinnan vuoksi.
- `onWrite` kopioi täsmälleen `len` tavua (BLE-data ei pääty nollamerkkiin).
- Huomio: parametreja voidaan nyt muuttaa callback-tehtävästä samalla kun ohjaussilmukka lukee niitä. Yksittäisten `float`/`int`-arvojen kirjoitus on käytännössä atominen, mutta profiilin vaihto (koko rakenteen korvaus) ei ole. Tämä on hyväksyttävää asetusten muokkauksessa, mutta kannattaa muistaa, jos säätö monimutkaistuu.

### 6.4 Autentikointi (sovellustason salasana)
Salasana on **sovellustason** (JSON-komento), ei BLE-paritus.

```mermaid
stateDiagram-v2
    [*] --> Mainostaa
    Mainostaa --> Yhdistetty_ei_auth: yhteys (authenticated = false)
    Yhdistetty_ei_auth --> Yhdistetty_auth: auth, salasana oikein
    Yhdistetty_ei_auth --> Yhdistetty_ei_auth: väärä salasana tai muu komento
    Yhdistetty_auth --> Yhdistetty_ei_auth: auth väärä
    Yhdistetty_auth --> Yhdistetty_auth: komennot käsitellään
    Yhdistetty_ei_auth --> Mainostaa: yhteys katkeaa
    Yhdistetty_auth --> Mainostaa: yhteys katkeaa (auth nollautuu)
```

- Pyyntö: `{"cmd":"auth","password":"12345678"}` (myös kenttä `pwd` hyväksytään).
- Vertailukohta: `device_pwd` trimmattuna. Jos se on tyhjä, käytetään `12345678`. (JG-01 on tyhjällä salasanalla avoin, JG-03 ei.)
- Onnistui: `{"ok":true,"cmd":"auth"}`. Väärä: `{"ok":false,"cmd":"auth","error":"invalid_password"}`.
- Ennen onnistunutta authia kaikki muut komennot (myös vanhat `get`/`set`) palauttavat `{"ok":false,"cmd":"<cmd>","error":"not_authenticated"}`.
- Appi odottaa vastausta, jonka `cmd` vastaa lähetettyä, 10 sekuntia. Jos vastausta ei tule, appi tulkitsee salasanan vääräksi.

### 6.5 Debug-loki
`bleLog()` tulostaa sarjaporttiin `BLE:`-rivejä: yhteys ja katkeaminen (syykoodi), TX:n CCCD-tila, saapunut kirjoitus, auth-vertailun tulos (vain pituudet, ei salasanaa) sekä jokaisen notifyn pituus, CCCD, MTU ja onnistuminen. Lokit voi poistaa, kun BLE on todettu vakaaksi.

---

## 7. Komentorajapinta (`JG01SettingsApi`)

Kaikki pyynnöt ja vastaukset ovat JSON-olioita. Vastauksessa on aina `ok` ja `cmd`.

| Komento | Toiminta JG-03:ssa |
|---|---|
| `auth` | Ks. 6.4 (käsitellään `JG01Ble`:ssä) |
| `get_info` | Versio `JG03-JG01-port`, BLE-nimi |
| `list_params` | Kaikki parametrit tyyppeineen ja arvoineen (paloiteltuna) |
| `get_param` / `set_param` | Yksittäinen parametri RAM:iin |
| `set_param_save` | Kuten `set_param` + tallennus aktiiviseen profiiliin |
| `set_params` | Useita arvoja kerralla (`"values":{...}`) |
| `save_params` | Tallentaa aktiivisen profiilin |
| `get_profiles`, `get_profileinfo` | Profiilit (4 kpl), aktiivinen, toissijainen ja vaihtokanava |
| `load_profile` | Vaihtaa aktiivisen profiilin ja lataa sen |
| `set_profile_name`, `set_profile_switch`, `copy_profile` | Profiilien hallinta |
| `get_logging`, `start_logging`, `stop_logging` | Tynkä: `running:false` (lokitus jätetty pois) |
| `enter_epa`, `exit_epa`, `get_epa`, `capture_epa`, `save_epa` | EPA-kalibrointi elävästä ohjaussignaalista (ks. luku 5, EPA) |
| `ota_*` | `ota_not_supported` |
| `dual_servo*` | `dual_servo_not_available_on_current_hardware` |
| `get` / `set` (legacy) | Vanha litteä asetusformaatti (`{"type":"settings",...}` / `{"type":"ack"}`) |
| muu | `unknown_cmd` / `missing_cmd` |

Tarkempi kuvaus JG-01:n protokollasta: `JG-01/docs/bluetooth_settings_api.md`.

---

## 8. Parametrit ja tallennus

### 8.1 Parametrit (`JG01ControlParams`)
- Nimet ovat samat kuin JG-01:ssä, koska appi käyttää niitä rajapintana.
- Tyypit: `float`-parametrit (esim. `gain`, `pid_p`, `pid_d`, `steering_prio`, `corr_lp_hz`), `int`-parametrit (esim. `gyro_lp_hz`, `imu_orientation`, `servo_hz`) ja merkkijonot (`device_ssid`, `device_pwd`).
- `jg01SetText()` jäsentää arvot ja tarkistaa rajat, esim.:
  - steering priority -arvot 0…1
  - `imu_orientation` 0…7
  - `receiver_input_mode` 0 tai 1
  - `servo_hz` ∈ {200, 250, 300, 333, 400}
  - `profile_switch_channel` 0 tai 4…16
- Oletusarvot ovat ne, joilla JG-01 oikeasti käynnistyy tyhjällä profiililla (JG-01:n `loadSettingsProfile_2()`), esim. `gain` 1.0, `pid_p` 5, `max_d_corr` 13, `corr_lp_hz` 60, `rollmaxcorr` 13.
- Lisäksi tallennetaan EPA-arvot, `steer_in_reverse` ja dual-servo-taulukot (9 pistettä). EPA ja käännöt luetaan profiilista erikseen, koska ne eivät ole `list_params`-parametreja.
- Huom: ennen säätöketjun siirtoa tallennetuissa profiileissa voi olla vanhat oletukset (esim. `gain` 0 tai `max_d_corr` 0.05), jotka nyt todella vaikuttavat säätöön.

### 8.2 Tallennus (`JG01SettingsStore`)
- LittleFS (`InternalFS`) sisäisessä flashissa.
- Profiilit: `/jg01_p0.txt` … `/jg01_p3.txt`, yksi `nimi=arvo`-rivi parametria kohden (`%`, rivinvaihto ja `=` escapataan).
- Tallennus poistaa vanhan tiedoston ja kirjoittaa uuden.
- Lataus aloittaa oletusarvoista, joten puuttuvat avaimet saavat oletusarvon.

```mermaid
flowchart LR
    APP["Appi: set_param_save / save_params"] --> RAM["JG01ControlParams (RAM)"]
    RAM -- "jg01SaveActive()" --> FS["LittleFS /jg01_pN.txt"]
    FS -- "jg01LoadActive() bootissa<br/>jg01SelectProfile()" --> RAM
    RAM -- "kaikki säätöparametrit" --> CTRL["Ohjaussilmukka"]
```

---

## 9. Tunnetut puutteet ja jatkokehitys

1. **Säätöketju on siirretty, mutta testaamatta raudalla.** Logiikka on käännetty ja ajettu PC:llä testisyötteillä, mutta ei vielä XIAO:lla. Gyron suunta (`gain`-etumerkki) ja `imu_orientation` on asetettava autoon asennuksen mukaan.
2. **`loop()`-jumi on korjattu (19.12.2026).** Syy oli IMU:n alustus: IMU:n käyttöjännitepinni P1.08 pitää asettaa high drive -tilaan (kuten Seeedin LSM6DS3-kirjastossa), muuten IMU ei käynnisty ja `Wire1` jää odottamaan ikuisesti (Wire-kirjastossa ei ole aikakatkaisua). Väliaikaiset debug-apuvälineet ovat vielä `setup()`issa: `SETUP n` -rivit, 10 s odotus sarjamonitorille ja vihreä ledi IMU-alustuksen ajan.
3. **Profiilien metatietoja ei tallenneta.** Aktiivinen profiili, profiilinimet, toissijainen profiili ja vaihtokanava ovat vain RAM:issa ja nollautuvat käynnistyksessä (`kActiveFile` on määritelty, mutta sitä ei käytetä). Profiilin vaihtoa RC-kanavalla ei ole toteutettu.
4. **Ei kaasusisääntuloa eikä i.BUSia.** Kaasun EPA-pisteitä ei mitata. `steer_in_reverse` toimii säädössä, mutta appi asettaa sen dual servo -sivulla, joka ei ole JG-03:ssa käytössä.
5. **OTA puuttuu.** Firmware päivitetään USB:n kautta (nrfutil / UF2).
6. **Rinnakkaisuus.** BLE-komennot muokkaavat parametreja eri tehtävästä kuin ohjaussilmukka (ks. 6.3). Profiilin vaihdon aikana säätö voi yhden kierroksen ajan nähdä oletusarvoja.
7. **Debug-lokit** (`BLE:`) ovat vielä koodissa.
8. **Tyhjä salasana** käyttäytyy eri tavalla kuin JG-01:ssä (ks. 6.4).

---

## 10. Testaus BLE:n kanssa ilman appia

nRF Connect (iOS/Android):
1. Yhdistä laitteeseen (nimi = `device_ssid`).
2. Laita notifyt päälle TX:lle `7f2c0003-…`.
3. Kirjoita RX:ään `7f2c0002-…` UTF-8-tekstinä `{"cmd":"auth","password":"12345678"}`.
4. TX:ään pitäisi tulla `{"ok":true,"cmd":"auth"}`.
5. Kokeile sen jälkeen esim. `{"cmd":"get_info"}`.

Kun GATT-rakennetta muutetaan, iOS saattaa käyttää välimuistissa olevaa vanhaa rakennetta. Unohda laite iPhonen Bluetooth-asetuksista tai käynnistä Bluetooth uudelleen.
