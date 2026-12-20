# Tyrinėjimo sistema iš naujo

Pagrįsta rankiniu roboto bandymu (2026-12-19). Algoritmas įgyvendintas
[`explore.py`](../../stages/ros2_ws/src/picarx_control/picarx_control/explore.py),
[`explorer_node.py`](../../stages/ros2_ws/src/picarx_control/picarx_control/explorer_node.py) ir
[`stepedge.py`](../../stages/ros2_ws/src/picarx_control/picarx_control/stepedge.py); išbandytas važiuojant
trumpomis (iki 10 žingsnių) serijomis. Dabartinė elgsena aprašyta 4 skyriuje, likę darbai 5 skyriuje.

## 1. Išmatuota

| Kas | Rezultatas |
|---|---|
| Pirmyn, greitis 15 | apie 11–12 cm/s |
| Atgal, greitis 15 | apie 15 cm/s |
| Pirmyn, vairas ±30°, 0,8 s | posūkis 14–15°, spindulys maždaug 0,35 m |
| Atgal, vairas ±30°, 0,8–0,9 s | posūkis 20–32°, spindulys maždaug 0,27 m |
| Vairas 0° | nukrypsta į kairę (pirmyn apie 4°/s), reikia maždaug +8…10° pataisos |
| Vairo ženklas | teigiamas = dešinėn |
| Lidaras | pasuktas 180°; poslinkio įvertis iš dviejų skenų, paklaida apie 1 cm |
| IMU ir lidaro posūkis | sutampa 0,3° tikslumu |
| Grindų jutikliai | ant tamsaus medžio 430–830; bibliotekos riba 500 per aukšta |
| Grindų jutiklių klaida | kartais grąžina `2571, 3085, 3599` (sugadintas skaitymas) |
| Ultragarsas | kartais -2; kitaip atitinka lidarą |
| Kamera | veikia, vaizdas tamsus ir melsvas |

Trijų taškų manevrais robotas apsisuko apie 150° maždaug 0,8 m pločio vietoje.

## 2. Kodėl senoji sistema užstringa

Pastebėta bandymo metu:
- **Slenkstis žemiau lidaro plokštumos.** Lidaras jo, tikėtina, nemato, o kamera mato.

Iš kodo ir konfigūracijos:
- `wheel_odometry_node` padėtį skaičiuoja iš komandų, todėl įstrigęs robotas „važiuoja toliau“.
- Nav2 naudoja DWB ir `Spin`, t. y. tikisi posūkio vietoje, o PiCar-X to negali.
- `cmd_vel_bridge_node` turi savo stabdymo ir atbulos eigos logiką, apie kurią planuotojas nežino.
- **Lidaro TF buvo veidrodinis.** Tyrinėjimo skriptas rašė `0 0 0.12 0 0 3.14159`, o pozicinė eilė yra
  `x y z yaw pitch roll`, todėl tai 180° *roll*, ne *yaw* (patikrinta robote `tf2_echo`/TF: yaw 0°, roll 180°).
  Nav2 kliūtis priekyje matė už roboto. Senesnių etapų TF posūkio išvis neturi. Teisinga: `--yaw 3.14159`.

## 3. Architektūra

1. **`base_node`**: vienintelis `Picarx` savininkas. Varikliai, vairas, ultragarsas, grindų jutikliai, IMU.
   Komandos galioja 0,5 s (watchdog). Gavęs SIGTERM ar SIGINT sustabdo variklius.
2. **`sllidar_node`**: `/scan`.
3. **Odometrija**: `lidar_odom_node` (ICP scan matching, `/scan_odom`) ir IMU posūkis per EKF.
4. **`slam_toolbox`**: žemėlapis.
5. **`explorer_node`**: sprendimai ir planavimas. Saugos sluoksniai tik du: `base_node` (avarinis
   stabdymas) ir planas. Trečio, savarankiškai manevruojančio sluoksnio nėra.

## 4. Algoritmas

Ciklas „sustok, pažiūrėk, pajudėk“ (be `drive:=true` mazgas tik planuoja):

```text
kartoti:
    sustoti ir palaukti 2,5 s
    nufotografuoti grindis; žemus kraštus, kurių lidaras nemato, įsiminti
    tikslai = frontier grupės (bent 8 langeliai), išskyrus juodąjį sąrašą
    draudžiamos kryptys = tos, kurias base_node dabar stabdytų pagal gyvą skeną
    jei ankstesnis kelias dar tinka iš tikros padėties: laikytis jo
    kitaip planuoti: lankai R = 0,34 m (išmatuota; vairui prašoma 0,45 m kampo) pirmyn ir atgal (iki 60 000 išplėtimų)
    jei kelio nėra: bandyti dar; po 3 kartų iš eilės baigti
    žingsnis = iki 24 cm kelio; atbulai stabdoma 4 cm anksčiau
    išmatuoti poslinkį pagal odometriją
    jei tikėtasi >5 cm, o išmatuota <2 cm:            # užstrigo
        įsiminti kliūtį priešais (atbulai: už) roboto ir atsitraukti
        po 3 kartų iš eilės: sustoti ir pranešti žmogui
    jei tikslas per 10 žingsnių nepriartėja: į juodąjį sąrašą
```

Kaina: atbula eiga 3 kartus brangesnė, baudžiamas krypties keitimas, ypač pirmu naujo plano judesiu.

**Žemi kraštai.** Jei kraštas priešais ir nukrypimas nuo statmenos krypties iki 35°, robotas važiuoja
į jį PWM 25 ir 28 cm už jo. Nuvažiavus mažiau nei 90 % kelio, kraštas laikomas kliūtimi.

**Saugos ribos:** priekis 0,28 m nuo lidaro, galas 0,25 m, ultragarsas 15 cm,
grindys: bet kuris rodmuo <200 (sugadinti skaitymai praleidžiami). Reakcija į tikrą kraštą
neišbandyta, todėl prie laiptų roboto neleisti.

## 5. Likę darbai

- Sukalibruoti kameros atstumą iki žemo krašto pagal rulete išmatuotus taškus.
- Išbandyti `explorer_node` slenksčio įveikimą važiuojant. Be rampos (lapo) robotas slenksčio
  neperlipo.
- Patikrinti kamerą prietemoje: vaizdas tada per tamsus kraštams atpažinti.
- Ilgesni bandymai kambaryje, stebint žmogui.
- Atminties kliūtis ir juodąjį sąrašą išsaugoti kartu su žemėlapiu (dabar dingsta baigus darbą).
