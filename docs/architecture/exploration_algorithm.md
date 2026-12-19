# Tyrinėjimo sistema iš naujo

Pagrįsta rankiniu roboto bandymu (2026-12-19). Algoritmas įgyvendintas
[`explore.py`](../../stages/ros2_ws/src/picarx_control/picarx_control/explore.py) ir
[`explorer_node.py`](../../stages/ros2_ws/src/picarx_control/picarx_control/explorer_node.py); išbandytas
planavimas ir užstrigimo atpažinimas su išjungtais varikliais. **Važiuojant dar neišbandytas.**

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

## 3. Nauja architektūra

1. **`base_node`**: vienintelis `Picarx` savininkas. Varikliai, vairas, ultragarsas, grindų jutikliai, IMU.
   Komandos galioja ribotą laiką (watchdog). Gavęs SIGTERM ar SIGINT sustabdo variklius.
2. **`sllidar_node`**: `/scan`.
3. **Odometrija**: lidaro scan matching (`rf2o_laser_odometry`) ir IMU posūkis per EKF.
   Komandomis skaičiuojamos odometrijos nebelieka.
4. **`slam_toolbox`**: žemėlapis.
5. **`explorer_node`**: sprendimai ir planavimas. Saugos taisyklės tik dvi: `base_node` (avarinis
   stabdymas) ir `explorer_node` (planas). Trečio, savarankiškai manevruojančio sluoksnio nėra.

## 4. Algoritmas

Ciklas „sustok, pažiūrėk, pajudėk“:

```text
kartoti:
    sustoti; palaukti 3 naujų skenų
    atnaujinti žemėlapį: lidaras + atminties kliūtys (žr. žemiau)
    tikslai = frontier grupės, pasiekiamos išplėstame (0,16 m) žemėlapyje
    jei tikslų nėra: baigti
    tikslas = mažiausia kaina (kelio ilgis + posūkių ir atbulos eigos bauda - frontier dydis)
    kelias = Hybrid A* su lankais (R = 0,35 m), pirmyn ir atgal
    jei kelio nėra: tikslą į juodąjį sąrašą; tęsti
    žingsnis = pirmi 15–25 cm kelio
    vykdyti, stebint: koridorių (±0,11 m), ultragarsą, grindis
    išmatuoti tikrą poslinkį scan matching
    jei tikėtasi >5 cm, o išmatuota <2 cm:            # užstrigo
        įrašyti atminties kliūtį priešais (atbulai: už) roboto
        atsitraukti tuo pačiu lanku 15 cm
        po 3 kartų iš eilės: sustoti ir pranešti žmogui
```

**Atminties kliūtys** yra tai, ko lidaras nemato: slenksčiai, laidai, žemi daiktai. Jos lieka
žemėlapyje visai sesijai ir saugomos kartu su juo.

**Saugos ribos:** priekis 0,28 m nuo lidaro, galas 0,25 m, ultragarsas 15 cm,
grindys: bet kuris rodmuo <200 (sugadintus skaitymus praleisti). Ribą 200 ir reakciją į tikrą
kraštą dar reikia patikrinti; kol nepatikrinta, prie laiptų roboto neleisti.

**Kamera:** pradžioje tik nuotrauka užstrigus, diagnostikai. Žemų kliūčių atpažinimas iš vaizdo
būtų kitas etapas.

## 5. Įgyvendinimo eilė

1. `base_node` su watchdog ir tvarkingu stabdymu.
2. Scan matching odometrija; patikrinti rankiniu važiavimu.
3. Vairo nuokrypio ir posūkio spindulio kalibravimas.
4. `explorer_node` su užstrigimo atpažinimu; pirma be variklių, tik planas.
5. Bandymas kambaryje, stebint žmogui.

Vietoj savo planuotojo galima Nav2 `SmacPlannerHybrid` su `RegulatedPurePursuit` (atbula eiga
įjungta, be `Spin`). Tada `explorer_node` lieka tik tikslų parinkimas ir užstrigimo atpažinimas.
