# Tyrinėjimo sistema

Aprašyta dabartinė elgsena (2026-12-24). Kodas:
[`explore.py`](../../stages/ros2_ws/src/picarx_control/picarx_control/explore.py) (sprendimai ir planavimas),
[`explorer_node.py`](../../stages/ros2_ws/src/picarx_control/picarx_control/explorer_node.py) (ROS mazgas),
[`stepedge.py`](../../stages/ros2_ws/src/picarx_control/picarx_control/stepedge.py) (slenksčiai kameroje),
[`motion.py`](../../stages/ros2_ws/src/picarx_control/picarx_control/motion.py) ir
[`base_node.py`](../../stages/ros2_ws/src/picarx_control/picarx_control/base_node.py) (važiavimas ir sauga).

## 1. Paleidimas ir stabdymas

Robote:

```bash
~/robot_runtime/scripts/start_explorer_mapping.sh     # jutikliai, odometrija, SLAM, base_node
. ~/robot_runtime/manual/env.sh
ros2 run picarx_control explorer_node --ros-args -p drive:=true -p max_steps:=100
~/robot_runtime/scripts/save_explorer_map.sh pavadinimas
~/robot_runtime/scripts/stop_explorer_mapping.sh
```

Be `drive:=true` mazgas tik planuoja ir robotas nejuda. Tik tyrinėjimui sustabdyti:
`pkill -TERM -f 'lib/picarx_control/[e]xplorer_node'`.

| `explorer_node` parametras | Numatyta | Reikšmė |
|---|---|---|
| `drive` | `false` | leisti važiuoti |
| `max_steps` | 5 | po tiek žingsnių baigti |
| `camera` | `true` | ieškoti slenksčių |
| `climb` | `true` | mėginti juos perlipti (`false`: tik apvažiuoti) |
| `turn_deg` | 0 | tik pasisukti tiek laipsnių (+ kairėn, trumpesne puse) ir baigti; tikslumas 25° |
| `turn_tolerance_deg` | 25 | `turn_deg` tikslumas; mažesnis – paskutiniai žingsniai perpus trumpesni (programėlė naudoja 7) |
| `goal_x`, `goal_y` | nėra | važiuoti į žemėlapio tašką, o ne tyrinėti; važiuojant tašką galima pakeisti per `/explorer/goal` (`geometry_msgs/Point`) |
| `max_step` | 0.48 | ilgiausias žingsnis tiesiai, 0,12–0,60 m; važiuojant keičiamas per `/explorer/max_step` (`std_msgs/Float32`) |
| `debug_image` | tuščia | kur įrašyti žemėlapio su planu paveikslą |

## 2. Architektūra

1. **`base_node`**: vienintelis `Picarx` savininkas: varikliai, vairas, ultragarsas, grindų jutikliai, IMU.
   Komanda galioja 0,5 s. Gavęs SIGTERM ar SIGINT sustabdo variklius.
2. **`sllidar_node`**: `/scan`. Lidaras pasuktas 180° (TF `--yaw 3.14159`).
3. **Odometrija**: `lidar_odom_node` (ICP) ir IMU posūkis per EKF. Ratų komandos padėčiai nenaudojamos.
4. **`slam_toolbox`**: žemėlapis.
5. **`explorer_node`**: sprendimai. Saugos sluoksniai tik du: `base_node` ir planas.

## 3. Ciklas „sustok, pažiūrėk, pajudėk“

```text
kartoti:
    palaukti 2,5 s (žemėlapis atsinaujina)
    nufotografuoti grindis; žemus kraštus, kurių lidaras nemato, įsiminti
    jei derinamasi prie slenksčio: kitas derinimosi žingsnis (4 skyrius)
    tikslai = neištirtos ribos (bent 8 langeliai), išskyrus juodąjį sąrašą
    draudžiamos kryptys = tos, kurias base_node dabar stabdytų
    jei ankstesnis kelias dar tinka iš tikros padėties: laikytis jo, kitaip planuoti
    važiuoti vieną žingsnį ir išmatuoti poslinkį
```

**Planavimas.** Paieška lankais (R = 0,34 m, vairui prašoma 0,45 m) ir tiesėmis po 12 cm,
pirmyn ir atgal. Kryptį rodo atstumų iki tikslų laukas, apeinantis sienas. Riba 60 000
išplėtimų, po nesėkmės 250 000. Kaina: atbula eiga 3 kartus brangesnė, arčiau kaip 20 cm
nuo sienos 1,6 karto brangiau, baudžiamas krypties keitimas.

**Žingsnis.** Paprastai iki 24 cm; tiesiai pirmyn, kai priekyje erdvu, iki 48 cm.
Stabdoma 4 cm anksčiau, nes robotas nurieda.

**Kai nesiseka:**

| Atvejis | Elgsena |
|---|---|
| Nuvažiuota mažiau nei 60 % | 4 žingsniai su didesne galia (kilimas, nelygumas) |
| Nuvažiuota mažiau nei 2 cm | užstrigo; pakartojus kliūtis įsimenama ir atsitraukiama; po 3 kartų sustojama |
| `base_node` sustabdė antrą kartą toje pačioje vietoje | vieta vengiama 8 žingsnius |
| Kelio nėra | pamirštamos laikinos (antrą kartą ir artimos) kliūtys; jei už nugaros erdvu, pavažiuojama atgal; po 3 kartų baigiama |
| Tikslas per 10 žingsnių nepriartėja | į juodąjį sąrašą |

## 4. Slenksčiai

**Atpažinimas.** Kameros kadre ieškoma ilgų skersinių linijų, kurių pusės skiriasi šviesumu arba
spalva. Atmetama tai, ką paaiškina lidaras. Atstumas skaičiuojamas iki 0,75 m, laikant, kad
kamera pakreipta 2,6° žemyn ir pasvirusi 3° (`CAMERA_PITCH`, `CAMERA_ROLL`). Paklaida apie 5 cm.
Pasvirimo nepaisant kampo paklaida buvo 15–20°. **Pajudinus kamerą reikia kalibruoti iš naujo.**

**Derinimasis.** Jei kraštas priešais, robotas jo laikosi, kol perlips arba atsisakys:

1. Suplanuoja kelią pirmyn ir atgal į vietą 35–55 cm prieš kraštą (šoninė paklaida iki 6 cm,
   kampo iki 10°), neprivažiuodamas arčiau, nei reikia.
2. Atsidūręs vietoje lipa tiesiai: variklių galia 55 %, iki 36 cm už krašto.
3. Nuvažiavus bent 82 % kelio, laikoma, kad perlipta.
4. Jei per 14 žingsnių neišsilygina arba nėra kelio, kraštas tampa kliūtimi ir apvažiuojamas.

Su 25 % galia robotas slenksčio neįveikė, su 40 % perlipo tik priekiniai ratai.

## 5. Sauga

`base_node` neleidžia judesio, kai:

- priekyje kliūtis arčiau 0,28 m (atgal: 0,25 m) nuo roboto centro;
- ultragarsas du kartus iš eilės rodo mažiau nei 15 cm (vienas trumpas aidas dažniausiai yra trikdys);
- grindų jutiklis rodo mažiau nei 150, t. y. 75 % kalibruotos ribos (sugadinti skaitymai `2571, 3085, 3599`
  praleidžiami). 170–200 rodo slenkstis prie pat jutiklio, todėl jis nestabdo. Atbulomis nuo krašto
  leidžiama trauktis iki 3 s;
- skenas senesnis nei 0,4 s.

**Reakcija į tikrą grindų kraštą neišbandyta, todėl prie laiptų roboto neleisti.** Atbulomis
grindų niekas nestebi. Lipdamas robotas važiuoja greičiau ir nurieda toliau.

## 6. Išmatuota

| Kas | Rezultatas |
|---|---|
| Greitis, variklių galia 15 % | pirmyn iki 12 cm/s, atgal apie 15 cm/s |
| Posūkio spindulys | 0,34 m į abi puses |
| Vairo vidurys (`trim_deg`) | 4,5°; teigiamas = dešinėn |
| 1 m tiesiai | nukrypsta iki ~10°, bandymai svyruoja ±4° |
| Grindų jutikliai ant tamsaus medžio | 430–830 |

Vairo vidurį tikrina `robot_runtime/manual/straight_test.py`. Jei nuokrypis staiga didelis
(dešimtys laipsnių), tikrinti vairo mechaniką: buvo prasisukusi servo svirtis. Prieš matavimą
nesukti ratų iki ribų, nes dėl laisvumo jie negrįžta tiksliai į vidurį.

## 7. Paskutinis bandymas (2026-12-24, 100 žingsnių)

Įvykdyta 100 iš 100, užstrigimų ir klaidų nebuvo, `base_node` stabdė 7 kartus. Perlipti du
slenksčiai; vienas, prie kurio robotas atsidūrė per arti ir 66° kampu, apvažiuotas.

## 8. Likę darbai

- Patikrinti slenksčių atpažinimą prietemoje.
- Išbandyti reakciją į grindų kraštą.
- Kliūčių atmintį ir juodąjį sąrašą išsaugoti su žemėlapiu (dabar dingsta baigus darbą).
- Tęsti tyrinėjimą nuo įrašyto žemėlapio.
- Vienas paleidimo scenarijus su `explorer_node`.

## Važiavimas į tikslą: mokymasis (`tracking.py`)

- **Kelio laikymasis.** Važiuodamas robotas 10 kartų per sekundę vairuoja į kelio tašką 25 cm priekyje.
- **Važiavimo modelis** (`~/robot_runtime/driving.json`): kiek traukia į šoną ir kiek nurieda sustabdžius;
  po kiekvieno žingsnio pataisoma penktadaliu išmatuoto skirtumo.
- **Pažįstamos grindys** (`<žemėlapis>.known`): kur sėkmingai važiuota be papildomos galios. Ten robotas
  nefotografuoja ir pratęsia kelią nesustojęs. Užstrigus, suveikus saugikliui ar lipant ta vieta (30 cm) pamirštama.
- Tyrinėjant sustojama kaip anksčiau: ten reikia palaukti, kol atsinaujins žemėlapis.
- **Tolimi tikslai.** Ieškant kelio įvertinama ir tai, kiek dar reikia pasisukti, todėl paieška apie 20 kartų greitesnė.
- **Žemas kraštas.** Jei jį apvažiuoti kainuoja iki 1 m ilgesnio kelio, robotas apvažiuoja iš karto, o ne lygiuojasi.
- **Nauji daiktai.** Ką lidaras mato arčiau nei 1,5 m, bet žemėlapyje nėra, planuojant laikoma kliūtimi;
  kelias arti kliūčių (16 cm) laikomas dvigubai brangesniu.
