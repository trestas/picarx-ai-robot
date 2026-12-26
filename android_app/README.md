# PiCar-X valdymo programėlė (Android)

Dvi dalys:

- **Robote** – `app_server_node` (paketas `picarx_control`): HTTP serveris, 8090 prievadas. Jis verčia programėlės komandas į ROS.
- **Telefone ar planšetėje** – ši programėlė, Android 8 arba naujesnė.

## 1. Roboto paruošimas (vieną kartą)

Į robotą nukopijuokite `stages/ros2_ws/src/picarx_control` (į `~/ros2_ws/src/`) ir `robot_runtime/scripts` (į `~/robot_runtime/`). Tada robote:

```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select picarx_control
~/robot_runtime/scripts/install_app_server.sh
```

Scenarijus paleidžia serverį, nustato, kad jis startuotų įjungus robotą, ir parodo **adresą** bei **prieigos raktą**. Raktas laikomas robote, `~/robot_runtime/app_key`. Jei norite naujo, ištrinkite šį failą ir paleiskite scenarijų dar kartą.

Išjungti: `systemctl --user disable --now picarx-app`. Pranešimai: `journalctl --user -u picarx-app`.

## 2. Programėlės surinkimas ir įdiegimas

```powershell
cd android_app
.\gradlew.bat assembleRelease
adb install -r app\build\outputs\apk\release\app-release.apk
```

Pirmą kartą įveskite roboto adresą (arba spauskite „Rasti robotą tinkle“) ir prieigos raktą.

## 3. Naudojimas

| Ką norite padaryti | Kur |
|---|---|
| Įjungti lidarą, variklius ir žemėlapio kūrimą | „Valdymas“ → „Įjungti roboto sistemą“ (iki 1 min.) |
| Važiuoti pačiam | laikykite nuspaudę rodyklę; atleidus robotas sustoja |
| Greičiau, lėčiau | 10–50 cm/s, tik važiuojant rankiniu būdu; greičiau nei 30 cm/s važiuoja tik kai priekyje laisva bent 65 cm, arčiau kliūties pats pristabdo. Prie laiptų ir kraštų važiuokite lėtai |
| Pakeisti didžiausią ratų posūkio kampą | „Valdymas“, po rodyklėmis: 10–25° į abi puses, robotui stovint. Įsimenama robote, pagal jį robotas planuoja ir savo kelią |
| Pasisukti N laipsnių | 10–180°, kairėn arba dešinėn, maždaug 7° tikslumu |
| Įjungti robotą | robotas pats įjungia sistemą ir stovėdamas ieško savo vietos: pirma paskutiniame naudotame žemėlapyje, tada kituose; neradęs pradeda naują |
| Žemėlapio pataisymai | važiuodamas pagal išsaugotą žemėlapį robotas jį taiso ir sustojęs įsimena; stovint, pakėlus ar pernešant žemėlapis nesikeičia, o pastatytas robotas savo vietos ieško iš naujo; pirmasis variantas lieka kaip „<pavadinimas>_pradinis“ |
| Patikrinti akumuliatorių | palieskite baterijos rodmenį viršuje arba „Jutikliai“ → „Patikrinti akumuliatorių“. Robotas turi stovėti: apie 10 s tik matuojama įtampa, ratai nesisuka |
| Kalibruoti | „Jutikliai“ → „Kalibruoti kamerą ir jutiklius“: kamera, ratų kryptis ir galia, grindų jutikliai, ultragarsas, IMU |
| Nurodyti tikslą | palieskite žemėlapį – **robotas iškart važiuos ten** |
| Pakeisti tikslą | palieskite kitą vietą, stabdyti nereikia: robotas pasuks baigęs dabartinį trumpą žingsnį |
| Važiuoti greičiau ir tiesiau | robotas mokosi pats: įsimena, kaip jį traukia į šoną ir kiek nurieda, o ten, kur žemėlapyje jau sėkmingai važiavo, kitą kartą važiuoja nesustodamas. Naujose vietose sustoja nufotografuoti grindų. Kur užstrigo ar sustabdė saugiklis, vėl važiuoja atsargiai |
| Tęsti kelią po „SUSTOTI“ | „Tęsti kelią į tikslą“ |
| Pakeisti žingsnio ilgį | „Trumpiau“, „Ilgiau“: ilgiausias žingsnis 12–60 cm, galima keisti ir važiuojant; prie kliūčių, posūkiuose ir atbulomis žingsniai lieka trumpi |
| Sukurti naują žemėlapį | „Sukurti naują žemėlapį“: robotas pradeda tuščią žemėlapį ir pats tyrinėja; baigus išsaugokite skiltyje „Žemėlapiai“ |
| Tyrinėti | „Tyrinėti ir braižyti žemėlapį“, pasirinkus žingsnių skaičių |
| Kalbėti su robotu (lietuviškai, atpažįstama pačiame robote) | „Balsas“: įjungti klausymą; matomas atpažintas tekstas, galima įrašyti, ką robotas pasakytų. Atpažintos komandos kol kas nevykdomos |
| Įjungti ar išjungti roboto sistemą, perkrauti robotą | „Sistema“; perkrovimui vieną kartą robote paleiskite `allow_app_reboot.sh` |
| Sustabdyti | raudonas mygtukas, matomas visose skiltyse |
| Išsaugoti, naudoti, atsisiųsti, nusiųsti žemėlapį | „Žemėlapiai“; failas – `.zip` |
| Ištrinti seną žemėlapį | „Žemėlapiai“ → šiukšliadėžė prie žemėlapio; ištrinama visam laikui, todėl pirma paklausiama. Šiuo metu naudojamo ištrinti negalima |
| Pataisyti roboto vietą išsaugotame žemėlapyje | „Valdymas“ → žmogeliuko mygtukas ant žemėlapio |
| Vaizdas, nuotraukos, kameros kryptis | „Kamera“; nuotraukos – galerijos aplanke „PiCarX“ |

## 4. Ką svarbu žinoti

- `base_node` saugikliai galioja visada: prie kliūties, krašto ar be lidaro duomenų robotas nevažiuos, kad ir ką spaustumėte.
- Dingus ryšiui, rankiniu būdu valdomas robotas sustoja per 0,4–0,9 s. **Pats važiuojantis robotas (tikslas, tyrinėjimas, posūkis) dingus ryšiui važiuoja toliau**, tad būkite šalia.
- Kol robotas važiuoja pats, kamera užimta slenksčiams ieškoti, todėl rodomas paskutinis jo kadras.
- Pakeitus aktyvų žemėlapį ar išjungus sistemą, neišsaugotas žemėlapis dingsta.
- Ryšys nešifruotas (HTTP), apsaugotas tik raktu. Naudokite jį namų tinkle. Iš kitur junkitės per VPN (pvz., „Tailscale“), o 8090 prievado internete neatverkite.
