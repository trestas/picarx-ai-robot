# Stage 17 – Exploration mode

## Tikslas
Sukurti autonominio tyrinėjimo režimą, kuriame robotas naudoja SLAM, Nav2, EKF, wheel odometry, LiDAR ir exploration logiką aplinkos tyrinėjimui.

## Naudojami komponentai
- `slam_toolbox`
- `nav2_bringup`
- `robot_localization`
- `wheel_odometry_node`
- `cmd_vel_bridge_node`
- `exploration_node.py`
- `sllidar_node`

## Paleidimo failai
- `/home/arvydas/robot_runtime/scripts/start_exploration_mode.sh`
- `/home/arvydas/robot_runtime/scripts/stop_exploration_mode.sh`

## Pagrindinis exploration failas
- `/home/arvydas/picarx-ai-robot/stages/17_exploration/src/exploration_node.py`

## Įėjimai
- `/map`
- `/scan`
- `/odometry/filtered`

## Išėjimai
- `/navigate_to_pose` goals
- `/cmd_vel_nav`
- `/cmd_drive`

## TF grandinė
- `map -> odom`
- `odom -> base_link`
- `base_link -> laser`

## Pasiekta
- Exploration režimas paleidžiamas viena komanda.
- Exploration režimas stabdomas viena komanda.
- Veikia SLAM mapping režimas.
- Veikia Nav2 navigacijos stack.
- Veikia EKF lokalizacijos grandis.
- Veikia wheel odometry.
- Veikia cmd_vel bridge.
- Sukurtas frontier/corridor exploration algoritmas.
- Pridėtas LiDAR pagrįstas krypties pasirinkimas, kai nėra tinkamo frontier/corridor goal.
- Pridėtas blacklist mechanizmas nepavykusiems tikslams.
- Pridėtas visited goals mechanizmas, kad robotas negrįžtų į neseniai tyrinėtas vietas.
- Pridėtas heading lock principas krypties išlaikymui.
- Išspręsta dubliuoto EKF paleidimo problema.

## Pastabos
- Robotas jau gali autonomiškai tyrinėti aplinką, tačiau judėjimo taktika dar nėra galutinė.
- Reikia toliau gerinti koridorių tyrinėjimą, įėjimų į kambarius aptikimą ir vairo stabilumą.
- Exploration režimas yra bazė tolimesniam aukštesnio lygio navigacijos elgesiui.

## Išvada
Stage 17 užbaigtas sėkmingai. Sukurtas veikiantis autonominio tyrinėjimo režimas su SLAM, Nav2, EKF, LiDAR ir exploration node.
