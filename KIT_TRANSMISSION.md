# Kit de transmission — Unitree Go2 + D1 « lidar_dog »

**État décrit : décembre 2025 (prototype fonctionnel, stack edge YOLO + patrouille + pick).**  
Ce document décrit **ce qui existe**, pas la roadmap. Les README d’entrée (`README.md`, `ros2_ws/README.md`) pointent ici pour le détail ; **ce fichier fait foi** sur l’architecture et les ports.

---

## Informations prioritaires (lire en premier)

1. **Deux workspaces, deux machines, deux ROS**  
   - **PC** : `~/Documents/ECE/lidar_dog` → GUI Qt + `ros2_ws` (**ROS 2 Jazzy**).  
   - **Jetson (sur le chien)** : `~/pfe_ws` (**ROS 2 Foxy**).  
   Le DDS Jazzy↔Foxy est **peu fiable** : presque tout le lien PC↔Jetson passe par **UDP JSON**, pas par les topics ROS transverses.

2. **Réseau nominal = hotspot Jetson `go2_wifi`**  
   - Jetson : `10.42.0.1`  
   - PC (exemple) : `10.42.0.199` (DHCP ; doit matcher `cyclonedds_wifi_host.xml` + `pc_ip` / `status_host` / `ROBOT_IP`).  
   Ethernet `192.168.123.18` (Jetson eth0) sert surtout au lidar Hesai et au debug SSH, **pas** au mode terrain nominal.

3. **Ordre de démarrage**  
   1. Chien ON, hotspot OK, `ping 10.42.0.1`  
   2. Jetson : `ros2 launch go2_bringup robot.launch.py`  
   3. PC : `source ~/Documents/ECE/lidar_dog/setup.zsh` → `ros2 launch go2_perception perception.launch.py`  
   4. GUI `lidar_viewer` (écoute odom/obstacles, envoi path + heartbeat + estop)

4. **Pick = machine à états distribuée**  
   Host `pick_trigger` décide (validate / fire / verify / CSV).  
   Jetson `approach_pick` + `d1_sequence_v2` exécutent (approche, grab, raise panier, recul, deposit, HOME).  
   Coordination via UDP `:5010` (commandes) et `:5011` (status).

5. **Arrêt d’urgence**  
   GUI → UDP `estop` `:5006` + teleop `:5015` + pick `:5010` → **StandDown** + reset bras + figé.  
   Watchdog Jetson : plus de **heartbeat** GUI ~3 s → même ESTOP.  
   Rebuild GUI obligatoire pour le heartbeat.

---

## Présentation synthétique

| | |
|--|--|
| **Problème** | Ramasser des déchets au sol avec un Unitree Go2 équipé d’un bras D1, en patrouillant une zone, sans opérateur en boucle fermée. |
| **Solution livrée** | Prototype : patrouille lawnmower (GUI) + frein obstacles lidar + détection TACO (YOLO TensorRT sur Jetson) + approche latérale + séquence bras grab/deposit + vérif post-grab + journal CSV. |
| **Périmètre réel** | Démo indoor / labo sur hotspot ; classes TACO ; pas de cartographie SLAM temps réel pour la nav ; pas de GPS ; pas de flotte ; bras scripté (pas de IK vision servo continue). |
| **Hors périmètre** | Production outdoor robuste, certification sécurité, UI multi-opérateur, entraînement modèle end-to-end, sync git unique PC↔Jetson. |

---

## Architecture — qui parle à qui

```
┌──────────────────────────── PC (Jazzy) ────────────────────────────┐
│  lidar_viewer (Qt)                                                 │
│    ← UDP :5005 odom / cmd_vel mirror                               │
│    ← UDP :5012/5013 obstacles + tracks GUI                         │
│    → UDP :5006 path + heartbeat + estop                            │
│    → UDP :5015 teleop zero (estop)                                 │
│                                                                    │
│  go2_perception                                                    │
│    perception_node  ← UDP :5007 preview + :5016 dets (edge)        │
│    pick_trigger     → UDP :5010 pick / verify_result               │
│                     ← UDP :5011 status / odom_pose / patrol        │
│    obstacles_udp    ← UDP :5012                                    │
│    cmd_vel_udp      ← :5014  → Jetson :5015                        │
│    collections.csv  ← pick_trigger                                 │
└───────────────────────────────┬────────────────────────────────────┘
                                │ Wi‑Fi hotspot 10.42.0.x
┌───────────────────────────────▼────────────────────────────────────┐
│  Jetson Orin (Foxy) — pfe_ws                                       │
│    edge_vision      D435i → TRT YOLO 960 → dets :5016 + preview    │
│    obstacle_node    Hesai /lidar_points → clusters + UDP :5012/13  │
│    path_follower    UDP path :5006 → sport Move ; pick_busy hold   │
│    approach_pick    UDP :5010 → approach + spawn d1_sequence_v2    │
│    d1 serve/bridge  bras D1                                        │
│    hesai_ros_driver eth0 192.168.123.20 ↔ .18                      │
└────────────────────────────────────────────────────────────────────┘
```

**Règle d’or** : ne pas compter sur un topic ROS publié sur le Jetson pour être consommé tel quel sur le PC (et inversement). Tout flux critique a un **miroir UDP**.

### Table des ports UDP (état actuel)

| Port | Sens | Payload | Producteur → conso |
|------|------|---------|-------------------|
| 5005 | Jetson → PC | odom / cmd_vel mirror / GUI | path_follower, approach_pick → lidar_viewer |
| 5006 | PC → Jetson | path, heartbeat, estop | lidar_viewer → path_follower |
| 5007 | Jetson → PC | JPEG preview (chunks) | edge_vision → perception_node |
| 5008/5009 | (legacy) | depth | camera_bridge (souvent off) |
| 5010 | PC → Jetson | pick / verify_result / estop / validate_* | pick_trigger → approach_pick |
| 5011 | Jetson → PC | pick_status, odom_pose, patrol_active | approach_pick / path_follower → pick_trigger |
| 5012 | Jetson → PC | obstacles JSON | obstacle_node → obstacles_udp (+ Foxglove) |
| 5013 | Jetson → PC | obstacles UI + tracks | obstacle_node / pick_trigger → lidar_viewer |
| 5014 | Jetson → PC | cmd_vel ROS mirror | path_follower → cmd_vel_udp |
| 5015 | PC → Jetson | teleop Twist JSON | cmd_vel_udp / GUI estop → path_follower |
| 5016 | Jetson → PC | détections 3D (G2DT) | edge_vision → perception_node |

---

## Modules un par un

### A. PC — `lidar_dog/` (GUI Qt 6)

| Fichier | Rôle |
|---------|------|
| `MainWindow.*` | Zone, path, Connected/Patrouille/PickUp, Collectes CSV, ESTOP, heartbeat |
| `MapView.*` | Affichage zone / path / robot / obstacles / détections |
| `RobotLink.*` | Réception UDP JSON (odom, obstacles, tracks, collections, state) |
| `PathPublisher.*` | Envoi path / estop / heartbeat UDP |
| `PatrolPath.*` | Génération lawnmower |
| `collections.csv` | Journal collectes (success/failed) à la racine du repo |

**Intègre avec** : Jetson path_follower (5006/5005), obstacles (5012/5013), pick_trigger (tracks/collections via 5013).

### B. PC — `ros2_ws/src/go2_perception`

| Module | Rôle |
|--------|------|
| `perception_node.py` | Mode **edge** : écoute preview + dets UDP, republie image/markers ; YOLO local **off** |
| `pick_trigger.py` | Tracker 3 s, stop-to-validate, auto-pick, verify post-grab, CSV, blacklist fails |
| `detection_tracker.py` | Association détections → tracks (odom) |
| `collection_logger.py` | Append CSV + payload GUI |
| `obstacles_udp.py` | UDP obstacles → topics `/go2/obstacle_*` |
| `cmd_vel_udp.py` | Miroir cmd_vel + teleop vers Jetson |
| `udp_jpeg.py` | Réassemblage JPEG chunked + magic dets |

**Launch** : `perception.launch.py` (`edge_mode:=True`, `ROBOT_IP=10.42.0.1`).

### C. Jetson — `pfe_ws/src/go2_bringup`

Point d’entrée unique : `robot.launch.py` (flags `ENABLE_*`).  
Configure CycloneDDS eth0, Hesai, edge vision, obstacles, patrol, pick, D1.

### D. Jetson — `go2_camera_bridge`

| Module | Rôle |
|--------|------|
| `edge_vision.py` | Capture RealSense + YOLO (TRT si engine) + profondeur → XYZ + UDP |
| `trt_yolo.py` | Runner TensorRT FP16 (libcudart, pas pycuda) |
| `camera_bridge.py` | Legacy full stream (désactivé si edge on) |

Modèle : `~/pfe_ws/models/taco_yolov8s_fp16.engine` (+ `.pt` / `names.json`).

### E. Jetson — `go2_obstacles`

`obstacle_node.py` : PointCloud2 Hesai → grille/clusters XY, corridor avant, UDP 5012/5013.  
Strides pour CPU Jetson.

### F. Jetson — `go2_patrol_control`

`path_follower.py` : suit path UDP, frein/évitement obstacles, hold si `/go2/pick_busy`, ESTOP StandDown + watchdog PC, teleop 5015.

### G. Jetson — `go2_pick`

`approach_pick.py` : reçoit pick, approche latérale (objet à droite du chien), spawn `d1_sequence_v2`, verify backoff 1.5 m, retry avec HOME, side clearance parking, ESTOP → reset bras.

### H. Jetson — `arm/` + `d1_arm`

| Artefact | Rôle |
|----------|------|
| `d1 serve` + `d1_bridge.py` | Pilotage joints D1 |
| `d1_sequence_v2.py` | Phases `full` / `grab` / `deposit` / `--home` ; grab finit par raise_over_basket |

### I. Jetson — Hesai

`hesai_ros_driver` + TF `base_link`→`hesai_xt16`. Lidar sur **réseau robot** `192.168.123.20` ↔ Jetson `.18`.

---

## Boucles métier (état réel)

### Patrouille
1. GUI : zone 4 coins → path magenta → **Envoyer le chemin** (frame `robot_start`).  
2. `path_follower` suit en odom, freine/esquive obstacles.  
3. Heartbeat GUI ~4 Hz armé après 1er heartbeat → perte lien 3 s → ESTOP.

### Détection + validate + pick
1. `edge_vision` détecte → UDP dets → `perception_node` → `/go2/detections`.  
2. `pick_trigger` : track visible → `validate_hold` (stop patrouille) → confirm ≥ 3 s → UDP pick.  
3. `approach_pick` : park latéral (`reach_y≈-0.45`) ; refuse si créneau latéral bloqué (`side_clearance` 0.75 m) → patrouille autre sens.  
4. **Grab** (`d1_sequence_v2 --phase grab`) : StandDown → pince → remonte → stand → **raise_over_basket**.  
5. Recul 1.5 m → host **verify** (objet encore visible ?).  
   - Disparu → `--phase deposit` (panier + HOME) → CSV `success`.  
   - Encore là → HOME bras → 2ᵉ approche/grab.  
   - Échec 2 essais → CSV `failed` + **blacklist** pose/track → plus de retentative sur ce déchet.

### ESTOP
Stop Move + **StandDown** + reset bras HOME + latch (plus de Move jusqu’à nouveau path / stand).

---

## Prise en main — installer / configurer / lancer

### Prérequis matériels
- Unitree Go2 + bras D1 + RealSense D435i (tête) + Hesai PandarXT-16  
- Jetson Orin (NX) sur le chien, batterie OK  
- PC Linux (dev actuel : Ubuntu + ROS Jazzy + Qt 6)  
- Lien Wi‑Fi stable (hotspot Jetson recommandé pour la démo)

### Prérequis logiciels

**PC**
- ROS 2 **Jazzy**, `rmw_cyclonedds_cpp`  
- Qt 6 (Widgets, Network) — build `lidar_viewer`  
- Python venv `ros2_ws/.venv_perception` (perception ; YOLO local optionnel)  
- `colcon`, packages vision/tf selon `package.xml`

**Jetson**
- ROS 2 **Foxy**, CycloneDDS custom (`~/cyclonedds_ws`, **pas** `/usr/local/lib` en premier dans `LD_LIBRARY_PATH`)  
- TensorRT 8.x + engine `taco_yolov8s_fp16.engine`  
- Driver Hesai, Unitree SDK / sport API, stack D1 (`d1` serve)

### Config IP (checklist)

| Fichier | Clé | Valeur hotspot type |
|---------|-----|---------------------|
| `ros2_ws/cyclonedds_wifi_host.xml` | interface PC | IP PC `10.42.0.x` |
| `perception.launch.py` | `ROBOT_IP` | `10.42.0.1` |
| Jetson `robot.launch.py` | `pc_ip`, `status_host`, `gui_host` | IP PC |
| GUI champ « robot host » | | `10.42.0.1` |
| Script | `pfe_ws/scripts/apply_network.sh` / `setup_hotspot.sh` | aide bascule réseau |

### Lancement type (démo)

```bash
# --- Jetson ---
source ~/pfe_ws/scripts/env_foxy.sh
source ~/pfe_ws/install/setup.bash
ros2 launch go2_bringup robot.launch.py

# --- PC ---
source ~/Documents/ECE/lidar_dog/setup.zsh
ros2 launch go2_perception perception.launch.py
# + lancer lidar_viewer (Qt), Start listening, charger carte optionnelle,
#   tracer zone, Envoyer chemin, surveiller badge Connected / Pick up
```

Collectes : `~/Documents/ECE/lidar_dog/collections.csv` + onglet Collectes GUI.

---

## Points d’entrée (par où lire)

| Priorité | Chemin | Pourquoi |
|----------|--------|----------|
| 1 | Ce fichier `KIT_TRANSMISSION.md` | Vue d’ensemble à jour |
| 2 | `pfe_ws/.../go2_bringup/launch/robot.launch.py` | Tout le robot |
| 3 | `ros2_ws/.../perception.launch.py` | Tout le host ROS |
| 4 | `approach_pick.py` + `d1_sequence_v2.py` | Cœur pick |
| 5 | `pick_trigger.py` | Décision host / verify / CSV |
| 6 | `path_follower.py` | Patrouille + ESTOP + obstacles |
| 7 | `edge_vision.py` + `trt_yolo.py` | Vision edge |
| 8 | `MainWindow.cpp` / `PathPublisher.cpp` | GUI / UDP path-estop-heartbeat |

Schémas : pas de Draw.io livré ; le diagramme ASCII ci-dessus + table des ports sont la référence.

Repos des deux côtés : **pas un seul monorepo sync auto**. Modifier PC ≠ déployé Jetson (scp/rsync manuel vers `~/pfe_ws`).

---

## Dépendances et prérequis (résumé)

- **Comptes** : SSH `unitree` / mot de passe lab (souvent `123`) — à changer en contexte industriel.  
- **Données** : modèle TACO YOLOv8s entraîné imgsz 960 ; engine TRT FP16 ~23 Mo.  
- **Versions connues** : Jetson torch souvent CPU-only → TRT obligatoire pour perf ; host Jazzy ; Jetson Foxy.  
- **Batterie** : autonomie limitée ; build TRT long (~30 min) si engine absent.

---

## Limites connues

| Sujet | Réalité |
|-------|---------|
| IP hardcodées | Partout dans les launch ; oubli = soft-lock pick/verify ou pas d’obstacles GUI |
| DDS cross-distro | Non fiable → UDP partout ; Foxglove côté PC ne voit pas tout le Jetson en DDS |
| Navigation | Pas de SLAM ; odom relative au send path ; drift possible |
| Perception | Conf basse fréquente (~0.25–0.4) ; faux positifs TACO ; verify dépend FOV après recul |
| Pick | Script joint angles (pas servo vision) ; parking latéral fixe bras à droite ; 2 tentatives max |
| Side check | Heuristique clusters lidar ; peut refuser ou laisser passer selon scène |
| Sync code | Deux trees ; install/build Jetson parfois symlink vers `build/` — vérifier le fichier réellement importé |
| Sync docs | Mettre à jour README + ce kit ensemble si ports / IP / flags changent |
| Outdoor / pluie / soleil | Non validé |
| Sécurité | ESTOP logiciel uniquement — pas d’arrêt hardware dédié documenté ici |

---

## Précautions particulières

- **Ne jamais** laisser `/usr/local/lib` devant les libs CycloneDDS du workspace Jetson → `bad_alloc` / DDS cassé. Toujours `env_foxy.sh`.  
- **Hesai** : sous-réseau `192.168.123.x` ; si lidar mort, obstacles vides → patrouille sans frein fiable.  
- **Ordre puissance** : robot + Jetson stables avant launch ; ne pas `pkill -f` trop large en SSH (peut couper la session).  
- **Bras** : zone d’évolution D1 ; ESTOP couche le chien — dégager l’espace.  
- **Batterie** : coupure mid-pick laisse bras/séquence dans un état intermédiaire → HOME manuel / ESTOP.  
- **Credentials** : mot de passe SSH faible en lab — ne pas pousser en clair dans un dépôt public.  
- **Hotspot vs ethernet** : ethernet pour debug agent/SSH ; la démo terrain doit revalider les IP hotspot.

---

## Difficultés de maintenance / dette

- Duplication d’IP dans 5+ fichiers.  
- États pick partagés host/robot sans bus unique (facile de soft-locker si UDP perdu — watchdogs partiels).  
- `d1_sequence_v2` procédural, calibrations angles magiques (`PLACE_OVER_*`, `HOME_DEG`, `reach_y`).  
- Double incrément d’attempts host/robot à surveiller si on change `max_pick_attempts`.  
- GUI Connected ≠ « perception OK » : exige odom/obstacles robot.  
- Engine TRT lié au device ; rebuild si Jetson change.

---

## Évolutions recommandées (priorisées)

1. **Config réseau unique** (fichier YAML / `apply_network.sh` obligatoire au boot) + healthcheck ports.  
2. **Unifier / versionner** `pfe_ws` avec tags et procédure sync (rsync + checksum).  
3. **Durcir pick** : timeout globaux, reprise après crash séquence, telemetry unique.  
4. **Calibration** bras/caméra documentée + outils de mesure.  
5. **Nav** : localization carte (AMCL/SLAM) si zone fixe.  
6. **Sécurité** : ESTOP hardware, zones interdites, limite couple.  
7. **CI** : smoke tests UDP mocks + py_compile packages.

---

## Rubrique « 5 choses si on arrête demain »

1. Hotspot `10.42.0.1` / PC `10.42.0.199` (adapter) — sans ça rien ne parle.  
2. Launch Jetson `go2_bringup/robot.launch.py` + PC `go2_perception/perception.launch.py` + GUI.  
3. UDP ports 5005–5016 (table ci-dessus) = contrat d’intégration.  
4. Pick = `pick_trigger` ↔ `approach_pick` ↔ `d1_sequence_v2` ; CSV dans `lidar_dog/collections.csv`.  
5. ESTOP = StandDown + bras HOME ; heartbeat GUI obligatoire pour watchdog perte lien.

---

## Annexes rapides

### Flags Jetson utiles
```bash
ros2 launch go2_bringup robot.launch.py enable_pick:=false
ros2 launch go2_bringup robot.launch.py enable_edge_vision:=false enable_camera:=true
```

### Flags PC utiles
```bash
ros2 launch go2_perception perception.launch.py enable_foxglove:=true
```

### Sync code Jetson (exemple)
```bash
rsync -az pfe_ws/src/go2_pick/go2_pick/approach_pick.py unitree@10.42.0.1:~/pfe_ws/src/go2_pick/go2_pick/
# puis recopier vers install/ si pas symlink, et relancer le nœud / launch
```

### Fichiers sensibles à ne pas casser
- `cyclonedds.xml` (Jetson eth0) et `cyclonedds_wifi_host.xml` (PC)  
- `taco_yolov8s_fp16.engine`  
- Calibrations dans `d1_sequence_v2.py` et `reach_*` dans `approach_pick` / launch  

---

*Document généré pour transmission prototype ECE — à mettre à jour à chaque changement de ports, IP ou flags `ENABLE_*`.*
