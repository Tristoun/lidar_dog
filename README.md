# lidar_dog — Unitree Go2 + bras D1

Prototype de **patrouille + détection de déchets + ramassage** sur un Unitree Go2 équipé d’un bras D1, d’un RealSense D435i et d’un lidar Hesai XT16.

Ce dépôt est la **partie PC (host)**. Le code qui tourne sur le Jetson du chien vit dans un autre workspace (`pfe_ws` sur le robot).

---

## Doc à lire

| Document | Contenu |
|----------|---------|
| **[`KIT_TRANSMISSION.md`](KIT_TRANSMISSION.md)** | Architecture complète, ports UDP, pick, ESTOP, limites, install détaillée — **référence à jour** |
| [`ros2_ws/README.md`](ros2_ws/README.md) | Stack ROS 2 host (`go2_perception`) : build + launch |
| Ce fichier | Vue projet + GUI Qt + démarrage rapide |

---

## Comment ça marche (en 30 s)

```
PC (Ubuntu + ROS 2 Jazzy)              Jetson Orin (ROS 2 Foxy)
─────────────────────────              ─────────────────────────
GUI lidar_viewer  ←UDP→                path_follower (patrouille)
perception + pick_trigger ←UDP→        edge YOLO (TensorRT) + lidar
collections.csv                        approach_pick + bras D1
```

- **Wi‑Fi nominal** : hotspot Jetson `go2_wifi` — Jetson `10.42.0.1`, PC typiquement `10.42.0.199`.
- **Pas de DDS fiable Jazzy↔Foxy** : les flux critiques passent en **UDP JSON** (ports `5005`–`5016`).
- **YOLO tourne sur le Jetson** (TensorRT). Le PC reçoit les détections, décide du pick, journalise le CSV.
- Le Jetson **exécute** : locomotion, freinage obstacles, approche, séquence bras.

Détail : [`KIT_TRANSMISSION.md`](KIT_TRANSMISSION.md).

---

## Contenu de ce dépôt

| Chemin | Rôle |
|--------|------|
| `MainWindow.*`, `MapView.*`, … | GUI Qt 6 : zone de patrouille, obstacles, Collectes, ESTOP |
| `ros2_ws/` | Package `go2_perception` (perception edge, pick_trigger, obstacles UDP) |
| `setup.zsh` / `setup.bash` | Environnement host (Jazzy + CycloneDDS + overlay) |
| `collections.csv` | Journal des ramassages (`success` / `failed`) |
| `KIT_TRANSMISSION.md` | Kit de transmission / reprise |

Le code Jetson (`go2_bringup`, `edge_vision`, `approach_pick`, `path_follower`, …) **n’est pas** dans ce repo GitHub ; il est déployé sur le robot.

---

## Prérequis (PC)

- Ubuntu avec **ROS 2 Jazzy** + `rmw_cyclonedds_cpp`
- **Qt 6** (Widgets, Network) pour la GUI
- Python venv pour `go2_perception` (voir [`ros2_ws/README.md`](ros2_ws/README.md))
- Accès Wi‑Fi au hotspot du Jetson (`ping 10.42.0.1`)

Matériel robot : Go2 + D1 + D435i + Hesai + Jetson Orin — détails dans le kit.

---

## Démarrage rapide (démo)

1. Chien ON, hotspot OK → `ping 10.42.0.1`
2. **Jetson** : `ros2 launch go2_bringup robot.launch.py`
3. **PC** :
   ```bash
   cd /chemin/vers/lidar_dog
   source setup.zsh    # ou setup.bash
   ros2 launch go2_perception perception.launch.py
   ```
4. Lancer **`lidar_viewer`**, *Start listening*, tracer une zone, **Envoyer le chemin**.

Configurer les IP (`cyclonedds_wifi_host.xml`, `ROBOT_IP`, `pc_ip` côté Jetson) avant la première démo — voir checklist dans le kit.

---

## GUI Qt (`lidar_viewer`)

Vue locale des **obstacles** (UDP `:5012` / `:5013`), pose robot (odom `:5005`), envoi de path / heartbeat / ESTOP (`:5006`).

Sans GPS : placer le chien une fois, puis l’odom live déplace le marqueur. Le path est envoyé en frame `robot_start` (odom au moment de l’envoi).

### Build

1. Qt Creator → ouvrir `CMakeLists.txt` (kit Qt 6 : Widgets + Network)
2. Build & run  
   Optionnel : `--map /chemin/test_map.yaml --port 5005`

### Test sans robot

```bash
python3 robot_simulator.py   # crée test_map.yaml / .pgm au besoin
```

Puis lancer `lidar_viewer` avec la carte, démarrer le simulateur. Voir aussi `python3 robot_simulator.py --odom-noise 0.03` pour visualiser le drift odom.

### Protocole odom / scan (UDP `:5005`)

Un objet JSON par datagramme. Types utiles : `reset`, `odom` (incréments robot frame), `scan`.  
Le path sortant (`:5006`) :

```json
{"type":"path","frame_id":"robot_start","seq":1,"poses":[{"x":0.5,"y":0.0,"theta":0.0}]}
```

---

## Limites (à connaître)

- Prototype labo / indoor — pas une stack production outdoor.
- Navigation en odom seule (pas de SLAM).
- ESTOP **logiciel** uniquement (StandDown + reset bras + watchdog perte lien PC).
- IP souvent hardcodées : un oubli = pick / obstacles / GUI silencieux.

Liste complète : section *Limites* du [`KIT_TRANSMISSION.md`](KIT_TRANSMISSION.md).

---

## Licence / contexte

Projet ECE (prototype). Pour reprendre ou transmettre : commencer par **[`KIT_TRANSMISSION.md`](KIT_TRANSMISSION.md)**.
