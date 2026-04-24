# GoPiGo3 Autonomous Cube Sorting Robot

Robot autonome GoPiGo3 qui détecte des cubes de couleurs, les ramasse et les transporte vers la zone de dépôt correspondante identifiée par des marqueurs ArUco.

## Objectif

Le robot navigue dans une arène de 2.4m × 2.4m, détecte des cubes colorés (rouge, vert, bleu, jaune) avec sa caméra, les capture dans sa pelle, et les pousse vers le marqueur ArUco correspondant collé sur le mur.

## Matériel

- **Robot** : GoPiGo3 (Dexter Industries)
- **Ordinateur embarqué** : Raspberry Pi 4 — Ubuntu 24.04 Server
- **Caméra** : Caméra Raspberry Pi (V4L2)
- **Pelle** : Pièce en U montée à l'avant du robot
- **Arène** : 2.4m × 2.4m, murs blancs, obstacles intérieurs
- **Marqueurs** : 4 marqueurs ArUco (DICT_4X4_50) sur les murs

## Correspondance ArUco → Couleur

| ArUco ID | Couleur |
|----------|---------|
| #1       | Rouge   |
| #2       | Vert    |
| #3       | Bleu    |
| #4       | Jaune   |

## Architecture
PC (navigateur)
↕ http://localhost:5000
Flask (app.py)
↕ WebSocket ws://11.255.255.204:9090
rosbridge (Pi)
↕ Topics ROS2
├── /cmd_vel          → commandes moteur
├── /odom             → position robot
├── /mission_ctrl     → start:couleur / pause / stop
├── /cube_detection   → cube détecté (JSON)
├── /wall_detection   → mur détecté (JSON)
├── /aruco_detection  → marqueur ArUco (JSON)
└── /mission_status   → statut mission

## Stack technique

| Composant | Technologie |
|-----------|-------------|
| OS | Ubuntu 24.04 Server (Pi) |
| Framework robotique | ROS2 Jazzy |
| Langage | Python 3.12 |
| Vision | OpenCV 4.6 (HSV + ArUco) |
| Moteurs | GoPiGo3 `set_motor_power` |
| Web | Flask + ROSLIB.js |
| Communication | rosbridge (WebSocket) |

## Structure du projet
gopigo3-autonomous-sorting/
├── README.md
├── ros2_ws/
│   └── src/
│       └── gopigo_nav/
│           ├── gopigo_nav/
│           │   ├── init.py
│           │   ├── odometry_node.py    # Moteurs + odométrie + watchdog
│           │   ├── color_detector.py   # Caméra + détection cubes/murs/ArUco
│           │   └── cube_mission.py     # Mission autonome
│           ├── resource/
│           │   └── gopigo_nav
│           ├── setup.py
│           └── package.xml
└── web/
├── app.py                          # Serveur Flask + proxy caméra
└── templates/
└── index.html                  # Interface web

## Nœuds ROS2

### odometry_node (`ros2 run gopigo_nav odometry`)
- Pilote les moteurs via `set_motor_power`
- Calcule la position (X, Y, theta) par les encodeurs
- Publie l'odométrie sur `/odom` à 20Hz
- Watchdog de sécurité : coupe les moteurs après 0.5s sans commande
- Puissance minimum de 35 pour le moteur gauche (port ML défectueux)

### color_detector (`ros2 run gopigo_nav detector`)
- Capture la caméra à 320×240 via V4L2
- Détecte les cubes par couleur (HSV)
- Détecte les murs blancs (HSV strict)
- Détecte les marqueurs ArUco (DICT_4X4_50, API OpenCV 4.6)
- Image croppée pour réduire les faux positifs
- Sert un flux MJPEG debug sur le port 8081

### cube_mission (`ros2 run gopigo_nav mission`)
**Phase 1 — Scan** : Tour complet par paliers pour mémoriser la position des ArUco.

**Phase 2 — Collecte** :
1. SEARCH → tourne par paliers, cherche un cube
2. CONFIRM → s'arrête, vérifie 2 frames
3. CENTER → aligne face au cube
4. APPROACH → avance vers le cube, le capture
5. GOTO_ARUCO → se tourne vers l'ArUco mémorisé
6. PUSH → pousse le cube jusqu'au mur
7. DEPOSIT → cube déposé, recule
8. → Recommence pour le prochain cube

Évitement de murs automatique à tout moment.

## Réseau

| Élément | Valeur |
|---------|--------|
| IP Raspberry Pi | `11.255.255.204` |
| Hostname | `raspi-400` |
| Utilisateur | `pi` |
| Interface web | `http://localhost:5000` |
| Rosbridge | `ws://11.255.255.204:9090` |
| Flux caméra | `http://11.255.255.204:8081/stream.mjpg` |

## Installation

### Sur le Raspberry Pi

```bash
# ROS2 Jazzy
sudo apt install ros-jazzy-desktop ros-jazzy-rosbridge-suite

# Workspace
mkdir -p ~/gopigo_ws/src
cp -r ros2_ws/src/gopigo_nav ~/gopigo_ws/src/
cd ~/gopigo_ws
source /opt/ros/jazzy/setup.bash
colcon build
```

### Sur le PC

```bash
pip3 install flask requests --break-system-packages
cp -r web/ ~/gopigo_web/
```

## Lancement

### Sur le Pi (4 terminaux SSH)

```bash
# Terminal 1 — Rosbridge
source /opt/ros/jazzy/setup.bash && ros2 launch rosbridge_server rosbridge_websocket_launch.xml

# Terminal 2 — Odométrie
source /opt/ros/jazzy/setup.bash && source ~/gopigo_ws/install/setup.bash && ros2 run gopigo_nav odometry

# Terminal 3 — Détecteur
source /opt/ros/jazzy/setup.bash && source ~/gopigo_ws/install/setup.bash && ros2 run gopigo_nav detector

# Terminal 4 — Mission
source /opt/ros/jazzy/setup.bash && source ~/gopigo_ws/install/setup.bash && ros2 run gopigo_nav mission
```

### Sur le PC

```bash
cd ~/gopigo_web && python3 app.py
```

### Navigateur

Ouvrir `http://localhost:5000` → Connecter → Connecter camera → Choisir couleur → Lancer la mission

## Commandes de debug

```bash
# Lister les topics
ros2 topic list

# Voir l'odométrie
ros2 topic echo /odom --once

# Commande moteur manuelle
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.0}}"

# Voir les détections
ros2 topic echo /cube_detection
ros2 topic echo /wall_detection
ros2 topic echo /aruco_detection

# Contrôle mission
ros2 topic pub --once /mission_ctrl std_msgs/msg/String "{data: 'start:rouge'}"
ros2 topic pub --once /mission_ctrl std_msgs/msg/String "{data: 'stop'}"
```

## Problèmes connus

| Problème | Solution |
|----------|----------|
| Moteur gauche faible | `set_motor_power` + MIN_POWER=35 |
| Câblage inversé | SPEED_TO_POWER=-500 |
| Caméra lente vs rotation | Rotation par paliers |
| Jaune → blanc | Plage HSV élargie (S≥40) |
| OpenCV 4.6 ArUco | Ancienne API |

## Auteurs
Suhayl Nawool && Emie Pulcherie
Projet universitaire — 2026