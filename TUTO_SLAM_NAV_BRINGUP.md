# Tutoriel : Bringup SLAM/Nav et visualisation RViz / Foxglove

Ce tutoriel explique comment démarrer proprement la pile SLAM + Nav2 sur le
robot Yahboom M3 Pro, couche par couche, avec le diagnostic qui va avec. Il
couvre ensuite deux façons de visualiser ce qui se passe : RViz (sur le
robot via VNC) et Foxglove Studio (sur votre Mac via WebSocket).

Ce tutoriel est la contrepartie de `EXO_SLAM_NAV_BRAS.md` : l'exercice dit
quoi faire, celui-ci dit **pourquoi** et **comment diagnostiquer** quand ça
ne marche pas.

---

## 1. Les trois couches d'une pile navigation

Quand on parle de "lancer SLAM", il y a en fait trois couches successives.
Chacune dépend strictement de la précédente — si la couche N-1 ne publie
pas, la couche N rejette tous ses messages.

```text
┌─────────────────────────────────────────────────────────┐
│ Couche 3 — SLAM / Nav2                                  │
│   slam_toolbox        → /map, TF map → odom             │
│   controller_server   → /cmd_vel                        │
│   planner_server, bt_navigator, behavior_server         │
│   (lancés par slam_online.launch.py ou                  │
│    slam_and_nav.launch.py dans m3pro_teacher_nav)       │
└──────────────────────┬──────────────────────────────────┘
                       ▲ a besoin de :
                       │  - /teacher/scan_merged (ou /scan_multi)
                       │  - TF odom → base_footprint
                       │  - TF base_footprint → base_link → ...
┌──────────────────────┴──────────────────────────────────┐
│ Couche 2 — Bringup "intelligent" (slam_mapping)         │
│   robot_state_publisher  → TF statique (URDF)           │
│   imu_filter_madgwick    → /imu/data filtrée            │
│   laserscan_multi_merger → /scan_multi (scan fusionné)  │
│   ekf_node (robot_localization)                         │
│         → /odom + TF odom → base_footprint              │
└──────────────────────┬──────────────────────────────────┘
                       ▲ a besoin de :
                       │  - /scan0, /scan1   (lidars)
                       │  - /odom_raw         (encodeurs roues)
                       │  - /imu/data_raw     (IMU)
┌──────────────────────┴──────────────────────────────────┐
│ Couche 1 — Bringup "matériel" (micro-ROS)               │
│   micro-ROS agent + YB_Node (STM32)                     │
│   Publie /scan0 /scan1 /odom_raw /imu/data_raw /battery │
│   S'abonne à /cmd_vel /rgb /beep /arm6_joints           │
└─────────────────────────────────────────────────────────┘
```

**Règle pédagogique** : ne jamais lancer la couche N si la N-1 n'est pas
saine. Vérifier à chaque étape avant de passer à la suivante.

---

## 2. Démarrer couche par couche

### 2.1 — Couche 1 : micro-ROS + STM32

Elle démarre automatiquement au boot du Jetson via les containers Docker
`micro-ros-agent` et `rosmaster-m3pro-nano` (voir
`setup/install_microros_service.sh`). Vérifier :

```bash
docker ps --format '{{.Names}}\t{{.Image}}\t{{.Status}}'
```

On doit voir les deux containers en statut `Up`. Si un manque, le
relancer avec `setup/restart_microros_agent.sh` ou `docker start <nom>`.

Entrer dans le container principal :

```bash
ssh jetson@<ip_robot>
docker exec -it \
  -e ROS_DOMAIN_ID=30 \
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  -e DISPLAY=:0 \
  <nom_container> bash
source /opt/ros/humble/setup.bash
source /root/M3Pro_ws/install/setup.bash
source /root/m3pro_teacher_ws/install/setup.bash
```

**Vérification couche 1** :

```bash
ros2 node list | grep YB_Node          # doit apparaître
ros2 topic hz /scan0                   # ~10 Hz
ros2 topic hz /scan1                   # ~10 Hz
ros2 topic hz /odom_raw                # ~20-50 Hz
ros2 topic hz /imu/data_raw            # ~50-100 Hz
```

Si l'un est vide : problème côté STM32 ou micro-ROS (pas d'UART, clock
de recovery déclenché). Inutile d'aller plus loin tant que ces quatre
topics ne publient pas.

### 2.2 — Couche 2 : bringup intelligent

**Un seul terminal, à laisser ouvert pendant toute la session** :

```bash
ros2 launch slam_mapping bringup.launch.py
```

Attendre dans les logs :

```text
[imu_filter_madgwick_node] First IMU message received.
[laserscan_multi_merger]    Subscribing to topics  2
[ekf_filter_node]           (pas d'erreur, tourne silencieusement)
```

**Vérification couche 2** :

```bash
# TF odom publiée (doit changer quand on pousse le robot)
ros2 run tf2_ros tf2_echo odom base_footprint

# Scan fusionné 360° présent
ros2 topic hz /scan_multi              # ~10 Hz

# EKF publie l'odométrie filtrée
ros2 topic hz /odom                    # 6 Hz (configuré dans yahboom_M3Pro_ekf.yaml)
```

Erreurs typiques :

| Symptôme | Cause | Correctif |
| --- | --- | --- |
| `Invalid frame ID "odom" passed to canTransform` | `ekf_node` pas démarré ou crashé | `ros2 node list \| grep ekf`. Relancer le bringup. |
| `Subscribing to topics 1` dans `laserscan_multi_merger` | Un lidar ne publie pas | Retour à la couche 1. |
| `ekf_filter_node: Failed to meet update rate` | Jetson saturé | Baisser `frequency` de 6.0 à 4.0 dans `ekf_bringup/params/yahboom_M3Pro_ekf.yaml`. |
| Deux `robot_state_publisher` | Une autre launch (ex: `live_showcase`) tourne déjà | Tuer l'autre. Une seule source de TF statique à la fois. |

### 2.3 — Couche 3 : SLAM ou SLAM+Nav

Dans un **deuxième** terminal Docker (les workspaces sourcés) :

```bash
# SLAM seul (pour cartographier)
ros2 launch m3pro_teacher_nav slam_online.launch.py

# OU SLAM + Nav2 en même temps (exploration)
ros2 launch m3pro_teacher_nav slam_and_nav.launch.py

# OU carte déjà construite + navigation seule
ros2 launch m3pro_teacher_nav navigation.launch.py \
  map:=/root/m3pro_teacher_ws/src/m3pro_teacher_nav/maps/salle.yaml
```

**Vérification couche 3** (slam_toolbox) :

```bash
# La carte se construit
ros2 topic hz /map                     # ~0.3 Hz (dépend de map_update_interval)

# Le SLAM publie la TF manquante
ros2 run tf2_ros tf2_echo map odom     # doit afficher une transformation
```

L'erreur la plus fréquente est :

```text
[slam_toolbox] Message Filter dropping message: frame 'base_link' at time X
for reason 'the timestamp on the message is earlier than all the data in the
transform cache'
```

→ **Couche 2 manquante**. slam_toolbox reçoit les scans mais ne peut pas les
situer dans `odom`. Revenir à 2.2 et lancer le bringup.

---

## 3. Check-list complète avant de faire l'exercice

```bash
# 1. Containers Docker OK
docker ps                              # 2 containers Up

# 2. Topics matériels vivants
ros2 topic hz /scan0                   # 10 Hz
ros2 topic hz /odom_raw                # 20+ Hz
ros2 topic hz /imu/data_raw            # 50+ Hz

# 3. Bringup lancé → TF odom
ros2 run tf2_ros tf2_echo odom base_footprint   # transformation présente
ros2 topic hz /scan_multi              # 10 Hz

# 4. Arbre TF complet
ros2 run tf2_tools view_frames         # génère frames.pdf (map → odom → base_footprint → ...)

# 5. SLAM lancé → /map + TF map → odom
ros2 topic hz /map
ros2 run tf2_ros tf2_echo map odom
```

Tant que les 5 points passent, la pile est saine. Tant qu'un seul échoue,
les couches au-dessus échoueront en cascade.

---

## 4. Visualiser avec RViz (sur le robot, via VNC)

RViz tourne **sur le Jetson** et est affiché via VNC (`vnc://<ip_robot>:5900`).
C'est la solution par défaut pour le cours et l'exercice.

### 4.1 — Ouvrir la vue préconfigurée

Les launch `slam_online.launch.py` et `slam_and_nav.launch.py` lancent
déjà RViz avec la config `m3pro_teacher_nav/rviz/nav2_view.rviz`. Pour
l'ouvrir manuellement :

```bash
ros2 run rviz2 rviz2 -d \
  /root/m3pro_teacher_ws/install/m3pro_teacher_nav/share/m3pro_teacher_nav/rviz/nav2_view.rviz
```

### 4.2 — Les panneaux à comprendre

| Display | Topic | Ce qu'on voit |
| --- | --- | --- |
| `Grid` | — | Grille 0.5 m, repère visuel |
| `RobotModel` | `/robot_description` | Le robot 3D (châssis + bras) |
| `TF` | `/tf`, `/tf_static` | Axes de chaque frame (map, odom, base_link, scan0_frame, ...) |
| `MergedScan` (LaserScan) | `/teacher/scan_merged` | Points laser 360°, en cyan |
| `Map` | `/map` | Carte d'occupation (blanc = libre, noir = mur, gris = inconnu) |
| `LocalCostmap` | `/local_costmap/costmap` | Halo autour des obstacles vus maintenant |
| `GlobalCostmap` | `/global_costmap/costmap` | Coût global calculé sur la carte |
| `GlobalPlan` (Path) | `/plan` | Itinéraire calculé (bleu) |
| `LocalPlan` (Path) | `/local_plan` | Trajectoire locale suivie (jaune) |
| `Detections` (MarkerArray) | `/teacher/detection_markers` | Sphères rouges aux positions des objets détectés |

### 4.3 — Réglages critiques à connaître

- **Global Options → Fixed Frame** : mettre `map` une fois que SLAM tourne,
  sinon `odom`. Jamais `base_link` (la carte tournerait avec le robot).
- **TF → Frame Timeout** : 15 s. Si un frame ne publie plus pendant 15 s,
  ses axes disparaissent — c'est un signal visuel utile.
- **LaserScan → Size (m)** : 0.03 par défaut. Augmenter pour mieux voir.
- **Map → Color Scheme** : `map` pour les cartes d'occupation, `costmap`
  pour les coûts (gradient du libre au bloqué).

### 4.4 — Les outils de la barre du haut

- **2D Pose Estimate** → publie sur `/initialpose`. Utilisé avec AMCL
  (Nav2 sur carte existante) pour dire "voici où je suis".
- **2D Goal Pose** (raccourci `G`) → publie sur `/goal_pose`. Envoie un
  objectif à Nav2.
- **Measure** → règle virtuelle, utile pour valider les dimensions de la
  carte construite.

### 4.5 — Lire l'arbre TF dans RViz

Activer `TF` avec **Show Names** et **Show Axes**. L'arbre sain pendant
SLAM ressemble à :

```text
map                         (publié par slam_toolbox)
 └── odom                   (publié par ekf_node)
      └── base_footprint    (statique, URDF)
           └── base_link
                ├── scan0_frame / scan1_frame
                ├── camera_link → camera_color_optical_frame
                └── arm_base_link → ... → gripper
```

Si `map` ou `odom` manque comme racine, c'est que la couche correspondante
(SLAM ou EKF) n'est pas active.

### 4.6 — Limitations de RViz via VNC

- Le rendu VNC est lourd pour le Jetson Nano. Fermer RViz quand on n'en a
  pas besoin libère ~30 % de CPU.
- Une seule personne peut regarder à la fois (session VNC unique).
- Pas de replay : ce qu'on a raté est perdu sauf à enregistrer un rosbag.

→ Pour une visualisation plus confortable, passer à Foxglove.

---

## 5. Visualiser avec Foxglove Studio (sur le Mac)

Foxglove s'exécute **sur votre Mac** et parle à ROS via `rosbridge_server`
côté robot. Aucune install ROS côté Mac.

### 5.1 — Installation

Télécharger Foxglove Studio : https://foxglove.dev/download (gratuit).
Application native macOS, aussi disponible sur Windows/Linux et en web.

### 5.2 — Démarrer rosbridge côté robot

Plusieurs launch files fournissent déjà rosbridge sur le **port 9090** :

```bash
# Option A — tableau de bord web (HTTP:8080 + ws:9090)
ros2 launch m3pro_teacher_web web_dashboard.launch.py

# Option B — exploration autonome (explore + ws:9090)
ros2 launch m3pro_teacher_nav explore.launch.py

# Option C — rosbridge seul (si aucun des deux ci-dessus ne tourne)
ros2 run rosbridge_server rosbridge_websocket --ros-args -p port:=9090
```

Ne lancer qu'UN des trois (sinon deux serveurs WebSocket se battent pour
le port 9090).

### 5.3 — Se connecter depuis Foxglove

1. Ouvrir Foxglove Studio.
2. **Open connection** → **Rosbridge (ROS 1 & 2)**.
3. URL : `ws://<ip_robot>:9090` → **Open**.
4. La liste des topics apparaît dans la barre de gauche.

Si la connexion échoue : vérifier que le port 9090 est ouvert
(`curl -v http://<ip_robot>:9090` doit répondre), et que vous êtes sur
le même réseau.

### 5.4 — Créer une disposition utile (layout)

Dans Foxglove, un "layout" est une composition de panneaux. Voici une
disposition recommandée pour SLAM/Nav :

```
┌─────────────────────────┬────────────────────────────┐
│                         │                            │
│      Panneau 3D         │     Panneau Image          │
│      (carte, scan,      │   (/teacher/detection_image│
│       robot, TF, plan)  │    ou /camera/color/...)   │
│                         │                            │
├─────────────────────────┴────────────────────────────┤
│   Panneau Plot          │  Panneau Teleop            │
│   (ex: /battery,        │  (publie /cmd_vel via      │
│    /cmd_vel.linear.x)   │   WASD — mode debug)       │
└─────────────────────────┴────────────────────────────┘
```

Pour chaque panneau, clic droit → **Panel settings** :

- **Panneau 3D**
  - **Display frame** = `map` (dès que SLAM tourne, sinon `odom`)
  - Topics à activer :
    - `/map` (OccupancyGrid)
    - `/teacher/scan_merged` ou `/scan_multi` (LaserScan)
    - `/robot_description` (URDF)
    - `/plan`, `/local_plan` (Path)
    - `/global_costmap/costmap`, `/local_costmap/costmap` (OccupancyGrid)
    - `/teacher/detection_markers` (MarkerArray)
    - Transforms → activer tout l'arbre

- **Panneau Image**
  - Topic : `/teacher/detection_image` pour voir la détection annotée,
    ou `/camera/color/image_raw` pour le flux brut.
  - Décocher "Synchronize with 3D" si l'image est saccadée.

- **Panneau Plot**
  - Séries : `/cmd_vel.linear.x`, `/cmd_vel.angular.z`, `/battery.data`.
  - Utile pour voir la réaction du robot à un goal Nav2.

- **Panneau Teleop**
  - Topic : `/cmd_vel`
  - Utile uniquement en debug (si Nav2 est actif, ne pas envoyer en même
    temps — les commandes se mélangent).

Une fois la disposition OK : **Layout → Export** pour la sauvegarder en
JSON et la réimporter lors des sessions suivantes.

### 5.5 — Envoyer un goal de navigation depuis Foxglove

1. Panneau 3D → barre d'outils au-dessus de la vue.
2. Activer l'outil **Publish** → configurer le schema :
   - Topic : `/goal_pose`
   - Schema : `geometry_msgs/msg/PoseStamped`
   - Frame : `map`
3. Cliquer sur la carte → Foxglove publie un `PoseStamped` → Nav2
   commence à naviguer.

Équivalent ligne de commande :

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.5, z: 0.0},
    orientation: {w: 1.0}}}"
```

### 5.6 — Enregistrer et rejouer

Foxglove peut enregistrer un fichier `.mcap` (successeur du rosbag) pour
rejouer une session hors ligne :

- **Data source → Open local file** pour relire un `.mcap` ou un
  `rosbag2` déposé sur le Mac.
- Pour enregistrer depuis Foxglove en direct : **File → Record to file**
  (l'enregistrement reste côté Mac, pas de charge supplémentaire sur
  le Jetson).

---

## 6. RViz ou Foxglove — que choisir ?

| Critère | RViz (VNC) | Foxglove (Mac) |
| --- | --- | --- |
| Install sur le Mac | aucune | appli native |
| Charge CPU côté Jetson | élevée (rendu + VNC) | faible (rosbridge seul) |
| Latence | moyenne (VNC) | faible (WebSocket local) |
| Plusieurs observateurs | non | oui, chacun sa session |
| Enregistrement / replay | rosbag externe | intégré (.mcap) |
| Outils 2D Pose / Goal | oui, natif | oui, via panneau Publish |
| Disposition personnalisable | limité | très flexible (layouts exportables) |
| Disponible hors ligne sur le robot | oui | non (besoin du lien WS) |

**Recommandation** :
- En classe, sur la pratique guidée (VNC sur vidéoprojecteur) → **RViz**.
- Pour le debug et la mise au point (sur le Mac de l'élève) → **Foxglove**.
- Les deux peuvent tourner en parallèle (un rosbridge, plusieurs clients
  Foxglove, et un RViz local).

---

## 7. Dépannage rapide — tableau consolidé

| Symptôme | Où chercher | Correctif |
| --- | --- | --- |
| `Invalid frame ID "odom"` | Couche 2 | Lancer `slam_mapping bringup.launch.py` |
| `Message Filter dropping message ... earlier than all the data in the transform cache` | Couche 2 | Même cause : TF `odom → base_footprint` manquante |
| `Subscribing to topics 1` | Couche 1 | Un lidar ne publie plus. Relancer le micro-ROS agent |
| `could not transform goal_pose to map` | Couche 3 | SLAM pas encore prêt. Attendre `/map` à ~0.3 Hz |
| Carte en forme de V dans un couloir | Fusion lidars | Utiliser `/scan_multi` (ira_laser_tools), pas un merger maison sans TF |
| RViz : pas de carte, que des scans | Fixed Frame | Régler sur `map` (ou `odom` si pas de SLAM) |
| Foxglove : "Cannot connect" | Port 9090 | `ss -ltn \| grep 9090` sur le robot. Vérifier un seul rosbridge actif |
| Foxglove : connecté mais vide | Display frame | Régler **Display frame** = `map` dans le panneau 3D |
| Nav2 : robot piétine | Costmap locale / inflation_radius trop grand | Vérifier `/local_costmap/costmap` dans RViz |
| Horloge système décalée (RTC absent) | Jetson sans NTP | `sudo timedatectl set-ntp true` ; NTP via réseau nécessaire |

---

## 8. Pour aller plus loin

- `EXO_SLAM_NAV_BRAS.md` — l'exercice guidé.
- `TUTO_DISCOVERY.md` — exploration autonome avec `explore_lite`.
- `COURS_NAV2_DECOUVERTE.md` — concepts Nav2 en détail.
- `ROS2_CE_QUIL_FAUT_SAVOIR.md` — bases de ROS 2 (topics, TF, lifecycle).
- `src/m3pro_teacher_nav/config/slam_toolbox_params.yaml` et
  `nav2_params.yaml` — paramètres à ajuster.
