# Simulation drone en forêt (PX4 SITL + Gazebo)

Simulation d'un drone quadricoptère **x500** dans le monde **forest** de Gazebo, piloté par l'autopilote **PX4** en mode SITL (*Software In The Loop* : le firmware PX4 tourne sur le PC au lieu d'une vraie carte de vol).

Le drone exécute une mission automatique simple :

1. **Décollage** jusqu'à `ALTITUDE_M` mètres (15 m par défaut, au-dessus des arbres) ;
2. **Vol stationnaire** pendant `STATIONNAIRE_S` secondes (10 s par défaut) ;
3. **Atterrissage** à la verticale, jusqu'à ce que PX4 signale que le drone est posé.

## Contenu

| Fichier | Rôle |
|---|---|
| `drone_foret.sh` | Lance PX4 + Gazebo (monde forest), attend que PX4 soit prêt, exécute la mission puis arrête la simulation. |
| `decollage_atterrissage.py` | La mission elle-même, en Python avec `pymavlink` (connexion MAVLink sur `udp:14540`). Enregistre aussi les mesures dans un fichier CSV. |

## Prérequis

- Linux (testé sous **WSL2** / Ubuntu) ;
- **PX4-Autopilot** cloné dans `~/PX4-Autopilot` et compilé pour la simulation Gazebo :
  ```bash
  cd ~/PX4-Autopilot
  make px4_sitl gz_x500
  ```
  (cette commande installe aussi les modèles et le monde `forest` utilisés par Gazebo) ;
- **Gazebo** (Harmonic ou version compatible avec votre PX4) ;
- **Python 3** et **pymavlink** :
  ```bash
  pip install pymavlink
  ```

## Lancer la simulation

```bash
cd ~/simulation-drone
./drone_foret.sh
```

Le script :

- vérifie que PX4, le script de mission et `pymavlink` sont présents ;
- démarre PX4 + Gazebo en arrière-plan (journal dans `~/px4_foret.log`) ;
- attend que PX4 soit prêt, puis lance la mission ;
- affiche « 🎉 Mission réussie ! » ou « ❌ Mission échouée » et **ferme la simulation**.

Si une simulation PX4 tourne déjà, le script la réutilise et lance seulement la mission.

### Garder la simulation ouverte : `--garder`

```bash
./drone_foret.sh --garder
```

La simulation reste ouverte après la mission (pratique pour relancer une mission ou observer le drone dans Gazebo). Le script affiche le numéro du groupe de processus ; pour tout arrêter ensuite :

```bash
kill -- -<PID>
```

### Capteur de distance (ToF) : `--lidar`

```bash
./drone_foret.sh --lidar
```

Lance le modèle **`gz_x500_lidar_down`** (toujours dans le monde forest) au lieu du x500 classique : c'est le même drone, équipé d'un capteur de distance orienté vers le bas (portée 0,1 – 100 m). PX4 publie ses mesures dans le message MAVLink `DISTANCE_SENSOR`.

Les options se combinent : `./drone_foret.sh --lidar --garder`.

> Si une simulation tourne déjà, elle est réutilisée telle quelle : `--lidar` ne change alors pas le modèle. Arrêtez-la d'abord pour changer de drone.

## Fichier de mesures (CSV)

À chaque mission, le script crée un fichier `mesures_AAAAMMJJ_HHMMSS.csv` (par exemple `mesures_20261204_155510.csv`) à côté de `decollage_atterrissage.py`. Une ligne est écrite environ **10 fois par seconde**, du début à la fin de la mission :

| Colonne | Contenu |
|---|---|
| `temps_s` | temps écoulé depuis le début de l'enregistrement, en secondes |
| `distance_tof_m` | distance mesurée par le capteur ToF (`DISTANCE_SENSOR.current_distance`), en mètres ; vide si pas de mesure (pas de capteur, hors portée ou mesure de plus d'1 s) |
| `altitude_relative_m` | altitude relative estimée par PX4 (`GLOBAL_POSITION_INT.relative_alt`), en mètres |
| `phase` | `sol`, `decollage`, `stationnaire` ou `atterrissage` |

Si `DISTANCE_SENSOR` n'arrive pas tout seul, le script le demande à 10 Hz avec `MAV_CMD_SET_MESSAGE_INTERVAL`. Sans `--lidar`, il n'y a pas de capteur : la colonne `distance_tof_m` reste vide et un avertissement s'affiche.

À la fin de la mission, un résumé compare la distance ToF moyenne pendant le vol stationnaire à `ALTITUDE_M` :

```
📊 Résumé capteur ToF (vol stationnaire)
   mesures         : 100
   distance ToF    : 14.94 m en moyenne (écart-type 0.19 m, min 14.47, max 15.13)
   consigne        : ALTITUDE_M = 15.00 m
   différence      : -0.06 m (-0.4 %)
```

Le capteur mesure la distance jusqu'à la première surface sous le drone : au-dessus d'un arbre, elle sera plus courte que l'altitude. Les fichiers `*.csv` sont ignorés par git.

## Modifier la mission

Les paramètres se trouvent en haut de `decollage_atterrissage.py` :

```python
ALTITUDE_M = 15.0      # altitude de vol stationnaire, en mètres au-dessus du point de décollage
STATIONNAIRE_S = 10    # durée du vol stationnaire, en secondes
```

Par exemple, pour monter à 25 m et rester 30 s :

```python
ALTITUDE_M = 25.0
STATIONNAIRE_S = 30
```

Enregistrez puis relancez `./drone_foret.sh`. Gardez `ALTITUDE_M` au-dessus de la hauteur des arbres (≈ 15 m minimum) pour éviter les collisions dans le monde forest.
