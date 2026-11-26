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
| `decollage_atterrissage.py` | La mission elle-même, en Python avec `pymavlink` (connexion MAVLink sur `udp:14540`). |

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
