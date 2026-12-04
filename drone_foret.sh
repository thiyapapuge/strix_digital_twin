#!/usr/bin/env bash
# Décollage + atterrissage du drone x500 dans la forêt (PX4 SITL + Gazebo), sous WSL.
#
# Utilisation :
#   ./drone_foret.sh            lance la simulation, fait la mission, puis ferme tout
#   ./drone_foret.sh --garder   garde la simulation ouverte après la mission
#   ./drone_foret.sh --lidar    utilise le x500 avec capteur de distance vers le bas (gz_x500_lidar_down)
#   (les options peuvent se combiner : ./drone_foret.sh --lidar --garder)
#
# Si une simulation tourne déjà, le script la réutilise et lance seulement la mission.

set -u

PX4_DIR="$HOME/PX4-Autopilot"
MISSION="$(dirname "$(readlink -f "$0")")/decollage_atterrissage.py"   # à côté de ce script
LOG="$HOME/px4_foret.log"
GARDER=0
MODELE=gz_x500
for arg in "$@"; do
    case "$arg" in
        --garder) GARDER=1 ;;
        --lidar)  MODELE=gz_x500_lidar_down ;;
        *) echo "❌ Option inconnue : $arg (options : --garder, --lidar)"; exit 1 ;;
    esac
done

SIM_PID=""

arreter_sim() {
    if [ -n "$SIM_PID" ] && kill -0 "$SIM_PID" 2>/dev/null; then
        echo "⏹  Arrêt de la simulation..."
        kill -- -"$SIM_PID" 2>/dev/null      # tout le groupe : make, px4, gz sim
        sleep 2
        kill -9 -- -"$SIM_PID" 2>/dev/null
    fi
}

nettoyage() {
    if [ "$GARDER" -eq 1 ] && [ -n "$SIM_PID" ]; then
        echo "ℹ️  Simulation laissée ouverte (PID groupe $SIM_PID)."
        echo "   Pour l'arrêter : kill -- -$SIM_PID"
    else
        arreter_sim
    fi
}

# --- Vérifications ---
[ -d "$PX4_DIR" ]  || { echo "❌ PX4 introuvable dans $PX4_DIR"; exit 1; }
[ -f "$MISSION" ]  || { echo "❌ Script de mission introuvable : $MISSION"; exit 1; }
python3 -c "import pymavlink" 2>/dev/null || { echo "❌ pymavlink manquant : pip install pymavlink"; exit 1; }

# --- Lancement de la simulation (si besoin) ---
if pgrep -x px4 >/dev/null; then
    echo "ℹ️  Une simulation PX4 tourne déjà, je l'utilise (option --lidar sans effet sur le modèle)."
else
    echo "🌲 Lancement de PX4 + Gazebo (monde forest, modèle $MODELE)..."
    PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"
    [ -x "$PX4_BIN" ] || { echo "❌ PX4 pas compilé. Lance d'abord : cd $PX4_DIR && make px4_sitl gz_x500"; exit 1; }
    cd "$PX4_DIR/build/px4_sitl_default/rootfs" || exit 1
    # setsid : groupe de processus à part, pour tout arrêter proprement à la fin.
    # -d : mode daemon, pas de console pxh (sinon elle tourne en boucle et remplit le journal).
    # (même commande que « make px4_sitl gz_x500 » avec PX4_GZ_WORLD=forest, sans la console)
    PX4_SIM_MODEL=$MODELE PX4_GZ_WORLD=forest GZ_IP=127.0.0.1 \
        setsid "$PX4_BIN" -d > "$LOG" 2>&1 < /dev/null &
    SIM_PID=$!
    trap nettoyage EXIT
    trap 'exit 130' INT TERM

    echo "   (journal : $LOG)"
    for i in $(seq 1 180); do
        if grep -q "Startup script returned successfully" "$LOG" 2>/dev/null; then
            echo "✅ PX4 prêt"
            break
        fi
        if ! kill -0 "$SIM_PID" 2>/dev/null; then
            echo "❌ La simulation s'est arrêtée. Fin du journal :"
            tail -20 "$LOG"
            exit 1
        fi
        sleep 2
    done
    grep -q "Startup script returned successfully" "$LOG" || { echo "❌ PX4 n'a pas démarré à temps"; exit 1; }
    sleep 5   # laisse le temps au GPS / EKF de converger
fi

# --- Mission ---
echo
python3 -u "$MISSION"
CODE=$?
echo
[ "$CODE" -eq 0 ] && echo "🎉 Mission réussie !" || echo "❌ Mission échouée (code $CODE)"
exit "$CODE"
