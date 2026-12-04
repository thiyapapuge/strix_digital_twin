#!/usr/bin/env python3
"""Mission simple : décollage -> vol stationnaire -> atterrissage (PX4 SITL + Gazebo, monde forest).
Utilise pymavlink.

Pendant toute la mission, enregistre à ~10 Hz dans mesures_AAAAMMJJ_HHMMSS.csv :
le temps, la distance mesurée par le capteur ToF (DISTANCE_SENSOR) et l'altitude relative PX4."""
import csv
import math
import os
import time
from datetime import datetime
from pymavlink import mavutil

ALTITUDE_M = 15.0      # au-dessus des arbres
STATIONNAIRE_S = 10
PERIODE_CSV_S = 0.1    # 10 Hz

m = mavutil.mavlink


class Enregistreur:
    """Garde les dernières mesures reçues et les écrit dans le CSV à ~10 Hz."""

    def __init__(self, chemin):
        self.fichier = open(chemin, "w", newline="")
        self.csv = csv.writer(self.fichier)
        self.csv.writerow(["temps_s", "distance_tof_m", "altitude_relative_m", "phase"])
        self.t0 = time.monotonic()
        self.prochaine = self.t0
        self.distance = None       # m
        self.t_distance = None     # instant de la dernière DISTANCE_SENSOR
        self.altitude = None       # m
        self.phase = "sol"
        self.distances_stationnaire = []

    def traiter(self, msg):
        t = msg.get_type()
        if t == "DISTANCE_SENSOR":
            d = msg.current_distance / 100.0   # cm -> m
            # hors plage (pas d'écho) : on note une valeur vide
            if msg.min_distance / 100.0 <= d <= msg.max_distance / 100.0:
                self.distance = d
            else:
                self.distance = None
            self.t_distance = time.monotonic()
        elif t == "GLOBAL_POSITION_INT":
            self.altitude = msg.relative_alt / 1000.0
        self.ecrire_si_besoin()

    def ecrire_si_besoin(self):
        maintenant = time.monotonic()
        if maintenant < self.prochaine:
            return
        self.prochaine += PERIODE_CSV_S
        if self.prochaine < maintenant:          # retard : on se recale
            self.prochaine = maintenant + PERIODE_CSV_S
        # distance périmée (> 1 s) : capteur muet, on ne la réutilise pas
        d = self.distance
        if self.t_distance is None or maintenant - self.t_distance > 1.0:
            d = None
        self.csv.writerow([
            f"{maintenant - self.t0:.2f}",
            "" if d is None else f"{d:.2f}",
            "" if self.altitude is None else f"{self.altitude:.2f}",
            self.phase,
        ])
        if self.phase == "stationnaire" and d is not None:
            self.distances_stationnaire.append(d)

    def fermer(self):
        self.fichier.close()


_dernier_heartbeat = 0.0


def heartbeat_gcs(master):
    """Envoie un heartbeat « station sol » à 1 Hz : sans lui, PX4 refuse d'armer
    (Preflight Fail: No connection to the GCS)."""
    global _dernier_heartbeat
    if time.monotonic() - _dernier_heartbeat >= 1.0:
        master.mav.heartbeat_send(m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        _dernier_heartbeat = time.monotonic()


def attendre(master, enr, types, timeout):
    """Lit tous les messages (pour l'enregistrement) jusqu'à recevoir un des `types`."""
    fin = time.monotonic() + timeout
    while True:
        heartbeat_gcs(master)
        reste = fin - time.monotonic()
        if reste <= 0:
            enr.ecrire_si_besoin()
            return None
        msg = master.recv_match(blocking=True, timeout=min(reste, PERIODE_CSV_S))
        if msg is None:
            enr.ecrire_si_besoin()
            continue
        enr.traiter(msg)
        if types is not None and msg.get_type() in types:
            return msg


def patienter(master, enr, duree):
    """Comme time.sleep, mais continue d'enregistrer les mesures."""
    attendre(master, enr, None, duree)


def commande(master, enr, cmd, *params):
    p = list(params) + [0] * (7 - len(params))
    master.mav.command_long_send(master.target_system, master.target_component, cmd, 0, *p)
    fin = time.monotonic() + 5
    while time.monotonic() < fin:
        ack = attendre(master, enr, ("COMMAND_ACK",), fin - time.monotonic())
        if ack is not None and ack.command == cmd:
            return ack.result == m.MAV_RESULT_ACCEPTED
    return False


def altitude_relative(master, enr):
    msg = attendre(master, enr, ("GLOBAL_POSITION_INT",), 2)
    return msg.relative_alt / 1000.0 if msg else None


def activer_distance_sensor(master, enr):
    """Vérifie que DISTANCE_SENSOR arrive ; sinon le demande à 10 Hz."""
    if attendre(master, enr, ("DISTANCE_SENSOR",), 3):
        print("✅ Capteur de distance : messages DISTANCE_SENSOR reçus")
        return True
    print("   DISTANCE_SENSOR absent, demande à 10 Hz (MAV_CMD_SET_MESSAGE_INTERVAL)...")
    commande(master, enr, m.MAV_CMD_SET_MESSAGE_INTERVAL,
             m.MAVLINK_MSG_ID_DISTANCE_SENSOR, 1e6 * PERIODE_CSV_S)
    if attendre(master, enr, ("DISTANCE_SENSOR",), 3):
        print("✅ Capteur de distance : messages DISTANCE_SENSOR reçus")
        return True
    print("⚠️  Aucun DISTANCE_SENSOR : pas de capteur ToF ? (lancer avec --lidar)")
    return False


def resume(enr):
    print()
    print("📊 Résumé capteur ToF (vol stationnaire)")
    d = enr.distances_stationnaire
    if not d:
        print("   aucune mesure de distance pendant le vol stationnaire")
        return
    moy = sum(d) / len(d)
    ecart = math.sqrt(sum((x - moy) ** 2 for x in d) / len(d))
    print(f"   mesures         : {len(d)}")
    print(f"   distance ToF    : {moy:.2f} m en moyenne (écart-type {ecart:.2f} m, "
          f"min {min(d):.2f}, max {max(d):.2f})")
    print(f"   consigne        : ALTITUDE_M = {ALTITUDE_M:.2f} m")
    print(f"   différence      : {moy - ALTITUDE_M:+.2f} m ({(moy - ALTITUDE_M) / ALTITUDE_M * 100:+.1f} %)")


def main():
    dossier = os.path.dirname(os.path.abspath(__file__))
    chemin_csv = os.path.join(dossier, datetime.now().strftime("mesures_%Y%m%d_%H%M%S.csv"))
    enr = Enregistreur(chemin_csv)
    print(f"📝 Enregistrement des mesures dans {chemin_csv}")
    try:
        mission(enr)
    finally:
        enr.fermer()
    resume(enr)


def mission(enr):
    print("Connexion au drone (udp:14540)...")
    master = mavutil.mavlink_connection("udpin:0.0.0.0:14540")
    master.wait_heartbeat()
    print(f"✅ Drone connecté (système {master.target_system})")
    heartbeat_gcs(master)

    activer_distance_sensor(master, enr)

    print("Attente position GPS...")
    while True:
        master.mav.command_long_send(master.target_system, master.target_component,
                                     m.MAV_CMD_REQUEST_MESSAGE, 0, m.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)
        if attendre(master, enr, ("HOME_POSITION",), 1):
            break
    print("✅ Position home OK")

    print("Armement des moteurs...")
    while not commande(master, enr, m.MAV_CMD_COMPONENT_ARM_DISARM, 1):
        print("   armement refusé, nouvel essai...")
        patienter(master, enr, 1)
    print("✅ Armé")

    print(f"🚁 Décollage à {ALTITUDE_M} m")
    enr.phase = "decollage"
    pos = attendre(master, enr, ("GLOBAL_POSITION_INT",), 5)
    alt_amsl = pos.alt / 1000.0 + ALTITUDE_M
    commande(master, enr, m.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"), float("nan"), float("nan"), alt_amsl)

    while True:
        alt = altitude_relative(master, enr)
        if alt is not None:
            print(f"   altitude : {alt:5.1f} m")
            if alt >= ALTITUDE_M * 0.95:
                break
        patienter(master, enr, 1)
    print(f"✅ Altitude atteinte, vol stationnaire {STATIONNAIRE_S} s au-dessus de la forêt")
    enr.phase = "stationnaire"
    patienter(master, enr, STATIONNAIRE_S)

    print("🛬 Atterrissage...")
    enr.phase = "atterrissage"
    commande(master, enr, m.MAV_CMD_NAV_LAND, 0, 0, 0, float("nan"), float("nan"), float("nan"), float("nan"))
    while True:
        msg = attendre(master, enr, ("EXTENDED_SYS_STATE",), 2)
        alt = altitude_relative(master, enr)
        if alt is not None:
            print(f"   altitude : {alt:5.1f} m")
        if msg and msg.landed_state == m.MAV_LANDED_STATE_ON_GROUND:
            break
        patienter(master, enr, 1)
    enr.phase = "sol"
    print("✅ Posé ! Mission terminée.")


if __name__ == "__main__":
    main()
