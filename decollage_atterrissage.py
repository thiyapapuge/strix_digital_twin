#!/usr/bin/env python3
"""Mission simple : décollage -> vol stationnaire -> atterrissage (PX4 SITL + Gazebo, monde forest).
Utilise pymavlink."""
import time
from pymavlink import mavutil

ALTITUDE_M = 15.0      # au-dessus des arbres
STATIONNAIRE_S = 10

m = mavutil.mavlink


def commande(master, cmd, *params):
    p = list(params) + [0] * (7 - len(params))
    master.mav.command_long_send(master.target_system, master.target_component, cmd, 0, *p)
    ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=5)
    return ack is not None and ack.command == cmd and ack.result == m.MAV_RESULT_ACCEPTED


def altitude_relative(master):
    msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
    return msg.relative_alt / 1000.0 if msg else None


def main():
    print("Connexion au drone (udp:14540)...")
    master = mavutil.mavlink_connection("udpin:0.0.0.0:14540")
    master.wait_heartbeat()
    print(f"✅ Drone connecté (système {master.target_system})")

    print("Attente position GPS...")
    while True:
        msg = master.recv_match(type="HOME_POSITION", blocking=True, timeout=1)
        if msg:
            break
        master.mav.command_long_send(master.target_system, master.target_component,
                                     m.MAV_CMD_REQUEST_MESSAGE, 0, m.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)
    print("✅ Position home OK")

    print("Armement des moteurs...")
    while not commande(master, m.MAV_CMD_COMPONENT_ARM_DISARM, 1):
        print("   armement refusé, nouvel essai...")
        time.sleep(1)
    print("✅ Armé")

    print(f"🚁 Décollage à {ALTITUDE_M} m")
    pos = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
    alt_amsl = pos.alt / 1000.0 + ALTITUDE_M
    commande(master, m.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"), float("nan"), float("nan"), alt_amsl)

    while True:
        alt = altitude_relative(master)
        if alt is not None:
            print(f"   altitude : {alt:5.1f} m")
            if alt >= ALTITUDE_M * 0.95:
                break
        time.sleep(1)
    print(f"✅ Altitude atteinte, vol stationnaire {STATIONNAIRE_S} s au-dessus de la forêt")
    time.sleep(STATIONNAIRE_S)

    print("🛬 Atterrissage...")
    commande(master, m.MAV_CMD_NAV_LAND, 0, 0, 0, float("nan"), float("nan"), float("nan"), float("nan"))
    while True:
        msg = master.recv_match(type="EXTENDED_SYS_STATE", blocking=True, timeout=2)
        alt = altitude_relative(master)
        if alt is not None:
            print(f"   altitude : {alt:5.1f} m")
        if msg and msg.landed_state == m.MAV_LANDED_STATE_ON_GROUND:
            break
        time.sleep(1)
    print("✅ Posé ! Mission terminée.")


if __name__ == "__main__":
    main()
