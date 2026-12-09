"""
La main Dex3-1 d'Unitree (trois doigts, sept moteurs par main), d'après ses
données constructeur :
  - l'URDF officiel du G1 29 DOF avec mains Dex3-1,
    urdf/g1_29dof_with_hand_rev_1_0.urdf (dépôt unitree_ros, BSD-3 ; voir
    urdf/README.md) : articulations, axes, limites de position, de vitesse et
    de couple, masses ;
  - l'exemple Dex3 du SDK (dépôt unitree_sdk2, BSD-3,
    example/g1/dex3/g1_dex3_example.cpp) : ordre des moteurs, gains de
    position, capteurs de pression.

Sept articulations par main, dans l'ordre des moteurs du SDK : pouce 0
(rotation du pouce, axe y), pouce 1 et 2, majeur 0 et 1, index 0 et 1
(flexions, axe z). Les limites sont celles de l'URDF, lues par le HAL
(robot.build_g1_joint_definitions("29dof_dex3")), qui en fait celles du
JointSafetyGuard. Le SDK borne le pouce 1 plus large (gauche -0,724 à 1,05 ;
droite -1,05 à 0,742 rad, contre -0,611 à 1,047 et -1,047 à 0,611 dans
l'URDF) : l'URDF, la plus stricte, fait foi.

Ce module ne commande rien : il donne les poses des doigts (pose), que le
banc envoie par le HAL, donc par le JointSafetyGuard.
"""
from __future__ import annotations

import math
from typing import Callable, Dict, Mapping, Optional, Tuple

COTES = ("left", "right")
DOIGTS = ("thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1")
# Axe de rotation de chaque articulation, dans l'URDF.
AXES = {"thumb_0": "y", "thumb_1": "z", "thumb_2": "z", "middle_0": "z", "middle_1": "z",
        "index_0": "z", "index_1": "z"}
# Gains de position de l'exemple du SDK pour serrer (gripHand) : kp 1,5 N·m/rad,
# kd 0,1 N·m·s/rad (0,5 et 0,1 pour le balayage de rotateMotors).
KP, KD = 1.5, 0.1
# Capteurs de pression du SDK : 9 par main (press_sensor_state). Pas encore lus.
CAPTEURS_PRESSION = 9
# Part de la course de chaque articulation gardée loin de ses butées, dans les
# poses ouverte et fermée.
MARGE = 0.05
# Force au bout d'un doigt, estimée : le couple des flexions (1,4 N·m, URDF) sur
# la distance de l'articulation 0 au bout du doigt. L'URDF donne la première
# phalange (4,58 cm de l'articulation 0 à la 1) mais pas de repère au bout :
# la seconde est supposée aussi longue. À mesurer dans Isaac Sim (étape 3).
PHALANGE_M = 0.0458
FORCE_DOIGT_ESTIMEE_N = round(1.4 / (2 * PHALANGE_M), 1)


def articulations(cote: str = "") -> Tuple[str, ...]:
    """Les articulations des doigts d'une main (`cote` : left ou right), ou des
    deux, dans l'ordre des moteurs du SDK."""
    cotes = (cote,) if cote else COTES
    return tuple(f"{c}_hand_{d}_joint" for c in cotes for d in DOIGTS)


def pose(limites: Mapping[str, Tuple[float, float]], fermeture: float) -> Dict[str, float]:
    """Angles des doigts pour une fermeture de 0 (main ouverte) à 1 (fermée, à
    vide), d'après `limites` ({articulation : (min, max)}, celles de l'URDF).
    Ouverte : doigts tendus, angle 0 ; fermée : la butée la plus loin de 0, la
    flexion. Toujours à MARGE de la course de chaque butée. Le pouce 0, qui
    tourne le pouce plutôt qu'il ne le fléchit, reste au milieu de sa course."""
    f = min(1.0, max(0.0, float(fermeture)))
    angles = {}
    for j, (bas, haut) in limites.items():
        m = MARGE * (haut - bas)
        if j.endswith("thumb_0_joint"):
            angles[j] = (bas + haut) / 2.0
            continue
        ouvert = min(haut - m, max(bas + m, 0.0))
        ferme = haut - m if abs(haut) > abs(bas) else bas + m
        angles[j] = ouvert + f * (ferme - ouvert)
    return angles


def essai_reponse(commander: Callable[[Dict[str, float]], None],
                  mesurer: Callable[[], Mapping[str, float]],
                  attendre: Callable[[float], None],
                  limites: Mapping[str, Tuple[float, float]],
                  pas_rad: float = 0.02, seuil_rad: float = 0.005,
                  duree_s: float = 0.5,
                  depart: Optional[Callable[[], Mapping[str, float]]] = None) -> Optional[str]:
    """Les doigts répondent-ils ? Chacun, commandé de `pas_rad` vers le milieu
    de sa course (par `commander`, donc par le HAL et son garde-fou : 0,02 rad,
    sous les 0,035 qu'il permet), doit avoir bougé d'au moins `seuil_rad` après
    `duree_s` ; puis il revient où il était. Le pas part de `depart()`, les
    consignes en cours (dans le pont Isaac Sim, le garde-fou compare chaque
    consigne à la précédente acceptée), sinon de la position mesurée.
    `limites` : {articulation : (min, max)}. Rend None, ou ce qui ne va pas
    (les doigts qui ne répondent pas, ou illisibles)."""
    q0 = dict(mesurer())
    illisibles = [j for j in limites if j not in q0 or not math.isfinite(q0[j])]
    if illisibles:
        return f"doigts illisibles : {', '.join(illisibles)}"
    c0 = dict(depart()) if depart is not None else q0
    cibles = {j: c0[j] + math.copysign(pas_rad, (bas + haut) / 2.0 - c0[j])
              for j, (bas, haut) in limites.items()}
    commander(cibles)
    attendre(duree_s)
    q1 = dict(mesurer())
    commander({j: c0[j] for j in limites})
    attendre(duree_s)
    figes = [j for j in limites
             if not math.isfinite(q1.get(j, math.nan)) or abs(q1[j] - q0[j]) < seuil_rad]
    if figes:
        return (f"{len(figes)} doigt(s) sans réponse à une consigne de {pas_rad:g} rad "
                f"({', '.join(figes)}) : moins de {seuil_rad:g} rad en {duree_s:g} s")
    return None
