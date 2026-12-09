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
from dataclasses import dataclass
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


# Serrer un carton entre deux paumes Dex3-1 (étape 3, docs/validation_dex3.md §7).
# Le pouce dépasse de la face de la paume d'au moins 3,7 cm, où qu'il soit
# (maillages de l'URDF) : la paume ne touche une face à plat que si le pouce
# passe au-delà d'une arête de l'objet. Repère de la paume ({cote}_hand_palm_link) :
# x le long de la main vers les doigts, z sa largeur (index en haut, majeur en
# bas), la face de la paume à DEMI_PAUME_M de son plan médian (côté -y à gauche,
# +y à droite), longue de PAUME_X_M et large de 2 × PAUME_Z_M (boîte englobante
# du maillage de la paume, unitree_ros).
DEMI_PAUME_M = 0.0203
PAUME_X_M, PAUME_Z_M = 0.0867, 0.0439


@dataclass(frozen=True)
class PriseDex3:
    """Une façon de serrer un carton entre les mains.
    `contact_m` : (x, z) du centre de la paume en contact, repère de la paume
    (ChaineBras.bout_m, bout_z_m) ; `pouce` : pouce 0, 1 et 2 de la main gauche
    (la droite en miroir, miroir()) ; `face_avant_m` : où la face du carton côté
    robot passe le long de la paume (A : le pouce derrière elle ; None : la
    paume centrée sur le carton en profondeur) ; `degagement_m` : de combien
    l'axe de la paume passe au-dessus du dessus du carton (A' : le pouce
    au-dessus ; None : la paume plus bas, sur le flanc).
    `doigts` : index 0 et 1, majeur 0 et 1 de la main gauche, commandés (None :
    la pose ouverte) ; `saillie_m` : le plan de contact au-delà de la face de la
    paume (0 : la paume touche ; C : les bouts des doigts et du pouce) ; avec
    une saillie, `contact_m` est le centre des contacts dans ce plan."""
    nom: str
    contact_m: Tuple[float, float]
    pouce: Tuple[float, float, float]
    face_avant_m: Optional[float]
    degagement_m: Optional[float]
    texte: str
    doigts: Optional[Tuple[float, float, float, float]] = None
    saillie_m: float = 0.0


# A : le pouce tourné vers l'intérieur derrière l'arête côté robot ; tout le
# pouce, base comprise, s'arrête à 3,56 cm le long de la paume (maillages) :
# la face avant à 4,6 cm, 1 cm de jeu, et 4,1 cm de paume au contact.
# A' : le pouce replié vers le haut (3,7 cm de saillie) ; son point le plus bas,
# 1,49 cm sous l'axe de la paume : l'axe 2,5 cm au-dessus du carton, le pouce à
# 1 cm au-dessus de lui, et une bande de paume de 1,9 cm de haut au contact.
PRISES = {
    "A": PriseDex3("A", (round((0.046 + PAUME_X_M) / 2, 4), 0.0), (0.0, -0.30, 0.09), 0.046,
                   None, "paume à plat sur le flanc, pouce derrière l'arête côté robot"),
    "A'": PriseDex3("A'", (round(PAUME_X_M / 2, 4), round(-(PAUME_Z_M + 0.025) / 2, 4)),
                    (-0.94, 0.90, 0.80), None, 0.025,
                    "paume à plat sur le haut du flanc, pouce au-dessus de l'arête du haut"),
    # C : un trépied sur le flanc, la paume à 5,1 cm de lui (maillages,
    # docs/validation_dex3.md §8) : le bout du pouce (0,020 ; 0,010), ceux de
    # l'index et du majeur (0,140 ; ±0,028), seuls dans un même plan à 5,1 cm de
    # la face de la paume ; le reste du pouce à 3 mm au moins, les phalanges 0
    # aussi. Le frottement retient la rotation au bout de leurs bras de levier
    # (6 cm en moyenne autour du centre), pas par une paume presque ponctuelle.
    # Doigts au contact à (-0,675 ; -0,35) rad, commandés 0,10 et 0,04 rad plus
    # fléchis : la précharge, ~2,5 N par bout au kp de KP (0,062 et 0,026 N·m
    # par N de contact sur leurs deux articulations).
    "C": PriseDex3("C", (0.100, 0.002), (-0.94, 0.16, 1.59), None, None,
                   "trépied : bouts du pouce, de l'index et du majeur sur le flanc, paume à 5,1 cm",
                   doigts=(-0.78, -0.39, -0.78, -0.39), saillie_m=0.051),
    # D : A, plus les bouts de l'index et du majeur appuyés sur le flanc devant la
    # paume (docs/validation_dex3.md §9.5). La paume posée comme A (pouce
    # derrière l'arête côté robot) ; les doigts commandés à (-0,26 ; -0,36) rad :
    # repoussés par le flanc, ils s'arrêtent vers (-0,065 ; -0,26), leurs bouts
    # dans le plan de la paume à (16,3 ; ±2,8) cm (maillages), ~3,5 N chacun au kp
    # de KP (0,29 et 0,15 N·m) : un contact étalé sur ~11 cm, de la paume au milieu
    # du carton, là où A ne touchait que par 3 à 4 cm de paume au bord. Point de
    # contact (lecture de l'OS) entre la paume et les bouts, là où porte le serrage.
    "D": PriseDex3("D", (0.120, 0.0), (0.0, -0.30, 0.09), 0.046, None,
                   "paume à plat sur le flanc et bouts de l'index et du majeur appuyés devant elle, "
                   "pouce derrière l'arête côté robot",
                   doigts=(-0.26, -0.36, -0.26, -0.36)),
}


def miroir(cote: str, angles_gauche: Mapping[str, float]) -> Dict[str, float]:
    """Les angles `angles_gauche` ({doigt : angle}, DOIGTS) pour la main `cote` :
    la main droite est le miroir de la gauche (plan sagittal) ; le pouce 0
    tourne autour de y, perpendiculaire à ce plan, et garde son angle, les
    flexions (axe z) changent de signe (limites de l'URDF, en miroir)."""
    signe = 1.0 if cote == "left" else -1.0
    return {f"{cote}_hand_{d}_joint": (a if AXES[d] == "y" else signe * a)
            for d, a in angles_gauche.items()}


def pose_prise(prise: PriseDex3, limites: Mapping[str, Tuple[float, float]]) -> Dict[str, float]:
    """Les 14 doigts pour serrer selon `prise` : le pouce à sa pose, index et
    majeur à `prise.doigts`, sinon à la pose ouverte (pose(limites, 0) :
    tendus, à MARGE de leur butée ; leur bout reste alors 4 à 5 mm en retrait
    de la face de la paume, maillages : ils ne touchent pas un flanc que la
    paume touche) ; chaque angle ramené dans ses limites à MARGE près."""
    angles = pose(limites, 0.0)
    for cote in COTES:
        angles.update(miroir(cote, dict(zip(("thumb_0", "thumb_1", "thumb_2"), prise.pouce))))
        if prise.doigts is not None:
            angles.update(miroir(cote, dict(zip(("index_0", "index_1", "middle_0", "middle_1"),
                                                prise.doigts))))
    sortie = {}
    for j, v in angles.items():
        bas, haut = limites[j]
        m = MARGE * (haut - bas)
        sortie[j] = min(haut - m, max(bas + m, v))
    return sortie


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
