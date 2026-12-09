"""
Mains Dex3-1 : la prise C, un trépied du pouce, de l'index et du majeur sur le
flanc, la paume à 5,1 cm (docs/validation_dex3.md, §8), sans GPU.

  1. la prise : pouce et doigts à leurs poses, dans leurs limites, la main
     droite en miroir ; A et A' inchangées ;
  2. la géométrie, par la cinématique de l'URDF officiel (origines et axes des
     articulations des doigts) et les bouts relevés sur les maillages : à la
     pose de contact, les bouts du pouce, de l'index et du majeur dans un même
     plan, à 5,1 cm de la face de la paume ; commandés plus fléchis, les doigts
     vont au-delà (la précharge) ; le centre du trépied au point de contact de
     la prise, ses bras de levier ;
  3. les mains au poste du banc : C atteignable, le centre du trépied au
     milieu du carton en profondeur, 3 cm au-dessus de son centre ;
  4. les consignes du banc pour C, rejouées sur le HAL du pont : jamais
     refusées, ni par le garde-fou d'avant, ni par celui de la position
     mesurée (suivie à la perfection, ou en retard d'un pas) ;
  5. l'essai de couple note la rotation au couple du critère et ce qu'il en
     reste ;
  6. W7 : les trois prises, le relevé (forces dans toutes les directions,
     points de contact, couples des doigts vrais et estimés), la rotation
     relevée pendant le levage, les limites jugées sur les couples vrais.
"""
import contextlib
import io
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(RACINE / "sim" / "validation"))

from axis_os.hal.core.types import ActuatorCommand, ControlMode, HALStatus  # noqa: E402
from axis_os.hal.drivers.unitree_g1 import dex3  # noqa: E402
from axis_os.hal.drivers.unitree_g1.robot import UnitreeG1HAL, build_g1_joint_definitions  # noqa: E402
from axis_os.services.manipulation.cinematique import ModeleBras, URDF_G1_29DOF_DEX3  # noqa: E402
import banc_dex3_prise as B  # noqa: E402

FAIL = 0
# Bouts relevés une fois sur les maillages unitree_ros (BSD-3, non versionnés :
# urdf/meshes/README.md), dans le repère de leur phalange : le point de l'index
# (et du majeur) et du pouce qui touche le plan du trépied à la pose de contact.
BOUT_DOIGT = np.array([0.0511, -0.0002, -0.0002])
BOUT_POUCE = np.array([-0.0069, 0.0012, 0.0099])
# Pose de contact des doigts (index 0, index 1 ; majeur pareil), C les commande
# plus fléchis de la précharge.
CONTACT_DOIGTS = (-0.675, -0.35)


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


limites = {d.joint_id: (d.limits.pos_min, d.limits.pos_max)
           for d in build_g1_joint_definitions("29dof_dex3")}
doigts = dex3.articulations()
course = {j: limites[j] for j in doigts}
C, A, A2 = dex3.PRISES["C"], dex3.PRISES["A"], dex3.PRISES["A'"]

section("1. La prise C")
pose = dex3.pose_prise(C, course)
marges = [min(v - course[j][0], course[j][1] - v) / (course[j][1] - course[j][0]) for j, v in pose.items()]
gauche = {j.replace("left_hand_", "").replace("_joint", ""): v for j, v in pose.items()
          if j.startswith("left")}
check("C : pouce (-0,94 ; 0,16 ; 1,59), index et majeur (-0,78 ; -0,39) commandés, chacun à au moins "
      "5 % de ses butées ; la main droite en miroir ; plan de contact à 5,1 cm de la face de la paume",
      gauche == {"thumb_0": -0.94, "thumb_1": 0.16, "thumb_2": 1.59, "middle_0": -0.78, "middle_1": -0.39,
                 "index_0": -0.78, "index_1": -0.39}
      and min(marges) >= dex3.MARGE - 1e-9 and C.saillie_m == 0.051
      and all(abs(pose[j] - v) < 1e-12 for j, v in dex3.miroir("right", gauche).items()))
check("A et A' inchangées : doigts à la pose ouverte, la paume au contact",
      A.doigts is None and A2.doigts is None and A.saillie_m == 0.0 and A2.saillie_m == 0.0
      and all(abs(dex3.pose_prise(A, course)[j] - dex3.pose(course, 0.0)[j]) < 1e-12
              for j in doigts if "index" in j or "middle" in j))

section("2. La géométrie du trépied (URDF officiel, bouts relevés sur les maillages)")
urdf = ET.parse(RACINE / "axis_os" / "hal" / "drivers" / "unitree_g1" / "urdf" /
                "g1_29dof_with_hand_rev_1_0.urdf").getroot()
art = {j.get("name"): (np.array([float(v) for v in j.find("origin").get("xyz").split()]),
                       np.array([float(v) for v in j.find("axis").get("xyz").split()]))
       for j in urdf.findall("joint") if j.get("name", "").startswith("left_hand_")
       and j.get("type") == "revolute"}


def rot(axe, a):
    """Rotation d'angle a autour de l'axe unitaire (Rodrigues)."""
    k = np.asarray(axe, dtype=float)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def bout(chaine, angles, point):
    """Le point (repère de la dernière phalange) dans le repère de la paume."""
    R, p = np.eye(3), np.zeros(3)
    for j, a in zip(chaine, angles):
        o, axe = art[j]
        p = p + R @ o
        R = R @ rot(axe, a)
    return p + R @ point


POUCE = ("left_hand_thumb_0_joint", "left_hand_thumb_1_joint", "left_hand_thumb_2_joint")
INDEX = ("left_hand_index_0_joint", "left_hand_index_1_joint")
MAJEUR = ("left_hand_middle_0_joint", "left_hand_middle_1_joint")
plan = -dex3.DEMI_PAUME_M - C.saillie_m
p_pouce = bout(POUCE, C.pouce, BOUT_POUCE)
p_index = bout(INDEX, CONTACT_DOIGTS, BOUT_DOIGT)
p_majeur = bout(MAJEUR, CONTACT_DOIGTS, BOUT_DOIGT)
check(f"À la pose de contact, les trois bouts dans le plan à {100 * C.saillie_m:.1f} cm de la face de "
      f"la paume, à 1 mm près : pouce y {p_pouce[1]:+.4f}, index {p_index[1]:+.4f}, majeur "
      f"{p_majeur[1]:+.4f} (plan {plan:+.4f})",
      all(abs(p[1] - plan) < 0.001 for p in (p_pouce, p_index, p_majeur)))
i_cmd = bout(INDEX, C.doigts[:2], BOUT_DOIGT)
check(f"Commandés (-0,78 ; -0,39), les bouts des doigts vont {1000 * (plan - i_cmd[1]):.1f} mm au-delà "
      f"du plan : la précharge (≈ 2,5 N au kp {dex3.KP:g})", 0.004 < plan - i_cmd[1] < 0.009)
tri = np.array([[p[0], p[2]] for p in (p_pouce, p_index, p_majeur)])
centre = tri.mean(axis=0)
levier = float(np.mean(np.linalg.norm(tri - centre, axis=1)))
check(f"Le centre du trépied ({100 * centre[0]:.1f} ; {100 * centre[1]:+.1f}) cm est le point de "
      f"contact de la prise à 3 mm près ; bras de levier moyen {100 * levier:.1f} cm (la paume Dex3-1 : "
      f"{1000 * 0.003:g} mm de rayon de torsion)",
      np.linalg.norm(centre - np.array(C.contact_m)) < 0.003 and levier > 0.05)

section("3. Les mains au poste du banc")
mp = ModeleBras(URDF_G1_29DOF_DEX3, main="hand_palm_link", doigts=pose).au_contact(*C.contact_m)
ok_ik, details = True, []
for z in (0.13, 0.15, 0.17):
    centre_c = np.array([B.X_CARTON, 0.0, z])
    cibles = B.cibles_contact(C, centre_c, np.eye(3))
    for cote, signe, chaine in (("left", 1.0, mp.gauche), ("right", -1.0, mp.droite)):
        point, n, avant = cibles[cote]
        attendu = centre_c + np.array([0.0, signe * (B.LARGEUR / 2 + dex3.DEMI_PAUME_M + C.saillie_m),
                                       B.HAUT_C_M])
        sol, err = B.ik_main(chaine, cote, point, n, avant, {})
        if sol is None or not np.allclose(point, attendu):
            ok_ik = False
            details.append(f"{cote} z {z} : {100 * err:.1f} cm")
            continue
        marge = min(min(v - chaine.bornes[j][0], chaine.bornes[j][1] - v) for j, v in sol.items())
        _, rr = chaine.pose(sol)
        angle_n = math.degrees(math.acos(min(1.0, float(B.normale_paume(cote, rr) @ n))))
        ok_ik &= marge >= 0.3 and angle_n < 3.0
        details.append(f"{cote} z {z} : marge {marge:.2f} rad, normale à {angle_n:.1f}°")
check("C atteignable au poste du banc (carton 0,40 m devant, centre 13 à 17 cm au-dessus du bassin) : le "
      "centre du trépied au milieu du carton en profondeur, 3 cm au-dessus de son centre, le plan du "
      "trépied sur le flanc ; marges aux butées ≥ 0,3 rad, paume face au flanc à 3° près",
      ok_ik, "; ".join(details))

section("4. Les consignes du banc pour C, rejouées sur le HAL du pont")


def rejouer(mesure):
    """Garde → pose de C → approche, serrage enfoncé, levage, repose, ouverture
    → garde, au pas du banc. `mesure` : None (garde-fou d'avant seul),
    « parfaite » ou « en retard » (la position mesurée vaut la consigne
    acceptée, ou celle d'avant)."""
    hal = UnitreeG1HAL(backend="sim", variante="29dof_dex3")
    with contextlib.redirect_stdout(io.StringIO()):
        hal.initialize_all()
    bras_j = B.bras("left") + B.bras("right")
    consigne = {j: 0.0 for j in bras_j + tuple(doigts)}
    precedente = dict(consigne)
    if mesure is not None:
        for j in doigts:
            src = consigne if mesure == "parfaite" else precedente
            hal.get_actuator(j).brancher_mesure(lambda j=j, src=src: (src[j], 0.0), dex3.KP)
    compte = {"envois": 0, "refus": 0}

    def aller(but, pas_bras=0.02, pas_doigts=0.03):
        while True:
            reste = 0.0
            precedente.update(consigne)
            for j, v in but.items():
                pas = pas_doigts if "hand" in j else pas_bras
                e = v - consigne[j]
                consigne[j] += max(-pas, min(pas, e))
                reste = max(reste, abs(e))
            with contextlib.redirect_stdout(io.StringIO()):
                st = hal.send_joint_commands(
                    {j: ActuatorCommand(mode=ControlMode.POSITION, position=v) for j, v in consigne.items()})
            compte["envois"] += 1
            compte["refus"] += sum(1 for v in st.values() if v != HALStatus.OK)
            if reste < 1e-9:
                return

    garde = {j: B.GARDE.get(j, 0.0) for j in bras_j}
    aller({**garde, **pose})
    depart = {}
    for ecart, haut in ((0.08, 0.0), (0.03, 0.0), (-0.05, 0.0), (-0.05, 0.05), (-0.05, 0.0), (0.08, 0.0)):
        cibles = B.cibles_contact(C, np.array([B.X_CARTON, 0.0, 0.15 + haut]), np.eye(3), ecart_m=ecart)
        but = {}
        for cote, chaine in (("left", mp.gauche), ("right", mp.droite)):
            sol, _ = B.ik_main(chaine, cote, *cibles[cote], depart)
            but.update(sol or {})
        depart = dict(but)
        aller(but)
    aller(garde)
    return compte


r0, r1, r2 = rejouer(None), rejouer("parfaite"), rejouer("en retard")
check(f"Consignes de C (garde, pose, approche, serrage, levage, repose, ouverture) : {r0['envois']} "
      f"envois, refusés : {r0['refus']} par le garde-fou d'avant, {r1['refus']} et {r2['refus']} avec "
      f"celui de la position mesurée (suivie, en retard d'un pas)",
      r0["refus"] == r1["refus"] == r2["refus"] == 0 and r0["envois"] > 150)

section("5. L'essai de couple : rotation au critère, et ce qu'il en reste")
e = B.EssaiCouple()
rot_, t = 0.0, 0.0
while not e.fini and t < 120.0:
    c = e.pas(t, rot_)
    rot_ = math.radians(1.5) * c / 0.5                 # souple : 1,5° à 0,5 N·m, et revient
    t += 0.02
check(f"Prise souple : à {e.couple_repere:.2f} N·m, rotation {math.degrees(e.au_repere[1]):+.2f}° et "
      f"{math.degrees(e.au_repere[-1]):+.2f}° ; rien ne reste, le couple revenu à 0 ; le glissement "
      f"jugé à 1° comme avant (à {e.glissements[1]:.3f} N·m)",
      abs(math.degrees(e.au_repere[1]) - 0.78) < 0.05 and abs(math.degrees(e.au_repere[-1]) + 0.78) < 0.05
      and set(e.residus) == {1, -1} and all(abs(v) < 1e-9 for v in e.residus.values())
      and abs(e.glissements[1] - 0.333) < 0.01
      and abs(e.couple_repere - B.CRITERE * B.POUSSEE_PAS_NM) < 1e-12)

section("6. W7")
W7 = (RACINE / "sim" / "validation" / "test_isaac_w7_dex3_prise.py").read_text(encoding="utf-8")
levage = W7[W7.find('etat["phase"] = "levage"'):W7.find("leve = float(carton.get_world_pose()")]
check("W7 : les trois prises de dex3.PRISES ; contacts de chaque partie (normale et totale) et points des "
      "paumes au relevé et au journal ; rotation relevée pendant le levage ; rotation au critère dite ; "
      "limites de l'URDF jugées sur les couples vrais, estimés gardés pour la lecture de l'OS",
      "for nom_prise, prise in dex3.PRISES.items():" in W7
      and all(k in B.COLONNES for k in ("paume_g_tot_n", "pouce_d_tot_n", "points_paume_g",
                                         "etendue_paume_d_m", "couple_doigts_max_nm",
                                         "couple_doigts_estime_max_nm"))
      and "rotation_relative(rc_s, rm_s)" in levage and "etat.update(rot=rot, rot_carton=rot_c)" in levage
      and "essai.au_repere" in W7 and "hors.relever(sim_t[0], etat[\"phase\"], st.joint_pos, st.joint_vel, tau_v)" in W7
      and "bridge.couples_vrais()" in W7 and "self.totaux, self.points = totaux, points" in W7)

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
