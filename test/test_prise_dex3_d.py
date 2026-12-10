"""
Mains Dex3-1 : la prise D, la paume à plat sur le flanc (comme A) et les bouts
de l'index et du majeur appuyés devant elle (docs/validation_dex3.md, §9.5) ;
et la tenue après le levage, au banc W7 (§9.3), sans GPU.

  1. la prise : pouce de A, doigts commandés à (-0,26 ; -0,36), dans leurs
     limites, la main droite en miroir ; la paume posée exactement comme A ;
     A, A' et C inchangées ;
  2. la géométrie, par la cinématique de l'URDF officiel et le bout relevé sur
     les maillages : repoussés par le flanc, les doigts s'arrêtent vers
     (-0,065 ; -0,26), leurs bouts dans le plan de la paume à (16,3 ; ±2,8) cm,
     ~3,5 N chacun au kp des doigts ; libres, ils dépassent le plan de 2 cm ;
  3. sur le carton : les bouts à 11,8 cm de la face avant (1,8 cm au-delà du
     centre de gravité), sous l'arête du haut ; D atteignable au poste du banc ;
  4. les consignes du banc pour D, rejouées sur le HAL du pont : jamais
     refusées par les deux garde-fous, doigts suivis, en retard, ou arrêtés
     par le flanc ;
  5. la tenue : le carton levé doit s'arrêter dans les mains (0,5°/s au plus
     la dernière seconde), à 3° au plus ; sinon 0 ;
  6. W7 : la tenue de 2 s après le levage, jugée ainsi ; les quatre prises.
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
# Le point du bout de l'index (et du majeur) qui touche le flanc à la pose
# d'arrêt, dans le repère de sa phalange 1 : relevé une fois sur les maillages
# unitree_ros (BSD-3, non versionnés : urdf/meshes/README.md).
BOUT_D = np.array([0.0432, -0.0055, -0.0004])
# La pose où le flanc arrête les doigts commandés par D (index 0, index 1 ;
# majeur pareil) : celle qui minimise l'énergie des deux ressorts kp, le bout
# dans le plan de la paume (calcul sur les maillages, au pas de 0,005 rad).
ARRET_D = (-0.065, -0.26)


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


limites = {d.joint_id: (d.limits.pos_min, d.limits.pos_max)
           for d in build_g1_joint_definitions("29dof_dex3")}
couple_max = {d.joint_id: d.limits.torque_max for d in build_g1_joint_definitions("29dof_dex3")}
doigts = dex3.articulations()
course = {j: limites[j] for j in doigts}
A, A2, C, D = (dex3.PRISES[k] for k in ("A", "A'", "C", "D"))

section("1. La prise D")
pose = dex3.pose_prise(D, course)
marges = [min(v - course[j][0], course[j][1] - v) / (course[j][1] - course[j][0]) for j, v in pose.items()]
gauche = {j.replace("left_hand_", "").replace("_joint", ""): v for j, v in pose.items()
          if j.startswith("left")}
check("D : le pouce de A (0 ; -0,30 ; 0,09), index et majeur (-0,26 ; -0,36) commandés, chacun à au "
      "moins 5 % de ses butées ; la main droite en miroir ; la paume au contact (pas de saillie)",
      gauche == {"thumb_0": 0.0, "thumb_1": -0.30, "thumb_2": 0.09, "middle_0": -0.26,
                 "middle_1": -0.36, "index_0": -0.26, "index_1": -0.36}
      and D.pouce == A.pouce and min(marges) >= dex3.MARGE - 1e-9 and D.saillie_m == 0.0
      and all(abs(pose[j] - v) < 1e-12 for j, v in dex3.miroir("right", gauche).items()))
ca, cd = (B.cibles_contact(p, np.array([B.X_CARTON, 0.0, 0.15]), np.eye(3)) for p in (A, D))
check("La paume de D posée exactement comme celle de A (face avant du carton à 4,6 cm le long de la "
      "paume, même hauteur, même orientation) ; seul le point suivi change (12 cm, entre paume et bouts)",
      D.face_avant_m == A.face_avant_m and D.degagement_m is None and D.contact_m == (0.120, 0.0)
      and all(np.allclose(cd[c][0] - D.contact_m[0] * cd[c][2], ca[c][0] - A.contact_m[0] * ca[c][2])
              and np.allclose(cd[c][1], ca[c][1]) and np.allclose(cd[c][2], ca[c][2])
              for c in ("left", "right")))
check("A, A' et C inchangées", A.doigts is None and A2.doigts is None and A.contact_m == (0.0663, 0.0)
      and C.doigts == (-0.78, -0.39, -0.78, -0.39) and C.saillie_m == 0.051)

section("2. Les bouts des doigts sur le flanc (URDF officiel, bout relevé sur les maillages)")
urdf = ET.parse(RACINE / "axis_os" / "hal" / "drivers" / "unitree_g1" / "urdf" /
                "g1_29dof_with_hand_rev_1_0.urdf").getroot()
art = {j.get("name"): (np.array([float(v) for v in j.find("origin").get("xyz").split()]),
                       np.array([float(v) for v in j.find("axis").get("xyz").split()]))
       for j in urdf.findall("joint") if j.get("name", "").startswith("left_hand_")
       and j.get("type") == "revolute"}


def rot(axe, a):
    k = np.asarray(axe, dtype=float)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def chaine_doigt(noms, angles, point):
    """Le point (repère de la dernière phalange) et les articulations (position,
    axe), repère de la paume."""
    R, p, arts = np.eye(3), np.zeros(3), []
    for j, a in zip(noms, angles):
        o, axe = art[j]
        p = p + R @ o
        arts.append((p.copy(), R @ axe))
        R = R @ rot(axe, a)
    return p + R @ point, arts


plan = -dex3.DEMI_PAUME_M
INDEX = ("left_hand_index_0_joint", "left_hand_index_1_joint")
MAJEUR = ("left_hand_middle_0_joint", "left_hand_middle_1_joint")
bi, arts_i = chaine_doigt(INDEX, ARRET_D, BOUT_D)
bm, _ = chaine_doigt(MAJEUR, ARRET_D, BOUT_D)
check(f"Arrêtés à (-0,065 ; -0,26), les bouts de l'index et du majeur dans le plan de la paume à 1 mm "
      f"près (y {bi[1]:+.4f} et {bm[1]:+.4f}, plan {plan:+.4f}), à x {100 * bi[0]:.1f} cm, z "
      f"{100 * bi[2]:+.1f} et {100 * bm[2]:+.1f} cm",
      all(abs(b[1] - plan) < 0.001 for b in (bi, bm)) and 0.160 < bi[0] < 0.167
      and abs(bi[2] - 0.028) < 0.003 and abs(bm[2] + 0.028) < 0.003)
libre, _ = chaine_doigt(INDEX, D.doigts[:2], BOUT_D)
check(f"Libres, à la commande, ils dépassent le plan de {1000 * (plan - libre[1]):.0f} mm : la course de "
      f"la précharge, au-delà de la paume qui touche", 0.015 < plan - libre[1] < 0.025)
tau = [dex3.KP * (a - c) for a, c in zip(ARRET_D, D.doigts[:2])]
f_ = [t / abs(bi[0] - pos[0]) for t, (pos, _) in zip(tau, arts_i)]
check(f"Au kp de {dex3.KP:g} : couples {tau[0]:.2f} et {tau[1]:.2f} N·m (≤ 0,5, l'URDF en permet "
      f"{couple_max['left_hand_index_0_joint']:g}) ; force au bout {f_[0]:.1f} et {f_[1]:.1f} N d'après "
      f"chacune de ses deux articulations (2,5 à 5 N, à 15 % l'une de l'autre)",
      all(0.0 < t <= 0.5 for t in tau) and all(2.5 <= f <= 5.0 for f in f_)
      and abs(f_[0] - f_[1]) <= 0.15 * max(f_)
      and all(abs(a - c) < couple_max[j] / dex3.KP for a, c, j in
              zip(ARRET_D, D.doigts[:2], ("left_hand_index_0_joint", "left_hand_index_1_joint"))))

section("3. Sur le carton, et au poste du banc")
devant = bi[0] - D.face_avant_m
check(f"Les bouts à {100 * devant:.1f} cm de la face avant du carton ({100 * (devant - B.PROFONDEUR / 2):+.1f} "
      f"cm du centre de gravité, {100 * (B.PROFONDEUR - devant):.1f} cm de la face arrière), à "
      f"{100 * (B.HAUT_A_M + bm[2]):.1f} et {100 * (B.HAUT_A_M + bi[2]):.1f} cm au-dessus du centre "
      f"(l'arête du haut à {100 * B.HAUTEUR / 2:.0f}) : de la paume au milieu du carton",
      0.10 < devant < B.PROFONDEUR - 0.03 and B.HAUT_A_M + bi[2] < B.HAUTEUR / 2 - 0.012)
mp = ModeleBras(URDF_G1_29DOF_DEX3, main="hand_palm_link", doigts=pose).au_contact(*D.contact_m)
ok_ik, details = True, []
for z in (0.13, 0.15, 0.17):
    cibles = B.cibles_contact(D, np.array([B.X_CARTON, 0.0, z]), np.eye(3))
    for cote, chaine in (("left", mp.gauche), ("right", mp.droite)):
        point, n, avant = cibles[cote]
        sol, err = B.ik_main(chaine, cote, point, n, avant, {})
        if sol is None:
            ok_ik = False
            details.append(f"{cote} z {z} : {100 * err:.1f} cm")
            continue
        marge = min(min(v - chaine.bornes[j][0], chaine.bornes[j][1] - v) for j, v in sol.items())
        _, rr = chaine.pose(sol)
        angle_n = math.degrees(math.acos(min(1.0, float(B.normale_paume(cote, rr) @ n))))
        ok_ik &= marge >= 0.3 and angle_n < 3.0
        details.append(f"{cote} z {z} : marge {marge:.2f} rad, normale à {angle_n:.1f}°")
check("D atteignable au poste du banc (carton 0,40 m devant, centre 13 à 17 cm au-dessus du bassin) : "
      "marges aux butées ≥ 0,3 rad, paume face au flanc à 3° près", ok_ik, "; ".join(details))

section("4. Les consignes du banc pour D, rejouées sur le HAL du pont")


def rejouer(mesure):
    """Garde → pose de D → approche, serrage enfoncé, levage, repose, ouverture
    → garde. `mesure` : None (garde-fou d'avant seul), « suivie », « en
    retard » (la consigne d'avant) ou « arrêtée » (les doigts ne passent pas
    la pose d'arrêt du flanc, comme sur le carton)."""
    hal = UnitreeG1HAL(backend="sim", variante="29dof_dex3")
    with contextlib.redirect_stdout(io.StringIO()):
        hal.initialize_all()
    bras_j = B.bras("left") + B.bras("right")
    consigne = {j: 0.0 for j in bras_j + tuple(doigts)}
    precedente = dict(consigne)
    arret = dex3.pose_prise(dex3.PriseDex3("arrêt", D.contact_m, D.pouce, None, None, "",
                                           doigts=ARRET_D * 2), course)

    def lu(j):
        if mesure == "suivie":
            return consigne[j]
        if mesure == "en retard":
            return precedente[j]
        v, a = consigne[j], arret[j]          # arrêtée : pas plus fléchi que l'arrêt
        return v if ("index" not in j and "middle" not in j) or abs(v) <= abs(a) else a

    if mesure is not None:
        for j in doigts:
            hal.get_actuator(j).brancher_mesure(lambda j=j: (lu(j), 0.0), dex3.KP)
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
        cibles = B.cibles_contact(D, np.array([B.X_CARTON, 0.0, 0.15 + haut]), np.eye(3), ecart_m=ecart)
        but = {}
        for cote, chaine in (("left", mp.gauche), ("right", mp.droite)):
            sol, _ = B.ik_main(chaine, cote, *cibles[cote], depart)
            but.update(sol or {})
        depart = dict(but)
        aller(but)
    aller(garde)
    return compte


r = {k: rejouer(k) for k in (None, "suivie", "en retard", "arrêtée")}
check(f"Consignes de D (garde, pose, approche, serrage, levage, repose, ouverture) : {r[None]['envois']} "
      f"envois, refusés : {r[None]['refus']} par le garde-fou d'avant ; avec celui de la position "
      f"mesurée, {r['suivie']['refus']} doigts suivis, {r['en retard']['refus']} en retard d'un pas, "
      f"{r['arrêtée']['refus']} arrêtés par le flanc",
      all(v["refus"] == 0 for v in r.values()) and r[None]["envois"] > 150)

section("5. La tenue après le levage")
L = B.LEVAGE_M
cas = [((0.6 * L - 0.001, 0.0, 0.0), False, "n'a pas suivi"),
       ((L, math.radians(2.0), math.radians(0.6)), False, "tourne encore"),
       ((L, math.radians(3.3), math.radians(0.1)), False, "au-delà de 3°"),
       ((L, math.radians(2.9), math.radians(-0.4)), True, "arrêté à +2.90°"),
       ((L, math.radians(-0.2), 0.0), True, "arrêté à -0.20°")]
res = [(B.jugement_levage(*a), ok, mot) for a, ok, mot in cas]
check("Levé de moins de 3 cm, ou tournant encore de plus de 0,5°/s, ou arrêté au-delà de 3° : 0 retenu, "
      "la raison dite ; arrêté à 2,9° (balancement fini) ou à -0,2° : l'essai de couple part de là",
      all(j[0] is ok and mot in j[1] for j, ok, mot in res), str([j for j, _, _ in res]))
rel = [(0.01 * k, math.radians(3.0) * (1.0 - math.exp(-0.01 * k / 0.3))) for k in range(201)]
v_fin = B.vitesse_fin(rel)
check(f"Vitesse de la dernière seconde : un balancement amorti (3°, 0,3 s) donne {math.degrees(v_fin):.2f}°/s "
      f"au bout de 2 s (arrêté : sous {B.BALANCEMENT_DEG_S:g}°/s) ; un glissement de 1°/s, 1°/s ; moins de "
      f"deux relevés : 0",
      0.0 < math.degrees(v_fin) < B.BALANCEMENT_DEG_S
      and abs(math.degrees(B.vitesse_fin([(0.01 * k, math.radians(0.01 * k)) for k in range(201)])) - 1.0) < 1e-9
      and B.vitesse_fin([(0.0, 1.0)]) == 0.0 and (B.TENUE_S, B.BALANCEMENT_DEG_S, B.POSE_MAX_DEG) == (2.0, 0.5, 3.0))

section("6. W7")
W7 = (RACINE / "sim" / "validation" / "test_isaac_w7_dex3_prise.py").read_text(encoding="utf-8")
levage = W7[W7.find('etat["phase"] = "levage"'):W7.find('etat["phase"] = "couple"')]
check("W7 : après le levage, le carton tenu B.TENUE_S, sa rotation relevée, jugé par jugement_levage sur "
      "la vitesse de la dernière seconde ; l'ancienne règle (1° au levage : 0) retirée ; quatre prises",
      'etat["phase"] = "tenue"' in levage and "while sim_t[0] - t0 < B.TENUE_S" in levage
      and "releve_tenue.append((sim_t[0], rot))" in levage
      and "B.jugement_levage(leve, tourne, B.vitesse_fin(releve_tenue))" in levage
      and "if not tient:" in levage and "B.GLISSEMENT_DEG" not in W7
      and "for nom_prise, prise in dex3.PRISES.items():" in W7 and list(dex3.PRISES) == ["A", "A'", "C", "D"])
compile(W7, "test_isaac_w7_dex3_prise.py", "exec")

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
