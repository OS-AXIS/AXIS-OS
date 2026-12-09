"""
Le G1 29 DOF équipé de mains Dex3-1 (43 articulations), étape 1 : son URDF, ses
limites sous le JointSafetyGuard, le banc Isaac W6 (debout, marche de 4 m,
mains ouvertes puis fermées à vide) et son option de lancement
(docs/validation_dex3.md).

Vérifié ici, sans Isaac Sim :
  1. l'URDF Dex3-1 inclus : source et licence déclarées (unitree_ros,
     BSD-3, la licence d'Unitree déjà incluse), ses 43 articulations, ses
     maillages tous dans le dossier que l'installateur copie ;
  2. le HAL, variante 29dof_dex3 : les 29 articulations du corps identiques à
     la variante 29dof (inchangée), les 14 des doigts avec les limites de
     l'URDF, groupe OTHER (ni move_arms, ni move_legs) ; conventions de signe
     non vérifiées (refusées sur un robot réel, comme les six du 29 DOF) ;
  3. le JointSafetyGuard sur les doigts : hors de la course, trop loin de la
     position (couple_max / 40), trop vite, trop de couple : refusé ;
  4. dex3.pose : mains ouvertes et fermées dans les limites, à 5 % des
     butées, en miroir ;
  5. banc_dex3 : le relevé de ce qui sort des limites, le verdict ;
  6. le banc W6 et son lancement : les doigts commandés par le HAL (jamais
     directement dans Isaac), dans l'envoi de la marche ; 4 m ; les paumes
     caoutchouc toujours par défaut (W5, inchangé).
"""
import math
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(RACINE / "sim" / "validation"))

from axis_os.hal.core.types import ActuatorCommand, ControlMode, HALStatus, JointGroup  # noqa: E402
from axis_os.hal.drivers.unitree_g1 import dex3  # noqa: E402
from axis_os.hal.drivers.unitree_g1.conventions import conventions_pour  # noqa: E402
from axis_os.hal.drivers.unitree_g1.robot import (  # noqa: E402
    UnitreeG1HAL, build_g1_joint_definitions,
)
import banc_dex3 as B  # noqa: E402

FAIL = 0
URDF = RACINE / "axis_os" / "hal" / "drivers" / "unitree_g1" / "urdf"


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


section("1. L'URDF Dex3-1 : source, licence, articulations, maillages")
fichier = URDF / "g1_29dof_with_hand_rev_1_0.urdf"
texte = fichier.read_text(encoding="utf-8")
lisez_moi = (URDF / "README.md").read_text(encoding="utf-8")
licence = (URDF / "LICENSE_UNITREE_ROS.txt").read_text(encoding="utf-8")
check("Inclus, et déclaré dans urdf/README.md : dépôt unitree_ros, sa révision, licence "
      "BSD 3-Clause (celle d'Unitree, déjà incluse)",
      "g1_29dof_with_hand_rev_1_0.urdf" in lisez_moi and "de7f712" in lisez_moi
      and licence.startswith("BSD 3-Clause License") and "Unitree Robotics" in licence)
import xml.etree.ElementTree as ET  # noqa: E402
racine = ET.fromstring(texte)
mobiles = [j for j in racine.findall("joint") if j.get("type") != "fixed"]
maillages = sorted({m.get("filename") for m in racine.iter("mesh")})
check(f"{len(mobiles)} articulations mobiles (29 du corps, 14 des doigts) ; {len(maillages)} "
      f"maillages, tous dans meshes/ (que l'installateur copie de unitree_ros en entier)",
      len(mobiles) == 43 and all(m.startswith("meshes/") and m.endswith(".STL") for m in maillages))
installeur = (RACINE / "deploy" / "machine_gpu" / "installer.sh").read_text(encoding="utf-8")
copie = (RACINE / "deploy" / "machine_gpu" / "copier_code.sh").read_text(encoding="utf-8")
check("Installation : les maillages de robots/g1_description/meshes copiés en entier ; l'URDF "
      "Dex3-1 copié dans le conteneur, à côté d'eux",
      "robots/g1_description/meshes" in installeur and '"$HOME"/unitree_ros/robots/g1_description/'
      'meshes/*.STL' in installeur
      and "urdf/g1_29dof_with_hand_rev_1_0.urdf" in copie)

section("2. Le HAL : variante 29dof_dex3")
corps = {d.joint_id: d for d in build_g1_joint_definitions("29dof")}
avec = {d.joint_id: d for d in build_g1_joint_definitions("29dof_dex3")}
doigts = dex3.articulations()
check(f"29dof inchangée ({len(corps)} articulations) ; 29dof_dex3 : {len(avec)}, dont les 14 "
      f"des doigts", len(corps) == 29 and len(avec) == 43 and set(avec) - set(corps) == set(doigts))
check("Les 29 du corps : mêmes limites et mêmes groupes que la variante 29dof",
      all(avec[j].limits == d.limits and avec[j].group == d.group for j, d in corps.items()))
L = {j: avec[j].limits for j in doigts}
check("Doigts : limites de l'URDF — pouce 0 à 2,45 N·m et 3,14 rad/s, les autres à 1,4 N·m et "
      "12 rad/s ; pouce 1 gauche de -0,611 à 1,047 rad (l'URDF, plus stricte que le SDK)",
      all(math.isclose(L[j].torque_max, 2.45 if "thumb_0" in j else 1.4) for j in doigts)
      and all(math.isclose(L[j].vel_max, 3.14 if "thumb_0" in j else 12.0) for j in doigts)
      and math.isclose(L["left_hand_thumb_1_joint"].pos_min, -0.6109, abs_tol=1e-4)
      and math.isclose(L["left_hand_thumb_1_joint"].pos_max, 1.0472, abs_tol=1e-4))
check("Doigts au groupe OTHER : ni move_arms(), ni move_legs() ; les apps n'y touchent pas",
      all(avec[j].group is JointGroup.OTHER for j in doigts))
conv = conventions_pour("29dof_dex3")
check("Conventions : une par articulation ; celles des doigts NON vérifiées (sur un robot réel, "
      "le HAL refuse de démarrer tant que S2 ne les a pas établies)",
      set(conv) == set(avec) and all(not conv[j].verifiee for j in doigts)
      and all(conv[j] == c for j, c in conventions_pour("29dof").items()))

section("3. Le JointSafetyGuard sur les doigts")
hal = UnitreeG1HAL(backend="sim", variante="29dof_dex3")
import contextlib  # noqa: E402
import io  # noqa: E402
with contextlib.redirect_stdout(io.StringIO()):
    hal.initialize_all()
j = "left_hand_index_0_joint"


def envoyer(**kw):
    return hal.send_joint_commands({j: ActuatorCommand(mode=ControlMode.POSITION, **kw)})[j]


ok = envoyer(position=-0.03)
hors_course = envoyer(position=0.05)
trop_loin = envoyer(position=-0.30)
trop_vite = envoyer(position=-0.03, velocity=15.0)
trop_fort = hal.send_joint_commands({j: ActuatorCommand(mode=ControlMode.TORQUE, torque=2.0)})[j]
check(f"Dans la course, près de la position : accepté ({ok.name}) ; au-delà de la butée "
      f"({hors_course.name}), à 0,30 rad de la position pour 0,035 permis ({trop_loin.name}), "
      f"à 15 rad/s pour 12 ({trop_vite.name}), 2 N·m pour 1,4 ({trop_fort.name}) : refusés",
      ok == HALStatus.OK and all(s != HALStatus.OK for s in (hors_course, trop_loin, trop_vite,
                                                              trop_fort)))

section("4. dex3.pose : ouverte, fermée, dans la course")
course = {j: (L[j].pos_min, L[j].pos_max) for j in doigts}
o, f = dex3.pose(course, 0.0), dex3.pose(course, 1.0)
marges = [min(v - course[j][0], course[j][1] - v) / (course[j][1] - course[j][0])
          for p in (o, f, dex3.pose(course, 0.5)) for j, v in p.items()]
check(f"Toujours dans la course, à {100 * min(marges):.0f} % au moins des butées",
      min(marges) >= dex3.MARGE - 1e-9)
check("Ouverte : doigts tendus (au plus 0,09 rad) ; fermée : fléchis (au moins 0,96 rad), pouce 0 "
      "au milieu de sa course",
      all(abs(v) <= 0.09 for v in o.values())
      and all(abs(v) >= 0.96 for k, v in f.items() if "thumb_0" not in k)
      and all(abs(f[k]) < 1e-9 for k in f if "thumb_0" in k))
check("En miroir : la main droite, l'opposée de la gauche",
      all(math.isclose(o[k], -o[k.replace("left", "right")], abs_tol=1e-9)
          and math.isclose(f[k], -f[k.replace("left", "right")], abs_tol=1e-9)
          for k in dex3.articulations("left")))

section("5. banc_dex3 : ce qui sort des limites, le verdict")
lim = SimpleNamespace(pos_min=-1.5, pos_max=0.0, vel_max=12.0, torque_max=1.4)
h = B.HorsLimites({"doigt": lim})
dans = h.relever(1.0, "marche", {"doigt": -0.5}, {"doigt": 3.0}, {"doigt": 0.5})
l1 = h.relever(2.0, "fermeture", {"doigt": 0.03}, {"doigt": 13.0}, {"doigt": -1.6})
l2 = h.relever(2.1, "fermeture", {"doigt": 0.05}, {"doigt": 2.0}, {"doigt": 0.1})
bil = h.bilan()
check(f"Dans les limites : rien ; dehors, chaque grandeur dite à sa première sortie ({len(l1)} "
      f"lignes, « {l1[0][:70]}… »), pas deux fois ; au bilan, la pire (« {bil[0][:60]}… »)",
      not dans and len(l1) == 3 and not l2 and any("position" in b and "+0.050" in b for b in bil)
      and len(h.pires) == 3)
h2 = B.HorsLimites({"doigt": lim})
bruit = h2.relever(0.1, "debout", {"doigt": 0.0015}, {}, None)
sortie = h2.relever(0.2, "debout", {"doigt": 0.0030}, {}, None)
check(f"À une butée : {B.TOLERANCE_BUTEE_RAD * 1000:g} mrad au-delà, le bruit du solveur, pas une "
      f"sortie ; au-delà, journalisé", not bruit and len(sortie) == 1)
passe, raisons = B.verdict(None, 4.02, {"ouverte": 0.01, "fermée": 0.04}, 0, B.HorsLimites({}))
rate, pourquoi = B.verdict("à 9.0 s (marche)", 2.0, {"ouverte": 0.01}, 3, h)
check(f"Verdict : passé sans chute ni refus ni sortie ; sinon chaque raison dite ({len(pourquoi)} : "
      f"chute, distance, mains jamais fermées, refus, sorties)",
      passe and not raisons and not rate and len(pourquoi) == 5)

section("6. Le banc W6 et son lancement")
# Les consignes des doigts du banc, rejouées sur le HAL du pont Isaac Sim
# (UnitreeG1HAL(backend="sim"), son garde-fou) : de 0, où part l'actionneur,
# à la pose ouverte, puis fermée, puis rouverte, au pas du banc.
hal2 = UnitreeG1HAL(backend="sim", variante="29dof_dex3")
with contextlib.redirect_stdout(io.StringIO()):
    hal2.initialize_all()
consignes = {j: 0.0 for j in doigts}
refusees, envois = 0, 0
for fermeture in (0.0, 1.0, 0.0):
    but = dex3.pose(course, fermeture)
    fini = False
    while not fini:
        fini = B.rampe(consignes, but, 0.03)
        with contextlib.redirect_stdout(io.StringIO()):
            st = hal2.send_joint_commands(
                {j: ActuatorCommand(mode=ControlMode.POSITION, position=v) for j, v in consignes.items()})
        envois += 1
        refusees += sum(1 for v in st.values() if v != HALStatus.OK)
hal3 = UnitreeG1HAL(backend="sim", variante="29dof_dex3")
with contextlib.redirect_stdout(io.StringIO()):
    hal3.initialize_all()
    d_un_coup = hal3.send_joint_commands(
        {j: ActuatorCommand(mode=ControlMode.POSITION, position=v)
         for j, v in dex3.pose(course, 0.0).items()})
refus_un_coup = sorted(j for j, v in d_un_coup.items() if v != HALStatus.OK)
check(f"Sans la rampe : la pose ouverte envoyée d'un coup depuis 0, {len(refus_un_coup)} doigts "
      f"refusés (à plus de 0,035 rad du retour de l'actionneur)",
      len(refus_un_coup) == 10 and all("thumb_0" not in j and "thumb_1" not in j
                                        for j in refus_un_coup))
check(f"Les consignes des doigts du banc, rejouées sur le HAL du pont (son garde-fou) : de 0 à "
      f"ouverte, fermée, rouverte, {envois} envois de 14 consignes, {refusees} refusée(s)",
      refusees == 0 and envois > 100)
W6 = (RACINE / "sim" / "validation" / "test_isaac_w6_dex3_posture.py").read_text(encoding="utf-8")
LP = (RACINE / "deploy" / "machine_gpu" / "lancer_posture.sh").read_text(encoding="utf-8")
LT = (RACINE / "deploy" / "machine_gpu" / "lancer_t1.sh").read_text(encoding="utf-8")
check("W6 : variante 29dof_dex3 ; les doigts dans l'envoi de la marche, par le HAL (garde-fou), "
      "jamais commandés directement dans Isaac Sim ; 4 m ; tout hors limites relevé",
      'IsaacSimBridge(variante="29dof_dex3")' in W6 and "cibles = {**targets, **consigne_doigts}" in W6
      and "consigne_doigts = {j: 0.0 for j in doigts}" in W6
      and "rampe(consigne_doigts, but, PAS_DOIGTS_RAD)" in W6
      and "hal.send_joint_commands(" in W6 and W6.count("apply_action(") == 1
      and W6.count("set_joint_positions(") == 1 and "hors.relever(" in W6
      and B.DISTANCE_M == 4.0)
check("lancer_posture.sh : paumes caoutchouc par défaut (W5, inchangé) ; --mains dex3 lance W6 ; "
      "toute autre main refusée ; lancer_t1.sh refuse --mains dex3 jusqu'à la prise Dex3 (étape 3)",
      'MAINS="paumes"' in LP and "test_isaac_w5_gr00t_posture.py" in LP
      and "test_isaac_w6_dex3_posture.py" in LP and "--mains" in LT and "étape 3" in LT)
r = subprocess.run(["bash", "-n", str(RACINE / "deploy" / "machine_gpu" / "lancer_posture.sh")],
                   capture_output=True, text=True)
r2 = subprocess.run(["bash", "-n", str(RACINE / "deploy" / "machine_gpu" / "lancer_t1.sh")],
                    capture_output=True, text=True)
check("Les deux lanceurs restent du bash valide", r.returncode == 0 and r2.returncode == 0,
      r.stderr + r2.stderr)
compile(W6, "test_isaac_w6_dex3_posture.py", "exec")

print(f"\n{'=' * 66}\n  {'TOUT EST VERT' if FAIL == 0 else f'{FAIL} ÉCHEC(S)'}\n{'=' * 66}")


def test_banc_dex3():
    assert FAIL == 0


if __name__ == "__main__":
    sys.exit(1 if FAIL else 0)
