"""
Mains Dex3-1, étape 3a : le banc statique de la prise (W7), sans GPU
(docs/validation_dex3.md, §7).

  1. les prises A et A' (dex3.PRISES) : point de contact, pouce, poses des
     doigts dans leurs limites, la main droite en miroir de la gauche ;
  2. le modèle des bras de l'OS jusqu'à la paume Dex3-1 : la main avec ses
     doigts (0,697 kg) ; les bras des paumes caoutchouc inchangés ; le point de
     contact décalé le long de la largeur de la paume (bout_z_m) ;
  3. la force lue par l'OS (prise.force_au_contact, celle de
     ManipulationService) : une force connue au point de contact, relue ;
  4. les mains du banc : A et A' atteignables au poste du banc, paume face au
     flanc, doigts vers l'avant ; le pouce derrière l'arête côté robot (A) ou
     au-dessus du carton (A') ;
  5. serrages essayés, essai de couple, contrôle de l'outil, choix de la
     prise (≥ 2 poussées de pas au serrage du port ; la plus grande marge ;
     aucune : rapport avant B) ;
  6. le banc W7 et son lancement : ses consignes, rejouées sur le HAL du pont
     (garde-fou), jamais refusées ; tout par le HAL ; l'outil contrôlé avant
     toute mesure ; les bras figés pendant l'essai de couple.
"""
import contextlib
import io
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(RACINE / "sim" / "validation"))

from axis_os.hal.core.types import ActuatorCommand, ControlMode, HALStatus  # noqa: E402
from axis_os.hal.drivers.unitree_g1 import dex3  # noqa: E402
from axis_os.hal.drivers.unitree_g1.robot import (  # noqa: E402
    UnitreeG1HAL, build_g1_joint_definitions,
)
from axis_os.services.manipulation.cinematique import (  # noqa: E402
    ChaineBras, ModeleBras, URDF_G1_29DOF_DEX3,
)
from axis_os.services.manipulation.prise import ReglagesPrise, force_au_contact  # noqa: E402
import banc_dex3_prise as B  # noqa: E402

FAIL = 0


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

section("1. Les prises A et A'")
A, A2 = dex3.PRISES["A"], dex3.PRISES["A'"]
check("A : la face avant du carton à 4,6 cm le long de la paume, 1 cm devant tout le pouce "
      "(3,56 cm, maillages) ; contact au milieu des 4,1 cm de paume qui restent",
      A.face_avant_m == 0.046 and abs(A.contact_m[0] - (0.046 + dex3.PAUME_X_M) / 2) < 1e-4
      and A.contact_m[1] == 0.0 and A.degagement_m is None)
check("A' : l'axe de la paume 2,5 cm au-dessus du carton, 1 cm au-dessus du pouce (1,49 cm "
      "sous l'axe) ; contact au milieu de la bande de paume sur le flanc (1,9 cm)",
      A2.degagement_m == 0.025 and abs(A2.contact_m[1] + (dex3.PAUME_Z_M + 0.025) / 2) < 1e-4
      and abs(A2.contact_m[0] - dex3.PAUME_X_M / 2) < 1e-4 and A2.face_avant_m is None
      and A2.degagement_m - 0.0149 >= 0.01 - 1e-9)
for p in (A, A2):
    pose = dex3.pose_prise(p, course)
    marges = [min(v - course[j][0], course[j][1] - v) / (course[j][1] - course[j][0])
              for j, v in pose.items()]
    gauche = {j.replace("left_hand_", "").replace("_joint", ""): v for j, v in pose.items()
              if j.startswith("left")}
    miroir = dex3.miroir("right", gauche)
    check(f"Prise {p.nom} : 14 doigts, chacun à au moins {100 * dex3.MARGE:.0f} % de ses butées ; "
          f"pouce à sa pose ; la main droite en miroir (pouce 0 inchangé, flexions opposées)",
          len(pose) == 14 and min(marges) >= dex3.MARGE - 1e-9
          and all(abs(pose[f"left_hand_thumb_{k}_joint"] - p.pouce[k]) < 1e-9 for k in range(3))
          and all(abs(pose[j] - v) < 1e-9 for j, v in miroir.items()))

section("2. Le modèle des bras jusqu'à la paume Dex3-1")
m = ModeleBras(URDF_G1_29DOF_DEX3, main="hand_palm_link")
fin = m.gauche._liens[-1]
check(f"La main Dex3-1 avec ses doigts : {fin.masse:.3f} kg (paume 0,373, doigts 0,324), centre "
      f"de masse à {100 * fin.centre[0]:.1f} cm dans la paume",
      fin.enfant == "left_hand_palm_link" and abs(fin.masse - 0.6965) < 1e-3
      and 0.06 < fin.centre[0] < 0.075)
q = {"left_shoulder_pitch_joint": -0.3, "left_shoulder_roll_joint": 0.2, "left_elbow_joint": 0.1,
     "left_wrist_pitch_joint": 0.4, "left_wrist_roll_joint": -0.2}
c = ModeleBras()
# Valeurs du modèle des paumes caoutchouc avant l'étape 3a (main 4484d6f…) :
# inchangées, au bit près vérifié sur 200 jeux d'angles (docs, §7).
pc = c.gauche.main(q)
tc = c.gauche.couples_gravite(q, ["left_shoulder_pitch_joint", "left_elbow_joint"])
check("Bras des paumes caoutchouc inchangés (point de la main, couples de pesanteur)",
      np.allclose(pc, [0.2962996, 0.1723787, 0.1217592], atol=1e-6)
      and np.allclose(tc, [-3.4018421, -1.8325145], atol=1e-6), f"{pc}, {tc}")
mc = m.au_contact(*A2.contact_m)
pos, rot = m.gauche.pose(q)
check("Point de contact décalé le long de la paume (x) et de sa largeur (z) : bout_m, bout_z_m",
      np.allclose(mc.gauche.main(q), pos + A2.contact_m[0] * rot[:, 0] + A2.contact_m[1] * rot[:, 2],
                  atol=1e-12))

section("3. La force lue par l'OS (prise.force_au_contact)")
r = ReglagesPrise()
ch = mc.gauche
js = [f"left_{a}_joint" for a in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                                  "wrist_roll", "wrist_pitch", "wrist_yaw")]
g = np.array([0.0, 0.0, -9.81])
F = np.array([0.4, -9.0, 2.5])          # la main pousse le carton vers la droite
jac = ch.jacobienne(q, js)
grav = ch.couples_gravite(q, js, g)
tau0 = dict(zip(js, grav + 0.3))        # biais de 0,3 N·m, dans les deux lectures
tau = dict(zip(js, grav + 0.3 + jac.T @ F))
g0 = dict(zip(js, grav))
lu = force_au_contact(ch, q, tau, js, g, {}, {}, r.amorti_force_m, tau0, g0)
check(f"Une force de {np.linalg.norm(F):.1f} N au point de contact, relue depuis la hausse des "
      f"couples : à {100 * np.linalg.norm(lu - F) / np.linalg.norm(F):.1f} % (amortissement "
      f"{r.amorti_force_m:g} m)", np.linalg.norm(lu - F) < 0.05 * np.linalg.norm(F), f"{lu}")

section("4. Les mains du banc")
ok_ik, details = True, []
for p in (A, A2):
    pose = dex3.pose_prise(p, course)
    mp = ModeleBras(URDF_G1_29DOF_DEX3, main="hand_palm_link", doigts=pose).au_contact(*p.contact_m)
    for z in (0.13, 0.17):
        centre = np.array([B.X_CARTON, 0.0, z])
        cibles = B.cibles_contact(p, centre, np.eye(3))
        for cote, chaine in (("left", mp.gauche), ("right", mp.droite)):
            point, n, avant = cibles[cote]
            sol, err = B.ik_main(chaine, cote, point, n, avant, {})
            if sol is None:
                ok_ik = False
                details.append(f"{p.nom} {cote} z {z} : {100 * err:.1f} cm")
                continue
            marge = min(min(v - chaine.bornes[j][0], chaine.bornes[j][1] - v) for j, v in sol.items())
            pp, rr = chaine.pose(sol)
            origine = pp - p.contact_m[0] * rr[:, 0] - p.contact_m[1] * rr[:, 2]
            angle_n = math.degrees(math.acos(min(1.0, float(B.normale_paume(cote, rr) @ n))))
            if p is A:
                # la face avant du carton, le long de la paume, depuis son repère
                face = (centre[0] - B.PROFONDEUR / 2 - origine[0])
                ok_geo = abs(face - p.face_avant_m) < 0.004
            else:
                axe_paume = origine[2] - (z + B.HAUTEUR / 2)
                ok_geo = abs(axe_paume - p.degagement_m) < 0.004
            ok_ik &= marge >= 0.3 and angle_n < 3.0 and ok_geo
            details.append(f"{p.nom} {cote} z {z} : marge {marge:.2f} rad, normale à "
                           f"{angle_n:.1f}°, géométrie {'ok' if ok_geo else 'NON'}")
check("A et A' atteignables au poste du banc (carton 0,40 m devant, centre 13 à 17 cm au-dessus "
      "du bassin) : marges aux butées ≥ 0,3 rad, paume face au flanc à 3° près, pouce derrière "
      "l'arête (A) ou au-dessus du carton (A') à 4 mm près", ok_ik, "; ".join(details))

section("5. Serrages, essai de couple, outil, choix")
niv = B.niveaux_serrage(r)
check(f"Serrages : plancher d'après le poids {niv[0][2]} N lus (facteur 2, μ 0,8, +1 N), port "
      f"{niv[1][2]} N lus (plafond de l'OS), 12 N vrais",
      niv == [("plancher", "lu", 7.13), ("port", "lu", 10.7), ("12 N vrais", "vrai", 12.0)])


def essai(seuils, rampe_ok=True):
    e = B.EssaiCouple()
    rot, t = 0.0, 0.0
    while not e.fini and t < 120.0:
        couple = e.pas(t, rot)
        s = seuils[0] if couple >= 0 else seuils[1]
        if s is not None and abs(couple) > s:
            rot += math.copysign(math.radians(0.5), couple)
        t += 0.02
    return e, t


e1, t1 = essai((0.30, 0.42))
e2, _ = essai((None, 0.80))
check(f"Essai de couple : glissement à 0,30 et 0,42 N·m retrouvé ({e1.glissements[1]:.3f}, "
      f"{e1.glissements[-1]:.3f}) en {t1:.1f} s ; le plus petit retenu ; un sens tenu jusqu'au "
      f"plafond compte pour {B.COUPLE_MAX_NM:g} N·m",
      abs(e1.glissements[1] - 0.30) < 0.01 and abs(e1.glissements[-1] - 0.42) < 0.01
      and abs(B.retenu(e1.glissements) - e1.glissements[1]) < 1e-12
      and e2.glissements[1] is None and abs(B.retenu(e2.glissements) - e2.glissements[-1]) < 1e-12
      and B.retenu({1: 0.3}) is None)
rz = np.array([[math.cos(0.1), -math.sin(0.1), 0.0], [math.sin(0.1), math.cos(0.1), 0.0],
               [0.0, 0.0, 1.0]])
check("Rotation autour d'un axe : 0,1 rad autour de z, rien autour de x",
      abs(B.angle_autour(np.eye(3), rz, np.array([0.0, 0.0, 1.0])) - 0.1) < 1e-9
      and abs(B.angle_autour(np.eye(3), rz, np.array([1.0, 0.0, 0.0]))) < 1e-9)
ok_outil = [B.controle_outil(v)[0] for v in (0.47, 0.40, 0.58, 0.38, 0.60, None)]
check("Outil de couple : le carton posé doit basculer à m g p / 2 (0,49 N·m) à 20 % près, sinon "
      "aucune mesure", ok_outil == [True, True, True, False, False, False], str(ok_outil))
c1, _ = B.choisir({"A": {"port": 0.135}, "A'": {"port": 0.39}})
c2, _ = B.choisir({"A": {"port": 0.30}, "A'": {"port": 0.29}})
c3, l3 = B.choisir({"A": {"port": 0.10}, "A'": {"port": None}})
c4, _ = B.choisir({"A": {"port": 0.26}, "A'": {"port": 0.2599}})
check("Choix : il faut 2 × 0,13 N·m retenus au-delà du poids au serrage du port ; les deux "
      "passent : la plus grande marge (pas forcément A) ; aucune : pas d'essai de 4 m, rapport "
      "avant B", c1 == "A'" and c2 == "A" and c3 is None and "avant la prise B" in l3[-1]
      and c4 == "A")

section("6. Le banc W7 et son lancement")
# Les consignes du banc, rejouées sur le HAL du pont (UnitreeG1HAL(backend="sim") :
# le garde-fou compare chaque consigne à la précédente acceptée) : bras de 0 à
# la garde, doigts de 0 à la pose de la prise, puis approche, serrage enfoncé de
# 5 cm, levage, repose, ouverture, retour en garde ; A puis A'.
hal = UnitreeG1HAL(backend="sim", variante="29dof_dex3")
with contextlib.redirect_stdout(io.StringIO()):
    hal.initialize_all()
bras_j = B.bras("left") + B.bras("right")
consigne = {j: 0.0 for j in bras_j + tuple(doigts)}
compte = {"envois": 0, "refus": 0}


def aller(but, pas_bras=0.02, pas_doigts=0.03):
    while True:
        reste = 0.0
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
for p in (A, A2):
    pose = dex3.pose_prise(p, course)
    aller({**garde, **pose})
    mp = ModeleBras(URDF_G1_29DOF_DEX3, main="hand_palm_link", doigts=pose).au_contact(*p.contact_m)
    depart = {}
    for ecart, haut in ((0.08, 0.0), (0.03, 0.0), (-0.05, 0.0), (-0.05, 0.05), (-0.05, 0.0),
                        (0.08, 0.0)):
        cibles = B.cibles_contact(p, np.array([B.X_CARTON, 0.0, 0.15 + haut]), np.eye(3), ecart_m=ecart)
        but = {}
        for cote, chaine in (("left", mp.gauche), ("right", mp.droite)):
            sol, _ = B.ik_main(chaine, cote, *cibles[cote], depart)
            but.update(sol or {})
        depart = dict(but)
        aller(but)
    aller(garde)
check(f"Les consignes du banc (A puis A'), rejouées sur le HAL du pont (son garde-fou) : "
      f"{compte['envois']} envois de {len(consigne)} consignes, {compte['refus']} refusée(s)",
      compte["refus"] == 0 and compte["envois"] > 300)
W7 = (RACINE / "sim" / "validation" / "test_isaac_w7_dex3_prise.py").read_text(encoding="utf-8")
outil = W7.index("B.controle_outil(bascule)")
prises = W7.index("for nom_prise, prise in dex3.PRISES.items():")
essai_c = W7.index('etat["phase"] = "couple"')
fin_essai = W7.index("outil.appliquer(np.zeros(3))", essai_c)
check("W7 : variante 29dof_dex3, couples estimés (BruitCouples) ; tout par le HAL (doigts dans "
      "l'envoi de la marche) ; serrage lu par la fonction de l'OS ; mains au frottement 0,8, "
      "combiné au plus petit",
      'IsaacSimBridge(variante="29dof_dex3")' in W7 and "BruitCouples(" in W7
      and "cibles = {**targets, **consigne_doigts}" in W7 and "hal.send_joint_commands(" in W7
      and W7.count("apply_action(") == 1 and W7.count("set_joint_positions(") == 1
      and "force_au_contact(" in W7 and 'CreateFrictionCombineModeAttr().Set("min")' in W7
      and B.FROTTEMENT_MAINS == 0.8)
check("W7 : l'outil de couple contrôlé avant toute mesure, aucune mesure sinon ; les bras figés "
      "pendant l'essai de couple ; le choix de banc_dex3_prise ; le verdict dit",
      outil < prises and 'if raisons_non_mesure or etat["chute"] is not None:' in W7
      and "viser(" not in W7[essai_c:fin_essai] and "B.choisir(mesures)" in W7
      and "BANC STATIQUE DEX3 : " in W7 and "PRISE POUR L'ESSAI DE 4 M : " in W7)
compile(W7, "test_isaac_w7_dex3_prise.py", "exec")
LP = (RACINE / "deploy" / "machine_gpu" / "lancer_posture.sh").read_text(encoding="utf-8")
r_ = subprocess.run(["bash", "-n", str(RACINE / "deploy" / "machine_gpu" / "lancer_posture.sh")],
                    capture_output=True, text=True)
check("lancer_posture.sh --mains dex3 --prise lance W7 (dex3_prise.log, .csv, .mp4) ; --prise "
      "refusée avec les paumes ; --frottement-mains : un nombre, passé au banc ; bash valide",
      "test_isaac_w7_dex3_prise.py" in LP and "dex3_prise.csv" in LP and "dex3_prise.log" in LP
      and "--mains dex3 --prise" in LP and 'AXIS_W7_FROTTEMENT_MAINS="$FROTTEMENT"' in LP
      and 'MAINS="paumes"' in LP and r_.returncode == 0, r_.stderr)

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
