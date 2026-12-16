"""
W8, jeu « orientation », sans GPU (docs/validation_dex3.md §9.4 ;
sim/validation/banc_torsion.py, cas_orientation) :

  1. l'orientation de la main caoutchouc au serrage du T1 (MAIN_T1) est bien
     celle que l'OS donnait aux essais T1 (avant ReglagesPrise.mains_a_plat) :
     la prise de test_prise_pendule rejouée dans le robot simulé, qui partage
     sa cinématique ; sa paume est inclinée de 12° sur le flanc ;
  2. les montages : à plat, comme au T1, redressée (la normale sur celle du
     flanc, le reste gardé), inclinée de 3 et 6° dans le sens du T1 et de 3° à
     l'opposé, en lacet ; la paume Dex3-1 à plat et inclinée ; des rotations,
     la droite en miroir ; le quaternion du corps ;
  3. la lecture : l'orientation explique, n'explique pas tout, ou n'est pas
     jugée ; jusqu'où l'inclinaison est tolérée ;
  4. W8 et son lancement (--contact) : le corps tourné, la même enveloppe
     qu'à plat, la glissière qui ne le redresse pas.
"""
import contextlib
import io
import math
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plancher_port  # noqa: E402
plancher_port.retirer()  # le plancher du port n'est pas l'objet de ce test (test_port_tenable)
sys.path.insert(0, str(RACINE / "sim" / "validation"))

import banc_dex3_prise as B  # noqa: E402
import banc_torsion as T  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

FAIL = 0


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def angle_deg(u, v):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(u, v))))))


section("1. La main caoutchouc au serrage du T1 (l'OS des essais), dans le robot simulé")
t = [0.0]
h = 0.20
z = 0.80 + h / 2.0
r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, z), size=(0.24, 0.20, h))],
                   horloge=lambda: t[0], contact_main_m=0.11, poignets_29dof=True)
r.start(fil=False)
m = r.manipulation
m.r = replace(m.r, mains_a_plat=False)          # l'OS des essais T1
au_serrage = {}
with contextlib.redirect_stdout(io.StringIO()):
    for _ in range(20):
        t[0] += r._dt
        r.pas()
    m.prendre(Objet((0.41, 0.0, z), 0.24, 0.20, h))
    t0 = t[0]
    while m.etat not in (Etat.TENU, Etat.ECHEC) and t[0] - t0 < 40.0:
        t[0] += r._dt
        r.pas()
        if m.etat is Etat.SERRAGE and not au_serrage:
            au_serrage.update(m._angles_mesures())
check("La prise du T1 rejouée jusqu'au tenu, angles lus au serrage", m.etat is Etat.TENU
      and bool(au_serrage), f"{m.etat} {m.raison}")
rg = m._chaine("left").pose({**m._fixes, **au_serrage})[1]
rd = m._chaine("right").pose({**m._fixes, **au_serrage})[1]
t1 = T.orthonormer(T.MAIN_T1)
pire = max(angle_deg(rg[:, k], t1[:, k]) for k in range(3))
check(f"MAIN_T1 est l'orientation de la main gauche que donne l'OS (axes à {pire:.2f}° près, "
      f"0,5° admis) ; la droite en est le miroir",
      pire < 0.5 and np.abs(rd - T.MIROIR @ rg @ T.MIROIR).max() < 1e-3, f"{pire}")
check(f"Sa paume regarde le flanc inclinée de {T.ecart_au_flanc_deg(t1):.1f}° vers le bas "
      f"(roulis d'épaule {math.degrees(au_serrage['left_shoulder_roll_joint']):.1f}°, roulis du "
      f"poignet {math.degrees(au_serrage.get('left_wrist_roll_joint', 0.0)):.1f}°)",
      12.0 < T.ecart_au_flanc_deg(t1) < 12.7 and T.normale_main(t1)[2] < -0.2)

section("2. Les montages")
cas = T.cas_orientation()
noms = [c["nom"] for c in cas]
par_nom = {c["nom"]: c for c in cas}
check(f"{len(cas)} montages aux noms distincts, l'outil d'abord, sans rayon de torsion",
      len(set(noms)) == len(noms) == 11 and cas[0]["forme"] is None
      and all(c["rayon"] == 0.0 and c["rayon_carton"] == 0.0 for c in cas))
rots = [c["rotation"] for c in cas if c["rotation"] is not None]
check("Des rotations (orthonormées, déterminant 1), et leurs miroirs aussi",
      all(np.allclose(q @ q.T, np.eye(3), atol=1e-9) and abs(np.linalg.det(q) - 1.0) < 1e-9
          and abs(np.linalg.det(T.MIROIR @ q @ T.MIROIR) - 1.0) < 1e-9 for q in rots))
red = par_nom["main caoutchouc, T1 redressée"]["rotation"]
check("Redressée : la normale sur celle du flanc ; la plus petite rotation depuis le T1 "
      f"({angle_deg(T.normale_main(t1), T.normale_main(red)):.1f}°), le tangage de la main "
      "dans le plan du flanc gardé",
      T.ecart_au_flanc_deg(red) < 1e-6
      and abs(math.degrees(math.acos((np.trace(red @ t1.T) - 1.0) / 2.0))
              - T.ecart_au_flanc_deg(t1)) < 1e-6
      and abs(red[2, 0] - t1[2, 0]) < 0.01)
ecarts = {n: T.ecart_au_flanc_deg(par_nom[n]["rotation"]) for n in noms[1:]}
check("Inclinaisons : 0° à plat, 12,3° comme au T1, 3 et 6° de roulis, 3° de lacet ; Dex3-1 0 et 3°",
      all(abs(ecarts[n] - v) < 1e-6 for n, v in (
          ("main caoutchouc, à plat", 0.0), ("main caoutchouc, redressée, roulis 3°", 3.0),
          ("main caoutchouc, redressée, roulis 6°", 6.0),
          ("main caoutchouc, redressée, roulis -3°", 3.0),
          ("main caoutchouc, redressée, lacet 3°", 3.0), ("paume Dex3, à plat", 0.0),
          ("paume Dex3, roulis 3°", 3.0), ("paume Dex3, lacet 3°", 3.0)))
      and abs(ecarts["main caoutchouc, comme au T1"] - T.ecart_au_flanc_deg(t1)) < 1e-9)
n3 = T.normale_main(par_nom["main caoutchouc, redressée, roulis 3°"]["rotation"])
nm3 = T.normale_main(par_nom["main caoutchouc, redressée, roulis -3°"]["rotation"])
xl = par_nom["main caoutchouc, redressée, lacet 3°"]["rotation"][:, 0]
check("Roulis : la paume vers le bas, comme au T1 (et vers le haut pour -3°) ; lacet : les bouts "
      "des doigts vers le carton (-y pour la main gauche)", n3[2] < 0.0 < nm3[2] and xl[1] < 0.0)
nd = T.MIROIR @ T.normale_main(t1)
check("La main droite en miroir : sa normale vers le carton (+y), inclinée vers le bas de même",
      nd[1] > 0.97 and nd[2] < -0.2)
rng = np.random.default_rng(0)


def matrice(q):
    w, x, y, zq = q
    return np.array([[1 - 2 * (y * y + zq * zq), 2 * (x * y - w * zq), 2 * (x * zq + w * y)],
                     [2 * (x * y + w * zq), 1 - 2 * (x * x + zq * zq), 2 * (y * zq - w * x)],
                     [2 * (x * zq - w * y), 2 * (y * zq + w * x), 1 - 2 * (x * x + y * y)]])


aleatoires = [T.rotation(rng.normal(size=3), float(rng.uniform(-180.0, 180.0))) for _ in range(200)]
check("Le quaternion (w, x, y, z) d'une rotation la redonne (montages, miroirs, 200 tirages, et "
      "le demi-tour)",
      max(np.abs(matrice(T.quaternion_wxyz(q)) - q).max()
          for q in rots + [T.MIROIR @ q @ T.MIROIR for q in rots] + aleatoires
          + [T.rotation((0.0, 0.0, 1.0), 180.0)]) < 1e-9)

section("3. La lecture")
critere = B.CRITERE * B.POUSSEE_PAS_NM


def mesures(**v):
    return {n: {"retenu": x} for n, x in v.items()}


m_ok = {"main caoutchouc, à plat": {"retenu": 0.36}, "main caoutchouc, comme au T1": {"retenu": 0.02},
        "main caoutchouc, T1 redressée": {"retenu": 0.34},
        "main caoutchouc, redressée, roulis 3°": {"retenu": 0.30},
        "main caoutchouc, redressée, roulis 6°": {"retenu": 0.10}}
v1, l1 = T.verdict_orientation(m_ok, critere)
check("À plat 0,36, redressée 0,34, comme au T1 0,02 : l'orientation explique ; tolérée jusqu'à 3°",
      v1 is True and any("L'ORIENTATION EXPLIQUE" in x for x in l1)
      and any("jusqu'à 3° de roulis" in x for x in l1))
v2, l2 = T.verdict_orientation({**m_ok, "main caoutchouc, comme au T1": {"retenu": 0.30}}, critere)
v3, l3 = T.verdict_orientation({**m_ok, "main caoutchouc, comme au T1": {"retenu": 0.20}}, critere)
check("Comme au T1 0,30 (passe), ou 0,20 (plus de la moitié du redressé) : n'explique pas tout",
      v2 is False and v3 is False and any("N'EXPLIQUE PAS TOUT" in x for x in l2))
v4, l4 = T.verdict_orientation({k: x for k, x in m_ok.items() if "T1 redressée" not in k}, critere)
v5, l5 = T.verdict_orientation({**m_ok, "main caoutchouc, redressée, roulis 3°": {"retenu": 0.1}},
                               critere)
check("Sans la redressée : non jugée ; le critère perdu dès 3° : dit",
      v4 is None and any("NON JUGÉE" in x for x in l4)
      and any("ne tient plus dès 3° de roulis" in x for x in l5))
check("Chaque montage face au critère (2 × 0,13 N·m) au bilan",
      any("0.360 N·m, 1.4 × le critère (passe)" in x for x in l1)
      and any("0.020 N·m, 0.1 × le critère (NE PASSE PAS)" in x for x in l1))

section("4. W8 et son lancement")
W8 = (RACINE / "sim" / "validation" / "test_isaac_w8_torsion.py").read_text(encoding="utf-8")
check("W8 : le jeu choisi par AXIS_W8_JEU ; corps tourné (orientation du Xform, maillage inchangé : "
      "la même enveloppe qu'à plat), la droite en miroir, la glissière à l'inverse ; lecture au "
      "critère de l'essai de 4 m ; relevé contact_w8.csv",
      'os.environ.get("AXIS_W8_JEU", "torsion") == "orientation"' in W8
      and "T.cas_orientation() if ORIENTATION else T.cas_banc()" in W8
      and "xf.AddOrientOp().Set(" in W8 and "sommets @ r.T" in W8
      and "T.MIROIR @ rot @ T.MIROIR" in W8
      and "T.quaternion_wxyz(np.asarray(rotation).T)" in W8
      and "T.verdict_orientation(mesures, B.CRITERE * B.POUSSEE_PAS_NM)" in W8
      and '"contact_w8.csv" if ORIENTATION else "torsion_w8.csv"' in W8
      and "BANC DE CONTACT : " in W8 and "ORIENTATION : " in W8)
compile(W8, "test_isaac_w8_torsion.py", "exec")
LP_CHEMIN = RACINE / "deploy" / "machine_gpu" / "lancer_posture.sh"
LP = LP_CHEMIN.read_text(encoding="utf-8")
refus = [subprocess.run(["bash", str(LP_CHEMIN), *a.split()], capture_output=True, text=True)
         for a in ("--contact --prise", "--contact --mains dex3", "--contact --frottement-mains 1.2")]
check("lancer_posture.sh --contact : W8 au jeu « orientation » (contact_w8.log, .csv) ; seul : "
      "refusé avec --prise, --mains dex3 ou --frottement-mains ; bash valide",
      "--contact) TORSION=1; JEU=orientation" in LP and 'AXIS_W8_JEU="$JEU"' in LP
      and "NOM=contact_w8" in LP and "CSV=contact_w8.csv" in LP
      and all(r_.returncode == 1 and "--contact de même" in r_.stdout for r_ in refus)
      and subprocess.run(["bash", "-n", str(LP_CHEMIN)]).returncode == 0)

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
