"""
Pesée du carton décollé de la table.

Constat GPU (essai T1 du 3 décembre 2026, 8 h 30 ; docs/validation_port_carton.md
§19) : calibration de charge faite (masse de 1 kg pesée 9,69 N), puis le carton
de 1 kg pesé 8,5 N. Aux quatre essais (20/11, 25/11, 26/11, 3/12), la pesée
lisait 8,4 à 9,3 N pour 9,81 : pour 4 cm commandés au levage d'essai, les bras
cèdent sous la charge et les mains MESURÉES ne montaient que de 1,0 à 1,4 cm
depuis le serrage. Le carton reposait encore en partie sur la table : au début
du retour, posture à peine changée, les mains montées d'au plus 1,6 cm de plus,
le poids lu bondit de 1,6 à 3,8 N, au-dessus du vrai poids.

Désormais (ManipulationService._monter_encore, ReglagesPrise.decollement_min_m) :
la prise n'est confirmée et le carton pesé qu'une fois les mains mesurées
montées de 2 cm depuis le serrage ; sinon le levage continue (commande au plus
hauteur_test_m + levage_supplementaire_max_m), sinon le carton est reposé.
  1. les relevés des quatre essais : la règle aurait prolongé le levage à
     chaque pesée (et à celle de la masse de référence) ; le bond du poids au
     début du retour, la preuve que le carton n'avait pas quitté la table ;
  2. robot simulé aux bras souples (mains qui ne montent que de ~0,9 cm) :
     levage prolongé, dit au journal, pesé décollé, à 3 % près ;
  3. la commande n'y suffit pas (aucun supplément permis) : reposé à sa
     place, la raison au journal, jamais porté (TOO_HEAVY pour une app) ;
  4. robot simulé par défaut (2,3 cm mesurés) : rien ne change.
Sans la correction, 1, 2 et 3 échouent.
"""
import contextlib
import csv
import io
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plancher_port  # noqa: E402
plancher_port.retirer()  # le plancher du port n'est pas l'objet de ce test (test_port_tenable)

from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.store.sdk.app_base import RobotContext  # noqa: E402
from axis_os.store.sdk.results import RefusalCode  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

FAIL = 0
R = ReglagesPrise()
VRAI = 9.81
DONNEES = Path(__file__).resolve().parent / "donnees" / "t1_pesees_gpu.csv"
ART = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch",
       "wrist_yaw")


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


class Banc:
    """Le carton T1 (1 kg) pris par le robot simulé ; `souplesse` : raideur
    du tangage des épaules et des coudes multipliée par elle (bras qui cèdent plus)."""

    def __init__(self, souplesse=1.0, reglages=None):
        self.t = [0.0]
        self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90))],
                                horloge=lambda: self.t[0], contact_main_m=0.11,
                                poignets_29dof=True)
        self.r.raideur_articulations = {f"{c}_{a}_joint": souplesse
                                        for c in ("left", "right")
                                        for a in ("shoulder_pitch", "elbow")}
        self.r.start(fil=False)
        self.m = self.r.manipulation
        if reglages is not None:
            self.m.r = reglages
        self.journal = []
        self.m._journal = self.journal.append
        self.montee_pesee = None
        self.pas(20)

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()
                m = self.m
                if self.montee_pesee is None and m.poids_carton is not None \
                        and m._c_serre is not None:
                    mg, md = m._contacts_bassin()
                    self.montee_pesee = float((mg[2] + md[2]) / 2.0 - m._c_serre[2])

    def prendre(self, duree=60.0):
        self.m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        t0 = self.t[0]
        while self.m.etat not in (Etat.TENU, Etat.ECHEC, Etat.LIBRE) and self.t[0] - t0 < duree:
            self.pas()
        # Une repose finit en ECHEC (ou LIBRE) : jusqu'au bout.
        while self.m.etat not in (Etat.TENU, Etat.ECHEC) and self.t[0] - t0 < duree:
            self.pas()

    def ligne(self, debut):
        return next((x for x in self.journal if x.startswith(debut)), "")


section("1. Les quatre essais GPU : le carton pesé avant d'avoir quitté la table")
with contextlib.redirect_stdout(io.StringIO()):
    _modele = SimulatedRobot(objects=[SimulatedObject("x", (5, 5, 0.1))], contact_main_m=0.11,
                             poignets_29dof=True).manipulation._modele


def hauteur_mains(ligne_g, ligne_d):
    ang = {}
    for c, lg in (("left", ligne_g), ("right", ligne_d)):
        for a in ART:
            ang[f"{c}_{a}_joint"] = float(lg[f"angle_{a}_rad"])
    for nom, col in (("waist_yaw_joint", "taille_lacet_rad"),
                     ("waist_roll_joint", "taille_roulis_rad"),
                     ("waist_pitch_joint", "taille_tangage_rad")):
        ang[nom] = float(ligne_g[col])
    g, d = _modele.mains(ang)
    return float((np.asarray(g)[2] + np.asarray(d)[2]) / 2.0)


essais = {}
for ligne in csv.DictReader(open(DONNEES)):
    essais.setdefault(ligne["essai"], {}).setdefault((ligne["fenetre"], ligne["t_s"]), {})[
        ligne["main"]] = ligne
montees, bonds = {}, {}
for nom, inst in essais.items():
    z = {}
    for (fen, t), mains in inst.items():
        z.setdefault(fen, []).append((float(t), hauteur_mains(mains["left"], mains["right"]),
                                      mains["left"]["poids_os_n"]))
    z0 = z["serrage"][0][1]
    zp = float(np.median([v[1] for v in z["pesee"]]))
    montees[nom] = zp - z0
    if "retour" in z:
        pese = float(np.median([float(v[2]) for v in z["pesee"] if v[2]]))
        tot = [float(v[2]) for v in sorted(z["retour"]) if v[2] and v[1] - zp <= 0.016]
        bonds[nom] = (pese, max(tot))
check("À chaque pesée (et à celle de la masse de référence), les mains mesurées n'étaient montées "
      "que de " + ", ".join(f"{100 * v:.1f}" for v in montees.values()) + " cm pour 4 commandés : "
      f"sous les {100 * R.decollement_min_m:.0f} cm de la règle, qui aurait prolongé le levage",
      len(montees) == 5 and all(0.0 < v < R.decollement_min_m for v in montees.values()),
      str(montees))
check("Au début du retour, mains montées d'au plus 1,6 cm de plus que pesées : le poids lu bondit de "
      + ", ".join(f"{p:.1f} à {b:.1f} N" for p, b in bonds.values())
      + " (le carton quitte la table ; vrai 9,81)",
      len(bonds) == 4 and all(b - p >= 1.5 and b >= 0.97 * VRAI for p, b in bonds.values()),
      str(bonds))

section("2. Robot simulé, bras qui cèdent plus : levage prolongé, pesé décollé")
b = Banc(souplesse=0.5)
b.prendre()
m = b.m
ligne = b.ligne("levage prolongé")
check(f"Levage prolongé, dit au journal (« {ligne[:96]}… »)",
      ligne.startswith("levage prolongé : mains mesurées montées de"), str(b.journal[-4:]))
check(f"Pesé une fois les mains montées de {100 * (b.montee_pesee or 0):.1f} cm (au moins "
      f"{100 * R.decollement_min_m:.0f}) : {m.poids_carton or 0:.2f} N pour {VRAI}, à 3 % près ; "
      f"tenu",
      b.montee_pesee is not None and b.montee_pesee >= R.decollement_min_m - 1e-3
      and m.poids_carton is not None and abs(m.poids_carton / VRAI - 1.0) <= 0.03
      and m.etat is Etat.TENU, f"{b.montee_pesee} {m.poids_carton} {m.etat} {m.raison}")

section("3. La commande n'y suffit pas : reposé à sa place, jamais porté")
b = Banc(souplesse=0.5, reglages=replace(R, levage_supplementaire_max_m=0.0))
b.prendre()
m, o = b.m, b.r.objects[0]
check(f"Reposé, la raison dite (« {m.raison[:100]}… »), le carton à sa place, jamais tombé, "
      f"jamais pesé",
      m.etat is Etat.ECHEC and "carton pas décollé de la table" in m.raison
      and m.poids_carton is None and b.r.held is None and not b.r.chutes
      and abs(o.position[0] - 0.41) < 0.02 and abs(o.position[2] - 0.90) < 0.01,
      f"{m.etat} {m.raison} {o.position} {b.r.chutes}")
check("Pour une app du SDK : TOO_HEAVY",
      RobotContext._code_refus_manipulation(m.raison) is RefusalCode.TOO_HEAVY, m.raison)

section("4. Robot simulé par défaut : rien ne change")
b = Banc()
b.prendre()
check(f"Mains montées de {100 * (b.montee_pesee or 0):.1f} cm au levage d'essai : pas de levage "
      f"prolongé, pesé {b.m.poids_carton or 0:.2f} N, tenu",
      not b.ligne("levage prolongé") and b.m.etat is Etat.TENU
      and b.montee_pesee is not None and b.montee_pesee >= R.decollement_min_m,
      f"{b.montee_pesee} {b.m.etat}")

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
