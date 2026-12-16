"""
Le redressement au port vérifie la course des bras avant de commencer (essai
GPU du 13/12, mains caoutchouc à plat : le 3e redressement « manqué … un bras
n'allait pas plus loin », commencé puis arrêté en plein geste, les mains à
+7° de leur pose du début du port ; docs/validation_port_carton.md §31).

  1. la course (ManipulationService._course_redressement) : le geste rejoué
     sans rien commander ni rien changer ; tout l'angle s'il passe, sinon
     jusqu'où, et quel bras, quelle articulation l'arrête ;
  2. la course suffit : le geste d'avant, « course des bras vérifiée » ;
  3. elle ne suffit pas pour le remettre à redressee_deg près : le geste ne
     commence pas, l'OS dit quel bras l'arrête, plus de redressement pendant ce
     port, le port reprend, et l'alerte de 6° veille (confirmée, port
     interrompu) ;
  4. elle suffit tout juste (assez pour redressee_deg) : le geste va jusque-là,
     et l'OS le dit.
Sans la vérification, 3 échoue (le geste commence et s'arrête en butée).
"""
import contextlib
import io
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet, _rigide_tourne  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

FAIL = 0
R = ReglagesPrise()


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


class Banc:
    """Le carton de 0,5 kg pris et porté par le robot simulé (comme
    test_redressement_port), penché de `penche` degrés (sens de la caméra) en
    entrant au port."""

    def __init__(self, penche=0.0):
        self.t = [0.0]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90),
                                                             size=(0.24, 0.20, 0.20), masse_kg=0.5,
                                                             frottement=0.8)],
                                    horloge=lambda: self.t[0], contact_main_m=0.11,
                                    poignets_29dof=True)
            self.r.start(fil=False)
        self.m = self.r.manipulation
        self.journal = []
        self.m._journal = self.journal.append
        self.pas(20)
        self.m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        while self.m.etat not in (Etat.TENU, Etat.ECHEC) and self.t[0] < 40.0:
            self.pas()
        self.r.rotation_objet_deg = -penche              # sens du monde simulé : l'inverse

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def marcher(self, duree, vitesse=0.30):
        t0 = self.t[0]
        while self.t[0] - t0 < duree and self.m.etat is Etat.TENU and not self.m.a_reposer:
            arret = self.m.penche or self.m.attente_marge
            self.r.locomotion.set_velocity(0.0 if arret else vitesse, 0.0, 0.0)
            self.pas()
        self.r.locomotion.set_velocity(0.0, 0.0, 0.0)

    def lignes(self, debut):
        return [ligne for ligne in self.journal if ligne.startswith(debut)]

    def borner(self, angle_deg):
        """Le bras droit borné pour que les mains ne tournent pas au-delà de
        `angle_deg` (sens direct) : l'articulation qui bouge le plus, sa butée
        juste après sa valeur à cet angle (dans_les_bornes : 0,02 rad de
        marge). Rend son nom."""
        m = self.m
        for _ in range(200):                      # la pose du port figée (premiers pas en TENU)
            if m._port0 is not None:
                break
            self.pas()
        q0, rig = dict(m._port0["q"]), m._rigide
        m._rigide = _rigide_tourne(rig, angle_deg)[0]
        q = m._q_port()
        m._rigide = rig
        chaine = m._chaine("right")
        j = max((j for j in m._commandables("right") if j in chaine.bornes),
                key=lambda j: abs(q[j] - q0[j]))
        lo, hi = chaine.bornes[j]
        chaine.bornes[j] = ((lo, q[j] + 0.021) if q[j] > q0[j] else (q[j] - 0.021, hi))
        return j


section("1. La course, sans rien commander ni rien changer")
b = Banc()
b.pas(60)
rig0, q_port0, q_cmd0 = b.m._rigide, dict(b.m._port0["q"]), dict(b.m._q)
ori0 = {c: v.copy() for c, v in b.m._port0["ori0"].items()}
tout, rien = b.m._course_redressement(3.0)
check(f"Libres : +3° atteints ({tout:+.1f}°, « {rien} »), pose du port, graine, consigne et références "
      f"inchangées", tout == 3.0 and rien == "" and b.m._rigide is rig0 and b.m._port0["q"] == q_port0
      and b.m._q == q_cmd0 and all(np.array_equal(ori0[c], b.m._port0["ori0"][c]) for c in ori0))
j = b.borner(1.5)
court, butee = b.m._course_redressement(4.0)
autre, _ = b.m._course_redressement(-4.0)
check(f"Le bras droit borné à +1,5° ({j}) : +4° voulus, {court:+.1f}° atteints — « {butee} » ; dans "
      f"l'autre sens, {autre:+.1f}° ; rien changé",
      abs(court - 1.5) < 1e-9 and butee.startswith(f"bras droit, {j} à 0.0") and "de sa butée" in butee
      and autre == -4.0 and b.m._rigide is rig0 and b.m._port0["q"] == q_port0)

section("2. La course suffit : le geste d'avant")
b = Banc(penche=-3.8)
b.marcher(12.0)
gestes, faits = b.lignes("port : carton à "), b.lignes("port : carton redressé")
check(f"Entré à -3,8° : « {gestes[:1] and gestes[0][-120:]} » ; « {faits[:1] and faits[0][:70]}… »",
      gestes and re.search(r"les deux mains tournent de \+3\.[78]° autour de leur ligne", gestes[0])
      and gestes[0].endswith("course des bras vérifiée") and faits
      and not b.lignes("port : pas de redressement"))

section("3. Elle ne suffit pas : le geste ne commence pas, l'OS dit pourquoi")
b = Banc(penche=-4.0)
j = b.borner(1.5)
b.marcher(12.0)
refus = b.lignes("port : pas de redressement")
demandes = b.lignes("port : carton vu tourné de")
check(f"Vu à -4° : « {refus[:1] and refus[0][:230]}… »",
      len(refus) == 1 and "les bras n'ont pas la course, il en faudrait +4.0°, ils vont jusqu'à +1.5°"
      in refus[0] and f"bras droit, {j} à 0.0" in refus[0]
      and "plus de redressement pendant ce port" in refus[0])
check(f"Aucun geste commencé, aucun « manqué » ; {len(demandes)} arrêt pour lui, le port reprend "
      f"({b.r.x:.1f} m faits), compté (redressements_sans_course : "
      f"{b.m.stats.get('redressements_sans_course')})",
      not b.lignes("port : carton à ") and not b.lignes("port : redressement manqué")
      and len(demandes) == 1 and b.m.etat is Etat.TENU and not b.m.a_reposer and b.r.x > 1.0
      and b.m.stats.get("redressements_sans_course") == 1)
b.m.mesures.rotation = lambda: 6.5               # la caméra : 6,5°, le seuil
b.marcher(4.0)
check("… et l'alerte veille : vu à 6,5°, revérifiée à l'arrêt, port interrompu",
      b.lignes("transport interrompu") and "confirmé à l'arrêt" in b.lignes("transport interrompu")[0]
      and b.m.a_reposer)

section("4. Elle suffit tout juste : le geste va jusque-là, et l'OS le dit")
b = Banc(penche=-4.0)
j = b.borner(3.0)
b.marcher(12.0)
gestes, faits = b.lignes("port : carton à "), b.lignes("port : carton redressé")
check(f"Vu à -4°, la course à +3° (assez pour {R.redressee_deg:g}° près) : « {gestes[:1] and gestes[0][-150:]} »",
      gestes and "les deux mains tournent de +3.0° autour de leur ligne" in gestes[0]
      and f"course des bras jusque-là seulement (bras droit, {j}" in gestes[0]
      and gestes[0].endswith("+4.0° voulus"))
check(f"… redressé : « {faits[:1] and faits[0][:90]}… », jamais en butée en plein geste",
      faits and not b.lignes("port : redressement manqué") and b.m.etat is Etat.TENU)

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
