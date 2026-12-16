"""
Mains à plat sur les faces (ReglagesPrise.mains_a_plat ; docs/validation_dex3.md
§9.6, docs/validation_port_carton.md §30), sans GPU, dans le robot simulé (G1
29 DOF, poignets commandés, mains caoutchouc) :

  1. sans : la paume touche le flanc inclinée de 12° au serrage du T1 (le
     roulis d'épaule, que les poignets à leur graine ne compensent pas) ;
  2. avec (faux par défaut tant que le GPU ne l'a pas validé ; les bancs
     Isaac T1 et de posture l'activent) : au plan, les poignets et le lacet
     d'épaule qui la posent à plat, dits au journal ; la paume COMMANDÉE à
     moins de 0,5° de roulis au serrage, au levage et au port, MESURÉE à moins
     de 3° ; le carton tenu ;
  3. jamais un saut : chaque consigne de poignet à moins de 0,02 rad de la
     précédente, aucune refusée par le garde-fou ; rendus à leur consigne
     d'avant une fois le carton reposé, puis rendus à la posture ;
  4. sans poignets commandés (HAL 23 DOF) : rien ne change.
"""
import contextlib
import io
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plancher_port  # noqa: E402
plancher_port.retirer()  # le plancher du port n'est pas l'objet de ce test (test_port_tenable)

from axis_os.hal.core.types import HALStatus  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

FAIL = 0
POIGNETS = tuple(f"{c}_{a}" for c in ("left", "right")
                 for a in ("wrist_roll_joint", "wrist_pitch_joint", "wrist_yaw_joint"))


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def composantes(m, q, lacet):
    """Inclinaison de la paume gauche sur sa face (degrés) : autour de l'axe x
    de la main (roulis : l'arête des doigts repliés penche sur le flanc) et
    autour de son axe z (lacet)."""
    n = np.array([-math.sin(lacet), math.cos(lacet), 0.0])
    _, rot = m._chaine("left").pose({**m._fixes, **q})
    paume, vise = -rot[:, 1], -n
    sortie = []
    for k in (0, 2):
        a = rot[:, k]
        u, v = paume - (paume @ a) * a, vise - (vise @ a) * a
        sortie.append(math.degrees(math.atan2(float(np.cross(u, v) @ a), float(u @ v))))
    return sortie


class Banc:
    """La prise du T1 (test_prise_pendule) : un carton de 1 kg, 0,24 m entre
    les mains, pris, levé, porté 2 s, puis lâché sur place."""

    def __init__(self, a_plat=True, poignets_29dof=True):
        self.t = [0.0]
        z = 0.80 + 0.10
        self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, z),
                                                         size=(0.24, 0.20, 0.20))],
                                horloge=lambda: self.t[0], contact_main_m=0.11,
                                poignets_29dof=poignets_29dof)
        self.r.start(fil=False)
        self.m = self.r.manipulation
        self.m.r = replace(self.m.r, mains_a_plat=a_plat)
        self.journal = []
        self.m._journal = self.journal.append
        self.refus = 0
        envoyer = self.r._envoyer

        def compter(cibles):
            st = envoyer(cibles)
            self.refus += sum(1 for v in st.values() if v is not HALStatus.OK)
            return st
        self.r._envoyer = compter
        self.inclin = {}          # état : (commandée, mesurée), au premier pas puis au dernier
        self.sauts = 0.0
        self.avant = {}
        self.pas(20)
        self.avant = {j: self.m._bras.get(j) for j in POIGNETS}
        self.m.prendre(Objet((0.41, 0.0, z), 0.24, 0.20, 0.20))
        t0 = self.t[0]
        while self.m.etat not in (Etat.TENU, Etat.ECHEC) and self.t[0] - t0 < 40.0:
            self.pas()
        self.pas(100)

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                prec = {j: self.m._q.get(j) for j in POIGNETS}
                self.t[0] += self.r._dt
                self.r.pas()
                for j in POIGNETS:
                    if prec[j] is not None and self.m._q.get(j) is not None:
                        self.sauts = max(self.sauts, abs(self.m._q[j] - prec[j]))
                e = self.m.etat
                if self.m._plan and e in (Etat.SERRAGE, Etat.LEVAGE, Etat.TENU):
                    lac = self.m._plan["lacet"]
                    mes = self.m._angles_mesures()
                    v = (composantes(self.m, self.m._consigne_complete(), lac),
                         composantes(self.m, mes, lac) if mes else None)
                    self.inclin.setdefault(e, [v, v])[1] = v


section("1. Sans : la paume de biais sur le flanc")
b0 = Banc(a_plat=False)
s0 = b0.inclin.get(Etat.SERRAGE, [[[0, 0]] * 2] * 2)[0]
check(f"Carton tenu ; au serrage, paume commandée inclinée de {s0[0][0]:+.1f}° en roulis "
      f"({s0[1][0]:+.1f}° mesurée) : de biais, comme au T1", b0.m.etat is Etat.TENU
      and abs(s0[0][0]) > 10.0 and abs(s0[1][0]) > 10.0, f"{b0.m.etat} {s0}")

section("2. Avec : la paume à plat")
b = Banc()
plan = next((ligne for ligne in b.journal if ligne.startswith("mains à plat : ")), "")
RACINE = Path(__file__).resolve().parents[1]
BANCS = [(RACINE / "sim" / "validation" / f).read_text(encoding="utf-8")
         for f in ("test_isaac_t1_tri_usine.py", "test_isaac_w5_gr00t_posture.py")]
check("Faux par défaut, activé par les bancs Isaac T1 et de posture ; au plan, les poignets et le "
      "lacet d'épaule dits au journal, paumes à moins de 0,5° de leurs faces au contact prévu",
      ReglagesPrise().mains_a_plat is False
      and all("reglages=replace(ReglagesPrise(), mains_a_plat=True)" in t for t in BANCS)
      and b.m.r.mains_a_plat is True and "left_wrist_roll_joint" in plan
      and "right_shoulder_yaw_joint" in plan
      and all(float(x) < 0.5 for x in plan.split("paumes à ")[1].split("°")[0].split(" et ")),
      plan)
pire_cmd = max(abs(v[0][0]) for e in (Etat.SERRAGE, Etat.LEVAGE, Etat.TENU)
               for v in b.inclin.get(e, [[[99, 0], None]] * 2))
pire_mes = max(abs(v[1][0]) for e in (Etat.SERRAGE, Etat.LEVAGE, Etat.TENU)
               for v in b.inclin.get(e, [[None, [99, 0]]] * 2))
check(f"Carton tenu ; paume commandée à {pire_cmd:.2f}° de roulis au plus (serrage, levage, port), "
      f"{pire_mes:.2f}° mesurée (souplesse des bras), contre {abs(s0[1][0]):.1f}° sans",
      b.m.etat is Etat.TENU and pire_cmd < 0.5 and pire_mes < 3.0, f"{b.m.etat} {b.inclin}")

section("3. Jamais un saut ; rendus une fois le carton reposé")
check(f"Consignes des poignets : {b.sauts:.3f} rad au plus d'un pas au suivant (0,02 admis) ; "
      f"aucune refusée par le garde-fou ({b.refus})", b.sauts <= 0.02 and b.refus == 0)
plats = {j: b.m._q[j] for j in POIGNETS}
with contextlib.redirect_stdout(io.StringIO()):
    depose = b.m.poser(sur_sa_table=True)
    for _ in range(1500):
        b.t[0] += b.r._dt
        b.r.pas()
        if b.m.etat is Etat.LIBRE:
            break
check("Reposé à sa place (poser) : le poignet revient à sa consigne d'avant la prise, puis la "
      "prise ne le commande plus (posture rendue)",
      depose.ok and b.m.etat is Etat.LIBRE and all(j not in b.m._q for j in POIGNETS)
      and all(abs(b.m._bras[j] - (b.avant[j] or 0.0)) < 1e-6 for j in POIGNETS
              if b.avant[j] is not None)
      and any(abs(plats[j] - (b.avant[j] or 0.0)) > 0.05 for j in POIGNETS),
      f"{b.m.etat} {[(j, b.m._bras.get(j), b.avant[j]) for j in POIGNETS]}")

section("4. Sans poignets commandés (HAL 23 DOF) : rien ne change")
c1, c0 = Banc(poignets_29dof=False), Banc(a_plat=False, poignets_29dof=False)
check("Mêmes consignes au bit près, avec ou sans le réglage ; rien au journal",
      c1.m.etat is c0.m.etat is Etat.TENU and c1.m._q == c0.m._q
      and not any(ligne.startswith("mains à plat") for ligne in c1.journal))

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
