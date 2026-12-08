"""
L'insertion des mains autour de la masse de calibration : pourquoi elle était
encore poussée à l'essai GPU du 5 décembre 2026, 16 h 16 (2,7 cm, puis 1,0 cm
et 4,4°, « 2 réalignements déjà », calibration non faite) malgré #50 et #51
(docs/validation_port_carton.md §24.5).

Mesuré (test_port_1616, §6) : le cap a dérivé PENDANT chaque insertion (-1,1°,
-2,9° ; -3,2° pour le carton rouge), la base arrêtée et relancée par le gardien
de proximité (une personne à 1,5-1,8 m : vitesse ×0,6 à ×0,8, sous la bande
morte de la marche) ; l'accostage l'arrêtait à 2,3° de son cap (tol_cap), et la
marche, qui suit sa consigne en 0,4 s, le dépassait encore : les mains, 0,4 m
devant le bassin, finies jusqu'à 1,6 cm de côté et leurs paumes de biais, sur
3,5 cm de jeu.

La correction : pendant l'insertion, le cap tenu à tol_cap_insertion (1°).
Ici, la façade et le robot simulé, la masse verte de l'essai (x = 4,00) ; la
marche comme au banc (sa consigne suivie en 0,4 s, rien sous 0,05) et, pendant
l'insertion, le cap qui dérive comme à l'essai (-2,9° sur ses 0,37 m) :
  1. avant (le cap tenu à 2,3° pendant l'insertion) : arrivé à 2,3° de
     travers, les mains 2,6 cm de côté du centre de la masse : moins de 1 cm
     de jeu du côté le plus serré, que le balancement de la marche mange ;
  2. après : à 1,4° au plus (1° et le dépassement de la marche, qui retombe
     dans la tolérance), les mains deux fois moins de côté, 2 cm de jeu au
     moins ; la pose de prise atteinte, rien d'autre ne change (la position
     à 1,5 cm près).
"""
import contextlib
import dataclasses
import io
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.apps.tri_colis import scene_demo as sd  # noqa: E402
from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices  # noqa: E402
from axis_os.apps.tri_colis.logique import Colis  # noqa: E402
from axis_os.services.locomotion.service import Twist  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
CFG = ConfigFacade(requete="{couleur}")
L_, P_, H_ = 0.24, 0.20, 0.20
ZC = sd.PLATEAU + sd.HAUTEUR_CARTON / 2
Y_PRISE = sd.Y_CARTON - 0.417
Y_ATTENTE = Y_PRISE - 0.37
DERIVE_RAD_M = math.radians(-2.9) / 0.37      # le cap pendant l'insertion, par mètre fait
REPONSE_S, BANDE_MORTE = 0.4, 0.05            # la marche du banc


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


class Banc:
    """Le robot simulé à la pose d'attente devant la masse verte, la vraie chaîne
    de perception rendue (ChaineT1), la façade ; la marche et la dérive de
    l'essai (voir plus haut)."""

    def __init__(self, cfg):
        self.t = [1.0]
        self.cible = SimulatedObject("masse vert", (4.00, sd.Y_CARTON, ZC), lacet=math.pi / 2)
        objets = [self.cible] + [SimulatedObject("carton rouge", (x, sd.Y_CARTON, ZC),
                                                 lacet=math.pi / 2) for x in (3.60, 4.40)]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = SimulatedRobot(objects=objets, horloge=lambda: self.t[0], contact_main_m=0.11,
                                    poignets_29dof=True,
                                    start=(4.0, Y_ATTENTE, math.radians(90.0)))
            self.r.start(fil=False)
        self.r.PELVIS_HEIGHT_M = 0.748
        self.chaine = CT.ChaineT1(self.r)
        self.journal = []
        self.f = FacadeServices(self.r.navigation, self.r.locomotion, self.r.manipulation,
                                self.chaine.percep, self.r._pose2d, self.r.clock,
                                cap_prise=sd.CAP_PRISE, journal=self.journal.append, cfg=cfg)
        self.f._bande_morte = lambda: BANDE_MORTE
        avancer, suivie = self.r._avancer, [0.0, 0.0, 0.0]

        def comme_au_banc(twist):
            k = min(1.0, self.r._dt / REPONSE_S)
            for i, v in enumerate((twist.vx, twist.vy, twist.wz)):
                suivie[i] += (float(v) - suivie[i]) * k
            vx, vy, wz = (v if abs(v) >= BANDE_MORTE else 0.0 for v in suivie)
            avancer(Twist(vx, vy, wz))
            if self.f._phase == "INSERTION":
                self.r.heading += DERIVE_RAD_M * math.hypot(vx, vy) * self.r._dt
        self.r._avancer = comme_au_banc
        self.caps = []

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()
                self.f.tick()
                if self.f._phase == "INSERTION":
                    self.caps.append(math.degrees(self.r.heading) - 90.0)

    def inserer(self):
        """Pré-saisie, observation, insertion, jusqu'au contrôle à la pose de prise."""
        f, m = self.f, self.r.manipulation
        colis = Colis("vert", (4.00, sd.Y_CARTON, ZC), 0.25, math.pi / 2)
        f._colis_vise, f._observation_requise, f._realignements = colis, True, 0
        f._insertion, _ = f._cible_prise(colis.position)
        m.presaisir(Objet(colis.position, L_, P_, H_, lacet=colis.lacet), jeu=CFG.jeu_presaisie_m)
        t0 = self.t[0]
        while m.etat is not Etat.PRET and self.t[0] - t0 < 5.0:
            self.pas()
        f._etat_accostage = "EN_ROUTE"
        f._debut_observation()
        t0 = self.t[0]
        while f._etat_accostage == "EN_ROUTE" and f._phase != "CONTROLE" and self.t[0] - t0 < 60.0:
            self.pas()
        self.pas(50)                               # la marche finit de s'arrêter
        return f._etat_accostage

    def mains(self):
        """Le milieu des paumes MESURÉES par rapport au centre de la masse (m, vers
        la gauche du robot), et le cap (degrés, depuis celui de la prise)."""
        m = self.r.manipulation
        g, d = m._modele.mains({**m._articulations_fixes(), **m._angles_mesures()})
        cap = self.r.heading
        lat = np.array([-math.sin(cap), math.cos(cap)])
        dev = np.array([math.cos(cap), math.sin(cap)])
        milieu = np.array([self.r.x, self.r.y]) + (g[0] + d[0]) / 2 * dev + (g[1] + d[1]) / 2 * lat
        return float((milieu - np.array(self.cible.position[:2])) @ lat), math.degrees(cap) - 90.0


resultats = {}
for nom, cfg in (("avant", dataclasses.replace(CFG, tol_cap_insertion=CFG.tol_cap)), ("après", CFG)):
    b = Banc(cfg)
    fin = b.inserer()
    cote, cap = b.mains()
    resultats[nom] = (fin, cote, cap, min(b.caps, default=0.0), 100 * (CFG.jeu_presaisie_m - abs(cote)))

section("1. Avant : le cap tenu à 2,3° pendant l'insertion")
fin, cote, cap, pire, jeu = resultats["avant"]
check(f"Arrivé à la pose de prise ({fin}) à {cap:+.1f}° de son cap (au pire {pire:+.1f}° en "
      f"chemin), les mains {100 * cote:+.1f} cm de côté du centre de la masse : {jeu:.1f} cm de jeu "
      f"du côté le plus serré, sur {100 * CFG.jeu_presaisie_m:g}",
      fin == "ARRIVE" and abs(cap) > 1.8 and jeu < 1.2)

section("2. Après : le cap tenu à 1° pendant l'insertion")
fin, cote, cap, pire, jeu = resultats["après"]
check(f"Arrivé à la pose de prise ({fin}) à {cap:+.1f}° de son cap (au plus "
      f"{math.degrees(CFG.tol_cap_insertion):.0f}° et le dépassement de la marche ; au pire "
      f"{pire:+.1f}° en chemin), les mains {100 * cote:+.1f} cm de côté : {jeu:.1f} cm de jeu du "
      f"côté le plus serré",
      fin == "ARRIVE" and abs(cap) <= 1.45 and jeu >= 2.0)
check(f"Le reste ne change pas : la tolérance de cap hors de l'insertion "
      f"{math.degrees(CFG.tol_cap):.1f}°, celle de position {100 * CFG.tol_position:g} cm",
      abs(CFG.tol_cap - 0.04) < 1e-9 and abs(CFG.tol_position - 0.015) < 1e-9)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
