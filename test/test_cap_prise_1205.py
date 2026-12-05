"""
La pose de prise et le cap du robot (essai GPU du 5 décembre 2026, 10 h 40 ;
docs/validation_port_carton.md §23).

Constat (test_port_1205) : depuis #50, la pose de prise est comptée le long du
cap MESURÉ du robot (bon pour 2 à 3° d'écart : les mains finissent sur le
centre du carton, test_insertion_1959). Mais chaque nouvelle pose comptée sur
le cap mesuré à la précédente en garde l'erreur, et chaque déplacement en
ajoute : 86,8° → 83,4° → 79,6° → 76,7° pour un cap de prise de 90° (le carton
à 90,4°) : carton pris de travers de 13,7°, puis la marche l'a fait basculer
entre les paumes.
Correction : le cap mesuré ne compte qu'à tol_cap_prise_deg (4°) près du cap
de prise ; au-delà, le robot se réaligne face à la table (un réalignement,
realignements_max au plus), puis c'est un nouvel accostage.
  1. à 86,8° (le premier cap de l'essai) : la pose de prise comptée le long
     du cap mesuré, comme #50, et les mains sur le centre du carton ;
  2. à 79,6° (le troisième) : « robot de travers », réalignement face à la
     table, puis la pose de prise comptée à 4° près du cap de prise, les
     mains sur le centre du carton ;
  3. sans la correction (tolérance sans borne), à 79,6° : la pose de prise
     comptée sur 79,6°, à 10° de la table et du carton ;
  4. le carton poussé pendant l'insertion, le robot de travers : le recul à
     la pose d'attente se fait face à la table, jamais sur le cap de travers.
En 1, la vraie chaîne de perception du banc (ChaineT1) ; en 2 et 3, une
perception parfaite (le carton là où il est) : au-delà de 84° de cap, l'image
synthétique du banc ne détache plus la masse verte de la table (masque de
0,91 × 0,73 m, écarté), quand l'essai l'a vue à 79,6° ; c'est la façade qu'on
juge ici.
Sans la correction, 2 et 4 échouent.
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
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
CFG = ConfigFacade(requete="{couleur}")
SANS = dataclasses.replace(CFG, tol_cap_prise_deg=180.0)
L_, P_, H_ = 0.24, 0.20, 0.20
ZC = sd.PLATEAU + sd.HAUTEUR_CARTON / 2
Y_ATTENTE = sd.Y_CARTON - 0.417 - 0.37


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


class Banc:
    """Le robot simulé immobile à la pose d'attente devant la masse verte (x = 4,00,
    lacet 90,4° comme le carton de l'essai), de cap `cap_deg`, la vraie chaîne de
    perception rendue (ChaineT1), la façade réglée par `cfg`."""

    def __init__(self, cap_deg, cfg=CFG, parfaite=False):
        self.t = [1.0]
        self.cible = SimulatedObject("masse vert", (4.00, sd.Y_CARTON, ZC),
                                     lacet=math.radians(90.4))
        objets = [self.cible] + [SimulatedObject("carton rouge", (x, sd.Y_CARTON, ZC),
                                                 lacet=math.pi / 2) for x in (3.60, 4.40)]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = SimulatedRobot(objects=objets, horloge=lambda: self.t[0], contact_main_m=0.11,
                                    poignets_29dof=True,
                                    start=(4.0, Y_ATTENTE, math.radians(cap_deg)))
            self.r.start(fil=False)
        self.r.PELVIS_HEIGHT_M = 0.748
        self.chaine = CT.ChaineT1(self.r)
        self.journal = []
        self.f = FacadeServices(self.r.navigation, self.r.locomotion, self.r.manipulation,
                                self.chaine.percep, self.r._pose2d, self.r.clock,
                                cap_prise=sd.CAP_PRISE, journal=self.journal.append, cfg=cfg)
        if parfaite:
            f, o = self.f, self.cible

            def vrai(couleur="vert"):
                return Colis(couleur, tuple(float(v) for v in o.position), 0.9, float(o.lacet),
                             "", "perception parfaite")

            def chercher(couleur, fusion=True):
                f.instant_image = self.t[0]
                return [vrai(couleur)]
            f.chercher = chercher
            f._revoir_de_pres = lambda v: (vrai(v.couleur), self.t[0], "")

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()
                self.f.tick()

    def inserer(self):
        """L'accostage depuis la pose d'attente : pré-saisie, observation (et
        réalignement s'il le faut), insertion, jusqu'au contrôle à la pose de prise
        (ou l'échec)."""
        f, m = self.f, self.r.manipulation
        colis = Colis("vert", (4.00, sd.Y_CARTON, ZC), 0.25, math.radians(90.0))
        f._colis_vise, f._observation_requise, f._realignements = colis, True, 0
        f._insertion, _ = f._cible_prise(colis.position)
        m.presaisir(Objet(colis.position, L_, P_, H_, lacet=colis.lacet),
                    jeu=f.cfg.jeu_presaisie_m)
        t0 = self.t[0]
        while m.etat is not Etat.PRET and self.t[0] - t0 < 5.0:
            self.pas()
        f._etat_accostage = "EN_ROUTE"
        f._debut_observation()
        t0 = self.t[0]
        while f._etat_accostage == "EN_ROUTE" and f._phase not in ("CONTROLE",) \
                and self.t[0] - t0 < 60.0:
            self.pas()
        return f._phase, f._etat_accostage

    def milieu_mains(self):
        """Le milieu des paumes MESURÉES, par rapport au centre du carton (m, vers la
        gauche du robot)."""
        m = self.r.manipulation
        g, d = m._modele.mains({**m._articulations_fixes(), **m._angles_mesures()})
        cap = self.r.heading
        lat = np.array([-math.sin(cap), math.cos(cap)])
        dev = np.array([math.cos(cap), math.sin(cap)])
        milieu = np.array([self.r.x, self.r.y]) + (g[0] + d[0]) / 2 * dev + (g[1] + d[1]) / 2 * lat
        return float((milieu - np.array(self.cible.position[:2])) @ lat)


def travers(lignes):
    return [j for j in lignes if "robot de travers" in j]


section("1 à 3. La pose de prise comptée sur le cap mesuré, à 4° près du cap de prise")
b = Banc(86.8)
ph, et = b.inserer()
check(f"Cap de 86,8° à la pose d'attente (le premier de l'essai) : pose de prise comptée sur "
      f"{math.degrees(b.f._insertion.cap):.1f}° (le cap mesuré, comme #50), pas de réalignement, "
      f"arrivé ({ph}), le milieu des mains à {100 * b.milieu_mains():+.1f} cm du centre du carton",
      abs(math.degrees(b.f._insertion.cap) - 86.8) < 0.5 and not travers(b.journal)
      and ph == "CONTROLE" and abs(b.milieu_mains()) <= CFG.tol_position + 0.003,
      f"{ph} {et} {b.journal[-4:]}")
b = Banc(79.6, parfaite=True)
ph, et = b.inserer()
vu = travers(b.journal)
cap_fin = math.degrees(b.r.heading)
check(f"Cap de 79,6° (le troisième) : « {vu[:1] and vu[0][:150]}… » ; puis la pose de prise "
      f"comptée sur {math.degrees(b.f._insertion.cap):.1f}°, le robot à {cap_fin:.1f}°, arrivé "
      f"({ph}), le milieu des mains à {100 * b.milieu_mains():+.1f} cm du centre du carton",
      len(vu) == 1 and "réalignement (1/" in vu[0] and "face à la table" in vu[0]
      and abs(math.degrees(b.f._insertion.cap) - 90.0) <= CFG.tol_cap_prise_deg
      and abs(cap_fin - 90.0) <= CFG.tol_cap_prise_deg and ph == "CONTROLE"
      and abs(b.milieu_mains()) <= CFG.tol_position + 0.003,
      f"{ph} {et} {b.journal[-6:]}")
b = Banc(79.6, cfg=SANS, parfaite=True)
ph, et = b.inserer()
check(f"Sans la correction, à 79,6° : la pose de prise comptée sur "
      f"{math.degrees(b.f._insertion.cap):.1f}°, à {90.4 - math.degrees(b.f._insertion.cap):.1f}° "
      f"du carton (l'essai : 13,7°), sans réalignement",
      abs(math.degrees(b.f._insertion.cap) - 79.6) < 0.5 and not travers(b.journal))

section("4. Le carton poussé, le robot de travers : le recul face à la table")


def pousse(cfg):
    """Le contrôle à la pose de prise (cap 80°) revoit le carton 3 cm plus loin :
    la pose d'attente du recul."""
    b = Banc(80.0, cfg=cfg)
    f = b.f
    v = Colis("vert", (4.00, sd.Y_CARTON, ZC), 0.25, math.radians(90.4))
    f._observe, f._colis_vise, f._realignements = v, v, 0
    f._ctl = {"debut": b.t[0], "appel": -math.inf, "image_prec": None, "lues": 0,
              "images": [], "rejets": []}
    revu = Colis("vert", (4.00, sd.Y_CARTON + 0.03, ZC), 0.25, math.radians(90.4))

    def revoir(_):
        return revu, b.t[0], ""
    f._revoir_de_pres = revoir
    for _ in range(4 * cfg.images_controle):
        b.t[0] += cfg.intervalle_observation_s
        if f._ctl is None:
            break
        f._controler()
    return b


b = pousse(CFG)
recul = [j for j in b.journal if "recul à la pose d'attente" in j]
check(f"Avec la correction : « {recul[:1] and recul[0][:90]}… », la pose d'attente au cap de "
      f"{math.degrees(b.f._cible.cap):.1f}° (cap de prise 90°)",
      recul and abs(math.degrees(b.f._cible.cap) - 90.0) < 0.5, f"{b.journal[-3:]}")
b = pousse(SANS)
check(f"Sans la correction : au cap de {math.degrees(b.f._cible.cap):.1f}° (celui du robot de "
      f"travers)", abs(math.degrees(b.f._cible.cap) - 80.0) < 0.5)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
