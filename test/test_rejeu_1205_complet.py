"""
Rejeu complet de l'essai GPU du 5 décembre 2026, 10 h 40 (T1, --masse-carton
0.5, main après #50 ; docs/validation_port_carton.md §23), avec le modèle du
carton tenu du robot simulé (il ne suit les mains que par le frottement de
leurs contacts) : le carton rouge de 0,5 kg (x = 4,40) pris, porté vers le
poste A.

Comme à l'essai :
  - chaque arrêt à la pose d'attente finit 3,3° à droite de son cap (l'essai :
    86,8 puis 79,6° pour un cap de prise de 90° ; l'insertion qui suivait en
    ajoutait autant, 83,4 et 76,7°, ce que le banc ne rejoue pas : à 13° de
    travers, les bras du robot simulé ne se posent pas pour la pesée, et la
    prise est refusée) ;
  - la première insertion pousse le carton (2,5 cm ; l'essai : revu à 2,3 cm
    et 1,3°) : recul à la pose d'attente, nouvelle observation ;
  - les contacts de l'essai : la ligne des mains 8,8 cm au-dessus du centre
    du carton, lui 0,3 cm devant elle, leur frottement en rotation retenant
    0,058 N·m (test_redressement_port) ; le carton entre au port penché de
    -3,8° ;
  - perception parfaite (le carton là où il est) : au-delà de 84° de cap,
    l'image synthétique du banc ne le détache plus de la table
    (test_cap_prise_1205).
  1. sans les corrections (le cap mesuré compté sans borne, pas de
     redressement) : pris de travers (7°), il glisse en marchant jusqu'à 6° :
     alerte, confirmée à l'arrêt, port interrompu ; repose refusée loin de sa
     table, carton gardé, rien de lâché : 0 trié — l'essai ;
  2. avec : après le recul, le robot de travers à l'observation (83,4°) se
     réaligne face à la table, pris moins de travers ; redressé à l'arrêt avant
     le premier pas, puis à 3° en marchant : jamais 6°, porté jusqu'au poste A
     et déposé sur son plateau.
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
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
R = ReglagesPrise()
DERIVE = math.radians(3.3)               # chaque arrêt d'attente, 3,3° à droite (l'essai)
RETENU, D, E = 0.058, 0.088, 0.003       # les contacts et la géométrie de l'essai au port
PENCHE = -3.8                            # degrés, sens de la caméra : en entrant au port
ZC = sd.PLATEAU + sd.HAUTEUR_CARTON / 2
PLATEAUX = [(t.xmin, t.xmax, t.ymin, t.ymax, sd.PLATEAU)
            for t in (sd.TABLE_PRISE, *sd.TABLES_DEPOSE.values())]
CFG = ConfigFacade(requete="{couleur}", position_face_avant=False)


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(titre):
    print(f"\n{'=' * 66}\n  {titre}\n{'=' * 66}")


class Rejeu:
    """L'essai rejoué, `corrige` : avec les corrections (tol_cap_prise_deg,
    redressement), ou sans (ce qu'était main après #50)."""

    def __init__(self, corrige):
        self.t = [0.0]
        self.vise = SimulatedObject("carton rouge", (4.40, sd.Y_CARTON, ZC), masse_kg=0.5,
                                    lacet=math.pi / 2, frottement=0.8)
        objets = [self.vise,
                  SimulatedObject("carton bleu", (4.00, sd.Y_CARTON, ZC), masse_kg=0.5,
                                  lacet=math.pi / 2, frottement=0.8),
                  SimulatedObject("carton rouge", (3.60, sd.Y_CARTON, ZC), masse_kg=0.5,
                                  lacet=math.pi / 2, frottement=0.8)]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = r = SimulatedRobot(objects=objets, horloge=lambda: self.t[0],
                                        contact_main_m=0.11, poignets_29dof=True,
                                        carte=sd.carte(), plateaux=PLATEAUX,
                                        start=(sd.POSTES["prise"].x, sd.POSTES["prise"].y,
                                               sd.CAP_PRISE))
            r.start(fil=False)
        self.m = m = r.manipulation
        if not corrige:
            m.r = dataclasses.replace(m.r, rotation_redressement_deg=99.0)
        self.journal, self.journal_manip = [], []
        m._journal = self.journal_manip.append
        self.chaine = CT.ChaineT1(r, echelle=0.5)
        self.f = f = FacadeServices(r.navigation, r.locomotion, m, self.chaine.percep,
                                    r._pose2d, r.clock,
                                    cap_prise=sd.CAP_PRISE, journal=self.journal.append,
                                    cfg=CFG if corrige else dataclasses.replace(
                                        CFG, tol_cap_prise_deg=180.0),
                                    postes_depose=sd.postes_depose())
        f.chercher = self._chercher
        f._revoir_de_pres = lambda v: (self._proche(v), self.t[0], "")
        nav_tick = r.navigation.tick

        def nav_puis_facade():
            # L'ordre du banc T1 (test_isaac_t1_tri_usine) : navigation, façade,
            # locomotion, manipulation : l'arrêt que la façade demande (bras qui
            # redressent, marge à juger) part vers la base au même pas.
            fait = nav_tick()
            f.tick()
            return fait
        r.navigation.tick = nav_puis_facade
        accoster = f._pas_accostage
        self.caps, self.insertions = [], 0

        def accostage_qui_derive():
            e = accoster()
            if e != "ARRIVE" or r.held is not None:
                return e
            if f._phase == "ACCOSTAGE":
                # L'arrêt à la pose d'attente finit à droite de son cap, comme à l'essai.
                r.heading = f._cible.cap - DERIVE
            self.caps.append((f._phase, math.degrees(r.heading)))
            if f._phase == "INSERTION":
                self.insertions += 1
                if self.insertions == 1:
                    # La première insertion de l'essai a poussé le carton.
                    x, y, z = self.vise.position
                    self.vise.position = (x + 0.009, y + 0.023, z)
                    self.vise.lacet += math.radians(0.4)
            return e
        f._pas_accostage = accostage_qui_derive
        self.injecte, self.vues, self.cap_prise = False, [], None

    def _vus(self, couleur):
        return [Colis(couleur, tuple(float(v) for v in o.position), 0.9, float(o.lacet), "",
                      "perception parfaite")
                for o in self.r.objects if o.label.endswith(couleur) and o is not self.r.held]

    def _chercher(self, couleur, fusion=True):
        self.f.instant_image = self.t[0]
        return self._vus(couleur)

    def _proche(self, v):
        vus = sorted(self._vus(v.couleur), key=lambda c: math.dist(c.position[:2], v.position[:2]))
        return vus[0] if vus else None

    def pas(self, n=1):
        r, m = self.r, self.m
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += r._dt
                r.pas()
                if m.etat is Etat.TENU and r.held is self.vise and not self.injecte:
                    # Au port, les contacts et la géométrie de l'essai, et penché comme lui.
                    self.injecte, self.cap_prise = True, math.degrees(r.heading)
                    c = r._centre_tenu
                    r._centre_tenu = np.array([E, float(c[1]), -D])
                    r.RAYON_CONTACT_M = RETENU / (2.0 * (2.0 / 3.0) * 0.8
                                                  * min(r.forces_contact.values()))
                    r.rotation_objet_deg = -PENCHE
                if m.etat is Etat.TENU and m.rotation_vue is not None:
                    self.vues.append((self.t[0], m.rotation_vue, m.penche, r._vx_suivie))

    def jusqua(self, fini, duree):
        t0 = self.t[0]
        while not fini() and self.t[0] - t0 < duree:
            self.pas()
        return fini()

    def prendre(self):
        """Le carton rouge de x = 4,40 : accostage, observation, insertion,
        contrôle, prise, pesée, marge jugée base arrêtée."""
        f, m = self.f, self.m
        self.pas(20)
        vus = f.chercher("rouge")
        colis = min(vus, key=lambda c: abs(c.position[0] - 4.40))
        ok, raison = f.accoster(colis)
        if ok:
            self.jusqua(lambda: f.navigation() in ("ARRIVE", "ECHEC"), 240.0)
            ok, raison = (f.navigation() == "ARRIVE", f.navigation())
        if ok:
            ok, raison = f.prendre(f._observe)
            self.jusqua(lambda: m.etat is Etat.ECHEC or (m.etat is Etat.TENU and m.port_pret),
                        60.0)
        return ok and m.etat is Etat.TENU and m.port_pret, raison

    def porter(self, poste="A"):
        """Vers le poste : jusqu'à l'arrivée, ou l'arrêt du port (rotation
        confirmée : la logique de tri tente alors la repose sûre)."""
        f, m = self.f, self.m
        ok, raison = f.aller_au_poste(poste)
        if not ok:
            return raison
        self.jusqua(lambda: f.navigation() in ("ARRIVE", "ECHEC") or f.manipulation() == "ECHEC",
                    300.0)
        return "ECHEC" if f.manipulation() == "ECHEC" else f.navigation()

    def lignes(self, debut):
        return [x for x in self.journal_manip if x.startswith(debut)]


section("1. Sans les corrections (main après #50) : l'essai")
a = Rejeu(corrige=False)
pris, raison = a.prendre()
caps = ", ".join(f"{c:.1f}° ({ph})" for ph, c in a.caps)
check(f"Arrêts de la base : {caps} ; pris à {a.cap_prise or 0:.1f}°, de travers de "
      f"{90.4 - (a.cap_prise or 0):.1f}° (l'essai : 76,7° et 13,7°), pesé {a.m.poids_carton or 0:.2f} "
      f"N, marge jugée base arrêtée",
      pris and a.cap_prise is not None and 90.4 - a.cap_prise > 6.0
      and abs((a.m.poids_carton or 0) / (9.81 * 0.5) - 1) < 0.1
      and a.lignes("port : marge de frottement"), f"{raison} {a.m.etat} {a.m.raison} {a.journal[-4:]}")
fin = a.porter("A")
interrompu = a.lignes("transport interrompu")
pire = max((abs(v) for _, v, _, _ in a.vues), default=0.0)
x0, y0 = 4.40, sd.Y_CARTON
loin = math.hypot(a.r.x - x0, a.r.y - y0)
check(f"Le port : « {interrompu[:1] and interrompu[0][:160]}… » ({fin}), à {loin:.1f} m de la "
      f"table de prise (l'essai : 3,7 m), la caméra jusqu'à {pire:.1f}°",
      fin == "ECHEC" and interrompu and "confirmé à l'arrêt" in interrompu[0] and a.m.a_reposer
      and pire >= R.rotation_vue_max_deg and not a.lignes("port : carton redressé"))
ok, pourquoi = a.f.reposer_colis()
a.pas(50)
check(f"Repose refusée loin de sa table : « {pourquoi[:140]}… » ; carton gardé, rien de lâché, "
      f"0 trié", not ok and "repose impossible" in pourquoi and a.r.held is a.vise
      and a.m.etat is Etat.TENU and not a.r.chutes, f"{ok} {a.m.etat} {a.r.chutes}")

section("2. Avec les corrections")
b = Rejeu(corrige=True)
pris, raison = b.prendre()
caps = ", ".join(f"{c:.1f}° ({ph})" for ph, c in b.caps)
check(f"Arrêts de la base : {caps} ; réaligné face à la table, pris à {b.cap_prise or 0:.1f}°, de "
      f"travers de {90.4 - (b.cap_prise or 0):.1f}° (au plus le cap de prise à "
      f"{CFG.tol_cap_prise_deg:g}° près et la dérive d'une insertion)",
      pris and b.cap_prise is not None and any("robot de travers" in x for x in b.journal)
      and 90.4 - b.cap_prise <= CFG.tol_cap_prise_deg + math.degrees(DERIVE) + 0.5,
      f"{raison} {b.m.etat} {b.m.raison} {b.journal[-4:]}")
fin = b.porter("A")
faits = b.lignes("port : carton redressé")
pire = max((abs(v) for _, v, _, _ in b.vues), default=0.0)
check(f"Le port jusqu'au poste A ({fin}) : {len(faits)} redressement(s) à l'arrêt, "
      + "; ".join(x.split(" (", 1)[1].split(")")[0] for x in faits[:4])
      + f" ; la caméra jamais au-delà de {pire:.1f}° (alerte à {R.rotation_vue_max_deg:g}°), "
      f"jamais interrompu",
      fin == "ARRIVE" and len(faits) >= 2 and pire < R.rotation_vue_max_deg
      and not b.lignes("transport interrompu") and b.r.held is b.vise,
      f"{fin} {b.m.etat} {b.m.raison} {b.journal[-4:]}")
ok, raison = b.f.poser()
b.jusqua(lambda: b.m.etat in (Etat.LIBRE, Etat.ECHEC), 40.0)
A = sd.TABLES_DEPOSE["A"]
x, y, z = b.vise.position
check(f"Posé sur le plateau du poste A ({x:.2f}, {y:.2f}, {z:.2f}), mains ouvertes, jamais tombé",
      ok and b.m.etat is Etat.LIBRE and b.r.held is None and A.xmin < x < A.xmax
      and A.ymin < y < A.ymax and abs(z - ZC) < 0.02 and not b.r.chutes,
      f"{raison} {b.m.etat} {b.m.raison} {b.vise.position} {b.r.chutes}")
check("Aucune consigne refusée par le garde-fou, aucune erreur de service",
      not a.r.errors and not b.r.errors, str((a.r.errors + b.r.errors)[:3]))

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
