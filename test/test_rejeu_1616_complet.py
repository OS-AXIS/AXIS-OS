"""
Rejeu complet de l'essai GPU du 5 décembre 2026, 16 h 16 (T1, --masse-carton
0.5, main après #51 ; docs/validation_port_carton.md §24), avec le modèle du
carton tenu du robot simulé : le carton rouge de 0,5 kg (x = 3,60) pris, porté
vers le poste A, monté au-dessus de son plateau.

Comme à l'essai :
  - les contacts au port : la ligne des mains 8,3 cm au-dessus du centre du
    carton, lui 0,6 cm devant elle (le relevé, contact_rel) ; leur frottement
    en rotation retient 0,08 N·m, calé sur le glissement mesuré à l'essai
    (+1° toutes les 3 s de marche entre les paumes ; ici 0,3 à 0,8°/s) : deux
    redressements au port, comme à l'essai ;
  - devant le plateau, la montée finie, une personne à 1 m retient la base
    8,4 s (le gardien de proximité, inchangé), et la caméra lit ce qu'elle
    lisait à l'essai, de 136,6 à 145,0 s ;
  - perception parfaite des cartons sur la table (test_cap_prise_1205).
  1. les lectures de l'essai (relevé) : les absurdes (-71 à -77°) écartées,
     ni alerte ni confirmation sur elles ; l'alerte sur les plausibles,
     revérifiée à l'arrêt, non confirmée (la caméra de l'essai les lisait 1,5
     à 1,9° trop bas : test_port_1616) ; puis la dépose : posé sur le plateau
     du poste A, 1 trié ;
  2. la vérité de l'essai devant le plateau, telle que la caméra corrigée la
     lit (à 0,6° près : test_vue_plateau_1616) : le carton tourné de +6 à
     +9,6° depuis la prise, et qui tournait encore base arrêtée : l'alerte,
     revérifiée à l'arrêt, confirmée, port interrompu ; la repose refusée loin
     de sa table, carton gardé, rien de lâché : 0 trié, à raison.
"""
import contextlib
import csv
import io
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plancher_port  # noqa: E402
plancher_port.retirer()  # le plancher du port n'est pas l'objet de ce test (test_port_tenable)

from axis_os.apps.tri_colis import scene_demo as sd  # noqa: E402
from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices  # noqa: E402
from axis_os.apps.tri_colis.logique import Colis  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402
from axis_os.testing.robot_simule import SimulatedPerson  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
R = ReglagesPrise()
RETENU, D, E = 0.08, 0.083, 0.006        # les contacts au port (voir plus haut)
ATTENTE_S = 8.4                          # la base retenue devant le plateau (essai : 136,6 → 145,0 s)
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


def devant_le_plateau():
    """Du relevé de l'essai, de 136,6 à 145,0 s (une ligne par main) : ce que
    la caméra lisait (depuis le torse, depuis la verticale), et la vérité
    depuis la prise (le carton dans le repère du bassin, moins la taille :
    par rapport au torse ; plus le bassin : dans le monde)."""
    lignes = list(csv.DictReader(open(Path(__file__).resolve().parent / "donnees"
                                      / "t1_port_20261205_1616.csv", encoding="utf-8")))

    def f_(v):
        return None if v in ("", None) else float(v)

    def prise(cle):
        return float(np.median([cle(r) for r in lignes if 88.0 <= float(r["t_s"]) <= 92.0]))
    monde = lambda r: f_(r["carton_tangage_ligne_deg"]) + f_(r["bassin_tangage_deg"])  # noqa: E731
    torse = lambda r: f_(r["carton_tangage_ligne_deg"]) - math.degrees(f_(r["taille_tangage_rad"]))  # noqa: E731
    m0, t0 = prise(monde), prise(torse)
    lus, vrai, vus = [], [], set()
    for r in lignes:
        t = float(r["t_s"])
        if 136.6 <= t <= 145.1 and t not in vus:
            vus.add(t)
            lus.append((t - 136.64, f_(r["rotation_vue_deg"]), f_(r["rotation_vue_verticale_deg"])))
            vrai.append((t - 136.64, torse(r) - t0, monde(r) - m0))
    return lus, vrai


LUS, VRAI = devant_le_plateau()


class Rejeu:
    """L'essai rejoué ; devant le plateau, la caméra lit `lectures` ((dt, depuis le
    torse, depuis la verticale), dt depuis la fin de la montée)."""

    def __init__(self, lectures):
        self.t = [0.0]
        self.lectures = lectures
        self.vise = SimulatedObject("carton rouge", (3.60, sd.Y_CARTON, ZC), masse_kg=0.5,
                                    lacet=math.pi / 2, frottement=0.8)
        objets = [self.vise,
                  SimulatedObject("carton bleu", (4.00, sd.Y_CARTON, ZC), masse_kg=0.5,
                                  lacet=math.pi / 2, frottement=0.8),
                  SimulatedObject("carton rouge", (4.40, sd.Y_CARTON, ZC), masse_kg=0.5,
                                  lacet=math.pi / 2, frottement=0.8)]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = r = SimulatedRobot(objects=objets, horloge=lambda: self.t[0],
                                        contact_main_m=0.11, poignets_29dof=True,
                                        carte=sd.carte(), plateaux=PLATEAUX,
                                        start=(sd.POSTES["prise"].x, sd.POSTES["prise"].y,
                                               sd.CAP_PRISE))
            r.start(fil=False)
        self.m = m = r.manipulation
        self.journal, self.journal_manip = [], []
        m._journal = self.journal_manip.append
        self.chaine = CT.ChaineT1(r, echelle=0.5)
        self.f = f = FacadeServices(r.navigation, r.locomotion, m, self.chaine.percep,
                                    r._pose2d, r.clock, cap_prise=sd.CAP_PRISE,
                                    journal=self.journal.append, cfg=CFG,
                                    postes_depose=sd.postes_depose())
        f.chercher = self._chercher
        f._revoir_de_pres = lambda v: (self._proche(v), self.t[0], "")
        nav_tick = r.navigation.tick

        def nav_puis_facade():
            # L'ordre du banc T1 (test_isaac_t1_tri_usine) : navigation, façade,
            # locomotion, manipulation.
            fait = nav_tick()
            f.tick()
            return fait
        r.navigation.tick = nav_puis_facade
        self.injecte, self.fin_montee, self.avant = False, None, None
        self.au_port, self.devant = [], []           # (instant, vue, base arrêtée)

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

    def _lecture(self, k, lire):
        dt = self.t[0] - self.fin_montee
        if dt > self.lectures[-1][0] + 0.1:
            return lire()                             # la caméra du robot simulé, ensuite
        lu = None
        for e in self.lectures:
            if e[0] > dt + 1e-9:
                break
            lu = e[k]
        return lu

    def pas(self, n=1):
        r, m = self.r, self.m
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += r._dt
                r.pas()
                if m.etat is Etat.TENU and r.held is self.vise and not self.injecte:
                    # Au port, les contacts et la géométrie de l'essai.
                    self.injecte = True
                    c = r._centre_tenu
                    r._centre_tenu = np.array([E, float(c[1]), -D])
                    r.RAYON_CONTACT_M = RETENU / (2.0 * (2.0 / 3.0) * 0.8
                                                  * min(r.forces_contact.values()))
                if self.avant is Etat.MONTEE and m.etat is Etat.TENU and m._franchi is not None \
                        and self.fin_montee is None:
                    # Devant le plateau, comme à l'essai : une personne à 1 m retient
                    # la base, la caméra lit ce qu'elle lisait.
                    self.fin_montee = self.t[0]
                    p = r._pose2d()
                    x, y = p.x + math.cos(p.cap), p.y + math.sin(p.cap)
                    r.people.append(SimulatedPerson(x, y).wait(ATTENTE_S)
                                    .walk_to(x + 3.0, y - 3.0, speed_mps=1.0))
                    lire, lire_v = m.mesures.rotation, m.mesures.rotation_verticale
                    m.mesures.rotation = lambda: self._lecture(1, lire)
                    m.mesures.rotation_verticale = lambda: self._lecture(2, lire_v or (lambda: None))
                self.avant = m.etat
                if m.etat is Etat.TENU and m.rotation_vue is not None:
                    (self.au_port if self.fin_montee is None else self.devant).append(
                        (self.t[0], m.rotation_vue, m.penche))

    def jusqua(self, fini, duree):
        t0 = self.t[0]
        while not fini() and self.t[0] - t0 < duree:
            self.pas()
        return fini()

    def prendre(self):
        """Le carton rouge de x = 3,60 : accostage, observation, insertion,
        contrôle, prise, pesée, marge jugée base arrêtée."""
        f, m = self.f, self.m
        self.pas(20)
        colis = min(f.chercher("rouge"), key=lambda c: abs(c.position[0] - 3.60))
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
        """Vers le poste, montée au-dessus de son plateau comprise : jusqu'à
        l'arrivée, ou l'arrêt du port."""
        f = self.f
        ok, raison = f.aller_au_poste(poste)
        if not ok:
            return raison
        self.jusqua(lambda: f.navigation() in ("ARRIVE", "ECHEC") or f.manipulation() == "ECHEC",
                    300.0)
        return "ECHEC" if f.manipulation() == "ECHEC" else f.navigation()

    def lignes(self, *debuts):
        return [x for x in self.journal_manip if x.startswith(debuts)]


section("1. Les lectures de l'essai devant le plateau")
a = Rejeu(LUS)
pris, raison = a.prendre()
check(f"Le carton rouge pris (pesé {a.m.poids_carton or 0:.2f} N), sa marge jugée base arrêtée",
      pris and a.lignes("port : marge de frottement"), f"{raison} {a.m.etat} {a.m.raison}")
fin = a.porter("A")
faits = a.lignes("port : carton redressé")
pire = max((abs(v) for _, v, _ in a.au_port), default=0.0)
check(f"Le port jusqu'au poste A : {len(faits)} redressements ("
      + "; ".join(x.split(" (", 1)[1].split(")")[0] for x in faits[:3])
      + f"), la caméra jamais au-delà de {pire:.1f}° ; la montée au-dessus du plateau surveillée "
      f"(au plus {R.rotation_max_deg:g}°), finie", len(faits) == 2 and pire < R.rotation_vue_max_deg
      and a.fin_montee is not None and not a.lignes("montée arrêtée"),
      f"{fin} {a.m.etat} {a.m.raison} {a.journal[-3:]}")
retenue = a.t[0] - (a.fin_montee or a.t[0])
ecartee = a.lignes("caméra : lecture écartée")
decisions = a.lignes("port : carton tourné de", "port : rotation non confirmée",
                     "transport interrompu")
absurdes = [x for x in decisions if any(f"{s}{n}" in x.split(" ; poids")[0]
                                       for s in ("-", "+") for n in range(30, 100))]
check(f"Devant le plateau ({retenue:.1f} s, la base retenue par le gardien) : "
      f"{a.m.stats.get('lectures_vue_ecartees', 0)} lectures écartées (« {ecartee[:1] and ecartee[0][:70]}… »), "
      f"aucune alerte ni confirmation sur elles ; « "
      + " » ; « ".join(x[:70] for x in decisions[-2:]) + " »",
      fin == "ARRIVE" and ecartee and decisions and not absurdes
      and not a.lignes("transport interrompu") and retenue >= ATTENTE_S,
      f"{fin} {absurdes[:1]}")
ok, raison = a.f.poser()
a.jusqua(lambda: a.m.etat in (Etat.LIBRE, Etat.ECHEC), 40.0)
A = sd.TABLES_DEPOSE["A"]
x, y, z = a.vise.position
check(f"Posé sur le plateau du poste A ({x:.2f}, {y:.2f}, {z:.2f}), mains ouvertes, jamais tombé : "
      f"1 trié", ok and a.m.etat is Etat.LIBRE and a.r.held is None and A.xmin < x < A.xmax
      and A.ymin < y < A.ymax and abs(z - ZC) < 0.02 and not a.r.chutes,
      f"{raison} {a.m.etat} {a.m.raison} {a.vise.position} {a.r.chutes}")

section("2. La vérité de l'essai devant le plateau, lue par la caméra corrigée")
b = Rejeu(VRAI)
pris, _ = b.prendre()
fin = b.porter("A")
interrompu = b.lignes("transport interrompu")
check(f"Le carton tourné de {min(v[2] for v in VRAI):+.1f} à {max(v[2] for v in VRAI):+.1f}° depuis la "
      f"prise (monde, chaque lecture), et qui tournait encore : « {interrompu[:1] and interrompu[0][:150]}… » "
      f"({fin})",
      pris and b.fin_montee is not None and fin == "ECHEC" and interrompu
      and "confirmé à l'arrêt" in interrompu[0] and b.m.a_reposer)
ok, pourquoi = b.f.reposer_colis()
b.pas(50)
check(f"Repose refusée loin de sa table : « {pourquoi[:110]}… » ; carton gardé, rien de lâché : 0 trié, "
      f"à raison", not ok and b.r.held is b.vise and b.m.etat is Etat.TENU and not b.r.chutes,
      f"{ok} {b.m.etat} {b.r.chutes}")
check("Aucune consigne refusée par le garde-fou, aucune erreur de service",
      not a.r.errors and not b.r.errors, str((a.r.errors + b.r.errors)[:3]))

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
