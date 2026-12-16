"""
Rejeu de l'essai GPU du 8 décembre 2026, 13 h 25 (T1, --masse-carton 0.5, main
après #52 ; docs/validation_port_carton.md §25) jusqu'au dépôt, avec le modèle
recalé du carton tenu (SimulatedRobot.contacts_t1) : le carton rouge de 0,5 kg
(x = 3,60) pris, porté vers le poste A, posé sur son plateau.

Le modèle : le frottement en rotation des paumes suit le serrage vrai
(0,006 N·m par newton), le glissement est amorti ; la marche, inchangée.
  1. il retrouve les deux essais, à leur géométrie (la ligne des mains au
     relevé : 1,05 cm du centre de gravité en profondeur et 8,8 au-dessus à
     13 h 25 ; 0,70 et 8,2 à 16 h 16) et à leur vitesse (0,37 et 0,27 m/s) :
     1,07°/s pour 1,18 mesurés, 0,31 pour 0,32 ;
  2. le rejeu, comme à l'essai : cette géométrie, la marche à 0,37 m/s, la
     lecture depuis la verticale moins le buste penché en marchant (2,8° de
     moins qu'à l'arrêt, test_redressement_1325) ; le serrage dimensionné
     contre le basculement (17,6 N par main faudraient), les plafonds des bras
     n'en laissent pas plus avec la réserve de la marche et du resserrage : le
     journal dit jusqu'à quelle vitesse il tiendrait ; deux redressements
     depuis l'axe du torse seul (à 3,5°, la verticale sous 3°), jamais 6° en
     marchant, ni alerte ni port interrompu ; posé sur le plateau du poste A,
     1 trié ;
  3. à 0,15 m/s : un seul redressement, posé de même.
Le robot simulé ne rend pas l'à-coup de l'arrêt de la base (au relevé, +1,4°
au plus en s'arrêtant) : avec la règle d'avant, il porte aussi ce carton ; que
la nouvelle redresse plus tôt se prouve sur les lectures de l'essai
(test_redressement_1325).
"""
import contextlib
import io
import math
import re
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
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
R = ReglagesPrise()
D, E = 0.088, 0.0105                     # la ligne des mains à 13 h 25 (test_port_1325)
BUSTE_DEG = 2.8                          # la verticale en marchant, moins qu'à l'arrêt
ZC = sd.PLATEAU + sd.HAUTEUR_CARTON / 2
PLATEAUX = [(t.xmin, t.xmax, t.ymin, t.ymax, sd.PLATEAU)
            for t in (sd.TABLE_PRISE, *sd.TABLES_DEPOSE.values())]
CFG = ConfigFacade(requete="{couleur}", position_face_avant=False)


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def glissement(haut, devant, vitesse, duree=15.0):
    """Le carton de 0,5 kg pris par le robot simulé, ses contacts ceux de T1 ;
    la base marche droit à `vitesse` : pente (°/s) du glissement entre les
    paumes (le redressement retiré)."""
    t = [0.0]
    with contextlib.redirect_stdout(io.StringIO()):
        r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90), size=(0.24, 0.20, 0.20),
                                                    masse_kg=0.5, frottement=0.8)],
                           horloge=lambda: t[0], contact_main_m=0.11, poignets_29dof=True)
        r.start(fil=False)
    m = r.manipulation
    m.r = ReglagesPrise(rotation_redressement_deg=99.0, rotation_redressement_torse_deg=99.0)

    def pas(n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                t[0] += r._dt
                r.pas()
    pas(20)
    m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
    while m.etat not in (Etat.TENU, Etat.ECHEC) and t[0] < 40.0:
        pas()
    r.contacts_t1(haut, devant)
    while m.attente_marge and t[0] < 60.0:
        pas()
    pas(50)
    vus, t0 = [], t[0]
    while t[0] - t0 < duree and not m.a_reposer:
        arret = m.penche or m.attente_marge
        r.locomotion.set_velocity(0.0 if arret else vitesse, 0.0, 0.0)
        pas()
        if not arret and -r.rotation_objet_deg < 5.0:
            vus.append((t[0] - t0, -r.rotation_objet_deg))
    return float(np.polyfit(*np.array(vus).T, 1)[0])


class Rejeu:
    """L'essai rejoué dans la scène T1, la façade de l'app de tri et la
    perception parfaite des cartons sur la table (test_rejeu_1616_complet)."""

    def __init__(self, vitesse):
        self.t = [0.0]
        self.vitesse = vitesse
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
            fait = nav_tick()
            f.tick()
            return fait
        r.navigation.tick = nav_puis_facade
        self.injecte = False
        self.en_marchant = 0.0                   # le pire vu depuis le torse, en marchant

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
                    # Au port, les contacts de l'essai ; la verticale lit moins de ce
                    # dont le buste penche en arrière en marchant.
                    self.injecte = True
                    r.contacts_t1(D, E)
                    lire = m.mesures.rotation
                    m.mesures.rotation_verticale = lambda: None if lire() is None else (
                        lire() + 0.6 - BUSTE_DEG * min(1.0, abs(r._vx_suivie) / 0.30))
                if self.injecte and r.held is self.vise and abs(r._vx_suivie) > 0.1:
                    self.en_marchant = max(self.en_marchant,
                                           abs(r._rotation_mains_deg - r.rotation_objet_deg))

    def jusqua(self, fini, duree):
        t0 = self.t[0]
        while not fini() and self.t[0] - t0 < duree:
            self.pas()
        return fini()

    def jusqu_au_depot(self):
        """Prise, port vers le poste A à `vitesse` au plus, dépose : (pris, fin du port, posé)."""
        f, m = self.f, self.m
        self.pas(20)
        colis = min(f.chercher("rouge"), key=lambda c: abs(c.position[0] - 3.60))
        ok, _ = f.accoster(colis)
        self.jusqua(lambda: f.navigation() in ("ARRIVE", "ECHEC"), 240.0)
        ok, _ = f.prendre(f._observe)
        self.jusqua(lambda: m.etat is Etat.ECHEC or (m.etat is Etat.TENU and m.port_pret), 60.0)
        pris = m.etat is Etat.TENU and m.port_pret
        self.r.navigation.suiveur.v_max = self.vitesse
        f.aller_au_poste("A")
        self.jusqua(lambda: f.navigation() in ("ARRIVE", "ECHEC") or f.manipulation() == "ECHEC",
                    300.0)
        fin = "ECHEC" if f.manipulation() == "ECHEC" else f.navigation()
        pose = False
        if fin == "ARRIVE":
            ok, _ = f.poser()
            self.jusqua(lambda: m.etat in (Etat.LIBRE, Etat.ECHEC), 40.0)
            a = sd.TABLES_DEPOSE["A"]
            x, y, z = self.vise.position
            pose = ok and m.etat is Etat.LIBRE and self.r.held is None and a.xmin < x < a.xmax \
                and a.ymin < y < a.ymax and abs(z - ZC) < 0.02 and not self.r.chutes
        return pris, fin, pose

    def lignes(self, *debuts):
        return [x for x in self.journal_manip if x.startswith(debuts)]


section("1. Le modèle recalé retrouve les deux essais")
g13, g16 = glissement(D, E, 0.37), glissement(0.082, 0.0070, 0.27)
check(f"Géométrie et vitesse de 13 h 25 : {g13:.2f}°/s (mesuré 1,18) ; de 16 h 16 : {g16:.2f}°/s "
      f"(mesuré 0,32)", 0.85 < g13 < 1.4 and 0.24 < g16 < 0.40)

section("2. Le rejeu de 13 h 25, à 0,37 m/s comme à l'essai, jusqu'au dépôt")
a = Rejeu(0.37)
pris, fin, pose = a.jusqu_au_depot()
serre = a.lignes("serrage d'après le poids")
demandes = a.lignes("port : carton vu tourné de")
faits = a.lignes("port : carton redressé")
dim = re.search(r"il faudrait ([\d.]+) N par main.*?: ([\d.]+) N obtenus.*?à ([\d.]+) m/s au plus",
                serre[0] if serre else "")
check(f"Pris, la marge jugée base arrêtée ; contre le basculement, il faudrait "
      f"{dim and dim.group(1)} N par main, {dim and dim.group(2)} obtenus dans les plafonds (réserve "
      f"{R.marge_plafonds_bascule_nm:g} N·m) : il ne tient qu'à {dim and dim.group(3)} m/s (au journal)",
      pris and dim and float(dim.group(1)) > R.serrage_bascule_max_n and float(dim.group(3)) < 0.1)
lues = [re.search(r"tourné de \+([\d.]+)° .*? ; \+?(-?[\d.]+)° depuis la verticale", x) for x in demandes]
check(f"{len(faits)} redressements, demandés depuis l'axe du torse seul ("
      + " ; ".join(f"+{x.group(1)}° depuis le torse, {x.group(2)} depuis la verticale" for x in lues if x)
      + f"), jamais {R.rotation_vue_max_deg:g}° en marchant ({a.en_marchant:.1f}° au plus), ni "
      f"alerte ni port interrompu", len(faits) == 2 and len(lues) == 2 and all(
          x and float(x.group(1)) >= R.rotation_redressement_torse_deg
          and float(x.group(2)) < R.rotation_redressement_deg for x in lues)
      and a.en_marchant < R.rotation_vue_max_deg
      and not a.lignes("port : carton tourné de", "transport interrompu"),
      f"{fin} {a.m.raison} {demandes}")
check(f"Posé sur le plateau du poste A ({', '.join(f'{v:.2f}' for v in a.vise.position)}), mains "
      f"ouvertes, jamais tombé : 1 trié", fin == "ARRIVE" and pose, f"{fin} {a.m.etat} {a.r.chutes}")

section("3. À 0,15 m/s")
b = Rejeu(0.15)
pris, fin, pose = b.jusqu_au_depot()
check(f"{len(b.lignes('port : carton redressé'))} redressement, {b.en_marchant:.1f}° au plus en "
      f"marchant ; posé sur le plateau du poste A : 1 trié",
      pris and fin == "ARRIVE" and pose and len(b.lignes("port : carton redressé")) == 1
      and b.en_marchant < R.rotation_vue_max_deg)
check("Aucune consigne refusée par le garde-fou, aucune erreur de service",
      not a.r.errors and not b.r.errors, str((a.r.errors + b.r.errors)[:3]))

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
