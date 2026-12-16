"""
La base au plus à 0,15 m/s pendant le port, un carton tenu entre les mains ;
les autres déplacements à leur vitesse (décision du 8 décembre 2026, après
l'essai GPU de 13 h 25 ; docs/validation_port_carton.md §26).

ReglagesPrise.vitesse_port_max_m_s, rendu par
ManipulationService.vitesse_max_marche tant que l'objet est entre les mains
(levage, retour, port, montée, descente, pose), None sinon ; l'assemblage le
branche sur LocomotionService.plafond_marche (le banc GPU T1 le fait).
  1. la locomotion : la translation ramenée au plafond, sa direction et la
     rotation gardées ; sans plafond (None), rien ; un plafond illisible
     arrête la base ;
  2. le rejeu de l'essai du 8 décembre 2026, 13 h 25, la navigation à la
     vitesse de l'essai (0,37 m/s) et le plafond branché : la base va à la
     table de prise à pleine vitesse. Depuis la décision du 16 décembre 2026
     (§32.4, test_port_tenable), le port va à la vitesse que le serrage
     tient, et pas de port sous 0,05 m/s ; ici 0,049 m/s : le carton est
     reposé à sa place, la prise échoue (TOO_HEAVY pour une app), la base
     ne roule jamais carton tenu ; les mains vides, elle part à pleine
     vitesse. Avant : porté à 0,15 m/s, un redressement, posé au poste A
     (modifié avec l'accord de l'utilisateur).
"""
import contextlib
import io
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.apps.tri_colis import scene_demo as sd  # noqa: E402
from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices  # noqa: E402
from axis_os.apps.tri_colis.logique import Colis  # noqa: E402
from axis_os.hal.core.types import HALStatus  # noqa: E402
from axis_os.services.locomotion.service import (  # noqa: E402
    BaseState, ILocomotionAdapter, LocomotionService, Twist)
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat  # noqa: E402
from axis_os.store.sdk.app_base import RobotContext  # noqa: E402
from axis_os.store.sdk.results import RefusalCode  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
R = ReglagesPrise()
D, E = 0.088, 0.0105                     # la ligne des mains à 13 h 25 (test_port_1325)
BUSTE_DEG = 2.8                          # la verticale en marchant, moins qu'à l'arrêt
VITESSE_ESSAI = 0.37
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


class FauxAdaptateur(ILocomotionAdapter):
    def __init__(self):
        self.twists = []

    @property
    def control_dt(self):
        return 0.02

    @property
    def max_twist(self):
        return Twist(0.8, 0.5, 1.57)

    def reset(self):
        pass

    def step(self, state, twist):
        self.twists.append(twist)
        return {"left_knee_joint": 0.3}

    def is_fallen(self, state):
        return False


def consigne(plafond, vx, vy=0.0, wz=0.0):
    """Ce que la locomotion envoie aux jambes pour (vx, vy, wz), le plafond
    `plafond` (fonction) branché."""
    ad, t = FauxAdaptateur(), [0.0]
    svc = LocomotionService(ad, lambda: BaseState((1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), {}, {}),
                            lambda cibles: {j: HALStatus.OK for j in cibles},
                            command_timeout_s=0.5, clock=lambda: t[0])
    svc.start()
    svc.plafond_marche = plafond
    svc.set_velocity(vx, vy, wz)
    for _ in range(3):
        t[0] += 0.02
        svc.tick()
    return ad.twists[-1], svc.stats["plafonnees_marche"]


def panne():
    raise RuntimeError("manipulation illisible")


section("1. La locomotion : la translation au plafond, et rien d'autre")
tw, n = consigne(lambda: 0.15, 0.30, 0.0, 0.4)
check(f"0,30 m/s demandés, plafond 0,15 : {tw.vx:.2f} m/s, la rotation gardée ({tw.wz:.2f} rad/s)",
      abs(tw.vx - 0.15) < 1e-9 and abs(tw.wz - 0.4) < 1e-9 and n > 0)
tw, _ = consigne(lambda: 0.15, 0.30, 0.30)
check(f"En diagonale : ({tw.vx:.3f}, {tw.vy:.3f}) m/s, {math.hypot(tw.vx, tw.vy):.2f} en tout, la "
      f"direction gardée", abs(math.hypot(tw.vx, tw.vy) - 0.15) < 1e-9 and abs(tw.vx - tw.vy) < 1e-12)
tw, n = consigne(lambda: 0.15, 0.10)
tw2, n2 = consigne(lambda: None, 0.30)
check(f"Sous le plafond, inchangée ({tw.vx:.2f}) ; sans plafond (None), inchangée ({tw2.vx:.2f})",
      abs(tw.vx - 0.10) < 1e-9 and n == 0 and abs(tw2.vx - 0.30) < 1e-9 and n2 == 0)
tw, _ = consigne(panne, 0.30, 0.0, 0.4)
tw2, _ = consigne(lambda: math.nan, 0.30)
check(f"Plafond illisible (erreur, NaN) : la base arrêtée ({tw.vx:.2f}, {tw.wz:.2f} ; {tw2.vx:.2f})",
      tw.is_zero and tw2.is_zero)


class Rejeu:
    """L'essai rejoué dans la scène T1, la façade de l'app de tri, la
    perception parfaite des cartons sur la table (test_rejeu_1325_complet), la
    navigation à la vitesse de l'essai et le plafond du port branché."""

    def __init__(self):
        self.t = [0.0]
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
        r.locomotion.plafond_marche = m.vitesse_max_marche        # comme le banc GPU T1
        r.navigation.suiveur.v_max = VITESSE_ESSAI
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
        self.vitesse = {"mains vides": 0.0, "carton tenu": 0.0}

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
                    self.injecte = True
                    r.contacts_t1(D, E)
                    lire = m.mesures.rotation
                    m.mesures.rotation_verticale = lambda: None if lire() is None else (
                        lire() + 0.6 - BUSTE_DEG * min(1.0, abs(r._vx_suivie) / 0.30))
                cle = "carton tenu" if r.held is not None else "mains vides"
                self.vitesse[cle] = max(self.vitesse[cle], math.hypot(*r._twist[:2]))
                if self.injecte and r.held is self.vise and abs(r._vx_suivie) > 0.1:
                    self.en_marchant = max(self.en_marchant,
                                           abs(r._rotation_mains_deg - r.rotation_objet_deg))

    def jusqua(self, fini, duree):
        t0 = self.t[0]
        while not fini() and self.t[0] - t0 < duree:
            self.pas()
        return fini()

    def lignes(self, *debuts):
        return [x for x in self.journal_manip if x.startswith(debuts)]


section("2. Le rejeu de l'essai du 8 décembre 2026, 13 h 25 : sous la vitesse utile, pas de port")
# Décision du 16 décembre 2026 (§32.4, test_port_tenable) : la base jamais plus vite que la
# vitesse que le serrage tient ; sous 0,05 m/s, pas de port. À 13 h 25 (0,5 kg, 7,5 N obtenus
# dans les plafonds des bras), elle vaut 0,049 m/s : le carton est reposé, la prise échoue.
a = Rejeu()
f, m = a.f, a.m
a.pas(20)
colis = min(f.chercher("rouge"), key=lambda c: abs(c.position[0] - 3.60))
f.accoster(colis)
a.jusqua(lambda: f.navigation() in ("ARRIVE", "ECHEC"), 240.0)
vers_la_table = a.vitesse["mains vides"]
f.prendre(f._observe)
a.jusqua(lambda: m.etat in (Etat.ECHEC, Etat.LIBRE) or (m.etat is Etat.TENU and m.port_pret), 60.0)
check(f"Vers la table de prise, mains vides : jusqu'à {vers_la_table:.2f} m/s (la navigation à "
      f"{VITESSE_ESSAI:g}, rien ne la plafonne)", vers_la_table > 0.25)
lu = re.search(r"qu'à (\d+\.\d{3}) m/s au plus", m.raison or "")
check(f"Pas de port : la prise échoue « port non tenable à vitesse utile », la vitesse calculée "
      f"sous {R.vitesse_port_min_m_s:g} m/s (« {(m.raison or '')[:140]}… ») ; TOO_HEAVY pour une app",
      m.etat is Etat.ECHEC and "port non tenable à vitesse utile" in (m.raison or "")
      and lu is not None and float(lu.group(1)) < R.vitesse_port_min_m_s
      and RobotContext._code_refus_manipulation(m.raison) is RefusalCode.TOO_HEAVY,
      f"{m.etat} {m.raison}")
x, y, z = a.vise.position
check(f"Reposé à sa place sur la table de prise ({x:.2f}, {y:.2f}, {z:.2f}), mains ouvertes, jamais "
      f"tombé ; la base n'a jamais roulé carton tenu ({a.vitesse['carton tenu']:.3f} m/s)",
      a.r.held is None and not a.r.chutes and abs(x - 3.60) < 0.03 and abs(y - sd.Y_CARTON) < 0.03
      and abs(z - ZC) < 0.02 and a.vitesse["carton tenu"] < 0.01,
      f"{a.vise.position} {a.r.chutes} {a.vitesse}")
a.vitesse["mains vides"] = 0.0
f.aller_au_poste("A")
a.jusqua(lambda: f.navigation() in ("ARRIVE", "ECHEC"), 120.0)
check(f"Les mains vides, la base part à pleine vitesse : {a.vitesse['mains vides']:.2f} m/s ; "
      f"jamais plafonnée ({a.r.locomotion.stats['plafonnees_marche']} fois)",
      f.navigation() == "ARRIVE" and a.vitesse["mains vides"] > 0.25
      and a.r.locomotion.stats["plafonnees_marche"] == 0)
check("Aucune consigne refusée par le garde-fou, aucune erreur de service", not a.r.errors,
      str(a.r.errors[:3]))

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
