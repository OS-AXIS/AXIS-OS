"""
Trop lourd pour ces mains EN POSTURE DE PORT : refusé, reposé, jamais porté.

Constat GPU (essai T1 du 3 décembre 2026, 8 h 30 ; docs/validation_port_carton.md
§19.2) : « trop lourd pour ces mains » n'était jugé qu'en haut du levage, bras
tendus. En posture de port (carton à 22 cm du bassin, torse hors d'atteinte),
le serrage aux plafonds (poignet droit en tangage à 2,15 N·m pour 2,2) ne
donnait plus que 2,02 de marge sur les 8,5 N pesés, 1,75 sur le vrai poids :
la base est partie à 2,02 (reprise aux plafonds), et le carton a glissé.

Désormais (ManipulationService._garder_serrage, port_pret) : la marge jugée
base arrêtée avant le premier pas (#46) sous securite_serrage, le resserrage
aux plafonds des bras sans y arriver, le carton est trop lourd pour ces mains
là où on le porte : reposé à sa place (repose sûre), la prise échoue « trop
lourd » (TOO_HEAVY pour une app), il n'est jamais porté. Tant que la marge
du départ n'est pas jugée et tenue, la prise n'est pas finie (port_pret).
  1. le serrage requis dépasse ce que les bras atteignent en posture de port
     (marge 1,89 aux bornes du serrage) : refusé, reposé, jamais porté ;
  2. au-dessus du seuil aux plafonds (reprise aux plafonds, comme avant) :
     porté ;
  3. l'app de tri ne voit la prise finie qu'une fois le port prêt ; l'app du
     SDK reçoit TOO_HEAVY, pas HELD ;
  4. pick() d'une app du SDK, de bout en bout : trop lourd au départ du port,
     FAILED/TOO_HEAVY, le carton reposé à sa place ; port interrompu au
     départ (à reposer), HELD comme avant, le carton toujours tenu, jamais
     lâché par le reinitialiser() d'un délai.
Sans la correction, 1 et 3 échouent : le carton reste tenu, à reposer, la
prise vue finie dès la fin du retour.
"""
import contextlib
import io
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plancher_port  # noqa: E402
plancher_port.retirer()  # le plancher du port n'est pas l'objet de ce test (test_port_tenable)

from axis_os.apps.tri_colis.facade import FacadeServices  # noqa: E402
from axis_os.hal.core.frames import FRAME_WORLD  # noqa: E402
from axis_os.services.manipulation import planificateur as P  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.services.navigation.service import Carte, Rectangle  # noqa: E402
from axis_os.store.sdk.app_base import RobotContext  # noqa: E402
from axis_os.store.sdk.manifest import AppCategory, AppManifest, Permission  # noqa: E402
from axis_os.store.sdk.results import RefusalCode  # noqa: E402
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
    """Le carton T1 (1 kg) pris et ramené par le robot simulé, puis, au
    départ du port : le poids lu à la fin du retour `facteur` fois la pesée
    (la marge du départ en dépend) et, `bornes`, les mains à la borne de
    leur serrage : les bras n'y serrent pas plus, comme le G1 à ses plafonds
    en posture de port."""

    def __init__(self, facteur, bornes=True):
        self.t = [0.0]
        self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90))],
                                horloge=lambda: self.t[0], contact_main_m=0.11,
                                poignets_29dof=True)
        self.r.start(fil=False)
        self.m = self.r.manipulation
        self.journal = []
        self.m._journal = self.journal.append
        self.facade = FacadeServices.__new__(FacadeServices)
        self.facade.manip = self.m
        self.vus = []                    # ce que l'app de tri voit de la prise, pas à pas
        self.pas(20)
        self.m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        while self.m.etat is not Etat.TENU and self.t[0] < 60.0:
            self.pas()
        self.m._poids_statique = facteur * self.m.poids_carton
        if bornes:
            for c in ("left", "right"):
                self.m._delta_max_poids[c] = self.m._delta[c]
        self.prets = []
        t0 = self.t[0]
        while self.t[0] - t0 < 15.0 and self.m.etat not in (Etat.ECHEC, Etat.LIBRE) \
                and not (self.m.port_pret and self.t[0] - t0 > 3.0):
            self.pas()
            self.prets.append(self.m.port_pret)
            self.vus.append(self.facade.manipulation())

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()


section("1. Serrage requis au-delà de ce que les bras atteignent en posture de port")
b = Banc(facteur=1.5)
m, o = b.m, b.r.objects[0]
jugee = next((x for x in b.journal if "jugée base arrêtée, avant le premier pas" in x), "")
check(f"Marge jugée base arrêtée sous 2 (« {jugee[:80]}… »), resserrée aux bornes du serrage",
      jugee and any("on resserre" in x for x in b.journal), str(b.journal[-5:]))
check(f"Trop lourd pour ces mains en posture de port : reposé à sa place, la prise échoue avec "
      f"la raison (« {m.raison[:110]}… »)",
      m.etat is Etat.ECHEC and "trop lourd pour ces mains en posture de port" in m.raison
      and b.r.held is None and not b.r.chutes and abs(o.position[0] - 0.41) < 0.02
      and abs(o.position[2] - 0.90) < 0.01, f"{m.etat} {m.raison} {o.position} {b.r.chutes}")
check("Jamais porté : la prise jamais prête à porter, la base jamais libre de partir",
      not any(b.prets), str(b.prets[-5:]))
check("Pour une app du SDK : TOO_HEAVY",
      RobotContext._code_refus_manipulation(m.raison) is RefusalCode.TOO_HEAVY, m.raison)

section("2. Au-dessus du seuil aux plafonds : porté, comme avant")
b = Banc(facteur=1.35)
check(f"Marge {b.m.marge_frottement or 0:.2f} au départ, aux bornes du serrage : la prise prête "
      f"à porter, tenue",
      b.m.etat is Etat.TENU and b.m.port_pret and not b.m.a_reposer
      and (b.m.marge_frottement or 0) >= R.securite_serrage, f"{b.m.etat} {b.m.raison}")

section("3. Ce que voient les apps")
b = Banc(facteur=1.5)
check("App de tri : la prise « EN_COURS » tant que la marge du départ n'est pas tenue, puis ECHEC "
      "(prise ratée, carton reposé), jamais TENU",
      "TENU" not in b.vus and b.vus and b.vus[0] == "EN_COURS" and b.vus[-1] in ("EN_COURS", "ECHEC")
      and b.facade.manipulation() == "ECHEC", str(sorted(set(b.vus))))
b2 = Banc(facteur=1.0)
check("Carton portable : TENU pour l'app de tri une fois la marge jugée, avant le premier pas",
      b2.vus and b2.vus[0] == "EN_COURS" and b2.vus[-1] == "TENU", str(b2.vus[:3] + b2.vus[-2:]))

section("4. pick() d'une app du SDK, de bout en bout")
TABLE = (1.30, 2.00, -0.50, 0.50, 0.80)           # xmin, xmax, ymin, ymax, plateau
BOITE = (0.24, 0.20, 0.20)
CENTRE = (TABLE[0] + BOITE[1] / 2.0, 0.0, TABLE[4] + BOITE[2] / 2.0)
MANIFESTE = AppManifest(app_id="com.test.port_trop_lourd", name="Port trop lourd",
                        version="1.0.0", author="T", author_email="t@t.com", description="d",
                        category=AppCategory.UTILITIES,
                        permissions=[Permission.MANIPULATION, Permission.ACTUATORS_READ,
                                     Permission.ACTUATORS_WRITE_ARMS, Permission.SENSORS_CAMERA])


def pick_sdk(au_depart):
    """pick() du carton de 1 kg par une app du SDK, depuis la pose que le
    planificateur retient ; au_depart(m), une fois, au premier jugement de la
    marge du départ du port (vrai : ce jugement-là n'a pas lieu)."""
    with contextlib.redirect_stdout(io.StringIO()):
        banc = SimulatedRobot(start=(0.5, 0.0, 0.0), poignets_29dof=True, contact_main_m=0.11)
    ch = banc.manipulation.planifier_prise(
        P.coins_boite(CENTRE, 0.0, BOITE[1], BOITE[0], BOITE[2]),
        P.BordTable((TABLE[0], 0.0), 0.0, TABLE[4])).choisie
    carte = Carte(-5.0, -5.0, 5.0, 5.0, obstacles=[
        Rectangle(TABLE[0], TABLE[2], TABLE[1], TABLE[3], zmax=TABLE[4])])
    robot = SimulatedRobot(start=(ch.x, ch.y, ch.cap), poignets_29dof=True, contact_main_m=0.11,
                           carte=carte, plateaux=[TABLE])
    with robot:
        ctx = RobotContext.for_testing(robot.hal, robot.watchdog, MANIFESTE)
        ctx._set_clock(robot.clock)
        ctx._attach_services(locomotion=robot.locomotion, navigation=robot.navigation,
                             manipulation=robot.manipulation, perception=robot.perception)
        carton = SimulatedObject("red box", CENTRE, size=BOITE, masse_kg=1.0)
        robot.objects.append(carton)
        m = robot.manipulation
        garder, fait = m._garder_serrage, []

        def garder_():
            if m.attente_marge and not fait:
                fait.append(True)
                if au_depart(m):
                    return None
            return garder()

        m._garder_serrage = garder_
        with contextlib.redirect_stdout(io.StringIO()):
            vues = ctx.look_for("red", FRAME_WORLD)
            res = ctx.pick(vues[0], size_m=BOITE, timeout_s=30.0)
        return res, m, robot.held is not None, carton.position, list(robot.chutes)


def trop_lourd(m):
    """Le poids lu à la fin du retour 1,5 fois la pesée, les mains à la borne
    de leur serrage (comme le Banc, facteur 1,5)."""
    m._poids_statique = 1.5 * m.poids_carton
    for c in ("left", "right"):
        m._delta_max_poids[c] = m._delta[c]
    return False


res, m, tenu, pos, chutes = pick_sdk(trop_lourd)
check(f"Trop lourd au départ du port : {res.status}/{res.code} (« {res.message[:70]}… »), le "
      f"carton reposé à sa place, jamais HELD",
      res.status == "FAILED" and res.code == RefusalCode.TOO_HEAVY.value and not tenu
      and not chutes and abs(pos[0] - CENTRE[0]) < 0.02 and abs(pos[2] - CENTRE[2]) < 0.01,
      f"{res} {m.etat} {pos} {chutes}")
res, m, tenu, pos, chutes = pick_sdk(
    lambda m_: m_._interrompre_port("interrompu au départ pour le test") or True)
check(f"Port interrompu au départ (à reposer) : {res.status}, comme avant ; le carton toujours "
      f"tenu, jamais lâché (pas de délai dépassé ni de reinitialiser)",
      res.status == "HELD" and m.etat is Etat.TENU and m.a_reposer and tenu and not chutes,
      f"{res} {m.etat} {chutes}")

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
