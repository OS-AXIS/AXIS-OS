"""
Carton échappé au port : mains vides, dites ; bras ramenés au repos.

Constat GPU (essai T1 du 3 décembre 2026, 8 h 30 ; docs/validation_port_carton.md
§19.4) : « le carton ne pèse plus sur les mains » (glissé, port interrompu
proprement, aucun carton au sol), puis « fin non propre : bras TENU » : l'OS
restait en TENU, à reposer, mains vides, et l'app s'arrêtait, bras serrés sur
rien.

Désormais (ManipulationService._verifier_mains_vides, TriColis) : port
interrompu, le poids lu sous poids_min_n et le serrage de chaque main sous
force_min_n pendant duree_mains_vides_s : mains vides, l'état passe en ECHEC
(mains_vides), la raison garde la cause vue d'abord, la base reste arrêtée ;
l'app de tri le dit, rouvre les bras et les ramène au repos, puis s'arrête.
  1. robot simulé, le carton échappé au port : mains vides en moins de 1 s,
     ECHEC, la raison au journal (avec « ne pèse plus sur les mains ») ;
     rouverts, les bras reviennent au repos (LIBRE) ;
  2. port interrompu, carton toujours tenu : jamais dit vide, tenu, à
     reposer (rien n'est lâché) ;
  3. app de tri : mains vides au port, bras ramenés au repos avant l'arrêt ;
     carton encore tenu, arrêt comme avant.
Sans la correction, 1 et 3 échouent (TENU jusqu'au bout, bras serrés).
"""
import contextlib
import io
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plancher_port  # noqa: E402
plancher_port.retirer()  # le plancher du port n'est pas l'objet de ce test (test_port_tenable)

from axis_os.apps.tri_colis.logique import ConfigTri, TriColis  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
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
    """Le carton T1 (1 kg) pris, ramené, prêt à porter, robot simulé."""

    def __init__(self):
        self.t = [0.0]
        self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90))],
                                horloge=lambda: self.t[0], contact_main_m=0.11,
                                poignets_29dof=True)
        self.r.start(fil=False)
        self.m = self.r.manipulation
        self.journal = []
        self.m._journal = self.journal.append
        self.pas(20)
        self.m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        while not self.m.port_pret and self.t[0] < 60.0:
            self.pas()

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def jusqua(self, fini, duree):
        t0 = self.t[0]
        while not fini() and self.t[0] - t0 < duree:
            self.pas()
        return self.t[0] - t0


section("1. Le carton échappé au port : mains vides, dites ; bras rouverts")
b = Banc()
m = b.m
check("Carton pris, ramené, prêt à porter", m.port_pret and b.r.held is not None, m.raison)
b.r._lacher("échappé au port (test)")
d = b.jusqua(lambda: m.etat is Etat.ECHEC, 3.0)
check(f"Mains vides en {d:.2f} s : ECHEC, « {m.raison[:96]}… »",
      m.etat is Etat.ECHEC and m.mains_vides and m.raison.startswith("mains vides")
      and d <= 1.0 + R.duree_mains_vides_s, f"{m.etat} {m.raison}")
check("Avant, le port interrompu l'avait dit : « le carton ne pèse plus sur les mains »",
      any("transport interrompu : le carton ne pèse plus sur les mains" in x for x in b.journal),
      str(b.journal[-4:]))
check("La raison garde cette cause vue d'abord (« … ; avant : le carton ne pèse plus sur les "
      "mains … »), et la base reste arrêtée (a_reposer, penche)",
      "; avant : le carton ne pèse plus sur les mains" in m.raison
      and m.a_reposer and m.penche, f"{m.raison} {m.a_reposer} {m.penche}")
m.reinitialiser(large=True)
d = b.jusqua(lambda: m.etat is Etat.LIBRE, 10.0)
check(f"Rouverts, les bras reviennent au repos (LIBRE en {d:.1f} s), plus dits vides",
      m.etat is Etat.LIBRE and not m.mains_vides, f"{m.etat} {m.raison}")

section("2. Port interrompu, carton toujours tenu : jamais dit vide")
b = Banc()
m = b.m
m._interrompre_port("interrompu pour le test")
b.jusqua(lambda: m.etat is not Etat.TENU, 3.0)
check("3 s plus tard : tenu, à reposer, pas « mains vides » (rien n'est lâché)",
      m.etat is Etat.TENU and m.a_reposer and not m.mains_vides and b.r.held is not None,
      f"{m.etat} {m.raison}")


class RobotFactice:
    """Ce que la logique de tri lit du robot, réduit au port qui échoue."""

    def __init__(self, vides):
        self.t, self.etat_manip, self.vides = 0.0, "ECHEC", vides
        self.rouvertures, self.lignes = 0, []

    def maintenant(self):
        return self.t

    def bloque_par_securite(self):
        return False

    def manipulation(self):
        return self.etat_manip

    def mains_vides(self):
        return self.vides and self.etat_manip == "ECHEC"

    def reinitialiser_manipulation(self):
        self.rouvertures += 1
        self.etat_manip = "EN_COURS"

    def journal(self, message):
        self.lignes.append(message)


def tri_au_port(vides):
    rob = RobotFactice(vides)
    tri = TriColis(rob, ConfigTri(regles={"rouge": "A"}))
    tri.etat = "LIVRER"
    rob.t = 1.0
    tri.pas()
    return rob, tri


section("3. App de tri : mains vides au port, bras ramenés au repos avant l'arrêt")
rob, tri = tri_au_port(vides=True)
check("Mains vides : dit, bras rouverts une fois, pas encore arrêtée (bras en chemin)",
      rob.rouvertures == 1 and tri.etat == "REPOS" and not tri.termine
      and any("colis échappé des mains" in a for a in tri.bilan.alertes), str(tri.bilan.alertes))
rob.t = 2.0
tri.pas()
check("Bras pas encore au repos : elle attend", not tri.termine and tri.etat == "REPOS")
rob.etat_manip, rob.t = "LIBRE", 3.0
tri.pas()
check("Bras au repos (LIBRE) : arrêt propre, intervention requise pour le colis",
      tri.termine and tri.etat == "ARRET")
rob, tri = tri_au_port(vides=False)
check("Carton encore tenu (à reposer) : arrêt comme avant, rien n'est rouvert",
      rob.rouvertures == 0 and tri.termine and tri.etat == "ARRET"
      and any("colis mal tenu pendant le transport" in a for a in tri.bilan.alertes))

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
