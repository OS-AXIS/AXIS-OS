"""
Marge de frottement jugée base arrêtée, avant le premier pas du port.

Constat GPU (essai T1 du 26 novembre 2026, 15 h 29 ; docs/validation_port_carton.md
§18.3) : au port, la marge de frottement n'était jugée qu'après filtre_force × 3
lectures du serrage (0,3 s), et la base marchait déjà (la façade ne l'arrête que
sur `penche`). À 62,4 s : 1,72, sous 2 ; la base s'arrête, le carton roule de 8°
entre les mains et descend de 1 cm, le resserrage ne reprend pas le serrage :
port interrompu.

Désormais (ManipulationService.attente_marge, FacadeServices.tick) :
  1. le carton T1 pris et ramené : de la fin du retour au premier jugement de
     la marge, la base attend, à chaque pas ; la marge au-dessus de 2, elle
     part, et le journal dit la marge jugée avant le premier pas ;
  2. le cas de l'essai, le poids lu à la fin du retour au-dessus de la pesée
     (10,6 N lus pour 8,6), la marge du départ sous 2 (1,72) : on resserre,
     base arrêtée ; la base n'a jamais eu le droit de partir ;
  3. couples illisibles au départ du port : la base attend, puis le port
     s'interrompt, avec la raison (ni attente muette, ni départ à l'aveugle) ;
  4. la façade de l'app de tri arrête la base tant que la marge est
     attendue, puis la laisse partir.
Sans la correction, 1 à 4 échouent : la base a le droit de partir dès la fin
du retour.

Robot simulé léger (G1 29 DOF, mains du G1), horloge simulée.
"""
import contextlib
import io
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plancher_port  # noqa: E402
plancher_port.retirer()  # le plancher du port n'est pas l'objet de ce test (test_port_tenable)

from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.services.navigation.service import Carte, EtatNavigation, Pose2D  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

FAIL = 0
R = ReglagesPrise()
N_JUGE = R.filtre_force * 3            # lectures du serrage du premier jugement


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def base_libre(m) -> bool:
    """La base a-t-elle le droit de marcher ? Ce que lit la façade de l'app de
    tri à chaque pas (section 4 : sa vraie règle)."""
    return not (m.etat is Etat.RAMENER or m.penche or getattr(m, "attente_marge", False))


class Banc:
    """Le carton T1 (1 kg) pris et ramené par le robot simulé : arrêté au
    premier pas de TENU, la fin du retour."""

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
        while self.m.etat not in (Etat.TENU, Etat.ECHEC) and self.t[0] < 60.0:
            self.pas()
        self.t_tenu = self.t[0]

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def suivre(self, duree, jusqua=lambda: False):
        """Pas après pas : (instant depuis la fin du retour, base libre,
        marge jugée) ; s'arrête à `jusqua` ou après `duree` s."""
        sortie = []
        while self.t[0] - self.t_tenu < duree and not jusqua():
            self.pas()
            sortie.append((self.t[0] - self.t_tenu, base_libre(self.m),
                           self.m.marge_frottement is not None))
        return sortie

    def ligne(self, debut):
        return next((i for i, l_ in enumerate(self.journal) if l_.startswith(debut)), None)


section("1. Carton T1 : la base attend le premier jugement, puis part")
b = Banc()
m = b.m
check("Carton pris et ramené : fin du retour (TENU)", m.etat is Etat.TENU, m.raison)
pas_ = b.suivre(1.0)
juge = next((t for t, _, j in pas_ if j), None)
libres_avant = [t for t, libre, j in pas_ if libre and (juge is None or t < juge)]
part = next((t for t, libre, _ in pas_ if libre), None)
check(f"De la fin du retour au premier jugement ({N_JUGE} lectures, à "
      f"{1000 * (juge or 0):.0f} ms) : la base attend à chaque pas",
      juge is not None and not libres_avant,
      f"jugée à {juge}, base libre à {[round(t, 2) for t in libres_avant[:5]]}")
check(f"Marge {m.marge_frottement:.2f} au moins {R.securite_serrage:g} : la base part "
      f"aussitôt jugée ({1000 * (part or 0):.0f} ms), carton tenu",
      part is not None and juge is not None and 0.0 <= part - juge < 0.05 and m.etat is Etat.TENU
      and not m.a_reposer and (m.marge_frottement or 0) >= R.securite_serrage,
      f"{part} {juge} {m.marge_frottement} {m.raison}")
i = b.ligne("port : marge de frottement")
check("Le journal dit la marge jugée base arrêtée, avant le premier pas",
      i is not None and "jugée base arrêtée, avant le premier pas" in b.journal[i]
      and "on resserre" not in b.journal[i], str(b.journal[-3:]))

section("2. Le cas de l'essai : marge sous 2 au départ, resserrée base arrêtée")
b = Banc()
m = b.m
# Le poids lu base arrêtée à la fin du retour au-dessus de la pesée, comme à
# l'essai (10,6 N lus pour 8,6, sans calibration de charge) ; le robot simulé
# serre plus fort que le G1 au port (marge 2,8 sur la pesée) : 70 % au-dessus,
# pour la marge du départ de l'essai, ~1,7.
m._poids_statique = 1.7 * m.poids_carton
pas_ = b.suivre(2.0, jusqua=lambda: b.ligne("port : marge de frottement") is not None
                and any("on resserre" in l_ for l_ in b.journal))
resserre = next((i for i, l_ in enumerate(b.journal) if "on resserre" in l_), None)
jugee = b.ligne("port : marge de frottement")
check("Marge jugée sous 2 au départ du port, puis resserrage, base arrêtée : la base "
      "n'a jamais eu le droit de partir",
      resserre is not None and not any(libre for _, libre, _ in pas_) and m.penche
      and m.marge_frottement is not None and m.marge_frottement < R.securite_serrage,
      f"{[l_[:90] for l_ in b.journal[-4:]]} libres {[t for t, libre, _ in pas_ if libre][:5]}")
check("Le journal, dans l'ordre : marge jugée avant le premier pas (sous 2), puis « base "
      "arrêtée, on resserre »",
      jugee is not None and resserre is not None and jugee <= resserre
      and "jugée base arrêtée, avant le premier pas" in b.journal[jugee]
      and f"au moins {R.securite_serrage:g}" in b.journal[resserre],
      str(b.journal[-3:]))

section("3. Couples illisibles au départ du port : ni attente muette, ni départ à l'aveugle")
b = Banc()
m = b.m


def bus_muet():
    raise OSError("bus des couples muet")


m.mesures.efforts = bus_muet
pas_ = b.suivre(R.duree_resserrage_s + 0.5, jusqua=lambda: m.a_reposer)
check(f"La base attend, puis au bout de {R.duree_resserrage_s:g} s sans lecture du "
      f"serrage, le port s'interrompt (à reposer), la raison au journal",
      not any(libre for _, libre, _ in pas_) and m.a_reposer and m.etat is Etat.TENU
      and "marge de frottement pas jugée au départ du port" in m.raison
      and any("transport interrompu : marge de frottement pas jugée" in l_ for l_ in b.journal),
      f"{m.raison} ; libres {[t for t, libre, _ in pas_ if libre][:5]}")

section("4. La façade de l'app de tri : base arrêtée tant que la marge est attendue")


class Monde:
    """Base cinématique et navigation factices (comme test_attente_securite.py),
    le service de manipulation réduit à ce que la façade en lit."""

    def __init__(self):
        self.t, self.x, self.y, self.cap = 0.0, 0.0, 0.0, 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.dernier_verdict = None
        self.etat = EtatNavigation.ARRIVE
        self.carte = Carte(-5.0, -5.0, 5.0, 5.0, postes={"prise": Pose2D(0.0, 0.0, 0.0)})
        self.manip = SimpleNamespace(etat=Etat.TENU, penche=False, a_reposer=False,
                                     attente_marge=True, raison="",
                                     reinitialiser=lambda *a, **k: None)
        self.percep = SimpleNamespace(find=lambda *a, **k: SimpleNamespace(ok=False, value=None))

    def set_velocity(self, vx, vy, wz):
        self.cmd = (vx, vy, wz)

    def halt(self):
        self.cmd = (0.0, 0.0, 0.0)

    def aller_vers(self, dest):
        return SimpleNamespace(ok=True, reason=None)

    def annuler(self):
        pass

    def pose(self):
        return Pose2D(self.x, self.y, self.cap)

    def pas(self, dt=0.02):
        self.t += dt
        self.x += self.cmd[0] * dt
        self.y += self.cmd[1] * dt


w = Monde()
f = FacadeServices(w, w, w.manip, w.percep, w.pose, lambda: w.t, 0.0, journal=lambda l_: None,
                   cfg=ConfigFacade())
f._accoste = True                    # collé à la table de prise : la sortie commence par un recul
ok, _ = f.aller_au_poste("prise")
bouge = 0.0
for _ in range(25):                  # 0,5 s, la marge attendue
    w.pas()
    f.tick()
    bouge = max(bouge, abs(w.x), abs(w.y), *(abs(c) for c in w.cmd))
w.manip.attente_marge = False        # la marge jugée, au moins 2
x0 = w.x
for _ in range(50):
    w.pas()
    f.tick()
check("Marge attendue : la façade ne donne aucune consigne à la base (0,5 s) ; jugée, "
      "la base part (recul de sortie)",
      ok and bouge == 0.0 and abs(w.x - x0) > 0.01, f"{ok} {bouge} {w.x - x0}")

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
