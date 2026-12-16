"""
Le port à la vitesse que le serrage tient, et pas de port en dessous de la
vitesse utile (décision du 16 décembre 2026 ; docs/validation_port_carton.md
§32.4).

Essai GPU T1 du 13/12 (§31) : l'OS calculait « il ne le retient qu'en
marchant à 0,06 m/s au plus » (vitesse_qui_tient), mais portait à 0,15 m/s ;
le carton glissait à 0,10-0,13 m/s, jamais à 0,03 ou moins. Désormais, au
serrage d'après le poids (ManipulationService, vitesse_port) :
  - la base n'est jamais plus rapide que cette vitesse, au plus
    vitesse_port_max_m_s (vitesse_max_marche, que la locomotion applique) ;
  - sous vitesse_port_min_m_s (0,05 m/s), pas de port : le carton est reposé
    à sa place (repose sûre), avant tout pas, et la prise échoue « port non
    tenable à vitesse utile », avec la vitesse calculée (TOO_HEAVY pour une
    app).
Robot simulé léger, G1 29 DOF, mains caoutchouc, carton de la scène T1
(24 × 20 × 20 cm) :
  1. 1 kg : 0,039 m/s calculés, refusé, reposé à sa place, jamais porté ;
  2. 0,5 kg : porté à la vitesse calculée (0,05 m/s environ), jamais plus
     vite, la locomotion plafonnée à elle ; 0,3 kg : au plafond de 0,15 m/s ;
  3. pour une app du SDK : TOO_HEAVY.
Sans la règle, 1 échoue (le carton de 1 kg tenu, prêt à porter) et 2 aussi
(plafond de 0,15 m/s, au-dessus de la vitesse calculée).
"""
import contextlib
import io
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.prise import ReglagesPrise, vitesse_qui_tient  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.store.sdk.app_base import RobotContext  # noqa: E402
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
    """Le carton de la scène T1, de `masse` kg, pris par le robot simulé
    jusqu'à la fin de la prise (TENU et marge du départ jugée, ou ECHEC)."""

    def __init__(self, masse):
        self.t = [0.0]
        self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90),
                                                         masse_kg=masse)],
                                horloge=lambda: self.t[0], contact_main_m=0.11,
                                poignets_29dof=True)
        self.r.start(fil=False)
        self.m = self.r.manipulation
        self.r.locomotion.plafond_marche = self.m.vitesse_max_marche   # comme le banc GPU T1
        self.journal = []
        self.m._journal = self.journal.append
        self.base0 = self.r._pose2d()
        self.pas(20)
        self.m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        self.prets = []
        while self.t[0] < 90.0 and self.m.etat not in (Etat.ECHEC, Etat.LIBRE) \
                and not (self.m.etat is Etat.TENU and self.m.port_pret):
            self.pas()
            self.prets.append(self.m.port_pret)

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def vitesse_calculee(self):
        """La vitesse que le serrage obtenu tient, recalculée comme l'OS."""
        m = self.m
        return vitesse_qui_tient(m.r, m.poids_carton, *m._ligne_cg_au_pire(),
                                 min(m.force_serrage.values()))


section("1. Carton de 1 kg : sous la vitesse utile, pas de port")
b = Banc(1.0)
m, o = b.m, b.r.objects[0]
lu = re.search(r"qu'à (\d+\.\d{3}) m/s au plus", m.raison or "")
check(f"La prise échoue « port non tenable à vitesse utile », avec la vitesse calculée "
      f"(« {(m.raison or '')[:150]}… »)",
      m.etat is Etat.ECHEC and "port non tenable à vitesse utile" in m.raison
      and lu is not None and float(lu.group(1)) < R.vitesse_port_min_m_s
      and "pas de port" in m.raison, f"{m.etat} {m.raison}")
check(f"Reposé à sa place (repose sûre) : sur la table, mains ouvertes, jamais tombé "
      f"({', '.join(f'{v:.3f}' for v in o.position)})",
      b.r.held is None and not b.r.chutes and abs(o.position[0] - 0.41) < 0.02
      and abs(o.position[1]) < 0.02 and abs(o.position[2] - 0.90) < 0.01, str(b.r.chutes))
x0, y0 = b.base0.x, b.base0.y
x1, y1 = b.r._pose2d().x, b.r._pose2d().y
check("Jamais porté : la prise jamais prête à porter, la base n'a pas bougé, aucune vitesse de "
      "port retenue", not any(b.prets) and math.hypot(x1 - x0, y1 - y0) < 0.01
      and m.vitesse_port is None and m.stats.get("ports_non_tenables") == 1,
      f"{b.prets[-3:]} {(x1 - x0, y1 - y0)} {m.vitesse_port} {m.stats.get('ports_non_tenables')}")
check("La vitesse affichée est arrondie par défaut (c'est un plafond)",
      lu is not None and float(lu.group(1)) <= b.vitesse_calculee() + 1e-12,
      f"{lu.group(1) if lu else None} {b.vitesse_calculee()}")

section("2. Porté, jamais plus vite que la vitesse que le serrage tient")
for masse in (0.5, 0.3):
    b = Banc(masse)
    m = b.m
    v = b.vitesse_calculee()
    attendu = min(R.vitesse_port_max_m_s, v)
    check(f"{masse:g} kg : tenu, prêt à porter, vitesse calculée {v:.3f} m/s ; port à "
          f"{m.vitesse_max_marche() or 0:.3f} m/s = min({R.vitesse_port_max_m_s:g}, calculée)",
          m.etat is Etat.TENU and m.port_pret and v >= R.vitesse_port_min_m_s
          and m.vitesse_max_marche() is not None
          and abs(m.vitesse_max_marche() - attendu) < 1e-9 and m.vitesse_max_marche() <= v + 1e-12,
          f"{m.etat} {m.raison} {m.vitesse_max_marche()} {v}")
    if masse == 0.5:
        check("… sous le plafond de 0,15 m/s : la vitesse calculée décide (« port à … » au journal)",
              v < R.vitesse_port_max_m_s and any(f"port à {attendu:.2f} m/s" in x for x in b.journal),
              str([x for x in b.journal if "basculement" in x][-1:]))
        # La locomotion plafonnée : 0,30 m/s demandés, la base va à la vitesse calculée au plus.
        b.r.locomotion.set_velocity(0.30, 0.0, 0.0)
        vu = 0.0
        for _ in range(100):
            b.pas()
            vu = max(vu, math.hypot(*b.r._twist[:2]))
        b.r.locomotion.set_velocity(0.0, 0.0, 0.0)
        check(f"0,30 m/s demandés, carton tenu : la base à {vu:.3f} m/s au plus (calculée {v:.3f})",
              0.0 < vu <= v + 1e-9, f"{vu} {v}")

section("3. Pour une app du SDK")
raison = ("prise refusée — port non tenable à vitesse utile : le serrage obtenu (13.6 N par main) "
          "ne retient le basculement de la marche qu'à 0.039 m/s au plus (vitesse calculée, ligne "
          "des mains au pire), sous 0.05 m/s ; pas de port : carton reposé sur la table")
check("Port non tenable : TOO_HEAVY (pas OUT_OF_REACH, que l'app traiterait en se rapprochant)",
      RobotContext._code_refus_manipulation(raison) is RefusalCode.TOO_HEAVY)

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
