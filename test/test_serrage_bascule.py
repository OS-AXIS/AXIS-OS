"""
Le serrage du port dimensionné contre le basculement de la marche (essai GPU du
8 décembre 2026, 13 h 25 ; docs/validation_port_carton.md §25).

  1. serrage_basculement : le serrage par main dont le frottement en rotation
     des paumes (2 × ⅔ μ N r, rayon_contact_port_m) retient le couple du poids
     (la ligne des mains à e du centre de gravité en profondeur) et la poussée
     des pas (à d au-dessus) ; vitesse_qui_tient : jusqu'à quelle vitesse un
     serrage donné le retient ;
  2. en haut du levage, le serrage visé est le plus grand de celui d'après le
     poids (le minimum, inchangé) et de celui-ci, au-delà du premier seulement
     tant que les bras gardent marge_plafonds_bascule_nm sous leurs plafonds
     (la posture de port, la marche et le resserrage la prennent), au plus
     serrage_bascule_max_n par main ; le journal dit ce qu'il faudrait, ce
     qui est obtenu, et jusqu'à quelle vitesse cela tient.
"""
import contextlib
import io
import math
import re
import sys
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.prise import (  # noqa: E402
    ReglagesPrise, serrage_basculement, vitesse_qui_tient)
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


section("1. Le serrage qui retient le basculement, la vitesse qui tient")
k = 2.0 * (2.0 / 3.0) * R.frottement_main * R.rayon_contact_port_m
faut = serrage_basculement(R, 4.7, 0.011, 0.089)
check(f"Frottement en rotation des paumes : {k:.4f} N·m par N de serrage lu par l'OS (0,0085 "
      f"calé sur les essais)", abs(k - 0.0085) < 0.0002)
check(f"Carton de 13 h 25 (4,7 N, ligne au pire à 1,1 et 8,9 cm) : {faut:.1f} N par main, plus "
      f"que les plafonds ({R.serrage_bascule_max_n:g})", 16.0 < faut < 20.0
      and faut > R.serrage_bascule_max_n)
check("Plus le centre est loin de la ligne, plus il en faut ; sans poids, rien",
      serrage_basculement(R, 4.7, 0.02, 0.089) > faut > serrage_basculement(R, 4.7, 0.0, 0.089)
      and serrage_basculement(R, 4.7, 0.011, 0.10) > faut and serrage_basculement(R, 0.0, 0.01, 0.1)
      == 0.0)
v_plafond = vitesse_qui_tient(R, 4.7, 0.011, 0.089, R.serrage_bascule_max_n)
v_essai = vitesse_qui_tient(R, 4.7, 0.011, 0.089, 7.2)
check(f"Au plafond ({R.serrage_bascule_max_n:g} N), il tient jusqu'à {v_plafond:.2f} m/s ; au "
      f"serrage de l'essai (7,2 N), {v_essai:.2f} m/s", 0.08 < v_plafond < 0.16
      and v_essai < 0.05)
check("Au serrage qu'il faudrait, à toute vitesse ; le poids seul plus fort que le frottement : "
      "pas même à l'arrêt", vitesse_qui_tient(R, 4.7, 0.011, 0.089, faut + 0.01) == math.inf
      and vitesse_qui_tient(R, 4.7, 0.05, 0.089, 7.2) == 0.0)


def prise(reglages=R, masse=0.5):
    t = [0.0]
    with contextlib.redirect_stdout(io.StringIO()):
        r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90), size=(0.24, 0.20, 0.20),
                                                    masse_kg=masse, frottement=0.8)],
                           horloge=lambda: t[0], contact_main_m=0.11, poignets_29dof=True)
        r.start(fil=False)
    m = r.manipulation
    m.r = reglages
    journal = []
    m._journal = journal.append
    with contextlib.redirect_stdout(io.StringIO()):
        for _ in range(20):
            t[0] += r._dt
            r.pas()
        m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        while m.etat not in (Etat.TENU, Etat.ECHEC) and t[0] < 40.0:
            t[0] += r._dt
            r.pas()
    ligne = next((x for x in journal if x.startswith("serrage d'après le poids")), "")
    return m, ligne


section("2. En haut du levage : dans les plafonds, avec leur réserve")
m, ligne = prise()
obtenu = min(m.force_serrage.values())
nombres = re.search(r"il faudrait ([\d.]+) N par main.*?([\d.]+) N obtenus.*?à ([\d.]+) m/s au plus",
                    ligne)
check(f"Carton de 0,5 kg : « {ligne.split(' ; ', 1)[-1][:200]}… »",
      m.etat is Etat.TENU and nombres and float(nombres.group(1)) > R.serrage_bascule_max_n
      and float(nombres.group(3)) < 0.3, ligne)
check(f"Le serrage d'après le poids reste le minimum : {obtenu:.1f} N par main obtenus, au moins le "
      f"requis {m.serrage_requis:.1f}", obtenu >= m.serrage_requis)
m2, ligne2 = prise(replace(R, marge_plafonds_bascule_nm=1.0))
obtenu2 = min(m2.force_serrage.values())
check(f"Avec moins de réserve sous les plafonds (1 N·m) : {obtenu2:.1f} N par main, au plus "
      f"{R.serrage_bascule_max_n:g} (et un pas) ; la réserve de {R.marge_plafonds_bascule_nm:g} N·m "
      f"n'en laisse ici que {obtenu:.1f}", obtenu2 > obtenu + 1.0
      and obtenu2 <= R.serrage_bascule_max_n + 0.5)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
