"""
Calibration de charge : une masse de référence de 0,5 kg pour ces mains.

Constat GPU (essai T1 du 3 décembre 2026, 14 h 08 ; docs/validation_port_carton.md
§20.3) : masse de référence de 1 kg, « objet reposé : carton tourné de +6° »,
calibration non faite. La PR #47 établit que ces mains portent au plus 0,88 kg
avec la marge 2 en posture de port ; les cartons du banc pèsent 0,5 kg.
  1. les relevés de 14 h 08 : au levage d'essai (4 cm commandés), les mains
     ne montent que de 1,0 cm sous 1 kg, 1,8 cm sous 0,5 kg ; toutes deux
     décollées ensuite (2 cm) par le levage prolongé ; la repose venait de la
     rotation vue (§20.1 : 3,7° depuis la prise, pas 6°), pas de la masse.
     La calibration pèse au serrage de prise, sans serrer plus : 7,0 N par
     main sous la masse de 1 kg (médiane du levage), une marge de frottement
     de 1,15 seulement, sous le facteur 2 que l'OS exige pour porter ; 2,4
     pour le carton de 0,5 kg. Au serrage visé (force_serrage_n, 8 N) et au
     frottement prudent (0,8), la marge 2 tient jusqu'à 0,65 kg ;
  2. robot simulé, coudes faussés comme au banc Isaac (1,047 et 0,980) : la
     calibration à 0,5 kg les retrouve à 1,5 % près, à 1 kg à 3 % (bras
     déformés par le poids, que le modèle ne voit pas) ; bras qui cèdent :
     1 kg sort des 3 %, 0,5 kg non ;
  3. les vérifications de la calibration, inchangées : sous 0,5 kg ou au-delà
     de 1,2 kg, refusée ; une masse déclarée 0,5 kg qui en pèse 0,75 (mal
     déclarée) : gains hors de 0,85 à 1,15, refusée, rien n'est changé ;
  4. la scène T1 et la première mise en route : 0,5 kg.
Sans la correction, 4 échoue (1 kg).
"""
import contextlib
import csv
import io
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.cinematique import ModeleBras  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

FAIL = 0
R = ReglagesPrise()
RACINE = Path(__file__).resolve().parents[1]
DONNEES = RACINE / "test" / "donnees" / "t1_rotation_20261203_1408.csv"
ART = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch",
       "wrist_yaw")
GAINS_BANC = {"left_elbow_joint": 1.047, "right_elbow_joint": 0.980}
X = 0.41


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


section("1. Les relevés de 14 h 08 : 1 kg et 0,5 kg au levage")
MODELE = ModeleBras().au_contact(R.contact_main_m)


def montees(essai):
    """(secondes depuis le début du levage, montée des mains mesurées, m)."""
    par_t = {}
    for r in csv.DictReader(open(DONNEES)):
        if r["essai"] == essai:
            par_t.setdefault(r["t_s"], {})[r["main"]] = r
    sortie, z0, t0 = [], None, None
    for t in sorted(par_t, key=float):
        g, d = par_t[t].get("left"), par_t[t].get("right")
        if g is None or d is None or g["phase"] != "LEVAGE":
            continue
        q = {f"{c}_{a}_joint": float(lg[f"angle_{a}_rad"])
             for c, lg in (("left", g), ("right", d)) for a in ART}
        q.update({"waist_yaw_joint": float(g["taille_lacet_rad"]),
                  "waist_roll_joint": float(g["taille_roulis_rad"]),
                  "waist_pitch_joint": float(g["taille_tangage_rad"])})
        mg, md = MODELE.mains(q)
        z = float(mg[2] + md[2]) / 2.0
        z0, t0 = (z, float(t)) if z0 is None else (z0, t0)
        sortie.append((float(t) - t0, z - z0))
    return sortie


def a(serie, t):
    return next(m for tt, m in reversed(serie) if tt <= t + 1e-9)


masse, carton = montees("masse_1kg"), montees("carton_rouge_2")
fin_essai = R.duree_levage_test_s
m1, m05 = a(masse, fin_essai), a(carton, fin_essai)
check(f"Au bout du levage d'essai ({100 * R.hauteur_test_m:.0f} cm commandés en "
      f"{fin_essai:g} s) : mains montées de {100 * m1:.1f} cm sous 1 kg, {100 * m05:.1f} cm sous "
      f"0,5 kg — les bras cèdent deux fois plus sous 1 kg",
      0.7 < 100 * m1 < 1.1 and 1.6 < 100 * m05 < 2.0 and m05 > 1.8 * m1, f"{m1} {m05}")
deco = {n: next((t for t, m in s if m >= R.decollement_min_m - 1e-4), None)
        for n, s in (("1 kg", masse), ("0,5 kg", carton))}
check("Toutes deux décollées par le levage prolongé (2 cm mesurés) : "
      + ", ".join(f"{n} à {t:.1f} s" for n, t in deco.items() if t is not None)
      + " ; la masse de 1 kg reposée ensuite pour sa rotation vue (§20.1), pas pour son poids",
      all(t is not None for t in deco.values()) and deco["0,5 kg"] < deco["1 kg"], str(deco))


def serrage(essai):
    """Serrage filtré par main au levage (médiane des deux mains, N)."""
    return float(np.median([float(r["serrage_filtre_n"]) for r in csv.DictReader(open(DONNEES))
                            if r["essai"] == essai and r["phase"] == "LEVAGE"
                            and r["serrage_filtre_n"]]))


def marge(masse_kg, serrage_n):
    """Marge de frottement de deux mains serrant à `serrage_n` (prise.py)."""
    return 2.0 * R.frottement_serrage * serrage_n / (9.81 * masse_kg)


s1, s05 = serrage("masse_1kg"), serrage("carton_rouge_2")
plus_lourde = R.frottement_serrage * R.force_serrage_n / 9.81
check(f"Pesée de calibration au serrage de prise, sans serrer plus : {s1:.1f} N par main sous "
      f"1 kg, marge de frottement {marge(1.0, s1):.2f} (au moins {R.securite_serrage:g} pour porter) ; "
      f"{s05:.1f} N sous 0,5 kg, marge {marge(0.5, s05):.2f} ; au serrage visé "
      f"({R.force_serrage_n:g} N, frottement {R.frottement_serrage:g}), la marge "
      f"{R.securite_serrage:g} tient jusqu'à {plus_lourde:.2f} kg : 0,5 kg oui, 1 kg non "
      f"({marge(1.0, R.force_serrage_n):.2f})",
      marge(1.0, s1) < R.securite_serrage <= marge(0.5, s05) and 0.5 <= plus_lourde < 0.75
      and marge(1.0, R.force_serrage_n) < R.securite_serrage, f"{s1} {s05} {plus_lourde}")

section("2. Robot simulé : les gains des coudes retrouvés à 0,5 kg et à 1 kg")


class GainsCoudes:
    """Couples estimés des coudes faussés d'un gain (bruit_couples)."""

    def __init__(self, noms, gains):
        self.noms, self.gains = noms, gains

    def __call__(self, valeurs):
        return [v * self.gains.get(n, 1.0) for n, v in zip(self.noms, valeurs)]


def calibrer(masse_vraie, declaree=None, souplesse=1.0):
    """La calibration de charge du robot simulé (coudes faussés comme au banc
    Isaac), la masse réelle `masse_vraie`, déclarée `declaree`."""
    t = [0.0]
    with contextlib.redirect_stdout(io.StringIO()):
        r = SimulatedRobot(objects=[SimulatedObject("carton", (X, 0.0, 0.90))],
                           horloge=lambda: t[0], contact_main_m=0.11, poignets_29dof=True)
        r.MASSE_OBJET_KG = masse_vraie
        r.raideur_articulations = {f"{c}_{a_}_joint": souplesse for c in ("left", "right")
                                   for a_ in ("shoulder_pitch", "elbow")}
        r.start(fil=False)
        r.bruit_couples = GainsCoudes(sorted(list(r._BRAS) + list(r._poignets)), GAINS_BANC)
        m = r.manipulation
        c = r.COUPLE_REPOS_NM
        m.biais_couples = {"left_shoulder_roll_joint": c, "right_shoulder_roll_joint": -c}
        for _ in range(20):
            t[0] += r._dt
            r.pas()
        res = m.calibrer_charge(Objet((X, 0.0, 0.90), 0.24, 0.20, 0.20),
                                masse_vraie if declaree is None else declaree)
        t0 = t[0]
        while res.ok and m.etat not in (Etat.LIBRE, Etat.ECHEC) and t[0] - t0 < 60.0:
            t[0] += r._dt
            r.pas()
    ecart = max(abs(m.gains_couples.get(j, 0.0) / v - 1.0) for j, v in GAINS_BANC.items())
    return res, m, ecart


res5, m5, e5 = calibrer(0.5)
res1, m1_, e1 = calibrer(1.0)
check(f"Bras du robot simulé : gains retrouvés à {100 * e5:.1f} % près à 0,5 kg, à "
      f"{100 * e1:.1f} % à 1 kg (critère de test_calibration_charge : 3 %)",
      res5.ok and m5.etat is Etat.LIBRE and e5 <= 0.015 and e5 < e1 <= 0.03, f"{e5} {e1}")
res5s, m5s, e5s = calibrer(0.5, souplesse=0.5)
res1s, m1s, e1s = calibrer(1.0, souplesse=0.5)
check(f"Bras qui cèdent (raideur moitié) : {100 * e5s:.1f} % à 0,5 kg, {100 * e1s:.1f} % à 1 kg",
      m5s.etat is Etat.LIBRE and e5s <= 0.015 and e1s > 0.03, f"{e5s} {e1s}")

section("3. Les vérifications de la calibration, inchangées")
for kg in (0.49, 1.3):
    r_, m_, _ = calibrer(0.5, declaree=kg)
    check(f"Masse déclarée {kg:g} kg (hors de {R.masse_reference_min_kg:g} à {R.masse_max_kg:g}) : "
          f"refusée", not r_.ok and "calibration de charge refusée" in r_.reason, r_.reason)
r_, m_, _ = calibrer(0.75, declaree=0.5)
check(f"Déclarée 0,5 kg, pesant 0,75 (mal déclarée) : gains hors de {R.gain_coude_min:g} à "
      f"{R.gain_coude_max:g}, refusée, aucun gain changé (« {m_.raison[:70]}… »)",
      m_.gains_couples == {} and m_.calibration_charge is None, f"{m_.gains_couples} {m_.raison}")

section("4. La scène T1 et la première mise en route : 0,5 kg")
T1 = (RACINE / "sim/validation/test_isaac_t1_tri_usine.py").read_text(encoding="utf-8")
DOC = (RACINE / "docs/PREMIERE_MISE_EN_ROUTE.md").read_text(encoding="utf-8")
LANCEUR = (RACINE / "deploy/machine_gpu/lancer_t1.sh").read_text(encoding="utf-8")
check("Banc T1 : masse de référence de 0,5 kg par défaut (--masse-reference)",
      '"--masse-reference", type=float, default=0.5' in T1 and "mass=args.masse_reference" in T1)
check("Première mise en route : 0,5 kg pour le G1, la masse des cartons que ses mains portent",
      "**0,5 kg** pour le G1" in DOC and "0,88 kg" in DOC)
check("Lanceur du banc : la masse de référence décrite à 0,5 kg",
      "un carton T1 vert, 0,5 kg" in LANCEUR and "--masse-reference 0.5" in LANCEUR)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
