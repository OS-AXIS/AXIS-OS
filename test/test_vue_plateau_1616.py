"""
La caméra de tête devant le plateau : les lectures absurdes de l'essai GPU du 5
décembre 2026, 16 h 16 (docs/validation_port_carton.md §24.1), reconstituées et
corrigées.

Constat (test_port_1616) : le carton monté au-dessus du plateau, la rotation lue
saute de +4..+8° à -71..-77°, chaque fois une lecture isolée ; la confirmation
« il tourne encore » s'est faite sur 74,1, 74,9 puis 75,0°.
  1. la vue reconstituée (la caméra de tête du banc, la profondeur rendue, la
     sélection du banc : le cadre du carton estimé par l'OS, 3 cm de plus,
     au-dessus de son centre ; test_isaac_t1_tri_usine) : au port, le dessus
     vu sous 33°, l'ancienne mesure exacte ; devant le plateau, les mains
     avancées, sous 10° : la face tournée vers la caméra y porte plus de
     points que le dessus, le plan cherché sur le seul dessus les mêle :
     l'ancienne mesure lit -66 à -76° pour +8,3 à +12° (bruit de profondeur de
     0 à 2 mm), et 0,8 à 1,3° de moins de +3 à +6° ; la nouvelle (la face la
     mieux vue parmi celles perpendiculaires à la ligne des mains, affinée sur
     ses seuls points, ramenée au quart de tour) à 0,6° près de -20 à +20°,
     dans les trois postures ;
  2. une vraie rotation de 6° et de 10° devant le plateau : lue à 0,6° près ;
  3. au service, les lectures de l'essai rejouées (le relevé, de 136,6 à
     145,0 s) : les absurdes écartées, aucune alerte ni confirmation sur elles
     (l'alerte, sur les lectures plausibles, se revérifie à l'arrêt) ; un vrai
     saut qui dure (0,5 s à 2° près) repris, l'alerte et la confirmation
     suivent ; « il tourne encore » ne se confirme que sur des lectures dans
     le sens de l'alerte ;
  4. la montée au-dessus du plateau, surveillée par la caméra : vu tourné de
     10°, la montée s'arrête, le carton tenu, la rotation revérifiée à
     l'arrêt (confirmée) ; vu à 7°, la montée finit, l'alerte de 6° se juge
     devant le plateau, à l'arrêt (confirmée).
"""
import contextlib
import csv
import dataclasses
import io
import math
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.services.perception.boite import HAUT, points_du_masque, rotation_dessus  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
R = ReglagesPrise()
DONNEES = Path(__file__).resolve().parent / "donnees"


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def ancienne_rotation_dessus(points, axe, haut=HAUT, seuil_m=0.006, iterations=150, graine=0,
                             min_points=30, inclinaison_max_deg=60.0, residu_max_m=0.003):
    """La mesure d'avant (main après #51), recopiée pour la comparaison : le plan
    qui porte le plus de points, normale à moins de 60° de la verticale, affiné
    sur tous ses points."""
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(pts) < min_points:
        return None
    a = np.asarray(axe, dtype=float)
    a = a / max(1e-9, float(np.linalg.norm(a)))
    rng = np.random.default_rng(graine)
    cos_max = math.cos(math.radians(inclinaison_max_deg))
    meilleur = None
    for _ in range(iterations):
        p0, p1, p2 = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(p1 - p0, p2 - p0)
        if float(np.linalg.norm(n)) < 1e-9:
            continue
        n = n / np.linalg.norm(n)
        if abs(float(n @ haut)) < cos_max:
            continue
        dedans = np.abs((pts - p0) @ n) < seuil_m
        if meilleur is None or dedans.sum() > meilleur.sum():
            meilleur = dedans
    if meilleur is None or meilleur.sum() < min_points // 2:
        return None
    q = pts[meilleur]
    _, sv, vt = np.linalg.svd(q - q.mean(axis=0), full_matrices=False)
    if sv[2] / math.sqrt(len(q)) > residu_max_m:
        return None
    n = vt[2] if vt[2] @ haut > 0 else -vt[2]
    n = n - float(n @ a) * a
    if float(np.linalg.norm(n)) < 1e-9:
        return None
    n = n / np.linalg.norm(n)
    return math.degrees(math.atan2(float(np.cross(haut, n) @ a), float(haut @ n)))


# Le carton rouge (demi-profondeur, demi-largeur le long de la ligne des mains,
# demi-hauteur), le milieu des contacts par rapport à son centre (vérité de
# l'essai : 0,6 cm derrière, 8,3 cm au-dessus), et ce que l'OS en estime
# (ligne_cg : 0,2 cm, 5,9 cm), d'où le cadre de la sélection.
DEMI = np.array([0.10, 0.12, 0.10])
CONTACT = np.array([-0.006, 0.0, 0.083])
LIGNE_CG = (0.002, 0.059)
# Les postures de l'essai (relevé) : milieu des mains (repère du bassin, m),
# tangage du bassin (degrés).
POSTURES = {"au port, en marchant": (0.317, 0.278, -6.6), "au port, arrêté": (0.317, 0.278, -2.8),
            "devant le plateau": (0.445, 0.286, -2.6)}


def mesurer(posture, monde_deg, fonction, bruit=0.0, graine=0):
    """La rotation que `fonction` lit, le carton tourné de `monde_deg` autour de
    la ligne des mains (depuis la verticale), dans `posture`."""
    mx, mz, bassin = POSTURES[posture]
    rb = CT.r_y(math.radians(bassin))
    oeil, r_opt = CT.camera(rb)
    h = np.array([mx, 0.0, mz])
    centre = rb @ (h - CONTACT)
    prof, _ = CT.rendre(oeil, r_opt, [(centre, CT.r_y(math.radians(monde_deg)), DEMI)])
    if bruit:
        prof = prof + np.where(prof > 0, np.random.default_rng(graine).normal(0, bruit, prof.shape),
                               0)
    pts = points_du_masque(prof, CT.intrinseques(), r_opt, oeil, bbox=(0, 0, 640, 480))
    c_os = rb @ h - np.array([LIGNE_CG[0], 0.0, LIGNE_CG[1]])
    dedans = np.all(np.abs(pts - c_os) <= 2.0 * DEMI / 2.0 + 0.03, axis=1) & (pts[:, 2] > c_os[2])
    return fonction(pts[dedans], rb @ np.array([0.0, 0.24, 0.0]))


section("1. La vue reconstituée : avant et après")
ANGLES = (-20, -10, -6, -3, 0, 3, 6, 8.3, 9.2, 10, 12, 15, 20)
for posture in POSTURES:
    avant, apres = [], []
    for bruit in (0.0, 0.001, 0.002):
        for a in ANGLES:
            avant.append((a, mesurer(posture, a, ancienne_rotation_dessus, bruit)))
            apres.append((a, mesurer(posture, a, rotation_dessus, bruit)))
    erreur = max((99.0 if v is None else abs(v - a)) for a, v in apres)
    absurdes = sorted({round(v) for a, v in avant if v is not None and abs(v - a) > 30})
    biais = [v - a for a, v in avant if v is not None and 3 <= a <= 6 and abs(v - a) < 30]
    if posture == "devant le plateau":
        check(f"{posture.capitalize()} : avant, {len(absurdes)} lectures absurdes distinctes "
              f"({min(absurdes, default=0)} à {max(absurdes, default=0)}°) de +8,3 à +12°, et de "
              f"{min(biais, default=0):+.1f} à {max(biais, default=0):+.1f}° de +3 à +6° ; après, "
              f"à {erreur:.2f}° près de -20 à +20° (bruit de 0 à 2 mm)",
              absurdes and max(absurdes) < -60 and biais and max(biais) < -0.5 and erreur <= 0.6)
    else:
        erreur_avant = max((99.0 if v is None else abs(v - a)) for a, v in avant)
        check(f"{posture.capitalize()} : avant à {erreur_avant:.2f}° près, après à {erreur:.2f}° près",
              erreur_avant <= 0.5 and erreur <= 0.6)

section("2. Une vraie rotation de 6° et de 10° devant le plateau")
lus = {a: [mesurer("devant le plateau", a, rotation_dessus, b, g) for b in (0.001, 0.002)
           for g in (0, 1, 2)] for a in (6.0, -6.0, 10.0, -10.0)}
check("Lues " + ", ".join(f"{a:+g}° : {min(v):+.1f} à {max(v):+.1f}" for a, v in lus.items())
      + " (bruit de 1 et 2 mm, trois tirages) : l'alerte (6°) et la surveillance de la montée "
      "(10°) les voient",
      all(x is not None and abs(x - a) <= 0.6 for a, v in lus.items() for x in v))

section("3. Au service : les lectures de l'essai, un vrai saut, le sens de l'alerte")


class Banc:
    """Le carton de 0,5 kg pris et tenu par le robot simulé, la base arrêtée
    (devant le plateau) ; le redressement hors jeu : l'alerte seule."""

    def __init__(self, redressement=False):
        self.t = [0.0]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90),
                                                             size=(0.24, 0.20, 0.20), masse_kg=0.5,
                                                             frottement=0.8)],
                                    horloge=lambda: self.t[0], contact_main_m=0.11,
                                    poignets_29dof=True)
            self.r.start(fil=False)
        self.m = self.r.manipulation
        if not redressement:
            self.m.r = dataclasses.replace(self.m.r, rotation_redressement_deg=99.0)
        self.journal = []
        self.m._journal = self.journal.append
        self.pas(20)
        self.m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        while self.m.etat not in (Etat.TENU, Etat.ECHEC) and self.t[0] < 40.0:
            self.pas()
        self.pas(300)

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def lire(self, lecture):
        """La caméra lit `lecture(t)` : (depuis le torse, depuis la verticale), t
        en secondes depuis maintenant."""
        t0 = self.t[0]
        self.m.mesures.rotation = lambda: lecture(self.t[0] - t0)[0]
        self.m.mesures.rotation_verticale = lambda: lecture(self.t[0] - t0)[1]

    def lignes(self, *debuts):
        return [x for x in self.journal if x.startswith(debuts)]


# Les lectures de l'essai devant le plateau (une ligne par main dans le relevé).
ESSAI, vus = [], set()
for ligne in csv.DictReader(open(DONNEES / "t1_port_20261205_1616.csv", encoding="utf-8")):
    t = float(ligne["t_s"])
    if 136.6 <= t <= 145.1 and t not in vus:
        vus.add(t)
        ESSAI.append((t - 136.64, *(None if ligne[c] == "" else float(ligne[c])
                                    for c in ("rotation_vue_deg", "rotation_vue_verticale_deg"))))


def essai(dt):
    lu = (None, None)
    for t, v, w in ESSAI:
        if t > dt + 1e-9:
            break
        lu = (v, w)
    return lu


ABSURDE = re.compile(r"(?<![\d.])[-+]?(?:[3-9]\d|1\d\d)(?:\.\d)?°")


def suivre(b, duree):
    t0 = b.t[0]
    while b.t[0] - t0 < duree and not b.m.a_reposer:
        b.pas()


b = Banc()
b.lire(essai)
suivre(b, ESSAI[-1][0] + 0.1)
ecartee = b.lignes("caméra : lecture écartée")
decisions = b.lignes("port : carton tourné de", "port : rotation non confirmée", "transport interrompu")
sur_absurdes = [x for x in decisions if ABSURDE.search(x.split(" ; poids")[0])]
check(f"Les lectures de l'essai rejouées : {b.m.stats.get('lectures_vue_ecartees', 0)} écartées, "
      f"« {ecartee[:1] and ecartee[0][:150]}… »",
      ecartee and "-75.5°" in ecartee[0] and not b.lignes("caméra : nouveau niveau"))
check(f"Aucune alerte ni confirmation sur elles ({len(decisions)} décisions de la caméra, toutes "
      f"sur des lectures de moins de 30°) : « " + " » ; « ".join(x[:95] for x in decisions[:2])
      + " »", decisions and not sur_absurdes and not b.lignes("transport interrompu"),
      f"{sur_absurdes[:2]}")

b = Banc()
b.lire(lambda dt: (1.0, 1.0) if dt < 1.0 else (17.0, 17.5))
suivre(b, 4.0)
niveau = b.lignes("caméra : nouveau niveau")
alerte = b.lignes("port : carton tourné de")
check(f"Un vrai saut qui dure (de +1° à +17°, la caméra le lit ensuite) : « {niveau[:1] and niveau[0][:90]}… », "
      f"puis l'alerte et « {b.m.raison and b.m.raison[:60]}… »",
      niveau and alerte and "+17" in alerte[0] and b.m.a_reposer
      and "confirmé à l'arrêt" in (b.m.raison or ""))

b = Banc()
pas_ = b.r._dt


def sens(dt):
    if dt < 1.0 - pas_ / 2.0:
        return (1.0, 1.0)
    k = int(round((dt - 1.0) / pas_))
    return {0: (6.5, 6.6), 1: (-6.6, -6.6), 2: (-7.0, -7.0), 3: (-7.8, -7.8)}.get(k, (3.0, 3.0))


b.lire(sens)
suivre(b, 4.0)
reprise = b.lignes("port : rotation non confirmée")
check(f"L'alerte à +6,5°, puis -6,6, -7,0 et -7,8° (avant : « il tourne encore » sur elles) : pas de "
      f"confirmation dans l'autre sens ; « {reprise[:1] and reprise[0][:80]}… »",
      not any("il tourne encore" in x for x in b.journal) and reprise and not b.m.a_reposer)

section("4. La montée au-dessus du plateau, surveillée par la caméra")
for angle in (10.5, 7.0):
    b = Banc()
    ok = b.m.franchir(0.95).ok and b.m.etat is Etat.MONTEE
    b.r.rotation_objet_deg = -angle                  # le monde simulé : l'inverse de la caméra
    n = 0
    while b.m.etat is Etat.MONTEE and n < 2000:
        b.pas()
        n += 1
    franchi = b.m._franchi
    suivre(b, 8.0)
    arretee = b.lignes("montée arrêtée")
    if angle >= R.rotation_max_deg:
        check(f"Vu à {angle:+g}° en montant : « {arretee[:1] and arretee[0][:110]}… » ; puis « "
              f"{b.m.raison and b.m.raison[:70]}… »",
              ok and arretee and franchi is None and b.m.a_reposer
              and "confirmé à l'arrêt" in (b.m.raison or "") and b.r.held is not None)
    else:
        check(f"Vu à {angle:+g}° en montant : la montée finit (plateau franchi à {franchi}), puis "
              f"l'alerte de {R.rotation_vue_max_deg:g}°, à l'arrêt : « {b.m.raison and b.m.raison[:60]}… »",
              ok and not arretee and franchi is not None and b.m.a_reposer
              and "confirmé à l'arrêt" in (b.m.raison or "") and b.r.held is not None)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
