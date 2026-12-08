"""
Essai GPU du 8 décembre 2026, 19 h 36 (T1, --masse-carton 0.5, main après #54 et
#55, port limité à 0,15 m/s ; docs/validation_port_carton.md §27) : ce que
montrent le relevé et le journal, mesuré, et comparé aux essais du 5 décembre,
16 h 16, et du 8 décembre, 13 h 25. Aucun correctif : le constat qui fonde
l'analyse.

Constat : calibration de charge refusée (gains des coudes 1,491 et 0,807) ;
prise propre, marge 3,14 ; redressement réussi (+4,7° → 0,0°) ; 4 s plus tard,
l'alerte (+6,1°), confirmée, port interrompu.
  1. la limite de 0,15 m/s tient en moyenne (0,156 et 0,158 m/s sur les deux
     marches), le bassin oscille de 0,07 à 0,25 m/s à chaque foulée : la
     limite porte sur la consigne, la démarche fait le reste ; le virage sur
     place monte à 53°/s pour une consigne de 34°/s au plus (Suiveur.w_max) ;
  2. à 0,15 m/s, les à-coups du bassin sont deux fois plus faibles qu'à
     13 h 25 (5,8 m/s² crête à crête contre 12,1), mais le carton glisse
     autant : 1,18°/s sur la seconde marche, 1,07 à 13 h 25 (même méthode),
     et pendant le virage sur place, 0,9°/s ;
  3. pourquoi : ce que le frottement en rotation des paumes laisse au-delà du
     couple du poids, 0,012 N·m (0,011 à 13 h 25, 0,041 à 16 h 16), contre
     ~0,13 N·m de poussée d'un pas (masse × demi-crête × hauteur de la ligne
     des mains) : dix fois moins ; 4 m à 0,15 m/s ferait glisser le carton de
     ~31°, quand redressements (10°) et alerte (6°) n'en admettent que ~16 ;
     à 16 h 16 (0,32°/s), 4 m ne coûtaient que ~5° : l'issue tient à la
     géométrie de la prise, que l'OS ne voit pas (il lisait 0,2 à 0,3 cm pour
     0,70 à 1,15) ;
  4. la calibration : les mains à 5,5 cm l'une de l'autre en profondeur (0,9 à
     13 h 25, acceptée), le serrage vrai égal des deux côtés (7,7 et 7,6 N) ;
     le centre de la masse se projette au milieu de la ligne des mains (partage
     vrai 51/49), l'OS estime 67/33 : le déséquilibre est dans l'estimation
     des forces, deux bras en postures différentes, pas dans la charge.
"""
import csv
import math
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.cinematique import ModeleBras  # noqa: E402
from axis_os.services.navigation.service import Suiveur  # noqa: E402

FAIL = 0
DONNEES = Path(__file__).resolve().parent / "donnees"
JOURNAL = (DONNEES / "t1_journal_20261208_1936_extrait.txt").read_text(encoding="utf-8")
MASSE, K_ROTATION = 0.5, 0.006      # kg ; N·m par N de serrage vrai (robot simulé recalé, §25.2)
ART = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch",
       "wrist_yaw")


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def f_(v):
    return None if v in ("", None) else float(v)


def charger(nom, complement=None):
    lignes = list(csv.DictReader(open(DONNEES / nom, encoding="utf-8")))
    if complement:
        en_plus = {(r["t_s"], r["main"]): r for r in csv.DictReader(open(DONNEES / complement,
                                                                         encoding="utf-8"))}
        for r in lignes:
            r.update({k: v for k, v in en_plus.get((r["t_s"], r["main"]), {}).items() if k not in r})
    return lignes


# (relevé, port, référence de la prise)
ESSAIS = {"16 h 16": (charger("t1_port_20261205_1616.csv", "t1_serrage_20261205_1616.csv"),
                      (95.9, 130.45), (88.0, 92.0)),
          "13 h 25": (charger("t1_port_20261208_1325.csv"), (109.5, 134.8), (102.0, 103.0)),
          "19 h 36": (charger("t1_port_20261208_1936.csv"), (109.3, 124.7), (102.0, 103.0))}


def gauche(nom, a=None, b=None):
    lignes, (t0, t1), _ = ESSAIS[nom]
    a, b = (t0, t1) if a is None else (a, b)
    return [r for r in lignes if r["main"] == "left" and r["phase"] == "TENU"
            and a <= float(r["t_s"]) <= b]


def entre_paumes(nom, r):
    lignes, _, (a, b) = ESSAIS[nom]
    ref = float(np.median([f_(x["carton_tangage_ligne_deg"]) - math.degrees(f_(x["taille_tangage_rad"]))
                           for x in lignes if x["main"] == "left" and a <= float(x["t_s"]) <= b]))
    return f_(r["carton_tangage_ligne_deg"]) - math.degrees(f_(r["taille_tangage_rad"])) \
        - (f_(r["port_tangage_deg"]) or 0.0) - ref


def pente(nom, a, b):
    """°/s, en médianes par 0,5 s, le carton entre les paumes de a à b s."""
    lignes = gauche(nom, a, b)
    t = np.array([float(r["t_s"]) for r in lignes])
    v = np.array([entre_paumes(nom, r) for r in lignes])
    mt = [x + 0.25 for x in np.arange(t[0], t[-1] - 0.25, 0.5)]
    mv = [float(np.median(v[(t >= x - 0.25) & (t < x + 0.25)])) for x in mt]
    return float(np.polyfit(mt, mv, 1)[0])


def marche(nom):
    return [r for r in gauche(nom) if (f_(r["bassin_vx_m_s"]) or 0.0) > 0.05]


def crete(nom):
    return float(np.median([f_(r["bassin_ax_max_m_s2"]) - f_(r["bassin_ax_min_m_s2"])
                            for r in marche(nom)]))


def geometrie(nom):
    lignes, (t0, t1), _ = ESSAIS[nom]
    par_t = {}
    for r in lignes:
        if r["phase"] == "TENU" and t0 <= float(r["t_s"]) <= t1:
            par_t.setdefault(r["t_s"], {})[r["main"]] = r
    deux = [d for d in par_t.values() if len(d) == 2]
    e = -float(np.median([(f_(d["left"]["contact_rel_x_m"]) + f_(d["right"]["contact_rel_x_m"])) / 2
                          for d in deux]))
    h = float(np.median([(f_(d["left"]["contact_rel_z_m"]) + f_(d["right"]["contact_rel_z_m"])) / 2
                         for d in deux]))
    serrage = float(np.median([f_(r["force_juge_n"]) for r in lignes if r["phase"] == "TENU"
                               and t0 <= float(r["t_s"]) <= t1 and (f_(r["bassin_vx_m_s"]) or 0) > 0.05]))
    return e, h, serrage


section("1. La limite de 0,15 m/s : sur la consigne, la démarche oscille")
marches = [(120.3, 124.7)]
lig = gauche("19 h 36", *marches[0])
vx = np.array([f_(r["bassin_vx_m_s"]) for r in lig])
check(f"Seconde marche du port (120,3 à 124,7 s) : {vx.mean():.3f} m/s en moyenne (limite 0,15), "
      f"le bassin de {vx[vx > 0.05].min():.2f} à {vx.max():.2f} m/s à chaque foulée",
      0.14 <= vx.mean() <= 0.165 and vx.max() > 0.22 and vx[vx > 0.05].min() < 0.09)
w = np.array([f_(r["bassin_vlacet_deg_s"]) for r in gauche("19 h 36", 112.8, 114.0)])
wmax = math.degrees(Suiveur().w_max)
check(f"Le virage sur place (112,8 à 114 s) : jusqu'à {abs(w.min()):.0f}°/s, pour {wmax:.0f}°/s au plus "
      f"commandés par la navigation (la limite du port ne vise que la translation)",
      abs(w.min()) > 1.3 * wmax)

section("2. Deux fois moins d'à-coups, pas moins de glissement")
c13, c19 = crete("13 h 25"), crete("19 h 36")
p13, p19 = pente("13 h 25", 131.5, 134.8), pente("19 h 36", 120.3, 124.7)
check(f"À-coups du bassin en marchant (crête à crête, médiane) : {c19:.1f} m/s² à 0,15 m/s, "
      f"{c13:.1f} à 13 h 25 (0,30 m/s)", c19 < 0.6 * c13)
check(f"Glissement entre les paumes : {p19:.2f}°/s à 0,15 m/s, {p13:.2f} à 13 h 25",
      p19 >= 0.9 * p13 and p19 > 1.0)
tour = gauche("19 h 36", 112.8, 113.9)
p_tour = float(np.polyfit([float(r["t_s"]) for r in tour], [entre_paumes("19 h 36", r) for r in tour], 1)[0])
check(f"Pendant le virage sur place (112,8 à 113,9 s) : {p_tour:.2f}°/s, comme en marchant, pas plus",
      0.3 < p_tour < 1.5 * p19)

section("3. Ce que le frottement laisse, contre la poussée d'un pas")
marges = {}
for nom in ESSAIS:
    e, h, n = geometrie(nom)
    marges[nom] = K_ROTATION * n - MASSE * 9.81 * e
e19, h19, n19 = geometrie("19 h 36")
poussee = MASSE * (c19 / 2.0) * h19
check(f"Marge du frottement au-delà du couple du poids : {marges['19 h 36']:.3f} N·m à 19 h 36 "
      f"(serrage vrai {n19:.1f} N, ligne des mains à {100 * e19:.2f} cm du centre de gravité), "
      f"{marges['13 h 25']:.3f} à 13 h 25, {marges['16 h 16']:.3f} à 16 h 16 ; la poussée d'un pas, "
      f"{poussee:.2f} N·m, {poussee / marges['19 h 36']:.0f} fois plus",
      poussee > 5 * marges["19 h 36"] and marges["16 h 16"] > 3 * marges["19 h 36"])
duree = 4.0 / 0.15
admis = 2 * 4.8 + 6.0
check(f"4 m à 0,15 m/s ({duree:.0f} s de marche) : {p19 * duree:.0f}° de glissement au rythme de "
      f"19 h 36, quand deux redressements (~4,8° chacun, 10° au plus) et l'alerte (6°) en "
      f"admettent ~{admis:.0f} ; au rythme de 16 h 16 ({pente('16 h 16', 115.5, 122.9):.2f}°/s à "
      f"0,27 m/s), 4 m coûtaient ~{pente('16 h 16', 115.5, 122.9) * 4.0 / 0.27:.0f}°",
      p19 * duree > 2 * admis and pente("16 h 16", 115.5, 122.9) * 4.0 / 0.27 < 8.0)
vus = [float(x) for x in re.findall(r"ligne des mains au serrage : \+([\d.]+) cm", JOURNAL)]
check(f"L'OS voyait la ligne des mains à {', '.join(f'{v:.1f}' for v in vus)} cm du centre de gravité "
      f"(vraie : {100 * e19:.2f} cm à 19 h 36)", vus and max(vus) < 0.5 and e19 > 0.009)

section("4. La calibration de charge : le partage vrai, l'estimation")
mod = ModeleBras().au_contact(0.11)


def calibration(nom):
    par_t = {}
    for r in csv.DictReader(open(DONNEES / nom, encoding="utf-8")):
        par_t.setdefault(r["t_s"], {})[r["main"]] = r
    g, d, fz, juge = [], [], [], []
    for x in par_t.values():
        if len(x) != 2:
            continue
        q = {f"{c}_{a}_joint": f_(x[c][f"angle_{a}_rad"]) for c in ("left", "right") for a in ART}
        q.update({"waist_yaw_joint": f_(x["left"]["taille_lacet_rad"]),
                  "waist_roll_joint": f_(x["left"]["taille_roulis_rad"]),
                  "waist_pitch_joint": f_(x["left"]["taille_tangage_rad"])})
        a, b = mod.mains(q)
        g.append(a)
        d.append(b)
        fz.append((f_(x["left"]["force_z_n"]), f_(x["right"]["force_z_n"])))
        juge.append((f_(x["left"]["force_juge_n"]), f_(x["right"]["force_juge_n"])))
    return (np.median(g, axis=0), np.median(d, axis=0), np.median(fz, axis=0),
            np.median(juge, axis=0))


g25, d25, fz25, j25 = calibration("t1_calib_20261208_1325.csv")
g36, d36, fz36, j36 = calibration("t1_calib_20261208_1936.csv")


def estimee(nom, cote):
    v = [[f_(r[f"force_{a}_n"]) for a in "xyz"] for r in csv.DictReader(open(DONNEES / nom,
                                                                            encoding="utf-8"))
         if r["main"] == cote]
    return float(np.linalg.norm(np.median(v, axis=0)))
masse = np.array([float(v) for v in re.search(r"objet visé \(([-\d.]+), ([-\d.]+), ([-\d.]+)\)",
                                               JOURNAL).groups()])
u = d36[:2] - g36[:2]
part_vraie = float((masse[:2] - g36[:2]) @ u / (u @ u))          # part de la main droite
gains = re.search(r"gain\(s\) du coude left ([\d.]+), right ([\d.]+)", JOURNAL)
check(f"Mains en profondeur : {100 * (d36[0] - g36[0]):+.1f} cm de l'une à l'autre à 19 h 36 (refusée, "
      f"gains {gains.group(1)} et {gains.group(2)}), {100 * (d25[0] - g25[0]):+.1f} à 13 h 25 (acceptée)",
      abs(d36[0] - g36[0]) > 0.04 and abs(d25[0] - g25[0]) < 0.015)
check(f"Serrage vrai (juge) égal des deux côtés : {j36[0]:.1f} et {j36[1]:.1f} N ; le centre de la masse "
      f"se projette sur la ligne des mains à {100 * (1 - part_vraie):.0f}/{100 * part_vraie:.0f} : le "
      f"partage vrai", abs(j36[0] - j36[1]) < 0.5 and abs(part_vraie - 0.5) < 0.03)
vraie = [math.hypot(j, MASSE * 9.81 / 2.0) for j in j36]
est = [estimee("t1_calib_20261208_1936.csv", c) for c in ("left", "right")]
check(f"Force à la main, estimée par l'OS contre vraie (normale et demi-poids réunis) : gauche "
      f"{est[0]:.1f} pour {vraie[0]:.1f} N, droite {est[1]:.1f} pour {vraie[1]:.1f} N : l'estimation "
      f"de droite est fausse d'~1 N", abs(est[0] - vraie[0]) < 0.4 and est[1] - vraie[1] > 0.7)
check(f"L'OS estime {100 * fz36[0] / fz36.sum():.0f}/{100 * fz36[1] / fz36.sum():.0f} (forces verticales "
      f"{fz36[0]:+.1f} et {fz36[1]:+.1f} N ; 13 h 25 : {100 * fz25[0] / fz25.sum():.0f}/"
      f"{100 * fz25[1] / fz25.sum():.0f}) : le déséquilibre est dans l'estimation",
      fz36[0] / fz36.sum() > 0.6 and abs(fz25[0] / fz25.sum() - 0.5) < 0.05)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
