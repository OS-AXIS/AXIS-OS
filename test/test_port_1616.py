"""
Essai GPU du 5 décembre 2026, 16 h 16 (T1, --masse-carton 0.5, main après
#51 ; docs/validation_port_carton.md §24) : ce que montrent le relevé, le
journal et les images, mesuré.

Constat : calibration non faite (masse poussée deux fois à l'insertion) ;
carton rouge pris (marge 3,56), deux redressements au port, port de 35 s
jusqu'au poste A ; devant le plateau, la caméra lit -72 à -76° entre des
lectures de +4 à +7°, « confirmé à l'arrêt : il tourne encore (74,1, 74,9
puis 75,0°) », port interrompu, 0 trié.
Mesuré (test/donnees/t1_port_20261205_1616.csv, t1_caps_20261205_1616.npz,
t1_journal_20261205_1616_extrait.txt) :
  1. les lectures absurdes : six, de -70,8 à -76,6°, entre des lectures de +4
     à +7,7°, les mains à 3,3° près, le poids de 4,4 à 5,8 N ;
  2. pourquoi : pour passer au-dessus du plateau, les mains sont avancées de
     0,32 à 0,45 m devant le bassin ; le rayon de la caméra au dessus du carton
     ne plonge plus que de 21° (40° au port) et le dessus penche de 11° vers
     l'avant : vu sous 10° au lieu de 33°, presque de profil
     (test_vue_plateau_1616 le reconstitue) ;
  3. l'écart caméra / juge : le juge compte dans le repère du BASSIN, depuis
     rien (le carton y penchait déjà de +2,3° à la prise), le bassin penché
     en arrière de 6 à 7° en marchant (son plus haut, +9,6° au relevé, en
     marchant : +2,8° dans le monde depuis la prise) ; dans le monde, depuis
     la prise, le carton n'a pas dépassé +5,2° pendant le port, que la
     caméra lisait depuis la verticale à 0,3° près ;
  4. le carton tournait VRAIMENT : pendant la montée (le relevé s'y
     interrompt), de -0,8 à +6,1° dans le monde depuis la prise, dont 5,3°
     glissés entre les paumes ; devant le plateau, base arrêtée, de +7,2 à
     +9,1° dans le monde, de +6,6 à +8,7° par rapport au torse, et encore
     +2,5° en 7 s ; les mains mesurées avaient tourné de 3,2° en s'avançant,
     ramenées ensuite ; la caméra (lectures plausibles) en lisait 1,5 à 1,9°
     de moins, et deux fois « non confirmée » ;
  5. les redressements : -5,2° puis -4,0°, les mains à -9,2° de leur pose ; le
     troisième, 0,8° pour un carton à +4,7° : manqué d'avance ;
  6. la masse poussée : le cap a dérivé PENDANT chaque insertion (-1,1° puis
     -2,9° ; -3,2° pour le carton rouge), la base arrêtée et relancée par le
     gardien de proximité (1 puis 7 fois) ; les mains, 0,4 m devant le
     bassin, finies 0,8 cm à droite du centre de la masse (dont 0,7 cm par le
     cap) : la main gauche vers sa face, et la marche balance encore.
"""
import csv
import math
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.cinematique import ModeleBras  # noqa: E402

FAIL = 0
DONNEES = Path(__file__).resolve().parent / "donnees"
LIGNES = list(csv.DictReader(open(DONNEES / "t1_port_20261205_1616.csv")))
CAPS = np.load(DONNEES / "t1_caps_20261205_1616.npz", allow_pickle=False)
JOURNAL = (DONNEES / "t1_journal_20261205_1616_extrait.txt").read_text(encoding="utf-8")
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


def fenetre(t0, t1):
    return [r for r in LIGNES if t0 <= float(r["t_s"]) <= t1]


def med(rangs, col, borne=None):
    v = [f_(r[col]) for r in rangs if f_(r[col]) is not None
         and (borne is None or abs(f_(r[col])) < borne)]
    return float(np.median(v)) if v else math.nan


def monde(rangs):
    """Le carton par rapport à la verticale (vérité) : son tangage dans le
    repère du bassin, plus celui du bassin (un carton à plat s'y lit à
    l'opposé : bassin_vertical, banc T1)."""
    return med(rangs, "carton_tangage_ligne_deg") + med(rangs, "bassin_tangage_deg")


def torse(rangs):
    """… et par rapport au torse : le bassin, moins le tangage de la taille."""
    return med(rangs, "carton_tangage_ligne_deg") - math.degrees(med(rangs, "taille_tangage_rad"))


section("1. Devant le plateau, les lectures absurdes")
montee = [r for r in fenetre(136.5, 145.1) if r["phase"] == "TENU"]
absurdes = sorted({round(f_(r[c]), 1) for r in montee
                   for c in ("rotation_vue_deg", "rotation_vue_verticale_deg")
                   if f_(r[c]) is not None and abs(f_(r[c])) > 30})
plausibles = [f_(r[c]) for r in montee for c in ("rotation_vue_deg", "rotation_vue_verticale_deg")
              if f_(r[c]) is not None and abs(f_(r[c])) < 30]
mains = max(abs(f_(r["port_tangage_deg"])) for r in montee if f_(r["port_tangage_deg"]) is not None)
poids = [f_(r["poids_os_n"]) for r in montee if f_(r["poids_os_n"]) is not None]
confirme = re.search(r"il tourne encore, base arrêtée \(([\d.]+), ([\d.]+) puis ([\d.]+)°\)", JOURNAL)
check(f"De 136,9 à 145 s : {len(absurdes)} lectures de {min(absurdes):+.1f} à {max(absurdes):+.1f}°, "
      f"entre des lectures de {min(plausibles):+.1f} à {max(plausibles):+.1f}° ; les mains "
      f"mesurées à {mains:.1f}° près, le poids de {min(poids):.1f} à {max(poids):.1f} N",
      len(absurdes) >= 6 and max(absurdes) < -70 and min(plausibles) > 2.0
      and max(plausibles) < 8.0 and mains < 3.5 and 4.0 < min(poids) and max(poids) < 6.0)
check(f"La confirmation s'est faite sur elles : « il tourne encore ({confirme and confirme.group(1)}, "
      f"{confirme and confirme.group(2)} puis {confirme and confirme.group(3)}°) »",
      confirme is not None and float(confirme.group(1)) > 70)

section("2. Pourquoi : le dessus vu presque de profil")
mod = ModeleBras().au_contact(0.11)


def mains_bassin(t0, t1):
    """Le milieu des contacts des mains (repère du bassin), cinématique sur
    les angles mesurés du relevé (une ligne par main)."""
    dernier, pts = {}, []
    for r in fenetre(t0, t1):
        dernier[r["main"]] = {f"{r['main']}_{a}_joint": f_(r[f"angle_{a}_rad"]) for a in ART}
        if len(dernier) < 2:
            continue
        q = {**dernier["left"], **dernier["right"],
             "waist_yaw_joint": f_(r["taille_lacet_rad"]) or 0.0,
             "waist_roll_joint": f_(r["taille_roulis_rad"]) or 0.0,
             "waist_pitch_joint": f_(r["taille_tangage_rad"]) or 0.0}
        if all(v is not None for v in q.values()):
            g, d = mod.mains(q)
            pts.append((g + d) / 2.0)
    return np.median(np.array(pts), axis=0)


CAMERA = np.array([0.20, 0.0, 0.40])          # caméra de tête du banc, repère du bassin
# Le centre du dessus par rapport au milieu des contacts (vérité : contact_rel,
# le centre du carton 8,3 cm sous la ligne des mains et 0,6 cm devant).
DESSUS = np.array([0.006, 0.0, 0.10 - 0.083])
vues = {}
for nom, t0, t1 in (("port", 100.0, 108.0), ("montée", 140.0, 142.0)):
    m = mains_bassin(t0, t1)
    rayon = m + DESSUS - CAMERA
    plonge = math.degrees(math.atan2(-rayon[2], rayon[0]))
    penche = med(fenetre(t0, t1), "carton_tangage_ligne_deg")
    vues[nom] = (m[0], plonge, penche, plonge - penche)
check(f"Au port, les mains à {vues['port'][0]:.3f} m devant le bassin : le rayon de la caméra au "
      f"dessus plonge de {vues['port'][1]:.0f}°, le dessus penché de {vues['port'][2]:.0f}° vers "
      f"l'avant, vu sous {vues['port'][3]:.0f}° ; devant le plateau, à {vues['montée'][0]:.3f} m : "
      f"{vues['montée'][1]:.0f}° et {vues['montée'][2]:.0f}°, vu sous {vues['montée'][3]:.0f}°",
      vues["port"][0] < 0.33 and vues["montée"][0] > 0.43 and vues["montée"][3] < 12.0
      and vues["port"][3] > 25.0)

section("3. Caméra et juge pendant le port : le repère du bassin")
ref = fenetre(88.0, 92.0)
marche = fenetre(100.0, 108.0)
arret1 = fenetre(110.5, 111.8)
juge = re.search(r"tangage réel au plus \+([\d.]+)°, roulis \+([\d.]+)°", JOURNAL)
m0 = monde(ref)
check(f"À la prise, le carton penchait déjà de {med(ref, 'carton_tangage_ligne_deg'):+.1f}° dans le "
      f"repère du bassin (le bassin à {med(ref, 'bassin_tangage_deg'):+.1f}°), {m0:+.2f}° dans le monde",
      abs(m0) < 0.5 and med(ref, "carton_tangage_ligne_deg") > 2.0)
check(f"En marchant : {med(marche, 'carton_tangage_ligne_deg'):+.1f}° dans le repère du bassin, le "
      f"bassin penché de {med(marche, 'bassin_tangage_deg'):+.1f}° ; dans le monde, depuis la prise, "
      f"{monde(marche) - m0:+.2f}°, la caméra depuis la verticale "
      f"{med(marche, 'rotation_vue_verticale_deg', 30):+.2f}°",
      med(marche, "bassin_tangage_deg") < -5.0
      and abs(monde(marche) - m0 - med(marche, "rotation_vue_verticale_deg", 30)) < 0.3)
pendant = [r for r in fenetre(95.9, 130.45) if f_(r["carton_tangage_ligne_deg"]) is not None
           and f_(r["bassin_tangage_deg"]) is not None]
haut = max(pendant, key=lambda r: f_(r["carton_tangage_ligne_deg"]))
check(f"Le plus haut du port dans le repère du bassin : {f_(haut['carton_tangage_ligne_deg']):+.1f}° à "
      f"{float(haut['t_s']):.1f} s, en marchant, le bassin à {f_(haut['bassin_tangage_deg']):+.1f}° ; "
      f"dans le monde, depuis la prise, {f_(haut['carton_tangage_ligne_deg']) + f_(haut['bassin_tangage_deg']) - m0:+.1f}°, "
      f"la caméra depuis la verticale {f_(haut['rotation_vue_verticale_deg']):+.1f}°",
      f_(haut["carton_tangage_ligne_deg"]) > 9.0 and f_(haut["bassin_tangage_deg"]) < -6.0
      and f_(haut["carton_tangage_ligne_deg"]) + f_(haut["bassin_tangage_deg"]) - m0 < 3.5
      and abs(f_(haut["rotation_vue_verticale_deg"])) < 3.5)
check(f"À l'arrêt du 1er redressement : {med(arret1, 'carton_tangage_ligne_deg'):+.1f}° (bassin), "
      f"{monde(arret1) - m0:+.2f}° depuis la prise (monde), la caméra "
      f"{med(arret1, 'rotation_vue_verticale_deg', 30):+.2f}° : le juge, « {juge and juge.group(0)} », "
      f"compte dans le repère du bassin, depuis rien",
      juge is not None and abs(monde(arret1) - m0 - med(arret1, "rotation_vue_verticale_deg", 30)) < 0.3
      and monde(arret1) - m0 < 6.0)

section("4. Devant le plateau, une vraie rotation, que la caméra lisait trop bas")
t_ref = torse(ref)
avant_m, apres_m = fenetre(129.5, 130.45), fenetre(136.6, 137.0)
glisse = (monde(apres_m) - monde(avant_m)) - (med(apres_m, "port_tangage_deg")
                                              - med(avant_m, "port_tangage_deg"))
check(f"Pendant la montée (le relevé s'y interrompt, de 130,4 à 136,6 s) : le carton de "
      f"{monde(avant_m) - m0:+.1f} à {monde(apres_m) - m0:+.1f}° dans le monde depuis la prise, les "
      f"mains mesurées de {med(avant_m, 'port_tangage_deg'):+.1f} à "
      f"{med(apres_m, 'port_tangage_deg'):+.1f}° : {glisse:.1f}° glissés entre les paumes",
      monde(apres_m) - monde(avant_m) > 5.0 and glisse > 4.0)
fin_ = fenetre(144.5, 145.1)
check(f"Puis, base arrêtée devant le plateau, il tourne encore : {monde(fenetre(137.6, 138.4)) - m0:+.1f}° "
      f"(les mains ramenées) à {monde(fin_) - m0:+.1f}° en 7 s",
      monde(fin_) - monde(fenetre(137.6, 138.4)) > 2.0)
vrai, lu = [], []
for t0, t1 in ((137.9, 138.4), (140.0, 142.0), (143.1, 143.9)):
    w = fenetre(t0, t1)
    vrai.append((monde(w) - m0, torse(w) - t_ref))
    lu.append((med(w, "rotation_vue_verticale_deg", 30), med(w, "rotation_vue_deg", 30)))
check("Depuis la prise, base arrêtée : dans le monde " + ", ".join(f"{v[0]:+.1f}" for v in vrai)
      + "°, par rapport au torse " + ", ".join(f"{v[1]:+.1f}" for v in vrai)
      + "° : au-delà de 6°, et il monte",
      all(v[0] > 6.0 and v[1] > 6.0 for v in vrai) and vrai[0][0] < vrai[1][0] < vrai[2][0])
check("La caméra (lectures plausibles) : depuis la verticale " + ", ".join(f"{x[0]:+.1f}" for x in lu)
      + "°, depuis le torse " + ", ".join(f"{x[1]:+.1f}" for x in lu)
      + f"° : {min(v[0] - x[0] for v, x in zip(vrai, lu)):.1f} à "
      f"{max(v[0] - x[0] for v, x in zip(vrai, lu)):.1f}° de moins que la vérité",
      all(1.0 < v[0] - x[0] < 2.5 for v, x in zip(vrai, lu)))
nc = re.findall(r"rotation non confirmée à l'arrêt : caméra \+([\d.]+)° depuis l'axe du torse", JOURNAL)
check(f"Ainsi lu, deux fois « non confirmée » (caméra +{', +'.join(nc)}° depuis le torse) : le port "
      f"aurait repris un carton tourné de plus de 6°", len(nc) == 2 and all(float(x) < 6.0 for x in nc))
avance = [r for r in fenetre(136.5, 137.3) if f_(r["port_tangage_deg"]) is not None]
check(f"En s'avançant au-dessus du plateau, les mains mesurées ont tourné de "
      f"{max(f_(r['port_tangage_deg']) for r in avance):.1f}° (ramenées à 137,5 s : "
      f"« mains dérivées de … et 2.3° »)",
      max(f_(r["port_tangage_deg"]) for r in avance) > 2.0 and "2.3° de leur pose figée" in JOURNAL)

section("5. Les redressements")
gestes = [float(x) for x in re.findall(r"les deux mains tournent de ([+-][\d.]+)° autour", JOURNAL)]
faits = re.findall(r"à ([+-][\d.]+)° de leur pose du début du port", JOURNAL)
check(f"Deux redressements ({', '.join(f'{g:+.1f}' for g in gestes[:2])}°), les mains à "
      f"{faits[-1] if faits else '?'}° de leur pose ; le troisième, {gestes[2] if len(gestes) > 2 else '?'}° "
      f"pour un carton à +4,7° : « redressement manqué »",
      len(gestes) == 3 and abs(sum(gestes[:2]) + 9.2) < 0.05 and abs(gestes[2] + 0.8) < 0.05
      and "redressement manqué (+4.7°" in JOURNAL)

section("6. La masse poussée : le cap dérive pendant l'insertion")
caps = []
for r, t, e in zip(CAPS["rot"], CAPS["t"], CAPS["etiquette"]):
    caps.append((str(e).split()[0], math.degrees(math.atan2(r[1, 2], r[0, 2])), float(t)))
derives = [caps[1][1] - caps[0][1], caps[4][1] - caps[3][1], caps[6][1] - caps[5][1]]
check("Le cap à l'observation, puis au contrôle : " + " ; ".join(
      f"{a[1]:.1f} → {b[1]:.1f}°" for a, b in ((caps[0], caps[1]), (caps[3], caps[4]),
                                                 (caps[5], caps[6])))
      + " : " + ", ".join(f"{d:+.1f}°" for d in derives) + " pendant l'insertion",
      all(-3.5 < d < -1.0 for d in derives))
attentes = JOURNAL.split("carton vert revu après l'arrêt")
insertion1 = attentes[1].split("POUSSÉ")[0].count("accostage (INSERTION) : attente de sécurité")
insertion2 = attentes[2].split("POUSSÉ")[0].count("accostage (INSERTION) : attente de sécurité")
check(f"La base arrêtée puis relancée par le gardien de proximité pendant l'insertion : {insertion1} "
      f"fois, puis {insertion2} fois ; la masse poussée de 2,7 cm, puis 1,0 cm et 4,4° ; « 2 "
      f"réalignement(s) déjà », calibration non faite",
      insertion1 >= 1 and insertion2 >= 5 and "2.7 cm et 0.1°" in JOURNAL
      and "1.0 cm et 4.4°" in JOURNAL and "calibration de charge non faite" in JOURNAL)
# Au contrôle : la base d'après l'œil (0,2 m devant le bassin), les mains
# environ 0,4 m devant elle, par rapport au centre de la masse observée.
c1 = math.radians(caps[1][1])
avant = np.array([math.cos(c1), math.sin(c1)])
droite = np.array([math.sin(c1), -math.cos(c1)])
base1 = CAPS["trans"][1][:2] - 0.2 * avant
masse = np.array([float(v) for v in re.search(r"vert vu en \(([\d.]+), ([\d.]+)",
                                              str(CAPS["etiquette"][0])).groups()])
decale = float((base1 + 0.4 * avant - masse) @ droite)
par_cap = 0.4 * math.sin(math.radians(caps[0][1] - caps[1][1]))
check(f"Première insertion : les mains finies {100 * decale:+.1f} cm à droite du centre de la "
      f"masse (dont {100 * par_cap:.1f} cm par la dérive de cap), sur 3,5 cm de jeu de chaque côté",
      0.8 < 100 * decale < 3.5 and 0.5 < 100 * par_cap < 1.0)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
