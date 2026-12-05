"""
Le port du carton rouge à l'essai GPU du 5 décembre 2026, 10 h 40 (T1,
--masse-carton 0.5, main après #50 ; docs/validation_port_carton.md §23) :
ce que montrent le relevé, le journal et les images, mesuré.

Constat : carton rouge pris (marge 3,00 jugée base arrêtée), port lancé vers le
poste A ; 16 s plus tard, alerte de rotation, confirmée à l'arrêt (caméra
+6,0° depuis le torse, +6,8° depuis la verticale), repose impossible à 3,7 m
de la table, arrêt propre. Le journal disait le carton « tourné de -21° » :
lu comme un lacet entre les paumes dans les virages.
Mesuré (test/donnees/t1_port_20261205_1040.csv, t1_caps_20261205_1040.npz,
t1_journal_20261205_1040_port.txt) :
  1. pas de lacet entre les paumes : le lacet du carton par rapport au bassin
     ne varie que de -74,7° à -73,5° de bout en bout (±2,3° au pas),
     la paire de mains de 1,0° au plus ; le « tourné de » du journal est son
     lacet dans le MONDE
     (le banc, cartons_reels : la position dans le repère du bassin, le lacet
     monde) : le robot a tourné de -29° (cap 76,7° à la prise, 47,7° à
     l'arrêt), le carton avec lui (+2,0° → -25,6°, le journal : +1,2° et
     -25°) ;
  2. un basculement autour de la ligne des mains, par rapport au torse : -3,8°
     en entrant au port (le levage l'avait penché), +0,7° après 14 s de
     marche (+0,31°/s), +4,4° à 123,3 s, le robot ralentissant puis
     s'arrêtant, +6,2° au bout ; à l'arrêt, il ne revient pas (de +4,4° à
     +5,5° en 2,8 s) : le frottement en rotation des contacts le retient
     contre son poids, au moins 0,031 N·m (0,5 kg, la ligne des mains 8,8 cm
     au-dessus de son centre, penché de 4,2° de son équilibre) ; les mains,
     elles, n'ont tourné que de 1,4° au plus autour de cette ligne : il glisse
     entre les paumes ;
  3. la prise de travers : le robot, à la pose d'attente puis à la pose de
     prise, avait un cap de 86,8°, 83,4°, puis 79,6° et 76,7° pour un carton
     à 90,0–90,4° : #50 comptait chaque pose sur le cap mesuré, qui dérivait
     d'une pose à l'autre (-3° à chaque déplacement), sans jamais revenir au
     carton : pris de travers de 13,7°, les contacts en diagonale.
"""
import csv
import math
import re
import statistics as st
import sys
from pathlib import Path

import numpy as np

FAIL = 0
D = Path(__file__).resolve().parent / "donnees"
L = [r for r in csv.DictReader(open(D / "t1_port_20261205_1040.csv"))]
CAPS = np.load(D / "t1_caps_20261205_1040.npz", allow_pickle=False)
JOURNAL = (D / "t1_journal_20261205_1040_port.txt").read_text(encoding="utf-8").splitlines()


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def f(v):
    return float(v) if v not in ("", None) else None


GAUCHE = [r for r in L if r["main"] == "left" and f(r["bassin_tangage_deg"]) is not None
          and f(r["carton_tangage_ligne_deg"]) is not None]
PORT = [r for r in GAUCHE if r["phase"] == "TENU"]


def cap_image(i):
    """Cap du robot (degrés) à l'image n° i : l'axe optique de la caméra de tête."""
    rot = CAPS["rot"][i]
    return math.degrees(math.atan2(float(rot[1, 2]), float(rot[0, 2])))


section("1. Pas de lacet entre les paumes : le « -21° » est un lacet monde")
lacets = [f(r["carton_lacet_deg"]) for r in PORT]
mains = [abs(f(r["port_lacet_deg"])) for r in PORT if f(r["port_lacet_deg"]) is not None]
check(f"Lacet du carton par rapport au bassin : {lacets[0]:+.1f}° en entrant au port, "
      f"{lacets[-1]:+.1f}° à l'arrêt ({lacets[-1] - lacets[0]:+.1f}° de bout en bout, "
      f"±{(max(lacets) - min(lacets)) / 2:.1f}° au pas) ; lacet de la paire de mains : "
      f"{max(mains):.1f}° au plus", abs(lacets[-1] - lacets[0]) < 2.0
      and max(lacets) - min(lacets) < 6.0 and max(mains) < 1.5)
cap_prise = cap_image(5)
tenu = next(r for r in PORT)
monde_tenu = cap_prise + f(tenu["carton_lacet_deg"])
juge = next(l for l in JOURNAL if "lacet réel du carton" in l)
check(f"À la prise : cap du robot {cap_prise:.1f}° (image de contrôle n° 5), le carton à "
      f"{f(tenu['carton_lacet_deg']):+.1f}° de lui : {monde_tenu:+.1f}° dans le monde ; le juge : "
      f"« {juge.split('tenu ')[-1]} »",
      abs(monde_tenu - 1.2) < 1.5 and "tenu +1.2°" in juge)
# Vers 124 s, le robot arrêté en (7,30 ; 3,50) (SÉCURITÉ arrêt, 123,4 s) : le carton rouge de
# x = 3,60 (immobile, en (3,60 ; 2,10)) vu dans son repère, d'où son cap.
arret = next(l for l in JOURNAL if "SÉCURITÉ arrêt" in l)
rx, ry = (float(v) for v in re.search(r"robot en \(([-\d.]+), ([-\d.]+)\)", arret).groups())
l124 = next(l for l in JOURNAL if "[  124.5s]" in l)
rel = re.search(r"rouge réel \(([-\d.]+), ([-\d.]+), [-\d.]+\) tourné de -?0°", l124)
tenu_monde = float(re.search(r"rouge réel \([-\d.]+, [-\d.]+, [-\d.]+\) tourné de (-\d+)°, bleu",
                             l124).group(1))
xr, yr = float(rel.group(1)), float(rel.group(2))
cap_124 = math.degrees(math.atan2(2.10 - ry, 3.60 - rx) - math.atan2(yr, xr)) % 360.0
r124 = min(PORT, key=lambda r: abs(float(r["t_s"]) - 124.5))
monde_124 = cap_124 + f(r124["carton_lacet_deg"])
check(f"Vers 124 s : cap du robot {cap_124:.1f}° (le carton de x = 3,60 vu en ({xr:.2f} ; "
      f"{yr:.2f}) de lui, robot en ({rx:.2f} ; {ry:.2f})), le carton tenu à "
      f"{f(r124['carton_lacet_deg']):+.1f}° de lui : {monde_124:+.1f}° dans le monde ; le journal : "
      f"« tourné de {tenu_monde:.0f}° » — un lacet MONDE",
      abs(monde_124 - tenu_monde) < 2.0 and 40.0 < cap_124 < 55.0)
check(f"Le robot a tourné de {cap_124 - cap_prise:+.1f}°, le carton avec lui "
      f"({tenu_monde - 1.2:+.1f}° dans le monde) : il n'a pas tourné entre les paumes",
      abs((tenu_monde - 1.2) - (cap_124 - cap_prise)) < 4.0)

section("2. Le vrai glissement : un basculement autour de la ligne des mains")


def torse(r):
    return f(r["bassin_tangage_deg"]) + math.degrees(f(r["taille_tangage_rad"]))


def verticale(r):
    return f(r["carton_tangage_ligne_deg"]) + f(r["bassin_tangage_deg"])


REF = [r for r in GAUCHE if r["phase"] == "LEVAGE" and f(r["rotation_vue_deg"]) is not None][:5]
T0, V0 = st.median(torse(r) for r in REF), st.median(verticale(r) for r in REF)


def vs_torse(r):
    """Le carton par rapport au torse, depuis la prise (vérité, degrés, dessus vers l'avant +)."""
    return (verticale(r) - V0) - (torse(r) - T0)


def a(t):
    return min(PORT, key=lambda r: abs(float(r["t_s"]) - t))


debut, marche, fin = vs_torse(PORT[0]), vs_torse(a(121.0)), vs_torse(PORT[-1])
check(f"Par rapport au torse (vérité) : {debut:+.1f}° en entrant au port, {marche:+.1f}° après "
      f"14 s de marche ({(marche - debut) / (121.0 - float(PORT[0]['t_s'])):+.2f}°/s), "
      f"{vs_torse(a(123.3)):+.1f}° à 123,3 s (le robot ralentit, puis s'arrête), {fin:+.1f}° au bout",
      debut < -3.0 and 3.0 < marche - debut < 6.0 and fin > 5.5)
vues = [(float(r["t_s"]), f(r["rotation_vue_deg"]), f(r["rotation_vue_verticale_deg"]))
        for r in PORT if f(r["rotation_vue_deg"]) is not None]
fin_vue = [v for t, v, _ in vues if t > 129.0]
check(f"La caméra le voyait : {vues[0][1]:+.1f}° en entrant au port, {st.median(fin_vue):+.1f}° "
      f"depuis le torse à la fin (vérité {fin:+.1f}°)", abs(vues[0][1] - debut) < 1.0
      and abs(st.median(fin_vue) - fin) < 1.0)
arretes = [vs_torse(r) for r in PORT if 123.3 <= float(r["t_s"]) <= 126.1]
check(f"À l'arrêt (123,3 à 126,1 s), il ne revient pas : de {min(arretes):+.1f}° à "
      f"{max(arretes):+.1f}°", max(arretes) - min(arretes) < 1.5 and min(arretes) > 4.0)
# Le couple que le frottement retient à l'arrêt : le poids, la ligne des mains au-dessus du centre
# (les contacts réels), le carton penché de son équilibre (atan(e / d), e la profondeur du centre).
zs = [f(r["contact_rel_z_m"]) for r in L if r["phase"] == "TENU" and f(r["contact_rel_z_m"]) is not None
      and 123.3 <= float(r["t_s"]) <= 126.1]
d = st.median(zs)
e = 0.003                                         # « +0.3 cm du centre de gravité en profondeur »
v_arret = st.median(verticale(r) - V0 for r in PORT if 123.3 <= float(r["t_s"]) <= 126.1)
couple = 0.5 * 9.81 * d * math.sin(math.radians(v_arret) - math.atan2(e, d))
check(f"Retenu contre son poids : la ligne des mains {100 * d:.1f} cm au-dessus du centre (contacts "
      f"réels), le carton à {v_arret:+.1f}° de la verticale, {v_arret - math.degrees(math.atan2(e, d)):+.1f}° "
      f"de son équilibre : {couple:.3f} N·m au moins de frottement en rotation (deux contacts presque "
      f"ponctuels)", 0.075 < d < 0.09 and couple > 0.03)
pas_mains = [abs(f(r["port_tangage_deg"])) for r in PORT if f(r["port_tangage_deg"]) is not None]
check(f"Les mains, elles, n'ont tourné que de {max(pas_mains):.1f}° autour de leur ligne (mesurées) : "
      f"le carton glisse entre les paumes", max(pas_mains) < 1.6)

section("3. La prise de travers : le cap dérivait d'une pose à l'autre")
caps = [cap_image(i) for i in range(len(CAPS["t"]))]
etiq = [str(x) for x in CAPS["etiquette"]]
lacets_carton = [float(re.search(r"lacet ([-+\d.]+)°", x).group(1)) for x in etiq]
rouges = [(round(caps[i], 1), etiq[i].split()[0]) for i in range(2, 6)]
check("Le carton rouge : cap du robot " + ", ".join(f"{c}° ({p.lower()})" for c, p in rouges)
      + f" ; le carton à {min(lacets_carton[2:]):.1f}–{max(lacets_carton[2:]):.1f}°",
      [c for c, _ in rouges] == sorted([c for c, _ in rouges], reverse=True)
      and caps[2] - caps[5] > 9.0)
check(f"Pris de travers de {lacets_carton[5] - caps[5]:.1f}° (le relevé : carton à "
      f"{f(PORT[0]['carton_lacet_deg']):+.1f}° du bassin pour -90 de face)",
      lacets_carton[5] - caps[5] > 12.0 and abs(-90.0 - f(PORT[0]["carton_lacet_deg"])) > 12.0)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
