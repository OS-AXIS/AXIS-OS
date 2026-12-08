"""
Essai GPU du 8 décembre 2026, 13 h 25 (T1, --masse-carton 0.5, main après #52 ;
docs/validation_port_carton.md §25) : ce que montrent le relevé et le journal,
mesuré, et comparé à l'essai du 5 décembre 2026, 16 h 16.

Constat : calibration acceptée (coudes 1,090 et 1,137), pesée juste (4,7 N pour
4,91), prise propre, marge 3,35 ; après 25 s de port, le carton vu à +5,0°
depuis le torse (+3,0° depuis la verticale), redressement demandé, 0,1 s plus
tard l'alerte (+8°), confirmée à l'arrêt, port interrompu, carton gardé, 0 trié.
Mesuré (test/donnees/t1_port_20261208_1325.csv,
t1_journal_20261208_1325_extrait.txt ; pour 16 h 16 : t1_port_20261205_1616.csv,
t1_serrage_20261205_1616.csv) :
  1. le serrage : la calibration rend le poids juste, le serrage d'après le
     poids baisse : 7,1 et 7,2 N par main pour 4,7 N pesés (visé 6,9), contre
     7,6 et 7,8 pour 5,3 N à 16 h 16 ; au port, le juge voit 10,5 N par main
     (12,5 à 16 h 16 : le retour du carton vers le buste serre plus que l'OS ne
     le lit) ;
  2. le basculement en marchant, entre les paumes : 1,18°/s (0,32 à 16 h 16) ;
  3. pourquoi : la ligne des mains passe 1,05 cm du centre de gravité en
     profondeur (0,70 à 16 h 16), 8,8 cm au-dessus (8,2). Le frottement en
     rotation des paumes, 0,006 N·m par newton de serrage vrai (le robot simulé,
     calé sur ces essais), retient 0,063 N·m (0,075) : le couple du poids en
     prend 82 % (46 %) ; il reste peu contre la poussée des pas, et la marche
     était plus rapide (0,32 m/s de médiane, 0,27) ;
  4. serrer plus ? les poignets n'en ont pas la marge : au port, le tangage
     du poignet droit (couple estimé, biais de l'OS retiré) est à 0,74 N·m de
     son plafond (2,5 N·m) base arrêtée, et la marche l'y amène à 0,16 N·m.
"""
import csv
import math
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402

FAIL = 0
R = ReglagesPrise()
RACINE = Path(__file__).resolve().parents[1]
DONNEES = Path(__file__).resolve().parent / "donnees"
JOURNAL = (DONNEES / "t1_journal_20261208_1325_extrait.txt").read_text(encoding="utf-8")
POIDS_VRAI = 0.5 * 9.81
K_ROTATION = 0.006               # N·m par N de serrage vrai (robot simulé, contacts_t1)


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


ESSAIS = {"13 h 25": (charger("t1_port_20261208_1325.csv"), 109.5, 134.8),
          "16 h 16": (charger("t1_port_20261205_1616.csv", "t1_serrage_20261205_1616.csv"),
                      95.9, 130.45)}


def port(nom, main=None):
    lignes, t0, t1 = ESSAIS[nom]
    return [r for r in lignes if r["phase"] == "TENU" and t0 <= float(r["t_s"]) <= t1
            and (main is None or r["main"] == main)]


def marche(r):
    return (f_(r.get("bassin_vx_m_s")) or 0.0) > 0.1


def mediane(lignes, cle):
    return float(np.median([v for v in (cle(r) for r in lignes) if v is not None]))


def glissement(nom):
    """Pente (°/s) du carton entre les paumes (repère du torse, moins les mains),
    sur chaque marche continue de plus de 3 s, en médianes par seconde."""
    g = port(nom, "left")
    ts = np.array([float(r["t_s"]) for r in g])
    vu = np.array([f_(r["carton_tangage_ligne_deg"]) - math.degrees(f_(r["taille_tangage_rad"]))
                   - (f_(r["port_tangage_deg"]) or 0.0) for r in g])
    m = np.array([marche(r) for r in g])
    pentes, debut = [], None
    for i in range(len(ts) + 1):
        en = i < len(ts) and m[i]
        if en and debut is None:
            debut = i
        if not en and debut is not None:
            if ts[i - 1] - ts[debut] >= 3.0:
                tt, vv = ts[debut:i], vu[debut:i]
                mt, mv = [], []
                for b in np.arange(tt[0], tt[-1], 1.0):
                    k = (tt >= b) & (tt < b + 1.0)
                    if k.sum() > 3:
                        mt.append(b + 0.5)
                        mv.append(float(np.median(vv[k])))
                if len(mt) >= 3:
                    pentes.append(float(np.polyfit(mt, mv, 1)[0]))
            debut = None
    return pentes


def ligne_des_mains(nom):
    """Le milieu des deux contacts par rapport au centre du carton (en profondeur,
    en hauteur, m), médiane du port."""
    par_t = {}
    for r in port(nom):
        par_t.setdefault(r["t_s"], {})[r["main"]] = r
    deux = [d for d in par_t.values() if len(d) == 2]
    return (-float(np.median([(f_(d["left"]["contact_rel_x_m"]) + f_(d["right"]["contact_rel_x_m"]))
                               / 2.0 for d in deux])),
            float(np.median([(f_(d["left"]["contact_rel_z_m"]) + f_(d["right"]["contact_rel_z_m"]))
                             / 2.0 for d in deux])))


section("1. Le serrage : le poids juste, le serrage d'après lui plus bas")
cal = re.search(r"coude gauche ([\d.]+) .*?coude droit ([\d.]+)", JOURNAL)
pese = re.search(r"\[  106\.7s\] poids du carton : ([\d.]+) N", JOURNAL)
serre = re.search(r"serrage d'après le poids : G ([\d.]+) N, D ([\d.]+) N par main pour "
                  r"([\d.]+) N de poids \(requis ([\d.]+), visé ([\d.]+)\)", JOURNAL)
check(f"Calibration acceptée (coudes {cal and cal.group(1)} et {cal and cal.group(2)}, dans "
      f"[{R.gain_coude_min:g} ; {R.gain_coude_max:g}]), le carton pesé {pese and pese.group(1)} N pour "
      f"{POIDS_VRAI:.2f}", cal and all(R.gain_coude_min <= float(g) <= R.gain_coude_max
                                       for g in cal.groups())
      and pese and abs(float(pese.group(1)) - POIDS_VRAI) < 0.25)
check(f"Serrage d'après le poids : G {serre and serre.group(1)}, D {serre and serre.group(2)} N par main "
      f"(requis {serre and serre.group(4)}, visé {serre and serre.group(5)} : facteur "
      f"{R.securite_serrage:g}, μ {R.frottement_serrage:g}) ; à 16 h 16, 7,6 et 7,8 N pour 5,3 N, "
      f"le poids surestimé", serre and abs(float(serre.group(4)) - R.securite_serrage
                                          * float(serre.group(3)) / (2 * R.frottement_serrage)) < 0.1)
vrais = {n: mediane([r for r in port(n) if marche(r)], lambda r: f_(r["force_juge_n"]))
         for n in ESSAIS}
lus = {n: mediane([r for r in port(n) if marche(r)], lambda r: f_(r["force_normale_n"]))
       for n in ESSAIS}
check(f"En marchant, le juge voit {vrais['13 h 25']:.1f} N par main ({vrais['16 h 16']:.1f} à "
      f"16 h 16) ; l'OS en lit {lus['13 h 25']:.1f} ({lus['16 h 16']:.1f})",
      9.5 < vrais["13 h 25"] < 11.0 and 12.0 < vrais["16 h 16"] < 13.5
      and vrais["13 h 25"] < vrais["16 h 16"] and lus["13 h 25"] < lus["16 h 16"])

section("2. Le basculement en marchant, entre les paumes")
p13, p16 = glissement("13 h 25"), glissement("16 h 16")
check(f"13 h 25 : {', '.join(f'{p:+.2f}' for p in p13)}°/s ; 16 h 16 : "
      f"{', '.join(f'{p:+.2f}' for p in p16)}°/s ({max(p13) / np.mean(p16):.1f} fois plus vite)",
      len(p13) == 1 and 1.0 < p13[0] < 1.4 and len(p16) == 2 and all(0.25 < p < 0.4 for p in p16))

section("3. Pourquoi : ce qu'il reste du frottement contre la poussée des pas")
geo = {n: ligne_des_mains(n) for n in ESSAIS}
part = {n: POIDS_VRAI * geo[n][0] / (K_ROTATION * vrais[n]) for n in ESSAIS}
v13 = mediane([r for r in port("13 h 25") if marche(r)], lambda r: f_(r["bassin_vx_m_s"]))
v16 = mediane([r for r in port("16 h 16") if marche(r)], lambda r: f_(r["bassin_vx_m_s"]))
check(f"La ligne des mains à {100 * geo['13 h 25'][0]:.2f} cm du centre de gravité en profondeur, "
      f"{100 * geo['13 h 25'][1]:.1f} cm au-dessus (16 h 16 : {100 * geo['16 h 16'][0]:.2f} et "
      f"{100 * geo['16 h 16'][1]:.1f}) : le carton y penche d'équilibre de "
      f"{math.degrees(math.atan2(*geo['13 h 25'])):.1f}° ({math.degrees(math.atan2(*geo['16 h 16'])):.1f}°)",
      0.9 < 100 * geo["13 h 25"][0] < 1.2 and 0.5 < 100 * geo["16 h 16"][0] < 0.9)
check(f"Le frottement en rotation ({K_ROTATION} N·m par N vrai) retient "
      f"{K_ROTATION * vrais['13 h 25']:.3f} N·m ({K_ROTATION * vrais['16 h 16']:.3f}) ; le couple du "
      f"poids en prend {100 * part['13 h 25']:.0f} % ({100 * part['16 h 16']:.0f} %) ; la marche, "
      f"{v13:.2f} m/s de médiane ({v16:.2f})",
      part["13 h 25"] > 0.75 and part["16 h 16"] < 0.55 and v13 > v16)

section("4. Serrer plus ? La marge des poignets au port")
urdf = (RACINE / "axis_os/hal/drivers/unitree_g1/urdf/g1_29dof_rev_1_0.urdf").read_text()
effort = float(re.search(r'<joint name="right_wrist_pitch_joint".*?effort="([\d.]+)"', urdf,
                         re.S).group(1))
plafond = min(R.effort_max_nm, R.part_couple_garde * effort)
biais = float(re.search(r"'right_wrist_pitch_joint': (-?[\d.]+)", JOURNAL).group(1))
droite = [r for r in charger("t1_port_20261208_1325.csv") if r["main"] == "right"
          and r["phase"] == "TENU"]
arret = [f_(r["couple_wrist_pitch_nm"]) - biais for r in droite if 113.0 <= float(r["t_s"]) <= 129.0]
en_marche = [f_(r["couple_wrist_pitch_nm"]) - biais for r in droite
             if 131.0 <= float(r["t_s"]) <= 134.8 and marche(r)]
check(f"Tangage du poignet droit, biais de l'OS retiré ({biais:+.2f}) : {np.median(arret):+.2f} N·m "
      f"base arrêtée, à {plafond - abs(np.median(arret)):.2f} N·m de son plafond ({plafond:g} : "
      f"{R.part_couple_garde:g} × {effort:g}) ; en marchant jusqu'à {min(en_marche):+.2f}, à "
      f"{plafond - max(abs(v) for v in en_marche):.2f} N·m",
      plafond - abs(np.median(arret)) < 1.0 and plafond - max(abs(v) for v in en_marche) < 0.3)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
