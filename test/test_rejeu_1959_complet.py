"""
Rejeu complet de l'essai GPU du 4 décembre 2026, 19 h 59 (T1, --masse-carton
0.5, main après #49 ; docs/validation_port_carton.md §22), par chaque étape
réelle : la calibration de charge sur la masse de référence verte, puis le
carton bleu de 0,5 kg pris entre les deux rouges, porté jusqu'au poste C (la
règle du superviseur : « les colis bleus vont maintenant au poste C ») et
déposé.

Le robot simulé dans la scène T1, la VRAIE chaîne de perception de l'app sur
la caméra de tête rendue (camera_tete_t1.ChaineT1), le bruit des couples du
banc (graine 3) et la calibration des couples du démarrage. Comme à 19 h 59 :
  - le robot, immobile à la pose d'attente, de travers : cap de 87° pour un cap
    de prise de 90° (86,2 à 87,5° à l'essai) ;
  - au levage, au ramené et au port du carton bleu, la caméra de tête rend les
    lectures de l'essai (test/donnees/t1_port_20261204_1959.csv), depuis l'axe
    du torse et depuis la verticale, la dernière (+6,2° et +4,0°, celle qui
    interrompait le port) gardée jusqu'au poste C.
  0. la calibration des couples du démarrage ;
  1. la calibration de charge : la pose de prise comptée sur le cap mesuré, la
     masse revue de près avant de fermer, levée, pesée, gains des coudes dans
     [0,85 ; 1,15], reposée ;
  2. le carton bleu : même arrêt de travers, revu de près, pris, pesé, marge
     jugée base arrêtée ;
  3. le port jusqu'au poste C, les lectures de 19 h 59 : jamais interrompu ;
  4. le dépôt au poste C : posé sur le plateau, mains ouvertes, jamais tombé.
"""
import contextlib
import csv
import io
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plancher_port  # noqa: E402
plancher_port.retirer()  # le plancher du port n'est pas l'objet de ce test (test_port_tenable)

from axis_os.apps.tri_colis import scene_demo as sd  # noqa: E402
from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices  # noqa: E402
from axis_os.hal.drivers.isaac_sim.bruit_couples import BruitCouples  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Postures, posture_bras  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
R = ReglagesPrise()
CAP_ARRET = sd.CAP_PRISE - math.radians(3.0)        # 87° : le robot immobile de travers
PLATEAUX = [(t.xmin, t.xmax, t.ymin, t.ymax, sd.PLATEAU)
            for t in (sd.TABLE_PRISE, *sd.TABLES_DEPOSE.values())]
DONNEES = Path(__file__).resolve().parent / "donnees" / "t1_port_20261204_1959.csv"


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def f_(v):
    return float(v) if v not in ("", None) else None


# Les lectures de la caméra de 19 h 59, par phase. Au levage, BRUTES : depuis l'axe du
# torse (la lecture, plus sa référence -0,83°), depuis la verticale (la même, plus le
# tangage du torse depuis la verticale : bassin et taille) ; l'OS y prend sa référence.
# Au ramené et au port, comptées DEPUIS LA PRISE comme à l'essai (sa référence retirée) :
# rendues plus la référence que l'OS vient de prendre, l'OS relit celles de l'essai.
LUES = {"LEVAGE": [], "RAMENER": [], "TENU": []}
LIGNES = list(csv.DictReader(open(DONNEES)))


def torse(row):
    return f_(row["bassin_tangage_deg"]) + math.degrees(f_(row["taille_tangage_rad"]))


REF = [row for row in LIGNES if row["phase"] == "LEVAGE" and f_(row["rotation_vue_deg"]) is not None][:5]
T0 = sorted(torse(row) for row in REF)[len(REF) // 2]
for row in LIGNES:
    v = f_(row["rotation_vue_deg"])
    if row["phase"] not in LUES or v is None:
        continue
    if row["phase"] == "LEVAGE":
        brute = v + f_(row["rotation_vue_ref_deg"])
        LUES["LEVAGE"].append((float(row["t_s"]), brute, brute + torse(row)))
    else:
        LUES[row["phase"]].append((float(row["t_s"]), v, v + torse(row) - T0))
for ph in LUES:
    t0 = LUES[ph][0][0]
    LUES[ph] = [(t - t0, a, b) for t, a, b in LUES[ph]]

t = [0.0]
zc = sd.PLATEAU + sd.HAUTEUR_CARTON / 2
rouges = [SimulatedObject("carton rouge", (x, sd.Y_CARTON, zc), masse_kg=0.5, lacet=math.pi / 2)
          for x in (3.60, 4.40)]
masse_ref = SimulatedObject("masse vert", (4.00, sd.Y_CARTON, zc), masse_kg=0.5, lacet=math.pi / 2)
bleu = SimulatedObject("carton bleu", (4.00, sd.Y_CARTON, zc), masse_kg=0.5, lacet=math.pi / 2)
with contextlib.redirect_stdout(io.StringIO()):
    r = SimulatedRobot(objects=[masse_ref, *rouges], horloge=lambda: t[0], contact_main_m=0.11,
                       poignets_29dof=True, carte=sd.carte(), plateaux=PLATEAUX,
                       start=(sd.POSTES["prise"].x, sd.POSTES["prise"].y, sd.CAP_PRISE))
    r.start(fil=False)
r.bruit_couples = BruitCouples(len(r._BRAS) + len(r._poignets), graine=3)
m = r.manipulation
journal, journal_manip = [], []
m._journal = journal_manip.append
chaine = CT.ChaineT1(r, echelle=0.5)
f = FacadeServices(r.navigation, r.locomotion, m, chaine.percep,
                   r._pose2d, r.clock, cap_prise=sd.CAP_PRISE, journal=journal.append,
                   cfg=ConfigFacade(requete="{couleur}", position_face_avant=False),
                   postes_depose=sd.postes_depose())
# Le robot immobile à la pose d'attente, de travers comme à l'essai : au début de
# chaque observation, son cap passe à 87°.
debut_observation = f._debut_observation


def de_travers():
    r.heading = CAP_ARRET
    debut_observation()


f._debut_observation = de_travers
etats, lectures, arrets_port = [], [], []
rejeu = {"actif": False, "phase": None, "t0": 0.0}


def lire(colonne):
    """La lecture de 19 h 59 pour la phase et l'instant du rejeu (la dernière de sa
    phase au-delà) ; None hors du levage, du ramené et du port."""
    if not rejeu["actif"] or m.etat.name not in LUES:
        return None
    if m.etat.name != rejeu["phase"]:
        rejeu["phase"], rejeu["t0"] = m.etat.name, t[0]
    lus = LUES[m.etat.name]
    dt = t[0] - rejeu["t0"]
    v = next((x for x in reversed(lus) if x[0] <= dt + 1e-9), lus[0])
    if m.etat.name == "LEVAGE":
        return v[colonne]
    ref = m.rotation_vue_ref if colonne == 1 else m.rotation_vue_verticale_ref
    return v[colonne] + (ref or 0.0)


m.mesures.rotation = lambda: lire(1)
m.mesures.rotation_verticale = lambda: lire(2)


def pas(n=1):
    with contextlib.redirect_stdout(io.StringIO()):
        for _ in range(n):
            t[0] += r._dt
            r.pas()
            f.tick()
            etats.append(m.etat.name)
            if rejeu["actif"] and m.rotation_vue is not None:
                lectures.append((m.etat.name, m.rotation_vue, m.rotation_vue_verticale))
            if m.etat is Etat.TENU and m.penche:
                arrets_port.append(t[0])


def jusqua(fini, duree):
    t0 = t[0]
    while not fini() and t[0] - t0 < duree:
        pas()
    return fini()


def navigue(duree=240.0):
    jusqua(lambda: f.navigation() in ("ARRIVE", "ECHEC"), duree)
    return f.navigation()


def ligne(j, debut):
    return next((x for x in j if debut in x), "")


pas(20)
section("0. La calibration des couples du démarrage, comme au banc")
P = Postures()
for nom, cible in [("port", posture_bras(P.roulis_ouvert, P.tangage_port, P.coude)),
                   ("ouverte", posture_bras(P.roulis_presaisie, P.tangage_port, P.coude)),
                   ("basse", posture_bras(0.25, -0.15, 0.50)),
                   ("haute", posture_bras(0.25, -0.70, 0.20)),
                   ("port", posture_bras(P.roulis_ouvert, P.tangage_port, P.coude))]:
    reste = 1.0
    while reste > 1e-6:
        reste = 0.0
        for j, v in cible.items():
            e = v - r.adapter.pose_bras.get(j, v)
            r.adapter.pose_bras[j] = r.adapter.pose_bras.get(j, v) + max(-0.02, min(0.02, e))
            reste = max(reste, abs(e))
        pas()
    pas(round(0.6 / r._dt))
    for _ in range(round(0.4 / r._dt)):
        m.echantillon_calibration_couples(nom)
        pas()
bilan_couples = m.terminer_calibration_couples()
m.resynchroniser()
pas(20)
check("Biais des couples retrouvés", "résidu max" in bilan_couples, bilan_couples.splitlines()[0])

section("1. La calibration de charge, la masse de 0,5 kg, robot arrêté de travers")
vus = f.chercher("vert")
ok, raison = f.accoster(vus[0]) if vus else (False, "masse pas vue")
nav = navigue() if ok else raison
cap_prise_masse = f._insertion.cap if f._insertion is not None else None
ok, raison = f.calibrer_charge(f._observe, 0.5) if nav == "ARRIVE" else (False, nav)
jusqua(lambda: m.etat in (Etat.LIBRE, Etat.ECHEC) and m._calibration_en_cours is None, 90.0)
gains = (m.calibration_charge or {}).get("gains_couples", {})
check(f"Pose de prise comptée sur le cap mesuré ({math.degrees(cap_prise_masse or 0):.1f}°), masse "
      f"revue de près avant de fermer, levée, pesée, reposée : gains des coudes "
      + ", ".join(f"{j.split('_')[0]} {k:.3f}" for j, k in sorted(gains.items()))
      + " (dans [0,85 ; 1,15])",
      ok and cap_prise_masse is not None and abs(cap_prise_masse - CAP_ARRET) < 0.01
      and len(gains) == 2 and all(0.85 <= k <= 1.15 for k in gains.values())
      and m.etat is Etat.LIBRE and ligne(journal, "carton vert revu à la pose de prise, avant de "
                                                  "fermer") != "",
      f"{raison} {m.raison} {journal[-4:]}")
r.objects.remove(masse_ref)                      # l'opérateur la retire…
r.objects.append(bleu)                           # … le carton bleu à sa place (x = 4,00)

section("2. La prise du carton bleu de 0,5 kg, entre les deux rouges")
f.reinitialiser_manipulation()
jusqua(lambda: m.etat is Etat.LIBRE, 10.0)
ok, raison = f.aller_au_poste("prise")
nav = navigue() if ok else raison
vus = f.chercher("bleu")
ok, raison = f.accoster(vus[0]) if vus else (False, f"carton pas vu : {f.detections_vues('bleu')}")
nav = navigue() if ok else raison
rejeu["actif"] = True
ok, raison = f.prendre(f._observe) if nav == "ARRIVE" else (False, nav)
jusqua(lambda: m.etat is Etat.ECHEC or (m.etat is Etat.TENU and m.port_pret), 60.0)
pese = m.poids_carton
check(f"Pose de prise sur le cap mesuré ({math.degrees(f._insertion.cap) if f._insertion else 0:.1f}°), "
      f"revu de près avant de fermer, pris, pesé {pese or 0:.2f} N pour {9.81 * 0.5:.2f}",
      ok and m.etat is Etat.TENU and m.port_pret and pese is not None
      and abs(pese / (9.81 * 0.5) - 1) < 0.1 and ligne(journal, "carton bleu revu à la pose de prise"),
      f"{raison} {m.etat} {m.raison} {pese} {journal[-4:]}")
juge = ligne(journal_manip, "jugée base arrêtée, avant le premier pas")
check(f"Marge jugée base arrêtée avant le premier pas : « {juge[:100]}… »",
      juge != "" and (m.marge_frottement or 0) >= R.securite_serrage, str(journal_manip[-5:]))

section("3. Le port jusqu'au poste C, la caméra rejouant 19 h 59")
ok, raison = f.aller_au_poste("C")
nav = navigue(300.0) if ok else raison
port = [x for x in lectures if x[0] == "TENU"]
pire_t = max((abs(v) for _, v, _ in port), default=0.0)
pire_v = max((abs(w) for _, _, w in port if w is not None), default=0.0)
check(f"Porté jusqu'au poste C ({nav}), la vue jusqu'à {pire_t:.1f}° depuis l'axe du torse et "
      f"{pire_v:.1f}° depuis la verticale (l'essai : interrompu à +6,2°) : jamais interrompu",
      nav == "ARRIVE" and m.etat is Etat.TENU and not m.a_reposer and r.held is bleu
      and pire_t >= R.rotation_vue_max_deg and pire_v < R.rotation_vue_max_deg
      and not ligne(journal_manip, "transport interrompu"), f"{nav} {m.etat} {m.raison}")

section("4. Le dépôt au poste C")
ok, raison = f.poser()
jusqua(lambda: m.etat in (Etat.LIBRE, Etat.ECHEC), 40.0)
c = sd.TABLES_DEPOSE["C"]
x, y, z = bleu.position
check(f"Posé sur le plateau du poste C ({x:.2f}, {y:.2f}, {z:.2f}), mains ouvertes, jamais tombé",
      ok and m.etat is Etat.LIBRE and r.held is None and c.xmin < x < c.xmax
      and c.ymin < y < c.ymax and abs(z - zc) < 0.02 and not r.chutes,
      f"{raison} {m.etat} {m.raison} {bleu.position} {r.chutes}")
check("Aucune consigne refusée par le garde-fou, aucune erreur de service",
      not r.errors, str(r.errors[:3]))

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
