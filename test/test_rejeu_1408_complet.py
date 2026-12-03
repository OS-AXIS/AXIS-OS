"""
Rejeu complet de l'essai GPU du 3 décembre 2026, 14 h 08 (T1, --masse-carton 0.5 ;
docs/validation_port_carton.md §20.4) : la calibration de charge, puis le carton
rouge de 0,5 kg pris, pesé, porté (marge jugée base arrêtée) et déposé au poste A.

Le robot simulé léger, dans la scène T1 (carte du site, table de prise, postes
de dépose, plateaux à 0,80 m), avec ce que l'essai a mesuré et ce qui l'a
arrêté :
  - la masse de référence (0,5 kg, désormais) à l'emplacement x = 4,00, le
    carton rouge de 0,5 kg à x = 4,40, le robot au poste de prise ;
  - le bruit, le biais et le gain des couples du robot du banc (graine 3 :
    isaac_g1_graine3, celui de l'essai), les biais retrouvés comme au banc
    par la calibration des couples du démarrage (ses quatre postures) ;
  - la caméra de tête qui lit le carton posé à +2,55° (l'axe du bassin
    penché pris pour la verticale à 14 h 08) : la référence prise au levage
    l'efface ;
  - la caméra de profondeur rendue (le dessus du carton, pour l'observation
    et le contrôle avant de fermer).
  1. la calibration de charge : masse revue avant de fermer, levée, pesée,
     gains des coudes au profil, reposée ;
  2. la prise : pré-saisie ajustée, carton revu avant de fermer, levé, pesé
     décollé, jamais reposé pour sa rotation (la vue décalée de 2,55°) ;
  3. le port : marge jugée base arrêtée, au moins 2, avant le premier pas ;
     aucun transport interrompu ;
  4. le dépôt au poste A : accosté, posé sur le plateau, mains ouvertes, le
     carton sur le plateau, jamais tombé.
Le robot simulé y portait pour la première fois un carton en virant (vers le
poste A, le cap passe de 90 à 34°) : son carton tenu gardait le lacet du monde
et tournait entre les paumes jusqu'à leur échapper (69,6 s) ; il tourne
désormais avec le robot, comme un carton serré. Ce qu'il ne rend pas (la
poussée d'une main à l'insertion, le bassin qui tangue au pas) est jugé à
part : test_carton_pousse, test_rotation_vue_depuis_prise (§20.2, §20.4).
"""
import contextlib
import io
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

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
DECALAGE_VUE = 2.55            # la vue de 14 h 08, carton posé (repère du bassin penché)
PLATEAUX = [(t.xmin, t.xmax, t.ymin, t.ymax, sd.PLATEAU)
            for t in (sd.TABLE_PRISE, *sd.TABLES_DEPOSE.values())]


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


t = [0.0]
zc = sd.PLATEAU + sd.HAUTEUR_CARTON / 2
# Posés comme au banc : leur largeur (24 cm) le long de x, la ligne des mains
# du robot face à +y (lacet 0 : la largeur le long de y, ce que la caméra rendue
# verrait tourné d'un quart de tour).
masse_ref = SimulatedObject("masse vert", (4.00, sd.Y_CARTON, zc), masse_kg=0.5, lacet=math.pi / 2)
carton = SimulatedObject("carton rouge", (4.40, sd.Y_CARTON, zc), masse_kg=0.5, lacet=math.pi / 2)
with contextlib.redirect_stdout(io.StringIO()):
    r = SimulatedRobot(objects=[masse_ref, carton], horloge=lambda: t[0], contact_main_m=0.11,
                       poignets_29dof=True, carte=sd.carte(), plateaux=PLATEAUX,
                       start=(sd.POSTES["prise"].x, sd.POSTES["prise"].y, sd.CAP_PRISE))
    r.start(fil=False)
r.bruit_couples = BruitCouples(len(r._BRAS) + len(r._poignets), graine=3)
m = r.manipulation
vue_robot = m.mesures.rotation
m.mesures.rotation = lambda: None if (v := vue_robot()) is None else v + DECALAGE_VUE
journal, journal_manip = [], []
m._journal = journal_manip.append
f = FacadeServices(r.navigation, r.locomotion, m, CT.PerceptionProfondeur(r, PLATEAUX),
                   r._pose2d, r.clock, cap_prise=sd.CAP_PRISE, journal=journal.append,
                   cfg=ConfigFacade(requete="{couleur}", position_face_avant=False),
                   postes_depose=sd.postes_depose())
etats_manip, vues, depart_base = [], [], []


def pas(n=1):
    with contextlib.redirect_stdout(io.StringIO()):
        for _ in range(n):
            t[0] += r._dt
            r.pas()
            f.tick()
            etats_manip.append(m.etat.name)
            if m.rotation_vue is not None:
                vues.append((m.etat.name, m.rotation_vue))
            if m.etat is Etat.TENU and not depart_base and (abs(r._vx) > 1e-6 or abs(r._vy) > 1e-6
                                                            if hasattr(r, "_vx") else False):
                depart_base.append((t[0], m.attente_marge, m.marge_frottement))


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
POSTURES_BANC = [("port", posture_bras(P.roulis_ouvert, P.tangage_port, P.coude)),
                 ("ouverte", posture_bras(P.roulis_presaisie, P.tangage_port, P.coude)),
                 ("basse", posture_bras(0.25, -0.15, 0.50)),
                 ("haute", posture_bras(0.25, -0.70, 0.20)),
                 ("port", posture_bras(P.roulis_ouvert, P.tangage_port, P.coude))]
for nom, cible in POSTURES_BANC:            # au plus 0,02 rad par pas, 0,6 s posés, 0,4 s de relevés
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
residu = float(bilan_couples.split("résidu max ")[1].split(" ")[0])
check(f"Biais des couples retrouvés (résidu max {residu:.2f} N·m ; banc, 14 h 08 : 0,10)",
      residu <= 0.15, bilan_couples.splitlines()[0])

section("1. La calibration de charge, sur la masse de référence de 0,5 kg")
vus = f.chercher("vert")
ok, raison = f.accoster(vus[0]) if vus else (False, "masse pas vue")
nav = navigue() if ok else raison
ok, raison = f.calibrer_charge(f._observe, 0.5) if nav == "ARRIVE" else (False, nav)
jusqua(lambda: m.etat in (Etat.LIBRE, Etat.ECHEC) and m._calibration_en_cours is None, 90.0)
gains = (m.calibration_charge or {}).get("gains_couples", {})
check("Masse accostée, revue avant de fermer, levée, pesée, reposée : gains des coudes "
      + ", ".join(f"{j.split('_')[0]} {k:.3f}" for j, k in sorted(gains.items())),
      ok and len(gains) == 2 and m.etat is Etat.LIBRE
      and ligne(journal, "carton vert revu à la pose de prise, avant de fermer") != "",
      f"{raison} {m.raison} {journal[-4:]}")
r.objects.remove(masse_ref)                      # l'opérateur la retire

section("2. La prise du carton rouge de 0,5 kg")
f.reinitialiser_manipulation() if hasattr(f, "reinitialiser_manipulation") else None
jusqua(lambda: m.etat is Etat.LIBRE, 10.0)
vus = f.chercher("rouge")
ok, raison = f.accoster(vus[0]) if vus else (False, "carton pas vu")
nav = navigue() if ok else raison
ok, raison = f.prendre(f._observe) if nav == "ARRIVE" else (False, nav)
jusqua(lambda: m.etat is Etat.ECHEC or (m.etat is Etat.TENU and m.port_pret), 60.0)
pese = m.poids_carton
check(f"Revu avant de fermer, pris, levé, pesé {pese or 0:.2f} N pour {9.81 * 0.5:.2f} (calibré)",
      ok and m.etat is Etat.TENU and m.port_pret and pese is not None
      and abs(pese / (9.81 * 0.5) - 1) < 0.1 and ligne(journal, "carton rouge revu à la pose de prise"),
      f"{raison} {m.etat} {m.raison} {pese}")
rot_levage = max((abs(v) for e, v in vues if e == "LEVAGE"), default=None)
check(f"Vue décalée de {DECALAGE_VUE}° (comme à 14 h 08) : référence {m.rotation_vue_ref:+.2f}° "
      f"prise au levage, {rot_levage or 0:.2f}° au plus depuis la prise : jamais reposé pour sa "
      f"rotation", m.rotation_vue_ref is not None and abs(m.rotation_vue_ref - DECALAGE_VUE) < 0.5
      and rot_levage is not None and rot_levage < R.rotation_vue_max_deg
      and "tourne entre les paumes" not in (m.raison or ""), f"{m.rotation_vue_ref} {rot_levage}")
juge = ligne(journal_manip, "jugée base arrêtée, avant le premier pas")
check(f"Marge jugée base arrêtée avant le premier pas : « {juge[:100]}… »",
      juge != "" and (m.marge_frottement or 0) >= R.securite_serrage, str(journal_manip[-5:]))

section("3. Le port jusqu'au poste A")
ok, raison = f.aller_au_poste("A")
nav = navigue(300.0) if ok else raison
check(f"Porté jusqu'au poste A ({nav}), le carton tenu, aucun transport interrompu",
      nav == "ARRIVE" and m.etat is Etat.TENU and not m.a_reposer and r.held is carton
      and not ligne(journal_manip, "transport interrompu"), f"{nav} {m.etat} {m.raison}")

section("4. Le dépôt au poste A")
ok, raison = f.poser()
jusqua(lambda: m.etat in (Etat.LIBRE, Etat.ECHEC), 40.0)
a = sd.TABLES_DEPOSE["A"]
x, y, z = carton.position
check(f"Posé sur le plateau du poste A ({x:.2f}, {y:.2f}, {z:.2f}), mains ouvertes, jamais tombé",
      ok and m.etat is Etat.LIBRE and r.held is None and a.xmin < x < a.xmax
      and a.ymin < y < a.ymax and abs(z - zc) < 0.02 and not r.chutes,
      f"{raison} {m.etat} {m.raison} {carton.position} {r.chutes}")
check("Aucune consigne refusée par le garde-fou, aucune erreur de service",
      not r.errors, str(r.errors[:3]))

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
