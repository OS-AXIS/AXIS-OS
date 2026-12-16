"""
Carton poussé par une main pendant l'insertion : ne plus le pousser, et le
revoir avant de fermer.

Constat GPU (essai T1 du 3 décembre 2026, 14 h 08, 1er essai ;
docs/validation_port_carton.md §20.2) : carton revu à la pose d'attente à sa
place (0,0 cm), puis, pendant l'insertion (74 à 75 s), la main gauche l'a
poussé : au placement des mains, le juge le voit tourné de −7,2° et 9,6 cm
plus loin (réel en (0,531 ; 0,027) dans le repère du bassin, visé en
(0,435 ; 0,024)). L'OS n'a pas regardé de nouveau : les mains se sont
fermées sur sa place d'avant, « fermeture au bout de sa course sans
contact », contact réel de la main G manqué (4,6 N).
  1. pourquoi la main l'a touché : la pré-saisie fixe (roulis_presaisie) ne
     laisse que 27,2 cm entre les paumes aux points de contact, 1,6 cm de
     chaque côté du carton de 24 cm ; le robot s'est arrêté le carton à
     2,4 cm de son axe (2,0 au 2e essai, l'accostage tolère 1,5 cm et 2,3° de
     cap) : la main gauche entrait de 0,8 cm (0,4) dans sa face. Avec
     l'ouverture ajustée et 3,5 cm de jeu (ConfigFacade.jeu_presaisie_m) :
     1,1 cm (1,5) de reste, et 1,1 cm au carton voisin (40 cm d'axe à
     axe) ; avec 5 cm de jeu, la main touchait le voisin ;
  2. le revoir de la pose de prise : le bord avant du carton sort de l'image
     par le bas ; compté depuis le bord du fond (ajuster_boite, « fond »), le
     carton poussé de 14 h 08 est retrouvé à 1 cm et 1° près, le carton resté
     en place aussi ; compté depuis le bord avant (« avant »), il paraît à
     plusieurs cm de sa place même sans avoir bougé ;
  3. la façade (robot simulé, caméra de tête rendue) : carton en place, revu
     avant de fermer, pris ; poussé pendant l'insertion comme à 14 h 08 : vu
     poussé, pas de prise, recul à la pose d'attente, revu en entier, pris à
     sa nouvelle place, les mains jamais fermées sur l'ancienne ; sans le
     contrôle (comme avant) : prise à l'aveugle sur l'ancienne place, ratée.
Sans la correction, 1 (jeu de 1,6 cm), 2 (pas de bord du fond) et 3 échouent.
"""
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plancher_port  # noqa: E402
plancher_port.retirer()  # le plancher du port n'est pas l'objet de ce test (test_port_tenable)

from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices  # noqa: E402
from axis_os.services.manipulation.cinematique import ModeleBras  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet, Postures, posture_bras  # noqa: E402
from axis_os.services.perception.boite import ajuster_boite  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
R, P, CFG = ReglagesPrise(), Postures(), ConfigFacade()
LARGEUR, PROFONDEUR, HAUTEUR = 0.24, 0.20, 0.20
MAIN = 2 * R.demi_main_m                  # épaisseur d'une main, ~9 cm (symétrique)
VOISIN = 0.40 - LARGEUR / 2               # face du carton voisin (scène T1 : 40 cm d'axe à axe)
DECALAGES = {"1er essai": 0.024, "2e essai": 0.020}     # « objet visé » y, repère du bassin


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


section("1. Pourquoi la main a touché le carton : le jeu de la pré-saisie")
MODELE = ModeleBras().au_contact(R.contact_main_m)


def paumes(roulis, tangage):
    """Écart entre les paumes (faces de contact) aux points de contact."""
    g, d = MODELE.mains(posture_bras(roulis, tangage, P.coude))
    return float(g[1] - d[1]) - MAIN


fixe = paumes(P.roulis_presaisie, P.tangage_port)
with_robot = SimulatedRobot(objects=[SimulatedObject("carton", (0.43, 0.0, 0.90))],
                            contact_main_m=0.11, poignets_29dof=True)
m = with_robot.manipulation
objet = Objet((0.43, 0.0, 0.90), LARGEUR, PROFONDEUR, HAUTEUR)


def ouvert(jeu):
    pose, raison = m.ouverture_presaisie(objet, jeu=jeu)
    assert pose is not None, raison
    return paumes(*pose)


ajuste, cinq = ouvert(CFG.jeu_presaisie_m), ouvert(None)


def jeux(ecart):
    """(reste côté carton, reste côté voisin) au pire décalage, m."""
    return ({k: ecart / 2 - LARGEUR / 2 - d for k, d in DECALAGES.items()},
            {k: VOISIN - d - (ecart / 2 + MAIN) for k, d in DECALAGES.items()})


def cm(d):
    return ", ".join(f"{k} {100 * v:+.1f}" for k, v in d.items())


carton_f, voisin_f = jeux(fixe)
check(f"Pré-saisie fixe : {100 * fixe:.1f} cm entre les paumes, {100 * (fixe - LARGEUR) / 2:.1f} cm "
      f"de chaque côté ; carton à 2,4 et 2,0 cm de l'axe du robot : la main gauche dans sa face "
      f"({cm(carton_f)} cm) — le 1er poussé de 9,6 cm, le 2e tourné de 2,5° (juge)",
      abs(fixe - 0.272) < 0.003 and all(v < 0 for v in carton_f.values()), str(carton_f))
carton_a, voisin_a = jeux(ajuste)
check(f"Ajustée, {100 * CFG.jeu_presaisie_m:g} cm de jeu : {100 * ajuste:.1f} cm entre les paumes ; "
      f"reste au carton {cm(carton_a)} cm, au voisin {cm(voisin_a)} cm",
      all(v >= 0.009 for v in carton_a.values()) and all(v >= 0.009 for v in voisin_a.values()),
      f"{carton_a} {voisin_a}")
_, voisin_5 = jeux(cinq)
check(f"… avec 5 cm de jeu (jeu_ouverture_m) : {100 * cinq:.1f} cm, la main touchait le voisin "
      f"({cm(voisin_5)} cm) : 3,5 cm partage la place entre les deux",
      min(voisin_5.values()) < 0.0, str(voisin_5))
check("La façade ouvre ainsi par défaut (ConfigFacade : presaisie_ajustee, jeu_presaisie_m)",
      CFG.presaisie_ajustee and abs(CFG.jeu_presaisie_m - 0.035) < 1e-9)

section("2. Le revoir de la pose de prise : le bord du fond")
# Pose de prise du 1er essai : le bassin à l'origine, penché de 2,6° (14 h 08),
# plateau à 0,052 m au-dessus de lui ; cartons du journal (repère du bassin).
PLATEAU = 0.80 - 0.748
OEIL, R_OPT = CT.camera(CT.r_y(math.radians(-2.6)))
TABLE = (np.array([0.78, 0.0, PLATEAU - 0.01]), np.eye(3), np.array([0.45, 1.2, 0.01]))


def vu(x, y, lacet_deg, bord):
    """Le carton (centre x, y ; lacet de sa largeur par rapport à l'axe y),
    le bleu voisin à sa place ; la boîte ajustée sur son masque."""
    cartons = [((x, y, PLATEAU + HAUTEUR / 2), lacet_deg),
               ((0.466, -0.376, PLATEAU + HAUTEUR / 2), 0.0)]
    boites = [(np.array(c), CT.r_z(math.radians(l_)), np.array([PROFONDEUR, LARGEUR, HAUTEUR]) / 2)
              for c, l_ in cartons] + [TABLE]
    prof, qui = CT.rendre(OEIL, R_OPT, boites)
    pts = CT.points(prof, OEIL, R_OPT, qui >= 0)
    proches = np.all(np.abs(pts[:, :2] - [x, y]) < [PROFONDEUR / 2 + 0.05, LARGEUR / 2 + 0.05],
                     axis=1)
    pts_carton = CT.points(prof, OEIL, R_OPT, qui == 0)
    nuage = np.concatenate([pts_carton, pts[proches & (pts[:, 2] < PLATEAU + 0.005)]])
    b = ajuster_boite(nuage, (LARGEUR, PROFONDEUR, HAUTEUR), np.array([-1.0, 0.0, 0.0]), bord=bord)
    return b, len(pts_carton)


def ecarts(b, x, y, lacet_deg):
    return (100 * math.hypot(b.centre[0] - x, b.centre[1] - y),
            abs((math.degrees(b.lacet) - lacet_deg + 45.0) % 90.0 - 45.0))


for nom, (x, y, l_) in (("poussé (14 h 08, 1er essai)", (0.531, 0.027, -7.2)),
                        ("en place", (0.435, 0.024, 0.0)),
                        ("effleuré (2e essai : 1,5 cm, −2,5°)", (0.435, 0.009, -2.5))):
    b, n = vu(x, y, l_, "fond")
    e_cm, e_deg = ecarts(b, x, y, l_) if b is not None else (99.0, 99.0)
    check(f"Carton {nom} : {n} points, son dessus vu en partie ; compté depuis le bord du fond, "
          f"retrouvé à {e_cm:.1f} cm et {e_deg:.1f}°",
          b is not None and e_cm < 1.0 and e_deg < 1.5, f"{b and b.centre} {b and math.degrees(b.lacet)}")
b_av, _ = vu(0.435, 0.024, 0.0, "avant")
e_av = ecarts(b_av, 0.435, 0.024, 0.0)[0] if b_av is not None else 99.0
check(f"… compté depuis le bord avant (coupé par le bas de l'image), le carton en place paraîtrait "
      f"à {e_av:.1f} cm : le contrôle le dirait poussé à tort", e_av > 100 * CFG.tol_controle_m,
      str(b_av and b_av.centre))
pousse = 100 * math.hypot(0.531 - 0.435, 0.027 - 0.024)
check(f"Le contrôle (au plus {100 * CFG.tol_controle_m:g} cm et {CFG.tol_controle_deg:g}°) : le "
      f"carton de 14 h 08, à {pousse:.1f} cm et 7,2°, est vu poussé ; l'effleuré du 2e essai "
      f"(1,5 cm, 2,5°) ne l'est pas (le recalage au toucher s'en charge)",
      pousse > 100 * CFG.tol_controle_m and 1.5 <= 100 * CFG.tol_controle_m
      and 2.5 <= CFG.tol_controle_deg < 7.2)

section("3. La façade : revoir le carton avant de fermer")
def monter(controle=True):
    r = SimulatedRobot(objects=[SimulatedObject("carton bleu", (1.40, 0.0, 0.90), masse_kg=0.5)],
                       time_scale=2.0, contact_main_m=0.11, poignets_29dof=True)
    r.__enter__()
    time.sleep(0.2)
    journal = []
    f = FacadeServices(r.navigation, r.locomotion, r.manipulation, CT.PerceptionProfondeur(r),
                       r._pose2d, r.clock, cap_prise=0.0, journal=journal.append,
                       cfg=ConfigFacade(requete="{couleur}", position_face_avant=False,
                                        controle_avant_prise=controle))
    return r, f, journal


def essai(pousser, controle=True, duree=150.0):
    """Accostage et prise du carton bleu ; `pousser` : le déplacer comme à
    14 h 08 pendant la première insertion. Rend (prise tenue, journal, états
    de la manipulation avant la première fermeture, robot)."""
    r, f, journal = monter(controle)
    colis = f.chercher("bleu")[0]
    ok, raison = f.accoster(colis)
    assert ok, raison
    o, pousse, etats = r.objects[0], [], []
    t0 = time.monotonic()
    while time.monotonic() - t0 < duree:
        f.tick()
        if pousser and f._phase == "INSERTION" and not pousse:
            # Repère du robot (cap 0) : 9,6 cm plus loin, 0,3 cm à gauche, −7,2°.
            o.position = (o.position[0] + 0.096, o.position[1] + 0.003, o.position[2])
            o.lacet += math.radians(-7.2)
            pousse.append(True)
        etats.append(r.manipulation.etat.name)
        e = f.navigation()
        if e == "ECHEC":
            return False, journal, etats, r
        if e == "ARRIVE":
            break
        time.sleep(0.005)
    else:
        return False, journal, etats, r
    ok, raison = f.prendre(f._observe or colis)
    m_, t1 = r.manipulation, time.monotonic()
    while ok and m_.etat not in (Etat.TENU, Etat.ECHEC) and time.monotonic() - t1 < 30.0:
        time.sleep(0.005)
    return ok and m_.etat is Etat.TENU, journal, etats, r


def ligne(journal, debut):
    return next((x for x in journal if debut in x), "")


tenu, journal, etats, r = essai(pousser=False)
check(f"Carton en place : revu avant de fermer (« {ligne(journal, 'revu à la pose de prise')[:90]}… »), "
      f"pris", tenu and ligne(journal, "revu à la pose de prise, avant de fermer") != ""
      and not ligne(journal, "POUSSÉ"), str(journal[-4:]))
r.__exit__(None, None, None)

tenu, journal, etats, r = essai(pousser=True)


def rang(debut):
    return next((i for i, x in enumerate(journal) if debut in x), None)


i_pousse, i_obs, i_ok = rang("POUSSÉ pendant l'insertion"), \
    rang("recul à la pose d'attente, nouvelle observation"), \
    rang("revu à la pose de prise, avant de fermer")
check(f"Poussé pendant l'insertion comme à 14 h 08 : « {ligne(journal, 'POUSSÉ')[:110]}… »",
      i_pousse is not None, str(journal[-6:]))
check("… pas de prise : recul à la pose d'attente, revu en entier, inséré de nouveau, revu avant "
      "de fermer, puis seulement les mains fermées : pris à sa nouvelle place",
      tenu and None not in (i_pousse, i_obs, i_ok) and i_pousse < i_obs < i_ok
      and "PLACEMENT" not in etats, f"{tenu} {i_pousse} {i_obs} {i_ok} {journal[-6:]}")
r.__exit__(None, None, None)

tenu, journal, etats, r = essai(pousser=True, controle=False)
check(f"Sans le contrôle (comme avant) : prise à l'aveugle sur l'ancienne place, ratée "
      f"(« {(r.manipulation.raison or '')[:80]}… »)",
      not tenu and r.manipulation.etat is Etat.ECHEC, f"{tenu} {r.manipulation.raison}")
r.__exit__(None, None, None)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
