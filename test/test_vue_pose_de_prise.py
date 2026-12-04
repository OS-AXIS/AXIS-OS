"""
La vue de la caméra de tête à la pose de prise, et le contrôle avant de fermer.

Constat GPU (essai T1 du 4 décembre 2026, main après #48, cartons de 0,5 kg ;
docs/validation_port_carton.md §21) : aucune prise. Le contrôle avant de
fermer (#48) n'a revu aucun carton : masse de référence verte, puis cartons
rouges et bleu, 25 à 30 images neuves en 3 s, toutes « détection 0.11–0.15
(3 % de l'image) écartée : 0.73 × 0.75 m (masque et profondeur), trop grand
pour un carton (au plus 0.47 × 0.30) » ; pas de prise à l'aveugle, accostage
en échec, calibration de charge non faite. Les mêmes cartons, revus à la pose
d'attente, à 0,2 cm près.
Mesuré sur la vue robot de l'essai (image à 33 s, pendant le contrôle) : le
cadre gris écarté entoure la TABLE C, au fond de l'allée, à 4,8 m (x de 256 à
372, y de 158 à 242, en 640 × 480) ; le carton, en bas de l'image, n'a aucun
cadre. Ce que le filtre anti-fantôme écartait, à raison, c'était la table C ;
le carton, lui, n'était pas détecté : de si près, il n'est plus qu'un dessus
coupé par le bas de l'image, sans arête ni face avant.
Banc : la vraie chaîne de perception (PerceptionService, masque qui déborde,
PerceptionCouleur, la façade) sur la caméra de tête du banc T1, rendue dans
la scène T1 (sol, table de prise, table C, étagères), le bassin penché de
2,6°, et le détecteur tel que l'essai l'a montré : un objet en forme de
boîte n'est vu qu'en entier dans l'image (camera_tete_t1.ChaineT1).
  1. les images du 4/12 : de la pose d'attente, la masse vue à sa place ; de
     la pose de prise, sa silhouette coupée par le bas de l'image, aucune
     détection d'elle ; la seule, la table C, écartée « trop grand » (le
     message de l'essai), là où la vue robot la montre. La lecture d'avant
     (le détecteur) n'y trouve rien : sans la correction, le contrôle échoue ;
  2. revu de près, sans détecteur : les points de sa couleur autour de sa
     place ; la masse revue à 1 cm près (dessus vu sur 23 × 12 cm, la boîte
     de 24 × 20 cm ajustée depuis le bord du fond ; « bord = fond » de #48
     vérifié : depuis la coupure de l'image, le centre serait à 8 cm),
     cartons voisins de même couleur compris ; poussée comme à 14 h 08 : vue
     à 9,6 cm et 7,2° ; retirée : pas revue ; profondeur pas alignée sur
     l'image couleur : pas revue non plus, sans erreur ;
  3. la façade, de bout en bout : en place, revue avant de fermer ; poussée :
     pas de prise, recul ; retirée : pas revue en 3 s, pas de prise à
     l'aveugle, la raison dite ;
  4. l'app : pas revu à la pose de prise deux fois au même endroit, le colis
     est abandonné et signalé, avec la raison (avant : repris tant que dure
     la mission).
Sans la correction, 1 montre l'échec (lecture d'avant vide), 3 et 4 échouent.
"""
import contextlib
import io
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.apps.tri_colis import scene_demo as sd  # noqa: E402
from axis_os.apps.tri_colis.couleur import taille_metrique  # noqa: E402
from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices  # noqa: E402
from axis_os.apps.tri_colis.logique import Colis, ConfigTri  # noqa: E402
from axis_os.services.perception.boite import ajuster_boite  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402
from monde_tri_factice import REGLES, MondeFactice, executer  # noqa: E402

FAIL = 0
CFG = ConfigFacade(requete="{couleur}")
ZC = sd.PLATEAU + sd.HAUTEUR_CARTON / 2
Y_PRISE = sd.Y_CARTON - 0.417                 # bassin à 0,417 m du carton (4/12)
Y_ATTENTE = Y_PRISE - 0.37                     # « pose d'attente à 0.37 m de la pose de prise »
# Vue robot du 4/12, image à 33 s : le cadre écarté (640 × 480).
CADRE_GPU = (256, 158, 372, 242)


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


class Banc:
    """Le robot simulé à la pose (4,0 ; y) face à la table de prise, la masse
    verte à x = 4,00 entre deux cartons (`voisins`), la vraie chaîne de
    perception rendue (ChaineT1), la façade."""

    def __init__(self, y, cible="masse vert", voisins="carton rouge", debord=3):
        self.t = [1.0]
        self.cible = SimulatedObject(cible, (4.00, sd.Y_CARTON, ZC), lacet=math.pi / 2)
        objets = [self.cible] + [SimulatedObject(voisins, (x, sd.Y_CARTON, ZC), lacet=math.pi / 2)
                                 for x in (3.60, 4.40)]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = SimulatedRobot(objects=objets, horloge=lambda: self.t[0], contact_main_m=0.11,
                                    poignets_29dof=True, start=(4.0, y, sd.CAP_PRISE))
            self.r.start(fil=False)
        self.r.PELVIS_HEIGHT_M = 0.748                  # 4/12 : « bassin à la prise 0.748 m »
        self.chaine = CT.ChaineT1(self.r, debord=debord)
        self.journal = []
        self.f = FacadeServices(self.r.navigation, self.r.locomotion, self.r.manipulation,
                                self.chaine.percep, self.r._pose2d, self.r.clock,
                                cap_prise=sd.CAP_PRISE, journal=self.journal.append, cfg=CFG)

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def observe(self, couleur="vert"):
        """Le carton tel qu'observé à la pose d'attente (l'observation de la
        façade : sa position et son lacet, à 0,2 cm près le 4/12)."""
        return Colis(couleur, (4.00, sd.Y_CARTON - 0.002, ZC), 0.25, math.pi / 2)


def silhouette(chaine, nom):
    """(cadre x0, y0, x1, y1, part de l'image, coupée par un bord) de l'objet `nom`."""
    v = chaine.vue()
    i = v["noms"].index(nom)
    ys, xs = np.nonzero(v["qui"] == i)
    h, w = v["qui"].shape
    return ((int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())), len(xs) / (h * w),
            ys.min() == 0 or xs.min() == 0 or ys.max() == h - 1 or xs.max() == w - 1)


section("1. Les images du 4/12 : ce que voit la caméra de tête")
att = Banc(Y_ATTENTE)
vus = att.f.chercher("vert", fusion=False)
diag = att.f.detections_vues("vert")
check(f"Pose d'attente : la masse vue en entier, retenue à {100 * math.dist(vus[0].position[:2], (4.0, sd.Y_CARTON)) if vus else 99:.1f} cm de sa place ; "
      f"la table C aussi détectée, écartée (« {diag[diag.find('détection 0.13'):][:95]}… »)",
      len(vus) == 1 and math.dist(vus[0].position[:2], (4.0, sd.Y_CARTON)) < 0.01
      and "trop grand pour un carton" in diag, diag)
pri = Banc(Y_PRISE)
(c0, part, coupe) = silhouette(pri.chaine, "masse vert")
pts = CT.points(pri.chaine.vue()["prof"], pri.chaine.vue()["oeil"], pri.chaine.vue()["r_opt"],
                pri.chaine.vue()["qui"] == 0, k=pri.chaine.k)
t_masse = taille_metrique(pts)
check(f"Pose de prise : la masse occupe {100 * part:.0f} % de l'image, coupée par le bas "
      f"(y de {c0[1]} à {c0[3]}) ; son dessus seul, {100 * t_masse[1]:.0f} cm de haut vus : "
      f"ni arête ni face avant", coupe and c0[3] == 479 and t_masse[1] < 0.02, f"{c0} {t_masse}")
vus = pri.f.chercher("vert", fusion=False)
dg = pri.chaine.percep.diagnostic["detections"]
ct, part_c, coupe_c = silhouette(pri.chaine, "table C")
pq = pri.f._pourquoi_pas_vu("vert", pri.observe(), vus)
check(f"… aucune détection d'elle ; la seule, la table C à "
      f"{np.nanmedian(np.linalg.norm(CT.points(pri.chaine.vue()['prof'], pri.chaine.vue()['oeil'], pri.chaine.vue()['r_opt'], pri.chaine.vue()['qui'] == pri.chaine.vue()['noms'].index('table C'), k=pri.chaine.k) - pri.chaine.vue()['oeil'], axis=1)):.1f} m, "
      f"écartée : « {pq} » (4/12 : « détection 0.13 (3 % de l'image) écartée : 0.73 × 0.75 m … »)",
      vus == [] and len(dg) == 1 and "trop grand pour un carton" in pq and not coupe_c
      and 0.02 < part_c < 0.05, f"{vus} {dg}")
cx, cy = (ct[0] + ct[2]) / 2, (ct[1] + ct[3]) / 2
gx, gy = (CADRE_GPU[0] + CADRE_GPU[2]) / 2, (CADRE_GPU[1] + CADRE_GPU[3]) / 2
check(f"… là où la vue robot du 4/12 montre le cadre écarté : rendu de x {ct[0]} à {ct[2]}, y {ct[1]} "
      f"à {ct[3]} ; vue robot de x {CADRE_GPU[0]} à {CADRE_GPU[2]}, y {CADRE_GPU[1]} à "
      f"{CADRE_GPU[3]} (centres à {math.hypot(cx - gx, cy - gy):.0f} px)",
      math.hypot(cx - gx, cy - gy) < 15 and abs((ct[2] - ct[0]) - (CADRE_GPU[2] - CADRE_GPU[0])) < 15,
      f"{ct}")
check("La lecture d'avant (#48 : le détecteur, de la pose de prise) n'y trouve rien : le contrôle "
      "ne pouvait que conclure « pas revu », à chaque image", vus == [])

section("2. Revu de près, sans détecteur : les points de sa couleur autour de sa place")
n, t_img, pourquoi = pri.f._revoir_de_pres(pri.observe())
ecart = 100 * math.dist(n.position[:2], (4.0, sd.Y_CARTON)) if n is not None else 99
check(f"La masse en place : revue à {ecart:.1f} cm et {abs(math.degrees(n.lacet) - 90) if n else 99:.1f}° "
      f"de sa place vraie ({n.vu if n else pourquoi})", n is not None and ecart < 1.0
      and abs(math.degrees(n.lacet) - 90.0) < 1.0, pourquoi)
nuage, _, _ = pri.f._points_de_pres(pri.observe())
vers = np.array([0.0, -1.0, 0.0])
fond = ajuster_boite(nuage, (CFG.largeur, CFG.profondeur, CFG.hauteur), vers, bord="fond")
avant = ajuster_boite(nuage, (CFG.largeur, CFG.profondeur, CFG.hauteur), vers, bord="avant")
e_f, e_a = (100 * math.dist(bt.centre[:2], (4.0, sd.Y_CARTON)) for bt in (fond, avant))
check(f"« bord = fond » (#48), vérifié : le dessus vu sur {100 * fond.vues[0]:.0f} cm de profondeur "
      f"sur {100 * CFG.profondeur:.0f} (le bord avant hors de l'image) ; compté depuis le bord du "
      f"fond, centre à {e_f:.1f} cm ; depuis le bord vu le plus proche (la coupure de l'image), à "
      f"{e_a:.1f} cm", fond.vues[0] < 0.85 * CFG.profondeur and e_f < 1.0 and e_a > 3.0,
      f"{e_f} {e_a} {fond.vues}")
rouge = Banc(Y_PRISE, cible="carton rouge", voisins="carton rouge", debord=8)
n2, _, p2 = rouge.f._revoir_de_pres(rouge.observe("rouge"))
e2 = 100 * math.dist(n2.position[:2], (4.0, sd.Y_CARTON)) if n2 is not None else 99
check(f"Carton rouge entre deux rouges (40 cm d'axe à axe), masques débordant de 8 px : revu à "
      f"{e2:.1f} cm (les voisins, à 16 cm de ses faces, hors de la marge de "
      f"{100 * CFG.marge_controle_m:.0f} cm)", n2 is not None and e2 < 1.0, p2)
pousse = Banc(Y_PRISE)
pousse.cible.position = (4.00 + 0.003, sd.Y_CARTON + 0.096, ZC)
pousse.cible.lacet = math.pi / 2 - math.radians(7.2)
n3, _, p3 = pousse.f._revoir_de_pres(pousse.observe())
d3 = 100 * math.dist(n3.position[:2], pousse.observe().position[:2]) if n3 is not None else 0.0
a3 = abs(math.degrees(n3.lacet) - 90.0) if n3 is not None else 0.0
check(f"Poussée comme à 14 h 08 (9,6 cm plus loin, −7,2°) : revue à {d3:.1f} cm et {a3:.1f}° de "
      f"l'observation (au plus {100 * CFG.tol_controle_m:g} cm et {CFG.tol_controle_deg:g}°) : vue "
      f"poussée", n3 is not None and abs(d3 - 9.6) < 1.0 and abs(a3 - 7.2) < 1.0, p3)
retire = Banc(Y_PRISE)
retire.r.objects.remove(retire.cible)
n4, _, p4 = retire.f._revoir_de_pres(retire.observe())
check(f"Retirée : pas revue (« {p4} »)", n4 is None and "point(s) vert" in p4, p4)
moitie = Banc(Y_PRISE)
moitie.chaine.service._depth_camera.capture_depth = lambda: moitie.chaine.vue()["prof"][::2, ::2]
n5, t5, p5 = moitie.f._revoir_de_pres(moitie.observe())
check(f"Profondeur pas alignée sur l'image couleur (moitié de sa taille) : pas revue (« {p5} »), "
      f"pas de prise", n5 is None and t5 is None, p5)

section("3. La façade : le contrôle avant de fermer, de bout en bout")


def controle(banc):
    """Le contrôle de la façade, le robot arrêté à la pose de prise après
    l'observation du carton ; rend la phase et l'état de l'accostage."""
    f = banc.f
    f._observe, f._observation_requise, f._etat_accostage = banc.observe(), True, "EN_ROUTE"
    f._colis_vise = f._observe
    f._arrivee_insertion()
    t0 = banc.t[0]
    while f._etat_accostage == "EN_ROUTE" and f._phase == "CONTROLE" and banc.t[0] - t0 < 5.0:
        banc.pas()
        f.tick()
    return f._phase, f._etat_accostage


ph, et = controle(Banc(Y_PRISE))
b = Banc(Y_PRISE)
ph, et = controle(b)
ok = next((l for l in b.journal if "revu à la pose de prise, avant de fermer" in l), "")
check(f"En place : « {ok[:120]}… », la prise peut fermer", et == "ARRIVE" and ph == "INSERTION"
      and ok != "", str(b.journal[-3:]))
b = Banc(Y_PRISE)
b.cible.position = (4.003, sd.Y_CARTON + 0.096, ZC)
b.cible.lacet = math.pi / 2 - math.radians(7.2)
ph, et = controle(b)
pl = next((l for l in b.journal if "POUSSÉ" in l), "")
check(f"Poussée : « {pl[:110]}… », pas de prise, recul à la pose d'attente",
      pl != "" and ph == "ACCOSTAGE" and et == "EN_ROUTE", str(b.journal[-3:]))
b = Banc(Y_PRISE)
b.r.objects.remove(b.cible)
ph, et = controle(b)
check(f"Retirée : pas revue en {CFG.controle_max_s:g} s, pas de prise à l'aveugle, la raison dite "
      f"(« {b.f.raison_navigation()[:100]}… »)", et == "ECHEC"
      and "pas revu à la pose de prise" in b.f.raison_navigation()
      and "pas de prise à l'aveugle" in b.f.raison_navigation(), b.f.raison_navigation())

section("4. L'app : pas revu à la pose de prise, au même endroit, abandonné et signalé")
m = MondeFactice([("rouge", (4.0, 2.1, 0.9))])
m.echecs_accostage = 99
m.raison_navigation = lambda: ("carton rouge pas revu à la pose de prise en 3 s : 25 image(s) "
                               "neuve(s), 0 retenue(s) — pas de prise à l'aveugle")
cfg = ConfigTri(regles=dict(REGLES), duree_mission_s=120)
tri = executer(m, 120, cfg)
signale = next((l for l in m.logs if "SIGNALÉ" in l), "")
check(f"Pas revu {cfg.controles_rates_max} fois au même endroit : « {signale[:150]}… »",
      tri.bilan.colis_abandonnes == 1 and "contrôle avant de fermer : 2 fois au même endroit" in signale
      and "pas revu à la pose de prise" in signale, str(m.logs[-4:]))
check(f"… d'abord un nouvel accostage, puis l'abandon : {99 - m.echecs_accostage} accostages "
      f"ratés en tout ({cfg.controles_rates_max}, pas les {cfg.essais_nav_max} d'un accostage raté "
      f"quelconque)", 99 - m.echecs_accostage == cfg.controles_rates_max, str(m.echecs_accostage))

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
