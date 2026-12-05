"""
L'insertion des mains autour du carton : ce qui le poussait encore à l'essai GPU
du 4 décembre 2026, 19 h 59, malgré le jeu de 3,5 cm de #49
(docs/validation_port_carton.md §22.4).

Constat : la masse de référence poussée deux fois pendant l'insertion (2,5 cm
et 2,4°, puis 2,2 cm ; lacet de 90° à 103°), prise décentrée (mains G y 0,240,
D -0,191), gain du coude gauche 1,415 : calibration refusée (refus juste).
Mesuré sur les images de la caméra de tête de l'essai (leurs poses donnent
celle du robot ; la vérité, celle des cartons rouges) et le journal :
  1. toutes les insertions poussent : vers l'avant (+1,7 à +2,3 cm), vers la
     droite du robot (+0,1 à +0,8 cm), en tournant dans le sens direct (+1,3
     à +4,0°) : la main GAUCHE frotte la face gauche en avançant ; le robot,
     immobile à la pose d'attente, avait un cap de 86,2 à 87,5° pour un cap de
     prise de 90° (la tolérance de l'accostage est de 2,3°) ;
  2. rejouées en géométrie (paumes de la pré-saisie au modèle, robot de la
     pose d'attente à la pose de prise de l'essai) : la pose de prise comptée
     sur le cap de prise, reste du côté gauche 2,1 à 3,3 cm (la main gauche
     1,1 cm en deçà de sa consigne), du côté droit 2,6 à 5,3 ; les mains
     finies 0,9 à 1,7 cm à droite de son centre (à la prise de la masse, mains
     G y 0,240, D -0,191 : 2,4 cm, poussée comprise) ; après la 1re poussée,
     les bras restés ouverts pour la masse à 90°, revue à 96° puis 103° ;
  3. avec la correction : pose de prise comptée le long du cap mesuré (le
     milieu des mains sur le centre du carton), bras rouverts pour le carton
     tel que revu (son lacet, le cap du robot), ce dont les mains mesurées
     restent en deçà de leur consigne ajouté, et le carton centré entre elles
     : le côté le plus serré passe de 2,1 à 3,7 cm, les mains finies sur son
     centre (à la tolérance de position de la base près, 1,5 cm) ;
  4. la façade (robot simulé, la vraie chaîne de perception), le robot
     immobile à la pose d'attente à 87° comme à 19 h 59 : la pose de prise
     comptée sur 87°, le milieu des mains arrivé sur le centre du carton ; le
     carton revu tourné (93°) : les bras rouverts pour lui avant l'insertion ;
     la main gauche qui s'affaisse de 1,1 cm : rouverts d'autant, le carton
     centré entre les paumes mesurées.
Sans la correction, 3 et 4 échouent.
"""
import contextlib
import io
import math
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.apps.tri_colis import scene_demo as sd  # noqa: E402
from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices  # noqa: E402
from axis_os.apps.tri_colis.logique import Colis  # noqa: E402
from axis_os.services.manipulation.cinematique import ModeleBras  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet, Postures, posture_bras  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
R, P, CFG = ReglagesPrise(), Postures(), ConfigFacade(requete="{couleur}")
L_, P_, H_ = 0.24, 0.20, 0.20
Z = np.load(Path(__file__).resolve().parent / "donnees" / "t1_images_20261204_1959.npz",
            allow_pickle=False)
MONTAGE = 0.2                                  # caméra de tête du banc : 0,2 m devant le bassin


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def image(i):
    """(étiquette, colis observé (x, y, lacet rad), pose du robot (x, y, cap rad), vérité
    [(couleur, (x, y), lacet OS rad)]) de l'image n° i de l'essai."""
    p = f"i{i:02d}_"
    eti = str(Z[p + "etiquette"])
    m = re.search(r"vu en \(([-\d.]+), ([-\d.]+), [-\d.]+\), lacet ([-+\d.]+)", eti)
    obs = (float(m.group(1)), float(m.group(2)), math.radians(float(m.group(3))))
    rot, trans = Z[p + "rot"], Z[p + "trans"]
    cap = math.atan2(float(rot[1, 2]), float(rot[0, 2]))
    pose = (float(trans[0]) - MONTAGE * math.cos(cap), float(trans[1]) - MONTAGE * math.sin(cap), cap)
    verite = [(str(c), (float(ce[0]), float(ce[1])), float(la) + math.pi / 2)
              for c, ce, la in zip(Z[p + "couleurs"], Z[p + "centres"], Z[p + "lacets"])]
    return eti, obs, pose, verite


# Les insertions de l'essai : (nom, image d'observation (pose d'attente), image de
# contrôle (pose de prise), carton avant l'insertion (x, y, lacet OS en degrés), après
# (vérité, ou l'observation suivante), lacet et cap de la pré-saisie (degrés), main G et D
# en deçà de leur consigne (m : -1,1 et 0,0 à la prise de la masse, -0,9 et -0,5 au bleu).
INSERTIONS = [
    ("masse, 1er accostage", 0, 1, (3.999, 2.098, 90.0), (4.008, 2.121, 92.4), (90.3, 87.22),
     (0.011, 0.0)),
    ("masse, 2e (réalignée)", 2, 3, (4.016, 2.108, 96.0), (4.018, 2.130, 97.3), (90.3, 87.22),
     (0.011, 0.0)),
    ("masse, 3e (réalignée)", 4, 5, (4.030, 2.119, 102.9), None, (90.3, 87.22), (0.011, 0.0)),
    ("rouge x = 3,60", 6, 7, (3.600, 2.100, 90.0), "verite", (90.0, None), (0.009, 0.005)),
    ("rouge x = 4,40", 10, 11, (4.400, 2.100, 90.0), "verite", (89.9, None), (0.009, 0.005)),
]

section("1. Ce que montrent les images de l'essai")
caps, poussees = [], []
for nom, io_, ic, avant, apres, ouv, _ in INSERTIONS:
    _, _, attente, _ = image(io_)
    _, _, prise, verite = image(ic)
    caps.append(math.degrees(attente[2]))
    if apres == "verite":
        c = min(verite, key=lambda e: math.dist(e[1], avant[:2]))
        apres = (c[1][0], c[1][1], math.degrees(c[2]))
    if apres is not None:
        u = (math.cos(prise[2]), math.sin(prise[2]))
        dx, dy = apres[0] - avant[0], apres[1] - avant[1]
        poussees.append((nom, 100 * (dx * u[0] + dy * u[1]), -100 * (-dx * u[1] + dy * u[0]),
                         apres[2] - avant[2]))
check("Le robot immobile à la pose d'attente : cap de " + ", ".join(f"{c:.1f}°" for c in caps)
      + " pour un cap de prise de 90° (l'accostage tolère 2,3°)",
      sum(1 for c in caps if c < 88.0) >= 4, str(caps))
check("Toutes poussées vers l'avant, vers la droite du robot, tournées dans le sens direct : "
      + " ; ".join(f"{n} {a:+.1f} cm devant, {d:+.1f} à droite, {t:+.1f}°" for n, a, d, t in poussees)
      + " — la main GAUCHE", all(a > 1.0 and d > 0.0 and t > 1.0 for _, a, d, t in poussees),
      str(poussees))

section("2. Rejouées en géométrie : comme à l'essai")
MOD = ModeleBras().au_contact(R.contact_main_m)
with contextlib.redirect_stdout(io.StringIO()):
    ROB = SimulatedRobot(objects=[SimulatedObject("c", (0.43, 0.0, 0.90))], contact_main_m=0.11,
                         poignets_29dof=True)
M = ROB.manipulation


def paumes(a_ouv, retenue=0.0):
    """Contacts gauche et droit (repère du bassin) de la pré-saisie ouverte pour un carton
    tourné de a_ouv (rad) par rapport au robot, jeu 3,5 cm, `retenue` ajoutée."""
    pose, _ = M.ouverture_presaisie(Objet((0.43, 0.0, 0.90), L_, P_, H_, lacet=a_ouv),
                                    jeu=CFG.jeu_presaisie_m, retenue=retenue)
    g, d = MOD.mains(posture_bras(pose[0], pose[1], P.coude))
    return np.array(g), np.array(d)


def rejouer(p0, p1, carton, a_ouv, affaisse, retenue=0.0, n=300):
    """Le robot de p0 à p1 (x, y, cap), en ligne droite ; le carton (x, y, lacet) ; les
    paumes de la pré-saisie, chacune en deçà de sa consigne de `affaisse` (G, D).
    Rend (reste G, reste D, m : le plus petit, pendant qu'elle longe sa face ; milieu des
    mains à la fin par rapport au centre du carton, m, vers la gauche du robot)."""
    g, d = paumes(a_ouv, retenue)
    u = np.array([math.cos(carton[2]), math.sin(carton[2])])
    v = np.array([-u[1], u[0]])
    pire = {"G": math.inf, "D": math.inf}
    for s in np.linspace(0.0, 1.0, n):
        x, y, cap = (1 - s) * np.array(p0) + s * np.array(p1)
        c, sn = math.cos(cap), math.sin(cap)
        for nom, main, sens, aff in (("G", g, 1, affaisse[0]), ("D", d, -1, affaisse[1])):
            yi = main[1] - sens * (R.demi_main_m + aff)
            q = np.array([x + c * main[0] - sn * yi, y + sn * main[0] + c * yi]) - carton[:2]
            if abs(q @ u) <= P_ / 2:
                pire[nom] = min(pire[nom], sens * (q @ v) - L_ / 2)
    x, y, cap = p1
    lat = np.array([-math.sin(cap), math.cos(cap)])
    milieu = (np.array([x, y]) + ((g[0] + d[0]) / 2) * np.array([math.cos(cap), math.sin(cap)])
              + ((g[1] + d[1]) / 2 - (affaisse[0] - affaisse[1]) / 2) * lat)
    return pire["G"], pire["D"], float((milieu - np.asarray(carton[:2])) @ lat)


comme_avant, corrige = [], []
for nom, io_, ic, avant, apres, (l_ouv, cap_ouv), aff in INSERTIONS:
    _, _, attente, _ = image(io_)
    _, _, prise, _ = image(ic)
    carton = np.array([avant[0], avant[1], math.radians(avant[2])])
    cap_ouv = math.radians(cap_ouv) if cap_ouv is not None else attente[2]
    # Comme à l'essai : de la pose d'attente à la pose de prise réelles, bras ouverts à la
    # première pré-saisie.
    g_, d_, m_ = rejouer(attente, prise, carton, math.radians(l_ouv) - cap_ouv, aff)
    comme_avant.append((nom, g_, d_, m_))
    # Corrigé : la pose de prise le long du cap mesuré à la pose d'attente (le milieu des
    # mains sur le centre), les bras rouverts pour le carton tel que revu, ce dont les
    # mains restent en deçà ajouté, le carton centré entre les paumes mesurées.
    h = attente[2]
    d_prise = (np.array(prise[:2]) - carton[:2]) @ np.array([-math.cos(prise[2]),
                                                             -math.sin(prise[2])])
    gm, dm = paumes(carton[2] - h)
    e = -(aff[0] - aff[1]) / 2.0                     # milieu des paumes mesurées, vers la gauche
    cible = (carton[0] - d_prise * math.cos(h) + e * math.sin(h),
             carton[1] - d_prise * math.sin(h) - e * math.cos(h), h)
    g_, d_, m_ = rejouer(attente, cible, carton, carton[2] - h, aff, retenue=aff[0] + aff[1])
    corrige.append((nom, g_, d_, m_))


def lignes(res):
    return " ; ".join(f"{n} : G {100 * g:+.1f}, D {100 * d:+.1f}, fin {100 * m:+.1f}"
                      for n, g, d, m in res)


check("Comme à l'essai, reste (cm) entre chaque paume et la face qu'elle longe, et milieu des "
      "mains à la fin par rapport au centre du carton : " + lignes(comme_avant),
      min(g for _, g, _, _ in comme_avant) < 0.022
      and max(abs(m) for _, _, _, m in comme_avant) > 0.012, lignes(comme_avant))
check("… côté gauche plus serré que le droit à chaque insertion sauf la 3e (masse revue à 103°, "
      "bras ouverts pour 90°)", sum(1 for _, g, d, _ in comme_avant if g < d) >= 4)

section("3. Rejouées en géométrie : avec la correction")
avant_ = min(min(g, d) for _, g, d, _ in comme_avant)
apres_ = min(min(g, d) for _, g, d, _ in corrige)
check("Corrigé : " + lignes(corrige) + f" — le côté le plus serré de {100 * avant_:.1f} à "
      f"{100 * apres_:.1f} cm", apres_ >= 0.035 and apres_ > avant_ + 0.012
      and max(abs(m) for _, _, _, m in corrige) < 0.003, lignes(corrige))

section("4. La façade : le robot à 87° comme à 19 h 59")
ZC = sd.PLATEAU + sd.HAUTEUR_CARTON / 2
Y_PRISE = sd.Y_CARTON - 0.417
Y_ATTENTE = Y_PRISE - 0.37


class Banc:
    """Le robot simulé immobile à la pose d'attente devant la masse verte (x = 4,00),
    de cap `cap_deg`, la vraie chaîne de perception rendue (ChaineT1), la façade."""

    def __init__(self, cap_deg, lacet_carton_deg=90.0, affaisse_g=0.0):
        self.t = [1.0]
        self.cible = SimulatedObject("masse vert", (4.00, sd.Y_CARTON, ZC),
                                     lacet=math.radians(lacet_carton_deg))
        objets = [self.cible] + [SimulatedObject("carton rouge", (x, sd.Y_CARTON, ZC),
                                                 lacet=math.pi / 2) for x in (3.60, 4.40)]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = SimulatedRobot(objects=objets, horloge=lambda: self.t[0], contact_main_m=0.11,
                                    poignets_29dof=True,
                                    start=(4.0, Y_ATTENTE, math.radians(cap_deg)))
            self.r.start(fil=False)
        self.r.PELVIS_HEIGHT_M = 0.748
        if affaisse_g:
            # La main gauche grande ouverte s'affaisse vers l'intérieur (essai : 1,1 cm).
            lire = self.r.manipulation.mesures.positions
            j = "left_shoulder_roll_joint"

            def positions():
                q = dict(lire())
                if self.r.manipulation.etat in (Etat.PRESAISIE, Etat.PRET) and j in q:
                    q[j] = q[j] - affaisse_g / 0.17     # le roulis, 17 cm au-dessus de la main
                return q
            self.r.manipulation.mesures.positions = positions
        self.chaine = CT.ChaineT1(self.r)
        self.journal = []
        self.f = FacadeServices(self.r.navigation, self.r.locomotion, self.r.manipulation,
                                self.chaine.percep, self.r._pose2d, self.r.clock,
                                cap_prise=sd.CAP_PRISE, journal=self.journal.append, cfg=CFG)

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()
                self.f.tick()

    def inserer(self, lacet_vu_deg=90.0):
        """L'accostage depuis la pose d'attente : pré-saisie, observation, insertion,
        jusqu'à l'arrivée à la pose de prise (ou l'échec)."""
        f, m = self.f, self.r.manipulation
        colis = Colis("vert", (4.00, sd.Y_CARTON, ZC), 0.25, math.radians(lacet_vu_deg))
        f._colis_vise, f._observation_requise, f._realignements = colis, True, 0
        f._insertion, _ = f._cible_prise(colis.position)
        m.presaisir(Objet(colis.position, L_, P_, H_, lacet=colis.lacet), jeu=CFG.jeu_presaisie_m)
        t0 = self.t[0]
        while m.etat is not Etat.PRET and self.t[0] - t0 < 5.0:
            self.pas()
        self.roulis0 = m._roulis_presaisie
        f._etat_accostage = "EN_ROUTE"
        f._debut_observation()
        t0 = self.t[0]
        while f._etat_accostage == "EN_ROUTE" and f._phase not in ("CONTROLE",) \
                and self.t[0] - t0 < 40.0:
            self.pas()
        return f._phase, f._etat_accostage

    def milieu_mains(self):
        """Le milieu des paumes MESURÉES, par rapport au centre du carton (m, vers la
        gauche du robot)."""
        m = self.r.manipulation
        g, d = m._modele.mains({**m._articulations_fixes(), **m._angles_mesures()})
        cap = self.r.heading
        lat = np.array([-math.sin(cap), math.cos(cap)])
        dev = np.array([math.cos(cap), math.sin(cap)])
        milieu = np.array([self.r.x, self.r.y]) + (g[0] + d[0]) / 2 * dev + (g[1] + d[1]) / 2 * lat
        return float((milieu - np.array(self.cible.position[:2])) @ lat)


b = Banc(87.0)
ph, et = b.inserer()
check(f"Cap 87° à la pose d'attente : pose de prise comptée sur {math.degrees(b.f._insertion.cap):.1f}° "
      f"(mesuré), arrivé à la pose de prise ({ph}), le milieu des mains à "
      f"{100 * b.milieu_mains():+.1f} cm du centre du carton (au plus la tolérance de position de "
      f"la base, {100 * CFG.tol_position:g} cm)",
      abs(math.degrees(b.f._insertion.cap) - 87.0) < 0.5 and ph == "CONTROLE"
      and abs(b.milieu_mains()) <= CFG.tol_position + 0.003, f"{ph} {et} {b.journal[-4:]}")
b = Banc(87.0, lacet_carton_deg=93.0)
ph, et = b.inserer(lacet_vu_deg=90.0)
rouv = next((j for j in b.journal if "bras rouverts pour lui" in j), "")
check(f"La masse revue à 93° (bras ouverts pour 90°) : « {rouv[:100]}… », roulis de pré-saisie "
      f"{b.roulis0:.3f} → {b.r.manipulation._roulis_presaisie:.3f} rad, arrivée {ph}",
      rouv != "" and b.r.manipulation._roulis_presaisie > b.roulis0 + 0.01 and ph == "CONTROLE",
      f"{b.journal[-5:]}")
b = Banc(87.0, affaisse_g=0.011)
ph, et = b.inserer()
m = b.r.manipulation
gm, dm = m._modele.mains({**m._articulations_fixes(), **m._angles_mesures()})
libre = float(gm[1] - dm[1]) - 2 * R.demi_main_m
face = L_ * math.cos(math.radians(3.0)) + P_ * math.sin(math.radians(3.0))
check(f"La main gauche 1,1 cm en deçà de sa consigne : bras rouverts d'autant (roulis "
      f"{b.roulis0:.3f} → {m._roulis_presaisie:.3f} rad), {100 * libre:.1f} cm entre les paumes "
      f"MESURÉES pour {100 * (face + 2 * CFG.jeu_presaisie_m):.1f} demandés, le carton recentré "
      f"(milieu des paumes {100 * m.milieu_paumes:+.2f} cm), arrivée {ph}",
      m._roulis_presaisie > b.roulis0 + 0.005 and libre >= face + 2 * CFG.jeu_presaisie_m - 0.002
      and abs(b.milieu_mains()) <= CFG.tol_position + 0.003 and ph == "CONTROLE",
      f"{libre} {b.journal[-5:]}")

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
