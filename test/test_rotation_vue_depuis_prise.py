"""
Rotation du carton tenu vue par la caméra de tête : jugée DEPUIS LA PRISE,
depuis l'axe du TORSE (le repère où les mains sont tenues), le carton cadré là
où il est.

Constat GPU (essai T1 du 3 décembre 2026, 14 h 08, carton de 0,5 kg ;
docs/validation_port_carton.md §20.1) : « objet reposé : carton tourné de +6°
autour de la ligne des mains (caméra de tête ; au plus 6°) », à la fin du levage
prolongé du 2e essai, et à la calibration de charge (masse de 1 kg). Le juge
disait « tangage autour de la ligne des mains au levage −1,8° ».
  1. les relevés de 14 h 08 : le lacet du carton dans le repère du bassin vaut
     −91 à −94° ; les angles d'Euler du juge étaient pris dans les axes du
     CARTON, dont l'axe x (sa largeur) est le long de la ligne des mains : son
     « roulis » est la rotation autour de la ligne des mains, son « tangage »
     (−1,8°) celle autour de l'axe avant. La caméra suivait la vraie rotation
     autour de la ligne des mains à 0,2° près (+6,0° pour +6,1°). Mais le
     carton encore posé à plat, elle lisait déjà +2,55° (masse : +2,3°) :
     l'angle pris par rapport à l'axe du bassin, penché de 2,6° debout. Depuis
     la prise, le carton n'avait tourné que de 3,5° ;
  2. reproduction (image de profondeur de la caméra de tête du banc, carton
     tenu, bassin penché de 2,6° comme à 14 h 08) : le carton posé à plat se lit
     à +2,6° depuis l'axe du bassin (et du torse, droit sur lui), l'angle de la
     prise ; depuis lui, à 0,5° près, soulevé de 2 à 8 cm et au port. Cadré
     comme avant (centré sur la ligne des mains, 5,8 cm trop haut ; la vue
     abandonnée dès qu'un coin passe près de la caméra), il est perdu à 6 et
     8 cm et au port : la vue vide des essais GPU au ramené et au port (3/12,
     8 h 30 : 0 lecture sur 15 au port). Tourné de 6° et de 10°, il se lit à 6°
     et 10°, levé comme au port. Tenu sans glisser, le bassin qui tangue de ±2°
     à la marche, ou le torse redressé de 6° : rien depuis l'axe du torse ;
     2° et 6° par rapport à la verticale (ce que la caméra voit désormais au
     port, la vue n'y étant plus vide) ;
  3. l'OS (robot simulé, la vue décalée de 2,6° comme le banc d'avant) : les
     lectures de 14 h 08 rejouées, la référence prise au levage, carton encore
     posé : 3,5° au plus depuis la prise, jamais reposé (sans la référence,
     comme avant : reposé à +6°) ; carton immobile, levé, pesé, ramené, tenu :
     jamais reposé ; tourné de 6° (6° compris), 10° et −6° : reposé.
Sans la correction : la vue d'avant lit +2,6° le carton posé et le perd au
port (2) ; l'OS repose le carton de 14 h 08 à 3,5° de rotation (3).
"""
import contextlib
import csv
import io
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.cinematique import ModeleBras  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.services.perception.boite import points_du_masque, rotation_dessus  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
R = ReglagesPrise()
DONNEES = Path(__file__).resolve().parent / "donnees" / "t1_rotation_20261203_1408.csv"
ART = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch",
       "wrist_yaw")


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def f(v):
    return float(v) if v != "" else None


section("1. Les relevés de 14 h 08 : ce que la caméra et le juge mesuraient")
LIGNES = list(csv.DictReader(open(DONNEES)))
MODELE = ModeleBras().au_contact(R.contact_main_m)


def hauteur_mains(g, d):
    """Milieu des mains (points de contact, cinématique sur les angles mesurés), z."""
    q = {}
    for c, lg in (("left", g), ("right", d)):
        for a in ART:
            q[f"{c}_{a}_joint"] = float(lg[f"angle_{a}_rad"])
    for nom, col in (("waist_yaw_joint", "taille_lacet_rad"),
                     ("waist_roll_joint", "taille_roulis_rad"),
                     ("waist_pitch_joint", "taille_tangage_rad")):
        q[nom] = float(g[col])
    mg, md = MODELE.mains(q)
    return float(mg[2] + md[2]) / 2.0


def levage(essai):
    """(instant, rotation vue, rotation vraie autour de la ligne des mains,
    tangage du juge, montée des mains depuis le début du levage) au levage."""
    par_t = {}
    for r in LIGNES:
        if r["essai"] == essai:
            par_t.setdefault(r["t_s"], {})[r["main"]] = r
    sortie, z0 = [], None
    for t in sorted(par_t, key=float):
        g, d = par_t[t].get("left"), par_t[t].get("right")
        if g is None or d is None or g["phase"] != "LEVAGE":
            continue
        z = hauteur_mains(g, d)
        z0 = z if z0 is None else z0
        roulis = f(g["carton_roulis_deg"])
        sortie.append((float(t), f(g["rotation_vue_deg"]), None if roulis is None else -roulis,
                       f(g["carton_tangage_deg"]), z - z0))
    return sortie


C2 = levage("carton_rouge_2")
lacets = [float(r["carton_lacet_deg"]) for r in LIGNES
          if r["essai"] == "carton_rouge_2" and r["carton_lacet_deg"]]
check(f"Lacet du carton dans le repère du bassin de {min(lacets):.1f} à {max(lacets):.1f}° : son "
      f"axe x (sa largeur) le long de la ligne des mains ; le « roulis » du juge (axes du carton) "
      f"est la rotation autour de la ligne des mains", all(-95.0 < v < -89.0 for v in lacets),
      str((min(lacets), max(lacets))))
vus = [(t, v, j) for t, v, j, _, _ in C2 if v is not None and j is not None]
ecart = max(abs(v - j) for _, v, j in vus)
check(f"La caméra suivait la vraie rotation autour de la ligne des mains (moins le roulis du juge) "
      f"à {ecart:.2f}° près sur les {len(vus)} lectures du levage : jusqu'à {vus[-1][1]:+.2f}° pour "
      f"{vus[-1][2]:+.2f}°", ecart <= 0.25 and len(vus) >= 40, f"{ecart} {len(vus)}")
tangages = [ta for _, _, _, ta, _ in C2 if ta is not None]
pire_ta = max(tangages, key=abs)
check(f"Le « −1,8° » du juge au levage est son tangage, dans les axes du carton : la rotation "
      f"autour de l'axe AVANT (une main plus haute), {pire_ta:+.1f}° au plus",
      abs(pire_ta + 1.8) < 0.1, str(pire_ta))
t0, v0, j0 = vus[0]
check(f"Carton encore posé à plat, au début du levage : la caméra lisait déjà {v0:+.2f}° (le juge "
      f"{j0:+.2f}°) — l'axe du bassin, penché d'autant, pris pour la verticale",
      2.3 < v0 < 2.8 and abs(v0 - j0) < 0.2, f"{v0} {j0}")


def reference(lev):
    """La référence de l'OS : médiane des lectures tant que les mains
    mesurées ne sont pas montées de montee_reference_vue_m."""
    lu = [v for _, v, _, _, m in lev if v is not None and m < R.montee_reference_vue_m]
    return float(np.median(lu)) if lu else 0.0, len(lu)


ref, n_ref = reference(C2)
haut = max(v for _, v, _ in vus)
vrai_depuis = max(j for _, _, j in vus) - j0
check(f"Depuis la prise (référence {ref:+.2f}° sur {n_ref} lectures, mains montées de moins de "
      f"{100 * R.montee_reference_vue_m:.1f} cm) : {haut - ref:.2f}° au plus vus, {vrai_depuis:.2f}° "
      f"vrais, sous les {R.rotation_vue_max_deg:g}° : le carton n'aurait pas été reposé",
      n_ref >= 3 and haut - ref < R.rotation_vue_max_deg - 1.5 and abs(haut - ref - vrai_depuis) < 0.5,
      f"{ref} {haut} {vrai_depuis}")
M1 = levage("masse_1kg")
ref_m, n_m = reference(M1)
haut_m = max(v for _, v, _, _, _ in M1 if v is not None)
check(f"Calibration de charge (masse de 1 kg, sans juge) : {ref_m:+.2f}° posée, {haut_m:+.2f}° à la "
      f"repose, {haut_m - ref_m:.2f}° depuis la prise : pas reposée non plus",
      n_m >= 3 and haut_m - ref_m < R.rotation_vue_max_deg - 1.5,
      f"{ref_m} {haut_m}")

section("2. Reproduction : la caméra de tête du banc, carton tenu, bassin penché")
# Caméra du banc T1 (test/camera_tete_t1.py). Bassin à 0,748 m (14 h 08),
# plateau à 0,80 m.
K = CT.intrinseques()
PLATEAU = 0.80 - 0.748
P_, L_, H_ = 0.20, 0.24, 0.20                    # profondeur, largeur, hauteur
X_C, LIGNE_CG = 0.43, 0.058                      # ligne des mains 5,8 cm au-dessus du centre
r_y = CT.r_y


def vue(tangage_bassin_deg, centre, tourne_deg=0.0, repere="torse", cadre="estime",
        torse_deg=0.0, tenu=False):
    """La vue du banc (rotation_tete) : le carton de centre `centre`, tourné de
    `tourne_deg` autour de la ligne des mains (5,8 cm au-dessus de lui), le
    bassin penché de `tangage_bassin_deg`, le torse de `torse_deg` de plus (la
    taille). `tenu` : le carton et les mains fixes dans le torse (`centre`
    dans son repère : ils tanguent avec lui) ; sinon `centre` dans le repère
    redressé (le monde ici). repere : l'axe d'où l'angle se compte, "bassin"
    (la vue d'avant), "vertical" (la centrale inertielle) ou "torse" (la vue du
    banc) ; cadre : "ligne" (avant : le carton cadré comme s'il était centré
    sur la ligne des mains, et la vue abandonnée dès qu'un coin du dessus
    passe à moins de 10 cm du plan de la caméra) ou "estime" (sous elle, de
    ligne_cg ; alors toute l'image)."""
    r_b = r_y(math.radians(tangage_bassin_deg))
    r_torse = r_b @ r_y(math.radians(torse_deg))
    oeil, r_opt = CT.camera(r_b)
    pose = r_torse if tenu else np.eye(3)
    ligne = pose @ (np.asarray(centre, dtype=float) + [0.0, 0.0, LIGNE_CG])
    rot = pose @ r_y(math.radians(tourne_deg))
    c_vrai = ligne + rot @ np.array([0.0, 0.0, -LIGNE_CG])
    table = (np.array([X_C - P_ / 2 + 0.45, 0.0, PLATEAU - 0.01]), np.eye(3),
             np.array([0.45, 1.0, 0.01]))
    prof, _ = CT.rendre(oeil, r_opt, [(c_vrai, rot, np.array([P_, L_, H_]) / 2), table])
    r_w = r_b if repere == "bassin" else np.eye(3)
    haut = r_w.T @ (r_torse if repere == "torse" else r_w)[:, 2]
    g, d = r_w.T @ (ligne + pose @ [0.0, L_ / 2, 0.0]), r_w.T @ (ligne - pose @ [0.0, L_ / 2, 0.0])
    # Le cadrage et la sélection de rotation_tete (banc T1).
    c_b = (g + d) / 2.0 - (np.array([0.0, 0.0, LIGNE_CG]) if cadre == "estime" else 0.0)
    coins = np.array([c_b + np.array([sx * P_, sy * L_, H_]) / 2.0
                      for sx in (-1, 1) for sy in (-1, 1)])
    q = (coins @ r_w.T - oeil) @ r_opt
    uv = np.stack([K.fx * q[:, 0] / q[:, 2] + K.cx, K.fy * q[:, 1] / q[:, 2] + K.cy], axis=1)
    if np.any(q[:, 2] < 0.1):
        if cadre == "ligne":
            return None
        uv = np.array([[0.0, 0.0], [640.0, 480.0]])
    (u0, v0), (u1, v1) = np.clip(uv.min(axis=0), 0.0, [640, 480]), \
        np.clip(uv.max(axis=0), 0.0, [640, 480])
    if u1 - u0 < 8 or v1 - v0 < 8:
        return None
    pts = points_du_masque(prof, K, r_opt, oeil, bbox=(u0, v0, u1 - u0, v1 - v0))
    pts_b = pts @ r_w
    dedans = np.all(np.abs(pts_b - c_b) <= np.array([P_, L_, H_]) / 2.0 + 0.03, axis=1) \
        & (pts_b[:, 2] > c_b[2])
    return rotation_dessus(pts_b[dedans], g - d, haut=haut)


POSE = (X_C, 0.0, PLATEAU + H_ / 2)               # posé, au levage
PORT = (0.34, 0.0, 0.20)                           # au port (essai du 3/12, 8 h 30)


def leve(h):
    return (X_C, 0.0, PLATEAU + H_ / 2 + h)


def lu(v):
    return "aveugle" if v is None else f"{v:+.2f}°"


def depuis(v, ref):
    return None if v is None or ref is None else v - ref


avant, verticale, ref = (vue(-2.6, POSE, repere="bassin", cadre="ligne"),
                         vue(-2.6, POSE, repere="vertical"), vue(-2.6, POSE))
check(f"Bassin penché de 2,6° (14 h 08), carton posé à plat : {lu(avant)} dans le repère du "
      f"bassin (la vue d'avant), {lu(ref)} depuis l'axe du torse (le torse sur le bassin, droit), "
      f"{lu(verticale)} par rapport à la verticale : lu à la prise, c'est la référence",
      avant is not None and abs(avant - 2.6) < 0.3 and ref is not None and abs(ref - 2.6) < 0.3
      and verticale is not None and abs(verticale) < 0.3, f"{avant} {ref} {verticale}")
leves = {h: depuis(vue(-2.6, leve(h)), ref) for h in (0.02, 0.04, 0.06, 0.08)}
check("Carton immobile soulevé de 2, 4, 6 et 8 cm (vers la caméra), depuis la prise : "
      + ", ".join(lu(v) for v in leves.values()) + " : la perspective n'y change rien",
      all(v is not None and abs(v) < 0.5 for v in leves.values()), str(leves))
avant_haut = {h: vue(-2.6, leve(h), cadre="ligne") for h in (0.06, 0.08)}
port, port_avant = depuis(vue(-2.6, PORT), ref), vue(-2.6, PORT, cadre="ligne")
check(f"… au port (posture du 3/12, 8 h 30) : {lu(port)} ; cadré comme avant (centré sur la ligne "
      f"des mains, 5,8 cm trop haut) : {lu(avant_haut[0.06])} et {lu(avant_haut[0.08])} à 6 et "
      f"8 cm, {lu(port_avant)} au port — la vue vide des essais GPU au ramené et au port",
      port is not None and abs(port) < 0.5 and port_avant is None
      and all(v is None for v in avant_haut.values()), f"{port} {port_avant} {avant_haut}")
tournes = {(a, nom): depuis(vue(-2.6, c, a), ref) for a in (6.0, 10.0, -6.0)
           for nom, c in (("levé de 3 cm", leve(0.03)), ("au port", PORT))}
check("Carton tourné de 6°, 10° et −6° autour de la ligne des mains, levé et au port, depuis la "
      "prise : " + ", ".join(lu(v) for v in tournes.values()),
      all(v is not None and abs(v - a) < 0.5 for (a, _), v in tournes.items()), str(tournes))
# Au port, le carton tenu sans glisser, fixe dans le torse : le bassin qui tangue
# à la marche, ou le torse qui se redresse (prise penchée), le tournent avec lui.
TENU = (0.34, 0.0, 0.20)
tenu0 = vue(-2.6, TENU, tenu=True)
tangue = {b: (depuis(vue(b, TENU, tenu=True), tenu0),
              depuis(vue(b, TENU, tenu=True, repere="vertical"),
                     vue(-2.6, TENU, tenu=True, repere="vertical")))
          for b in (-4.6, -0.6)}
check("Carton tenu sans glisser, le bassin qui tangue de ±2° à la marche : depuis l'axe du "
      "torse, " + ", ".join(lu(t) for t, _ in tangue.values()) + " ; par rapport à la "
      "verticale, " + ", ".join(lu(v) for _, v in tangue.values()) + " (ajoutés aux 3,5° du "
      "pendule de 14 h 08 : près des 6°)",
      all(t is not None and abs(t) < 0.3 and v is not None and abs(abs(v) - 2.0) < 0.3
          for t, v in tangue.values()), str(tangue))
penche0 = vue(-2.6, TENU, tenu=True, torse_deg=6.0)
redresse = depuis(vue(-2.6, TENU, tenu=True), penche0)
redresse_v = depuis(vue(-2.6, TENU, tenu=True, repere="vertical"),
                    vue(-2.6, TENU, tenu=True, torse_deg=6.0, repere="vertical"))
check(f"… pris torse penché de 6° (planificateur de prise), redressé avant de partir : "
      f"{lu(redresse)} depuis l'axe du torse, {lu(redresse_v)} par rapport à la verticale "
      f"(reposé à tort)", redresse is not None and abs(redresse) < 0.3
      and redresse_v is not None and abs(abs(redresse_v) - 6.0) < 0.3, f"{redresse} {redresse_v}")

section("3. L'OS : la rotation jugée depuis la prise")
DECALAGE = 2.6        # la vue d'avant, dans le repère du bassin penché


class Banc:
    """Le carton de 0,5 kg pris par le robot simulé ; sa caméra de tête rend
    `vue(m, t)` (degrés), t depuis le début du levage."""

    def __init__(self, vue_, reglages=None):
        self.t = [0.0]
        self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90),
                                                         masse_kg=0.5)],
                                horloge=lambda: self.t[0], contact_main_m=0.11,
                                poignets_29dof=True)
        self.r.start(fil=False)
        self.m = self.r.manipulation
        if reglages is not None:
            self.m.r = reglages
        self.debut = None
        self.vues = []

        def lire():
            if self.debut is None:
                self.debut = self.t[0]
            v = vue_(self.m, self.t[0] - self.debut)
            self.vues.append((self.m.etat.name, v, self.m.rotation_vue_ref))
            return v
        self.m.mesures.rotation = lire
        self.pas(20)

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def prendre(self, port_s=3.0):
        self.m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        t0 = self.t[0]
        while self.m.etat not in (Etat.TENU, Etat.ECHEC) and self.t[0] - t0 < 60.0:
            self.pas()
        t1 = self.t[0]
        while self.m.etat is Etat.TENU and not self.m.a_reposer and self.t[0] - t1 < port_s:
            self.pas()
        return self

    def reposee(self):
        return "il tourne entre les paumes" in (self.m.raison or "")


# Les lectures de 14 h 08 (2e essai), depuis le début du levage, puis la dernière :
# celle qui a fait reposer, relevée à la première ligne de la repose (6,000).
LUES = [(t - C2[0][0], v) for t, v, _, _, _ in C2 if v is not None]
DECLENCHE = next(float(r["rotation_vue_deg"]) for r in LIGNES
                 if r["essai"] == "carton_rouge_2" and r["phase"] == "REPOSE")
LUES.append((LUES[-1][0] + 0.02, DECLENCHE))


def rejeu(m, t):
    return next((v for tt, v in reversed(LUES) if tt <= t), None)


b = Banc(rejeu).prendre()
check(f"Les lectures de 14 h 08 rejouées : référence {b.m.rotation_vue_ref:+.2f}° prise au levage, "
      f"carton encore posé ; {max(v for _, v in LUES) - b.m.rotation_vue_ref:.2f}° au plus depuis "
      f"la prise : tenu, jamais reposé",
      b.m.etat is Etat.TENU and not b.reposee() and b.m.rotation_vue_ref is not None
      and abs(b.m.rotation_vue_ref - 2.5) < 0.2, f"{b.m.etat} {b.m.raison} {b.m.rotation_vue_ref}")
# Sans référence, comme avant : jamais prise (montée toujours au-delà du seuil).
sans_ref = Banc(rejeu, reglages=ReglagesPrise(montee_reference_vue_m=-1.0)).prendre()
check(f"… sans la référence (l'angle lu tel quel, comme avant) : reposé, « {sans_ref.m.raison[:60]}… »",
      sans_ref.reposee() and sans_ref.m.etat in (Etat.ECHEC, Etat.LIBRE),
      f"{sans_ref.m.etat} {sans_ref.m.raison}")

immobile = Banc(lambda m, t: DECALAGE).prendre(port_s=3.0)
check(f"Carton immobile, vu décalé de {DECALAGE}° (le bassin penché) : levé, pesé, ramené en "
      f"posture de port, tenu 3 s, jamais reposé (référence {immobile.m.rotation_vue_ref:+.2f}°)",
      immobile.m.etat is Etat.TENU and not immobile.reposee()
      and immobile.m.rotation_vue_ref is not None and abs(immobile.m.rotation_vue_ref - DECALAGE) < 1e-6,
      f"{immobile.m.etat} {immobile.m.raison}")


def tourne(angle):
    """Le carton qui tourne de `angle` (à 8°/s, essai du 20 novembre 2026, 21 h 37)
    une fois décollé de la table (mains montées de 2 cm), vu décalé de DECALAGE."""
    debut = []

    def v(m, t):
        if not debut and (m._montee_mesuree() or 0.0) >= R.decollement_min_m:
            debut.append(t)
        rot = 0.0 if not debut else min(abs(angle), 8.0 * (t - debut[0]))
        return DECALAGE + math.copysign(rot, angle)
    return v


for angle in (6.0, 10.0, -6.0):
    bt = Banc(tourne(angle)).prendre()
    check(f"Carton tourné de {angle:+g}° depuis la prise : reposé (« {bt.m.raison[:70]}… »)",
          bt.reposee() and "depuis la prise" in bt.m.raison and bt.r.held is None
          and not bt.r.chutes, f"{bt.m.etat} {bt.m.raison} {bt.r.chutes}")

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
