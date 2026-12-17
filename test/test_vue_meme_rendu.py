"""
La rotation du carton tenu vue par la caméra de tête (banc T1, rotation_tete) :
l'image de profondeur lue avec la pose qui l'a produite, celle de son rendu.

Constat GPU (essai T1 du 16 décembre 2026, 17 h 53, paumes caoutchouc, carton
de 0,5 kg, --acceleration 4 ; docs/validation_port_carton.md §33.1) : de 133 à
278 s, 61 alertes de rotation au port (« −7° depuis l'axe du torse, −10° depuis
la verticale ») et 60 revérifications à l'arrêt « non confirmées » ; puis, à
l'arrêt de sécurité de 278,6 s, une « confirmation » (6,6, 6,9 puis 7,2°) qui
interrompt le port à 2 m de la prise. Vérité recalculée (cinématique de l'OS et
orientation vraie du carton) : depuis l'axe du torse, −5,4 à −4,6° à l'arrêt et
−4,0 à −5,9° à chaque alerte ; −4,3 à −4,7° à la « confirmation ». Les 60
« non confirmées » étaient justes ; les alertes et la confirmation, fausses.
Cause : la caméra n'est rendue que tous les 2 × accélération pas (8 pas, 0,16 s) ;
rotation_tete exprimait l'image du dernier rendu (projetée avec la pose de ce
rendu) avec la pose du bassin et les angles du moment. Le bassin tangue de
15 à 25°/s quand la marche repart ou s'arrête : 2 à 4° d'écart, dans un sens
puis dans l'autre (caméra − vérité : +2,6° puis −1,7° au redémarrage de 135,3 s).

  1. le mécanisme, sur l'image de la caméra de tête (rendue sans GPU) : carton
     tenu, tourné de −5° entre les paumes depuis la prise ; l'image exprimée
     avec la pose du moment lit 2 à 3° de trop ou de moins, et passe l'alerte
     de 6° quand le bassin se relève (la fausse alerte du 16/12) ; avec la pose
     de son rendu, −5° à 0,3° près ;
  2. la lecture depuis l'axe du torse ne dépend que de l'image, du montage de
     la caméra et des angles : la même pose projette et exprime les points, elle
     s'annule ; juste aussi si le moteur de rendu rendait l'image d'un rendu en
     retard ;
  3. le banc : rotation_tete lit vue_rendu (angles, position et orientation du
     bassin du rendu), mis à jour là où la caméra est placée et le repère du
     bassin posé ; la caméra rendue pendant le levage, le ramené et le port,
     même sans vidéo.
Sans la correction du banc : 3 échoue (1 et 2 montrent le mécanisme sur la
géométrie de la caméra, sans le banc).
"""
import math
import sys
from pathlib import Path

import numpy as np

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.perception.boite import points_du_masque, rotation_dessus  # noqa: E402
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
K = CT.intrinseques()
P_, L_, H_ = 0.20, 0.24, 0.20                    # profondeur, largeur, hauteur (T1)
LIGNE_CG = 0.058                                  # ligne des mains au-dessus du centre
PORT = np.array([0.34, 0.0, 0.20])                # au port, repère du bassin
SEUIL = min(ReglagesPrise().rotation_max_deg, ReglagesPrise().rotation_vue_max_deg)


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def r_y(deg):
    return CT.r_y(math.radians(deg))


def lecture(bassin_image, bassin_tf, bassin_lu, tourne_deg):
    """(depuis l'axe du torse, depuis la verticale) comme rotation_tete : le
    carton tenu dans le torse (droit sur le bassin), tourné de `tourne_deg`
    entre les paumes ; l'image rendue le bassin penché de `bassin_image` (la
    caméra montée sur lui) ; ses points projetés avec la pose de `bassin_tf`
    (le repère du bassin posé au rendu) et exprimés avec celle de `bassin_lu`
    (angles et orientation du bassin que lit rotation_tete)."""
    r0, r_tf, r1 = r_y(bassin_image), r_y(bassin_tf), r_y(bassin_lu)
    oeil, r_opt = CT.camera(r0)
    ligne = r0 @ (PORT + [0.0, 0.0, LIGNE_CG])
    rot = r0 @ r_y(tourne_deg)
    centre = ligne + rot @ np.array([0.0, 0.0, -LIGNE_CG])
    prof, _ = CT.rendre(oeil, r_opt, [(centre, rot, np.array([P_, L_, H_]) / 2.0)])
    # Projetés avec la pose du rendu : le montage de la caméra sur le bassin.
    oeil_tf, r_opt_tf = CT.camera(r_tf)
    pts = points_du_masque(prof, K, r_opt_tf, oeil_tf, bbox=(0.0, 0.0, 640.0, 480.0))
    # Exprimés avec la pose lue : mains (angles) et torse dans le bassin tourné de r1.
    ligne1 = r1 @ (PORT + [0.0, 0.0, LIGNE_CG])
    g, d = ligne1 + r1 @ [0.0, L_ / 2, 0.0], ligne1 - r1 @ [0.0, L_ / 2, 0.0]
    c_b = (g + d) / 2.0 - np.array([0.0, 0.0, LIGNE_CG])
    dedans = np.all(np.abs(pts - c_b) <= np.array([P_, L_, H_]) / 2.0 + 0.03, axis=1) \
        & (pts[:, 2] > c_b[2])
    verticale = rotation_dessus(pts[dedans], g - d)
    torse = rotation_dessus(pts[dedans] @ r1, r1.T @ (g - d))
    return torse, verticale


def lu(v):
    return "aveugle" if v is None else f"{v:+.2f}°"


section("1. Le mécanisme : l'image du dernier rendu, exprimée avec la pose du moment")
ref = lecture(-3.2, -3.2, -3.2, 0.0)[0]          # la référence, carton posé (prise)
check(f"Carton tenu droit, la référence de la prise : {lu(ref)} depuis l'axe du torse",
      ref is not None and abs(ref) < 0.3)
# Les tangages du bassin du 16/12 : la marche qui repart (−3,9 → −6,1° en 0,1 s),
# le bassin qui se relève après son creux (−7,7 → −5,9°), l'arrêt de sécurité
# (−6,75 → −4,4° en 0,3 s, rendu tous les 0,16 s).
cas = [("la marche repart", -3.9, -6.1), ("le bassin se relève", -7.7, -5.9),
       ("arrêt de sécurité", -6.75, -5.4)]
txt, ok_avant, ok_apres, alerte_avant, alerte_apres = [], True, True, False, False
for nom, au_rendu, maintenant in cas:
    avant = lecture(au_rendu, au_rendu, maintenant, -5.0)[0]
    apres = lecture(au_rendu, au_rendu, au_rendu, -5.0)[0]
    e_av, e_ap = avant - ref, apres - ref
    ok_avant &= abs(e_av + 5.0) >= 0.8 * abs(maintenant - au_rendu)
    ok_apres &= abs(e_ap + 5.0) <= 0.3
    alerte_avant |= abs(e_av) >= SEUIL
    alerte_apres |= abs(e_ap) >= SEUIL
    txt.append(f"{nom} ({au_rendu:+g} → {maintenant:+g}°) : {e_av:+.1f}° avant, {e_ap:+.1f}° après")
check("Carton tourné de −5° entre les paumes, le bassin qui tangue entre le rendu et la lecture : "
      "la pose du moment lit l'écart de tangage en plus ou en moins ; la pose du rendu, −5° à "
      "0,3° près : " + " ; ".join(txt), ok_avant and ok_apres, " ; ".join(txt))
check(f"La fausse alerte du 16/12 : avec la pose du moment, le carton à −5° passe les {SEUIL:g}° "
      f"quand le bassin se relève ; avec celle du rendu, jamais",
      alerte_avant and not alerte_apres)

section("2. Ne dépend que de l'image, du montage et des angles")
ok, txt = True, []
for au_rendu, pose in ((-3.9, -3.9), (-3.9, -6.1), (-7.7, -5.9), (-5.0, -8.0)):
    # `pose` : celle qui projette ET exprime (le même rendu) ; l'image rendue à
    # `au_rendu` (égale, ou le rendu d'avant si le moteur rendait en retard).
    v = lecture(au_rendu, pose, pose, -5.0)[0] - ref
    ok &= abs(v + 5.0) <= 0.3
    txt.append(f"image {au_rendu:+g}°, pose {pose:+g}° : {v:+.2f}°")
check("La même pose projette et exprime les points : elle s'annule, la lecture depuis l'axe du "
      "torse reste juste, l'image fût-elle d'un rendu en retard : " + " ; ".join(txt), ok,
      " ; ".join(txt))

section("3. Le banc")
T1 = (RACINE / "sim" / "validation" / "test_isaac_t1_tri_usine.py").read_text(encoding="utf-8")
corps = T1[T1.find("    def rotation_tete():"):T1.find("    def cartons_reels():")]
check("rotation_tete lit les angles et la pose du bassin du rendu (vue_rendu), plus ceux du "
      "moment ; sans rendu, pas de lecture",
      'q_, p_, r_bassin = vue_rendu["q"], vue_rendu["p"], vue_rendu["R"]' in corps
      and 'if vue_rendu["p"] is None:' in corps and "read_state()" not in corps
      and "rotation_imu()" not in corps and "robot.get_world_pose()" not in corps)
i_cam = T1.find("c.look_at(tuple(float(v) for v in (p_w + R @ CAM_VISEE)))")
i_tf = T1.find("tree.set(Transform(FRAME_WORLD, FRAME_BASE,")
i_vue = T1.find("vue_rendu.update(p=p_w.copy(), R=R.copy(),")
check("vue_rendu mis à jour au rendu, juste après la caméra placée et le repère du bassin posé, "
      "avec les angles des bras et de la taille",
      -1 < i_cam < i_tf < i_vue and i_vue - i_tf < 600
      and "q={j: read_state().joint_pos[j] for j in chaine_bras})" in T1)
check("La caméra rendue pendant le levage, le ramené et le port au rythme de la vidéo, même sans "
      "elle ; le même drapeau pour le rendu et son instant",
      "suivre_vue = manip.etat in (Etat.LEVAGE, Etat.RAMENER, Etat.TENU) and k % pas_video == 0"
      in T1 and "rendre = percevoir or filmer or filmer_vue or suivre_vue" in T1
      and "world.step(render=(rendre and i == 0))" in T1
      and "if rendre:\n            t_rendu_ns[0]" in T1)
compile(T1, "test_isaac_t1_tri_usine.py", "exec")

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
