"""
Banc W7 (prise Dex3-1), essai du 13/12 (docs/validation_dex3.md §10), sans GPU :

  1. le carton levé, l'essai de couple se fait toujours : le vrai chiffre,
     même penché, à côté du verdict de la règle des 3° (qui seul décide du
     compté) ;
  2. redressé comme l'OS au port (service._redresser_port) : quand, de
     combien (B.angle_redressement, réglages de l'OS), jamais au-delà de
     l'alerte ;
  3. les cibles des mains tournées ensemble autour de leur ligne
     (B.tourner_cibles) ;
  4. D et A' atteignent les poses redressées au poste du banc ;
  5. W7 : la passe « redressé » (même serrage, repris, redressé juste après
     le levage, puis mesuré) et le profil du geste, celui de l'OS.
"""
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(RACINE / "sim" / "validation"))

from axis_os.hal.drivers.unitree_g1 import dex3  # noqa: E402
from axis_os.hal.drivers.unitree_g1.robot import build_g1_joint_definitions  # noqa: E402
from axis_os.services.manipulation.cinematique import ModeleBras, URDF_G1_29DOF_DEX3  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
import banc_dex3_prise as B  # noqa: E402

FAIL = 0


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


W7 = (RACINE / "sim" / "validation" / "test_isaac_w7_dex3_prise.py").read_text(encoding="utf-8")
SERVICE = (RACINE / "axis_os" / "services" / "manipulation" / "service.py").read_text(encoding="utf-8")
r = ReglagesPrise()
d = math.radians

section("1. L'essai de couple, toujours, le carton levé")
i_tient = W7.index("if not tient:")
i_leve = W7.index("if leve >= 0.6 * B.LEVAGE_M:")
i_couple = W7.index('etat["phase"] = "couple"')
check("L'essai de couple se fait dès que le carton est levé (0,6 × LEVAGE_M), après le verdict et "
      "hors de sa branche : penché ou non",
      i_tient < i_leve < i_couple and "else:" not in W7[i_tient:i_couple].split("if leve >= 0.6")[0])
check("Le mesuré est rendu et dit ; le compté reste 0 si la règle des 3° ne passe pas",
      'sortie["mesure"] = ret' in W7 and "if tient:\n                sortie[\"retenu\"] = ret" in W7
      and "sortie.update(retenu=0.0" in W7 and "mesuré tel quel, non compté (règle des" in W7
      and "mesuré {res['mesure']:.3f} N·m, compté" in W7
      and all(t.endswith("compté 0") for _, t in (B.jugement_levage(0.0, 0.0, 0.0),
                                                   B.jugement_levage(0.05, 0.0, d(1.0)),
                                                   B.jugement_levage(0.05, d(4.0), 0.0))))

section("2. Quand et de combien l'OS redresserait")
cas = [((0.05, d(2.25), d(0.03)), None, "sous 3° : la règle passe, rien à redresser"),
       ((0.05, d(3.60), d(0.03)), -3.60, "D au port (+3,6°, arrêté) : les mains de −3,6°"),
       ((0.05, d(-4.0), 0.0), 4.0, "−4° : les mains de +4°"),
       ((0.05, d(5.98), 0.0), -5.98, "A' (+5,98°) : sous l'alerte"),
       ((0.05, d(6.0), 0.0), None, "6° : l'alerte, jamais de redressement"),
       ((0.05, d(19.8), 0.0), None, "A (+19,8°) : au-delà de l'alerte"),
       ((0.05, d(4.0), d(1.0)), None, "il tourne encore (1°/s)"),
       ((0.02, d(4.0), 0.0), None, "pas levé (2 cm)")]
for args, attendu, texte in cas:
    a = B.angle_redressement(*args, r)
    ok = (a is None) if attendu is None else (a is not None and abs(math.degrees(a) - attendu) < 1e-9)
    check(f"{texte} : {'aucun' if a is None else f'{math.degrees(a):+.2f}°'}", ok)
large = replace(r, rotation_vue_max_deg=20.0, rotation_max_deg=20.0)
check("Alerte plus haute (20°, pour l'essai) : 11° redressé de redressement_max_deg (10°) au plus ; "
      "12° (plus de 10 + redressee_deg) : aucun, comme l'OS",
      abs(math.degrees(B.angle_redressement(0.05, d(11.0), 0.0, large)) + 10.0) < 1e-9
      and B.angle_redressement(0.05, d(12.0), 0.0, large) is None)
check("Le seuil du banc est celui du redressement de l'OS (3°)",
      B.POSE_MAX_DEG == r.rotation_redressement_deg == 3.0)

section("3. Les cibles tournées autour de la ligne des mains")
D, A2 = dex3.PRISES["D"], dex3.PRISES["A'"]
axes = np.eye(3)
c0 = B.cibles_contact(D, np.array([B.X_CARTON, 0.0, 0.20]), axes, ecart_m=-0.04)
c5 = B.tourner_cibles(c0, axes[:, 1], d(5.0))
m0 = (c0["left"][0] + c0["right"][0]) / 2
m5 = (c5["left"][0] + c5["right"][0]) / 2
rot_avant = [B.angle_autour(np.column_stack([c0[c][2], np.cross(c0[c][1], c0[c][2]), c0[c][1]]),
                            np.column_stack([c5[c][2], np.cross(c5[c][1], c5[c][2]), c5[c][1]]),
                            axes[:, 1]) for c in ("left", "right")]
check(f"5° : milieu des contacts fixe, distances gardées, normales inchangées (rotation autour "
      f"d'elles), la main tournée de {math.degrees(rot_avant[0]):+.2f} / {math.degrees(rot_avant[1]):+.2f}°",
      np.allclose(m0, m5, atol=1e-12)
      and all(abs(np.linalg.norm(c5[c][0] - m5) - np.linalg.norm(c0[c][0] - m0)) < 1e-12 for c in c0)
      and all(np.allclose(c5[c][1], c0[c][1], atol=1e-12) for c in c0)
      and all(abs(x - d(5.0)) < 1e-9 for x in rot_avant))
c_0 = B.tourner_cibles(c0, axes[:, 1], 0.0)
check("0° : les cibles d'avant (au flottant près)",
      all(np.allclose(c_0[c][k], c0[c][k], atol=1e-12) for c in c0 for k in range(3)))

section("4. Les poses redressées atteintes au poste du banc")
lim = {j.joint_id: (j.limits.pos_min, j.limits.pos_max) for j in build_g1_joint_definitions("29dof_dex3")}
course = {j: lim[j] for j in dex3.articulations()}
ok_ik, details = True, []
for nom, prise, angles_deg in (("D", D, (-6.0, -3.6, 3.6, 6.0)), ("A'", A2, (-6.0, 6.0))):
    mp = ModeleBras(URDF_G1_29DOF_DEX3, main="hand_palm_link",
                    doigts=dex3.pose_prise(prise, course)).au_contact(*prise.contact_m)
    for deg in angles_deg:
        cibles = B.tourner_cibles(B.cibles_contact(prise, np.array([B.X_CARTON, 0.0, 0.15 + B.LEVAGE_M]),
                                                   axes, ecart_m=-0.04), axes[:, 1], d(deg))
        for cote, chaine in (("left", mp.gauche), ("right", mp.droite)):
            sol, err = B.ik_main(chaine, cote, *cibles[cote], {})
            if sol is None:
                ok_ik = False
                details.append(f"{nom} {deg:+.1f}° {cote} : à {100 * err:.1f} cm")
                continue
            marge = min(min(v - chaine.bornes[j][0], chaine.bornes[j][1] - v) for j, v in sol.items())
            ok_ik &= marge >= 0.2
            details.append(f"{nom} {deg:+.1f}° {cote} : marge {marge:.2f} rad")
check("D (±3,6°, ±6°) et A' (±6°), carton levé de LEVAGE_M, au serrage : atteintes, à 0,2 rad au "
      "moins des butées", ok_ik, "; ".join(details))

section("5. W7 : la passe redressée, le geste de l'OS")
check("Penché au-delà de 3° mais arrêté, sous l'alerte : le même serrage repris, redressé juste après "
      "le levage, mesuré ; ce chiffre-là compté",
      "for redresser in (False, True):" in W7
      and 'redresser and res.get("a_redresser") is None' in W7
      and "mesurer_niveau(nom_prise, prise, chaines, niveau, grandeur, valeur,\n" in W7
      and "B.angle_redressement(leve, tourne, B.vitesse_fin(releve_tenue), r_os)" in W7
      and 'f"{niveau} redressé" if redresser else niveau' in W7)
check("Le geste : les deux mains autour de leur ligne (viser, B.tourner_cibles), à la vitesse de l'OS, "
      "départ et arrêt en douceur comme service._redresser_port, puis son attente et B.TENUE_S ; "
      "jugé par jugement_levage sur la rotation que voit l'OS (redressement déduit)",
      'B.tourner_cibles(B.cibles_contact(' in W7 and 'axes_b[:, 1], etat["mains"])' in W7
      and "r_os.vitesse_redressement_deg_s" in W7 and "r_os.attente_redressement_s" in W7
      and "0.5 * (1.0 - math.cos(math.pi * f))" in W7
      and "0.5 * (1.0 - math.cos(math.pi * f))" in SERVICE
      and 'vu = rotation_relative(rc_s, rm_s)[0] + etat["mains"]' in W7
      and "B.jugement_levage(leve, vu, B.vitesse_fin(releve_redresse))" in W7)
check("Un bras qui n'y arrive pas pendant le geste (IK sans solution) : le geste s'arrête à l'angle "
      "atteint, seul compté dans la rotation que voit l'OS (relecture du 15/12), et c'est dit",
      'ik_ok["oui"] = False' in W7 and 'bloque, etat["mains"] = True, fait' in W7
      and "un bras n'allait pas plus loin" in W7)
check("La passe redressée sans rien à redresser cette fois : pas un second tirage plus favorable, "
      "compté au plus le premier essai mesuré tel quel",
      'res["retenu"] = min(res["retenu"], premier["mesure"])' in W7
      and 'res.get("a_redresser") is None' in W7)
check("La rotation voulue des mains au relevé (mains_tournees_deg), remise à 0 à chaque carton",
      "mains_tournees_deg" in B.COLONNES and W7.count('etat["mains"] = 0.0') == 1
      and "rot_carton=0.0, mains=0.0," in W7)
compile(W7, "test_isaac_w7_dex3_prise.py", "exec")

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
