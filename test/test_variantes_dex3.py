"""
Les variantes de la prise Dex3-1 mesurées au banc W7 seulement (débat du
15/12, docs/validation_dex3.md §10 ; dex3.PRISES ne change pas), sans GPU :

  1. la main refermée en lacet (cibles_contact, lacet_rad) : elle pivote autour
     de la bande de sa paume (le bord avant, le seul relief qui porte), les
     bouts des doigts vers le flanc, les deux mains en miroir ; refusé pour une
     prise sans bande au bord avant ;
  2. les poses refermées atteintes au poste du banc, au serrage, levées ;
  3. les variantes déclarées : leur prise de base existe, leurs niveaux sont
     ceux du banc, leurs doigts serrés dans les limites de l'URDF (à MARGE
     près) ;
  4. W7 : les variantes mesurées après les prises de dex3.PRISES, chacune à
     ses niveaux ; le lacet et les doigts serrés seulement dès le serrage
     (après la référence des couples, mains libres), défaits à l'ouverture ;
     l'ouverture mesurée de chaque main au relevé.
"""
import math
import sys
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


D, A2 = dex3.PRISES["D"], dex3.PRISES["A'"]
axes = np.eye(3)
X_BOUT = 0.163            # le bout de l'index le long de la paume (maillages, test_prise_dex3_d)

section("1. La main refermée en lacet, autour de la bande de sa paume")
x_bande = (D.face_avant_m + B.BANDE_PAUME_FIN_M) / 2.0
lignes, ok = [], True
for deg in (3.0, 5.0):
    c0 = B.cibles_contact(D, np.zeros(3), axes)
    cl = B.cibles_contact(D, np.zeros(3), axes, lacet_rad=math.radians(deg))
    for cote in ("left", "right"):
        (p0, n0, a0), (p1, n1, a1) = c0[cote], cl[cote]
        piv0 = p0 - (D.contact_m[0] - x_bande) * a0
        piv1 = p1 - (D.contact_m[0] - x_bande) * a1
        bout = float(((p1 + (X_BOUT - D.contact_m[0]) * a1) - (p0 + (X_BOUT - D.contact_m[0]) * a0)) @ n0)
        attendu = (X_BOUT - x_bande) * math.sin(math.radians(deg))
        angle = math.degrees(math.acos(min(1.0, float(a0 @ a1))))
        ok &= (np.allclose(piv0, piv1, atol=1e-12) and abs(bout - attendu) < 2e-4
               and abs(angle - deg) < 1e-6 and abs(float(n1 @ a1)) < 1e-12)
        lignes.append(f"{cote} {deg:g}° : bout {1000 * bout:.1f} mm vers le flanc")
check(f"Pivot fixe à la bande ({100 * x_bande:.2f} cm le long de la paume, 9,8 cm devant le centre "
      f"de gravité), les bouts vers le flanc de L·sin θ, les deux mains en miroir : "
      + " ; ".join(lignes), ok)
check("Sans lacet : les cibles d'avant, au bit près",
      all(np.array_equal(B.cibles_contact(D, np.zeros(3), axes)[c][k],
                         B.cibles_contact(D, np.zeros(3), axes, lacet_rad=0.0)[c][k])
          for c in ("left", "right") for k in range(3)))
try:
    B.cibles_contact(A2, np.zeros(3), axes, lacet_rad=math.radians(3.0))
    refus = False
except ValueError:
    refus = True
check("Refusé pour une prise sans bande au bord avant (A' : pas de face avant)", refus)

section("2. Les poses refermées atteintes au poste du banc")
lim = {j.joint_id: (j.limits.pos_min, j.limits.pos_max) for j in build_g1_joint_definitions("29dof_dex3")}
course = {j: lim[j] for j in dex3.articulations()}
mp = ModeleBras(URDF_G1_29DOF_DEX3, main="hand_palm_link",
                doigts=dex3.pose_prise(D, course)).au_contact(*D.contact_m)
ok_ik, details = True, []
for deg in (3.0, 5.0):
    cibles = B.cibles_contact(D, np.array([B.X_CARTON, 0.0, 0.15 + B.LEVAGE_M]), axes,
                              ecart_m=-0.04, lacet_rad=math.radians(deg))
    for cote, chaine in (("left", mp.gauche), ("right", mp.droite)):
        sol, err = B.ik_main(chaine, cote, *cibles[cote], {})
        if sol is None:
            ok_ik = False
            details.append(f"{deg:g}° {cote} : à {100 * err:.1f} cm")
            continue
        marge = min(min(v - chaine.bornes[j][0], chaine.bornes[j][1] - v) for j, v in sol.items())
        _, rr = chaine.pose(sol)
        lacet = math.degrees(math.acos(min(1.0, float(rr[:, 0] @ cibles[cote][2]))))
        ok_ik &= marge >= 0.2 and lacet < 1.0
        details.append(f"{deg:g}° {cote} : marge {marge:.2f} rad, doigts à {lacet:.2f}° de la cible")
check("D refermée de 3 et 5°, au serrage, levée : atteinte, à 0,2 rad au moins des butées, la direction "
      "des doigts à 1° près", ok_ik, "; ".join(details))

section("3. Les variantes déclarées")
niveaux = {n for n, _, _ in B.niveaux_serrage(ReglagesPrise())}
ok_v, txt = True, []
for nom, v in B.VARIANTES.items():
    ok_v &= (v.base in dex3.PRISES and set(v.niveaux) <= niveaux and nom not in dex3.PRISES
             and (v.lacet_rad == 0.0 or dex3.PRISES[v.base].face_avant_m is not None))
    if v.doigts_serres is not None:
        from dataclasses import replace
        pose = dex3.pose_prise(replace(dex3.PRISES[v.base], doigts=v.doigts_serres), course)
        ecart = max(abs(pose[j] - c) for j, c in zip(
            ("left_hand_index_0_joint", "left_hand_index_1_joint", "left_hand_middle_0_joint",
             "left_hand_middle_1_joint"), v.doigts_serres))
        ok_v &= ecart < 1e-9      # dans les limites : rien de ramené
    txt.append(f"{nom} ({v.base}, lacet {math.degrees(v.lacet_rad):g}°, "
               f"doigts {v.doigts_serres}, {', '.join(v.niveaux)})")
check(f"{len(B.VARIANTES)} variante(s), hors de dex3.PRISES, sur une prise qui existe, aux niveaux du "
      f"banc, doigts dans les limites : " + ("; ".join(txt) or "aucune"),
      ok_v and list(dex3.PRISES) == ["A", "A'", "C", "D"])

section("4. W7")
W7 = (RACINE / "sim" / "validation" / "test_isaac_w7_dex3_prise.py").read_text(encoding="utf-8")
i_ref = W7.index('etat["phase"] = "référence des couples"')
i_lacet = W7.index('etat["lacet"] = variante.lacet_rad')
i_serrage = W7.index('etat["phase"] = "serrage"')
check("Le lacet et les doigts serrés de la variante dès le serrage, après la référence des couples ; "
      "défaits à l'ouverture",
      i_ref < i_serrage < i_lacet and "rampe(consigne_doigts, serres, PAS_DOIGTS_RAD)" in W7
      and "rampe(consigne_doigts, pose_base, PAS_DOIGTS_RAD)" in W7
      and W7.index('etat["phase"] = "ouverture"') < W7.index('etat["lacet"] = 0.0\n')
      and "lacet_rad=etat[\"lacet\"]" in W7)
check("Les variantes mesurées après dex3.PRISES, chacune à ses niveaux ; la même fonction pour toutes",
      W7.index("for nom_prise, prise in dex3.PRISES.items():") < W7.index("for nom_var, var in B.VARIANTES.items():")
      and "mesurer_prise(nom_var, dex3.PRISES[var.base]," in W7
      and "if n[0] in var.niveaux], var)" in W7)
check("L'ouverture mesurée de chaque main et le lacet commandé au relevé",
      all(k in B.COLONNES for k in ("lacet_commande_deg", "ouverture_main_g_deg",
                                     "ouverture_main_d_deg"))
      and "ouverture=tuple(ouv)" in W7)
compile(W7, "test_isaac_w7_dex3_prise.py", "exec")

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
