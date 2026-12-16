"""
Les variantes de la prise Dex3-1 mesurées au banc W7 seulement (débat du
15/12, docs/validation_dex3.md §10 ; dex3.PRISES ne change pas), sans GPU :

  1. la main refermée en lacet (cibles_contact, lacet_rad) : elle pivote autour
     de la bande de sa paume (le bord avant, le seul relief qui porte), les
     bouts des doigts vers le flanc, les deux mains en miroir ; refusé pour une
     prise sans bande au bord avant ;
  2. les poses refermées atteintes au poste du banc, au serrage, levées ;
  3. les variantes décidées (D+ en tête, répétée ; D refermée de 4° en repli ;
     D et D+ suivant la séquence de l'OS) : leur prise de base existe, leurs
     niveaux sont ceux du banc, leurs doigts serrés dans les limites de
     l'URDF (à MARGE près), le couple de l'index arrêté par le flanc sous
     0,45 N·m (le vrai Dex3-1 : 0,49 dans le même sens) ;
  4. le seuil quasi statique de l'essai de couple (EssaiCouple.seuils) :
     sur un fluage simulé, sous le chiffre au glissement de 1° ; une prise
     rigide, le plafond ; le niveau de la séquence de l'OS ;
  5. W7 : les variantes mesurées après les prises de dex3.PRISES, chacune à
     ses niveaux ; le lacet et les doigts serrés seulement dès le serrage
     (après la référence des couples, mains libres), défaits à l'ouverture ;
     levé au serrage de prise puis serré au port ; l'ouverture mesurée de
     chaque main et le seuil quasi statique dits.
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

section("3. Les variantes décidées")
niveaux = ({n for n, _, _ in B.niveaux_serrage(ReglagesPrise())}
           | {n for n, *_ in B.niveaux_sequence_os(ReglagesPrise())})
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
ARRET_D = (-0.065, -0.26)       # où le flanc arrête l'index et le majeur de D (test_prise_dex3_d)
tau = [dex3.KP * (a - c) for a, c in zip(ARRET_D, B.DOIGTS_D_PLUS[:2])]
check(f"Les variantes décidées : {', '.join(B.VARIANTES)} ; D+ et sa répétition aux mêmes doigts "
      f"{B.DOIGTS_D_PLUS} ; l'index de D+ arrêté par le flanc à {tau[0]:.2f} N·m, la phalange 1 à "
      f"{tau[1]:.2f} N·m (au plus 0,45 : critère D ; URDF 1,4 ; vrai Dex3-1 annoncé 0,49 ou 0,86 dans le "
      f"même sens selon le réducteur, non revérifié)",
      list(B.VARIANTES) == ["D (séquence OS)", "D+", "D+ (bis)", "D lacet 4°"]
      and B.VARIANTES["D+ (bis)"].decalage_m == 0.003 and B.VARIANTES["D+"].decalage_m == 0.0
      and B.VARIANTES["D+"].doigts_serres == B.VARIANTES["D+ (bis)"].doigts_serres == B.DOIGTS_D_PLUS
      and B.NIVEAU_PORT_OS in B.VARIANTES["D+"].niveaux and "port" in B.VARIANTES["D+"].niveaux
      and abs(B.VARIANTES["D lacet 4°"].lacet_rad - math.radians(4.0)) < 1e-12
      and B.VARIANTES["D (séquence OS)"].doigts_serres is None
      and max(abs(x) for x in tau) <= 0.45)

section("4. Le seuil quasi statique de l'essai de couple ; la séquence de l'OS")


def essai(fluage_nm, k_deg_s_par_nm=10.0, osc_deg=0.0, osc_hz=0.0, phase=0.0):
    """Le carton tourne de k·(|couple| − fluage) degrés par seconde au-delà
    du fluage, rien en deçà (inf : rigide) ; en glissant, il oscille en plus
    de `osc_deg` à `osc_hz` (un glissement par à-coups)."""
    e, t, rot, c = B.EssaiCouple(), 0.0, 0.0, 0.0
    while not e.fini and t < 120.0:
        osc = osc_deg * math.sin(2 * math.pi * osc_hz * t + phase) if abs(c) > fluage_nm else 0.0
        c = e.pas(t, math.radians(rot + osc))
        t += 0.02
        rot += math.copysign(1.0, c) * k_deg_s_par_nm * max(0.0, abs(c) - fluage_nm) * 0.02
    return e


e = essai(0.16)
r1, r0 = B.retenu(e.glissements), B.retenu_statique(e.seuils)
check(f"Fluage au-delà de 0,16 N·m : {r1:.3f} N·m au glissement de 1° (la rampe le gonfle), seuil quasi "
      f"statique {r0:.3f} N·m, le plus petit du début ({e.debuts[1]:.3f}, couple montant) et de l'arrêt "
      f"({e.arrets[1]:.3f}, couple redescendant) : sous le vrai seuil",
      r1 > 0.25 and 0.10 <= r0 <= 0.16 and r0 < r1)
pire = max(B.retenu_statique(essai(0.16, osc_deg=a, osc_hz=f, phase=ph).seuils)
           for a in (0.01, 0.03, 0.08) for f in (2.0, 4.0, 8.0) for ph in (0.0, 2.1, 4.2))
check(f"Glissement par à-coups (oscillations de 0,01 à 0,08° à 2-8 Hz, relecture du 15/12 : l'arrêt jugé "
      f"sur deux bouts lisait 0,274 pour 0,160) : au pire {pire:.3f} N·m, jamais au-dessus du vrai seuil",
      pire <= 0.16)
e = essai(math.inf)
check("Prise rigide : tenu jusqu'au plafond dans les deux sens, seuil = le plafond",
      e.glissements == {1: None, -1: None} and B.retenu_statique(e.seuils) == B.COUPLE_MAX_NM)
r = ReglagesPrise()
check(f"La séquence de l'OS : levé à {r.force_serrage_n:g} N lus (force_serrage_n), puis serré à "
      f"{r.serrage_bascule_max_n:g} N lus (serrage_bascule_max_n)",
      B.niveaux_sequence_os(r) == [(B.NIVEAU_PORT_OS, "lu", r.serrage_bascule_max_n, r.force_serrage_n)])

section("5. W7")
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
      and "mesurer_prise(nom_var, dex3.PRISES[var.base], [disponibles[n] for n in var.niveaux], var)"
      in W7 and "mesurer_prise(nom_prise, prise, [(*n, None) for n in B.niveaux_serrage(r_os)])" in W7)
i_lev = W7.index('etat["phase"] = "levage"')
i_port = W7.index('etat["phase"] = "serrage au port"')
i_tenue = W7.index('etat["phase"] = "tenue"')
check("La séquence de l'OS : serré et levé au serrage de prise, puis serré au port, levé, tenu à la "
      "cible, la rotation comptée depuis le début du levage ; puis la tenue et l'essai comme avant",
      i_lev < i_port < i_tenue and 'cible["n"] = valeur' in W7
      and 'cible = {"n": valeur if valeur_levage is None else valeur_levage}' in W7
      and "disponibles.update({n[0]: n for n in B.niveaux_sequence_os(r_os)})" in W7)
check("Les variantes à part (mesures_variantes, leur bilan A, B, D) : B.choisir ne voit que dex3.PRISES ; "
      "le drapeau des plafonds rejugé pour le serrage au port ; le couple des doigts au plus, par niveau ; "
      "le carton de la répétition posé plus loin",
      "B.choisir(mesures)" in W7 and "table = mesures if variante is None else mesures_variantes" in W7
      and "B.bilan_variantes([d for d in detail if d[0] in mesures_variantes])" in W7
      and W7.index('cible["n"] = valeur') < W7.index('limite_plafonds["vu"] = False')
      < W7.index('etat["phase"] = "tenue"')
      and 'sortie["doigts_max"] = etat["doigts_max"]' in W7
      and "poser(0.0 if variante is None else variante.decalage_m)" in W7)
lignes = B.bilan_variantes([("D+", "port", {"retenu": 0.30, "seuil": 0.20, "doigts_max": 0.44}),
                            ("D lacet 4°", "port", {"retenu": 0.0, "seuil": None, "doigts_max": 0.5})])
check(f"Bilan des variantes : « {lignes[0]} »",
      "A : passe" in lignes[0] and "B : ne passe pas" in lignes[0] and "D : passe" in lignes[0]
      and "A : ne passe pas" in lignes[1] and "D : ne passe pas" in lignes[1])
check("Le seuil quasi statique dit à côté du chiffre au 1° (texte et bilan)",
      'sortie["seuil"] = B.retenu_statique(essai.seuils)' in W7
      and "seuil quasi statique" in W7)
check("L'ouverture mesurée de chaque main et le lacet commandé au relevé",
      all(k in B.COLONNES for k in ("lacet_commande_deg", "ouverture_main_g_deg",
                                     "ouverture_main_d_deg"))
      and "ouverture=tuple(ouv)" in W7)
compile(W7, "test_isaac_w7_dex3_prise.py", "exec")

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
