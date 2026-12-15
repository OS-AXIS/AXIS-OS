"""
Le contact réel des mains au port, relevé dans le T1 lui-même (essai GPU du 13
décembre 2026, 21 h 34 : W8 ne reproduisait pas le contact du T1 ;
docs/validation_port_carton.md §31), sans GPU :

  1. geometrie_contact : sur une zone de contact connue, le nombre de points
     (et ceux qui portent), l'étendue, les forces normale et tangentielle, les
     ancres du frottement et leur écart, les formes ;
  2. CapteursContactIsaac sur un rapport PhysX simulé : la force et le point
     du juge identiques au calcul d'avant ; la géométrie par main, la main
     premier ou second acteur ; le rapport complet (ancres) s'il marche,
     sinon le simple, dit une fois ;
  3. T1 : les colonnes au relevé, autant que de valeurs ; le contact au
     journal à l'entrée en serrage, levage, ramené et port, puis toutes les
     5 s au port.
"""
import math
import sys
import types
from pathlib import Path

import numpy as np

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(RACINE / "sim" / "validation"))

# pxr (Isaac Sim) absent ici : les chemins des acteurs sont déjà des chaînes.
pxr = types.ModuleType("pxr")
pxr.PhysicsSchemaTools = types.SimpleNamespace(intToSdfPath=lambda x: x)
sys.modules.setdefault("pxr", pxr)

from banc_prise import CapteursContactIsaac, geometrie_contact  # noqa: E402

FAIL = 0
DT = 0.005


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


section("1. geometrie_contact, sur une zone connue")
# L'arête de la main caoutchouc sur le flanc : 4 points sur 7,6 cm de haut et
# 1 cm de profondeur, normale +y ; trois portent 2, 3 et 5 N de normale et
# 0,4 N de tangentielle vers le haut chacun ; le quatrième, spéculatif, rien.
pts = [[0.0, 0.1, 0.0], [0.0, 0.1, 0.076], [0.01, 0.1, 0.0], [0.01, 0.1, 0.076]]
normales = [2.0, 3.0, 5.0, 0.0]
releve = {"pts": pts, "actifs": pts[:3], "fn": sum(normales) * DT,
          "ft": np.array([0.0, 0.0, 1.2 * DT]), "formes": {"left_rubber_hand"},
          "ancres": [[0.0, 0.1, 0.0], [0.0, 0.1, 0.07]]}
g = geometrie_contact(releve, DT, True)
check(f"4 points ({g['actifs']} portent), étendue {100 * g['etendue_m']:.1f} cm "
      f"({100 * g['etendue_actifs_m']:.1f} pour ceux qui portent), normale {g['fn_n']:.1f} N, "
      f"tangentielle {g['ft_n']:.1f} N, {g['ancres']} ancres à {100 * g['ecart_ancres_m']:.1f} cm, "
      f"formes « {g['formes']} »",
      g["points"] == 4 and g["actifs"] == 3
      and abs(g["etendue_m"] - math.hypot(0.01, 0.076)) < 1e-12
      and abs(g["etendue_actifs_m"] - math.hypot(0.01, 0.076)) < 1e-12
      and abs(g["fn_n"] - 10.0) < 1e-9 and abs(g["ft_n"] - 1.2) < 1e-9
      and g["ancres"] == 2 and abs(g["ecart_ancres_m"] - 0.07) < 1e-12
      and g["formes"] == "left_rubber_hand" and g["pts"] == pts)
g0 = geometrie_contact(dict(releve, ancres=[]), DT, False)
check("Sans rapport complet : ancres et leur écart inconnus (None), pas 0",
      g0["ancres"] is None and g0["ecart_ancres_m"] is None)

section("2. CapteursContactIsaac sur un rapport PhysX simulé")
G, D, CARTON = "/World/g1/left_wrist_yaw_link", "/World/g1/right_wrist_yaw_link", "/World/carton_rouge"


def point(pos, imp, nrm):
    return types.SimpleNamespace(position=pos, impulse=imp, normal=nrm)


donnees = [
    # Main gauche premier acteur : normale +y, impulsion sur la main -y (le flanc la repousse).
    point((0.40, 0.12, 0.90), (0.0, -2.0 * DT, 0.4 * DT), (0.0, 1.0, 0.0)),
    point((0.40, 0.12, 0.976), (0.0, -3.0 * DT, 0.4 * DT), (0.0, 1.0, 0.0)),
    point((0.41, 0.12, 0.90), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
    # Main droite SECOND acteur : l'impulsion donnée sur le carton (premier acteur).
    point((0.40, -0.12, 0.93), (0.0, -4.0 * DT, -0.3 * DT), (0.0, -1.0, 0.0)),
    point((0.40, -0.12, 0.99), (0.0, -4.0 * DT, -0.3 * DT), (0.0, -1.0, 0.0)),
]
ancres = [types.SimpleNamespace(position=(0.40, 0.12, 0.90), impulse=(0, 0, 0)),
          types.SimpleNamespace(position=(0.40, 0.12, 0.976), impulse=(0, 0, 0))]
entetes = [types.SimpleNamespace(actor0=G, actor1=CARTON, collider0=G + "/left_rubber_hand",
                                 collider1=CARTON + "/collision", contact_data_offset=0,
                                 num_contact_data=3, friction_anchors_offset=0,
                                 num_friction_anchors_data=2),
           types.SimpleNamespace(actor0=CARTON, actor1=D, collider0=CARTON + "/collision",
                                 collider1=D + "/right_rubber_hand", contact_data_offset=3,
                                 num_contact_data=2, friction_anchors_offset=2,
                                 num_friction_anchors_data=0)]
c = CapteursContactIsaac(DT)
c.corps, c._cartons, c.methode = {"left": G, "right": D}, [CARTON], "rapport de contact PhysX"
c._sur_contacts(entetes, donnees, ancres)


def avant(cote_pts):
    """Le calcul d'avant (force : somme des normes ; point : barycentre pondéré)."""
    f = [math.sqrt(sum(v * v for v in d.impulse)) / DT for d in cote_pts]
    s_ = sum(f)
    return s_, (tuple(sum(fi * d.position[k] for fi, d in zip(f, cote_pts)) / s_ for k in range(3))
                if s_ > 0 else None)


fg, pg = avant(donnees[:3])
fd, pd = avant(donnees[3:])
check(f"Force et point du juge, ceux d'avant : G {c.lire('left') if False else c._force['left']:.2f} N, "
      f"D {c._force['right']:.2f} N",
      abs(c._force["left"] - fg) < 1e-9 and abs(c._force["right"] - fd) < 1e-9
      and np.allclose(c.point("left"), pg) and np.allclose(c.point("right"), pd))
gg, gd = c.geometrie("left"), c.geometrie("right")
check(f"G : {gg['points']} points ({gg['actifs']} portent) sur {100 * gg['etendue_m']:.1f} cm, normale "
      f"{gg['fn_n']:.1f} N, tangentielle {gg['ft_n']:.2f} N, {gg['ancres']} ancres à "
      f"{100 * gg['ecart_ancres_m']:.1f} cm, « {gg['formes']} »",
      gg["points"] == 3 and gg["actifs"] == 2 and abs(gg["fn_n"] - 5.0) < 1e-9
      and abs(gg["ft_n"] - 0.8) < 1e-9 and gg["ancres"] == 2
      and abs(gg["ecart_ancres_m"] - 0.076) < 1e-9 and gg["formes"] == "left_rubber_hand")
check(f"D, second acteur : normale {gd['fn_n']:.1f} N, tangentielle {gd['ft_n']:.2f} N (ses deux "
      f"points dans le même sens), « {gd['formes']} », aucune ancre",
      gd["points"] == 2 and abs(gd["fn_n"] - 8.0) < 1e-9 and abs(gd["ft_n"] - 0.6) < 1e-9
      and gd["formes"] == "right_rubber_hand" and gd["ancres"] == 0)


class PhysxSimule:
    def __init__(self, complet_marche):
        self.complet_marche, self.appels = complet_marche, []

    def get_full_contact_report(self):
        self.appels.append("complet")
        if not self.complet_marche:
            raise RuntimeError("pas dans cette version")
        return entetes, donnees, ancres

    def get_contact_report(self):
        self.appels.append("simple")
        return entetes, donnees


c2 = CapteursContactIsaac(DT)
c2.corps, c2._cartons, c2.methode = {"left": G, "right": D}, [CARTON], "rapport de contact PhysX"
c2._physx = PhysxSimule(True)
c2.lire("left")
c2.lire("left")
check("Rapport complet : les ancres relevées, le simple jamais demandé",
      c2._physx.appels == ["complet", "complet"] and c2.geometrie("left")["ancres"] == 2)
c3 = CapteursContactIsaac(DT)
c3.corps, c3._cartons, c3.methode = {"left": G, "right": D}, [CARTON], "rapport de contact PhysX"
c3._physx = PhysxSimule(False)
f1, f2 = c3.lire("left"), c3.lire("left")
check(f"Complet en échec : le simple, pour toujours, dit une fois (« {c3.raisons[:1] and c3.raisons[0][:60]}… ») ; "
      f"la force du juge lue quand même ({f1:.1f} N), les ancres inconnues",
      c3._physx.appels == ["complet", "simple", "simple"] and len(c3.raisons) == 1
      and abs(f1 - fg) < 1e-9 and f1 == f2 and c3.methode is not None
      and c3.geometrie("left")["ancres"] is None)

section("3. T1 : le relevé et le journal")
T1 = (RACINE / "sim" / "validation" / "test_isaac_t1_tri_usine.py").read_text(encoding="utf-8")
nouvelles = ["contact_points", "contact_actifs", "contact_etendue_m", "contact_etendue_actifs_m",
             "contact_fn_n", "contact_ft_n", "contact_ancres", "contact_ecart_ancres_m",
             "contact_z_min_m", "contact_z_max_m", "contact_formes"]
entete = T1[T1.find('csv_prise.writerow(["t_s"'):T1.find("pas_releve = [0]")]
check(f"{len(nouvelles)} colonnes du contact après celles d'avant, autant de valeurs écrites "
      f"(contact_, vide sans contact)",
      all(f'"{n}"' in entete for n in nouvelles)
      and entete.find('"bassin_vlacet_deg_s"') < entete.find('"contact_points"')
      and 'contact_ = ([""] * 11 if g_ is None else' in T1 and "+ contact_)" in T1
      and len(nouvelles) == 11)
check("Au journal, le contact réel à l'entrée en serrage, levage, ramené et port, puis toutes les 5 s "
      "au port",
      "def texte_contact():" in T1
      and "e_c in (Etat.SERRAGE, Etat.LEVAGE, Etat.RAMENER, Etat.TENU)" in T1
      and 'sim_t[0] - contact_suivi["t"] >= 5.0' in T1
      and 'juge (vérité simulation), contact "' in T1)
compile(T1, "test_isaac_t1_tri_usine.py", "exec")

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
