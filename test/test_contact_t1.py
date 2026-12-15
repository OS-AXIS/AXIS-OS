"""
Le contact réel des mains au port, relevé dans le T1 lui-même (essai GPU du 13
décembre 2026, 21 h 34 : W8 ne reproduisait pas le contact du T1 ;
docs/validation_port_carton.md §31), sans GPU. La convention de PhysX (relecture
du 15/12) : l'impulsion d'un point de contact n'est que sa part normale
(normale × λ, donnée sur le premier acteur, la normale allant du second vers
le premier) ; le frottement est appliqué aux ancres de chaque patch, que seul le
rapport complet donne.

  1. geometrie_contact : sur une zone connue, les points (et ceux qui portent),
     l'étendue, la force normale, le frottement aux ancres, les ancres et le
     plus grand écart dans un patch ; ancres inconnues : frottement inconnu
     (None), pas zéro ;
  2. CapteursContactIsaac sur un rapport PhysX simulé : la force et le point du
     juge identiques au calcul d'avant ; le frottement par main, la main
     premier ou second acteur ; un en-tête sans ancres : inconnues ; une ancre
     illisible ne coupe pas le juge ;
  3. releve_physx : le rapport complet s'il marche ; sinon le simple, dit une
     fois, pour toujours ;
  4. T1 : les colonnes au relevé, autant que de valeurs ; le contact au
     journal (rapport PhysX seulement) à l'entrée en serrage, levage, ramené et
     port, puis toutes les 5 s au port ; W7 : le frottement de chaque partie.
"""
import contextlib
import io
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

from banc_prise import CapteursContactIsaac, geometrie_contact, releve_physx  # noqa: E402
import banc_dex3_prise as B  # noqa: E402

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
# 1 cm de profondeur ; trois portent 10 N de normale à eux trois, le quatrième,
# spéculatif, rien. Deux patches : le premier à deux ancres écartées de 7 cm
# (1,25 N de frottement vers le bas chacune), le second à une ancre (0,5 N).
pts = [[0.0, 0.1, 0.0], [0.0, 0.1, 0.076], [0.01, 0.1, 0.0], [0.01, 0.1, 0.076]]
patches = [[([0.0, 0.1, 0.0], [0.0, 0.0, -1.25 * DT]), ([0.0, 0.1, 0.07], [0.0, 0.0, -1.25 * DT])],
           [([0.01, 0.1, 0.03], [0.0, 0.0, -0.5 * DT])]]
releve = {"pts": pts, "actifs": pts[:3], "fn": 10.0 * DT, "formes": {"left_rubber_hand"},
          "patches": patches}
g = geometrie_contact(releve, DT)
check(f"4 points ({g['actifs']} portent), étendue {100 * g['etendue_m']:.1f} cm, normale "
      f"{g['fn_n']:.1f} N, frottement {g['ft_n']:.2f} N (aux ancres), {g['ancres']} ancres, "
      f"{100 * g['ecart_ancres_m']:.1f} cm au plus dans un patch, formes « {g['formes']} »",
      g["points"] == 4 and g["actifs"] == 3
      and abs(g["etendue_m"] - math.hypot(0.01, 0.076)) < 1e-12
      and abs(g["fn_n"] - 10.0) < 1e-9 and abs(g["ft_n"] - 3.0) < 1e-9
      and g["ancres"] == 3 and abs(g["ecart_ancres_m"] - 0.07) < 1e-12
      and g["formes"] == "left_rubber_hand" and g["pts"] == pts)
g0 = geometrie_contact(dict(releve, patches=[patches[0], None]), DT)
check("Un patch aux ancres inconnues : frottement, ancres et écart inconnus (None), pas 0",
      g0["ft_n"] is None and g0["ancres"] is None and g0["ecart_ancres_m"] is None
      and abs(g0["fn_n"] - 10.0) < 1e-9)

section("2. CapteursContactIsaac sur un rapport PhysX simulé")
G, D, CARTON = "/World/g1/left_wrist_yaw_link", "/World/g1/right_wrist_yaw_link", "/World/carton_rouge"


def point(pos, lam, nrm):
    """Un point du rapport : l'impulsion n'est que la normale × λ (PhysX)."""
    return types.SimpleNamespace(position=pos, normal=nrm, impulse=tuple(lam * DT * n for n in nrm))


def ancre(pos, imp):
    return types.SimpleNamespace(position=pos, impulse=tuple(DT * v for v in imp))


donnees = [
    # Main gauche (y > 0) premier acteur : normale du carton vers elle, +y.
    point((0.40, 0.12, 0.90), 2.0, (0.0, 1.0, 0.0)),
    point((0.40, 0.12, 0.976), 3.0, (0.0, 1.0, 0.0)),
    point((0.41, 0.12, 0.90), 0.0, (0.0, 1.0, 0.0)),
    # Main droite (y < 0) SECOND acteur : la normale va d'elle vers le carton, +y.
    point((0.40, -0.12, 0.93), 4.0, (0.0, 1.0, 0.0)),
    point((0.40, -0.12, 0.99), 4.0, (0.0, 1.0, 0.0)),
]
ancres = [ancre((0.40, 0.12, 0.90), (0.0, 0.0, -1.25)),     # sur la main gauche : vers le bas
          ancre((0.40, 0.12, 0.976), (0.0, 0.0, -1.25)),
          ancre((0.40, -0.12, 0.93), (0.0, 0.0, +1.25)),    # sur le carton (1er acteur) : vers le haut
          ancre((0.40, -0.12, 0.99), (0.0, 0.0, +1.25))]


def entetes(sans_ancres_d=False):
    d = types.SimpleNamespace(actor0=CARTON, actor1=D, collider0=CARTON + "/collision",
                              collider1=D + "/right_rubber_hand", contact_data_offset=3,
                              num_contact_data=2)
    if not sans_ancres_d:
        d.friction_anchors_offset, d.num_friction_anchors_data = 2, 2
    return [types.SimpleNamespace(actor0=G, actor1=CARTON, collider0=G + "/left_rubber_hand",
                                  collider1=CARTON + "/collision", contact_data_offset=0,
                                  num_contact_data=3, friction_anchors_offset=0,
                                  num_friction_anchors_data=2), d]


def capteur():
    c = CapteursContactIsaac(DT)
    c.corps, c._cartons, c.methode = {"left": G, "right": D}, [CARTON], "rapport de contact PhysX"
    return c


def avant(cote_pts):
    """Le calcul d'avant (force : somme des normes ; point : barycentre pondéré)."""
    f = [math.sqrt(sum(v * v for v in d.impulse)) / DT for d in cote_pts]
    s_ = sum(f)
    return s_, (tuple(sum(fi * d.position[k] for fi, d in zip(f, cote_pts)) / s_ for k in range(3))
                if s_ > 0 else None)


c = capteur()
c._sur_contacts(entetes(), donnees, ancres)
fg, pg = avant(donnees[:3])
fd, pd = avant(donnees[3:])
check(f"Force et point du juge, ceux d'avant : G {c._force['left']:.2f} N, D {c._force['right']:.2f} N",
      abs(c._force["left"] - fg) < 1e-9 and abs(c._force["right"] - fd) < 1e-9
      and np.allclose(c.point("left"), pg) and np.allclose(c.point("right"), pd))
gg, gd = c.geometrie("left"), c.geometrie("right")
check(f"G, premier acteur : {gg['points']} points ({gg['actifs']} portent), normale {gg['fn_n']:.1f} N, "
      f"frottement {gg['ft_n']:.2f} N, {gg['ancres']} ancres à {100 * gg['ecart_ancres_m']:.1f} cm",
      gg["points"] == 3 and gg["actifs"] == 2 and abs(gg["fn_n"] - 5.0) < 1e-9
      and abs(gg["ft_n"] - 2.5) < 1e-9 and gg["ancres"] == 2
      and abs(gg["ecart_ancres_m"] - 0.076) < 1e-9 and gg["formes"] == "left_rubber_hand")
check(f"D, second acteur : frottement {gd['ft_n']:.2f} N (ses ancres, retournées, dans le même sens), "
      f"normale {gd['fn_n']:.1f} N",
      gd["points"] == 2 and abs(gd["fn_n"] - 8.0) < 1e-9 and abs(gd["ft_n"] - 2.5) < 1e-9
      and gd["ancres"] == 2 and gd["formes"] == "right_rubber_hand")
c2 = capteur()
c2._sur_contacts(entetes(sans_ancres_d=True), donnees, ancres)
check("En-tête sans champs d'ancres : D aux ancres inconnues (None), G inchangé",
      c2.geometrie("right")["ancres"] is None and c2.geometrie("right")["ft_n"] is None
      and c2.geometrie("left")["ancres"] == 2)
casse = list(ancres)
casse[0] = types.SimpleNamespace(impulse=(0.0, 0.0, 0.0))          # sans position
c3 = capteur()
with contextlib.redirect_stdout(io.StringIO()) as sortie:
    c3._sur_contacts(entetes(), donnees, casse)
    c3._sur_contacts(entetes(), donnees, casse)
check("Une ancre illisible : le juge lit quand même (force, point), seules les ancres de cette main "
      "deviennent inconnues, dit une fois",
      abs(c3._force["left"] - fg) < 1e-9 and np.allclose(c3.point("left"), pg)
      and c3.methode is not None and c3.geometrie("left")["ancres"] is None
      and c3.geometrie("right")["ancres"] == 2 and sortie.getvalue().count("illisibles") == 1)

section("3. releve_physx : complet s'il marche, sinon le simple, dit une fois")


class Physx:
    def __init__(self, complet):
        self.complet, self.appels = complet, []
        if complet != "absent":
            self.get_full_contact_report = self._complet

    def _complet(self):
        self.appels.append("complet")
        if self.complet == "panne":
            raise RuntimeError("pas dans cette version")
        return entetes(), donnees, ancres

    def get_contact_report(self):
        self.appels.append("simple")
        return entetes(), donnees


resultats = {}
for cas in ("marche", "panne", "absent"):
    ph, etat_r = Physx(cas), {}
    with contextlib.redirect_stdout(io.StringIO()) as sortie:
        r1, r2 = releve_physx(ph, etat_r), releve_physx(ph, etat_r)
    resultats[cas] = (ph.appels, r1[2] is None, r2[2] is None, sortie.getvalue().count("frottement"))
check(f"Complet qui marche : {resultats['marche'][0]}, ancres rendues, rien dit",
      resultats["marche"] == (["complet", "complet"], False, False, 0))
check(f"Complet en panne : {resultats['panne'][0]} (le simple ensuite, pour toujours), ancres "
      f"None, dit une fois", resultats["panne"] == (["complet", "simple", "simple"], True, True, 1))
check(f"Complet absent : {resultats['absent'][0]}, ancres None, dit une fois",
      resultats["absent"] == (["simple", "simple"], True, True, 1))
c4 = capteur()
c4._physx = Physx("panne")
with contextlib.redirect_stdout(io.StringIO()):
    f1, f2 = c4.lire("left"), c4.lire("left")
check(f"Le juge, rapport complet en panne : la force lue quand même ({f1:.1f} N), ancres inconnues",
      abs(f1 - fg) < 1e-9 and f1 == f2 and c4.methode is not None
      and c4.geometrie("left")["ancres"] is None)

section("4. T1 et W7 : le relevé et le journal")
T1 = (RACINE / "sim" / "validation" / "test_isaac_t1_tri_usine.py").read_text(encoding="utf-8")
W7 = (RACINE / "sim" / "validation" / "test_isaac_w7_dex3_prise.py").read_text(encoding="utf-8")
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
check("Au journal, le contact réel (rapport PhysX seulement : le capteur d'Isaac ne donne pas les "
      "points) à l'entrée en serrage, levage, ramené et port, puis toutes les 5 s au port ; ancres "
      "inconnues dites comme telles",
      "def texte_contact():" in T1 and 'startswith("rapport") or capteurs.lire("left") is None' in T1
      and "e_c in (Etat.SERRAGE, Etat.LEVAGE, Etat.RAMENER, Etat.TENU)" in T1
      and 'sim_t[0] - contact_suivi["t"] >= 5.0' in T1
      and 'juge (vérité simulation), contact "' in T1
      and "frottement et ancres inconnus (rapport simple)" in T1)
check("W7 : le frottement de chaque partie de la main, aux ancres (releve_physx), au relevé et au "
      "texte du levage",
      "releve_physx(self._physx, self._etat_releve)" in W7 and "ancres_entete(h, ancres" in W7
      and all(f"frottement_{k}_{c}_n" in B.COLONNES for k in ("paume", "doigts", "pouce")
              for c in ("g", "d"))
      and "frottement levé (N, aux ancres ; ? inconnu)" in W7)
compile(T1, "test_isaac_t1_tri_usine.py", "exec")
compile(W7, "test_isaac_w7_dex3_prise.py", "exec")

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
