"""
Frottement de torsion des contacts des mains, sans GPU (docs/validation_dex3.md,
§8 ; sim/validation/banc_torsion.py) :

  1. le bras de levier moyen du frottement sur un patch (disque uniforme 2/3,
     parabolique 8/15, bande 16 / (15 π)) ;
  2. les rayons de torsion des mains, jamais plus favorables que le modèle du
     plus petit patch plausible de chaque forme ; ramenés au facteur de PhysX
     s'il dépasse 1, jamais grossis ;
  3. les cas du banc minimal W8, leur théorie, le contrôle de l'outil, la
     lecture des mesures (hypothèse confirmée, infirmée, non jugée ; facteur ;
     règle de combinaison) et le résultat lu par W7 ;
  4. les maillages (STL binaire et texte) et le point de contact d'une forme ;
  5. W8 et son lancement ; les rayons posés par W7 et par les bancs à paumes
     caoutchouc (T1, posture), avant le départ de la physique.
"""
import math
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(RACINE / "sim" / "validation"))

import banc_torsion as T  # noqa: E402

FAIL = 0


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


section("1. Le bras de levier moyen du frottement sur un patch")
u = T.levier_moyen(1.0, 1.0, "uniforme")
p = T.levier_moyen(1.0, 1.0, "parabolique")
b = T.levier_moyen(0.025, 1.0, "parabolique")
check(f"Disque, pression uniforme : {u:.4f} (2/3) ; parabolique : {p:.4f} (8/15) ; bande 40 fois plus "
      f"longue que large : {b:.4f} (16 / (15 π) = 0,3395)",
      abs(u - 2 / 3) < 0.005 and abs(p - 8 / 15) < 0.005 and abs(b - 16 / (15 * math.pi)) < 0.005)
check("Couple d'un disque uniforme : (2/3) μ N r", abs(T.couple_disque(0.8, 10.0, 0.003) - 0.016) < 1e-12)

section("2. Les rayons des mains : réalistes et prudents")
paume = T.levier_moyen(0.0025, 0.010)
a_bout, b_bout = math.sqrt(2 * 0.009 * T.ENFONCEMENT_M), math.sqrt(2 * 0.013 * T.ENFONCEMENT_M)
bout = T.levier_moyen(a_bout, b_bout)
r_bosse = math.sqrt((0.00185 ** 2 / 0.002) * (0.0028 ** 2 / 0.002))
leviers_caoutchouc = [3 * math.pi / 16 * (3 * 10.0 * r_bosse / (4 * e / 0.75)) ** (1 / 3)
                      for e in (2e6, 4e6, 8e6)]
check(f"Paume Dex3-1, bande de 2 cm × 5 mm : levier {1000 * paume:.2f} mm ; rayon pris "
      f"{1000 * T.RAYONS_DEX3['hand_palm_link']:g} mm, en dessous", T.RAYONS_DEX3["hand_palm_link"] <= paume)
check(f"Bouts des doigts et du pouce (arrondis de 9 et 13 mm, enfoncés de "
      f"{1000 * T.ENFONCEMENT_M:g} mm) : levier {1000 * bout:.2f} mm ; rayon pris 0,5 mm, en dessous",
      all(T.RAYONS_DEX3[m] <= bout for m in ("hand_thumb", "hand_index", "hand_middle")))
check(f"Main caoutchouc (bosse de {1000 * r_bosse:.1f} mm, Hertz sous 10 N, 2 à 8 MPa) : leviers "
      f"{', '.join(f'{1000 * v:.2f}' for v in leviers_caoutchouc)} mm ; rayon pris 0,5 mm, sous le "
      f"plus petit", all(r <= min(leviers_caoutchouc) for r in T.RAYONS_CAOUTCHOUC.values()))
check("Rayons ramenés au facteur de PhysX s'il dépasse 1 (divisés), jamais grossis",
      T.rayons_physx({"a": 0.003}, 1.5) == {"a": 0.002} and T.rayons_physx({"a": 0.003}, 0.6) == {"a": 0.003}
      and T.rayons_physx({"a": 0.003}, None) == {"a": 0.003})

section("3. Le banc minimal W8 : cas, théorie, outil, lecture")
cas = T.cas_banc()
noms = [c["nom"] for c in cas]
check(f"{len(cas)} montages aux noms distincts : outil, plaque, sphère (sans rayon, 3 mm, 10 mm, rayon "
      f"sur le carton seul), paume Dex3 et main caoutchouc (sans rayon, avec le leur)",
      len(cas) == 11 and len(set(noms)) == 11 and cas[0]["forme"] is None
      and {c["forme"] for c in cas[1:]} == {"plaque", "sphère", "paume Dex3", "main caoutchouc"}
      and sum(1 for c in cas if c["rayon_carton"] > 0) == 1)
th = {c["nom"]: T.theorie(c) for c in cas}
check(f"Théorie, deux contacts à 10 N, μ 0,8 : plaque {th['plaque, sans rayon']:.3f} N·m (pression "
      f"uniforme sur 8 × 8 cm) ; sphère 3 mm {th['sphère, 3 mm']:.3f} (μ N r) ; 10 mm "
      f"{th['sphère, 10 mm']:.3f} ; rien attendu sans rayon sur un point",
      abs(th["plaque, sans rayon"] - 0.4898) < 1e-3 and abs(th["sphère, 3 mm"] - 0.048) < 1e-9
      and abs(th["sphère, 10 mm"] - 0.16) < 1e-9 and th["sphère, sans rayon"] is None
      and abs(th["sphère, 3 mm sur le carton seul"] - 0.048) < 1e-9)
inertie = 0.5 * (0.2 ** 2 + 0.2 ** 2) / 12.0
attendu = 0.5 * T.COUPLE_OUTIL_NM / inertie * T.DUREE_OUTIL_S ** 2
ok = [T.controle_outil(v, inertie)[0] for v in (attendu, 0.9 * attendu, 1.2 * attendu, None)]
check(f"Outil : le carton libre doit tourner de ½ C t² / I ({math.degrees(attendu):.2f}°) à 15 % près",
      ok == [True, True, False, False], str(ok))


def mesures(**v):
    base = {"sphère, sans rayon": 0.005, "sphère, 3 mm": 0.050, "sphère, 10 mm": 0.165,
            "sphère, 3 mm sur le carton seul": 0.049, "paume Dex3, sans rayon": 0.004,
            "paume Dex3, 3 mm": 0.046, "plaque, sans rayon": 0.62}
    base.update(v)
    return {k: {"retenu": x} for k, x in base.items() if x is not None}


c1, f1, r1, l1 = T.verdict(mesures())
c2, _, _, l2 = T.verdict(mesures(**{"sphère, sans rayon": 0.06}))
c3, _, r3, _ = T.verdict(mesures(**{"sphère, 10 mm": 0.051}))
_, _, r4, l4 = T.verdict(mesures(**{"sphère, 3 mm sur le carton seul": 0.004}))
c5, f5, _, l5 = T.verdict(mesures(**{"sphère, 10 mm": None}))
check(f"Confirmée : rien sans rayon, μ N r avec (facteur {f1:.2f}), proportionnel au rayon ; règle "
      f"« le plus grand » quand le carton seul en porte un ({r1})",
      c1 is True and abs(f1 - 1.03) < 0.05 and r1 == "max" and "CONFIRMÉE" in l1[-1])
check("Infirmée : un point qui retient sans rayon, ou un rayon qui n'y change rien ; règle « le plus "
      "petit » vue ; non jugée sans les trois cas de la sphère",
      c2 is False and "INFIRMÉE" in l2[-1] and c3 is False and r4 == "min"
      and any("le plus petit" in ligne for ligne in l4) and c5 is None and "NON JUGÉE" in l5[-1])
with tempfile.TemporaryDirectory() as d:
    chemin = Path(d) / T.FICHIER_W8
    T.ecrire_resultat(chemin, c1, 1.25, "min", mesures())
    lu = T.lire_resultat(chemin)
    manque = T.lire_resultat(Path(d) / "absent.json")
check(f"Résultat de W8 relu par W7 ({lu[2]}) ; absent : facteur 1, rayon sur les mains seules",
      lu[0] == 1.25 and lu[1] == "min" and manque[:2] == (None, None) and "pas lu" in manque[2])

section("4. Maillages")
tri = np.array([[[0, 0, 0], [1, 0, 0], [0, 1, 0]], [[1, 0, 0], [1, 1, 0], [0, 1, 0]]], dtype=float)
with tempfile.TemporaryDirectory() as d:
    binaire = Path(d) / "b.stl"
    with open(binaire, "wb") as f:
        f.write(b"\0" * 80 + struct.pack("<I", len(tri)))
        for t in tri:
            f.write(struct.pack("<3f", 0, 0, 1) + struct.pack("<9f", *t.reshape(-1)) + b"\0\0")
    texte = Path(d) / "t.stl"
    texte.write_text("solid t\n" + "".join(
        "facet normal 0 0 1\n outer loop\n" + "".join(f"  vertex {x} {y} {z}\n" for x, y, z in t)
        + " endloop\nendfacet\n" for t in tri) + "endsolid t\n", encoding="ascii")
    sb, tb = T.lire_stl(binaire)
    st, tt = T.lire_stl(texte)
check("STL binaire et texte : 4 sommets fusionnés, 2 triangles, les mêmes",
      sb.shape == (4, 3) and tb.shape == (2, 3) and np.allclose(sb, st) and np.array_equal(tb, tt))
pts = np.array([[0, -0.0200, 0.01], [0, -0.0201, -0.01], [0, -0.0150, 0], [0.05, 0.0, 0]])
s_ = T.sommet_contact(pts, np.array([0.0, -1.0, 0.0]))
check("Point de contact d'une forme : le centre de ses sommets les plus avancés (0,3 mm près)",
      np.allclose(s_, [0.0, -0.02005, 0.0]))

section("5. W8, son lancement, et les rayons posés par les bancs")
W8 = (RACINE / "sim" / "validation" / "test_isaac_w8_torsion.py").read_text(encoding="utf-8")
check("W8 : carton et formes sans pesanteur, formes poussées de 10 N sur une glissière, couple par "
      "PhysxForceAPI, rapport de contact, essai de couple de W7, rayons posés par regler_torsion "
      "avant world.reset(), résultat écrit pour W7, verdicts dits",
      "CreateDisableGravityAttr().Set(True)" in W8 and "PrismaticJoint.Define(" in W8
      and 'CreateAxisAttr("Y")' in W8 and "PhysxForceAPI.Apply(" in W8 and "T.SERRAGE_N" in W8
      and "PhysxContactReportAPI.Apply(" in W8 and "B.EssaiCouple(" in W8
      and W8.find("T.regler_torsion(") < W8.find("\n    world.reset()\n") and "T.ecrire_resultat(" in W8
      and "BANC DE TORSION : " in W8 and "HYPOTHÈSE : " in W8 and "T.controle_outil(" in W8
      and 'CreateApproximationAttr().Set("convexHull")' in W8)
compile(W8, "test_isaac_w8_torsion.py", "exec")
LP_CHEMIN = RACINE / "deploy" / "machine_gpu" / "lancer_posture.sh"
LP = LP_CHEMIN.read_text(encoding="utf-8")
refus = [subprocess.run(["bash", str(LP_CHEMIN), *a.split()], capture_output=True, text=True)
         for a in ("--torsion --prise", "--torsion --mains dex3", "--torsion --frottement-mains 1.2")]
check("lancer_posture.sh --torsion lance W8 (torsion_w8.log, .csv, .json gardé pour W7) ; seul : "
      "refusé avec --prise, --mains dex3 ou --frottement-mains ; bash valide",
      "test_isaac_w8_torsion.py" in LP and "torsion_w8.json" in LP and "torsion_w8.csv" in LP
      and all(r.returncode == 1 and "--torsion se lance seul" in r.stdout for r in refus)
      and subprocess.run(["bash", "-n", str(LP_CHEMIN)]).returncode == 0)
W7 = (RACINE / "sim" / "validation" / "test_isaac_w7_dex3_prise.py").read_text(encoding="utf-8")
BP = (RACINE / "sim" / "validation" / "banc_prise.py").read_text(encoding="utf-8")
prep = BP[BP.find("def preparer_scene("):BP.find("def tables_t1(")]
check("W7 : rayons des mains Dex3-1 (RAYONS_DEX3, ramenés au facteur de W8) posés avant world.reset() ; "
      "T1 et posture : ceux des mains caoutchouc, dans la préparation commune, avant world.reset()",
      "T.regler_torsion(" in W7 and "T.RAYONS_DEX3" in W7 and "T.lire_resultat(" in W7
      and W7.find("T.regler_torsion(") < W7.find("\n    world.reset()\n")
      and "torsion_caoutchouc(stage)" in prep
      and prep.find("mains_caoutchouc(stage)") < prep.find("torsion_caoutchouc(stage)")
      < prep.find("\n    world.reset()\n") and "T.RAYONS_CAOUTCHOUC" in BP)

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
