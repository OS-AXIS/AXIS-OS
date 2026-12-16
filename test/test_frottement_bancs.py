"""
Frottement des mains dans les bancs Isaac, jamais plus favorable que la règle
de l'OS (ReglagesPrise.frottement_serrage, μ 0,8), en statique comme en
dynamique (décision du 16 décembre 2026 ; docs/validation_port_carton.md §32).

PhysX combine les frottements des deux corps en contact : en moyenne par
défaut ; « min » l'emporte sur la moyenne. Jusqu'au 16/12, les mains
caoutchouc de T1 et du banc de posture (1,2 / 1,0) et le carton (1,0 / 0,8),
en moyenne : 1,1 et 0,9. Sans GPU, sur le texte des bancs :
  1. les mains caoutchouc (banc_prise.mains_caoutchouc, préparation commune de
     T1 et du banc de posture) : FROTTEMENT_CAOUTCHOUC ≤ 0,8, statique et
     dynamique, combiné au plus petit ;
  2. les mains Dex3-1 de W7 et les formes de W8 : ≤ 0,8, au plus petit ;
  3. T1 et le banc de posture ne posent aucun autre matériau sur les mains.
"""
import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(RACINE / "sim" / "validation"))

import banc_dex3_prise as B  # noqa: E402
import banc_prise as BP_  # noqa: E402
import banc_torsion as T  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402

FAIL = 0
MU = ReglagesPrise().frottement_serrage
V = RACINE / "sim" / "validation"


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def corps(source: str, nom: str) -> str:
    """Le texte de la fonction `nom` de `source`."""
    i = source.index(f"def {nom}(")
    j = source.find("\ndef ", i + 1)
    return source[i:j if j > 0 else len(source)]


BP = (V / "banc_prise.py").read_text(encoding="utf-8")
W7 = (V / "test_isaac_w7_dex3_prise.py").read_text(encoding="utf-8")
W8 = (V / "test_isaac_w8_torsion.py").read_text(encoding="utf-8")
T1 = (V / "test_isaac_t1_tri_usine.py").read_text(encoding="utf-8")
W5 = (V / "test_isaac_w5_gr00t_posture.py").read_text(encoding="utf-8")

section(f"1. Mains caoutchouc (T1, posture) : au plus μ {MU:g}, au plus petit")
mc = corps(BP, "mains_caoutchouc")
check(f"FROTTEMENT_CAOUTCHOUC = {BP_.FROTTEMENT_CAOUTCHOUC:g}, au plus la règle de l'OS ({MU:g})",
      BP_.FROTTEMENT_CAOUTCHOUC <= MU)
check("Statique et dynamique à FROTTEMENT_CAOUTCHOUC, combinés au plus petit (« min »), sur le "
      "matériau lié aux mains",
      "static_friction=FROTTEMENT_CAOUTCHOUC" in mc and "dynamic_friction=FROTTEMENT_CAOUTCHOUC" in mc
      and 'CreateFrictionCombineModeAttr().Set("min")' in mc and "MaterialBindingAPI" in mc
      and mc.find("Set(\"min\")") < mc.find("MaterialBindingAPI"))
check("Préparation commune : mains_caoutchouc avant world.reset(), utilisée par T1 et le banc de "
      "posture", -1 < corps(BP, "preparer_scene").find("mains_caoutchouc(stage)")
      < corps(BP, "preparer_scene").find("\n    world.reset()\n") and "preparer_scene(" in T1
      and "preparer_scene(" in W5)

section(f"2. Mains Dex3-1 (W7) et formes de W8 : au plus μ {MU:g}, au plus petit")
check(f"W7 : FROTTEMENT_MAINS {B.FROTTEMENT_MAINS:g} (statique et dynamique), au plus petit",
      B.FROTTEMENT_MAINS <= MU and "static_friction=frottement" in W7
      and "dynamic_friction=frottement" in W7 and 'CreateFrictionCombineModeAttr().Set("min")' in W7)
check(f"W8 : formes à T.MU {T.MU:g} (statique et dynamique), au plus petit",
      T.MU <= MU and "static_friction=T.MU" in W8 and "dynamic_friction=T.MU" in W8
      and 'CreateFrictionCombineModeAttr().Set("min")' in W8)

section("3. Aucun autre matériau sur les mains de T1 et du banc de posture")
check("T1 et le banc de posture ne posent pas leur propre matériau sur les mains : seul celui de la "
      "préparation commune (le carton garde le sien, 1,0 / 0,8 : au plus petit avec les mains)",
      all("Materiaux/caoutchouc" not in src for src in (T1, W5)))

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
