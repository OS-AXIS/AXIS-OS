"""
Critère B bloquant (décision du 16 décembre 2026, docs/validation_dex3.md
§10.4) : une prise n'est retenue pour l'essai de 4 m que si son seuil quasi
statique au serrage du port atteint aussi 0,26 N·m (2 × 0,13), en plus du
compté (critère A, banc_dex3_prise.choisir, inchangé).
  1. banc_dex3_prise.critere_b : après choisir, la prise qui ne passe pas B
     n'est pas retenue ; parmi celles qui passent A et B, la plus grande
     marge ; un seuil non mesuré ne passe pas ; aucune si choisir n'en
     retenait aucune ;
  2. W7 : le seuil compté de chaque prise de dex3.PRISES (au plus celui du
     premier essai, comme le compté), et critere_b appliqué après choisir.
"""
import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(RACINE / "sim" / "validation"))

import banc_dex3_prise as B  # noqa: E402

FAIL = 0
SEUIL = B.CRITERE * B.POUSSEE_PAS_NM


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def choix_ab(mesures, seuils):
    return B.critere_b(*B.choisir(mesures), mesures, seuils)


section(f"1. Critère B, bloquant : seuil quasi statique d'au moins {SEUIL:.2f} N·m")
c, l_ = choix_ab({"D": {"port": 0.266}}, {"D": {"port": 0.14}})
check(f"D comptée 0,266 (A passe), seuil 0,14 (B non) : aucune prise retenue, dit ({l_[-1]})",
      c is None and "ne passe pas B" in l_[-1] and any("0.140 N·m" in x for x in l_))
c, l_ = choix_ab({"D": {"port": 0.30}}, {"D": {"port": 0.27}})
check(f"A et B passent : retenue ({l_[-1]})", c == "D" and "A et B passés" in l_[-1])
c, l_ = choix_ab({"A": {"port": 0.40}, "D": {"port": 0.30}}, {"A": {"port": 0.20}, "D": {"port": 0.28}})
check("La meilleure sur A ne passe pas B, l'autre passe les deux : l'autre est retenue",
      c == "D" and B.choisir({"A": {"port": 0.40}, "D": {"port": 0.30}})[0] == "A")
c, l_ = choix_ab({"D": {"port": 0.30}}, {"D": {"port": None}})
check("Seuil non mesuré : ne passe pas B", c is None and any("pas mesuré" in x for x in l_))
c, l_ = choix_ab({"D": {"port": 0.20}}, {"D": {"port": 0.50}})
check("Aucune prise ne passe A : aucune, même avec un seuil haut", c is None)
c, l_ = B.critere_b(None, [], {"D": {"port": 0.30}}, {"D": {"port": 0.30}})
check("Banc non mesuré (choisir pas appelé) : B n'en retient aucune", c is None)
_, l_a = B.choisir({"D": {"port": 0.30}})
_, l_ab = B.critere_b("D", l_a, {"D": {"port": 0.30}}, {"D": {"port": 0.30}})
check("Les lignes de choisir (critère A) restent, B s'y ajoute", l_ab[:len(l_a)] == l_a
      and len(l_ab) > len(l_a))

section("2. W7 : le seuil compté de chaque prise, B après choisir")
W7 = (RACINE / "sim" / "validation" / "test_isaac_w7_dex3_prise.py").read_text(encoding="utf-8")
i_choix = W7.find("B.choisir(mesures)")
i_b = W7.find("B.critere_b(choix, lignes, mesures, seuils_mesures)")
check("critere_b appliqué juste après choisir, sur les prises de dex3.PRISES seulement (les variantes "
      "ont leur bilan à part)", -1 < i_choix < i_b and "if variante is None:" in W7
      and "seuils_mesures.setdefault(nom_prise, {})[niveau] = s_" in W7)
check("Le seuil compté : au plus celui du premier essai quand le second n'a pas eu à redresser "
      "(comme le compté)", "s_ = min(s_, premier[\"seuil\"])" in W7)
compile(W7, "test_isaac_w7_dex3_prise.py", "exec")

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
