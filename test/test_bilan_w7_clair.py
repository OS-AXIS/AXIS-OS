"""
Le verdict du banc W7, sans contradiction (essai W7 du 16 décembre 2026 :
« prise retenue pour l'essai de 4 m : D (0.290 N·m) » imprimé avant les lignes
du critère B, puis « PRISE POUR L'ESSAI DE 4 M : AUCUNE (rapport avant B) »).

Le critère B est bloquant (16/12) : le choix sur le compté seul (choisir,
critère A) ne retient plus rien ; il dit quelle prise passe A et qu'elle reste
à passer B. Seul critere_b dit la prise retenue, et la dernière ligne de W7
dit pourquoi il n'y en a aucune.
  1. A passe, B non : aucune ligne ne dit une prise retenue ; la dernière dit
     qu'aucune ne passe A et B ;
  2. A et B passent : une seule ligne dit la prise retenue, la dernière ;
  3. W7 : le verdict final dit « aucune prise ne passe A et B », plus le
     « rapport avant B » ambigu (la prise B d'avant, pas le critère B).
"""
import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(RACINE / "sim" / "validation"))

import banc_dex3_prise as B  # noqa: E402

FAIL = 0


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def bilan(mesures, seuils):
    return B.critere_b(*B.choisir(mesures), mesures, seuils)


section("1. Le W7 du 16/12 : D passe A (0,290), pas B (0,157)")
c, lignes = bilan({"A'": {"port": 0.0}, "D": {"port": 0.290}}, {"A'": {"port": 0.038}, "D": {"port": 0.157}})
retenues = [x for x in lignes if "retenue pour l'essai de 4 m" in x and "seulement si" not in x]
check(f"Aucune ligne ne dit une prise retenue ({len(retenues)}) ; la ligne du critère A dit que D le passe "
      "et reste à passer B", c is None and not retenues
      and any(x.startswith("critère A (compté) : D le passe") and "seulement si elle passe aussi B" in x
              for x in lignes), str(lignes))
check(f"La dernière ligne dit qu'aucune ne passe A et B ({lignes[-1]})",
      lignes[-1].startswith("aucune prise ne passe A et B") and "D ne passe pas B" in lignes[-1])

section("2. A et B passent : la prise retenue, dite une fois, à la fin")
c, lignes = bilan({"D": {"port": 0.30}}, {"D": {"port": 0.27}})
retenues = [x for x in lignes if x.startswith("prise retenue")]
check(f"Une seule ligne « prise retenue … A et B passés », la dernière ({lignes[-1]})",
      c == "D" and len(retenues) == 1 and retenues[0] == lignes[-1] and "A et B passés" in lignes[-1])

section("3. Le verdict final de W7")
W7 = (RACINE / "sim" / "validation" / "test_isaac_w7_dex3_prise.py").read_text(encoding="utf-8")
check("« PRISE POUR L'ESSAI DE 4 M : … AUCUNE (aucune prise ne passe A et B : critère B bloquant) », plus "
      "« rapport avant B »", "AUCUNE (aucune prise ne passe A et B : critère B bloquant)" in W7
      and "AUCUNE (rapport avant B)" not in W7)

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
