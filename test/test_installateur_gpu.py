"""
Installateur de la machine GPU (deploy/machine_gpu/installer.sh) : les
pré-téléchargements des modèles et le GPU du conteneur, exécutés pour de bon
avec un faux `sudo` (aucun Docker ici).

Constat (essai GPU du 4 décembre 2026, docs/validation_port_carton.md §21.5) :
  - le pré-téléchargement d'OWL-ViT figé deux fois plus de 15 min, réseau en
    état ; avec HF_HUB_DISABLE_XET=1, téléchargé en 29 s ;
  - l'installateur relancé alors que le conteneur tournait : le conteneur
    avait perdu le GPU (« Failed to initialize NVML: Unknown Error »,
    PyTorch GPU : False) ; `systemctl disable --now` de l'étape 1 recharge
    systemd, ce qui retire à un conteneur lancé ses droits sur le GPU.
Vérifié :
  1. les trois modèles passent par pretelecharger : HF_HUB_DISABLE_XET=1
     passé au conteneur, au plus DELAI_TELECHARGEMENT_S compté dans le
     conteneur ; délai dépassé (124, ou 137 tué) : échec clair, l'installateur
     s'arrête ; autre erreur : échec avec son code ;
  2. l'étape 1 ne recharge plus systemd (--no-reload) ;
  3. à la fin, le GPU vu DANS le conteneur (nvidia-smi et PyTorch) ; perdu :
     le conteneur redémarré puis revérifié ; toujours perdu : échec net.
"""
import re
import subprocess
import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parents[1]
INSTALLER = (RACINE / "deploy/machine_gpu/installer.sh").read_text(encoding="utf-8")
FAIL = 0


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}")
    if not cond:
        FAIL += 1
        if detail:
            print(f"      {detail}")


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def fonction(nom):
    """Le texte de la fonction bash `nom` de l'installateur (jusqu'à son « } »)."""
    m = re.search(rf"^{nom}\(\) {{.*?^}}$", INSTALLER, re.M | re.S)
    return m.group(0) if m else f"{nom}() {{ echo 'ABSENTE'; exit 99; }}"


def bash(script):
    """(code de sortie, sortie) du script lancé avec les options de l'installateur."""
    r = subprocess.run(["bash", "-c", "set -euo pipefail\n" + script], capture_output=True,
                       text=True, timeout=30)
    return r.returncode, r.stdout + r.stderr


section("1. Pré-téléchargements : HF_HUB_DISABLE_XET=1 et délai maximal")
PRE = fonction("pretelecharger")
for modele in ("OWL-ViT", "OWLv2", '"SAM 2.1"'):
    check(f"{modele} pré-téléchargé par pretelecharger", f"\npretelecharger {modele} " in INSTALLER)
check("Plus aucun pré-téléchargement direct (dans … from_pretrained)",
      not re.search(r"^dans /isaac-sim/python\.sh -c \"from transformers", INSTALLER, re.M))
FAUX = 'sudo() { printf "%s|" "$@" > "$TRACE"; return "$RC"; }\nCONTENEUR=isim\n'
for rc, attendu in ((0, 0), (124, 1), (137, 1), (1, 1)):
    trace = Path(subprocess.run(["mktemp"], capture_output=True, text=True).stdout.strip())
    code, sortie = bash(f'TRACE={trace}; RC={rc}; DELAI_TELECHARGEMENT_S=600\n{FAUX}{PRE}\n'
                        'pretelecharger OWL-ViT "print(1)"\necho SUITE')
    appel = trace.read_text().split("|")
    trace.unlink()
    if rc == 0:
        check("Téléchargé : l'installateur continue ; dans le conteneur, HF_HUB_DISABLE_XET=1, "
              f"timeout 600 s ({' '.join(appel[:9])}…)",
              code == 0 and "SUITE" in sortie
              and appel[:9] == ["docker", "exec", "-e", "HF_HUB_DISABLE_XET=1", "isim", "timeout",
                                "--kill-after=30", "600", "/isaac-sim/python.sh"], sortie)
    elif rc in (124, 137):
        check(f"Délai dépassé (code {rc}) : arrêt, « {sortie.splitlines()[0] if sortie else ''} »",
              code == attendu and "SUITE" not in sortie
              and "OWL-ViT pas téléchargé en 600 s" in sortie, sortie)
    else:
        check(f"Autre erreur (code {rc}) : arrêt, avec son code",
              code == attendu and "SUITE" not in sortie and "(code 1," in sortie, sortie)

section("2. Étape 1 : systemd pas rechargé")
check("systemctl disable --now --no-reload (unattended-upgrades, apt-daily…)",
      "systemctl disable --now --no-reload unattended-upgrades" in INSTALLER
      and not re.search(r"systemctl disable --now (?!--no-reload)", INSTALLER))

section("3. À la fin : le GPU vu DANS le conteneur, redémarré sinon")
debut = INSTALLER.find(fonction("gpu_du_conteneur"))
fin = INSTALLER.find("echo \"GPU du conteneur", debut)
VERIF = INSTALLER[debut:INSTALLER.find("\n", fin) + 1] if debut >= 0 and fin >= 0 else "exit 99"
check("Vérification après la dernière étape (9/9)",
      0 <= INSTALLER.find('etape "9/9') < debut)
FAUX_GPU = """CONTENEUR=isim
dans() {
  if [ "$GPU" = 1 ]; then echo "GPU 0: NVIDIA (UUID: x)"; return 0; fi
  echo "Failed to initialize NVML: Unknown Error"; return 255
}
sudo() { echo "$@" >> "$TRACE"; if [ "$2" = restart ]; then GPU=$APRES; fi; }
sleep() { :; }
"""
for gpu, apres, attendu, quoi in ((1, 1, 0, "GPU vu : rien à faire"),
                                   (0, 1, 0, "GPU perdu, retrouvé au redémarrage du conteneur"),
                                   (0, 0, 1, "GPU perdu, toujours perdu : échec net")):
    trace = Path(subprocess.run(["mktemp"], capture_output=True, text=True).stdout.strip())
    code, sortie = bash(f"TRACE={trace}; GPU={gpu}; APRES={apres}\n{FAUX_GPU}{VERIF}\necho FINI")
    redemarre = "docker restart isim" in trace.read_text()
    trace.unlink()
    check(f"{quoi} (code {code}, {'redémarré' if redemarre else 'pas redémarré'})",
          code == attendu and redemarre == (gpu == 0)
          and (("FINI" in sortie and "PyTorch le voit" in sortie) if attendu == 0
               else ("FINI" not in sortie and "ne voit toujours pas le GPU" in sortie
                     and "Failed to initialize NVML" in sortie)), sortie)

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)
