"""
Installateur de la machine GPU (deploy/machine_gpu/installer.sh) : le
gestionnaire de paquets d'Ubuntu occupé au démarrage, et le NVIDIA Container
Toolkit vérifié, exécutés pour de bon avec de fausses commandes (aucun apt ici).

Constat (première location du 8 décembre 2026, docs/validation_port_carton.md
§25.6) : l'étape 2/9 a échoué, « Could not get lock /var/lib/apt/lists/lock …
held by process (apt-get) » — un apt-get update lancé par Ubuntu au démarrage,
que l'attente sur le seul verrou de dpkg ne voyait pas — puis « nvidia-ctk:
command not found » : l'apt-get update en échec coupait « update && install »
sans arrêter le script.
Vérifié :
  1. attendre_apt attend tant que tourne la mise à jour automatique, un
     apt-get, un apt ou un dpkg, ou qu'un de leurs verrous est tenu (le
     verrou des listes compris), en disant qui ; puis continue ;
  2. au-delà de ATTENTE_APT_MAX_S : échec net, avec un message ;
  3. installer_toolkit : un apt-get qui échoue, ou nvidia-ctk absent après
     l'installation, arrête l'installateur net, avec un message, sans rien
     configurer ; tout en place : Docker configuré et redémarré ;
  4. l'installateur attend avant chaque apt-get, et n'enchaîne plus
     « apt-get update && … ».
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


# Fausses commandes : chaque processus ou verrou reste « occupé » le nombre de
# vérifications écrit dans $ETAT/<nom> (-1 : toujours ; un fichier, car
# apt_occupe tourne dans un sous-shell) ; sleep avance l'horloge de bash
# (SECONDS) sans attendre ; sudo lance la commande ; le reste est journalisé.
FAUX = r'''
ETAT=$(mktemp -d)
trap 'rm -rf "$ETAT"' EXIT
occupe() { local f="$ETAT/$1" v; [ -f "$f" ] || return 1; v=$(cat "$f")
  if [ "$v" = -1 ]; then return 0; fi
  if [ "$v" -gt 0 ]; then echo $((v - 1)) > "$f"; return 0; fi; return 1; }
pgrep() { local nom="${@: -1}"; occupe "${nom//-/_}"; }
fuser() { local v="$1"; v="${v//\//_}"; v="${v//-/_}"; v="${v//./_}"; occupe "$v"; }
sleep() { SECONDS=$((SECONDS + $1)); }
sudo() { "$@"; }
curl() { :; }
gpg() { :; }
tee() { cat >/dev/null; }
apt-get() { echo "apt-get $*" >> "$JOURNAL"; if [ "$1" = update ]; then return "${RC_UPDATE:-0}"; fi; return "${RC_INSTALL:-0}"; }
systemctl() { echo "systemctl $*" >> "$JOURNAL"; }
'''


def lancer(script, journal):
    """(code de sortie, sortie, journal des fausses commandes)."""
    journal.write_text("")
    r = subprocess.run(["bash", "-c", f"set -euo pipefail\nJOURNAL={journal}\n{FAUX}\n"
                        f"{fonction('apt_occupe')}\n{fonction('attendre_apt')}\n"
                        f"{fonction('installer_toolkit')}\n{script}"],
                       capture_output=True, text=True, timeout=30)
    return r.returncode, r.stdout + r.stderr, journal.read_text()


JOURNAL = Path(subprocess.run(["mktemp"], capture_output=True, text=True).stdout.strip())

section("1. Le gestionnaire de paquets occupé : attente, en disant qui")
code, sortie, _ = lancer('echo 3 > "$ETAT/apt_get"\nattendre_apt\necho SUITE', JOURNAL)
check(f"Un apt-get lancé au démarrage, encore là 3 fois : attente, puis la suite (« "
      f"{sortie.splitlines()[0] if sortie else ''} »)",
      code == 0 and sortie.count("attente") == 3 and "(apt-get)" in sortie and "SUITE" in sortie,
      sortie)
code, sortie, _ = lancer('echo 2 > "$ETAT/_var_lib_apt_lists_lock"\nattendre_apt\necho SUITE', JOURNAL)
check("Le verrou des listes d'apt tenu (l'essai : « Could not get lock /var/lib/apt/lists/lock ») : "
      "vu, attendu", code == 0 and "verrou /var/lib/apt/lists/lock" in sortie
      and sortie.count("attente") == 2 and "SUITE" in sortie, sortie)
code, sortie, _ = lancer('echo 1 > "$ETAT/unattended_upgr"\necho 1 > "$ETAT/dpkg"\nattendre_apt\n'
                         "echo SUITE", JOURNAL)
check("La mise à jour automatique, puis dpkg : attendus l'un après l'autre",
      code == 0 and "(unattended-upgr)" in sortie and "(dpkg)" in sortie and "SUITE" in sortie,
      sortie)

section("2. Toujours occupé : échec net après le délai maximal")
code, sortie, _ = lancer('echo -1 > "$ETAT/apt_get"\nATTENTE_APT_MAX_S=120\nattendre_apt\n'
                         "echo SUITE", JOURNAL)
check(f"apt-get toujours là après 2 min : « {[l for l in sortie.splitlines() if 'ÉCHEC' in l][:1]} », "
      f"l'installateur s'arrête (code {code})",
      code == 1 and "ÉCHEC" in sortie and "toujours occupé (apt-get)" in sortie
      and "après" in sortie and "SUITE" not in sortie and sortie.count("attente") == 12, sortie)

section("3. Le NVIDIA Container Toolkit vérifié")
code, sortie, journal = lancer("RC_UPDATE=100\ninstaller_toolkit\necho SUITE", JOURNAL)
check("apt-get update en échec : arrêt net, avec un message, sans installer ni configurer",
      code == 1 and "ÉCHEC : apt-get update" in sortie and "install" not in journal
      and "systemctl" not in journal and "SUITE" not in sortie, sortie + journal)
code, sortie, journal = lancer("installer_toolkit\necho SUITE", JOURNAL)
check("Installé mais nvidia-ctk introuvable (l'essai : « nvidia-ctk: command not found ») : arrêt "
      "net, avec un message, Docker ni configuré ni redémarré",
      code == 1 and "nvidia-ctk introuvable" in sortie and "systemctl" not in journal
      and "SUITE" not in sortie, sortie + journal)
code, sortie, journal = lancer('nvidia-ctk() { echo "nvidia-ctk $*" >> "$JOURNAL"; }\n'
                               "installer_toolkit\necho SUITE", JOURNAL)
check("Tout en place : nvidia-ctk configure Docker, Docker redémarré, la suite",
      code == 0 and "nvidia-ctk runtime configure --runtime=docker" in journal
      and "systemctl restart docker" in journal and "SUITE" in sortie, sortie + journal)

section("4. Dans l'installateur")
lignes = INSTALLER.splitlines()
apt = [i for i, l in enumerate(lignes) if re.search(r"\bsudo apt-get (update|install)", l)]
sans_attente = [lignes[i].strip() for i in apt
                if not any("attendre_apt" in lignes[j] for j in range(max(0, i - 3), i + 1))]
check(f"Chacun des {len(apt)} apt-get précédé d'attendre_apt",
      apt and not sans_attente, f"{sans_attente}")
check("Plus aucun « apt-get update … && … » : une mise à jour en échec arrête l'installateur",
      not re.search(r"apt-get update[^\n|]*&&", INSTALLER))
check("Les étapes 1 et 2 attendent avec attendre_apt ; l'étape 2 installe le toolkit par "
      "installer_toolkit", INSTALLER.count("\nattendre_apt\n") >= 2
      and re.search(r"then\n\s+installer_toolkit\n", INSTALLER) is not None)
JOURNAL.unlink()

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)
