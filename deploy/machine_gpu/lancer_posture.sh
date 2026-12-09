#!/usr/bin/env bash
# Banc de la posture GR00T WBC : torse penché de 0 à 0,35 rad par paliers,
# bassin abaissé de 0 à 10 cm, robot immobile, sans puis avec le carton T1
# (1 kg) aux mains, pris par l'OS comme en T1, simulé dans Isaac Sim (le
# simulateur de robotique de NVIDIA) sur la machine GPU louée. Le test est
# sim/validation/test_isaac_w5_gr00t_posture.py (avec banc_posture.py et
# banc_prise.py), copié dans le conteneur par copier_code.sh.
# La pesée du carton se sert de la calibration de charge du robot du banc,
# faite par T1 (lancer_t1.sh) et gardée à son profil ; sans elle, l'OS le dit.
# Décision de revue : l'app de tri ne se penche pas tant que ce banc n'est pas
# passé (docs/validation_port_carton.md, §9).
#
#   bash lancer_posture.sh               lance le banc (~2 min simulées), suit
#                                        son journal, récupère ses résultats
#   bash lancer_posture.sh --recuperer   suit et récupère seulement (le banc
#                                        tourne déjà, ou vient de finir)
#   --mains paumes (défaut) | dex3       les mains du robot : paumes
#                                        caoutchouc, le banc ci-dessus,
#                                        inchangé ; dex3 : le banc W6
#                                        (test_isaac_w6_dex3_posture.py), le
#                                        G1 avec mains Dex3-1 debout, 4 m de
#                                        marche, mains ouvertes puis fermées à
#                                        vide, tout hors limites journalisé
#                                        (docs/validation_dex3.md) ; résultats
#                                        dex3_posture_AAAAMMJJ_HHMM.log et .csv,
#                                        dex3_posture.mp4
#   --mains dex3 --prise                 le banc statique de la prise Dex3-1 (W7,
#                                        test_isaac_w7_dex3_prise.py, étape 3a) :
#                                        prises A et A', serrages du port de
#                                        l'OS et 12 N, couple croissant jusqu'au
#                                        glissement ; la condition de l'essai de
#                                        4 m (docs/validation_dex3.md, §7) ;
#                                        résultats dex3_prise_AAAAMMJJ_HHMM.log
#                                        et .csv, dex3_prise.mp4
#   --frottement-mains 1.2               avec --prise : frottement des mains
#                                        Dex3-1 (0,8 par défaut, celui que l'OS
#                                        suppose ; 1,2 : celui des paumes
#                                        caoutchouc des bancs)
#   --torsion                            le banc minimal du frottement de
#                                        torsion dans PhysX (W8,
#                                        test_isaac_w8_torsion.py), sans robot :
#                                        plaque, sphère, paume Dex3-1 et main
#                                        caoutchouc serrées à 10 N, couple
#                                        croissant autour de la normale, sans
#                                        puis avec rayon de torsion
#                                        (docs/validation_dex3.md, §8) ;
#                                        torsion_w8_AAAAMMJJ_HHMM.log et .csv,
#                                        torsion_w8.json (lu par W7 : à lancer
#                                        AVANT --mains dex3 --prise)
#   --contact                            W8, jeu « orientation » : la main
#                                        caoutchouc posée à plat, comme au T1
#                                        (inclinée de 12°), redressée, puis
#                                        inclinée de 3 et 6° ; la paume Dex3-1
#                                        à plat et inclinée de 3° ; même
#                                        serrage et même essai de couple
#                                        (docs/validation_dex3.md, §9) ;
#                                        contact_w8_AAAAMMJJ_HHMM.log et .csv
#
# Résultats dans ~/videos : posture_AAAAMMJJ_HHMM.log (journal, verdict
# « BANC DE POSTURE : PASSÉ » ou « ÉCHOUÉ » et ses raisons),
# posture_AAAAMMJJ_HHMM.csv (un palier par ligne : accepté ou refusé par l'OS,
# marge d'équilibre prévue, inclinaison et vitesse angulaire du bassin lues
# par la centrale inertielle, glissement des pieds) et posture.mp4.
set -euo pipefail
CONTENEUR="isim-isaac-sim-1"
V=/isaac-sim/videos
MAINS="paumes"; RECUPERER=""; PRISE=""; FROTTEMENT=""; TORSION=""; JEU=""
while [ $# -gt 0 ]; do
  case "$1" in
    --mains) MAINS="${2:-}"; if [ $# -ge 2 ]; then shift 2; else shift; fi ;;
    --recuperer) RECUPERER=1; shift ;;
    --prise) PRISE=1; shift ;;
    --frottement-mains) FROTTEMENT="${2:-}"; if [ $# -ge 2 ]; then shift 2; else shift; fi ;;
    --torsion) TORSION=1; shift ;;
    --contact) TORSION=1; JEU=orientation; shift ;;
    *) echo "Option inconnue : $1 (--mains paumes|dex3, --prise, --frottement-mains, --torsion, --contact, --recuperer)"
       exit 1 ;;
  esac
done
if [ -n "$TORSION" ] && { [ -n "$PRISE" ] || [ "$MAINS" != "paumes" ] || [ -n "$FROTTEMENT" ]; }; then
  echo "--torsion se lance seul (banc sans robot), puis : --mains dex3 --prise ; --contact de même"
  exit 1
fi
if [ -n "$PRISE" ] && [ "$MAINS" != "dex3" ]; then
  echo "Le banc statique de prise (--prise) est celui des mains Dex3-1 : --mains dex3 --prise"
  exit 1
fi
if [ -n "$FROTTEMENT" ] && { [ -z "$PRISE" ] || ! [[ "$FROTTEMENT" =~ ^[0-9]+([.][0-9]+)?$ ]]; }; then
  echo "--frottement-mains : un nombre (ex. 1.2), avec --mains dex3 --prise"
  exit 1
fi
case "$MAINS" in
  paumes) if [ -n "$JEU" ]; then
            TEST=test_isaac_w8_torsion.py; NOM=contact_w8
            LOG=contact_w8.log; FINI=contact_w8.fini; CSV=contact_w8.csv; MP4=contact_w8.mp4
          elif [ -n "$TORSION" ]; then
            TEST=test_isaac_w8_torsion.py; NOM=torsion_w8
            LOG=torsion_w8.log; FINI=torsion_w8.fini; CSV=torsion_w8.csv; MP4=torsion_w8.mp4
          else
            TEST=test_isaac_w5_gr00t_posture.py; NOM=posture
            LOG=posture.log; FINI=posture.fini; CSV=posture.csv; MP4=posture.mp4
          fi ;;
  dex3)   if [ -n "$PRISE" ]; then
            TEST=test_isaac_w7_dex3_prise.py; NOM=dex3_prise
            LOG=dex3_prise.log; FINI=dex3_prise.fini; CSV=dex3_prise.csv; MP4=dex3_prise.mp4
          else
            TEST=test_isaac_w6_dex3_posture.py; NOM=dex3_posture
            LOG=dex3_posture.log; FINI=dex3_posture.fini; CSV=dex3_posture.csv; MP4=dex3_posture.mp4
          fi ;;
  *) echo "Mains inconnues : « $MAINS » (paumes ou dex3)"; exit 1 ;;
esac
if [ -z "$RECUPERER" ]; then
  # Anciens tests encore en cours : arrêtés d'abord (voir lancer_t1.sh).
  if sudo docker exec "$CONTENEUR" pgrep -f test_isaac_ >/dev/null 2>&1; then
    echo "Arrêt des anciens tests encore en cours dans le conteneur…"
    sudo docker exec "$CONTENEUR" pkill -f test_isaac_ || true
    sleep 5
  fi
  # La carte graphique doit être visible DANS le conteneur (voir lancer_t1.sh).
  if ! sudo docker exec "$CONTENEUR" nvidia-smi -L >/dev/null 2>&1; then
    echo "Le conteneur ne voit pas la carte graphique — redémarrage du conteneur…"
    sudo docker restart "$CONTENEUR" >/dev/null
    sleep 10
    if ! sudo docker exec "$CONTENEUR" nvidia-smi -L >/dev/null 2>&1; then
      echo "ERREUR : toujours pas de carte graphique dans le conteneur. Redémarre l'instance"
      echo "depuis la page Vast.ai (Reboot), puis relance ce script."
      exit 1
    fi
  fi
  bash "$HOME/AXIS-OS/deploy/machine_gpu/copier_code.sh"
  sudo docker exec "$CONTENEUR" rm -f "$V/$LOG" "$V/$FINI" "$V/$CSV"
  # Détaché (docker exec -d) : une connexion SSH coupée n'arrête pas le banc.
  sudo docker exec -d -e AXIS_W7_FROTTEMENT_MAINS="$FROTTEMENT" -e AXIS_W8_JEU="$JEU" "$CONTENEUR" \
    bash -c "mkdir -p $V && /isaac-sim/python.sh -u \
    /isaac-sim/axis_os/$TEST > $V/$LOG 2>&1; touch $V/$FINI"
  echo "Banc lancé en arrière-plan (il continue même si tu te déconnectes)."
  sleep 3
fi
# Suivi du journal jusqu'à la fin du banc (comme suivre_t1.sh) ; Ctrl+C coupe
# l'affichage, pas le banc : reprendre avec --recuperer.
sudo docker exec "$CONTENEUR" bash -c "
  until [ -f $V/$FINI ]; do sleep 2; done &
  tail -n +1 -f --pid=\$! $V/$LOG" \
  | grep --line-buffered -v -e "ext:" -e "Warning" -e "cudainterop" || true
mkdir -p "$HOME/videos"
H=$(date +%Y%m%d_%H%M)
sudo docker cp "$CONTENEUR:$V/$LOG" "$HOME/videos/${NOM}_$H.log" 2>/dev/null \
  && echo "Journal : $HOME/videos/${NOM}_$H.log"
if sudo docker exec "$CONTENEUR" test -f "$V/$FINI"; then
  sudo docker cp "$CONTENEUR:$V/$CSV" "$HOME/videos/${NOM}_$H.csv" 2>/dev/null \
    && echo "Relevé : $HOME/videos/${NOM}_$H.csv"
  sudo docker cp "$CONTENEUR:$V/$MP4" "$HOME/videos/" 2>/dev/null \
    && echo "Vidéo : $HOME/videos/$MP4"
  if [ -n "$TORSION" ] && [ -z "$JEU" ]; then
    sudo docker cp "$CONTENEUR:$V/torsion_w8.json" "$HOME/videos/${NOM}_$H.json" 2>/dev/null \
      && echo "Résultat (lu par W7) : $HOME/videos/${NOM}_$H.json"
  fi
  echo "--- bilan ---"
  sed -n '/RÉSULTATS /,/Résultats :/p' "$HOME/videos/${NOM}_$H.log" 2>/dev/null
else
  if [ -n "$JEU" ]; then REPRISE="--contact "; else REPRISE="${TORSION:+--torsion }"; fi
  echo "Le banc tourne encore. Reprendre : bash ~/AXIS-OS/deploy/machine_gpu/lancer_posture.sh --mains $MAINS ${PRISE:+--prise }$REPRISE--recuperer"
fi
