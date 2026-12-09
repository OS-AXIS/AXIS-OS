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
#
# Résultats dans ~/videos : posture_AAAAMMJJ_HHMM.log (journal, verdict
# « BANC DE POSTURE : PASSÉ » ou « ÉCHOUÉ » et ses raisons),
# posture_AAAAMMJJ_HHMM.csv (un palier par ligne : accepté ou refusé par l'OS,
# marge d'équilibre prévue, inclinaison et vitesse angulaire du bassin lues
# par la centrale inertielle, glissement des pieds) et posture.mp4.
set -euo pipefail
CONTENEUR="isim-isaac-sim-1"
V=/isaac-sim/videos
MAINS="paumes"; RECUPERER=""
while [ $# -gt 0 ]; do
  case "$1" in
    --mains) MAINS="${2:-}"; if [ $# -ge 2 ]; then shift 2; else shift; fi ;;
    --recuperer) RECUPERER=1; shift ;;
    *) echo "Option inconnue : $1 (--mains paumes|dex3, --recuperer)"; exit 1 ;;
  esac
done
case "$MAINS" in
  paumes) TEST=test_isaac_w5_gr00t_posture.py; NOM=posture
          LOG=posture.log; FINI=posture.fini; CSV=posture.csv; MP4=posture.mp4 ;;
  dex3)   TEST=test_isaac_w6_dex3_posture.py; NOM=dex3_posture
          LOG=dex3_posture.log; FINI=dex3_posture.fini; CSV=dex3_posture.csv; MP4=dex3_posture.mp4 ;;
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
  sudo docker exec -d "$CONTENEUR" bash -c "mkdir -p $V && /isaac-sim/python.sh -u \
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
  echo "--- bilan ---"
  sed -n '/RÉSULTATS /,/Résultats :/p' "$HOME/videos/${NOM}_$H.log" 2>/dev/null
else
  echo "Le banc tourne encore. Reprendre : bash ~/AXIS-OS/deploy/machine_gpu/lancer_posture.sh --mains $MAINS --recuperer"
fi
