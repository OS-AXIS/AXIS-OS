# Changelog AXIS-OS

Toutes les versions suivent [SemVer 2.0.0](https://semver.org/lang/fr/).
Voir `axis_os/__init__.py` pour la politique de version complète
(notamment : en 0.x, un changement de version MINEURE peut être
cassant — voir `SemVer.is_compatible_with()`).

Ce fichier documente les changements qui touchent le **contrat public**
du SDK (manifest, HAL, interfaces store) — pas chaque commit interne.

## [Non publié]

### Décisions du 16/12 : le frottement des bancs à la règle, les rayons de torsion retirés, le critère B bloquant

- Bancs T1 et de posture : les mains caoutchouc passent à μ 0,8 (statique et
  dynamique), combinées au plus petit (`banc_prise.FROTTEMENT_CAOUTCHOUC`),
  comme W7 et W8. Jusqu'ici, 1,2 / 1,0 en moyenne avec le carton, soit 1,1 et
  0,9 : plus favorable que la règle de l'OS. Tous les essais T1 et de posture
  passés en profitaient. L'effet est documenté (docs/validation_port_carton.md
  §32.1), et les modèles de basculement calés sur ces essais sont à recaler.
  Nouveau test : `test/test_frottement_bancs.py`.
- Rayons de torsion retirés de W7, T1 et du banc de posture : W8 les avait
  mesurés inertes. W8 seul les pose encore. `test/test_banc_torsion.py` est
  adapté, avec accord.
- Critère B bloquant pour l'essai de 4 m : seuil quasi statique ≥ 0,26 N·m.
  W7 l'applique après le choix sur le compté (`banc_dex3_prise.critere_b`,
  `test/test_critere_b.py`).
- Le port à la vitesse que le serrage tient, et pas de port en dessous de la
  vitesse utile (décision du 16/12, §32.4) :
  - la base n'est jamais plus rapide que `vitesse_qui_tient`, au plus 0,15 m/s
    (`ManipulationService.vitesse_port`, `vitesse_max_marche`) ;
  - sous `ReglagesPrise.vitesse_port_min_m_s` (0,05 m/s), la prise échoue
    « port non tenable à vitesse utile », avec la vitesse calculée, et le carton
    est reposé à sa place ;
  - API du SDK : `pick()` rend `TOO_HEAVY` pour cette nouvelle cause ;
  - nouveau test : `test/test_port_tenable.py`.
- Conséquence : dans le robot simulé, le carton T1 de 1 kg tenu par les mains
  caoutchouc est refusé (0,039 m/s calculés). Les 39 tests existants qui le
  prenaient ont été adaptés avec accord :
  - `test_port_vitesse` attend le refus sur le rejeu de 13 h 25 ;
  - les 38 autres, qui n'éprouvent pas le plancher, l'ôtent pour leur seul
    processus (`test/plancher_port.py`), la vitesse calculée restant leur
    plafond.
  - `examples/fetch` : son test nominal prend un carton de 0,5 kg ; 1 kg y
    est refusé (TOO_HEAVY).
- `ReglagesPrise.mains_a_plat` reste désactivé par défaut.

### Essais GPU du 13/12 : W7 mesure toujours, le contact du T1 relevé, le redressement vérifie sa course

- Banc W7 (prise Dex3-1) :
  - Une fois le carton levé, l'essai de couple se fait toujours. Le vrai
    chiffre, même penché, est dit à côté du verdict de la règle des 3°, qui
    seul décide du compté.
  - Si le carton penche de 3 à 6° mais s'est arrêté, une passe « redressé »
    reprend le même serrage, tourne les mains comme l'OS au port, puis
    mesure : c'est ce chiffre-là qui compte (`banc_dex3_prise.angle_redressement`,
    `tourner_cibles`).
  - Le paradoxe de D (plus on serre, plus le carton penche) a une explication
    déduite des maillages et des modèles, que le prochain W7 mesurera (ouverture
    des mains) : docs/validation_dex3.md §10.
- Banc T1 : le contact réel de chaque main est relevé pendant le port
  (`CapteursContactIsaac.geometrie`) : points, étendue, force normale,
  frottement, ancres et formes. Le frottement se lit aux ancres du rapport
  complet de PhysX (`banc_prise.releve_physx`), car l'impulsion d'un point n'en
  porte que la part normale. 11 colonnes `contact_*` dans `t1_prise.csv`, et
  des lignes au journal. La force et le point du juge sont inchangés.
- Banc W7 : le frottement de chaque partie de la main (paume, doigts, pouce),
  aux ancres, au relevé et au texte du levage, pour savoir qui porte le poids.
  Les colonnes `*_tot_n` valaient la normale.
- Banc W7, décision du débat Dex3 (docs/validation_dex3.md §10.4) :
  - variantes de D mesurées au banc seulement (`banc_dex3_prise.VARIANTES`),
    `dex3.PRISES` inchangé : D+ (index et majeur préchargés à (-0,36 ; -0,41))
    en tête, répétée, et D refermée de 4° en lacet en repli ;
  - un niveau qui suit la séquence de l'OS : levé au serrage de prise, puis
    serré au port ;
  - le seuil quasi statique de l'essai de couple, à côté du chiffre au 1° : la
    rampe mesurait un fluage (D au plancher : 0,266 au 1°, seuil ~0,14 rejoué sur
    le relevé) ; le plus petit du début et de l'arrêt de la rotation, prudent
    même sous des à-coups ;
  - l'ouverture mesurée de chaque main ;
  - critères A à E fixés avant l'essai.
- OS : avant de commencer, le redressement au port rejoue son geste sans rien
  commander (`ManipulationService._course_redressement`).
  - Course insuffisante pour remettre le carton à `redressee_deg` près : le
    geste ne part pas. L'OS dit quel bras et quelle articulation l'arrêtent,
    plus de redressement pendant ce port, et l'alerte de 6° veille.
  - Course limitée mais suffisante : le geste va jusque-là, et l'OS le dit.
- Constaté au T1 (docs/validation_port_carton.md §31) :
  - Le carton ne glisse qu'en marchant (0,10-0,13 m/s, au-dessus des 0,06 m/s
    que l'OS calcule pour ce serrage) ; il tourne avec les mains au levage et au
    RAMENER.
  - Les couples de W8 sont surtout un effet des ancres de PhysX : estimés 7 à
    20 fois la physique d'une main caoutchouc qui touche par une bosse (pour un
    enfoncement de 0,25 à 1 mm, non mesuré ; pas au roulis de +3°).
  - La scène T1 combine les frottements en moyenne (1,1/0,9), plus favorable
    que la règle μ 0,8 : à décider.
  - Propositions, non appliquées : le port à la vitesse calculée, un appui de
    plus pour les paumes caoutchouc, l'orientation des mains tenue au levage.

### Mains posées à plat, W8 « orientation », prise Dex3-1 D (essais W8 et W7 du 9/12)

- W8 (9/12, 19 h 19) : les rayons de torsion ne changent rien ; un contact étalé retient
  (plaque 0,638 N·m, paume Dex3-1 0,531, main caoutchouc 0,357 à 8,8 N, posées à plat),
  un point rien. Au T1, l'OS posait la main caoutchouc inclinée de 12,3° sur le flanc
  (poignets laissés à leur graine) : elle touchait par un bout. La conclusion du §27.2
  sur les paumes caoutchouc est à revoir (docs/validation_port_carton.md §30).
- `ReglagesPrise.mains_a_plat`, `pas_a_plat_rad` : au plan de la prise, les poignets et
  le lacet d'épaule qui posent chaque main à plat (`_vers_pose`), commandés en douceur
  dès le placement et rendus une fois le carton posé ; pendant la fermeture, le serrage
  et le levage, le roulis du poignet garde la paume commandée à plat. Robot simulé :
  paume commandée à moins de 0,1° (11,8° sans), mesurée à 2,4° au plus. **Faux par
  défaut** (trois tests existants du robot simulé en dépendent) ; activé par les bancs
  Isaac T1 et de posture.
- W8, jeu « orientation » (`lancer_posture.sh --contact`) : la main caoutchouc à plat,
  comme au T1, redressée, inclinée de 3 et 6° ; la paume Dex3-1 à plat et inclinée.
- `dex3.PRISES["D"]` : la paume posée comme A et les bouts de l'index et du majeur
  appuyés sur le flanc devant elle (~3,5 N chacun) ; W7 la mesure avec A, A', C. W7 tient
  le carton levé 2 s et le juge arrêté (0,5°/s, 3° au plus) avant l'essai de couple :
  1° au levage ne vaut plus 0 (le balancement d'un pendule qui s'arrête).
- Docs : docs/validation_dex3.md §9, docs/validation_port_carton.md §30.

### Mains Dex3-1 : torsion des contacts, prise C (trépied), couples des doigts (essai W7 du 9/12)

- Banc minimal W8 (`lancer_posture.sh --torsion`, sans robot) : le frottement de
  torsion de PhysX mesuré (plaque, sphère, paume Dex3-1, main caoutchouc ; sans rayon,
  avec), son facteur et sa règle écrits pour W7. Mesuré le 9/12 : les rayons de
  torsion ne changent rien dans Isaac Sim 6.1 ; un contact à un seul point ne retient
  rien, un contact étalé retient par ses points d'ancrage (docs/validation_dex3.md §9).
- Rayons de torsion posés sur les mains (`banc_torsion` : paume Dex3-1 3 mm, bouts des
  doigts 0,5 mm, main caoutchouc 0,5 mm) : W7, T1, posture. Sans effet mesurable
  (W8) ; gardés, aucun résultat n'en dépend.
- `dex3.PRISES["C"]` : un trépied des bouts du pouce, de l'index et du majeur sur le
  flanc, la paume à 5,1 cm, doigts préchargés ; `PriseDex3.doigts`, `saillie_m`
  (A et A' inchangées). W7 mesure A, A' et C, dit qui touche (toutes directions),
  les points de contact, la rotation au couple du critère.
- Doigts Dex3-1 dans le pont Isaac Sim : effort max des entraînements ramené à celui de
  l'URDF ; un second JointSafetyGuard par doigt face à la position mesurée
  (`G1SimulatedActuator.brancher_mesure`, `torque_max / kp`), en plus du premier ;
  `IsaacSimBridge.couples_vrais`. Les « hors limites » de W7 étaient le bruit
  d'estimation des couples. Détail : docs/validation_dex3.md §8, et
  docs/validation_port_carton.md §29 (les §25 à §27 relus).

### Mains Dex3-1, étape 3a : banc statique de la prise, condition de l'essai de 4 m

- Banc Isaac W7 (`lancer_posture.sh --mains dex3 --prise`) : le G1 avec mains Dex3-1,
  immobile, serre le carton de l'essai de 4 m (0,5 kg) selon la prise A (pouce
  derrière l'arête côté robot) puis A' (pouce au-dessus de l'arête du haut), au
  plancher d'après le poids, au serrage que l'OS commande au port et à 12 N vrais, le
  lève, et mesure le couple qu'elle retient au-delà de son poids (couple croissant
  dans les deux sens jusqu'au glissement, le plus petit) ; outil de couple contrôlé
  avant toute mesure. Critère : 2 poussées de pas (2 × 0,13 N·m) au serrage du port ;
  la plus grande marge si les deux passent ; aucune : rapport avant la prise B.
- `dex3.PRISES`, `pose_prise`, `miroir` : les deux prises (le pouce dépasse de la paume
  d'au moins 3,7 cm : une paume ne serre à plat que pouce au-delà d'une arête).
- `cinematique.ModeleBras(URDF_G1_29DOF_DEX3, main="hand_palm_link")` : bras jusqu'à la
  paume Dex3-1, doigts compris (0,697 kg) ; `au_contact(bout_m, bout_z_m)`.
  `prise.force_au_contact` : la lecture d'un serrage par l'OS, partagée avec les bancs.
  Paumes caoutchouc inchangées, au bit près. Détail dans docs/validation_dex3.md, §7.

### Mains Dex3-1, étape 2 : le profil déclare les mains, l'OS les vérifie, la prise dépend de l'effecteur

- Profil du robot : entrée `mains` (`paumes_caoutchouc`, `dex3`, `pince`, `aucune`),
  relue par `profil_robot.mains_declarees` (rien : `None`, jamais deviné).
- `ManipulationService.appliquer_mains` (au démarrage) et `effecteur.verifier` :
  la déclaration contre le robot (articulations des doigts présentes ou absentes,
  réponse des doigts par `dex3.essai_reponse`) ; sinon toute prise refusée avec
  la raison (`refus_mains`), le reste du robot fonctionne. `effecteur.Effecteur` :
  ce que chaque main sait faire (serrer entre paumes, envelopper, pincer,
  toucher, force max par doigt).
- `prendre()` selon l'effecteur : les paumes caoutchouc, défaut, inchangées ;
  Dex3-1 refusée jusqu'à sa prise (étape 3). `prise_impossible` lu par `pick()`
  avant toute planification : `CAPABILITY_MISSING`, jamais `OUT_OF_REACH`.
- Bancs T1, W5 et W6 : leurs mains déclarées et vérifiées au démarrage
  (`banc_prise.mains_du_banc`). Détail dans docs/validation_dex3.md, §6.

### Mains Dex3-1, étape 1 : le G1 avec mains Dex3-1 au banc Isaac

- Variante `29dof_dex3` (`build_g1_joint_definitions`, `UnitreeG1HAL`,
  `IsaacSimBridge`, `conventions_pour`) : le G1 29 DOF équipé de mains Dex3-1,
  d'après l'URDF officiel d'Unitree (unitree_ros, BSD-3), 43 articulations ;
  les 14 des doigts aux limites de l'URDF (position, vitesse, couple) sous le
  JointSafetyGuard, groupe `OTHER` (hors de `move_arms()`), conventions de
  signe non vérifiées (refusées sur un robot réel). Variantes `23dof` et
  `29dof` inchangées.
- `axis_os/hal/drivers/unitree_g1/dex3.py` : la main d'après les données du
  constructeur (ordre des moteurs, gains du SDK, poses ouverte et fermée).
- Banc W6 (`lancer_posture.sh --mains dex3` ; paumes caoutchouc par défaut,
  inchangé) : debout, 4 m de marche avec GR00T WBC, mains ouvertes puis
  fermées à vide, tout ce qui sort des limites de l'URDF journalisé ;
  `lancer_t1.sh --mains dex3` refusé jusqu'à la prise Dex3 (étape 3). Détail
  dans docs/validation_dex3.md.

### Calibration de charge : les mains alignées sur la masse avant de la peser

- `ReglagesPrise.ecart_mains_calibration_m` (1 cm) et `recalages_calibration_max`
  (2) : avant la pesée de la masse de référence, les points de contact des deux
  mains à 1 cm près l'un de l'autre, en profondeur et en hauteur (bras
  symétriques : le partage moitié-moitié est sûr). Sinon, la masse est reposée
  sans être pesée et la calibration attend : `ManipulationService.cap_a_recaler`
  (rad) dit de combien tourner le robot ; `calibrer_charge`, appelée de nouveau
  avec les mêmes arguments, la reprend ; une autre prise l'abandonne ; à la
  troisième, refus, gains d'avant gardés. Le refus hors de [0,85 ; 1,15] est
  inchangé.
- `FacadeServices.accoster(colis, aligner_sur_colis=False)` : l'insertion face au
  colis revu (à `tol_cap_prise_deg` près du cap de prise). La calibration lancée
  par `FacadeServices.calibrer_charge` est reprise d'elle-même, face à la masse,
  quand l'OS le demande ; le banc T1 l'attend. Détail dans
  docs/validation_port_carton.md, §28.

### La base à 0,15 m/s pendant le port, un carton tenu

- `ReglagesPrise.vitesse_port_max_m_s` (0,15 m/s), rendu par
  `ManipulationService.vitesse_max_marche()` tant qu'un objet est entre les
  mains (None sinon), et appliqué par `LocomotionService.plafond_marche`
  (None par défaut) : la translation de toute consigne ramenée au plafond, sa
  direction et la rotation gardées, un plafond illisible arrête la base
  (statistique `plafonnees_marche`). Branché dans le banc GPU T1 ; les autres
  déplacements gardent leur vitesse. Détail dans
  docs/validation_port_carton.md, §26.

### Point ouvert, à traiter avant tout essai sur vrai robot : `rayon_contact_main_m`

- `ReglagesPrise.rayon_contact_main_m` (2 cm, avec `frottement_main` 1,0) fixe le
  frottement en rotation des mains que supposent les tolérances de la prise
  (`tolerances_cg` : la ligne des mains à 1,45 cm au plus du centre de gravité
  en profondeur, à 8,3 cm au plus au-dessus). Les essais GPU des 5 et
  8 décembre 2026 en mesurent trois fois moins : 6,4 mm, soit 0,0085 N·m par
  newton de serrage lu par l'OS (docs/validation_port_carton.md, §25).
- Conséquences sur la prise en pendule : les tolérances sont trois fois trop
  larges. Avec le frottement mesuré, 0,46 cm en profondeur, moins que l'erreur
  de l'OS sur la ligne des mains à ces essais (0,75 cm : 0,3 vu pour 1,05 à
  13 h 25) ; une prise acceptée peut donc laisser au couple du poids presque
  tout le frottement (82 % à 13 h 25), et la marche le fait basculer. En
  hauteur, 2,7 cm, sous la marge du pendule (`marge_pendule_m`, 3 cm) :
  corrigé tel quel, le rayon ferait refuser toutes les prises en pendule.
- À faire : mesurer le frottement en rotation des vraies mains sur le carton,
  revoir le critère de la prise en pendule (sous la ligne des mains, le poids
  ramène le carton ; c'est la poussée de la marche qui compte), et l'estimation
  de la ligne des mains par l'OS.

### Essai GPU du 8 décembre 2026, 13 h 25 : le carton qui bascule en marchant, le redressement plus tôt, l'installateur

Détail dans docs/validation_port_carton.md, §25.
- Serrage du port dimensionné contre le basculement de la marche : en haut du
  levage, le serrage visé est le plus grand de celui d'après le poids (le
  minimum, inchangé) et de celui dont le frottement en rotation des paumes
  retient le couple du poids et la poussée des pas
  (`prise.serrage_basculement` ; `ReglagesPrise.rayon_contact_port_m`,
  `poussee_marche_m_s2`, `vitesse_poussee_pleine_m_s`, `erreur_cg_prof_m`,
  `erreur_cg_haut_m`) ; au-delà du poids, seulement tant que les bras gardent
  `marge_plafonds_bascule_nm` (1,5 N·m) sous leurs plafonds, au plus
  `serrage_bascule_max_n` (10,7 N) par main. Le journal dit ce qu'il faudrait,
  ce qui est obtenu et jusqu'à quelle vitesse de marche cela tient
  (`prise.vitesse_qui_tient`). Pour le carton de T1 tenu en pendule, les
  plafonds n'en laissent pas plus : proposé, 0,15 m/s au port (non appliqué).
- Redressement au port : aussi depuis l'axe du torse seul, à
  `rotation_redressement_torse_deg` (3,5°), la verticale pas de sens contraire
  (en marchant, le buste penché, elle lit 2,2° de moins) ; les deux lectures à
  3°, comme avant. L'alerte de 6° est inchangée.
- Robot simulé : `SimulatedRobot.contacts_t1` (frottement en rotation des
  paumes qui suit le serrage, glissement amorti), calé sur les essais du
  5 décembre (10 h 40, 16 h 16) et du 8 décembre (13 h 25) ; rien ne change
  sans lui.
- Installateur GPU : chaque apt-get attend la fin des mises à jour d'Ubuntu
  (`ATTENTE_APT_MAX_S`, 20 min, puis échec net) ; nvidia-ctk introuvable après
  l'installation du NVIDIA Container Toolkit : arrêt net avec la raison.

### CI : délai à 90 minutes, la suite en quatre lots parallèles

- Délai du job de tests porté à 90 minutes (la suite entière a pris 59 min
  26 s sur un runner lent, pour une limite de 60).
- La suite répartie en quatre lots parallèles de durées voisines (matrice
  « tests (lot k/4) », sur push et pull request ; un lot qui échoue n'arrête
  pas les autres) : `AXIS_OS_LOT=k/N` ne lance que le k-ième des N lots
  (`test/conftest.py`, durées des scripts longs dans `test/durees_tests.txt`).
  Sans `AXIS_OS_LOT`, `pytest test/` lance toujours toute la suite.
  `test_lots_ci` vérifie que les lots forment la suite entière, sans doublon
  ni oubli. Aucun test retiré ni allégé.

### Essai GPU du 5 décembre 2026, 16 h 16 : la caméra devant le plateau, la montée surveillée, le cap tenu à l'insertion

Détail dans docs/validation_port_carton.md, §24.
- `perception.boite.rotation_dessus` : la face la mieux vue parmi celles
  perpendiculaires à la ligne des mains (`ecart_axe_deg`), affinée sur ses
  seuls points (`rognes_m`), refusée en bande (`etendue_min_m`), l'angle
  ramené au quart de tour ; mêmes valeurs rendues quand le dessus est bien
  vu, juste quand le carton est vu presque de profil (devant un plateau).
- Au port, une lecture de la caméra au saut impossible pour un carton tenu
  est écartée (`ReglagesPrise.saut_vue_max_deg`, `ecart_poids_saut`) ; un
  nouveau niveau qui dure est repris (`duree_nouveau_niveau_s`,
  `ecart_nouveau_niveau_deg`). Statistiques `lectures_vue_ecartees`,
  `vue_nouveaux_niveaux`. « Il tourne encore » ne se confirme que sur des
  lectures dans le sens de l'alerte.
- La montée au-dessus d'un plateau (MONTEE) : la caméra lue, vu tourné de
  `rotation_max_deg`, la montée s'arrête, le carton tenu (statistique
  `montees_arretees_vue`) ; la montée figure au relevé (`releve_fermeture`).
- Redressement : un resserrage pendant le geste l'arrête là ; le port
  interrompu en plein geste le dit au journal ; la base reste arrêtée jusqu'à
  la fin d'un redressement ou d'une revérification ; un redressement que les
  paumes ne peuvent plus mener à bien (budget) n'est pas tenté.
- `ConfigFacade.tol_cap_insertion` (1°) : le cap tenu pendant l'insertion
  (`tol_cap`, 2,3°, ailleurs).

Ne change pas : JointSafetyGuard, GardienProximite, VLAService, les plafonds
de couple, le facteur 2, μ 0,8, la marge jugée base arrêtée, la détection de
rotation (6° et 10°, mêmes revérifications), « pas de prise à l'aveugle », le
refus de calibration hors de [0,85 ; 1,15], le poids qui chute.

### Essai GPU du 5 décembre 2026, 10 h 40 : carton redressé à l'arrêt au port, cap de prise borné, robot simulé au frottement

Détail dans docs/validation_port_carton.md, §23.
- Au port, le carton vu tourné entre les paumes (la caméra moins ce dont les
  mains mesurées ont tourné, depuis le torse et depuis la verticale) de
  `ReglagesPrise.rotation_redressement_deg` (3°) : base arrêtée, relu à
  l'arrêt, les deux mains tournées ensemble autour de leur ligne pour le
  redresser, relu, le port reprend, sa marge rejugée base arrêtée
  (`fenetre_redressement_s`, `vitesse_redressement_deg_s`,
  `attente_redressement_s`, `redressee_deg`, `redressement_max_deg`,
  `calme_mains_redressement_s`). L'alerte (6°) prime, inchangée ; un
  redressement manqué n'est pas retenté. Statistiques `redressements_demandes`,
  `redressements`, `redressements_manques`.
- `ConfigFacade.tol_cap_prise_deg` (4°) : la pose de prise comptée sur le cap
  mesuré à 4° près du cap de prise ; au-delà, réalignement face à la table
  (statistique `realignements_cap`), le recul d'un carton poussé aussi.
- Façade : un arrêt demandé par les bras (redressement, revérification,
  marge à juger) ne compte plus comme un blocage de l'accostage.
- `SimulatedRobot` : l'objet tenu ne suit les mains que par le frottement de
  leurs contacts (lacet : `_suivre_lacet` ; autour de la ligne des mains, un
  pendule collé-glissé excité par la marche : `MARCHE_PAS_HZ`,
  `MARCHE_ACCEL_M_S2`, `MARCHE_VITESSE_REF_M_S`, `REPONSE_MARCHE_S`,
  `REPONSE_BRAS_S`) ; sa rotation vue dans le sens de la caméra du banc, les
  paumes comptées dès le port. Contacts par défaut : rien ne change.
- Banc T1 : au relevé, `bassin_vx_m_s`, `bassin_ax_min_m_s2`,
  `bassin_ax_max_m_s2`, `bassin_vlacet_deg_s` ; au journal, le lacet du
  carton tenu dans le monde et par rapport au bassin.

### Essai GPU du 4 décembre 2026, 19 h 59 : rotation vue depuis la verticale, alerte revérifiée à l'arrêt, contrôle de près des cartons pâles, insertion centrée

Détail dans docs/validation_port_carton.md, §22.
- `MesuresBras.rotation_verticale` : le dessus du carton tenu compté depuis la
  verticale ; le carton n'est jugé tourné depuis la prise que s'il l'est
  depuis l'axe du torse ET depuis la verticale (sans cette lecture : le torse
  seul, comme avant). `ManipulationService.rotation_vue_verticale`,
  `rotation_vue_verticale_ref`, au relevé de fermeture.
- Au port, l'alerte de la caméra revérifiée à l'arrêt (`ReglagesPrise` :
  `arret_reverification_s`, `duree_reverification_s`,
  `croissance_rotation_deg`) : base arrêtée, puis confirmée (port interrompu,
  « confirmé à l'arrêt ») ou non (le port reprend, sa marge rejugée base
  arrêtée).
- `ManipulationService.poser(..., sur_sa_table=True)` : sans plateau, reposé
  seulement là où il a été pris, refusé ailleurs (l'objet tenu). Les mains vides
  (LIBRE), `penche` et `a_reposer` reviennent à faux.
- App de tri : rotation confirmée au port, état REPOSER (repose sûre, ce colis
  abandonné et signalé, la mission continue ; sinon arrêt propre) ;
  `FacadeServices.reposer_colis()`.
- `couleur.masque_couleur(..., saturation_min=)` ;
  `ConfigFacade.saturation_controle_min` (0,15) pour le contrôle de près.
- Insertion : pose de prise comptée le long du cap mesuré à la pose d'attente ;
  `presaisir(objet)` rouvre les bras déjà ouverts (PRET) pour le carton revu,
  ce dont les mains mesurées restent en deçà ajouté ;
  `ManipulationService.milieu_paumes` ; `ouverture_presaisie(..., retenue=)`.
- Banc T1 : la rotation vue depuis la verticale (`rotation_verticale`), au
  relevé (`rotation_vue_verticale_deg`).

### Essai GPU du 4 décembre 2026 : le carton revu de près sans détecteur, abandon signalé, installateur

Détail dans docs/validation_port_carton.md, §21.
- Contrôle avant de fermer (app de tri) : à la pose de prise, le carton est
  revu sans détecteur, d'après les pixels de sa couleur dont le point 3D
  tombe autour de sa place observée (`ConfigFacade.marge_controle_m`, 12 cm ;
  `points_controle_min`, 200), la boîte ajustée depuis le bord du fond. Avant,
  par le détecteur, qui ne voit pas un carton coupé par le bas de l'image :
  aucun carton revu, aucune prise. Tolérances et décisions inchangées. La
  façade dit la raison d'un contrôle raté (`raison_navigation`).
  `chercher(couleur, bord=)` retiré (il ne servait qu'à l'ancien contrôle).
- `PerceptionService.nuage_image(frame)` : l'image couleur et le point 3D de
  chacun de ses pixels, sans détecteur ; None si l'image n'est pas en « rgb8 »
  ou si la profondeur n'a pas sa taille (pas alignée pixel à pixel).
- `couleur.masque_couleur(image, couleur)` : les pixels d'une couleur de tri,
  la règle de `couleur_de` sur toute l'image.
- App de tri : `ConfigTri.controles_rates_max` (2) : pas revu à la pose de
  prise autant de fois au même endroit, le colis est abandonné et signalé
  avec la raison.
- Banc T1 : les images de la caméra de tête pendant l'observation et le
  contrôle gardées à chaque essai (`videos/t1_images_prise`, dans le zip de
  `recuperer_t1.sh`) ; `EnregistreurImages(..., vider=)`,
  `prendre(t, etiquette=)`.
- Installateur : `HF_HUB_DISABLE_XET=1` et un délai maximal
  (`DELAI_TELECHARGEMENT_S`) aux pré-téléchargements des modèles ; systemd non
  rechargé à l'étape 1 ; le GPU vérifié dans le conteneur à la fin (redémarrage
  du conteneur, sinon échec).

### Essai GPU du 3 décembre 2026, 14 h 08 : rotation vue depuis la prise, carton revu avant de fermer, masse de référence de 0,5 kg

Détail dans docs/validation_port_carton.md, §20.
- Rotation vue par la caméra de tête : jugée depuis la prise.
  `ManipulationService.rotation_vue` = lecture − `rotation_vue_ref` (médiane
  des lectures du levage tant que les mains mesurées ne sont pas montées de
  `ReglagesPrise.montee_reference_vue_m`, 0,5 cm) ; `rotation_vue_brute`,
  `rotation_vue_ref` en lecture seule et au relevé de fermeture. Seuils
  inchangés (6° pour la vue, atteint compris, 10° pour les mains). Contrat de
  `MesuresBras.rotation` : l'angle compté depuis l'axe vertical du torse.
- Façade de l'app de tri : pré-saisie ajustée par défaut
  (`ConfigFacade.presaisie_ajustee` vrai, `jeu_presaisie_m` 3,5 cm ;
  `ManipulationService.presaisir(objet, jeu=)`) ; contrôle avant la prise
  (`controle_avant_prise`, `images_controle`, `tol_controle_m`,
  `tol_controle_deg`, `controle_max_s`) : le carton revu à la pose de prise,
  poussé il n'est pas pris (recul, nouvelle observation). Phase « CONTROLE »,
  vue comme l'accostage par `navigation()`. `chercher(couleur, bord=)`.
- Perception : `ajuster_boite(..., bord="avant" | "fond")`, la profondeur
  comptée depuis le bord du fond quand le dessus n'est vu qu'en partie.
- Banc T1 : masse de référence de 0,5 kg par défaut (`--masse-reference`) ;
  rotation vue depuis l'axe du torse, le carton cadré sous la ligne des mains ;
  cinq colonnes de plus au relevé de prise.
- Robot simulé : un objet tenu tourne avec le robot (son lacet par rapport à
  lui gardé depuis la prise).

### Essai GPU du 3 décembre 2026 : pesée décollée, trop lourd en posture de port, mains vides

Détail dans docs/validation_port_carton.md, §19.
- Pesée : la prise n'est confirmée et le carton pesé qu'une fois le milieu
  des mains mesurées monté de `ReglagesPrise.decollement_min_m` (2 cm)
  depuis le serrage ; sinon le levage continue, la commande au plus
  `levage_supplementaire_max_m` (4 cm) au-delà de `hauteur_test_m`, puis
  reposé (« carton pas décollé de la table … trop lourd pour ces bras »,
  TOO_HEAVY). Avant : pesé bras cédant sous la charge, carton encore en
  partie sur la table (8,4 à 9,3 N pour 9,81 aux quatre essais GPU). Vaut
  aussi pour la masse de référence de la calibration de charge.
- Port : la marge jugée base arrêtée avant le premier pas sous 2, le
  resserrage aux plafonds des bras sans y arriver : trop lourd pour ces
  mains en posture de port, reposé à sa place, jamais porté (TOO_HEAVY).
  `ManipulationService.port_pret` (lecture seule) : tenu, marge du départ
  jugée et tenue ; la façade de l'app de tri voit la prise EN_COURS
  jusque-là, `pick()` du SDK ne rend HELD qu'alors (port interrompu au
  départ, à reposer : HELD comme avant, jamais lâché par un délai).
- Mains vides au port : port interrompu, poids lu et serrage sous
  `poids_min_n` et `force_min_n` pendant `duree_mains_vides_s` (0,5 s) :
  ECHEC, `ManipulationService.mains_vides`, la raison garde la cause vue
  d'abord. `FacadeServices.mains_vides()` ; l'app de tri rouvre les bras, les
  ramène au repos (état REPOS), puis s'arrête.
- Banc T1 : le juge surveille la masse de référence (plus de « FAUX
  CONTACT » pendant la calibration de charge).

### Port : la marge de frottement jugée base arrêtée, avant le premier pas

Décision sur la PR #45 ; détail dans docs/validation_port_carton.md, §18.4.
- `ManipulationService.attente_marge` (lecture seule) : vrai de la fin du
  retour au premier jugement de la marge de frottement (filtre_force × 3
  lectures du serrage, ~0,3 s), bras et base immobiles ; la façade de l'app
  de tri arrête la base tant qu'il l'est. Marge sous 2 : resserrage d'abord,
  base arrêtée. Aucune lecture du serrage en `duree_resserrage_s` : port
  interrompu, avec la raison. Avant : la base marchait ~0,3 s avant ce
  premier jugement (essai GPU du 26 novembre 2026, carton roulé de 8° à
  l'arrêt qui a suivi).

### Essai GPU du 26 novembre 2026, 15 h 28 : masse de référence écartée de loin, poids lu

Détail dans docs/validation_port_carton.md, §18.
- Perception des couleurs (anti-fantôme) : la taille d'un objet ne se
  mesure plus avec les pixels du bord de son masque tombés sur le fond. Avant
  les centiles, les points dont la distance à la caméra s'écarte de la
  médiane du masque de plus du diamètre du plus grand objet admis (0,56 m
  pour le carton T1) sont écartés. De loin (1,3 m), 3 px de débord
  mettaient 5 % du masque sur la table C ou le sol, à 5–6 m, et le cube de
  référence mesurait 4,6 m : écarté, la calibration de charge jamais faite.
  Cadre plein image, vraie table et objet trop petit : toujours écartés.
- `PerceptionService.derniere_camera` : la position de la caméra des
  derniers points (`derniers_points`).
- `FacadeServices.detections_vues(couleur)` : chaque détection de la
  dernière image et la raison de son rejet ; le banc T1 la met au journal
  quand la masse de référence n'est « pas vue ».
- Poids lu (8,6 N pesés, 10,6 N bras pliés, pour 9,81) : biais de posture de
  l'estimation sans calibration de charge, pas un défaut de mesure ; rien de
  changé, rien d'affaibli.

### Repose sûre (API du SDK 1.4.1)

Décision sur la PR #35 ; détail dans docs/validation_port_carton.md, §17.
- `ManipulationService.poser()` sans plateau, en prise mesurée : l'objet
  redescend à la hauteur de sa prise par le chemin de la dépose, en corps
  rigide (devant, puis vers le bas), serrage gardé jusqu'en bas, puis
  l'ouverture de la dépose, sur place ; chemin et ouverture vérifiés avant
  de bouger, sinon refusé, l'objet tenu. À sa place sur sa table si le robot
  y est encore (2 cm et 3°, le décalage rattrapé) ; plus loin, comme avant,
  aucune table connue sous les mains, et le journal le dit. Avant : les
  angles des bras interpolés jusqu'à ceux du serrage (état POSE), qui
  relâchaient le serrage en chemin.
- La repose au levage ou au retour (carton qui tourne, pèse mal, calibration
  de charge) : même chemin vérifié, même ouverture ; arrêtée en chemin, elle
  n'ouvre pas, l'objet reste tenu, à reposer.
- SDK : `ctx.place(None)` par ce geste ; refusé avec `OUT_OF_REACH`
  (« repose impossible »), l'objet tenu, si le chemin ou l'ouverture ne
  passent pas. `API_VERSION` 1.4.1 (correction, sans changement
  d'interface), paquet `axis-os-sdk` 1.4.1.
- Robot simulé : la descente de la repose est un geste du port (un carton
  perdu y est une chute) ; un carton posé sur une table ne la traverse plus.
  Campagne : `essayer_carton(reposer=True)`, et chaque carton du balayage
  tenu reposé (cas interdits comme au port).

### Essai GPU du 25 novembre 2026, 16 h 43 : masse de référence au sol, marge au port

Détail dans docs/validation_port_carton.md, §16.
- Banc T1 : la table de prise remplie une fois la calibration de charge
  finie (avant, la masse de référence était posée sur un carton et éjectée
  au sol, dans la zone de marche) ; la masse posée sur un emplacement libre
  seulement (`banc_prise.chevauchements`) ; tombée au sol, retirée et dit.
- L'alerte « même cause » (20 s) aussi pendant la calibration de charge
  (`logique.ArretMemeCause`, commune à la mission).
- Poids de la marge de frottement au port, jamais lu en marchant : avec une
  calibration de charge valide, la pesée seule ; sans, le plus grand de la
  pesée et du poids lu base arrêtée à la fin du retour (`fin_retour_s`,
  0,5 s). Avant : le plus grand de la pesée et du poids lu sur la foulée.

### Prise en pendule ; rotation entre les paumes ; calibration sur une table du site ; se pencher et plier les jambes

Essais GPU T1 du 20 novembre 2026 (20 h 27 et 21 h 37) ; détail dans
docs/validation_port_carton.md, §15.
- Prise en pendule : la ligne des mains AU-DESSUS du centre de gravité, de
  `marge_pendule_m` (3 cm) au moins au serrage (estimée par l'OS), visée
  6 cm au-dessus (`affaissement_prise_m` : les mains se posent 3 cm plus bas
  que visé), le contact à `bord_face_m` (3 cm) au moins sous l'arête ; un
  carton de moins de 18 cm de haut est refusé, avec la raison. Avant : la
  ligne « à 8,3 cm au plus » du centre, dessus comme dessous. Robot simulé :
  le carton tenu tourne autour de la ligne des mains (pendule), dans les deux
  sens.
- Carton qui tourne entre les paumes : au 2e écartement des mains en 10 s,
  ou dès que l'écart grandit malgré le resserrage, transport interrompu ;
  caméra de tête : la pente du dessus vu en partie, arrêt à 6°
  (`rotation_vue_max_deg`), jamais pour autoriser.
- Marge de frottement au port sur le plus prudent de la pesée et du poids
  lu sur la foulée.
- Calibration de charge : la masse de référence sur un emplacement libre de
  la table de prise (connue du site), prise par l'app comme un carton
  (`FacadeServices.calibrer_charge`) ; le banc T1 calibre par défaut.
- Bancs Isaac : préparation commune (`banc_prise.preparer_scene`,
  `demarrer_services`, `objets_inconnus`), pour T1 et le banc de posture.
- Se pencher et plier les jambes dans l'app de tri et le planificateur, dans
  les limites du banc de posture (torse 0,35 rad, bassin 10 cm, marge 2 cm) :
  `ManipulationService.plan_posture` (les jambes d'abord pour descendre, le
  torse pour aller plus loin), `abaissement_pour_deposer` et
  `changer_abaissement` (plateau bas), `planifier_prise(postures=True)` ; la
  prise calculée sur la taille mesurée.
- Après la revue : `plan_penche` vérifie que le torse se redresse l'objet
  tenu ; placement des mains en profondeur à la moitié de ce que la ligne
  des mains admet, `corrections_max` 2 → 3 ; `pick()` : le planificateur ne
  s'égare plus sur la graine d'une candidate refusée ; distance de prise
  refusée si les mains ouvertes n'atteignent pas ; mains ouvertes visées en
  arrière de ce que la fermeture les avance (3,4 mm) ; suite de tests sous
  les 45 min de la CI (cinématique inverse : 4 passes par tour au lieu
  de 7).
- Hystérésis des écartements des mains au port (`hysteresis_ecart_m`,
  3 mm) : arrêtée pour un écartement, la base ne repart que l'écart revenu
  sous 2 mm, et le suivant ne compte qu'alors ; un écart lu qui oscille
  autour du seuil n'interrompt plus le transport (§15.10).
- Campagne de cartons : les déposés perdus depuis la PR #35 attribués
  carton par carton (§15.9).
- Poids qui chute au port, jugé depuis le niveau lu au début du port, dans
  la même posture : plus bas de 60 % du poids pesé (plus deux fois
  l'incertitude du niveau encore jeune), pendant 0,15 s ; avant qu'il soit
  lu (0,4 s), depuis le plus bas de la pesée et du poids lu en entrant au
  port : un lâcher dès l'entrée au port est vu en 0,3 s au plus, comme
  plus tard. Le carton n° 105 n'est plus reposé à tort (§15.11).
- CI : délai du job tests porté à 60 min (la suite prend de 33 à 43 min
  selon la machine).

### Pesée sur 100 lectures

Décision sur la PR #38 ; détail dans docs/validation_port_carton.md, §14.
- `lectures_pesee` 50 → 100 (2 s), `duree_pesee_max_s` 2 → 3 s : ±2 % à
  95 % au lieu de ±2,8 % (calibrée, la pesée n'a plus de biais ; il restait
  son bruit).

### Calibration de charge ; marge du port sur une foulée, glissement vu en 0,3 s

Décisions sur la PR #37 ; détail dans docs/validation_port_carton.md, §13.
- Calibration de charge, une fois par robot
  (`ManipulationService.calibrer_charge`) : une masse de référence connue,
  prise comme un carton, pesée bras immobiles (250 lectures), reposée ; son
  poids partagé moitié-moitié entre les mains donne le gain du couple
  estimé de chaque coude (`prise.gain_coude`), borné (0,85 à 1,15, sinon
  refusée). Gardée datée au profil du robot (`services/profil_robot.py`,
  un fichier JSON par robot, écrit d'un coup) ; relue au démarrage
  (`appliquer_calibration_charge`) ; sans elle, l'OS le dit à chaque pesée
  et pèse comme avant. Étape 3.6 de docs/PREMIERE_MISE_EN_ROUTE.md ; faite
  au démarrage du banc T1 (masse de référence sur un plateau devant le
  robot). Sur les CSV des essais GPU, calibrée sur les autres essais, la
  pesée de l'OS rejouée tombe à +0,1 et +1,9 % (sans : +1,6 et +4,7 %).
- Marge de frottement au port jugée sur une foulée (`fenetre_marge_s`,
  1 s), avec un plancher sur 0,3 s (`securite_glissement`, 1). Poids qui
  chute jugé sur 0,1 s pendant `duree_perte_s` (0,15 s ; avant ~0,5 s en
  tout). Un vrai desserrage est vu en 0,3 s au plus (test_desserrage_port).
  Coefficient de sécurité 2, frottement 0,8, plafonds : inchangés.

### Pesée longue ; banc de posture avec la prise de T1 ; cartons plus légers

Essai GPU T1 du 19 novembre 2026, 22 h 04 ; détail dans
docs/validation_port_carton.md, §12.
- Pesée au levage : 50 lectures (`lectures_pesee`) prises bras immobiles
  (`vitesse_pesee_max_rad_s`), moyenne tronquée (`prise.poids_pese`), au
  plus `duree_pesee_max_s` ; son incertitude au journal. 15 lectures ne
  pesaient qu'à ±2,5 % (bruit des couples estimés) ; trois fois plus
  reproductible. Reste un biais de +2 à +5 % (gains des couples estimés
  des coudes), côté lourd.
- Marge de frottement au port : déjà calculée sur le poids pesé une fois,
  jamais sur le poids lu en marchant ; le journal le dit (« sur les … N
  pesés ») et le relevé du banc T1 ajoute `poids_pese_n`.
- Banc de posture : carton T1 de 1 kg, pris par l'OS avec la prise de T1
  (gains, raideur, mains caoutchouc, couples estimés, calibration), posé
  sur un plateau ; scène éclairée comme T1 (`banc_prise.eclairer`) ;
  attente des caméras sur toute l'image.
- Scène T1 : `--masse-carton` (1 kg par défaut), pour la vidéo de
  démonstration.

### Port sans dérive, carton surveillé pendant tout le port

Essai GPU T1 du 19 novembre 2026, 17 h 16 ; détail dans
docs/validation_port_carton.md, §11.
- Pose des deux mains figée au début du port, repère du torse. Serrage et
  desserrage le long de la normale du carton, les deux mains du même pas,
  bras recalculés depuis la posture figée. Dérive des mains mesurées
  ramenée vers la pose figée, pas à pas, au-delà de 1 cm ou 2 degrés.
- Carton surveillé pendant tout le port, sur les mains mesurées : au-delà
  de 4°, base arrêtée et correction ; au-delà de 10°, à reposer, avec la
  raison.
- Hystérésis du resserrage : arrêt sous `securite_serrage` (2,0), reprise
  au-dessus de `securite_reprise` (2,2) après `delai_reprise_s` (0,5 s).
  Bras à leurs plafonds : reprise dès 2,0 (`reprise_aux_plafonds`, par
  défaut) ou jamais sous 2,2 (stricte). Bilan de chaque port au journal.
- Planificateur : la garde des avant-bras jugée aussi aux bornes de
  l'erreur d'approche de la marche ; refus au moment de prendre pour les
  avant-bras, 8 → 0 dans la campagne.
- Bancs Isaac : remise debout commune avant la boucle
  (`IsaacSimBridge.remettre_debout`) ; le banc de posture ne décide plus de
  chute avant le premier pas. Relevé du banc T1 : taille, rotation et
  dérive vues par l'OS, marge, resserrages.

### Planificateur de prise ; `pick()` choisit mieux (API du SDK 1.4.0)

Détail dans docs/validation_port_carton.md, §10.
- `planificateur.py` et `ManipulationService.planifier_prise`. Entrée : la
  boîte estimée (8 coins, repère de la pièce) et le bord de la table qui la
  porte. Candidates : les deux paires de faces verticales opposées, avec
  des positions de base de 2 en 2 cm devant chacune. Chaque candidate est
  évaluée sans bouger (`evaluer_prise`), par les contrôles de la prise, à
  leurs seuils, sans seuil nouveau. Le score est la plus faible des marges,
  chacune rapportée à son seuil. Le robot va à la pose retenue, face à la
  paire, puis prend comme avant. Si aucune ne passe : refus avec la raison
  de la meilleure (« même la meilleure prise : … »).
- Journal par plan (refus par contrôle, la retenue et ses marges les plus
  faibles) et vue plongeante (`planificateur.dessiner`).
- `pick()` : quand la carte de navigation connaît la table sous l'objet,
  il planifie d'abord, sans bouger. Si la pose du robot passe, il prend
  d'ici. Sinon il refuse : `OUT_OF_REACH` avec la pose d'où prendre, ou la
  raison de la meilleure. Sans la table dans la carte : comme avant.
  `API_VERSION` 1.4.0 (ajout compatible), paquet `axis-os-sdk` 1.4.0.
- Côté sûreté, trouvé par la campagne :
  - la règle du bord compte l'erreur d'approche de la marche (2 cm, 3°) ;
    5 approches sur 94 posaient un pied jusqu'à 1,8 cm au-delà du bord ;
  - la pesée repose un carton qui retombe entre les mains (moins de 40 %
    du poids porté au levage) ;
  - l'essai de dépose compte les mains serrées au plus ;
  - la campagne compte un nouveau cas interdit, « pied au-delà du bord ».
- Rapport de campagne : les cartons impossibles par construction sont mis à
  part (`impossible_par_construction`). Ce sont les trop lourds (au-delà de
  `masse_max_kg`), les trop larges pour les mains, et ceux hors de toute
  portée, même pieds contre la table. Le rapport donne la réussite sur les
  faisables. Avant et après le planificateur, sur les mêmes cartons :
  `python -m axis_os.testing.cartons [graine] [nombre]`.
- Campagne (graine 20261118) : 33 cartons faisables sur 120. 1 déposé
  avant (3 %), 6 avec le planificateur (18 %). 0 cas interdit.

### Portée : pieds contre la table ; banc GPU de la posture

Décisions de revue de la PR #33 ; détail dans docs/validation_port_carton.md,
§9.
- `distance_ideale`, en deux paliers. D'abord la distance de toujours :
  aucun carton déjà pris ne change de distance. Sinon, le robot se rapproche
  jusqu'à `bord_min_m` du vrai bord (pieds contre la table), tant que les
  avant-bras passent à 3 cm au-dessus du plateau, dans la posture de
  l'approche et dans celle de la prise (points de contact). Résultat :
  plus aucun refus pour la longueur des bras (28 → 0), et le carton T1 est
  saisi jusqu'à 30 cm du bord (20 avant), puis reposé : bras tendus, les
  plafonds des poignets limitent le serrage.
- Campagne : « longueur des bras » mesure le manque depuis la distance de
  prise la plus longue qui convient. Mesuré depuis la plus courte, il était
  surestimé de 7 cm en médiane : il manquait de 2 à 11 cm, pas de 5 à 18.
  Le balayage autour du carton T1 va jusqu'à 30 cm du bord.
- Serrage : chaque pas est borné aussi par la consigne comptée
  (`_delta_max`). La cinématique inverse s'arrête à 20 µm près par pas, et
  la somme des pas pouvait dépasser la borne de quelques µm, la main
  restant dans la sienne. C'est plus strict, jamais moins.
- Banc Isaac Sim de la posture GR00T WBC
  (`deploy/machine_gpu/lancer_posture.sh`, `test_isaac_w5_gr00t_posture.py`,
  `banc_posture.py`). Robot immobile, torse de 0 à 0,35 rad et bassin de 0
  à 10 cm par paliers, sans puis avec un carton de 1,2 kg. Relevé par
  palier : marge prévue, inclinaison et vitesse de la centrale inertielle,
  glissement des pieds. Au premier signe de perte d'équilibre, arrêt et
  retour droit. L'app de tri T1 ne se penche pas tant que ce banc n'est pas
  passé (testé), et la marge d'équilibre reste à 2 cm jusque-là.

### Objet trop lourd : code de refus TOO_HEAVY (API du SDK 1.3.0)

- `RefusalCode.TOO_HEAVY` : l'objet est trop lourd pour le robot. Il a été
  pesé au-delà de sa charge maximale (`masse_max_kg`, 1,2 kg sur le G1), ou
  le serrage qu'il demande dépasse les plafonds de couple des poignets.
  L'OS l'a reposé doucement là où il était. `pick()` rend FAILED avec ce
  code, au lieu de OUT_OF_REACH, qu'une app traiterait en se rapprochant.
  « Trop lourd ou trop glissant » (l'objet n'a pas suivi le levage) reste
  FAILED.
- `API_VERSION` 1.3.0 (ajout compatible), paquet `axis-os-sdk` 1.3.0 ;
  `docs/API_REFERENCE.md` le documente.
- `examples/fetch` le traite : pas de nouvel essai, bras au repos, métrique
  `trop_lourd` ; testé avec une boîte de 1,6 kg.

### Portée : se rapprocher, se pencher, refus expliqués

Détail dans docs/validation_port_carton.md, §9.
- `ReglagesPrise.bord_min_m` : 15 → 10 cm, pieds contre la table au plus.
  La règle porte sur les repères des mains : le bassin reste à 21 cm du
  vrai bord (26 avant). La garde des avant-bras au retour prend le vrai bord
  s'il est plus près que 15 cm, sinon 15 : jamais moins prudente.
- « Ne pèse pas sur les mains » se juge sur la plus petite des deux pesées.
  Un carton resté sur la table, que le biais des couples faisait peser
  1,7 N, était sinon porté puis lâché.
- `LocomotionService.posture(tangage, abaissement, ...)` : torse penché,
  bassin abaissé, par la consigne de posture de GR00T WBC, pour l'OS
  seulement (aucune API du SDK). Bornée (`BornesPosture`), robot immobile,
  refusée si le gardien de proximité arrête le robot (sauf pour revenir
  droit), ou si le centre de masse n'est pas à 2 cm au moins dans l'appui
  des pieds ; la marge est écrite dans la réponse. Penché, le robot ne
  marche pas. Redémarré (`start()`, après une chute ou un arrêt), il
  repart droit : `GR00TWBCAdapter.reset()` remet aussi la consigne de
  torse et de hauteur à zéro. `GR00TWBCAdapter.hauteur_debout` et
  `urdf_equilibre`.
- `axis_os/services/locomotion/equilibre.py` : centre de masse du robot
  entier (URDF) au-dessus de l'appui des pieds, marge signée.
- `ManipulationService(posture=...)`, `plan_penche(objet)` (le plus petit
  tangage qui suffit, équilibre jugé avec `masse_max_kg` aux mains),
  `changer_tangage(t)` (pencher ou se redresser carton tenu, sans qu'il
  bouge), `distance_de_prise(objet, tangage=...)`.
- Robot simulé : la taille du G1 29 DOF tangue, le bassin s'abaisse
  (consigne de posture de sa base).
- Campagne : chaque refus « hors de portée » dit sa cause (longueur des
  bras et ce qui manque, ou lacet) ; « avant-bras trop près du plateau »
  dans sa catégorie ; option `pencher`.

### Campagne de cartons variés : la prise hors du seul carton de la scène T1

Cartons tirés au hasard, graine fixée, rejouables ici et sur le banc Isaac
(`axis_os/testing/cartons.py`, `test/test_campagne_cartons.py`,
`lancer_t1.sh --cartons-varies N`) : jamais de carton tombé, écrasé, de
plafond de couple dépassé ni de prise confirmée les mains vides ; chaque
refus avec une raison claire ; rapport par plage et audit des réglages
choisis sur le seul carton T1 (docs/validation_port_carton.md, §8).
- `ManipulationService.presaisir(objet)` : bras ouverts juste assez pour ce
  carton (`Postures.roulis_presaisie_max`) ; sans objet, comme avant.
  `distance_de_prise` refuse d'avance un carton trop large pour les mains.
  `ConfigFacade.presaisie_ajustee` (désactivé par défaut).
- Fond du carton porté estimé aux points de contact : dépose exacte quelle
  que soit sa hauteur.
- `ReglagesPrise.poids_min_n` : un carton pesé sous 1 N n'a pas quitté la
  table, la prise n'est pas confirmée.
- Serrage d'après le poids : « trop lourd » jugé même sous couples bruités.
- Robot simulé : `SimulatedObject.masse_kg` et `frottement`,
  `SimulatedRobot(plateaux=...)`, glissement, équilibre des forces du
  carton porté, chutes relevées (`chutes`).
- Cinématique : mêmes résultats au bit près, deux à trois fois plus vite.
- Dépose : avant de descendre, l'OS vérifie aussi que les mains pourront
  s'ouvrir sur place en bas (à quelques mm près). Si non, il refuse, et le
  carton reste tenu sans que rien ne bouge. En bas, si elles ne peuvent pas
  s'ouvrir là où elles sont, il ne lâche jamais le carton : il le remonte,
  tenu. Avant, il rouvrait les roulis, et les mains remontaient en s'ouvrant
  (carton lâché 3,4 cm au-dessus d'un plateau de 71 cm).
  `test/test_depose_limite_portee.py`.
- `ReglagesPrise.masse_max_kg` : 1,2 kg (c'était 1 kg, la masse du seul
  carton T1). Un carton pesé au-delà est reposé dès la pesée, ni serré plus
  ni porté. Le plafond est jugé sur une pesée tarée, la hausse des couples
  depuis la fermeture (`poids_tare`), où leur biais s'annule : sans
  calibration, un carton de 1 kg pesait de 0,77 à 1,23 kg ; taré, de 0,92
  à 1,05.
- Tests : la dépose de `test_prise_mesuree` §2 et de
  `test_sdk_services_haut_niveau` §3 se fait sur un plateau à 75 cm au lieu
  de 70. Porté là où les mains l'ont serré, ce carton est posé jusqu'à
  72 cm ; à 70, il est refusé proprement. `test_serrage_poids` §2 vérifie
  désormais deux refus pour « trop lourd » : 1,6 kg reposé dès la pesée, et
  1 kg avec des poignets plus faibles, pour qui le serrage ne suffit pas
  dans les plafonds.

### Essai GPU de main (T1, 6 novembre 2026, 18 h 21) : poids gardé trop haut, carton tordu au retour

Constat GPU : couples fiables, prise parfaite, « 11.4 N de poids » pour un
carton de 9,8 N, carton tordu de 9,7° entre les mains au retour, marge de
frottement 1,58 au port : à reposer (le carton n'est pas tombé). Rejoué dans
`test_rejeu_port_t1821.py`.
- Poids pesé une fois, bras immobiles, en haut du levage, avant de serrer
  plus : médiane d'une fenêtre de lectures (`ManipulationService.poids_carton`,
  au journal). Le serrage requis et la marge de frottement au port se
  calculent sur lui ; le plus grand poids lu (11,44 N : la toute première
  lecture après la remise à zéro de la moyenne, à la confirmation) ne sert
  plus qu'au contrôle de glissement du port, inchangé. Le serrage d'après le
  poids monte en haut du levage, plus en levant.
- Retour en corps rigide (`ReglagesPrise.tol_rigide_m`, `tol_rigide_deg`,
  `pas_chemin_rigide_m`, `saut_rigide_rad`) : les deux mains gardent leur
  orientation et suivent la même translation, chemin vérifié d'avance (sans
  saut de posture, avant-bras au-dessus du plateau) ; sinon rapproché moins,
  ou pas du tout. Six articulations commandées par bras au moins.
  `ChaineBras.pose`.
- Roulis et tangage du carton estimés sur les mains mesurées pendant le
  retour (`ManipulationService.rotation_carton`) : au-delà de
  `rotation_ramener_max_deg`, le geste s'arrête et l'on resserre au port.
- Objet tenu en corps rigide : la dépose sur un plateau et la montée
  au-dessus (`franchir`) vérifient tout le chemin avant de bouger. Plateau
  hors d'atteinte : l'objet reste tenu là où il est, sans geste
  (`place()` : FAILED/OUT_OF_REACH, comme avant). Les angles ne sont plus
  jamais interpolés : un geste arrêté en chemin s'arrête au dernier point
  tenu. Les plateaux bas sortent d'atteinte (robot simulé : vers 70 à 75 cm).
- Robot simulé : `SimulatedRobot(poignets_29dof=True)`, tangage et lacet du
  poignet commandés comme sur le G1 29 DOF (7 articulations par bras) ; par
  défaut, comme avant (HAL 23 DOF).
- `test_rejeu_port_t2157.py` : section 3 refaite sur le poids pesé (10,0 N
  au lieu de 11,1) : le serrage requis passe à 12,5 N par main, les
  poignets le donnent, le carton n'est plus « trop lourd », marge au port
  entre 2,08 et 2,20.

### Essai GPU de main (T1, 5 novembre 2026, 21 h 57) : prise parfaite, glissement au port

Constat GPU : prise parfaite, puis le carton glisse au port ; l'OS le voit
(« ne pèse plus sur les mains »), arrêt propre. Rejoué dans
`test_rejeu_port_t2157.py` : 6,3 N par main pour 10,9 N de poids (marge de
frottement 0,9), consigne droite desserrée de 5 mm par le plafond du
poignet sans jamais être rendue, traction de 3 N vers un torse hors
d'atteinte ; les mains ne s'écartent pas, la marche balance mains et carton.
- Serrage d'après le poids (`ReglagesPrise.securite_serrage`,
  `frottement_serrage`, `marge_serrage_n`, `penetration_poids_max_m`,
  `duree_serrage_poids_max_s`, `cede_max_m`) : requis
  `securite × poids / (2 μ)`, atteint en haut du levage avant de ramener,
  plafonds de couple inchangés ; sinon le carton est reposé, « trop lourd
  pour ces mains ».
- Ramener : torse hors d'atteinte, rapproché en position, sans arrêt sur un
  effort vers le robot.
- Port (`ecart_face_port_m`, `duree_resserrage_s`) : consigne desserrée par
  un plafond rendue dès que possible ; mains écartées ou marge de frottement
  sous le coefficient : base arrêtée, resserrage, sinon à reposer
  (`marge_frottement`, `serrage_requis`, `serrage_vise` lisibles sur le
  service).
- `test_contact_geometrique.py` : la borne de 2 cm dans la vraie face vaut
  du toucher au levage ; au-delà, celle du serrage d'après le poids (6 cm).
- À savoir : sur les données de cet essai, le serrage requis (13,9 N par
  main) demanderait aux poignets plus que leur plafond : le prochain essai
  devrait reposer ce carton, « trop lourd pour ces mains ».

### Essai GPU de main (T1, 5 novembre 2026, 16 h 06) : carton levé, il pivote et tombe

Constat GPU : couples mesurés et fiables, contact vu par la force, serrage,
levage ; puis le carton pivote autour de la ligne des mains et tombe ; force
estimée 35 % au-dessus de celle du juge.
- Point de contact des mains : 11 cm au-delà du repère de la main, le long
  de la main (`ReglagesPrise.contact_main_m`, déclarable par le robot :
  `MesuresBras.contact_main_m` ; `ChaineBras.bout_m`, `ModeleBras.au_contact`).
  C'est la « main » de toute la géométrie de la prise et de l'estimation de
  la force : la surestimation était un bras de levier (gain 1,3 à 1,4, sans
  biais), rejouée sur les couples de l'essai (`test_rejeu_prise_t1606.py`).
  Les repères des mains ne servent plus qu'au contrôle capteur contre
  modèle ; la règle « objet entre les mains » (exemption du gardien) se juge
  au point de contact, mêmes marges.
- Ligne des mains par le centre de gravité : la prise vise les points de
  contact au milieu des faces ; avant de lever, la ligne des points de
  contact mesurés doit passer par le centre de gravité, à `tolerances_cg`
  près (1,7 cm en profondeur, 10 cm en hauteur), tirées du couple que les
  mains caoutchouc retiennent (`couple_retenu` : `frottement_main`,
  `rayon_contact_main_m`, `masse_max_kg`, `securite_basculement`). Dans
  l'essai, elle passait à 11 cm. `distance_ideale` garde la posture des bras
  d'avant, l'objet `contact_main_m` plus loin.
- Port : levage lent et progressif (4 cm en 2 s, départ et arrivée en
  douceur) ; carton ramené vers le torse au plus près que les bras le
  permettent sans changer de posture en chemin, avant-bras au-dessus du
  plateau, arrêt au toucher du torse (`appui_torse_m`, `force_torse_n`,
  `retard_torse_m`) ; le journal dit s'il le touche, sinon où il s'arrête.
- Rotation : caméra de tête quand elle voit le carton (`MesuresBras.rotation`,
  `rotation_dessus`) : au-delà de `rotation_max_deg`, il est reposé doucement
  sur la table, la prise échoue avec la raison. Les couples ne voient pas
  cette rotation (couple plafonné au frottement des mains, sous leur bruit) :
  ils voient ses suites, le poids qui quitte les mains au port
  (`part_poids_min`, `duree_perte_s`) : la base s'arrête, c'est signalé.
- Banc T1 : `t1_prise.csv` de la fermeture au port (tâche de l'app, angles,
  ce que l'OS estime, orientation réelle du carton, son centre par rapport
  aux mains, point de contact réel PhysX) ; juge : orientation par phase et
  pendant le port, jusqu'à la chute.

### Essai GPU de main (T1, 5 novembre 2026, 12 h 50) : prises refusées sur une force fausse

Constat GPU : 5 prises, 0 triée, toutes « serrage insuffisant (-2.9 à
-3.4 N) » ; juge : 10 contacts manqués, alors que les mains serraient le
carton à 6 à 9,5 N.
- Contact : l'OS l'avait vu en géométrie sur les 10 mains ; le juge du banc
  le perdait (contacts effacés au même pas que l'échec). Il garde désormais
  chaque contact estimé dès qu'il paraît (`JugeContacts.pas(estimes=…)`).
- Couples : le banc lisait les efforts imposés aux articulations (nuls en
  commande de position), l'OS ne recevait que du bruit. La calibration des
  couples juge s'ils suivent la pesanteur du modèle
  (`CalibrationCouples.fiabilite`, `ManipulationService.couples_fiables`).
  S'ils ne la suivent pas, la force à la main ne décide plus ni du contact,
  ni du serrage, ni de la confirmation au levage : géométrie et retard du
  roulis (contact), main retenue par l'objet à au moins
  `ReglagesPrise.retard_serrage_m` de sa consigne et immobile à
  `glissement_serrage_m` près (serrage). Rien entre les mains : toujours
  refusé.
- Arrêt de sécurité qui dure pour la même cause : l'app de tri le signale
  au bout de `ConfigTri.alerte_meme_cause_s` (20 s), reprises brèves
  comprises, avec la cause (`FacadeServices.cause_arret` : raison du
  gardien, de combien le point dépasse le bord de quelle table, carton
  suivi le plus proche). Banc : un carton dérangé par essai attend 40 s
  l'opérateur simulé, pour voir l'alerte.
- Isaac Sim : le pont (`IsaacSimBridge.couples`, `read_feedback`,
  `read_all_raw`), le backend et le banc T1 lisent l'effort MESURÉ par la
  physique (`get_measured_joint_efforts`, choisi par
  `bruit_couples.source_couples`), et non plus les efforts imposés
  (`get_applied_joint_efforts`, nuls en commande de position) ; la source
  est dite au démarrage, et le repli sur les imposés aussi. Les
  vérifications du couple contre les limites de l'URDF faites jusqu'ici
  dans Isaac Sim (campagne de validation S1.2, garde-fou, plafonds de la
  prise) lisaient zéro : elles n'ont rien prouvé.
- Calibration des couples : pente près de -1, le journal suggère un signe
  inversé.

### Essai GPU de main (T1, 5 novembre 2026) : carton entier à la pose d'attente

Constat GPU : aucune prise tentée, 0 trié ; à chaque accostage, carton
« pas revu de façon cohérente après l'arrêt », détection « écartée : trop
grande » ; attentes de sécurité à ×0,99.
- Pose d'attente calculée (`FacadeServices._recul_attente`) : la plus proche,
  entre `ConfigFacade.recul_insertion` (0,28) et `recul_attente_max`
  (0,80 m), d'où les 8 coins du carton tombent dans l'image de la caméra
  de tête, à `marge_cadrage` (5 %) du bord. Nouveau :
  `PerceptionService.projeter(points, base=None)` (pixels et profondeur
  d'après la calibration et l'arbre de repères, pour la pose actuelle ou
  une pose de base donnée) et `PerceptionService.taille_image`.
- Fantômes (`PerceptionCouleur`) : `surface_max` (25 % de l'image)
  remplacé par `dims` (dimensions des cartons) : écartée si le cadre touche
  les quatre bords, ou si la taille métrique (masque et profondeur,
  `taille_metrique`) ne peut pas être un carton. Diagnostic par détection :
  `rejet`, `bords`, `part_image`.
- Observation : raison exacte de chaque image écartée, au journal.
- Arrivée à un poste par la seule navigation : phases ARRET puis POSTE,
  la base s'arrête et `navigation()` ne rend ARRIVE qu'au bout de
  `duree_visee_s` ; la recherche du carton part donc base immobile.
- Bande morte déclarée : `GR00TWBCAdapter.bande_morte` (0,05, son seuil de
  politique d'équilibre), robot simulé léger 0, `G1LocomotionAdapter` None.
- Détecteur des cartons : `detecteur_carton()` (owlvit_detector.py), OWLv2
  au seuil 0,10 par défaut, OWL-ViT (0,06) en repli s'il ne se charge pas ;
  banc T1 : `--detecteur owlv2` par défaut.

### Essai GPU de main (T1) : carton revu après l'arrêt, biais des couples, prise au milieu

Constat GPU (T1, 240 s, opérateur actif) : 0 trié ; 4 contacts manqués.
- Carton revu après l'arrêt (`FacadeServices`, phase OBSERVATION) : toute
  estimation est oubliée à chaque accostage et à chaque nouvel essai ; à la
  pose d'attente, robot immobile et bras ouverts, la prise exige
  `ConfigFacade.images_observation` (3) images prises APRÈS l'arrêt,
  cohérentes à `tol_observation_m` (1 cm) et `tol_observation_deg` (3°)
  près, sinon le robot regarde encore (`observation_max_s`), puis renonce.
  Carton qui a bougé : « a BOUGÉ de … » au journal, cible suivie,
  réalignement (`tol_realignement_m`, `realignements_max`).
  `recul_insertion` 0,18 → 0,28 m (tout le dessus du carton dans le champ
  de la caméra de tête du banc T1). Prise refusée sans ces images.
  `chercher(couleur, fusion=False)`, `instant_image`.
- Horodatage des images : `PerceptionService.derniere_image_ns` ;
  `IsaacSimCamera(horloge_ns=…)` (banc T1 : instant simulé du rendu, et non
  plus heure murale de la lecture) ; `SimulatedPerception.derniere_image_ns`.
- Biais des couples : `CalibrationCouples` (prise.py) ;
  `ManipulationService.echantillon_calibration_couples()`,
  `terminer_calibration_couples()`, `biais_couples`,
  `stats["biais_couples_nm"]`, `stats["residu_couples_nm"]` ; la force à la
  main se calcule sur les couples corrigés (pas les plafonds de couple).
  Banc T1 : relevés pendant la calibration des mains, biais et résidu au
  journal.
- Filet « main déjà en appui » : force corrigée des biais (seuil inchangé)
  et géométrie, la main retenue en dehors de sa consigne à la pose
  d'ouverture (`ReglagesPrise.retard_appui_m`,
  `stats["retard_ouverture_cm"]`).
- Zéro des couples : gains raidis dès le placement, τ0 pris au moins
  `ReglagesPrise.duree_raidissement_s` (0,5 s) après le dernier changement
  de gains (le bras qui bougeait pendant la fenêtre du zéro décalait la
  force relative : mauvais signe, contacts manqués).
- Point de prise : mains au moins `ReglagesPrise.recul_face_min_m` (7 cm)
  derrière la face avant (`avance_max()`) ; sinon « hors de portée, se
  rapprocher ». `ConfigTri.rapprochements_max` (2) : prise hors de portée →
  nouvel accostage, puis colis signalé ; `FacadeServices.raison_manipulation()`.
- Banc T1 : `t1_prise.csv` (chaque pas de fermeture et de serrage, par main :
  forces estimée et réelle, faces, couples ; `ManipulationService.releve_fermeture()`),
  ajouté au .zip par `recuperer_t1.sh` ; diagnostic d'arrêt de sécurité
  (carton le plus proche, dépassement du bord, main la plus proche) et de
  fin non propre ; hauteur du bassin comparée robot posé ; vue de diagnostic
  sans les cadres 2D de la caméra de tête.

### Sécurité : marche sous batterie critique, fin de suivi sous arrêt d'urgence

Deux courses présentes sur `main`, vues en CI (intermittentes) :
- **Batterie critique** : le dernier `walk()` d'une app, reçu entre l'arrêt
  critique et la mort de l'app, faisait encore avancer le robot (~2 cm)
  jusqu'au pas suivant du service d'énergie. `LocomotionService.verrouiller()`
  interdit toute marche à chacun de ses pas (consigne non nulle refusée,
  vitesse nulle appliquée), d'où qu'elle vienne ; `EnergyService` verrouille
  à l'entrée en état critique et déverrouille à sa sortie (recharge).
- **Suivi sous arrêt d'urgence** : l'arrêt d'urgence tue l'app, la fin de son
  hook arrêtait le suivi avec « CANCELLED / fin du hook » avant que le suivi
  ne voie l'arrêt d'urgence. `RobotContext._fermer()` donne maintenant le
  motif de l'interruption (arrêt d'urgence d'abord) : ESTOP.

### Perception du carton : masque, nuage de points, boîte orientée, recalage au toucher

Constat GPU (PR 16) : mains 2,5 à 5 cm trop en avant du milieu des faces ;
le centre perçu était celui de la face avant, dans un cadre qui déborde.
- `axis_os/services/perception/boite.py` (numpy seulement) : `plan_ransac`,
  `rectangle_minimal`, `ajuster_boite` (`BoiteEstimee` : centre, lacet,
  résidu, couverture du dessus, hauteur de la table), `FusionCarton`,
  `points_du_masque`.
- `Sam2Segmenteur` (`sam2_segmenteur.py`, SAM 2.1 tiny) et `Owlv2Detector` :
  révisions épinglées, safetensors, chargement refusé sinon.
  `OwlViTDetector.MODELE`, `REVISION`, `CLASSES`.
- `PerceptionService(segmenteur=…)` ; `derniers_points`, `derniers_masques`
  (lecture seule).
- Façade de l'app de tri : boîte ajustée sur les images fusionnées et les
  points du LiDAR (`FacadeServices(points_lidar=…)`) ; `ConfigFacade` :
  `residu_max_m`, `couverture_min`, `fusion_reset_m` ; « prise refusée —
  carton mal vu » ; `Colis.lacet`, `mal_vu`, `vu` ; le lacet perçu passe à
  la prise.
- Prise : recalage au toucher avant de serrer (`ReglagesPrise.recalage_max_m`,
  `ManipulationService.recalage`, `stats["recalage_m"]`,
  `etat_visible()["recalage"]`) ; bornes du serrage depuis les faces
  mesurées au toucher, une main déjà au-delà reculée jusqu'à sa borne.
- Ouverture avant de fermer : `jeu_ouverture_m` 4 → 5 cm, au moins
  `recalage_max_m` + `marge_ouverture_m` (2 cm), vérifié à la construction
  de `ReglagesPrise` (ValueError sinon). Filet avant de fermer : force
  absolue de chaque main vers l'objet au-delà de max(`force_appui_n`,
  `sigmas_appui` × bruit au repos) : « main déjà en appui sur l'objet »,
  prise refusée ; `ManipulationService.force_avant_fermeture`,
  `stats["force_avant_fermeture_n"]`, valeur au journal.
- Banc T1 : pose de la caméra de tête par son montage sur le bassin ;
  `--detecteur owlvit|owlv2`, `--seuil-detecteur`, `--sans-sam2`,
  `--images-perception` ; `banc_perception.py` compare les détecteurs ; vue
  du robot : masque, points retenus, plan de la table, boîte pleine, boîte
  recalée. `installer.sh` pré-télécharge OWLv2 et SAM 2.1. Licences et
  versions : `docs/demo_tri_usine.md`.

### Force estimée à la main, serrage en cartésien (constat GPU du 2026-10-30)

Constat : contact vu, puis « serrage insuffisant (0,1 à 0,4 N·m) » : le
serrage ne mesurait que le couple du roulis.
- `ChaineBras.jacobienne()`, `ChaineBras.couples_gravite()` (masses de
  l'URDF), vérifiées contre des différences finies et contre Pinocchio.
- Force à la main : pseudo-inverse amortie de Jᵀ sur les couples des 7
  articulations du bras, poids retiré, filtrée ; bruit mesuré au repos avant
  chaque fermeture (journal). `ReglagesPrise` : `force_contact_n`,
  `force_serrage_n`, `force_min_n`, `force_deja_n`, `amorti_force_m`,
  `filtre_force`, `duree_bruit_s`, `sigmas_contact`, `pas_serrage_*_m`,
  `duree_serrage_max_s` (jamais un serrage sans fin) ;
  `effort_serrage_nm`, `effort_min_nm`, `vitesse_serrage`, `serrage_max_rad`
  retirés (serrage en newtons à la main).
- Contact : signal « force » ; couple du roulis, poids retiré ; retard
  géométrique pris depuis le début de la fermeture.
- Serrage en cartésien sur tout le bras, borné à largeur/2 -
  `penetration_max_m` (main réelle) ; plafond de couple sur chaque
  articulation du bras. `MesuresBras.commandables` ; efforts de tous les bras
  (`efforts_valides(optionnels=…)`).
- Gestes avec l'objet (levage, transport, dépose) : les mains commandées au
  serrage suivent en translation le milieu des mains mesurées, lacet d'épaule
  et poignets gardés ; avant, la main d'un carton décalé de 2 cm lâchait au
  premier pas du levage.
- Robot simulé : bras souples (ressorts aux gains du banc), main arrêtée sur
  la face de l'objet (`SimulatedObject.raideur_n_m`), couples = poids + Jᵀ F,
  `forces_contact` (vérité), `bruit_couples`, `souplesse_poignets`.
- Banc T1 : juge par rapport de contact PhysX posé avant `world.reset()`,
  lacet réel du carton par phase ; vue de diagnostic au-dessus des mains
  (`t1_vue_diagnostic.mp4`, `/vue_diagnostic.jpg`, `SuiviDirect.image_vue`) ;
  flèche de la force estimée.

### Contact décidé en géométrie ; l'OS ne reçoit que les signaux du vrai G1 (constat GPU du 2026-10-29)

Constat : 0/2, « fermeture au bout de sa course sans contact », mains
contre le carton : le poignet et le coude cédaient, le roulis suivait sa
consigne.
- **Contact** : couple, retard du roulis, ou face intérieure mesurée en
  retard d'au moins 1 cm sur la face commandée près de la face attendue
  (`ReglagesPrise.retard_face_m`, `tol_face_contact_m`). **Borne** : la face
  commandée s'arrête à largeur/2 − `penetration_max_m` (`course_sup_rad`
  retiré) ; tout le bras est interpolé si le roulis n'y suffit pas.
- `MesuresBras.raideur`, `MesuresBras.arret_urgence` : poignets et coude
  raidis pendant la prise, gains rendus au dépôt, à l'échec, à la
  réinitialisation et sur arrêt d'urgence.
- `ManipulationService.objet_entre_les_mains()`, `etat_visible()` (lecture
  seule) ; `PerceptionService.dernieres_faces` (lecture seule).
- `axis_os/services/manipulation/estimation.py` : hauteur du bassin
  (jambes, centrale inertielle), inclinaison vue des mains.
  `ChaineBras.depuis_urdf(fin=…)`.
- `IsaacSimBridge.bruit_couples` (`bruit_couples.py`) : couples estimés.
  None par défaut (couple exact, campagne de validation) ; T1 l'active.
- Banc T1 : mains, vérification, inclinaison et hauteur du bassin calculées
  des signaux réels ; juge des contacts (`sim/validation/banc_prise.py`),
  vue du robot (`banc_vue_robot.py`, `t1_vue_robot.mp4`, `/vue_robot.jpg`,
  `SceneRecorder.image(incrustation=…)`, `SuiviDirect.image_robot`).
- Évaluation : compteurs du juge (`CONTACTS_JUGE`) par essai et au bilan.

### Fermeture géométrique, bras affaissés, profondeur perçue (constat GPU du 2026-10-29)

Constat : 0/5, « rien entre les mains » ×5, calibration des mains juste
(0,0 cm). Mains 3,3 cm sous leurs cibles (bras qui s'affaissent) ; au
refus, leurs faces intérieures étaient à ~0,5 cm du carton ; carton perçu
2 à 5 cm trop près.
- **Vide décidé sur les mains** : faces intérieures des mains (cinématique
  sur tous les angles mesurés) plus proches que la largeur de l'objet moins
  2 cm (`ReglagesPrise.vide_m`). L'angle du roulis ne fait plus que borner
  la consigne (`q_vide + course_sup_rad`) ; au bout de sa course sans
  contact : refus, avec l'écart des faces.
- **Affaissement compensé** : la correction du placement est cumulée (elle
  repartait de la cible à chaque fois), bornée à 10 cm par main
  (`compensation_max_m`) ; les bornes de fermeture sont recalculées pour les
  bras compensés ; hauteur vérifiée à 1,5 cm (`tol_hauteur_m`, 3 cm avant)
  avant de fermer ; la reprise repart de la visée compensée.
- **Perception** : `PerceptionService._point_de_face`. Chaque pixel de la
  boîte est reporté le long de son propre rayon ; le point rendu est le
  milieu de la face tournée vers la caméra (le plan qui porte l'objet
  écarté). Avant, la profondeur du haut de la face était portée le long du
  rayon du centre de la boîte : trop près, et trop haut. Sur des cartes de
  profondeur synthétiques de la scène T1 : écart en profondeur 2,5 → 1,2 cm,
  en hauteur 3,2 → 2,1 cm.
- Robot simulé : `affaissement_rad` (tangage mesuré plus grand que sa
  consigne).

### Calibrage des mains de la prise mesurée (constat GPU du 2026-10-28)

Constat : 0/5, « rien entre les mains » ×5 ; à la fermeture, les mains
étaient contre la face avant du carton, ~10 cm du milieu des faces.
- `CalibrationMains` (`prise.py`) : sur quelques postures, la main calculée
  par la cinématique (angles mesurés) contre la main mesurée par le robot ;
  au-delà de 1,5 cm (`ReglagesPrise.ecart_modele_max_m`), la prise mesurée
  est refusée (`ManipulationService.calibration_refus`). Le banc T1 la fait
  au début de sa boucle et écrit le bilan au journal.
- Avant de fermer : les mains mesurées et celles du modèle doivent
  concorder (1,5 cm) et toutes être au milieu des faces, sinon correction
  ou refus.
- Chaque échec ou refus de prise mesurée est journalisé
  (`ManipulationService(journal=…)`) : mains mesurées, mains du modèle,
  cibles, objet visé ; dans T1, plus la position réelle des cartons.
- `MesuresBras.vers_bassin` : repère complet du bassin (T1), pour que
  cibles, mains mesurées et cinématique soient dans le même repère.
- Fermeture près du contact : pas borné à 0,004 rad, quel que soit le
  temps entre deux pas.

### Correctifs de la prise mesurée (constats GPU du 2026-10-28)

- **Prise jugée « hors de portée » à tort** : le lacet de l'objet (repère
  monde) n'était pas replié ; devant un robot tourné d'un quart de tour
  (scène T1), un carton aligné sur la table donnait -90°, et les mains
  visaient l'avant et l'arrière du carton. Le lacet est maintenant
  l'écart entre les faces de l'objet et les axes du robot, dans
  [-45°, 45°] (la largeur est celle prise entre les mains). La
  cinématique garde à leur valeur mesurée les articulations qu'elle ne
  commande pas (taille, lacet d'épaule, poignets), aussi pour la garde
  des avant-bras au-dessus du plateau.
- **Chute déclarée à t = 0 en évaluation** : avant la boucle de T1, les
  attentes de rendu font avancer la physique sans la politique
  d'équilibre. Le robot est remis debout après elles, juste avant la
  boucle. `BaseState.pas_physique` (simulation) : `LocomotionService` ne
  décide rien, chute comprise, sur un état que la physique n'a pas encore
  mis à jour depuis son démarrage ; ensuite, chaque état est jugé comme
  avant. Sur un vrai robot (`None`), rien ne change.

### Prise mesurée d'un carton (2026-10-28)

`pick()`/`place()` ne changent pas de signature. Quand le robot donne les
couples et les angles de ses bras (`MesuresBras` : robot simulé
d'`axis_os.testing`, scène Isaac Sim T1), `ManipulationService` fait une
prise mesurée au lieu d'aller vers une posture fixe : portée par la
cinématique de l'URDF (refus `OUT_OF_REACH` avant tout geste), distance à
la table qui garde les avant-bras à 3 cm du plateau (façade de tri), mains
au milieu des faces, fermeture jusqu'au contact, serrage borné (5 N·m
visés, jamais plus de 10 N·m ni de la moitié du couple max du garde-fou),
levage vérifié avec une reprise, carton contre le buste, inclinaison
surveillée. Effort absent, non fini ou périmé : pas de serrage
(`SAFETY_LIMIT`). Sans mesures, la prise d'avant est inchangée. Rien n'est
contourné : JointSafetyGuard, gardien (exemption aux mêmes conditions),
VLAService, profils, arrêt d'urgence. Détail : `docs/demo_tri_usine.md`.

Banc GPU : compteurs du VLA par essai (total à part), inclinaison et
garde des avant-bras par essai, raison détaillée des échecs ;
`evaluer_vla.sh --reflexes` ; `gh` récent depuis le dépôt officiel (clé
vérifiée) ; sauvegardes en release brouillon par l'API, restauration
depuis `OS-AXIS/axis-os-ancien` ; vidéo réduite en 540p.

**Changements cassants** :
- robot simulé (`axis_os.testing.SimulatedRobot`) : la prise est mesurée.
  Le carton porté est contre le buste (centre à ~0,20 m devant le bassin,
  plus 0,30 m) et plus haut de 5 cm ; une prise peut être refusée pour des
  raisons nouvelles (hors de portée, rien entre les mains, effort
  illisible) ;
- `eval_vla.json` : `essais[].vla` compte l'essai seul (il cumulait) ; le
  total est dans `vla_total` ; les raisons d'échec de prise sont celles du
  service (« prise non confirmée » n'est plus la seule) ;
- application de tri : un carton encore penché après la correction arrête
  la mission (`ARRET`, intervention requise) ;
- `installer.sh` échoue s'il ne peut pas installer un `gh` récent.

### Autonomie sur une journée (API du SDK 1.2.0, 2026-10-28)

Le chemin ne change pas : `RobotContext`, pont JSON (schéma strict par
action), services, HAL normalisée ; permission vérifiée à chaque appel,
refus structurés, aucun mouvement sous arrêt d'urgence. Rien n'est contourné
ni affaibli ; le garde-fou articulaire devient plus strict.

**Nouvelles API** :
- `where_am_i()`, `places()`, `zones()`, `on_enter_zone()`,
  `on_exit_zone()` (`LOCATION`, NORMAL, montrée à l'installation) ;
  `go_to("quai 3")` accepte un nom de lieu ; code `FORBIDDEN_ZONE` ;
  manifeste : `required_places` (installation refusée si un lieu manque) ;
- `notify(title, message, priority=info|warning|urgent)`
  (`NOTIFICATIONS`, NORMAL) : texte borné et neutralisé, source imposée
  par l'OS, refus d'un texte qui se présente comme l'OS, 6 par minute dont
  2 urgentes (`RATE_LIMITED_APP`) ;
- manifeste : `triggers` (`TriggerSpec` : `daily`, `interval`,
  `battery_below`, `zone_enter`), permission `SCHEDULED_MISSIONS`
  (DANGEROUS, déclencheurs montrés à l'installation) ;
- `battery()`, `motors_health()`, `thermal_status()`,
  `on_thermal_change()` (`HARDWARE_HEALTH`, NORMAL) ; `safety_status()`
  donne aussi le statut thermique et le processeur (et la carte
  graphique) ;
- `play_sound(name, volume=…)` (`AUDIO_OUTPUT` : sons de l'OS, volume
  plafonné à 0,8, 20 par minute) ; `network_status()` (`SYSTEM_INFO`).

**Côté OS** :
- carte du sens (`axis_os/services/navigation/site_map.py`) : lieux nommés,
  station de charge, zones interdites, lentes et simples ; versionnée,
  vérifiée en entier, écrite par l'administrateur seulement ; un lieu à
  moins de 0,7 m d'une zone interdite est refusé (inatteignable) ;
- gardien de zones (`zones.py`) sur le service de locomotion : toute marche
  respecte les zones interdites et lentes ; le planificateur les contourne
  et replanifie quand la carte change ;
- centre de notifications (`INotificationSink`, `FakeNotificationSink`) ;
- ordonnanceur des tâches planifiées (`axis_os/store/runtime/scheduler.py`) :
  une mission à la fois, collisions départagées, aucun rattrapage, rien
  sous arrêt d'urgence, après une chute, hors des heures permises ou quand
  un service bloque les missions, réarmement de 300 s par déclencheur et
  par app, désactivable par l'humain, journal ;
- service d'énergie (`axis_os/services/energy.py`) : sous 20 %, missions
  refusées, mission en cours arrêtée (coopératif puis forcé), retour à la
  station par la navigation ; sous 8 %, arrêt sur place ; notifications ;
- santé matérielle (`axis_os/services/health.py`) : statut thermique,
  bridage de la marche, mesure absente ou périmée = critique ; sous
  température critique, missions arrêtées et refusées ;
- `PlayStoreRuntime` : `add_mission_blocker`, `running_apps`, `force_stop`,
  `stop_all_hooks`, `crash_reports` (rapports de plantage sans message,
  paramètres ni secret) ; `start_app` refusé sous un bloqueur ;
- HAL : `measures_motor_temperature()` ; `BatteryState` gagne `current`,
  `temperature`, `health_percent`, `cycles` (None si non mesurés).

**Protection thermique (JointSafetyGuard, plus stricte)** : elle
n'utilisait pas `temperature_max` (seuil fixe de 80 °C, avertissement à
65 °C inutilisé) et ignorait une température NaN. Désormais : seuil
critique = le plus bas de 80 °C et de `temperature_max` ; de 65 °C à ce
seuil, vitesse, couple et écart de position commandés plafonnés (jusqu'à
50 %, `THERMAL_DERATING`) ; température non finie = commande refusée.

**Kit de développement** : `axis_os.testing` simule la batterie qui se vide
et la station qui recharge, les températures des moteurs, les
notifications, les sons et le réseau ; exemple `examples/night_patrol`.

**Revues adversariales** (`test/test_autonomie_revue.py`, chaque constat
avec son essai, 7 vérifications en échec sur le code d'avant) :
- A1 : le bridage thermique laissait passer les commandes en position (le
  G1), dont le couple vient du PD ; l'écart de position est désormais
  bridé aussi ;
- A2 : huit intervalles décalés d'une même app donnaient 65 lancements en
  une heure ; réarmement de 300 s par app ;
- A3 : un `on_stop` lancé pendant le retour à la station emmenait le robot
  ailleurs ; tout hook en cours pendant un blocage est désormais arrêté
  (coopératif, puis forcé) ;
- A4 : un capteur qui oscille autour du seuil critique faisait 50 entrées
  en « critical » en 25 s ; hystérésis de 2 °C, une alerte par minute ;
- B1 : un nom d'app avec « ] » imitait la fin du préfixe imposé ;
- B2 : un nom de classe d'exception écrit par l'app pouvait porter une
  donnée personnelle dans un rapport ; seuls les types standard restent.

**Comportements qui changent** : un lieu à moins de 0,7 m d'une zone
interdite est refusé par la carte ; une température moteur NaN, ou au-delà
d'une `temperature_max` inférieure à 80 °C, fait refuser les commandes ; un
moteur entre 65 °C et son seuil critique refuse les commandes trop rapides,
trop fortes ou trop éloignées ; `SafetyStatus` et `BatteryInfo` ont de
nouveaux champs (à la fin, avec une valeur par défaut). Voir `SECURITY.md`,
limite connue n° 10.

### Suivi d'une personne (« suis-moi »), sans reconnaissance faciale (API du SDK 1.1.0, 2026-10-28)

Aucune reconnaissance faciale, aucun gabarit de visage, aucune donnée
biométrique ; aucune image ni découpe de personne écrite sur disque ou dans
un journal. Le suivi passe par le service de locomotion, donc par le
gardien de proximité et le garde-fou des articulations, sans aucune
exemption.

**Nouvelles API** :
- `people()`, `person_in_front(max_distance_m)` (`PEOPLE_DETECT`, NORMAL,
  montrée à l'humain à l'installation : « cette app détecte la présence de
  personnes ») : des `PersonInfo` (numéro temporaire, distance, direction,
  durée, confiance), rien d'autre ;
- `follow(person_id, *, distance_m=1.5, timeout_s=60, deadman_s=1)`,
  non bloquant, `follow_status()` (aussi battement de l'homme mort),
  `stop_follow()` (`PEOPLE_FOLLOW`, DANGEROUS, plus `PEOPLE_DETECT` et les
  droits de `walk`) ; issues `STOPPED_BY_APP`, `LOST`, `TIMEOUT`, `ESTOP`,
  `CANCELLED`, `DEADMAN`, `FALLEN` ; nouveaux codes `TARGET_LOST` et
  `DEADMAN`.

**Côté OS** (`axis_os/services/people/`) : `PeopleService` (détection à la
demande, position au sol par la profondeur ou la géométrie de la caméra,
suivi multi-personnes par filtre de Kalman et association à la ByteTrack,
ré-identification courte par les couleurs des vêtements, mémoire bornée,
mesures) et `FollowService` (distance cible au-delà de la zone où le gardien
arrête le robot, 0,25 m/s au plus, jamais en arrière, jamais dans un
obstacle de la carte, recherche bornée, jamais de changement de cible).
Détecteur réel : RT-DETR R18 (`PekingU/rtdetr_r18vd`, Apache 2.0, révision
épinglée, safetensors) ; secours : OWL-ViT. `GardienProximite.distance_arret()`
(lecture seule).

**Kit de développement** : `axis_os.testing` simule des personnes qui
marchent (`SimulatedPerson`), cachées par les obstacles et les autres, un
micro (`hear()`) et un temps accéléré (`time_scale`) ; exemple
`examples/follow_me` ; script Isaac Sim F1 (non exécuté).

**Revues adversariales** (`test/test_suivi_revue.py`, chaque constat avec
son essai, en échec sur le code d'avant) :
- A1 : une personne habillée pareil, apparue à 1 m de la personne suivie
  cachée, prenait son numéro (porte d'association en simple rayon) ; portes
  statistique (Mahalanobis) et physique (vitesse humaine) désormais ;
- A2 : un sosie passé près de la personne cachée rendait la reprise
  ambiguë sans le dire ; désormais LOST ;
- A3 : une reprise par l'apparence repartait aussitôt ; désormais une
  seconde d'immobilité (« verifying »), LOST si un sosie est visible, et la
  reprise est signalée à l'app ;
- A4 : une pose du robot non finie donnait une petite rotation ; désormais
  l'arrêt ;
- B1 : l'OS gardait en vie le contexte d'une app terminée (dernière issue) ;
  référence faible désormais.
Limite connue n° 9 de `SECURITY.md`.

**Changements cassants** : aucun pour une app existante. `stop_walking()`
arrête aussi un suivi en cours ; `walk()` rend `False` pendant un suivi ;
`SimulatedRobot.people` contient des `SimulatedPerson` (et non plus des
couples (x, y)), et `add_person()` en rend une (la personne est aussi vue par
la caméra simulée) ; `PlayStoreRuntime` reçoit
`people_service` et `follow_service` ; la version de l'API du SDK passe à
1.1.0.

### SDK v1 — un kit de développement complet (API du SDK 1.0.0, 2026-10-27)

Toute nouvelle API passe par `RobotContext`, par le pont JSON (un schéma
strict par action dans `SCHEMAS_ACTIONS`), puis par les services et la HAL
normalisée ; chacune exige une permission, déclarée et vérifiée à chaque
appel, et a ses tests (cas normal, permission manquante, arguments
invalides, arrêt d'urgence, capacité absente), en direct et depuis le
processus de l'app. Référence complète : `docs/API_REFERENCE.md`.

**Nouvelles API** (permission entre parenthèses ; DANGEROUS = fait bouger
le robot, confirmée par un humain à l'installation) :

- État et diagnostic : `robot_info()`, `has_capability(nom)`,
  `safety_status()` (`SYSTEM_INFO`, NORMAL) ; batterie mesurée par le
  driver (`IRobotHAL.get_battery`), sinon inconnue, jamais inventée.
- Services de haut niveau : `go_to(x, y, theta, *, timeout_s)`
  (`NAVIGATION_GOTO`, DANGEROUS), `pick(cible, *, size_m)`, `place(cible)`
  (`MANIPULATION`, DANGEROUS), `rest_pose()` (droits de `move_to_pose` ;
  posture définie par le driver, `IRobotHAL.get_rest_pose`).
- Cycle de vie : `should_stop()`, `check_cancelled()`,
  `report_progress(f, msg)`, `on_estop(cb)` (`MISSION_LIFECYCLE`, NORMAL),
  `on_alert(cb)` (`WATCHDOG_READ`), `on_low_battery(cb)` (`SYSTEM_INFO`),
  `ask_confirmation(question, *, timeout_s)` (`HUMAN_CONFIRMATION`,
  NORMAL). Côté OS : `PlayStoreRuntime.request_stop(app_id, source=)`,
  `get_progress(app_id)`, paramètre `human_interface` (`IHumanInterface`).
- Téléopération locale : `stream_targets("arms" | "walk", ...)` →
  `TargetStream` (`push`, `resume`, `metrics`, `close`) ; `TELEOP_STREAM`,
  DANGEROUS, plus les droits des commandes remplacées.
- Animations : format JSON « axis-animation » (`axis_os.store.sdk.animation`,
  validé avant de jouer), `play_animation(nom | dict | Animation, *, wait,
  timeout_s)`, `stop_animation()` (`ANIMATION_PLAY`, DANGEROUS, plus les
  droits de `move_arms`) ; `wave` et `point` fournies pour le G1.
- Parole et réglages : `speak(texte, *, language)` (`AUDIO_OUTPUT`, NORMAL)
  par `ISpeechSynthesizer` (aucun moteur fourni ; `FakeSpeechSynthesizer`
  pour les tests) ; réglages déclarés dans le manifeste (`SettingSpec`),
  choisis par l'utilisateur (`PlayStoreRuntime.set_setting`), lus par
  `get_setting(nom)` (`APP_SETTINGS`, NORMAL).
- Versions : `ctx.api_version` ; `AppManifest.min_sdk_version` (installation
  refusée si l'API de l'OS est plus ancienne ou d'une autre version
  majeure).
- Résultats : `ActionResult` (ok, status, code, message, data) et codes de
  refus structurés (`RefusalCode`) ; les refus traversent le pont avec leur
  code et redeviennent la même exception dans le processus de l'app
  (`InvalidArgumentError`, `MissionCancelled`, `CapabilityMissingError`,
  `BusyError`, en plus de `PermissionError` et `EstopActiveError`).

**Nouvelles permissions** : `SYSTEM_INFO`, `MISSION_LIFECYCLE`,
`HUMAN_CONFIRMATION`, `AUDIO_OUTPUT`, `APP_SETTINGS` (NORMAL) ;
`NAVIGATION_GOTO`, `MANIPULATION`, `TELEOP_STREAM`, `ANIMATION_PLAY`
(DANGEROUS).

**Kit de développement** : `pyproject.toml` (paquet `axis-os-sdk` 1.0.0,
non publié, `pip install .`, numpy seul en dépendance) ; `axis_os.testing`
(robot simulé léger avec les vrais services de navigation, locomotion,
manipulation et le gardien de proximité, `AppTestHarness`,
`ScriptedHuman`) ; commande `axis` : `validate`, `animation validate`,
`init` (gabarit qui montre `has_capability`, `should_stop`,
`report_progress`, et un test sur le robot simulé léger), `simulate`,
`publish --dry-run` ; trois exemples testés dans `examples/`
(`hello_robot`, `fetch`, `teleop_local`).

**Deux revues adversariales** (une app peut-elle faire bouger le robot sans
la bonne permission, pendant un arrêt d'urgence, plus vite que les limites,
ou sans humain quand il en faut un ?). Aucun mouvement sans permission ni
sous arrêt d'urgence n'a été trouvé ; les constats suivants sont corrigés,
chacun avec son test (`test/test_sdk_revue.py`, et les tests de chaque
partie) :

- R1 — `pick()` n'obtient l'exemption du gardien de proximité qu'autour d'un
  objet vu par la perception de l'OS (moins de 10 cm, moins de 30 s) ; une
  app pouvait nommer une « cible » là où il n'y avait rien.
- R2, R6, R9 — Un seul écrivain des bras (prise, animation, flux) et de la
  marche (`go_to`, flux) par app, et un seul contexte à la fois conduit le
  robot par les API de haut niveau (sauts de 0.57 à 0.62 rad mesurés ; une
  app détournait la navigation d'une autre). `request_stop` atteint tous les
  hooks en cours de l'app.
- R3 — Animations : vitesse et accélération commandées bornées pas à pas
  (162 rad/s² mesurés sur une animation validée), retard du fil jamais
  rattrapé d'un coup.
- R4 — `rest_pose` : au plus 1 rad/s (6.2 rad/s mesurés), jamais les jambes.
- R5 — Flux de marche : homme mort au plus 500 ms, le délai de la
  locomotion.
- R7 — Une action longue s'arrête si le processus de l'app meurt
  (plantage, quota) ; elle roulait encore 13 s, jusqu'à 3.9 m.
- R8 — `pick` annulé rouvre les bras et lève l'exemption ; une pose
  commencée va à son terme.
- R10 — Le flux de consignes s'arrête sur demande d'arrêt.
- R11 — L'exemption de `pick` exige les mains à la hauteur de l'objet.
- R12 — `ask_confirmation` transmet à l'interface humaine l'`app_id`
  vérifié, pas seulement le nom libre du manifeste.
- R13 — `go_to`, `pick` et `place` exigent aussi les droits des commandes
  qu'ils remplacent (règle de la somme).
- `poll_events` exige une permission d'événement ; une consigne de marche
  nulle ou une animation seulement lancée ne comptent plus comme mouvement
  réel pour la facturation.

Ce qui reste ouvert : `SECURITY.md`, limite connue n° 8.

**Changements cassants**

- `go_to` exige `LOCOMOTION_WALK` et `ACTUATORS_WRITE_LEGS` en plus de
  `NAVIGATION_GOTO` ; `pick` et `place`, `ACTUATORS_READ` et
  `ACTUATORS_WRITE_ARMS` en plus de `MANIPULATION`.
- `IHumanInterface.confirm(app_id, app_name, question, timeout_s)`.
- `Detection` gagne un champ `frame` (« base » ou « world »), en dernier :
  un appel positionnel existant reste valide.
- `PermissionError` et `EstopActiveError` héritent désormais d'`AxisRefusal`
  (toujours des `Exception`) et portent un `code`.
- Dans le processus de l'app, un refus structuré de l'OS (argument
  invalide…) lève l'exception correspondante au lieu d'un `RuntimeError`.
- Sous arrêt d'urgence, le bac à sable sert aussi `robot_info`,
  `has_capability`, `safety_status`, `should_stop`, `report_progress`,
  `poll_events`, `stop_animation` et la lecture ou la fermeture d'un flux :
  aucune ne fait bouger le robot.
- `axis-os init` génère un test fondé sur `axis_os.testing` au lieu
  d'IsaacSimHAL ; la commande s'appelle `axis` (`axis-os` reste accepté).
- `NavigationService` et `ManipulationService` protègent leurs méthodes par
  un verrou (`services.base.sous_verrou`) : une sous-classe doit appeler
  leur `__init__`.

### Sécurité, changements cassants — ressources, identité des apps, intentions, marque IA (2026-10-21)

Limite n° 8 de `SECURITY.md`, et limites n° 2, 6 et 7 en partie (ce qui
reste ouvert y est décrit).

- **Plafonds de l'OS pour les quotas** (`profil.PLAFONDS_QUOTAS`) : CPU,
  mémoire et durée, plus stricts en `PRODUCTION` (100 %, 1 024 Mo,
  3 600 s) qu'en simulation et en développement (400 %, 8 192 Mo,
  7 200 s). Un manifeste qui en dépasse un est refusé à l'installation,
  avant toute question à l'humain, avec un message qui dit le quota, sa
  valeur, le plafond et le profil ; il n'est jamais ramené. `validate()`
  refuse un quota NaN, infini, nul, négatif ou d'un autre type.
- **Quotas et clé signataire montrés à l'humain** : `confirmer_au_terminal`
  affiche les quotas, l'empreinte de la clé qui a signé l'app, le nom
  inscrit pour elle dans le fichier des clés approuvées, ce que le
  registre sait de l'`app_id`, le prix (`decrire_prix`), et présente
  l'auteur comme déclaré. `signing.public_key_fingerprint()` donne
  l'empreinte.
- **L'arrêt d'urgence interrompt la mission en cours** : les appels de
  l'app reçoivent `ESTOP_ACTIVE` (sauf `log`, `get_recent_alerts`,
  `stop_walking` et `emergency_stop`), elle a 0,5 s pour rendre son résultat,
  puis son groupe de processus est tué (`SandboxState.KILLED`,
  `SandboxErrorKind.ARRET_URGENCE`), même si elle calcule ou attend une
  réponse de l'OS. La mission est notée
  `MissionResult.interrompue_par_arret_urgence`, échouée, jamais facturée,
  y compris quand l'app a elle-même déclenché l'e-stop. Le robot reste
  arrêté. `on_start` et `on_stop` appelés sous e-stop sont interrompus de
  même. `IsaacSimHAL.emergency_stop_all()` pose désormais `estop_active`.
- **Quota de mémoire persistante par app** : `MemoryService.app_store()`
  refuse au-delà de `MAX_CLES_PAR_APP` (1 000) clés ou
  `MAX_OCTETS_PAR_APP` (1 Mio) ; `remember()` rend alors False et la
  raison va au journal. Une valeur non JSON est refusée proprement.
- **Manifeste déclaré, signé avec le code** : `install_source()` lit le
  manifeste à côté du code (`manifeste_json.manifeste_texte`,
  `manifeste_depuis_texte`), couvert par la même signature
  (`signing.sign_app_package`, `verify_app_package`) ; aucune ligne de
  l'app ne s'exécute avant l'accord de l'humain, et le hook « manifest »
  du processus de l'app est supprimé.
- **Registre des apps** (`profil.lire_registre_apps`,
  `ecrire_registre_apps`, `creer_registre_apps`) : chaque `app_id` est lié
  à la clé qui l'a installé la première fois, avec la version la plus
  récente installée et l'empreinte (SHA-256) de son contenu signé ; une
  autre clé ne peut ni l'installer ni le mettre à jour, une version plus
  ancienne est refusée, même après un redémarrage, et la même version ne
  se réinstalle qu'avec le même contenu. L'empreinte est la même par
  `install()` et par `install_source()` (`play_store.empreinte_paquet`).
  Une entrée sans empreinte (écrite à la main, pour changer de clé) reçoit
  celle de la prochaine installation de ce numéro.
- **Mises à jour en production** : `update_source()`, même clé, version
  strictement plus récente ; facturation, nombre de missions et revenu
  conservés (aussi par `update_app()`). Une seule installation depuis la
  source à la fois.
- **Nouveau prix confirmé** : une nouvelle version qui change le modèle
  de prix ou augmente le prix demande l'accord de l'humain, même sans
  permission DANGEROUS. `DetailsConfirmation` (nouveau) porte ce que voit
  l'humain : `profil`, `signataire`, `nom_signataire`, `fichier_cles`,
  `liaison`, `prix`, `prix_precedent`.
- **Intentions vocales par app** : chaque app a son espace et son
  plafond (`IntentRegistry.MAX_INTENTIONS`, désormais par app) ; elle ne
  reçoit que ses intentions, ne peut pas réserver le nom d'une autre, et
  son vocabulaire est retiré à son arrêt.
- **Apps chiffrées chargées dans l'OS** (`packaging.load_app_from_encrypted_bytes`) :
  chaque module d'app reçoit un nom unique. Le nom tiré de `id()` de
  l'objet code pouvait resservir, et le module d'une app remplaçait
  alors celui d'une autre dans `sys.modules`.
- **Marque « IA » sur `walk()` et `move_to_pose()`** : paramètre
  `origine=ORIGINE_IA`, porté par `GR00TAction.walk(ctx)`,
  `LocomotionAction.walk(ctx)` (nouveau champ `base_velocity`),
  `VLAAction.move_to_pose(ctx)` et `LocomotionAction.move_to_pose(ctx)` ;
  sans `ACTUATORS_AI_DRIVEN`, refus avant tout mouvement.

Ce qui casse pour un appelant :

- `install_source(source, *, manifeste, code_signature, developer_public_key)` :
  `manifeste` (texte JSON) est obligatoire, et la signature attendue est
  celle du paquet (`sign_app_package(manifeste, source, clé)`), et non
  plus celle du code seul (`sign_app_file`). Pour une app chiffrée : `decrypt_verified_app_source(...,
  manifeste=...)`.
- En `PRODUCTION`, `PlayStoreRuntime` exige `registre_apps` (un fichier
  existant, créé une fois par `creer_registre_apps`), et un confirmateur
  qui porte `recoit_details = True` : il reçoit un `DetailsConfirmation`
  en troisième argument (c'est le cas de `confirmer_au_terminal`).
- Un manifeste dont un quota dépasse le plafond du profil, ou n'est pas un
  nombre fini strictement positif, est refusé. Les apps de démonstration
  à 8 192 Mo restent installables hors production seulement.
- `SemVer.parse()` est strict : chiffres ASCII, sans zéro en tête, espace,
  signe ni « _ » (« 1_0.0.0 » était lu 10.0.0).
- Un `app_id` s'écrit en minuscules ASCII, chiffres et « _ », en segments
  séparés par des points (`com.auteur.nom`) : un sosie (espace final,
  majuscules, lettre d'un autre alphabet) aurait été une autre identité.
- Avec un registre des apps, `install()` et `update_app()` (hors
  production) l'appliquent aussi ; une app non signée ne peut pas prendre
  un `app_id` déjà lié.
- `remember()` rend False au-delà du quota de l'app.
- Une mise à jour qui change le modèle de prix ou augmente le prix est
  refusée sans confirmateur configuré.
- Avec un registre, republier un autre contenu sous un numéro de version
  déjà installé est refusé : il faut un numéro plus grand.
- Un e-stop pendant `run_mission`, `on_start` ou `on_stop` arrête le
  processus de l'app ; une app qui avalait `EstopActiveError` pour continuer est tuée
  0,5 s après.
- `IntentRegistry.register(decl, app_id=None)`, `match(texte, app_id=None)`
  et `SpeechService.listen(duree, app_id=None)` prennent l'espace de
  l'app ; sans `app_id`, c'est l'espace de l'OS : il ne voit plus les
  intentions des apps, et une app ne reçoit plus celles déclarées sans
  `app_id`. Un faux service de parole doit accepter `app_id`, et un
  registre d'intentions de substitution offrir `register(decl, app_id=)`
  et `retirer(app_id)`.
- Une seule installation à la fois, `install()` et `update_app()`
  compris : une installation lancée pendant une autre rend False.
- Le quota de mémoire persistante compte chaque entrée telle qu'écrite
  dans le fichier (clé échappée comprise) : une app aux clés pleines de
  guillemets atteint son quota plus tôt.
- `ConfirmationPermissions` devient `Callable[..., bool]`.

### Sécurité, changements cassants — isolation des apps et profils d'exécution (2026-10-20)

Étapes 0 et 1 de `docs/isolation_apps.md`, et limites n° 1, 2 et 4 de
`SECURITY.md` (les parties qui restent ouvertes y sont décrites).

- **Pont IPC sans pickle.** Les échanges entre une app et l'OS sont des
  trames JSON (1 Mio au plus, JSON strict : ni NaN, ni infini, ni clé en
  double, ni entier démesuré, profondeur bornée), et chaque commande est
  vérifiée par le schéma de son action avant d'être exécutée : champ
  inconnu, absent ou du mauvais type -> `MALFORMED_COMMAND`. Une trame
  trop longue ou un flot de messages invalides arrête l'app
  (`SandboxErrorKind.PROTOCOL_VIOLATION`, nouveau).
- **Processus de l'app neuf, plus de fork.** Chaque hook (`manifest`,
  `on_start`, `run_mission`, `on_stop`) tourne dans `python -I` lancé avec
  `close_fds`, un environnement réduit à PATH et à la langue, et sa propre
  session ; il ne reçoit que le pont, recharge l'app depuis sa source
  (le texte vérifié pour une app signée), meurt avec l'OS, et tout son
  groupe de processus est tué à la fin de l'appel. `SandboxRunner.run()`
  passe aussi par ce processus.
- **Profil explicite obligatoire.** `PlayStoreRuntime(..., profil=Profil.X)`
  (`axis_os/store/runtime/profil.py`), jamais deviné. En `PRODUCTION` :
  signature obligatoire (`require_signed_apps=False` refusé), fichier local
  des clés de développeur approuvées obligatoire (`cles_approuvees`),
  `accepter_tout_SIMULATION` refusée, psutil exigé, et installation par
  `install_source()` seulement : le code d'une app n'est jamais exécuté
  dans le processus de l'OS. `SIMULATION` est refusé sur un robot réel.
- **`ACTUATORS_AI_DRIVEN` vérifiée à l'exécution** pour les consignes des
  actions d'IA du SDK (`ActuatorCommand.origine == "ia"`), aussi à travers
  `SetpointFollower.set_target(..., origine=ORIGINE_IA)`.
- **Correctifs de la revue du bac à sable** : la sortie d'une app est
  relayée par morceaux bornés (une ligne énorme ne fait plus grossir la
  mémoire de l'OS) et son relais s'arrête même si un processus lancé par
  l'app garde le tube ; le groupe de processus de l'app est tué avant
  d'être récolté ; le processus de l'OS n'est plus inspectable par ceux des
  apps (`prctl(PR_SET_DUMPABLE, 0)`, exigé en production) ; une écoute ne
  dure jamais plus que ce qui reste au hook ; le message de fin d'une app
  est vérifié et son texte d'erreur neutralisé ; l'état de facturation est
  relu avec son type ; `decrypt_verified_app_source()` donne aux apps
  chiffrées un chemin sans exécution vers `install_source()` ; le fichier
  des clés approuvées est lu sans suivre de lien symbolique ni bloquer sur
  un tube nommé, doit appartenir à root ou à l'utilisateur de l'OS et
  faire au plus 1 Mio.
- **Correctifs de la seconde revue** : le journal de mission tenu par l'OS
  est neutralisé (plus de caractère de contrôle, quelle que soit l'origine
  de la ligne), coupé à 1 000 caractères par ligne et borné à 1 million de
  caractères ; le relais de la sortie d'une app passe par poll (aucune
  limite sur le numéro de descripteur) et respecte sa borne ligne par
  ligne ; une écoute laisse la moitié du temps restant à la transcription ;
  le registre des intentions vocales est plafonné ; une date de
  facturation dans le futur est gardée (pas de refacturation) ; les
  erreurs de `validate()` sont neutralisées à l'affichage.

Ce qui casse pour un appelant :

- `PlayStoreRuntime` exige l'argument nommé `profil` ; `require_signed_apps`
  vaut désormais `None` par défaut (lu comme False hors production).
- Les paramètres de mission, l'état d'une instance d'app (attributs) et
  le résultat d'une mission (`metrics`) doivent être des données JSON :
  None, bool, nombres finis, chaînes, listes, dicts à clés textuelles (et
  énumérations, pour l'état). Un attribut qui n'en est pas une est recréé
  par le constructeur de l'app dans son processus ; un paramètre ou un
  résultat qui n'en est pas un fait échouer l'appel proprement.
- Une app définie dans un script lancé directement est rechargée sans le
  code de niveau module de ce script (seuls imports, définitions et
  constantes littérales sont repris) ; une classe définie dans une
  fonction ne peut plus tourner dans le bac à sable.
- `SandboxRunner.run()` n'accepte qu'une fonction désignée par son module
  et son nom (fonction de module, `time.sleep`, `random.random`), avec des
  arguments et un résultat JSON.
- `HALBridgeServer` et `HALBridgeClient` n'acceptent plus de files
  (`command_queue`, `response_queue`) : seul le pont JSON existe.
  `HALBridgeClient(canal)` ; `HALBridgeServer(ctx, canal=...)` puis
  `start()` sert un canal, ou `traiter()` est appelé par
  `SandboxRunner.run_app()`. Pour un essai dans un même processus, relier
  les deux par `socket.socketpair()` et `Canal`.
- En production, `install(objet)` et donc `update_app()` sont refusés ;
  `install_source()` refuse une app déjà installée (mise à jour depuis la
  source non prise en charge).
- Un `app_id` ne peut plus contenir « : » (réservé aux espaces internes de
  l'OS) ; par le pont, `listen()` est limité à 120 s et `get_joint_groups`
  exige `ACTUATORS_READ` (comme `get_full_state`, que `move_to_pose`
  appelle déjà) ; le journal de mission tenu par l'OS est plafonné à
  10 000 lignes et 1 million de caractères, 1 000 par ligne ; le
  processus de l'OS ne produit plus de vidage mémoire (core dump).
- Par le pont : une ligne de `log()` fait au plus 4 096 caractères (coupée
  par le client), et `declare_intent()` n'accepte que des `params` faits
  de chaînes (32 au plus, de 256 caractères) et au plus 16 groupes de 32
  mots-clés ; le registre des intentions refuse une 257e déclaration.

Tests : `test/test_profils_production.py` et
`test/test_isolation_durcissements.py` (nouveaux) ; la suite existante
passe, avec un profil ajouté à chaque construction de runtime.

### Sécurité, changement cassant — apps chiffrées : signature vérifiée avant toute exécution (2026-10-20)

Le chargeur d'apps chiffrées exécutait le code de niveau module de l'app
avant que sa signature ne soit vérifiée, et seule cette vérification,
faite plus tard par `install()`, établissait l'origine du code : le
chiffrement seul ne la prouve pas, puisque la clé qui sert à chiffrer est
publique.

- `load_app_from_encrypted_bytes()` et `load_app_from_encrypted_file()`
  exigent maintenant `code_signature` (la signature du développeur, faite
  avec `sign_app_code()`) et `developer_public_key` (la clé publique
  attendue du développeur, obtenue par un canal de confiance, jamais lue
  dans le paquet). La signature est vérifiée sur le code déchiffré avant
  toute compilation ou exécution : si elle est invalide ou malformée,
  `AppLoadError` est levée et aucune ligne de l'app n'est exécutée.

Test : `test/test_encrypted_app_packaging.py`, section 7.

### Changements cassants — permissions DANGEROUS confirmées à l'installation (2026-10-10)

Le niveau DANGEROUS promettait une confirmation humaine qu'`install()` ne
demandait jamais : une app qui déclarait `ACTUATORS_WRITE_ALL` ou
`ACTUATORS_AI_DRIVEN` s'installait sans que personne ait accepté qu'elle
fasse bouger le robot.

- `PlayStoreRuntime.install()`, et donc `update_app()`, refuse toute app
  qui déclare une permission DANGEROUS si le runtime n'a pas reçu de
  fonction `confirmer_permissions`, ou si cette fonction ne rend pas
  exactement `True`. Deux fonctions sont fournies : `confirmer_au_terminal`,
  qui pose la question à l'opérateur, et `accepter_tout_SIMULATION`, qui
  accepte tout, pour la simulation et les tests ; le constructeur refuse
  cette dernière avec un robot réel reconnu (aujourd'hui, le G1 en DDS).
- `AppManifest.validate()` refuse un manifeste qui exige
  `Capability.AI_POLICY` sans déclarer `ACTUATORS_AI_DRIVEN`. Il exige
  aussi que `permissions` et `capabilities_required` soient des listes de
  `Permission` et de `Capability`, rien d'autre, et refuse tout caractère
  de contrôle dans `app_id`, `name` et `author`, qui sont affichés au
  moment de la confirmation.

Test : `test/test_permissions_dangereuses.py`.

### Corrections — entrées non fiables refusées, après un audit de sécurité (2026-10-10)

- `LocomotionService` : une consigne de vitesse non finie (NaN ou infinie)
  est refusée et remet la consigne à zéro. Le bornage transformait NaN en
  vitesse maximale (`test/test_locomotion_non_finie.py`).
- `GardienProximite` : une pose, un horodatage ou un balayage invalide
  donne un arrêt.
- `SetpointFollower` : une cible non finie est ignorée, et une consigne
  horodatée dans le futur, ou avec un horodatage invalide, est tenue pour
  périmée.
- `VLACppConnector` : une action qui contient NaN ou inf est rejetée, et
  l'action est horodatée avant l'envoi de la requête plutôt qu'à la
  réception.
- `GR00TConnector` : taille des messages bornée (`taille_max_octets`,
  8 Mio par défaut) ; jeton d'accès facultatif (`api_token`). Changement
  cassant : seul un serveur sur la machine elle-même est accepté, sauf
  `autoriser_distant=True`, parce que ZeroMQ circule en clair ; pour un
  serveur distant, la voie prévue est un tunnel SSH.
- Détecteur OWL-ViT : poids épinglés par défaut (révision fixée, format
  safetensors). Changement cassant : sans hash de commit complet, le
  chargement est refusé, sauf `autoriser_non_epingle_SIMULATION=True`.

### Ajouts — connecteur GR00T N1.7 et VLAService (2026-10-06)

- `GR00TConnector` (`axis_os/store/sdk/ai/gr00t_connector.py`) : un
  connecteur VLA (interface `IVLAConnector`) vers le serveur de NVIDIA qui
  fait tourner un modèle GR00T N1.7, par ZeroMQ et msgpack-numpy.
- `VLAService` (`axis_os/services/policy/vla_service.py`) : fait tourner une
  politique VLA en mission sans jamais toucher un actionneur directement.
  Les bras passent par l'adaptateur et `JointSafetyGuard`, la base par
  `LocomotionService`.

### Ajouts — navigation, manipulation, gardien de proximité, G1 29 DOF (2026-09-25)

- `NavigationService` : chemin planifié par A* sur une carte déclarée, puis
  suivi par poursuite pure ; la position du robot vient d'une source
  injectée (en simulation, la pose lue dans la scène).
- `ManipulationService` : prendre et poser un objet, sans que l'app ait à
  connaître les angles des bras.
- `GardienProximite` (`axis_os/services/locomotion/proximite.py`) : passé
  à `LocomotionService` (paramètre `gardien`, facultatif), il plafonne
  chaque consigne de marche selon la distance aux obstacles vus par un
  lidar, jusqu'à l'arrêt.
- `UnitreeG1HAL(variante="29dof")` : la variante 29 DOF du G1, lue dans
  l'URDF officiel ; `"23dof"` reste la valeur par défaut. Pour cette
  variante, un adaptateur de marche GR00T Whole-Body Control
  (`GR00TWBCAdapter`).

### Ajouts — horloge du robot dans RobotContext (2026-09-24)

- `ctx.now()` et `ctx.sleep()` : l'heure du robot, simulée en simulation et
  réelle sur le robot. Une app les utilise à la place de `time.monotonic()`
  et de `time.sleep()`, pour se comporter de la même façon quand la
  simulation est ralentie.
- Correction : à travers le sandbox, une permission manquante lève
  désormais `PermissionError`, comme en direct. Elle devenait une erreur
  générique, que `walk()` avalait en rendant `False` : l'app ne pouvait pas
  savoir pourquoi elle avait été refusée.

### Ajouts — perception, marche et parole dans RobotContext (2026-09-23)

- `ctx.look_for()` et `ctx.describe_scene()`, qui exigent `SENSORS_CAMERA`,
  désormais appliquée.
- `ctx.walk()` et `ctx.stop_walking()`. `walk()` déclare une consigne de
  vitesse que l'OS fait appliquer par `LocomotionService` ; il exige la
  nouvelle permission `LOCOMOTION_WALK` (DANGEROUS) en plus
  d'`ACTUATORS_WRITE_LEGS`.
- `ctx.listen()` et `ctx.declare_intent()`, servis par le nouveau
  `SpeechService`, qui exigent `SENSORS_MICROPHONE`, désormais appliquée.
  Le G1 déclare son micro et son haut-parleur (`RobotCapability.MICROPHONE`
  et `SPEAKER`).
- Correction : `Capability.MEMORY_PERSISTENT` est disponible si et
  seulement si un service de mémoire est présent. Une app qui l'exigeait
  était jusque-là toujours refusée à l'installation.

### Ajouts — services de perception et de locomotion (2026-09-20 et 2026-09-22)

- `PerceptionService` (2026-09-20), avec l'interface `IObjectDetector` et un
  premier détecteur réel à vocabulaire ouvert, OWL-ViT.
- `LocomotionService` (2026-09-22) : une app pilote la marche par consigne
  de vitesse, sans connaître le robot ; le service délègue à un
  `ILocomotionAdapter` fourni pour chaque robot. Une consigne non
  rafraîchie à temps revient à zéro, et après une chute le service n'envoie
  plus aucune consigne.
- Changement cassant (2026-09-22) : `IMUData.angular_velocity` est exprimée
  dans le repère du capteur, et `G1LocomotionPolicy.build_observation()` et
  `step()` exigent `ang_vel_frame` (`"world"` ou `"body"`), sans valeur par
  défaut.

### Ajouts — HAL : groupes d'articulations, repères, caméra du G1 (2026-09-20)

- `JointGroup` (MANIPULATION, LOCOMOTION, OTHER) et `JointDefinition.group` :
  le driver déclare le groupe de chaque articulation, que le SDK devinait
  jusque-là à partir de mots-clés anglais. `infer_joint_group()` reste un
  repli pour un driver qui ne le déclare pas encore. Sur le G1, le torse est
  déclaré OTHER et reste accessible par `move_all()`.
- `axis_os/hal/core/frames.py` : arbre de repères et transformations
  rigides, sur la convention de TF (ROS), pour relier ce que voit la caméra
  au repère du robot.
- `G1RealSenseCamera` : driver de la caméra RealSense du G1 (interface
  `ICamera`).

### Ajouts — pilotage par une politique apprise (2026-09-19)

- `VLAAction.timestamp_ns` : l'instant où la politique a produit l'action
  (0 si elle n'est pas horodatée).
- `Permission.ACTUATORS_AI_DRIVEN` (DANGEROUS) et `Capability.AI_POLICY`.
  La permission n'est pas encore vérifiée à l'exécution (SECURITY.md,
  limite connue n° 2) ; depuis le 2026-10-10, elle est confirmée à
  l'installation (voir plus haut).
- `SetpointFollower` (`axis_os/services/policy/setpoint_follower.py`) :
  avance par petits pas vers la consigne d'une politique lente, avec une
  échéance de fraîcheur, et passe par les mêmes commandes que les apps,
  donc par `JointSafetyGuard`.
- Correction : à travers le sandbox, `get_full_state()` rend de vrais
  `ActuatorFeedback`, comme en direct, et non des dictionnaires.

### Documentation — les 3 apps de référence validées contre Isaac Sim (2026-09-19, session 4)

Complète `docs/isaac_lab_unitree_sim_status.md`. `SecurityPatrolApp`
et `WarehouseOpsApp` testées d'abord en Python pur sur 50 graines
aléatoires chacune (0 violation trouvée), puis confirmées contre
Isaac Sim (`deploy/isaac_sim_validation/test_s5_security_patrol.py`,
`test_s5_warehouse_ops.py`, même architecture `MainThreadSimPump`) :
SecurityPatrolApp (7 checkpoints, 2 détections de personne gérées
correctement, facturation 70.00€), WarehouseOpsApp (2 objets
manipulés avec succès, facturation 5.00€) — aucune violation de
sécurité dans les deux cas.

Les 3 apps de référence du Play Store AXIS-OS tournent désormais de
bout en bout — sandboxing complet, `JointSafetyGuard`, facturation —
contre un G1 physiquement simulé, sans aucune violation de sécurité.

### fix(package_sorting) — durée de mouvement restaurée à 0.3s, jamais sacrifiée pour la vitesse des tests

Correction d'une décision prise trop vite dans le commit précédent :
`MOVE_DURATION_S` avait été réduite de 0.3s à 0.15s pour faire passer
`test_heavy_integration.py` sous un timeout de test — un mauvais
compromis, signalé et corrigé : le temps d'exécution d'un test n'est
qu'un coût de développement, alors que réduire le nombre de pas
d'interpolation entame la seule vraie marge de sécurité disponible.

Raison supplémentaire de ne jamais grignoter cette marge :
`position_delta_max = torque_max / 40.0` dans le HAL simulé (voir
`UnitreeG1HAL._build_g1_joint_definitions()`) utilise une constante
UNIQUE de `kp=40` pour tous les joints, alors que le vrai driver
(`g1_dds_actuator.py::_DEFAULT_KP`) a un `kp` variable par moteur
(jusqu'à 100 sur certains genoux/chevilles) — un facteur 5 d'écart
entre bras (0.625 rad/cycle) et jambes (jusqu'à 3.475 rad/cycle). Un
mouvement validé comme sûr en simulation n'est donc pas
automatiquement sûr sur le vrai G1 : la vraie limite matérielle peut
être plus serrée que celle mesurée en sim sur les joints à `kp` élevé.

`MOVE_DURATION_S` restaurée à 0.3s. `test_heavy_integration.py`
(138s, 23/23) et le reste de la suite (43/43 fichiers au total)
passent toujours — le seul coût réel de cette correction est un
temps d'exécution de test plus long, jamais un vrai problème.

### fix(package_sorting) — mouvements de travail passés par move_to_pose(), 3 vraies violations éliminées

Trouvé en investiguant les 3 violations `POSITION_DELTA_LIMIT`
observées lors du premier test réussi contre Isaac Sim (voir
`docs/isaac_lab_unitree_sim_status.md`) : `move_to_pose()` (déjà
utilisée dans `on_start()` pour atteindre HOME au démarrage) n'avait
jamais été appliquée aux mouvements de TRAVAIL de la mission
(`_sort()`) ni au retour final vers HOME (`run_mission()`,
`on_stop()`) — ces trois points utilisaient encore `move_arms()`
direct. `REACH_LEFT`/`REACH_RIGHT` (0.8 rad) depuis HOME (0.0 rad),
puis `DEPOSIT_*` (0.8 rad sur un autre joint) depuis `REACH_*` :
chaque saut franchit `position_delta_max` (0.625) en un seul appel —
invisible en tests unitaires purs (jamais un vrai enchaînement de
positions successives), révélé uniquement en conditions physiques
réelles.

Premier essai (`duration_s=delay`, réutilisant le délai de tempo de
simulation de la mission comme durée de mouvement physique) a
lui-même révélé un second bug : `delay` vaut 0.02 à 0.08s selon
`speed_mode`, donnant `int(duration_s/step_s)=1` seul pas
d'interpolation avec le `step_s=0.05` par défaut de `move_to_pose()`
— revient exactement au saut direct qu'on cherche à éviter. Une
constante dédiée (`MOVE_DURATION_S=0.15`, 2 pas, marge de sécurité
confortable — 0.4 rad/pas contre une limite de 0.625) sépare
proprement les deux notions.

48/48 fichiers de test passent, aucune régression — y compris
`test_heavy_integration.py` (40 missions enchaînées), qui avait
d'abord dépassé son timeout avec une première valeur de
`MOVE_DURATION_S=0.3` plus prudente mais trop lente à l'échelle.

### fix(isaac) — quota mémoire du script de validation S5 corrigé (2026-09-19)

`deploy/isaac_sim_validation/test_s5_full_stack.py` : le quota mémoire
utilisé pour tester `PackageSortingApp` était resté à `2048` Mo dans
le fichier committé, alors que `8192` Mo s'était révélé nécessaire en
exécution réelle (voir la session documentée juste en dessous) —
perdu entre la correction en conteneur et le commit initial. Corrigé,
plus une vraie sous-classe picklable (`PackageSortingAppBigQuota`,
définie au niveau module) remplace le patch de méthode d'instance
fragile utilisé initialement.

### Documentation — pile complète validée de bout en bout dans Isaac Sim (2026-09-19, session 3)

Complète `docs/isaac_lab_unitree_sim_status.md` — résout le deadlock
PhysX identifié en fin de session précédente : `World.step()`/
`apply_action()` d'Isaac Sim ne sont pas thread-safe et bloquent dans
du code C sans relâcher le GIL, gelant tout le process (confirmé par
un test isolé — même `thread.join(timeout=15.0)` ne rend jamais la
main). `axis_os/hal/drivers/isaac_sim/bridge.py` : nouvelle classe
`MainThreadSimPump` — tous les appels Isaac Sim ont désormais lieu
exclusivement sur le thread principal, qui devient la boucle de
simulation pendant que la mission AXIS-OS tourne dans un thread
annexe. Corrige aussi la lecture (`JointSafetyGuard` lit un instantané
publié par le thread principal, jamais l'API Isaac Sim directement).

Premier test de bout en bout d'une vraie app AXIS-OS
(`PackageSortingApp`, via `PlayStoreRuntime` complet — sandboxing,
facturation, `JointSafetyGuard`) contre un G1 physiquement simulé :
mission réussie, 5/5 colis triés, 3 vraies violations
`POSITION_DELTA_LIMIT` détectées en cours de mission par
`JointSafetyGuard` en conditions physiques réelles, facturation
calculée correctement.

### Documentation — 23/23 joints validés contre notre propre URDF officiel dans Isaac Sim (2026-09-18, session 2)

Complète `docs/isaac_lab_unitree_sim_status.md` — résout directement
la divergence de nommage trouvée en session 1 (5 des 23 joints
différaient du G1 générique NVIDIA) en éliminant sa cause : au lieu
de charger le G1 de NVIDIA, import direct de notre propre fichier
URDF officiel (`g1_23dof_rev_1_0.urdf`) via `isaacsim.asset.
importer.urdf.URDFImporter` (API native d'Isaac Sim 6.1.0). Résultat
: exactement 23 DOF, correspondance parfaite avec
`G1_JOINT_ID_TO_MOTOR_INDEX` par construction.

`JointSafetyGuard` testé sur l'intégralité des 23 joints (pas un
sous-ensemble comme en session 1) : 23/23 commandes dangereuses
rejetées, 23/23 commandes valides acceptées et réellement appliquées
au robot physiquement simulé. Premier test complet du système de
sécurité AXIS-OS contre une vraie physique simulée, sur tous les
joints réels.

Tentative de connecter une vraie app (`PackageSortingApp`, via
`PlayStoreRuntime` complet) à ce même G1 — en cours, non résolue :
bloquée sur une erreur `AttributeError: 'NoneType' object has no
attribute 'is_homogeneous'` au second import URDF dans la même
session de conteneur, piste de reprise documentée (supprimer le
`.usd` généré avant réimport) mais pas encore vérifiée.

### Documentation — JointSafetyGuard validé contre un vrai G1 dans Isaac Sim (2026-09-18)

`docs/isaac_lab_unitree_sim_status.md` complété avec une vraie
percée, sur un chemin différent de la tentative Isaac Lab +
`unitree_sim_isaaclab` documentée précédemment (toujours bloquée,
inchangée) : Isaac Sim seul, via le conteneur Docker officiel NVIDIA,
avec `JointSafetyGuard` (le vrai code, pas un mock) connecté en
direct à un G1 physiquement simulé — une commande hors limites
rejetée, une commande valide acceptée et réellement appliquée au
robot, position finale mesurée après simulation cohérente avec la
cible demandée. Première fois depuis le début du projet que le code
de sécurité est validé contre une vraie physique simulée plutôt que
des acteurs mockés en tests unitaires.

Divergence de nommage trouvée et documentée entre le G1 du Nucleus
NVIDIA et `G1_JOINT_ID_TO_MOTOR_INDEX` (18/23 joints correspondent
exactement, 5 diffèrent — torse, coudes, poignets) — pas encore
corrigée, prochaine étape possible listée dans le document.

### Ajouts — mise à jour d'une app déjà installée (2026-09-16)

Comble un trou trouvé en testant le comportement réel d'`install()` :
rien n'empêchait d'écraser silencieusement une app déjà installée
(même `app_id`) — sans l'arrêter proprement si elle tournait, sans
vérifier le sens de la mise à jour, et en remettant à zéro l'état de
facturation (`one_time_billed`, `last_subscription_bill_time_s`)
comme pour une toute nouvelle installation.

- **`PlayStoreRuntime.update_app(new_app, allow_downgrade=False)`**
  — inspiré du cycle de vie réel d'Android (`PackageManager`) :
  - Refuse tout downgrade par défaut (`INSTALL_FAILED_VERSION_
    DOWNGRADE` d'Android — protection de sécurité connue, revenir à
    une ancienne version peut réintroduire une faille déjà
    corrigée). `allow_downgrade=True` lève ce refus explicitement.
  - Refuse la mise à jour si une mission tourne actuellement sur ce
    robot (`self._mission_lock` déjà pris, quelle que soit l'app
    concernée) — testé avec un vrai thread concurrent, pas
    seulement en théorie.
  - Arrête proprement l'ancienne version si elle est démarrée
    (réutilise `stop_app()` tel quel, mêmes garanties de
    sandboxing).
  - Réinstalle via `install()` — réutilise toutes les vérifications
    déjà en place (signature, permissions, capacités,
    `ProtectionLevel.SIGNATURE`) pour la nouvelle version ; une mise
    à jour n'est jamais un chemin plus permissif qu'une installation
    neuve.
  - Restaure l'état de facturation de l'ancienne entrée sur la
    nouvelle — une mise à jour n'est pas une réinstallation au sens
    commercial.
  - Ne redémarre jamais automatiquement l'app après mise à jour
    (cohérent avec `ACTION_MY_PACKAGE_REPLACED` d'Android, qui
    notifie sans redémarrer) — reste la responsabilité explicite de
    l'appelant.
- `test/test_app_update.py` — 6 sections, dont le cas le plus
  critique testé avec un vrai thread concurrent (mise à jour refusée
  pendant qu'une mission tourne réellement, pas seulement supposée).
  46/46 fichiers de test du projet passent, aucune régression.

### Ajouts — chargement d'apps depuis un fichier .axisapp chiffré (2026-09-16)

Complète le chiffrement HPKE (`encryption.py`, commit précédent) avec
le vrai chemin d'installation : `axis_os/store/runtime/packaging.py`.

- **`load_app_from_encrypted_bytes()`/`load_app_from_encrypted_file()`**
  — déchiffre un fichier `.axisapp` en mémoire, exécute le code
  déchiffré dans un module dédié pour en extraire la classe
  `RobotApp`, l'instancie, et retourne une instance prête pour
  `PlayStoreRuntime.install()`. Le code déchiffré n'est jamais
  réécrit en clair sur disque à aucune étape.
- Bug trouvé en testant le cycle complet de bout en bout (chiffrer
  une vraie app, la charger, l'installer via un vrai
  `PlayStoreRuntime`) : une classe créée par `exec()` dans un
  namespace transitoire n'est PAS picklable — `SandboxRunner`
  (correctif C4) pickle l'app pour la transmettre à son sous-process
  sandboxé, donc `on_start()`/`run_mission()` échouaient
  systématiquement pour toute app chargée ainsi. Corrigé en
  enregistrant chaque app chargée comme un vrai module dans
  `sys.modules` (nom unique par chargement), avec nettoyage garanti
  en cas d'échec (aucune fuite de module fantôme, vérifié
  explicitement).
- Limite de sécurité assumée et documentée, cohérente avec
  `signing.py` : le chargement dynamique exécute le code déchiffré
  avec les mêmes privilèges que le process appelant (comme un
  `import` normal) — le vrai sandboxing (process séparé, quotas) a
  lieu ensuite, dans `PlayStoreRuntime.install()`, inchangé.
- `test/test_encrypted_app_packaging.py` — 11 tests, dont le cycle
  complet à travers le sandboxing réel (`install`/`start_app`/
  `run_mission`, tous sandboxés), l'absence de fuite dans
  `sys.modules`, l'isolation entre deux apps chargées dans le même
  process, et le chargement depuis un vrai fichier `.axisapp`.
- 45/45 fichiers de test du projet passent, aucune régression.

### Ajouts — chiffrement des apps livrées au Play Store (2026-09-16)

Comble une demande explicite, distincte de la signature (`signing.py`,
inchangée) : une app, une fois livrée au Play Store, ne doit être
lisible que par AXIS-OS lui-même — pas par n'importe qui qui
obtiendrait le fichier publié.

- **`axis_os/store/sdk/encryption.py`** — `generate_platform_keypair()`,
  `encrypt_app_code()`/`decrypt_app_code()` (+ raccourcis fichier).
  HPKE (RFC 9180), cipher suite DHKEM(X25519, HKDF-SHA256) /
  HKDF-SHA256 / AES-256-GCM — la configuration recommandée par Google
  Tink pour la plupart des usages. Seule la clé privée plateforme
  (jamais distribuée) permet de déchiffrer ; n'importe qui peut
  chiffrer avec la clé publique, personne ne peut déchiffrer avec
  elle.
- Implémentation via la bibliothèque tierce `pyhpke`, conforme et
  testée contre les vecteurs de test officiels du RFC 9180 — pas une
  composition manuelle des primitives. Une première version composait
  X25519+HKDF+AES-GCM à la main (primitives individuellement
  correctes, mais un vrai risque d'erreur d'assemblage qu'aucune
  primitive isolément solide ne neutralise) ; remplacée après avoir
  confirmé que le module HPKE natif de `cryptography` (≥50.0.1)
  exige un backend AWS-LC/BoringSSL indisponible ici sans recompiler
  tout le paquet — `pyhpke` fonctionne avec l'installation OpenSSL
  standard.
- 23 tests (`test/test_app_encryption.py`), chaque propriété de
  sécurité vérifiée par exécution réelle, pas seulement documentée :
  contenu original absent de l'enveloppe chiffrée (mémoire et
  disque), seule la vraie clé privée déchiffre, toute altération du
  fichier chiffré est détectée (authenticité AEAD), deux chiffrements
  du même contenu sont non corrélables, robustesse aux entrées
  malformées, cycle complet via de vrais fichiers disque.
- 44/44 fichiers de test du projet passent au total, aucune
  régression.

### Ajouts — verrouillage RobotContext au vrai Play Store (2026-09-16)

Empêche qu'une app tourne accidentellement hors d'AXIS-OS : jusqu'ici,
rien n'empêchait quiconque disposant d'un `NormalizedRobotHAL`/
`WatchdogSystem` réel de construire son propre `RobotContext` avec un
`AppManifest` arbitraire — n'importe quelles permissions, sans jamais
passer par `install()` ni la vérification de signature.

- **`RobotContext` ne peut plus être construit directement** —
  `RobotContext(robot, watchdog, manifest)`, l'appel évident, lève
  désormais `UnauthorizedContextError`. Seul
  `PlayStoreRuntime._make_ctx()` détient un `_RuntimeSessionToken`
  valide.
- Le mécanisme a été attaqué contre lui-même avant d'être considéré
  fini : deux premières versions (comparaison de valeur, registre
  d'instances module-level) se sont révélées contournables, corrigées
  après des tests dédiés qui les cassaient délibérément. La version
  finale vérifie l'identité d'objet (`candidate is self`) — un jeton
  forgé par un attaquant, même comparé au vrai jeton d'un runtime
  existant, échoue toujours.
- **Limite assumée et documentée honnêtement** dans le code : en
  Python pur, aucune barrière n'est absolue contre un développeur qui
  lit le code source et écrit délibérément pour la contourner. Ce
  mécanisme empêche l'usage accidentel ou évident, pas un
  contournement actif et informé.
- **`RobotContext.for_testing()`** — classmethod explicite pour les
  tests unitaires qui ont besoin d'un contexte isolé sans
  `PlayStoreRuntime` complet, sans réintroduire le trou de sécurité.
  `test_context_parity.py` exclut explicitement cette méthode de la
  comparaison de surface (pas une méthode d'API runtime qu'une app
  appelle, un point d'entrée de construction réservé aux tests).
- Avertissement d'exécution (pas seulement documenté) quand
  `require_signed_apps=False` (le défaut, pour rester compatible
  développement) — visible à chaque démarrage de `PlayStoreRuntime`,
  pour qu'un déploiement de production ne l'oublie pas silencieusement.
- `test/test_context_lockdown.py` — 39/39 fichiers de test passent au
  total, aucune régression.

### Ajouts — persistance de la facturation via MemoryService (2026-09-16)

Referme le trou documenté depuis deux audits externes : l'état de
facturation (`InstalledApp.one_time_billed`,
`last_subscription_bill_time_s`) était tenu EN MÉMOIRE uniquement,
perdu à tout redémarrage du process — une app `ONE_TIME` refacturée
comme neuve, une fenêtre `SUBSCRIPTION` de 30 jours relancée à zéro.
`MemoryService` (écrit et testé dans une session précédente,
`axis_os/services/memory/service.py`) existait déjà pour combler
précisément ce trou — ce commit termine le branchement.

- **`PlayStoreRuntime` accepte un `memory_service: Optional[
  MemoryService] = None`** (nouveau paramètre du constructeur, `None`
  par défaut — rétrocompatible). Quand fourni : `install()` lit
  l'état de facturation persisté pour l'`app_id` installé (au lieu
  des valeurs par défaut `False`/`None`) ; `_bill()` réécrit chaque
  mise à jour via `MemoryService.app_store()` (cloisonné par
  `"billing::<app_id>"`, jamais accessible aux vraies apps
  elles-mêmes, dont les clés utilisent directement leur propre
  `app_id`). Sans `memory_service` configuré : comportement en
  mémoire strictement inchangé, testé explicitement en
  non-régression.
- **Critère de succès explicite confirmé** (`test/
  test_billing_persistence.py`) : une app `ONE_TIME`/`SUBSCRIPTION`
  n'est jamais refacturée après un vrai redémarrage — vérifié avec
  de nouvelles instances complètement séparées de
  `NormalizedRobotHAL`/`PlayStoreRuntime`/`MemoryService`, partageant
  uniquement le répertoire disque, exactement ce qu'un vrai
  redémarrage de process produirait.

### Ajouts — fin de l'architecture services système (2026-09-15, session 2/2)

Complète la session précédente (test de non-divergence, pont HAL,
manifest étendu, MemoryService) — dernière étape de l'ordre demandé :
interfaces perception, puis capacités réelles sur les 3 apps de
référence.

- **`ICamera`/`IMicrophone`/`ISpeaker`** (`axis_os/hal/core/
  interfaces.py`) + `CameraFrame`/`AudioChunk` (`types.py`). `ICamera`/
  `IMicrophone` héritent de `ISensor` (capteurs en lecture) ;
  `ISpeaker` n'en hérite pas (émet le monde, ne le perçoit pas).
  Aucune des trois n'expose de moyen de commander un actionneur —
  cohérent avec l'invariant déjà posé pour `IService`
  (`axis_os/services/base.py`).
- **Faux drivers** (`axis_os/hal/drivers/sim_common/sim_perception.py`)
  — pas de driver caméra réel pour le G1 (décision explicite, pas une
  limite technique). `FakeCamera` **rejoue de vraies images PPM
  depuis un dossier disque** (décodage P6 minimal, sans dépendance
  externe), en boucle — pas des données synthétiques générées en
  mémoire. `FakeMicrophone`/`FakeSpeaker` restent synthétiques
  (silence déterministe), faute de source d'enregistrements de
  référence dans ce dépôt.
- **Capacités réelles déclarées sur les 3 apps de référence** —
  dérivées de ce qu'elles font vraiment dans leur code, pas
  supposées : `PackageSortingApp` → `GRASP_SINGLE` (un seul bras à la
  fois, jamais les deux — voir `DEPOSIT_LEFT`/`DEPOSIT_RIGHT`) ;
  `SecurityPatrolApp` → `WALK`, `CAMERA_RGB` (`SPEECH_IN` explicitement
  PAS déclarée : le G1 ne déclare pas `RobotCapability.MICROPHONE`,
  et aucune ligne du fichier n'exerce réellement le micro) ;
  `WarehouseOpsApp` → `WALK`, `GRASP_SINGLE`, `CAMERA_RGB`.
- Bug trouvé et corrigé en testant l'installation réelle des 3 apps :
  `_available_capabilities()` ne dérivait jamais `WALK`/`GRASP_SINGLE`
  depuis `RobotCapability.LEGS`/`ARMS` — les 3 apps échouaient à
  s'installer avec leurs propres capacités fraîchement déclarées.
  Corrigé : ces deux `Capability` de mouvement DE BASE sont bien
  dérivées du matériel (les apps bougent déjà bras/jambes directement
  via `move_arms()`/`move_legs()`, un mouvement physique réel, pas
  hypothétique) — distinct d'un futur SERVICE intelligent de haut
  niveau (planification de marche, préhension guidée par vision),
  qui lui reste effectivement inexistant.
- `test/test_perception_interfaces.py`,
  `test/test_reference_apps_capabilities.py` — 37/37 fichiers de
  test passent au total, aucune régression.

### Ajouts — début de l'architecture services système (2026-09-15, session 1/2)

Suite à une conception externe (docs/architecture_services*.md, non
committée séparément — voir le document fourni), première partie de
l'implémentation dans l'ordre demandé : le test de non-divergence
d'abord, le contrat de service validé par une vraie implémentation
ensuite. La suite (interfaces caméra/micro/haut-parleur, capacités
sur les 3 apps de référence) reprend dans une session suivante.

- **Test de non-divergence** (`test/test_context_parity.py`) — écrit
  AVANT toute correction, a révélé que `RobotContext` exposait 11
  méthodes et `HALBridgeClient` seulement 8 : `get_joint_state`,
  `move_all`, `subscribe_alerts` manquantes côté sandbox. Sans lui,
  une app se comporterait différemment selon qu'elle tourne
  sandboxée ou non — c'est le test, pas une interface abstraite
  commune, qui empêche ce problème de revenir.
- **3 actions ajoutées au pont HAL** — `move_all` (sans elle,
  `waist_yaw_joint` restait inatteignable en sandbox, n'étant ni un
  bras ni une jambe), `get_joint_state`, `subscribe_alerts` (adapté
  par polling en arrière-plan, un vrai `Callable` ne pouvant pas
  traverser une `multiprocessing.Queue` — nouveau buffer
  `WatchdogSystem.get_recent_alerts()`). Vérifié explicitement que la
  permission `ACTUATORS_WRITE_ALL` pour `move_all` est contrôlée
  côté SERVEUR (`HALBridgeServer._handle`, via le vrai
  `RobotContext`), jamais côté client — le process enfant sandboxé
  est non fiable, sa propre vérification ne compterait pour rien.
- Bug préexistant corrigé au passage : `NormalizedRobotHAL` ne
  délégait jamais `get_motion_tracker()` à son `IRobotHAL`
  sous-jacent — révélé en testant `WatchdogSystem` avec
  `NormalizedRobotHAL` pour la première fois.
- **Manifest étendu** — `Capability` (WALK, GRASP_SINGLE/DUAL,
  CAMERA_RGB/DEPTH, SPEECH_IN/OUT, NAVIGATION_MAP,
  MEMORY_PERSISTENT), `IntentDecl`, `ProtectionLevel`
  (NORMAL/DANGEROUS/SIGNATURE) avec `PERMISSION_LEVELS`, et les deux
  champs `capabilities_required`/`intents` sur `AppManifest`.
  `PlayStoreRuntime.install()` refuse désormais une app dont une
  `Capability` manque sur ce robot (testé : refusé pour
  `CAMERA_DEPTH`, le G1 ne déclarant que `CAMERA` générique — mapping
  volontairement conservateur, `_available_capabilities()`), et
  refuse une app tierce déclarant une permission `SIGNATURE` (ex:
  nouvelle `ACTUATORS_RAW`, pour un futur niveau 1 du SDK) sauf si
  réellement signée par une nouvelle clé plateforme
  (`platform_public_key` sur `PlayStoreRuntime`, fail-safe : aucune
  permission SIGNATURE accordée si cette clé n'est pas configurée).
- Régression trouvée et corrigée en cours de route :
  `EMERGENCY_STOP`/`FLEET_BROADCAST` classées `SIGNATURE` cassaient
  les apps de référence existantes. `EMERGENCY_STOP` repassée en
  `DANGEROUS` (contredisait directement l'intention de M11 — permettre
  aux apps tierces de déclencher un e-stop, avec confirmation).
  `FLEET_BROADCAST` reste `SIGNATURE` ; sa déclaration prospective et
  jamais exercée dans `warehouse_ops` a été retirée à la place.
- **`axis_os/services/`** — nouveau package. `IService`/
  `ServiceResult`/`ServiceHealth` (`base.py`), et **`MemoryService`**,
  premier service système réellement implémenté (pas une coquille) :
  stockage clé-valeur persisté sur disque, `remember_place`/
  `recall_place`, mémoire épisodique naïve, `app_store`/`app_load`
  cloisonné par `app_id`. Corrige au passage, pour ce nouveau
  service, le bug relevé par un audit externe sur l'état de
  facturation perdu à chaque redémarrage (`PlayStoreRuntime` n'est
  pas encore branché dessus — chantier séparé). Critère de succès
  explicite confirmé par un vrai sous-process Python indépendant
  (pas une simulation en mémoire) : un lieu nommé survit à un
  redémarrage complet du process. Bug de collision de clé trouvé et
  corrigé en testant un cas limite (`app_id` contenant le séparateur
  utilisé en interne) — encodage JSON de la paire plutôt qu'une
  simple concaténation.

### Ajouts — 5 recommandations externes de renforcement (2026-09-15)

Suite au second audit externe, une liste de 5 recommandations
complémentaires (redondance, robustesse d'infrastructure) a été
implémentée dans l'ordre de priorité recommandé :

- **`RobotContext.move_to_pose()` / `HALBridgeClient.move_to_pose()`**
  (point pratique urgent, priorité 1) — comble un vrai blocage créé
  par le correctif C5 : `position_delta_max` protège correctement
  contre un saut de position dangereux, mais aucune app ne pouvait
  atteindre une cible légitime au-delà de cette limite en un seul
  appel. Concret : `package_sorting.on_start()` commande directement
  HOME (~0 rad) — si le G1 démarre bras repliés (~1.2 rad),
  `JointSafetyGuard` refuse à raison ce saut, et l'app ne démarrait
  jamais. `move_to_pose()` interpole progressivement depuis la
  position réelle mesurée, par petits pas restant sous
  `position_delta_max` à chaque itération. `package_sorting.on_start()`
  mis à jour pour l'utiliser — testé avec le scénario exact décrit.
- **Chien de garde systemd** (`_sd_notify_watchdog()` dans
  `WatchdogSystem`, `deploy/systemd/axis-os.service`) — si
  `_monitor_loop()` se fige complètement (deadlock, boucle infinie
  échappant au `try/except`), rien dans le process Python ne peut
  s'en apercevoir. `WatchdogSec=2s` + heartbeat envoyé après chaque
  cycle réussi : c'est l'init système (le noyau), pas AXIS-OS
  lui-même, qui détecte l'absence de notification et redémarre le
  service. Testé avec un vrai socket Unix datagram (protocole
  `sd_notify` réel), y compris en intégration avec `WatchdogSystem.
  start()`.
- **Moniteur de fraîcheur hors process** (`deploy/freshness_monitor/`,
  en C) — protège spécifiquement contre la mort du process principal
  AXIS-OS, la seule classe de panne que le chien de garde systemd
  détecte mais ne prévient pas immédiatement (délai de `WatchdogSec`
  + temps de redémarrage). Écrit en C, pas Python, pour ne partager
  aucun mode de défaillance avec l'interpréteur qu'il surveille.
  Intégration DDS réelle implémentée (pas un simple squelette) :
  schéma `LowCmd_`/`MotorCmd_` reconstruit en `.idl` (Unitree ne
  distribue pas de fichier `.idl` source, seulement des `.hpp` C++
  déjà générés — reconstruit ici en comparant deux générations
  officielles indépendantes, Python et C++, vérifiées identiques),
  compilé avec le vrai `idlc` de CycloneDDS. CRC32 copié à l'identique
  depuis l'algorithme officiel Unitree (`unitree_sdk2/include/
  unitree/dds_wrapper/common/crc.h`). Compile sans aucun avertissement,
  démon testé en conditions quasi réelles (abonnement DDS réel
  confirmé) — bloqué uniquement par le multicast désactivé dans
  l'environnement de développement (voir `deploy/freshness_monitor/
  README.md` pour le détail complet de cette limite, non liée au
  code lui-même).
- **Moniteur de sécurité indépendant**
  (`axis_os/hal/independent_monitor/`) — redondance DIVERSE (pas
  duplication) : lit le feedback directement depuis `IRobotHAL.
  get_full_state()`, sans jamais passer par `NormalizedRobotHAL` ni
  `KinematicNormalizer`, et compare aux limites lues directement
  depuis le fichier URDF officiel via `urdf_loader.py` — jamais via
  `robot.py`. Conçu précisément pour attraper des bugs de CONCEPTION
  du chemin de commande (comme C3, où `JointSafetyGuard` validait un
  couple déjà inversé par le normalizer) que la redondance de
  duplication ne peut pas attraper. Isolation architecturale vérifiée
  **statiquement** par analyse des imports du module (pas seulement
  par comportement observé) — un futur refactor qui réintroduirait le
  couplage ferait échouer ce test immédiatement.
- **Mutation testing** sur `axis_os/hal/safety/limits.py` (via
  `cosmic-ray` — `mutmut` 3.x incompatible avec le style de nos
  fichiers de test sans réécriture complète). Session partielle
  (59/305 mutants exécutés avant timeout) mais réelle : a trouvé 5
  vrais trous de couverture sur des cas limites exacts
  (`TORQUE_OVERLOAD`, `TEMPERATURE_CRITICAL`, `position_delta_max`,
  `accel_max`, validation de construction de `JointLimits`) —
  fermés dans `test/test_mutation_boundary_cases.py`. Voir
  `docs/mutation_testing_notes.md` pour le rapport complet et
  comment reprendre une session plus exhaustive.
- **`docs/hardware_estop_notes.md`** — point de fond, non codé :
  rien dans ce dépôt (y compris les 4 ajouts ci-dessus) n'est une
  fonction de sécurité au sens normatif (ISO 13849, IEC 61508). Un
  bouton d'arrêt d'urgence matériel, câblé, qui coupe l'alimentation
  de puissance des moteurs indépendamment de tout logiciel, reste la
  seule vraie garantie avant tout déploiement à proximité d'humains
  — AXIS-OS reste une couche de supervision intelligente au-dessus,
  jamais à sa place.

### Corrections — suite au deuxième audit externe (2026-09-15)

Un second audit externe (Claude Opus), qui a recloné et exécuté le
code (pas seulement lu les messages de commit), a confirmé les 5
CRITIQUES, les 10 ÉLEVÉS et les 12 MOYEN précédents comme
correctement corrigés — et trouvé 3 points supplémentaires, dont un
**nouveau bug introduit par le correctif initial de C2 lui-même** :

- **`publish()` par actionneur → 22 messages DDS incohérents par
  cycle corps entier.** Le correctif initial de C2 (publier après
  chaque `send_command()`) résolvait le problème d'origine (aucune
  commande n'atteignait jamais le robot) mais en introduisait un
  nouveau : sur un cycle de 23 joints, 22 messages `LowCmd_`
  intermédiaires sont émis, chacun avec une partie des articulations
  déjà sur la nouvelle consigne et l'autre encore sur l'ancienne —
  `LowCmd_` transporte les 35 moteurs dans un seul message. Le
  contrôleur du G1, plus rapide que la boucle de commande logicielle,
  peut verrouiller une de ces poses incohérentes à kp=100 : sur un
  bipède en appui, un déséquilibre transitoire à chaque cycle.
  Corrigé : `send_command(cmd, defer_publish=True)` écrit dans le
  buffer sans publier ; `UnitreeG1HAL.send_joint_commands()` appelle
  `defer_publish=True` pour les 23 joints puis publie UNE SEULE fois
  à la fin. `emergency_stop()` continue de publier immédiatement et
  inconditionnellement, inchangé.
- **Aucun test n'assertait `publish()`.** Le correctif le plus
  critique de la série (C2) n'était gardé par aucun test — un
  refactor aurait pu le supprimer sans faire échouer un seul test.
  `test/test_g1_dds_actuator.py` vérifie désormais explicitement
  `hub.publish.called` à chaque point critique (commande normale,
  commande rejetée, e-stop, `defer_publish=True`), et un nouveau test
  dédié confirme qu'un cycle corps entier de 23 joints ne publie
  qu'une seule fois.
- **`CURRENT_OVERLOAD` surveillait une valeur qui n'existe pas.**
  `G1DDSActuator.get_feedback()` retourne toujours `current=0.0`
  (`MotorState_` ne l'expose pas côté G1 réel) — le check ajouté en
  M4 ne pouvait donc structurellement jamais se déclencher sur
  matériel réel, tout en donnant l'apparence d'une protection active
  (pire qu'absent : il rassure sans protéger). Nouveau
  `JointLimits.current_is_measured` (False par défaut) : le check
  n'est émis que si explicitement activé — vrai en simulation
  (`G1SimulatedActuator`, où le courant est dérivé du couple simulé),
  jamais sur `G1DDSActuator` tant qu'aucun vrai capteur n'y est
  branché.

Deux détails mineurs relevés au passage, également corrigés :
- L'horloge de facturation `SUBSCRIPTION` utilisait
  `time.monotonic()` — inadapté pour une fenêtre calendaire de 30
  jours (n'a de sens qu'en différence dans le même process, epoch
  arbitraire à chaque redémarrage). Remplacé par `time.time()`
  (horloge murale). État de facturation (`one_time_billed`,
  `last_subscription_bill_time_s`) documenté explicitement comme tenu
  en mémoire uniquement, perdu à tout redémarrage — persistance
  disque restant un chantier distinct.
- `JointLimits.accel_max` conservé tel quel (pas retiré) : un vrai
  fichier de test (`test_motion_state.py`) l'exerce explicitement ;
  le risque de régression dépassait le gain (juste du code mort selon
  l'audit, pas un danger).

### Corrections — audit externe, vague 3 (M1, M4-M7, M9, M12)

Complète la liste MOYEN priorité du même audit externe (Claude Opus,
2026-09-14) — seul M8 (déjà corrigé en vague 1) manquait à l'appel.
Testés via `test/test_audit_fixes_wave3.py`, 26/26 fichiers de test
passent, zéro régression :

- **M1** — 7 permissions déclarées dans l'enum `Permission`
  (`SENSORS_FORCE_TORQUE`, `SENSORS_CAMERA`, `SENSORS_MICROPHONE`,
  `FLEET_BROADCAST`, `NETWORK_CLOUD`, `NETWORK_LOCAL`) sans qu'aucune
  méthode de `RobotContext` ne les vérifie — documentées explicitement
  comme non appliquées dans l'enum lui-même plutôt que silencieusement
  trompeuses. Les retirer casserait la rétrocompatibilité des
  manifests existants ; les implémenter à vide (ex: une fausse API
  caméra) inventerait une fonctionnalité qui n'existe pas.
- **M4** — le courant mesuré (feedback) n'était jamais vérifié, seul
  `command.current` (l'entrée) l'était. `check_feedback_health()`
  détecte désormais aussi `CURRENT_OVERLOAD` (> 110% de
  `current_max`), déclenche un arrêt d'urgence comme
  `TORQUE_OVERLOAD` (voir E4, vague 1).
- **M5** — le backend Webots retournait une température moteur
  constante (`STUB_TEMP`) même en mode production (motors/sensors
  réellement liés), rendant le Watchdog structurellement aveugle à
  toute surchauffe réelle. Webots n'exposant pas nativement de
  capteur de température, applique désormais la même estimation
  corrélée au couple qu'en mode stub — imparfait mais honnête et
  variable avec l'activité réelle.
- **M6** — `WebotsBackend.connect()` masquait silencieusement (`except
  Exception: pass`) tout joint qui échoue à se lier, tout en
  retournant `True` — les commandes suivantes sur ce joint échouaient
  ensuite en silence. Chaque échec de liaison journalisé bruyamment
  à la connexion, visible avant le premier mouvement.
- **M7** — `stiffness`/`damping` n'étaient jamais validés (NaN et
  valeurs aberrantes passaient le guard) ni transportés par le pont
  HAL (`_serialize`/`_deserialize_commands` ne les incluaient pas, ni
  `current`) — rendant le mode `IMPEDANCE` non fonctionnel dès qu'une
  app tourne en sandbox (systématique depuis C4). Validation ajoutée
  (fini, non-négatif) ; les trois champs désormais transportés.
- **M9** — l'e-stop n'est jamais réarmable automatiquement
  (`_estop_fired` ne repasse jamais à `False`), documenté
  explicitement comme choix de sécurité assumé plutôt que comme un
  oubli — un réarmement automatique risquerait de relancer un
  mouvement sur un robot dont l'état physique réel n'a jamais été
  vérifié.
- **M12** — `requirments.txt` (faute de frappe), contenu périmé,
  supprimé — `requirements.txt` (orthographe correcte) reste la seule
  source de vérité.

### Corrections — audit externe, vague 2 (C5, E8-E10, M2-M3, M10-M11)

Suite du même audit externe (Claude Opus, 2026-09-14) — le dernier des
5 problèmes CRITIQUES, les 3 problèmes ÉLEVÉS restants, et 4 points de
la liste MOYEN priorité les plus significatifs. Testés individuellement
puis via `test/test_audit_fixes_wave2.py`, 25/25 fichiers de test
passent, zéro régression :

- **C5** (le dernier CRITIQUE) — le couple réel produit en contrôle de
  position n'était borné par rien : une commande parfaitement dans
  `[pos_min, pos_max]` mais brutale (loin de la position actuelle)
  peut commander, via le PD embarqué du moteur, un couple bien
  au-delà de `torque_max`. Nouveau champ `JointLimits.
  position_delta_max`, calculé comme `torque_max / kp` dans
  `G1DDSActuator`/`G1SimulatedActuator` et vérifié par
  `JointSafetyGuard` contre le feedback réel avant chaque commande.
- **E8** — le thread du pont HAL mourait silencieusement sur un
  message malformé venant du process enfant (`HALCommand(**raw)`
  hors de tout `try`). Message malformé désormais ignoré avec un log
  `[SECURITY]`, le thread reste vivant et continue de servir de
  vraies requêtes.
- **E9** — sans `psutil`, les quotas CPU/RAM du sandbox étaient
  silencieusement désactivés alors que `run()` continuait de
  rapporter des exécutions "réussies". `SandboxRunner(strict=True)`
  refuse désormais de démarrer sans `psutil` ; avertissement bruyant
  sinon.
- **E10** — un e-stop déclenché par le Supervisor (précisément quand
  le Watchdog est mort ou bloqué) ne positionnait jamais
  `watchdog.estop_fired`, laissant `PlayStoreRuntime.run_mission()`
  et les apps croire le robot disponible. Nouvel état
  `IRobotHAL.estop_active`, positionné par `emergency_stop_all()`,
  consulté en plus de `watchdog.estop_fired` partout où c'était
  nécessaire.
- **M2** — `_bill()` facturait le prix complet à chaque mission quel
  que soit `pricing_model` : une app `ONE_TIME` facturait à chaque
  mission au lieu d'une seule fois, une app `SUBSCRIPTION` facturait
  l'abonnement mensuel entier à chaque mission. Chaque modèle
  applique désormais sa vraie règle (`ONE_TIME` : une fois par
  installation ; `SUBSCRIPTION` : une fois par période de 30 jours).
- **M3** — la facturation reposait uniquement sur `result.success`,
  construit par l'app elle-même dans le process enfant — une app
  malveillante retourne toujours `success=True` sans jamais bouger
  le robot. `HALBridgeServer` compte désormais, côté process PARENT
  (hors de portée de l'app), les commandes motrices réellement
  abouties ; la facturation exige les deux signaux.
- **M10** — le watchdog ne surveillait jamais si la position mesurée
  restait dans `[pos_min, pos_max]` (distinct de `POSITION_DRIFT`,
  qui compare commande et feedback). Nouvelle alerte
  `AlertKind.POSITION_LIMIT_BREACH`, avec confirmation
  multi-échantillons comme les autres checks mécaniques.
- **M11** — aucune app ne pouvait déclencher elle-même un e-stop,
  malgré l'existence de `Permission.EMERGENCY_STOP` dans l'enum.
  `RobotContext.emergency_stop()` ajouté (requiert cette permission
  explicitement), branché sur le pont HAL pour rester accessible en
  sandbox.

### Corrections critiques et élevées (audit externe du 2026-09-14)

Un audit indépendant (Claude Opus) a trouvé 5 problèmes CRITIQUES
(pouvant blesser quelqu'un ou casser le matériel dès la première mise
sous tension) et plusieurs problèmes ÉLEVÉS. Corrigés, testés, zéro
régression sur les 24 fichiers de test existants :

- **C1** — `JointSafetyGuard` ne validait `command.position` que si
  `command.mode == POSITION`, alors que `G1DDSActuator` transmettait
  `q` au moteur quel que soit le mode. Une commande en mode TORQUE/
  VELOCITY avec un champ position resté à une valeur aberrante
  atteignait le moteur sans jamais être vérifiée. Position validée
  désormais dès qu'elle est non-None, indépendamment du mode.
- **C2** — `G1DDSHub.send_motor_command()` n'écrit que dans un buffer
  local ; sans `publish()`, aucune commande n'est jamais transmise au
  réseau DDS — y compris l'arrêt d'urgence, qui écrivait
  `kp=kd=0` dans un message jamais envoyé. `publish()` appelé
  désormais après chaque `send_command()` et immédiatement, sans
  condition, dans `emergency_stop()`.
- **C3** — Le couple/courant n'étaient jamais inversés selon le signe
  du joint en écriture (`command_to_raw`), alors que le feedback
  l'est déjà en lecture. Sur les 9 joints à `sign=-1` du G1, une
  commande de couple partait avec le signe inversé au moteur réel.
- **C4** — `on_start()`/`on_stop()` s'exécutaient hors sandbox, avec
  un accès HAL direct, aucun quota, aucun timeout — alors que
  `run_mission()` isole correctement l'app. Concret : `package_sorting.
  py` bouge physiquement le robot (`move_arms`) dans son `on_start()`.
  Sandboxés désormais via le même `SandboxRunner`/`HALBridgeServer`
  que `run_mission()`. A révélé au passage deux bugs préexistants du
  pont HAL (`get_imu()` retournait un dict brut sans `.read()`,
  `move_arms`/`move_legs` retournaient des chaînes au lieu de vrais
  `HALStatus`) — jamais exercés avant que ce chemin de code soit
  réellement utilisé pour la première fois.
- **E1** — La signature des apps était purement opt-in (une app
  malveillante omet simplement le champ). `PlayStoreRuntime` accepte
  désormais `require_signed_apps=True` (`False` par défaut,
  rétrocompatible) pour la rendre obligatoire. Signe aussi le fichier
  source complet du module désormais, plus seulement le texte de la
  classe (`inspect.getsourcefile` plutôt que `inspect.getsource`).
- **E2** — `_apply_velocity_cap` faisait `cmd.velocity *= ratio` EN
  PLACE sur les objets de l'app appelante — une app qui réutilise son
  dict de commandes à chaque cycle voyait sa vitesse décroître
  géométriquement (`ratio^n`). Retourne désormais un nouveau dict,
  vitesse plafonnée sans mutation.
- **E3** — Le tracker de mouvement enregistrait une commande même
  rejetée par `JointSafetyGuard`, malgré un commentaire affirmant le
  contraire — dangereux une fois une limite d'accélération basée sur
  l'historique branchée (raisonnerait sur une référence falsifiée).
  Enregistrement désormais conditionné à `HALStatus.OK`.
- **E4** — `check_feedback_health()` (détecte notamment
  `TORQUE_OVERLOAD`, signe qu'un moteur force contre un obstacle)
  n'était appelée nulle part en production. Appelée désormais avant
  chaque commande ; une surcharge de couple confirmée déclenche un
  arrêt d'urgence immédiat du joint concerné.
- **E5** — `UnitreeG1HAL` n'instanciait jamais `G1DDSActuator`, en dur
  sur le simulé sans option — le driver matériel réel était du code
  mort. `UnitreeG1HAL(backend="sim"|"dds", network_interface=...)`.
- **E6** — Aucun verrou sur `G1DDSHub`, partagé par les 23 actionneurs
  avec plusieurs écrivains concurrents possibles (mission, watchdog,
  callback DDS) — un e-stop et une commande de mouvement pouvaient
  s'entrelacer dans le même message DDS. `threading.RLock` ajouté.
- **E7** — `_ensure_low_level_mode()` ignorait le code de retour de
  `CheckMode()`/`ReleaseMode()` et bouclait sans limite. Statut
  désormais vérifié, boucle bornée (10 tentatives), retourne un bool
  explicite que l'appelant doit respecter avant de continuer.
- **M8** — L'offset de position était appliqué à la vitesse
  (`normalized_to_raw` utilisé pour les deux), sans effet tant que les
  offsets du G1 sont à 0.0 mais dangereux pour le premier robot qui en
  aurait un non nul. Vitesse traitée séparément, sign seul.

### Ajouts

- `docs/isaac_lab_unitree_sim_status.md` — état détaillé d'une
  tentative de faire tourner unitree_sim_isaaclab (simulation
  physique G1 via Isaac Lab, même protocole DDS que le matériel
  réel). Isaac Lab et unitree_sdk2py installés avec succès (4
  problèmes de compatibilité en cascade résolus et documentés), mais
  la simulation elle-même échoue sur un conflit de version entre
  Isaac Lab et le code de tâche d'unitree_sim_isaaclab
  (`KeyError: 'lin_vel'`). Non bloquant pour la suite — la validation
  de sécurité déjà acquise (23 joints, vraies limites,
  `JointSafetyGuard`) reste entièrement valide.
- **`G1DDSActuator`** (`axis_os/hal/drivers/unitree_g1/g1_dds_actuator.py`) :
  premier driver pour le VRAI matériel G1 physique, via le SDK
  officiel Unitree (`unitree_sdk2py`, protocole DDS/Ethernet).
  Comble un trou identifié lors d'un audit — jusqu'ici, aucun chemin
  technique n'existait pour déployer AXIS-OS sur un G1 réel, seul
  `G1SimulatedActuator` existait. Le commentaire précédent dans
  `robot.py` ("remplacer par G1CANActuator") était lui-même erroné :
  le G1 communique par DDS, pas par CAN direct. Mapping exact des 23
  joints vers leurs index moteur officiels (`G1_JOINT_ID_TO_MOTOR_INDEX`,
  vérifié contre l'exemple officiel `g1_low_level_example.py`),
  intègre les points de sécurité documentés par le SDK officiel
  (désactivation du mode sport intégré, CRC obligatoire par commande).
  **⚠️ Non testé sur matériel physique** — écrit en suivant exactement
  le code source et les exemples officiels, à valider sur un vrai G1
  avant tout déploiement client.
- `test/test_g1_dds_actuator.py` — 19 tests avec un hub DDS mocké
  (mapping des 23 joints, aucun doublon d'index, commande dangereuse
  qui n'atteint jamais le hub réel, comportement de l'arrêt d'urgence).
- **Validation du prix minimum viable** (`AppManifest.validate()`) :
  comble un bug financier identifié lors d'un audit — avec un
  `base_price_eur` trop bas (ex: 0.01€), l'arrondi à 2 décimales de
  `store_price_eur` pouvait ramener `platform_commission_eur` à
  exactement 0.00€ — la plateforme ne touchant alors littéralement
  rien sur une app pourtant déclarée payante à 30% de commission. Le
  seuil minimum viable (0.02€ avec le taux actuel) est calculé
  dynamiquement à partir de `COMMISSION_RATE`, pas codé en dur — reste
  correct si le taux change. N'affecte jamais les apps `FREE`
  (`commission=0.0€` y est normal, pas un bug).
- `test/test_pricing_validation.py` — 16 tests (cas bug exact, seuil
  minimum valide, non-régression sur les prix déjà utilisés par les
  apps de référence, cohérence du taux de commission).
- **Verrou global de mission** (`PlayStoreRuntime.run_mission()`) :
  comble un trou identifié lors d'un audit — rien n'empêchait
  jusqu'ici deux missions concurrentes (même app appelée deux fois,
  ou deux apps différentes) d'envoyer des commandes contradictoires
  aux mêmes actionneurs physiques en même temps. Un seul robot = une
  seule mission active à la fois. Un appel concurrent est refusé
  immédiatement avec un `MissionResult` explicite (`success=False`),
  jamais mis en attente silencieuse. Le verrou est toujours relâché
  via `try/finally`, y compris si la mission échoue ou lève une
  exception — pas de deadlock possible.
- `test/test_mission_lock.py` — 8 tests (missions concurrentes même
  app / apps différentes, relâchement du verrou après succès et
  après échec).
- `docs/isaac_sim_headless_patches.md` — documentation des patches
  nécessaires pour faire tourner Isaac Sim 4.5 en mode headless sur
  un serveur sans affichage, issue de la session de validation du
  2026-09-13. Confirme les 23 joints REVOLUTE du G1 et leurs limites
  réelles via `URDFParseFile()` (parsing seul), avec `JointSafetyGuard`
  testé sur les 23 joints individuellement contre ces vraies données.
  Documente aussi une limite non résolue (segfault natif de
  `URDFParseAndImportFile()`, bug connu de la communauté Isaac Sim).
- `axis_os/hal/drivers/unitree_g1/urdf/meshes/README.md` — instructions
  de récupération des fichiers `.STL` du G1 (non versionnés, 106MB,
  source unitreerobotics/unitree_ros).
- `docs/ai_vs_script_authority_notes.md` — piste (non implémentée) de
  distinction entre commandes d'origine scriptée et commandes
  d'origine IA (VLACppConnector/OpenVLAConnector) dans le modèle de
  permissions, avec condition de reprise explicite.
- **`VLACppConnector`** (`axis_os/store/sdk/ai/connector.py`) : nouveau
  connecteur `IVLAConnector`, client ZeroMQ/Protobuf compatible avec
  le protocole exact du serveur d'inférence
  [vla.cpp](https://github.com/VinRobotics/vla.cpp) (licence Apache
  2.0) — un moteur C++ (basé sur llama.cpp) qui fait tourner des
  modèles VLA au format GGUF unifié (SmolVLA, π0, OpenVLA-OFT, GR00T
  N1.x...), benchmarké publiquement sur NVIDIA Jetson (le même type
  de module que le Jetson Orin NX du Unitree G1 EDU). Schéma protobuf
  copié tel quel depuis le dépôt source
  (`axis_os/store/sdk/ai/proto/vla.proto`), compilé avec `protoc`.
  Coexiste avec `OpenVLAConnector` (stub de développement) sans le
  remplacer — une app choisit le connecteur adapté à son déploiement.
  Testé de bout en bout (`test_vla_cpp_connector.py`) contre un vrai
  serveur ZeroMQ minimal parlant le protocole réel, pas un mock.
- **Signature Ed25519 des apps** (`axis_os/store/sdk/signing.py`) :
  comble le trou de sécurité identifié dès le début du projet — rien
  n'empêchait jusqu'ici un fichier .py quelconque de se faire passer
  pour une app AXIS-OS légitime. `AppManifest.code_signature` et
  `.developer_public_key` (optionnels, rétrocompatibles) permettent à
  un développeur de signer le code de son app ; `PlayStoreRuntime.
  install()` vérifie cette signature avant installation et refuse
  proprement si le code a été modifié après signature. Limite
  documentée : Trust On First Use, pas d'autorité de certification
  centrale (voir docstring du module).
- `docs/fleet_manager_design.md` complété avec une section sur SROS2
  (Secure ROS2 / DDS-Security) comme référence pour la sécurité
  réseau du futur Fleet Manager.
- `docs/sandboxing_hardening_notes.md` — pistes de renforcement futur
  du sandboxing (AppArmor/seccomp/Firejail, puis gVisor/Firecracker
  si nécessaire), non implémentées, avec justification de séquencement.
- `test_app_signing.py` — tests de bout en bout pour la signature des
  apps.
- **Chaînage de hash pour `StructuredLogger`**
  (`axis_os/hal/core/structured_log.py`) : chaque entrée de log inclut
  désormais `hash` et `prev_hash` (SHA-256), formant une chaîne
  vérifiable via `verify_chain()`. Motivation : l'EU AI Act impose des
  obligations de transparence pour les systèmes d'IA à risque dès août
  2026 — un journal d'incident de sécurité robotique n'a de valeur en
  investigation que si son intégrité peut être prouvée, pas seulement
  supposée (même logique que l'enregistreur de vol en aviation).
  Rétrocompatible : les logs écrits avant ce changement restent lisibles
  (`read_recent()` fonctionne toujours), `verify_chain()` signale
  honnêtement leur absence de chaînage plutôt que de planter.
- `test_structured_log_chain.py` — 19 tests (chaîne valide, détection
  de modification, détection de suppression de ligne, continuité entre
  redémarrages de process, rétrocompatibilité, thread-safety).

## [0.2.0] — 2026-09-08

### ⚠️ Changements cassants

- **`HardwareRequirements`** (`axis_os/store/sdk/manifest.py`) : les
  anciens champs booléens (`requires_arms`, `requires_legs`,
  `requires_imu`, `requires_force_torque`, `requires_camera`) sont
  **retirés**, remplacés par `required: list[RobotCapability]` et
  `optional: list[RobotCapability]`. Toute app qui utilisait l'ancienne
  syntaxe doit migrer vers la nouvelle.
  - Migration : `HardwareRequirements(requires_arms=True)` devient
    `HardwareRequirements(required=[RobotCapability.ARMS])`.
- **Identifiants de joints du G1** (`axis_os/hal/drivers/unitree_g1/`) :
  tous les `joint_id` gagnent le suffixe `_joint` (ex: `"left_knee"`
  devient `"left_knee_joint"`), pour correspondre au fichier URDF
  officiel Unitree désormais utilisé comme source de vérité (voir
  `axis_os/hal/core/urdf_loader.py`). Le nombre de joints du G1 passe
  de 24 (codés à la main, avec des erreurs) à 23 (chargés depuis le
  fichier officiel).
  - Découverte associée : les anciennes limites de couple max
    codées à la main étaient sous-estimées jusqu'à 37 % sur certains
    joints de hanche/genou (88 Nm au lieu de 139 Nm réels) — pas
    seulement un problème de nommage, une vraie correction de
    sécurité.
  - Le joint `waist_roll` n'existe plus : la variante 23dof officielle
    du G1 n'a qu'un seul joint de taille (`waist_yaw_joint`).

### Ajouts

- `axis_os/hal/core/urdf_loader.py` — parseur URDF générique, source
  de vérité pour les définitions de joints de tout futur robot
  supporté par AXIS-OS (pas seulement le G1).
- Fichiers URDF officiels du G1 (licence BSD 3-Clause, Unitree
  Robotics) sous `axis_os/hal/drivers/unitree_g1/urdf/`.
- `AppManifest.sdk_version_min` (optionnel, `None` par défaut —
  rétrocompatible) : permet à une app de déclarer la version minimale
  d'AXIS-OS qu'elle requiert. `PlayStoreRuntime.install()` vérifie
  cette compatibilité et refuse proprement l'installation, avec un
  message clair, plutôt que de risquer un échec silencieux ou confus
  plus loin dans le code.
- `axis_os.SemVer` — utilitaire de version/comparaison SemVer.
- `docs/fleet_manager_design.md` — conception cible (non implémentée)
  pour un futur Fleet Manager, basée sur un papier de recherche 2026
  (Federated Single-Agent Robotics, arXiv:2604.11028).

## [0.1.0] — sessions précédentes

Première version fonctionnelle : HAL (Watchdog, Safety, Sandbox,
Capabilities, ResourceManager, Supervisor), Play Store (permissions,
quotas, facturation), 3 apps de référence (package_sorting,
security_patrol, warehouse_ops). Pas de numéro de version global à
l'époque — reconstitué a posteriori comme point de départ 0.1.0.
