"""
Suite W6 — le G1 29 DOF équipé de mains Dex3-1 (43 articulations : 29 pour le
corps, 7 par main), dans la scène T1, debout et en marche avec GR00T WBC, puis
ses mains ouvertes et fermées à vide (lancer_posture.sh --mains dex3 ;
docs/validation_dex3.md).

Le robot vient de l'URDF officiel avec mains Dex3-1
(g1_29dof_with_hand_rev_1_0.urdf, unitree_ros, BSD-3), variante 29dof_dex3
du pont et du HAL : les 14 articulations des doigts ont les limites de l'URDF
(position, vitesse, couple), celles du JointSafetyGuard. GR00T WBC observe et
commande le corps seul (ses 29 articulations, choisies par leur nom) : les
doigts ne font pas partie de son observation (docs/integration_gr00t_wbc.md,
§3) ; son modèle de référence est justement ce G1 avec mains Dex3.

  A. 0–3 s      debout, bras en posture de port, mains ouvertes
  B.            marche tout droit, DISTANCE_M (4 m) à VITESSE_M_S, dans l'allée
                de la scène T1, devant la table de prise
  C.            arrêt
  D.            mains fermées à vide, tenues, puis rouvertes

Les doigts sont commandés comme tout le corps : par le HAL, donc par le
JointSafetyGuard, dans le même envoi que les consignes de la marche (un envoi,
un pas de physique). Chaque consigne d'un doigt avance d'au plus
PAS_DOIGTS_RAD sur la précédente : le garde-fou refuse une consigne à plus de
couple_max / 40 (0,035 rad pour 1,4 N·m) du retour de l'actionneur, jamais
réduite, et dans le pont Isaac Sim ce retour est la dernière consigne acceptée
(l'actionneur simulé du HAL, parti de 0) ; les doigts partent donc de 0, puis
vont à la pose ouverte. Tout ce qui sort des
limites de l'URDF (position, vitesse, couple ; les 43 articulations, à chaque
pas de commande) est écrit au journal à sa première sortie, et la pire au
bilan (banc_dex3.HorsLimites).

Résultats dans /isaac-sim/videos : dex3_posture.csv (une ligne par pas de
commande : phase, pose du bassin, distance parcourue, inclinaison et vitesse
angulaire de la centrale inertielle, fermeture commandée, écart des doigts à
leur consigne, couple des doigts, sorties des limites, refus du garde-fou) et
dex3_posture.mp4 ; le journal, avec le verdict « BANC DEX3 : PASSÉ » ou
« ÉCHOUÉ » et ses raisons.

  docker exec isim-isaac-sim-1 /isaac-sim/python.sh \\
      /isaac-sim/axis_os/test_isaac_w6_dex3_posture.py
"""
import csv
import sys
from pathlib import Path

sys.path.insert(0, "/isaac-sim")

from axis_os.hal.drivers.isaac_sim.bridge import (  # noqa: E402
    IsaacSimBridge, start_simulation_app,
)
from banc_dex3 import (  # noqa: E402
    COLONNES, DISTANCE_M, VITESSE_M_S, HorsLimites, rampe, verdict,
)
from banc_posture import inclinaison_deg  # noqa: E402
from banc_prise import demarrer_services, eclairer, tables_t1  # noqa: E402

POLICIES = Path("/isaac-sim/policies")
SORTIE = Path("/isaac-sim/videos")
# Départ de la marche : dans l'allée de la scène T1, à 1 m devant la table de
# prise (sa face avant en y = 2,0), cap +x ; arrivée 4 m plus loin.
DEPART_XY, CAP_MARCHE = (0.5, 1.0), 0.0
# Posture de port des bras en angles bruts, celle de W5 et de l'OS.
EPAULE_TANGAGE, COUDE, ROULIS_OUVERT = -0.30, 0.0, 0.20
KP_BRAS = [90, 100, 40, 60, 40, 40, 40]
KD_BRAS = [2.0, 2.0, 1.0, 1.0, 1.0, 1.0, 1.0]
PAS_DOIGTS_RAD = 0.03            # avance d'une consigne de doigt sur la précédente, par pas
MARCHE_MAX_S = 30.0              # 4 m à 0,30 m/s : 13 s ; au-delà, la marche n'avance pas
GESTE_MAX_S = 15.0               # une fermeture ou une ouverture, au plus
TENUE_S = 2.0                    # une pose tenue avant d'être jugée
FAIL = 0


def check(label, cond):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}")
    if not cond:
        FAIL += 1


def main():
    simulation_app = start_simulation_app(headless=True)
    import numpy as np
    import omni.usd
    from isaacsim.core.utils.types import ArticulationAction

    from axis_os.hal.core.types import ActuatorCommand, ControlMode, HALStatus
    from axis_os.hal.drivers.isaac_sim.video import SceneRecorder
    from axis_os.hal.drivers.unitree_g1 import dex3
    from axis_os.hal.drivers.unitree_g1.gr00t_wbc_policy import (
        GR00TWBCAdapter, GR00TWBCConfig, GR00TWBCPolicy,
    )
    from axis_os.hal.drivers.unitree_g1.locomotion_policy import body_angular_velocity
    from axis_os.hal.drivers.unitree_g1.robot import build_g1_joint_definitions
    from axis_os.services.locomotion.service import (
        BaseState, LocomotionService, LocomotionState,
    )
    from axis_os.services.manipulation import effecteur

    cfg = GR00TWBCConfig()
    pol = GR00TWBCPolicy(POLICIES / "gr00t_wbc_balance.onnx",
                         POLICIES / "gr00t_wbc_walk.onnx", cfg)
    pol.load()

    bridge = IsaacSimBridge(variante="29dof_dex3")
    bridge.setup(fix_base=False, require_meshes=True, physics_dt=cfg.physics_dt)
    robot, world = bridge._robot, bridge._world
    idx = bridge._joint_index
    names = sorted(idx, key=lambda j: idx[j])
    doigts = dex3.articulations()
    limites = {d.joint_id: d.limits for d in build_g1_joint_definitions("29dof_dex3")}
    manquants = [j for j in list(cfg.body_joints) + list(doigts) if j not in idx]
    print(f"  robot : {len(names)} articulations dans Isaac Sim, dont {len(doigts)} des doigts "
          f"Dex3-1 ; GR00T WBC en observe {len(cfg.body_joints)}, en commande "
          f"{cfg.num_actions}", flush=True)
    if manquants or len(names) != 43:
        raise RuntimeError(f"G1 avec mains Dex3-1 attendu (43 articulations) : {len(names)}, "
                           f"absentes : {manquants}")
    limites_doigts = {j: (limites[j].pos_min, limites[j].pos_max) for j in doigts}
    stage = omni.usd.get_context().get_stage()

    # Scène T1 (ses tables et étagères, son éclairage), posée avant world.reset().
    for ligne in tables_t1(world) + eclairer(stage):
        print(f"  {ligne}", flush=True)
    world.reset()

    g = pol.gains()
    for i, j in enumerate(cfg.body_joints[cfg.num_actions:]):
        g[j] = (KP_BRAS[i % 7], KD_BRAS[i % 7])
    for j in doigts:
        g[j] = (dex3.KP, dex3.KD)             # les gains de serrage du SDK Dex3
    robot.get_articulation_controller().set_gains(
        kps=np.array([g[j][0] for j in names]), kds=np.array([g[j][1] for j in names]))
    ouverte = dex3.pose(limites_doigts, 0.0)
    q0 = {j: 0.0 for j in names}            # doigts compris : là où part le HAL
    q0.update(dict(zip(cfg.controlled_joints, cfg.default_angles)))
    q0v = np.array([q0[j] for j in names])
    robot.set_joint_positions(q0v)
    robot.set_joint_velocities(np.zeros_like(q0v))
    robot.apply_action(ArticulationAction(joint_positions=q0v))
    pos0 = np.array([DEPART_XY[0], DEPART_XY[1], float(robot.get_world_pose()[0][2])])

    hal = bridge.build_hal()
    hal.initialize_all()
    sim_t = [0.0]
    consigne_doigts = {j: 0.0 for j in doigts}   # ce que le banc commande aux doigts
    refus = {"doigts": 0, "corps": 0}

    def read_state() -> BaseState:
        _p, quat = robot.get_world_pose()
        omega = body_angular_velocity(quat, robot.get_angular_velocity())
        jp, jv = robot.get_joint_positions(), robot.get_joint_velocities()
        return BaseState(tuple(float(v) for v in quat), tuple(float(v) for v in omega),
                         {j: float(jp[idx[j]]) for j in names},
                         {j: float(jv[idx[j]]) for j in names})

    def send_targets(targets):
        """Consignes de la marche (jambes, taille, bras) et des doigts, dans un
        seul envoi par le HAL (garde-fou ; un pas de physique)."""
        cibles = {**targets, **consigne_doigts}
        statuts = hal.send_joint_commands(
            {j: ActuatorCommand(mode=ControlMode.POSITION, position=v) for j, v in cibles.items()})
        for j, s in statuts.items():
            if s != HALStatus.OK:
                refus["doigts" if j in consigne_doigts else "corps"] += 1
        return statuts

    adapt = GR00TWBCAdapter(pol)
    loco = LocomotionService(adapt, read_state, send_targets,
                             command_timeout_s=0.5, clock=lambda: sim_t[0])
    demarrer_services([("locomotion", loco)], journal=lambda m_: print(f"  {m_}", flush=True))
    hors = HorsLimites(limites)

    rec = SceneRecorder(world, str(SORTIE / "dex3_posture.mp4"),
                        position=(1.6, -2.4, 1.2), cible=(0.0, 0.0, 0.8),
                        largeur=1280, hauteur=720,
                        titre="AXIS-OS — G1 avec mains Dex3-1 (banc)")
    rec.suivre(lambda: robot.get_world_pose()[0], decalage=(1.2, -1.6, 0.4),
               hauteur_visee=0.8, decalage_cadre=(-0.20, -0.20))
    video_ok = rec.start()
    etat = {"k": 0, "phase": "debout", "chute": None, "fermeture": 0.0}
    releve = []

    def ecart_doigts(st):
        return max(abs(st.joint_pos[j] - v) for j, v in dex3.pose(
            limites_doigts, etat["fermeture"]).items())

    def pas():
        """Un pas de commande : la marche (consignes du corps et des doigts, un
        pas de physique), le reste de la physique, le relevé."""
        loco.tick()
        if loco.state is LocomotionState.FALLEN and etat["chute"] is None and etat["k"] > 0:
            etat["chute"] = f"à {sim_t[0]:.2f} s ({etat['phase']})"
        capture = video_ok and etat["k"] % 2 == 0
        if capture:
            rec.cadrer()
        for i in range(cfg.decimation - 1):
            world.step(render=(capture and i == 0))
        sim_t[0] += cfg.control_dt
        etat["k"] += 1
        st = read_state()
        e = bridge.couples()
        tau = None if e is None else {j: float(e[idx[j]]) for j in names}
        for ligne in hors.relever(sim_t[0], etat["phase"], st.joint_pos, st.joint_vel, tau):
            print(f"  {ligne}", flush=True)
        p, _ = robot.get_world_pose()
        releve.append({
            "t_s": f"{sim_t[0]:.2f}", "phase": etat["phase"],
            "x_m": f"{float(p[0]):.3f}", "y_m": f"{float(p[1]):.3f}",
            "parcouru_m": f"{parcouru():.3f}",
            "inclinaison_deg": f"{inclinaison_deg(st.quat_wxyz):.2f}",
            "vitesse_ang_rad_s": f"{float(np.linalg.norm(st.ang_vel_body)):.3f}",
            "fermeture": f"{etat['fermeture']:.2f}",
            "ecart_doigts_max_rad": f"{ecart_doigts(st):.3f}",
            "couple_doigts_max_nm": ("" if tau is None else
                                     f"{max(abs(tau[j]) for j in doigts):.3f}"),
            "hors_limites": hors.nombre, "refus_garde_fou": refus["doigts"] + refus["corps"]})
        if capture:
            rec.image([f"Phase : {etat['phase']}", f"Parcouru : {parcouru():.2f} m",
                       f"Mains : fermeture {etat['fermeture']:.0%}",
                       f"Hors limites : {hors.nombre} ; refus : "
                       f"{refus['doigts'] + refus['corps']}"], sim_t[0])

    def parcouru():
        p, _ = robot.get_world_pose()
        return float(np.linalg.norm(np.asarray(p[:2], dtype=float) - pos0[:2]))

    def pendant(duree):
        t0 = sim_t[0]
        while sim_t[0] - t0 < duree and etat["chute"] is None:
            pas()

    def vers_doigts(but):
        """Un pas des consignes des doigts vers `but` (banc_dex3.rampe)."""
        return rampe(consigne_doigts, but, PAS_DOIGTS_RAD)

    def geste(fermeture):
        """Les mains vers `fermeture` (0 ouverte, 1 fermée), consigne après
        consigne (vers_doigts) ; tenue TENUE_S ; rend l'écart max des doigts
        mesurés à leur consigne."""
        but = dex3.pose(limites_doigts, fermeture)
        etat["fermeture"] = fermeture
        t0 = sim_t[0]
        while not vers_doigts(but) and sim_t[0] - t0 < GESTE_MAX_S and etat["chute"] is None:
            pas()
        pendant(TENUE_S)
        e = ecart_doigts(read_state())
        print(f"  [{sim_t[0]:6.1f}s] mains {'fermées' if fermeture else 'ouvertes'} en "
              f"{sim_t[0] - t0 - TENUE_S:.1f} s : doigts à {e:.3f} rad au plus de leur consigne",
              flush=True)
        return e

    # Remis debout en dernier avant la boucle, au départ de la marche (code commun
    # des bancs : IsaacSimBridge.remettre_debout).
    print(f"  robot avant la boucle : {bridge.remettre_debout(q0v, pos0, CAP_MARCHE)}", flush=True)
    ecarts, refus_mains = {}, "pas vérifiées"
    try:
        port = {"left_shoulder_pitch_joint": EPAULE_TANGAGE,
                "right_shoulder_pitch_joint": EPAULE_TANGAGE,
                "left_shoulder_roll_joint": ROULIS_OUVERT,
                "right_shoulder_roll_joint": -ROULIS_OUVERT,
                "left_elbow_joint": COUDE, "right_elbow_joint": COUDE}
        t0 = sim_t[0]
        while sim_t[0] - t0 < 3.0 and etat["chute"] is None:   # bras au port en 1 s
            a = min(1.0, (sim_t[0] - t0) / 1.0)
            adapt.pose_bras.update({j: a * v for j, v in port.items()})
            vers_doigts(ouverte)                  # doigts de 0 à la pose ouverte
            pas()
        ecarts["ouverte"] = ecart_doigts(read_state())
        # Vérification des mains au démarrage, celle de l'OS (effecteur.verifier) :
        # les 14 articulations des doigts présentes, et chaque doigt qui répond à
        # une consigne de 0,02 rad (dex3.essai_reponse, par les consignes du banc,
        # donc par le HAL et son garde-fou).
        etat["phase"] = "vérification des mains"
        eff, texte_mains = effecteur.verifier("dex3", names, lambda: dex3.essai_reponse(
            consigne_doigts.update, lambda: {j: read_state().joint_pos[j] for j in doigts},
            pendant, limites_doigts, depart=lambda: dict(consigne_doigts)))
        refus_mains = "" if eff is not None else texte_mains
        print(f"  [{sim_t[0]:6.1f}s] mains du robot : {texte_mains}", flush=True)
        etat["phase"] = "marche"
        t0 = sim_t[0]
        while parcouru() < DISTANCE_M and sim_t[0] - t0 < MARCHE_MAX_S and etat["chute"] is None:
            loco.set_velocity(vx=VITESSE_M_S)
            pas()
        print(f"  [{sim_t[0]:6.1f}s] marche : {parcouru():.2f} m en {sim_t[0] - t0:.1f} s", flush=True)
        etat["phase"] = "arrêt"
        loco.halt()
        pendant(2.0)
        etat["phase"] = "fermeture"
        ecarts["fermée"] = geste(1.0)
        etat["phase"] = "ouverture"
        ecarts["ouverte"] = max(ecarts["ouverte"], geste(0.0))
    finally:
        if video_ok:
            rec.terminer()
        SORTIE.mkdir(parents=True, exist_ok=True)
        with open(SORTIE / "dex3_posture.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=COLONNES)
            w.writeheader()
            w.writerows(releve)

    print(f"\n{'=' * 66}\n  RÉSULTATS DEX3\n{'=' * 66}")
    for ligne in hors.bilan():
        print(f"  {ligne}")
    passe, raisons = verdict(etat["chute"], parcouru(), ecarts, refus["doigts"] + refus["corps"],
                             hors, mains=refus_mains)
    check("Mains Dex3-1 vérifiées au démarrage (articulations, réponse des doigts)",
          not refus_mains)
    check("Le robot ne tombe pas", etat["chute"] is None)
    check(f"Marche de {DISTANCE_M:g} m à {VITESSE_M_S:g} m/s ({parcouru():.2f} m)",
          parcouru() >= DISTANCE_M - 0.05)
    check("Mains ouvertes puis fermées à vide, chaque doigt à sa consigne",
          all(k in ecarts for k in ("ouverte", "fermée")))
    check(f"Aucune consigne refusée par le garde-fou (doigts : {refus['doigts']}, corps : "
          f"{refus['corps']})", refus["doigts"] + refus["corps"] == 0)
    check("Rien hors des limites de l'URDF", not hors.pires)
    print(f"\n  BANC DEX3 : {'PASSÉ' if passe else 'ÉCHOUÉ'}")
    for r in raisons:
        print(f"    - {r}")
    print(f"  relevé : {SORTIE / 'dex3_posture.csv'} ; locomotion : {loco.stats}")
    print(f"\n{'=' * 66}")
    print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
    print("=" * 66)
    simulation_app.close()
    sys.exit(0 if FAIL == 0 else 1)


if __name__ == "__main__":
    main()
